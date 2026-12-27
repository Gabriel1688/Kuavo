# Data Analysis Toolchain & Diagnostic Methodology

> **Revision note (2026-12-15)**: Enriched to match the revised commissioning SOP (`doc/5dof_linefoot_commissioning_sop.md`). Added log format / schema / black-box requirements (§I.4–I.6), aligned timing and contact thresholds with the SOP, added aliasing and coherence notes to the FFT method, added late-contact and abort-event analysis, a standard fall-report figure, extra margin statistics, and an automated post-run report spec (§IV). Changes are marked **[ADDED]** or **[REVISED]**. Original text is kept unless marked.

## I. Recommended Data Analysis Software Toolchain
To balance rapid field playback (diagnosing a fall within 30 seconds) with deep offline mathematical diagnostics, use a dual-track "Real-Time Stream + Offline CSV/MCAP" workflow:

### 1. Primary Tool for Rapid Field Interactive Analysis: **PlotJuggler**
* **Key Strengths**: Open-source, written in C++, loads millions of rows (hours of 200Hz logs) in CSV/ULog/ROS/MCAP formats with zero lag; supports **drag-and-drop multi-curve overlays**, **real-time custom math formulas** (differentiating joint angles, computing FFT spectra, sliding averages), and **synchronized timeline zooming**.
* **Integration** **[REVISED]**: Have the C++ control loop push each frame into a lock-free ring buffer, written by a low-priority background thread to a log file (`log_YYYYMMDD_HHMMSS_<stage>_<runid>.mcap` preferred, `.csv` acceptable for runs under ~10 minutes), with channel names per the schema in §I.4 (`time,fz_L,fz_R,phase_L,contact_L,tau_cmd_0...`), ready for drag-and-drop into PlotJuggler.
  * **Why not CSV for everything**: ~150 channels × 200 Hz × 1 hour ≈ 100 M values ≈ 1 GB of text. PlotJuggler will load it but takes minutes and large RAM; MCAP (binary, schema-carrying, chunked) loads in seconds and keeps units and metadata with the data. Keep a CSV exporter for spreadsheets and for people without PlotJuggler.
  * **Existing design**: the repo's MQTT logger design (`doc/data logging solution.md`) already drains an in-process SPSC ring buffer to a broker. PlotJuggler's **MQTT streaming plugin** can subscribe to that broker directly, so the same ring buffer feeds both the live view (§I.3) and the on-target file writer (§I.5). The file writer is the source of truth; the MQTT stream is best-effort and may drop under load.

### 2. Batch Offline Automated Diagnostics: **Python (`Pandas` + `SciPy` + `Matplotlib`)**
* **Key Strengths**: Ideal for automated post-run diagnostic scripts that compute statistical metrics (max loop execution time, dropped frame count, torque saturation duty cycle, step-to-step RMSE) and generate standardized report plots with phase-shaded backgrounds (light gray for stance, light blue for swing).
* **[ADDED]** The report script and its metric list are specified in §IV. It runs on every log automatically (post-run hook on the operator laptop) so that stage pass/fail is a number, not a visual impression.

### 3. Real-Time Online Monitoring (Stages 2–3 Aid): **Foxglove Studio** or **WebSocket + PlotJuggler**
* During gantry-suspended or static standing tests, stream downsampled telemetry (e.g., 50Hz) over UDP/WebSocket to a laptop screen to monitor virtual $F_z$ and loop execution time live without waiting for log downloads.
* **[ADDED]** Live-view minimum panel set: `loop_exec_ms` and `loop_dt_ms` (with 5 ms / 7.5 ms guide lines), `bus_voltage_V`, hottest motor temperature, `fz_L`/`fz_R` with `f_on`/`f_off` guide lines, `contact_L`/`contact_R`, torso roll/pitch, gamepad mode, and the last abort reason. Downsampling must be decimation of complete frames, never averaging of flags.

### 4. Log Schema and Naming Convention **[ADDED]**
A single schema file (`log_schema.yaml`, versioned) defines every channel. The logger writes the schema version into the file header; the Python tools refuse a log whose schema version they do not know.

| Group | Channels (suffix `_L`/`_R` for legs, `_0..9` for joints) | Unit | Rate |
|-------|------------------------------------------------------------|------|------|
| Time | `t_mono_ns` (64-bit monotonic), `loop_dt_ms`, `loop_exec_ms`, `tick` | ns / ms / count | every tick |
| IMU | `imu_roll, imu_pitch, imu_yaw`, `imu_wx, imu_wy, imu_wz`, `imu_ax, imu_ay, imu_az`, `imu_age_ms` | rad, rad/s, m/s², ms | every tick |
| Joints (measured) | `q_i, qd_i, tau_meas_i`, `t_mos_i, t_rotor_i`, `fb_age_ms_i`, `motor_status_i` | rad, rad/s, N·m, °C, ms, enum | every tick |
| Joints (commanded) | `q_des_i, qd_des_i, kp_i, kd_i, tau_ff_i, tau_cmd_i` | rad, rad/s, N·m/rad, N·m·s/rad, N·m | every tick |
| Estimator | `com_x,y,z`, `vcom_x,y,z`, `base_z`, `est_mode` | m, m/s, enum (real / air-lock) | every tick |
| Foot wrench (5-D) | `fx_L, fy_L, fz_L, ty_L, tz_L` (and `_R`), `k_scale` | N, N·m | every tick |
| Gait | `phase_L, phase_R` (0–1), `is_swing_L/R`, `contact_L/R`, `contact_raw_L/R` (pre-dwell), `late_contact_L/R`, `step_count` | – | every tick |
| MPC | `grf_des_x,y,z_L/R`, `tauy_des_L/R`, `mpc_solve_ms`, `mpc_status` | N, N·m, ms, enum | every tick |
| WBC | `wbc_solve_ms`, `wbc_status`, `contact_weight_L/R` | ms, enum, – | every tick |
| Power | `bus_voltage_V`, `bus_current_A` | V, A | every tick |
| Comms | `spi_can_drop_count`, `spi_can_latency_us`, `gamepad_age_ms` | count, µs, ms | every tick |
| Operator / events | `ctrl_mode` (Damping/Standing/Stepping), `gamepad_buttons` (bitmask), `estop_sw`, `abort_code`, `event_marker` | enum / bitmask | every tick (events also as a separate event channel) |
| Header (once) | `schema_version`, `git_hash`, `robot_id`, `stage`, `run_id`, `operator`, config snapshot (`f_on, f_off, min_dwell_ticks, swing_guard_ratio, mu, l_half, T_gait, H_swing, k_scale`, all MPC/WBC weights) | – | once |

Rules: every channel named in the SOP's "Key Inspection Items" must appear here; a frame is written whole or not at all (no partially filled rows); flags are integers, never floats; time is the controller's monotonic clock, never wall-clock, with wall-clock recorded once in the header.

### 5. Black-Box (Pre-Trigger) Recording **[ADDED]**
To honour the "diagnose a fall within 30 seconds" goal:
* The on-target writer logs continuously at full rate for the whole run (storage is cheap; 200 Hz × 150 channels × 8 bytes ≈ 1 MB/s).
* In addition, keep a RAM ring of the **last 30 s**. On any abort, soft E-stop, or operator `event_marker`, write that ring to a separate `incident_<runid>_<n>.mcap` file immediately, so the relevant window is a small file that opens instantly in PlotJuggler without scrubbing through the full run.
* The writer thread runs at low priority and must never block the control loop; if the ring overflows, increment `log_drop_count` (also a channel) rather than stall.

### 6. Video Synchronisation **[ADDED]**
Every Stage 3+ run is filmed from the side at ≥ 60 fps. At run start the controller flashes a status LED for 3 frames and writes `event_marker = SYNC` so video and log can be aligned to ±1 frame. During fall analysis (§II.4) the aligned video is the "ground truth" for what the feet actually did, which the sensorless estimator cannot provide.

---

## II. Five Core Data Analysis Methods (Root-Cause Isolation)

### 1. Real-Time Determinism & Bus Health Analysis (Hardware/OS Layer)
* **Target Signals**: Inter-frame timestamp delta $\Delta t_k = t_k - t_{k-1}$ and single-loop compute time $t_{exec}$.
* **Method (Histogram & Peak Detection)** **[REVISED]**:
  * Log `loop_dt_ms` and `loop_exec_ms` directly in the controller (§I.4) rather than reconstructing them in PlotJuggler; the controller clock is the one that matters, and computed-in-viewer deltas depend on file write order. PlotJuggler's *Derivative* transform on `t_mono_ns` is a cross-check only.
  * Report the distribution as **p50 / p99 / p99.9 / max** plus a histogram, not a visual peak scan.
  * **Acceptance Criteria (aligned with SOP)**: at 200 Hz (5 ms): p99.9 of `loop_dt_ms` within 5.0 ± 0.3 ms (SOP jitter spec); p99.9 of `loop_exec_ms` < 3.0 ms; **zero** samples with `loop_dt_ms` > 7.5 ms (1.5× period, the SOP abort threshold); `spi_can_drop_count` unchanged over the run; `fb_age_ms_i` never > 20 ms. If spikes correlate with actuator whining or SPI-to-CAN errors, check Linux RT kernel preemption, `SCHED_FIFO` thread priority, and CPU core isolation.
  * **[ADDED]** Separate *compute* overruns (`loop_exec_ms` high) from *scheduling* overruns (`loop_dt_ms` high while `loop_exec_ms` normal). The first is solver load (reduce MPC horizon, warm-start); the second is OS/IRQ interference (isolate cores, move the logger and MQTT threads off the control core).

### 2. Frequency-Domain Analysis (FFT) — Separating Mechanical Resonance from Control Gains
* **Target Signals**: Joint velocities $\dot{q}$, IMU angular rates $\omega_{imu}$, and WBC torque commands $\tau_{cmd}$.
* **Method**:
  * Highlight a 2–5 second window containing vibration or acoustic whining and run PlotJuggler's built-in **FFT plugin** (or Python `scipy.fft`) to identify dominant frequency peaks:
  * **1 – 4 Hz Low-Frequency Sway**: Insufficient horizontal CoM/attitude stiffness or damping in MPC/WBC, or dual-leg vertical force redistribution oscillation.
  * **15 – 35 Hz Mid-Frequency Judder**: Structural leg compliance, gearbox backlash, or rubber mat elasticity; add a **Notch Filter** at the resonant frequency or reduce operational-space $K_p$.
  * **> 50 Hz High-Frequency Whining**: Classic velocity differentiation noise amplification; lower motor-side $K_d$ or reduce the joint velocity low-pass filter cutoff frequency (e.g., from 60Hz down to 35Hz).
* **[ADDED] Caveats and extra checks**:
  * **Nyquist**: a 200 Hz log can only show content below 100 Hz. Whining at several hundred hertz aliases into the band and appears at a false frequency. For > 50 Hz diagnosis, capture `qd_i` and `tau_meas_i` at the motor-driver rate (1 kHz on the SPI-to-CAN side) for a short burst, or use a phone spectrum-analyser app on the audible noise and compare.
  * **Gait harmonics are not sway**: at $T = 0.5$ s expect peaks at 2 Hz and its harmonics in every signal. Low-frequency "sway" is a peak that is *not* at a gait harmonic, or one that grows step over step.
  * **Windowing**: detrend and apply a Hann window before the FFT; without detrending the gravity-torque offset dominates the low bins.
  * **Control-induced vs mechanical**: compute the magnitude-squared coherence between `tau_cmd_i` and `qd_i` at the peak frequency (`scipy.signal.coherence`). High coherence (> 0.8) means the controller is driving the oscillation (gain / filter problem); low coherence means the structure is ringing on its own (mechanical, mat, backlash).
  * **Where it sits**: compare spectra of `qd_i` across joints. A peak present in one joint only is local (that motor's $K_d$ or filter); a peak shared by hip and knee with the IMU rates is whole-leg or torso.

### 3. Timeline Phase-Overlay Analysis — Calibrating Sensorless Contact & Phase Gating
* **Target Signals**: `planned_phase`, `fz_estimated`, `contact_state`, `z_foot_des`, and `tau_knee`. **[ADDED]** Also `contact_raw` (pre-dwell) and `late_contact`.
* **Method (Mandatory in Stages 2.5 & 4)**:
  1. **Calibrate Guard Window (Stage 2.5 Air Stepping)**: Overlay `fz_estimated` against `phase_progress`. Locate the phase percentage where the liftoff inertial spike drops back below 10 N (e.g., `0.48`) and set `swing_guard_ratio` just past it (`0.55`). **[ADDED]** Also record the peak $F_{air,max}$ and set `f_on = max(25, F_air_max + 12)` (≈ 25–27 N), `f_off = 0.5 f_on`, `min_dwell_ticks = 2`, as in SOP Stage 2.5 §7. Use the **worst leg and worst step** of the 1-minute run, not the average.
  2. **Verify Early-Contact Effectiveness (Stage 4 Walking)**: Inspect every `0 -> 1` transition of `contact_state`:
     * **Ideal Waveform** **[REVISED]**: Triggers between `0.75` and `0.95` of swing phase on flat ground (the SOP accepts anything in `0.55–1.0`; `0.75–0.95` is the healthy band inside it); `z_foot_des` immediately flattens (trajectory freeze) and `tau_knee` ramps up smoothly without spikes over the 20–30 ms contact-weight ramp.
     * **Failure Mode A (Late Detection / Ground Punching)**: `fz_estimated` surges past 100 N while `contact_state` waits until `1.0` to trigger — `swing_guard_ratio` is too large and is masking valid early touchdown. **[ADDED]** Or `f_on` is too high / `k_scale` too low: distinguish by checking whether `contact_raw` fired before the guard released (guard problem) or never fired until the surge (threshold problem).
     * **Failure Mode B (Contact Chattering)**: `contact_state` bounces `0 -> 1 -> 0 -> 1` — hysteresis band too narrow. **[REVISED]** First increase `min_dwell_ticks` to 3 (15 ms); if still chattering, widen the band by lowering `f_off` toward `0.4 f_on`, but keep `f_off ≥ 8 N` so swing liftoff cannot hold the flag on. (The earlier "lower `f_off` below 10 N" rule predates the dwell filter.)
     * **[ADDED] Failure Mode C (Guard-Edge False Positive)**: `contact_state` fires within 1–2 ticks of `phase = swing_guard_ratio` with `z_foot_des` still well above ground. The liftoff inertial tail is not fully masked: raise `swing_guard_ratio` to `0.62` (SOP Stage 4 §7).
     * **[ADDED] Failure Mode D (Late Contact / Missed Touchdown)**: `phase` reaches `1.0` with `contact_state = 0` and `late_contact = 1`. Count these per 100 steps. On flat ground > 5 per 100 means `f_on` or `k_scale` is wrong or the swing is landing short (check `z_foot` at phase 1.0 vs stance foot height). Any late-contact event that ended in an abort gets the §II.4 treatment.
  3. **[ADDED] Phase-conditioned statistics**: for each step, record touchdown phase, touchdown $F_z$ slope (N/ms over the first 20 ms), and peak `imu_az`. Plot them as a scatter against step index: a drift in touchdown phase over 20+ steps shows CoM-offset error (SOP Stage 4 §6) before the robot visibly drifts.

### 4. Causal-Chain Time-Alignment Method (Post-Fall Root-Cause Rule)
When a fall or instability occurs, **never inspect only the moment of impact**. Trace upstream to downstream along the control pipeline to find the **very first signal to exhibit an abnormal inflection point**:

0. **[ADDED] Check the operator and the supervisor**: what was `ctrl_mode`, which gamepad buttons were pressed in the last 2 s, what `abort_code` latched and at what tick, and did `gamepad_age_ms` exceed the 200 ms watchdog? A large share of "falls" are a mode change, a watchdog trip, or a soft E-stop.
1. **Check Inputs (Sensors)**: Did IMU angles or joint encoders jump or freeze for a single frame? **[ADDED]** Look at `imu_age_ms` and `fb_age_ms_i` for staleness, and at `loop_dt_ms` for a scheduling gap in the same window.
2. **Check State Estimator**: Did estimated CoM velocity $v_{com}$ begin diverging *before* the physical torso moved? (Indicates false contact detection corrupting kinematic fusion.) **[ADDED]** Overlay `contact_L/R` flips on `vcom`; a `vcom` step at the same tick as a flag flip is the signature.
3. **Check Planner (MPC)**: Did target GRFs saturate the friction cone ($|F_x| = \mu F_z$) or the line-foot anti-tipping boundary ($|\tau_y| = 0.045 F_z$)? **[ADDED]** Also check `mpc_status` / `wbc_status` for infeasible or max-iteration returns, and `mpc_solve_ms` for a spike.
4. **Check Execution (WBC & Actuators)**: Did commanded torque $\tau_{cmd}$ diverge from measured current torque $\tau_{actual}$? (Indicates actuator torque/current saturation or 48V bus voltage sag.) **[ADDED]** Overlay `bus_voltage_V`; a sag below 44 V coinciding with the divergence is a supply problem, not a control problem.
5. **[ADDED] Check the ground truth**: the synchronised video (§I.6). Did the foot slip, catch, or land on an edge? The estimator cannot tell slip from a false contact.

**[ADDED] Standard fall-report figure**: the §IV script produces one 6-panel figure for the 3 s before and 0.5 s after the abort tick, panels top to bottom: (a) `ctrl_mode`, buttons, `abort_code`; (b) IMU roll/pitch and `imu_age_ms`; (c) `vcom` and `contact_L/R`; (d) `grf_des` vs friction-cone and anti-tipping limits (utilisation ratios, see §II.5); (e) `tau_cmd_i` vs `tau_meas_i` for the four hardest-working joints; (f) `bus_voltage_V`, `loop_dt_ms`. Each panel marks its own first "abnormal inflection" as the first sample whose value departs by more than 4σ from the preceding 2 s. The earliest marked panel is the first suspect.

### 5. 5-DoF Line-Foot Constraint Utilization Statistics (Python Offline Script)
After Stages 3 and 4, compute **Constraint Utilization Ratios** via Python to quantify mechanical and control margins:

* **Anti-Tipping Margin**: Compute $\eta_{tip} = \frac{|\tau_{y, est}|}{0.045 \cdot F_{z, est}}$ (evaluated during stance where $F_z > 50\text{ N}$). If $\eta_{tip}$ frequently reaches `0.95 ~ 1.0`, the Center of Pressure (CoP) is hitting the 90mm effective edge; adjust static CoM offset or increase step length. **[ADDED]** Report p95 of $\eta_{tip}$ per leg; the Stage 3 pass criterion is $\eta_{tip} < 0.85$ at p95, and the sign of $\tau_y$ at the peaks tells toe vs heel.
* **Actuator Saturation Duty Cycle**: Calculate the percentage of single-leg stance time where Knee Pitch or Hip Roll torques exceed 80% of rated peak torque. If saturation exceeds 10%, adjust nominal standing knee bend (slightly straighter knees reduce gravitational moment arms, provided kinematic singularities are avoided).
* **[ADDED] Friction Utilization**: $\eta_\mu = \frac{\sqrt{F_x^2 + F_y^2}}{\mu F_z}$ during stance ($F_z > 50$ N). p95 > 0.8 means the planned forces are near the cone and the feet will splay on a slightly worse surface (SOP Stage 3 §6); lower the coded $\mu$ or reduce acceleration limits.
* **[ADDED] Force-Split and Scale**: in quiet dual-leg stance, $\frac{F_{z,L}}{F_{z,L} + F_{z,R}}$ (pass $0.5 \pm 0.1$) and $\frac{F_{z,L} + F_{z,R}}{W}$ (pass $1.0 \pm 0.05$ after `k_scale`). A drift in the sum over minutes indicates estimator temperature sensitivity.
* **[ADDED] Tracking Quality**: per-step RMSE of swing-foot position vs `p_des` (pass < 1 cm at $H_{swing} = 0.025$ m), peak `imu_az` at touchdown (pass < 1.5 g), and torso roll/pitch range per step (pass ±3° roll per SOP Stage 4 §5).
* **[ADDED] Thermal and Current Headroom**: per motor, temperature rise rate (°C/min) during single-leg loading and the 1-minute peak current as a fraction of the driver limit (SOP Stage 3 requires ≥ 25% headroom). Extrapolate the rise rate to the 65 °C and 70 °C limits to give a "minutes of walking available" number.
* **[ADDED] Timing Summary**: p50/p99/p99.9/max of `loop_dt_ms`, `loop_exec_ms`, `mpc_solve_ms`, `wbc_solve_ms`; counts of `spi_can_drop_count` increments, `fb_age_ms_i > 20`, `log_drop_count`.

---

## III. Stage-by-Stage Data Analysis Quick-Reference Matrix

| **Commissioning Stage** | **Primary Software** | **Key Curve Overlays** | **Quantitative Acceptance / Tuning Criteria** |
| :--- | :--- | :--- | :--- |
| **Stage 1 (Simulation)** | Python / PlotJuggler | `GRF_mpc_z` vs `GRF_sim_true_z`, `solve_time_ms` **[ADDED]** `contact_state` vs true sim contact | Desired and true forces match in phase; single-step solve time $< 3.0\text{ ms}$ (at 200Hz) **[REVISED]** at p99.9 **on the RT target**; gravity-comp drift $< 0.05$ rad / 5 s; detector latency $\le 15$ ms with zero false positives in the guard window. |
| **Stage 2 (Suspended)** | PlotJuggler (with FFT) | `tau_cmd` vs `tau_gravity`, FFT spectrum of `qdot` **[ADDED]** push-test step response of foot position | Static torque discrepancy $< 15\%$; no FFT peaks $> 50\text{ Hz}$ causing audible whining. **[ADDED]** Push-release overshoot $< 10\%$ of deflection, settle $< 0.5$ s; `loop_dt_ms` p99.9 within $5.0 \pm 0.3$ ms; zero SPI-to-CAN drops over 3 min. |
| **Stage 2.5 (Air Stepping)** | PlotJuggler | `fz_estimated` overlaid with `swing_phase` **[ADDED]** stance-leg `q_i` vs soft limits, `bus_voltage_V` | Extract liftoff inertial peak $F_{air,max}$ and end phase to calibrate `f_on` and `swing_guard_ratio`. **[ADDED]** Derive `f_off`, `min_dwell_ticks`; no stance-leg joint within 5° of a soft limit; bus voltage within 42–54 V. |
| **Stage 3 (Single-Leg / Stance)** | PlotJuggler + Python | `fz_L` vs `fz_R`, `abs(tau_y) / (0.045 * fz)` **[ADDED]** `fz_L + fz_R` vs $W$, motor temps | Dual-leg force split $50\% \pm 10\%$; calibrate scale factor $k_{scale}$ **[REVISED]** from dual-leg standalone stance (not single-leg on tether); anti-tipping ratio $< 0.85$ at p95. **[ADDED]** Hottest motor $< 65^\circ$C with ≥ 25% current headroom after 1 min single-leg load. |
| **Stage 4 (Stepping / Walking)** | PlotJuggler + Python | `contact_state` + `fz` + `z_foot` + `IMU_Roll/Pitch` **[ADDED]** `late_contact`, `abort_code`, touchdown-phase scatter | `contact_state` triggers reliably within `55%–100%` of swing; spike-free torques at transitions. **[ADDED]** Zero late-contact and abort events per 100 steps on the flat walkway; touchdown phase shows no monotonic drift over 20 steps; torso roll within ±3°. |
| **[ADDED] Every stage** | Python (auto report) | §IV report | Timing summary within spec, `log_drop_count = 0`, schema version matches, header config snapshot equals the values the SOP stage prescribes. |

---

## IV. Automated Post-Run Report Specification **[ADDED]**

`tools/analysis/postrun_report.py <log.mcap|log.csv> [--stage N] [--out report_dir]`

* **Inputs**: one log file; reads the schema version and the header config snapshot. Fails loudly if the schema version is unknown or `log_drop_count > 0`.
* **Outputs** (all in `report_dir`):
  1. `summary.json`: every metric in §II.5 plus timing (§II.1), with `pass` / `fail` against the stage's criteria from §III (the criteria table is a YAML file checked into the repo, not hard-coded).
  2. `summary.md`: the same as a one-page table, suitable for pasting into the commissioning log.
  3. `timeline.png`: full-run overview, phase-shaded (gray stance, blue swing), with abort and event markers.
  4. `contact_<L|R>.png`: every touchdown aligned at `contact_state` rising edge, ±100 ms, overlaid (an eye diagram of the landing).
  5. `fft_<signal>.png`: spectra for `qd_i`, IMU rates and `tau_cmd_i` over the whole run and over any operator-marked window, with gait harmonics marked.
  6. `fall_<n>.png`: one §II.4 standard fall-report figure per abort / soft E-stop event, each with its first-inflection marks.
* **Run policy**: executed automatically when a log is copied off the target; a stage is not signed off until `summary.json` shows all required metrics `pass`. Report files are stored next to the log under the same `run_id`.
* **Implementation notes**: Pandas for loading (`mcap` + `mcap-protobuf` or the CSV reader), SciPy for `coherence`, `welch`, `find_peaks`; Matplotlib with a fixed style sheet so figures from different days are comparable. Keep the script free of controller-source dependencies: it must run on a laptop with only the log file.
