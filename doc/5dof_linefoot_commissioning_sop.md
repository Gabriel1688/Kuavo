# 5-DoF Line-Foot Bipedal Robot (MPC/WBC) Hardware Commissioning SOP

> **Revision note (2026-12-15)**: Added Section 0 (software prerequisites), Global items 4–6 (abort criteria, post-E-stop recovery, soft E-stop on ground), encoder homing step in Stage 2, corrected Stage 2 operational-space damping, corrected Stage 3 force-scale calibration, added contact-detector off-threshold / dwell / late-contact rules, and air-stepping torque caps. Changes are marked **[ADDED]** or **[REVISED]**.

## Conventions **[ADDED]**
* World frame: X forward, Y left, Z up. Torso RPY follows the right-hand rule about these axes.
* **Line foot = cylinder with its axis along the local foot X (fore/aft) direction.** The contact is a line of length $2\,l_{half}$ along X. Consequently:
  * Foot **roll** ($\omega_x$, rotation about the cylinder axis) is **unactuated / free** and is never tracked or constrained.
  * Foot **pitch** moment $\tau_y$ is resisted by the pressure distribution along the line and is bounded by $|\tau_y| \le l_{half} F_z$.
  * Lateral balance therefore comes only from foot placement and hip roll, exactly as for a point foot. Static single-leg balance is **not** possible; lateral stability requires a fast cadence (see Stage 2.5 / Stage 4 notes).
* Body weight used for all load targets: $m \approx 30\text{ kg} \Rightarrow W \approx 294\text{ N}$. Recompute every derived number in this document if the measured mass differs by more than 5%.

---

## 0. Software Prerequisites (Must Exist and Pass Unit Tests Before Stage 1) **[ADDED]**
The stages below assume the following components are implemented in the hardware C++ controller. Check each off before starting Stage 1; a missing item blocks the stages listed.

| # | Component | Blocks |
|---|-----------|--------|
| P1 | Gamepad thread (50 Hz), atomic hand-off to 200 Hz loop, 200 ms disconnect watchdog, deadman-gated state machine (`Damping → Standing → Stepping`), `B` soft E-stop | Stage 2+ |
| P2 | Non-blocking high-frequency logger (Global §3) | Stage 1+ |
| P3 | Joint-level modes: Pure Damping, Gravity Compensation (with $\alpha_g$ scale), Fixed-Base Operational-Space Tracking | Stage 2 |
| P4 | `LineFootForceEstimator` (5-D virtual foot wrench from joint torques / dynamics) | Stage 2+ |
| P5 | `PhaseGatedContactDetector` (on/off thresholds, dwell, swing guard; §Stage 2.5-7) | Stage 3+ |
| P6 | State estimator with **Air-Stepping Debug Flag** (base pose/velocity lock) | Stage 2.5 |
| P7 | Gait scheduler with forced-contact option and swing trajectory generator with early/late-contact handling (Stage 4 §2) | Stage 2.5+ |
| P8 | MPC (GRF planning) + WBC (5-D contact Jacobian, friction pyramid, anti-tipping constraint, torque saturation, joint soft limits) | Stage 1+ |
| P9 | Global abort monitor (Global §4) and post-E-stop re-arm sequence (Global §5) | Stage 2+ |
| P10 | SPI-to-CAN bridge driver with frame-drop and latency counters exposed to the logger | Stage 2+ |

---

## Global Safety & Common Infrastructure (Applicable Across All Stages)
1. **Two-Tier Emergency Stop (E-Stop) Mechanism**:
   * **Tier 1 Hardware E-Stop**: Pressing the physical mushroom-head button cuts off the 48V main power supply (must be wired in parallel with an active shunt/braking resistor module to prevent back-EMF bus voltage pumping across the 10 actuators from damaging drivers or power supplies).
   * **Tier 2 Gamepad Soft E-Stop (Highest Software Priority)**: Pressing the `B / ○` button on the wireless gamepad (Xbox / 2.4G) triggers immediately **without requiring a modifier key**, zeroing all feedforward torques and position stiffness ($K_p$) while switching to high-damping mode ($K_d = 1.5\sim 2.5\text{ N}\cdot\text{m}\cdot\text{s/rad}$) so the robot collapses softly onto the safety tether.
2. **Gamepad State Machine & Watchdog**:
   * Read the gamepad in a separate low-priority thread (50Hz) and pass commands to the main control thread (200Hz) via atomic variables; configure a **200ms disconnect watchdog** (automatically ramps desired velocities to zero upon signal loss, then, if in Stepping Mode, transitions to Standing Mode once both feet are in stance; a further 2 s without signal drops to Damping Mode). **[REVISED]**
   * State transitions require holding the `LB / L1` deadman switch: `Damping Mode` $\xrightarrow{LB+A}$ `Standing Mode (1.5s S-curve stand-up)` $\xrightarrow{LB+X}$ `Stepping / Velocity Mode` (8% stick deadzone, velocity ramp limit $\le 0.2\text{ m/s}^2$).
3. **Non-Blocking High-Frequency Logger**:
   * Log strictly at the control loop frequency (200Hz/500Hz): `timestamp / loop execution time`, `IMU RPY & angular velocity`, `10-joint positions / velocities / current torques`, `estimated CoM state`, `virtual foot wrench fc (5D)`, `gait phase & contact flags`, `MPC target GRFs`, and `final WBC output torques`.
   * **[ADDED]** Also log: per-joint commanded `q_des / qd_des / Kp / Kd / tau_ff`, motor MOS and rotor temperatures, 48V bus voltage and total current, SPI-to-CAN dropped-frame and latency counters, gamepad mode / button state / watchdog status, E-stop and abort events (with reason code), and the contact-detector thresholds in force (`f_on`, `f_off`, `swing_guard_ratio`). Every later "Key Inspection Item" must be answerable from the log alone.
4. **Global Abort Criteria (Automatic, Every Stage from Stage 2 Onward)** **[ADDED]**
   The controller enters Damping Mode (same action as the soft E-stop) and latches an abort reason when any of the following holds:

   | Signal | Abort threshold | Notes |
   |--------|-----------------|-------|
   | Motor MOS or rotor temperature | $> 70^\circ\text{C}$ (warn at $60^\circ\text{C}$) | Stage 3 keeps its tighter $< 65^\circ\text{C}$ pass criterion |
   | 48V bus voltage | $< 42\text{ V}$ or $> 54\text{ V}$ for $> 20\text{ ms}$ | High side indicates shunt failure |
   | Control loop overrun | Period $> 1.5\times$ nominal, or 3 consecutive overruns | Logged as timing abort |
   | SPI-to-CAN / motor feedback loss | Any motor without feedback for $> 20\text{ ms}$ (4 ticks @ 200 Hz) | |
   | Joint soft limit | $q$ outside $[q_{min}+5^\circ,\ q_{max}-5^\circ]$ | Soft limits defined per joint in config; hardware stops are the last resort |
   | Torso attitude | $|\text{roll}|$ or $|\text{pitch}| > 30^\circ$ (Stage 3+) | Robot is falling; damping is safer than fighting |
   | Torque saturation | Any joint at $\tau_{max}$ for $> 100\text{ ms}$ continuously | Indicates wind-up or a stuck foot |
   | IMU | Invalid / stale sample for $> 10\text{ ms}$ | |

5. **Post-E-Stop Recovery / Re-Arm Sequence** **[ADDED]**
   After a Tier-1 power cut, a Tier-2 soft E-stop, or an automatic abort:
   1. Operator confirms the robot is mechanically stable on the tether or the ground and spotters are clear.
   2. Restore 48V (Tier 1 only); wait for all 10 motors to report feedback on the SPI-to-CAN bridge.
   3. Controller **must not** resume torque output automatically. Operator re-enables motors via the explicit `LB + Back/Select` re-arm chord; the controller verifies each motor is enabled, zero-offset is loaded, and $|q_{measured} - q_{expected}| < 10^\circ$ for every joint before leaving Damping Mode.
   4. Record the abort reason code and the log segment before continuing.
6. **Soft E-Stop Behaviour on the Ground** **[ADDED]**
   From Stage 3 onward (feet on the ground, tether slack) the soft E-stop is a **controlled fall**: the robot collapses under high damping onto the mat and spotters. Spotters are briefed that `B` means "the robot is coming down", and the tether is set so the torso drop is $\le 5\text{ cm}$ before the tether catches. A future "crouch-then-damp" variant may be added once Stage 3 standing is stable; until then, `B` is a fall.

---

## Stage 1: Closed-Loop Simulation & 5-DoF Line-Foot Model Alignment (Mandatory Before Power-On)

### 1) Equipment & Facility Preparation
* Development PC (with MuJoCo / Gazebo simulation environment); robot chassis unpowered on an assembly bench, equipped with a spirit level and digital calipers.
* **[ADDED]** The real-time target board that will run the controller on the robot, so that solver timing can be measured on the actual hardware (see §5).

### 2) Test Data & Software Preparation
* **Accurate URDF Model**: Verify link masses, Centers of Mass (CoM), inertia tensors, and total weight (~30 kg). Ensure the foot sole offset vector `foot_sole_offset_local` **includes the cylinder radius $R_{cyl}$** (pointing to the bottommost tangent center line of the outer surface).
* **5-DoF Line-Foot Reduced Jacobian & Constraints**:
  * Remove the local foot $\omega_x$ (roll angular velocity) row to construct the $5 \times 16$ contact Jacobian $J_{c,5D}$ (row order: `[wy, wz, vx, vy, vz]`).
  * Inset the 104mm cylindrical section by 9mm on each end as a safety margin, setting half-length $l_{half} = 0.045\text{ m}$ (45mm). Enforce the anti-tipping constraint $|\tau_y| \le 0.045 F_z$ and pyramid friction cone $|F_x|, |F_y| \le \mu F_z$.
* **Sim-to-Sim Node**: Run the exact hardware C++ controller in simulation at the real control frequency (e.g., 200Hz) with simulated sensor white noise.
* **[ADDED]** Run the `LineFootForceEstimator` and `PhaseGatedContactDetector` in the sim loop as well, with the true simulated contact state logged alongside. This gives a first estimate of the swing-liftoff false force and lets detector logic be debugged before Stage 2.5.

### 3) Pre-Commissioning Verification Items
* Manually rotate all 10 joints in their positive directions to verify encoder increment signs match the URDF right-hand rule.
* Pitch, roll, and yaw the torso to verify IMU RPY signs align with the world frame (X forward, Y left, Z up).

### 4) Commissioning Steps & Parameters
1. **Pure Gravity Compensation Verification** **[REVISED]**: Disable PD feedback and sensor noise in simulation and enable only $\tau_{ff} = g(q)$. The system is only marginally stable, so "remains suspended" is not a testable criterion. Pass criterion: from 5 representative poses (stand, crouch, one leg forward, one leg lifted, feet apart), joint drift over a 5 s window is $< 0.05\text{ rad}$ per joint with zero initial velocity. Re-enable noise afterwards and confirm drift is bounded (no divergence) over 5 s.
2. **Simulated In-Place Stepping & Walking**: Run the full MPC/WBC closed loop with conservative parameters ($\mu = 0.45$, gait period $T = 0.5\text{s}$, swing clearance $H_{swing} = 0.03\text{m}$).
   * **[ADDED]** Note that $T = 0.5\text{ s}$ with stance 0.28 s gives only ~30 ms of double support per transition. This is fast, not slow, and it is required because foot roll is free (see Conventions). Do **not** lengthen $T$ to "make it safer": a longer single-stance phase makes lateral balance worse. Conservatism comes from $\mu$, $H_{swing}$, and velocity, not from cadence.
3. **[ADDED] Simulated Abort and Soft E-Stop**: Trigger the `B` soft E-stop and each Global §4 abort condition (by fault injection) during stepping; confirm the robot enters Damping Mode within one control tick and that the fall is onto the simulated tether without joint-limit impacts.

### 5) Key Inspection Items
* **Solver Computation Time**: Total single-step solve time for State Estimation + MPC + WBC must be under 60% of the control period ($< 3.0\text{ ms}$ at 200Hz). **[REVISED]** Measure this **on the real-time target board**, not only on the development PC; record the 99.9th-percentile, not just the mean.
* **Jacobian Consistency**: Error between numerically differentiated foot velocity and $J_{c,5D}\dot{q}$ must be $< 10^{-4}\text{ m/s}$ for the linear rows and $< 10^{-3}\text{ rad/s}$ for the angular rows. **[REVISED]**
* **[ADDED] Detector Truth Table**: In simulation, `PhaseGatedContactDetector` output vs. true contact must show no false positives during the guarded swing window and a touchdown-detection latency $\le 15\text{ ms}$.

### 6) Common Issues
* **Robot Explodes Immediately in Simulation**: Check for inverted joint sign definitions or disabled torque saturation limits.
* **WBC Solver Infeasible**: Check whether a 6-row Jacobian was mistakenly used (over-constraining the unactuated foot roll DoF).

### 7) Data Analysis
* Compare **MPC Desired GRFs** against **True Simulated Contact Forces**, confirming tight phase and amplitude alignment.

---

## Stage 2: Gantry-Suspended Single-Leg & Dual-Leg Low-Level Verification

### 1) Equipment & Facility Preparation
* Heavy-duty gantry + chain hoist with feet suspended **$\ge 20\text{ cm}$** off the floor and 1.5m clearance around the robot; current-limited DC power supply (initially capped at 10–15A) and wireless gamepad receiver connected.

### 2) Test Data & Software Preparation
* Flash firmware containing "Pure Damping Mode", "Gravity Compensation Mode", "Fixed-Base Operational-Space Trajectory Tracking Mode", and the `LineFootForceEstimator`.
* **[ADDED]** Joint soft limits (Global §4) and the re-arm sequence (Global §5) must be active from the first power-on.

### 3) Pre-Commissioning Verification Items
* **Bus & Timing Jitter**: Run an unloaded communication test for 3 minutes; confirm 0 SPI-to-CAN dropped frames and 200Hz loop jitter $< 0.3\text{ ms}$. **[REVISED]**
* **E-Stop & Gamepad Check**: Verify hardware E-Stop power cutoff response, gamepad deadzones, disconnect watchdog, and `B`-button soft E-stop transition.
* **[ADDED] Re-Arm Check**: Trigger the hardware E-stop, restore power, and confirm the controller stays in Damping Mode until the re-arm chord is given and the pose check passes.

### 4) Commissioning Steps & Parameters
0. **[ADDED] Encoder Zero / Homing Calibration (Before Any Torque Output)**:
   * With motors disabled, place each leg in the mechanical reference pose using the calibration jig (or spirit level on the shank and thigh, calipers on the foot cylinder). Record raw encoder readings for all 10 joints and write the zero offsets to config.
   * Pass criterion: re-measured joint angles in the reference pose are within $\pm 0.5^\circ$ of nominal; the forward-kinematics foot position agrees with calipers to within $\pm 3\text{ mm}$ in each axis.
   * Repeat whenever a motor, coupling, or belt is disturbed. Stage 2 §7 (torque vs. gravity model) is the cross-check for this step.
1. **Full-Robot Pure Damping Test ($K_p=0, \tau_{ff}=0$)**: Set local motor damping to $K_d = 0.5\sim 1.0\text{ N}\cdot\text{m}\cdot\text{s/rad}$ and manually move each joint to verify smooth, binding-free motion.
2. **Incremental Gravity Compensation**: Ramp gravity compensation scale $\alpha_g$ from `0.0 -> 0.5 -> 1.0` and observe whether both legs hold their own weight smoothly.
3. **Single-Leg Suspended Impedance & Trajectory Tracking (Test Each Leg Individually)**:
   * Keep the non-tested leg hanging in high-damping mode; fix the virtual base of the tested leg and command a Z-axis sinusoidal foot trajectory (amplitude `0.05m`, frequency `0.5Hz`).
   * **[REVISED]** Set 5-DoF operational-space stiffness and damping. Damping is chosen for $\zeta \approx 0.8\sim1.0$ using $K_d = 2\zeta\sqrt{K_p\, m_{eff}}$, with $m_{eff}$ the operational-space effective mass of the leg at the foot (read from the model; typically $2\sim3\text{ kg}$ for a hanging 5-DoF leg). For $m_{eff} = 2.5\text{ kg}$:
     * X/Y axes: $K_p = 150\sim 250\text{ N/m}$, $K_d = 35\sim 55\text{ N}\cdot\text{s/m}$
     * Z axis: $K_p = 250\sim 400\text{ N/m}$, $K_d = 45\sim 65\text{ N}\cdot\text{s/m}$
     * Foot Pitch: $K_p = 15\sim 30\text{ N}\cdot\text{m/rad}$, $K_d = 1\sim 3\text{ N}\cdot\text{m}\cdot\text{s/rad}$
     * **Foot Roll weight strictly `0`**
     * The original values ($K_d = 15\sim25$ on X/Y) give $\zeta \approx 0.4$ and would fail the overshoot criterion in step 4 by design.
4. **Manual Push Compliance Test** **[REVISED]**: Push and pull the tested foot along X, Y, and Z by roughly 5 cm and release; verify smooth spring-back with overshoot $< 10\%$ of the release deflection (i.e. $< 5\text{ mm}$ for a 5 cm push), settling within 0.5 s, and no high-frequency whining. If overshoot is larger, raise $K_d$ toward the upper end of the range before touching $K_p$.

### 5) Key Inspection Items
* **Motor Temperature & Acoustic Noise**: No high-frequency self-excited whining (if whining occurs, reduce local $K_d$ or lower the velocity low-pass filter cutoff frequency to 30–50Hz).
* **State Estimator Drift**: Keep the torso stationary for 30 seconds; attitude drift must be $< 0.5^\circ$.

### 6) Common Issues
* **48V Overvoltage Fault During Swing Deceleration**: Caused by back-EMF bus pumping; lower trajectory acceleration or check the braking shunt threshold.
* **Ankle or Hip Chatter/Vibration**: Verify that zero tracking weight is assigned to the foot Roll direction.

### 7) Data Analysis
* Compare static suspended **Actual Commanded Torque $\tau_{cmd}$** against **Theoretical Gravity Torque $g(q)$**; if discrepancy exceeds 15%, recalibrate joint zero offsets (step 0) or link masses.

---

## Stage 2.5 (Critical Transition): Virtual-Contact Air Stepping

### 1) Equipment & Facility Preparation
* Keep the robot suspended on the gantry (feet $\ge 20\text{ cm}$ above ground) and raise the power supply current limit to normal operating levels (e.g., 30–40A).

### 2) Test Data & Software Preparation
* Enable the **Air-Stepping Debug Flag** in code:
  1. Force-lock base position $(x,y,z)=(0,0,h_0)$ and linear velocity $(v_x,v_y,v_z)=0$ in the state estimator (retaining real IMU RPY inputs).
  2. Run the gait scheduler normally, but **force `contact = true` for the planned stance leg**, bypassing physical force thresholds.
* **[ADDED] Stance-Leg Wind-Up Protection**: Because the "stance" foot is pushing on nothing while the MPC still sees real torso attitude, the stance leg will accelerate freely toward whatever the MPC asks for. For this stage only:
  * Cap stance-leg joint torques at **30% of $\tau_{max}$** (configurable `air_step_stance_torque_scale`).
  * Clamp MPC desired GRFs to $F_z \le 0.6\,W$ and $|F_x|, |F_y| \le 0.2\,W$.
  * Joint soft limits (Global §4) must abort to Damping Mode if any joint drifts within $5^\circ$ of its limit.
  * Expect the stance leg to drift slowly; it should **not** run away. If a joint reaches the soft limit within 5 s, the attitude-tracking weights in the MPC are too high for air stepping; reduce them for this stage.

### 3) Pre-Commissioning Verification Items
* Confirm `LB + X` smoothly initiates air stepping and `B` immediately reverts to damping mode.

### 4) Commissioning Steps & Parameters
1. Set initial gait period $T = 0.5\text{s}$ (stance 0.28s, swing 0.22s) and swing height $H_{swing} = 0.03\text{m}$.
2. Run dual-leg alternating air stepping continuously for 1 minute to observe coordination.

### 5) Key Inspection Items
* **Phase Transition Smoothness**: Inspect stance-to-swing (unloading) and swing-to-stance (loading) transitions for violent jerks or mechanical clunking.
* **Full-Load Bus & Power Stability**: With all 10 actuators accelerating/decelerating dynamically, verify 48V bus voltage stability and 0 SPI-to-CAN dropped frames. **[REVISED]**

### 6) Common Issues
* **Communication Timeout When Both Legs Move**: SPI-to-CAN bus congestion; balance channel loads or verify `SCHED_FIFO` real-time thread priorities.

### 7) Data Analysis (Core Calibration Step)
* **Calibrate Sensorless Contact Thresholds**: Inspect the virtual $F_z$ curve from `LineFootForceEstimator`; record the peak inertial false force $F_{air, max}$ during swing liftoff (typically 8–15 N) and the swing phase percentage where this peak subsides (typically 40%–50%).
* **[REVISED]** Set Stage 3/4 detector parameters accordingly:
  * **`f_on = max(25.0, F_air_max + 12.0)`** → with the typical $F_{air,max}$ range this yields **25–27 N** (not 30 N; the Stage 3 push test at $> 35\text{ N}$ still clears it with margin).
  * **`f_off = 0.5 * f_on`** (≈ 12–14 N) → hysteresis so the flag does not chatter at touchdown or liftoff.
  * **`min_dwell_ticks = 2`** (10 ms at 200 Hz) → the force must stay beyond the threshold for 2 consecutive ticks before the flag changes in either direction.
  * **`swing_guard_ratio = 0.55`** (masking the first 55% of swing).
  * Record all four values in the log header (Global §3).
* **WARNING**: **Disable the Virtual-Lock Debug Flag and the air-stepping torque caps** before proceeding to Stage 3! **[REVISED]**

---

## Stage 3: Gantry-Assisted Single-Leg Loading & Dual-Leg Standalone Standing

### 1) Equipment & Facility Preparation
* Lay 3–5mm anti-slip rubber matting on the floor; adjust gantry tether height so it goes slightly slack when both feet touch the ground, catching the torso within 5cm of drop. Assign two spotters (one on the E-Stop, one stabilizing against excessive yaw rotation).
* **[ADDED]** A floor scale (0–50 kg, 0.1 kg resolution) under the anti-slip mat for the force-scale calibration in §7.
* **[ADDED]** Brief spotters on Global §6: from this stage on, `B` means the robot is coming down.

### 2) Test Data & Software Preparation
* Restore real state estimation and `PhaseGatedContactDetector` logic.
* Configure dual-leg stance controller ($\mu = 0.4$ conservative friction coefficient, line-foot half-length $l_{half} = 0.045\text{ m}$).

### 3) Pre-Commissioning Verification Items
* **Contact Switch Check**: While suspended, push upward on each foot sole ($> 35\text{ N}$) and verify `contact_state` toggles cleanly to `true` and reverts cleanly to `false` upon release. **[ADDED]** Also apply a slowly varying push around `f_on` and confirm the flag changes at most once per crossing (hysteresis and dwell working).

### 4) Commissioning Steps & Parameters
1. **Gantry-Assisted Single-Leg Weight Bearing (Test Left & Right Separately)**:
   * Lift one leg (suspended with gravity compensation only) and let the other foot contact the ground. Lower the gantry gradually to load the single leg with **50% body weight (150N)**, then **80%–100% body weight (240–300N, tether acting only as lateral anti-tip guard)**.
   * **[ADDED]** Because foot roll is free, the tether **cannot** be fully slack in single-leg stance: it must carry the lateral tipping moment and will therefore also carry a small, unknown vertical load. Treat the single-leg readings as a functional check of ankle clamping and thermal margin, **not** as a force-scale calibration (see §7).
   * Command slight CoM shifts ($\pm 2\text{ cm}$ fore/aft) to verify ankle pitch torque clamping.
2. **Dual-Leg Partial Loading $\rightarrow$ 100% Standalone Standing (WBC Stance Only)**:
   * Place both feet on the ground, slacken the safety tether completely, and hold `LB + A` to stand up smoothly.
3. **Full MPC + WBC Dual-Leg Balance**:
   * Enable full MPC closed-loop control (zero velocity command). After 15 seconds of steady standing, gently push the hip (front, back, left, right) to verify disturbance rejection.

### 5) Key Inspection Items
* **Single-Leg Full-Load Margin**: Hold 100% body weight on one leg for 1 minute; knee/hip pitch motor temperatures must remain $< 65^\circ\text{C}$ with **$\ge 25\%$ peak current headroom**.
* **Line-Foot Anti-Tipping Clamping**: During fore/aft CoM shifts on one leg, $|\tau_y|$ is smoothly clamped within $0.045 F_z$ (~13.5 $\text{N}\cdot\text{m}$ at $F_z = 300\text{ N}$; scale with the actual measured $F_z$) without toe or heel lift-off. **[REVISED]**
* **Dual-Leg Force Distribution**: Left and right $F_z$ each carry $50\% \pm 10\%$ of total weight in quiet standing.

### 6) Common Issues
* **Feet Splaying Outward (Splitting)**: Coded $\mu = 0.4$ exceeds actual rubber mat friction; lower $\mu$ in code to **`0.3 ~ 0.35`**.
* **Continuous Lateral Swaying**: Increase MPC lateral (Y-axis) CoM position/velocity damping weights or verify flat sole contact.

### 7) Data Analysis
* **[REVISED] Calibrate virtual force scale factor $k_{scale}$** in **dual-leg standalone standing (step 2, tether fully slack)**, where the tether genuinely carries nothing:
  * Compare $F_{z,left} + F_{z,right}$ from the estimator against the robot weight (~294 N, or the floor-scale reading if available). If a constant scale error exists (e.g. sum reads 260 N), apply the multiplier (e.g. `1.13`) to the estimator output.
  * Then check the per-foot split against the floor scale with one foot on the scale and one off: each foot's estimate should match the scale to within 10% after scaling.
  * Single-leg-on-tether readings are **not** used for this calibration (see step 1 note).

---

## Stage 4: In-Place Stepping & Slow Walking

### 1) Equipment & Facility Preparation
* Use a mobile caster gantry (or overhead rail) that tracks the robot; strain-relieve and dress trailing power/Ethernet cables with ample slack; clear a 3–5m flat anti-slip walkway.

### 2) Test Data & Software Preparation
* **Early-Contact Coordination**: Ensure that when `PhaseGatedContactDetector` detects early touchdown ($F_z \ge$ `f_on`) in late swing ($s_{swing} \ge 0.55$), **the swing trajectory generator immediately freezes $p_{des}$ and zeroes $\dot{p}_{des}$** to prevent pushing into the ground, while WBC contact weights ramp up over **20–30 ms** to eliminate impact spikes. **[REVISED]** (threshold referenced to the calibrated `f_on`, not a fixed 30 N)
* **[ADDED] Late-Contact (Missed Touchdown) Handling**: If the swing phase reaches $s_{swing} = 1.0$ and `contact_state` is still `false` (foot over a dip, estimator under-reading, or the robot is pitched):
  1. Hold the gait phase of **both** legs (do not start the other leg's swing).
  2. Extend the swing foot straight down at a fixed $\dot{z} = -0.15\text{ m/s}$ with the same operational-space gains, until `contact_state` becomes `true`.
  3. If no contact after **150 ms** (≈ 2 cm of extra travel), or if the foot is more than 3 cm below the stance foot's sole, treat it as a fall risk: abort to Damping Mode (Global §4).
  4. Log every late-contact event with its duration; more than 1 in 20 steps on flat ground means `f_on` or $k_{scale}$ is wrong.

### 3) Pre-Commissioning Verification Items
* From steady dual-leg standing, verify pressing `LB + X` transitions into stepping without severe torso drop or oscillation.

### 4) Commissioning Steps & Parameters
1. **High-Cadence, Low-Clearance In-Place Stepping ($v_x=0, v_y=0, \omega_z=0$)**:
   * Initial parameters: gait period $T = 0.5\text{s}$ (stance 0.28s, swing 0.22s), swing height $H_{swing} = 0.025\text{m}$.
   * Sustain 20+ consecutive steps without significant position drift or attitude divergence.
   * **[ADDED]** Keep $T$ at 0.5 s while tuning. See Stage 1 §4.2: with free foot roll a longer period is less stable laterally, not more.
2. **Incremental Swing Height**: Increase $H_{swing}$ from `0.025m -> 0.04m -> 0.06m` to validate swing tracking and landing compliance.
3. **Slow Forward Walking & In-Place Turning**:
   * Command a slight forward velocity $v_x = 0.05\text{ m/s}$ while walking the gantry alongside, gradually increasing to `0.15 ~ 0.30 m/s`; then test lateral stepping ($v_y = 0.05\text{ m/s}$) and slow yaw turning ($\omega_z = 0.15\text{ rad/s}$).

### 5) Key Inspection Items
* **Touchdown Impact**: No sharp IMU vertical acceleration spikes or loud foot-slap noises upon landing.
* **Single-Leg Stance Sag Prevention**: At swing liftoff, the stance Hip Roll actuator holds the pelvis level, keeping torso Roll oscillation within $\pm 3^\circ$.

### 6) Common Issues
* **Continuous Forward/Backward Drift During In-Place Stepping**: Static CoM offset mismatch; tune `com_offset_x` in `0.005 m` increments.
* **Diverging Lateral Sway**: Increase Raibert foot-placement lateral velocity feedback gain $k_{v,y}$ or increase MPC torso Roll tracking weight.
* **Toe Scuffing During Swing**: Insufficient stance-leg vertical stiffness causing torso sag; increase stance-leg Z-axis position/force tracking weights.
* **[ADDED] Contact Flag Chatter at Touchdown**: Flag toggles several times within one landing; raise `f_on - f_off` gap or `min_dwell_ticks` (3 = 15 ms) before touching `swing_guard_ratio`.

### 7) Data Analysis
* Overlay **Planned Gait Phase**, **`PhaseGatedContactDetector` Flag**, **Estimated $F_z$**, **Swing Foot Height $z_{foot}$**, and **Torso Roll/Pitch** on a shared timeline:
  * Confirm `contact_state` transitions to `true` strictly between `55%` and `100%` of swing phase (if it triggers immediately at `55%`, liftoff inertia is not fully masked—increase `swing_guard_ratio` to `0.62`).
  * Inspect actuator torque curves at phase transitions; if spikes appear, extend the WBC contact weight ramp duration (e.g., from 20ms to 35ms).
  * **[ADDED]** Count late-contact events (Stage 4 §2) and abort events (Global §4) per 100 steps; both should be zero on the flat walkway before increasing speed.
