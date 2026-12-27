# Controller refactor plan: what to take from the WBLC integration proposal

Status: plan only, nothing implemented. Written 2026-12-25 against
IJRR_WBLC_DracoBip mujoco-sim `2c18509` and Kuavo kuavo_spi `2bc1674`.

Companion documents: `IJRR_WBLC_DracoBip/Kuavo_simulation_plan.md` (the five
simulation stages this plan slots into), `IJRR_WBLC_DracoBip/tech_debt.md`
(items cited as 2.x, 7b.x, 7c.x, 8.x), `IJRR_WBLC_DracoBip/openspec/changes/controller-new-model`
(model as a configurable package), `Kuavo/doc/5dof_linefoot_commissioning_sop.md`
(hardware stages, contact detector, cadence), `Kuavo/doc/tech-debt.md` (TD-001, TD-002).

## 1. Why this document exists

A generic "connect a sensorless biped to IJRR_WBLC" checklist was reviewed on
2026-12-25 against the live code. Most of it either describes work DracoBip
already does (it is itself a 10-joint, 5-DoF-per-leg, line-foot biped), names
classes and variables that do not exist in this framework, or contradicts
decisions already recorded in the companion documents. Three of its ideas are
worth keeping, and the review surfaced a handful of real gaps on the way.

This plan records those items as concrete refactors with a location, a
definition of done and a place in the existing stage order. It is not a new
roadmap: the stage order stays `Kuavo_simulation_plan.md`, the model migration
stays `controller-new-model`, the hardware procedure stays the SOP.

## 2. Review findings that drive the plan

| Proposal said | What the code does | Consequence for this plan |
|---|---|---|
| Use `LineContact` / `BodyContact` for a 5-DoF leg, `SurfaceContact` for 6-DoF | Neither class exists. `SingleContact` (5 rows: Ry, Rz, Fx, Fy, Fz; the roll row is dropped), `DoubleContact`, `FootLinear`, `FootNoYaw` are the contact set; `Uf_` already holds the friction pyramid and the toe/heel tipping rows. Toe 0.07, heel 0.06, mu 0.3 are hard-coded in three files. | No new contact class. Parameterise the geometry (R1). |
| Add fixed `l_foot_contact` links of 1e-4 kg | Contact bodies are `lAnkle` / `rAnkle`; `_find_body_idx` maps only torso and the two ankles. RBDL merges fixed-joint children into the parent. | Foot frame, if added, is zero-mass and comes with `controller-new-model`, not here. |
| `num_q = n_act + 7` with the quaternion in positions 3..6 | `q = [x y z, qx qy qz, 10 joints, qw]`: w is index 16. `_PublishEstimate` and the estimator depend on it. | Any new estimator code uses `dracobip::num_qdot` as the w index. |
| No mention of the root link name | RBDL `urdfreader.cc:152` special-cases `base_link`. TD-002: root is `torso_link`, never `base_link`. | Already enforced by validation layer 1. Nothing to add. |
| Rotate IMU by a fixed matrix inside `StateEstimator.cpp` | Orientation lives in `BasicAccumulation`; the decided design is a fixed `imu` link in the URDF, rotation through the model. | Belongs to `controller-new-model`. Not duplicated here (R5 only references it). |
| Low-pass `curr_jvel_.head(3)` at 25 to 40 Hz | No such member. Base linear velocity is `curr_qdot_.head(3)` = minus the stance-foot velocity; it is not filtered anywhere. | Real gap. R2. |
| Early touchdown at phase > 85 % when `F_z > 0.2 Mg` from `-(J^T)^# tau` | Flags only end swing early after 50 % of swing time (`EndOfPhase`), gated by `contact_switch_check`. Nothing on Kuavo writes the flags. SOP already specifies a phase-gated detector with on/off thresholds and a 2-tick dwell; tech_debt 7b gives the order: kinematic height first, torque projection as confirmation. | Real gap, already designed. R4 implements 7b.1, 7b.2, 7b.4 with SOP parameters, not the proposal's numbers. |
| `W_q_[0..5] = 1`, `W_q_[6..] = 100`, `W_rf_ = 0.1..1` | Members are `W_qddot_` (16), `W_rf_`, `W_xddot_`. Baseline is `W_qddot_` 100 everywhere, `W_rf_` 0.1 to 1.0 with 0.01 on Fz and 5.0 on the lifting foot. It walks in simulation. | Keep the baseline; retune only on the Kuavo model (R6). |
| `_WeightedInverse` threshold 1e-4 | Already the default (`WBC.hpp:68`). | Nothing. |
| Double-support transition 0.12 to 0.18 s | `TEST_walking.yaml` uses 0.03 s. SOP: foot roll is free, so a longer stance makes lateral balance worse. | Rejected. |
| Add `cwiseMax/cwiseMin` torque clamp and a +-25 degree tilt cut-off | `_UpdateTestCommand` already clamps to `trq_max/min` from `INTERFACE_setup.yaml`; the QP carries `tau_min_/tau_max_`. Neither passes NaN safely (tech_debt 2.1, Critical). No tilt cut-off exists. `_SetStopCommand` is a position hold under MIT Kp/Kd, not a damping mode; `turn_off` is whole-robot (2.9). | Real gap. R3. |
| 1 kHz MIT bridge code | The bridge is Kuavo `Legged.cpp` over shared memory v8 at a 400 Hz pipelined tick (`servo_rate = 1/400`). | Rejected. |

## 3. Work items

Each item names the repository, the files, what changes, when it is done, and
the tech-debt entries it closes. Rates are at the 400 Hz servo rate (2.5 ms).

### R1. Contact geometry and friction become parameters

Repo: IJRR_WBLC_DracoBip. Files: `ContactSet/SingleContact.cpp`,
`DoubleContact.cpp`, `FootLinear.cpp`, `FootNoYaw.cpp`; a new
`DracoBipTestConfig/CONTACT.yaml` (or a `contact:` block in the robot package
once `controller-new-model` lands).

- Replace the three hard-coded constants with values read once at construction:
  `toe`, `heel` (metres from the ankle frame along local x), `mu`, and the
  default `max_Fz`. One source for all four contact classes.
- For Kuavo the SOP gives the line foot as a cylinder of 104 mm with 9 mm inset
  each end: `toe = heel = 0.045`. `mu` is unmeasured; start at 0.3 (DracoBip
  value) and record the bench value when the sole material is known.
- Keep the line-foot ("line of contact along local x") convention from the SOP:
  the roll row stays dropped; `Uf_` keeps `|tau_y| <= l_half * F_z`.
- Default `max_Fz` is 1000 N today; tie it to the model instead: `max_Fz =
  k * M * g` with `k` in YAML (SOP sizing suggests 1.5 to 2 for landing peaks).
  Note the mass discrepancy before choosing M: the URDF sums to about 37 kg
  (tech_debt 7b.5a) while the robot is quoted at about 30 kg; weigh the robot
  and reconcile within 3 % as part of `controller-new-model`.

Done when: the four classes contain no numeric geometry literals; a DracoBip
run with `toe 0.07 / heel 0.06 / mu 0.3` reproduces the stage 2 parity logs
(tech_debt 4g tolerances); a Kuavo run reads 0.045 / 0.045.

Closes: new entry (see section 7). Touches: none of 2.x.

### R2. Low-pass on the estimated base linear velocity

Repo: IJRR_WBLC_DracoBip. Files: `DracoBip_StateEstimator.cpp` (`Update`),
`DracoBip_StateProvider`, `INTERFACE_setup.yaml`, data-manager registration.

- Filter `curr_qdot_[0..2]` after it is derived from the stance-foot velocity
  and before `UpdateSystem` and `sp_->Qdot_`. First-order `digital_lp_filter`
  from `Filter/filters.hpp`, one per axis, cut-off `base_vel_lpf_hz` in YAML.
- Default 30 Hz (the proposal's 25 to 40 Hz band is reasonable); at 400 Hz
  that is about 5 ms of group delay. Log both raw and filtered velocity so the
  delay can be seen against the simulator's ground-truth base velocity.
- Reset the filter state on stance-foot switch: the raw signal is
  discontinuous there and a filter that integrates across the switch smears
  the anchor jump into the CoM controller for several ticks.
- Decide, by measurement in stage 3, whether joint velocities from the Damiao
  frames need the same treatment upstream. They are not filtered today either;
  if the motor-side velocity is already smooth the base filter is enough.

Done when: an S5-class scenario (noise and bias on every sensor group) shows
lower high-frequency content in `Qdot_[0..2]` with no increase in CoM tracking
error at the configured cut-off; cut-off 0 disables the filter and reproduces
the current logs bit for bit.

Closes: new entry. Related: 7c.3 (accelerometer correction, separate).

### R3. Safety path: finite-value latch, tilt cut-off, ramp, latching faults

Repo: IJRR_WBLC_DracoBip (`DracoBip_interface.cpp`, `SAFETY.yaml`,
`INTERFACE_setup.yaml`); Kuavo for the `enabled` semantics (8.5).

- **Finite-value latch (2.1).** Before `_UpdateTestCommand`, check every
  command and every estimator output with `std::isfinite`. First failure sets
  `fault_` permanently and the stop command is sent until restart. Comparison
  clamps are kept but no longer trusted for this.
- **Tilt cut-off (new).** From the estimated base quaternion, roll and pitch
  above `max_tilt_rad` (start 0.44 rad, about 25 degrees) latch `fault_`.
  Make the threshold per axis; the line foot tolerates more pitch than roll.
  Evaluate only after the settling window so a hanging robot does not trip it.
- **Define the stop as damping, not hold.** `_SetStopCommand` today holds
  `jpos` with the MIT gains from `LOW_LEVEL_CONFIG.yaml`. Add a `stop_mode`
  with two values: `hold` (current) and `damp` (zero torque, Kp 0, Kd from
  `stop_kd`). Hardware default `damp`; simulation parity runs pin `hold`.
  This needs the per-joint gain fields the SHM command already carries.
- **Torque ramp after init (2.2).** Scale `jtorque_cmd` linearly from 0 over
  `torque_ramp_s` (0.5 s, Mercury's value) after the settling window ends,
  and apply the same ramp to Kp and Kd so the first enabled tick is not a
  step at full gain.
- **Latch the velocity fault (2.5) and zero the velocity target on a position
  clamp (2.6).** Both are two-line changes in `_UpdateTestCommand`.
- **Resolve `enabled = 0` (8.5) and `turn_off` (2.9)** on the Kuavo side:
  read the Damiao `TIMEOUT` register, test on one motor, write the meaning
  into `mercury_shm.h`, then add per-joint enable to the WBC command struct
  (option 1 of 2.9). R3's `damp` mode is only safe once this is known.

Done when: a NaN injected in the simulator's sensor frame produces one stop
command and no non-finite value in the SHM command for the rest of the run; a
scenario that tips the torso past the threshold stops within one tick; the
ramp is visible in the logged `command` vector over the first 0.5 s; the
velocity fault stays latched across ticks.

Closes: 2.1, 2.2, 2.5, 2.6; opens the path to 2.9 and 8.5.

### R4. Software touchdown detection, switchable source

Repo: IJRR_WBLC_DracoBip. Files: `DracoBip_StateEstimator.cpp`, a new
`StateEstimator/ContactDetector.{hpp,cpp}`, `TEST_walking.yaml`
(`contact_source`, thresholds).

- **Kinematic detector (7b.1).** Swing-foot height relative to the stance
  foot from the model, threshold a few millimetres above the sole (includes
  the cylinder radius, SOP stage 1). Flat floor only.
- **Torque confirmation (7b.2).** Project the swing leg's joint torques through
  the foot Jacobian to a vertical force estimate. The SOP's measured false
  force at lift-off in simulation is 8 to 15 N; the proposal's 0.2 Mg (about
  60 N at 30 kg) is a defensible first `f_on`. Use on/off thresholds with
  hysteresis and `min_dwell_ticks` (SOP: 2 at 200 Hz, so 4 at 400 Hz).
- **Phase gate.** Keep the existing half-swing guard in `EndOfPhase`; do not
  move it to 85 %. The SOP's `swing_guard_ratio` is the tunable, calibrated in
  its stage 2.5 air-stepping, where the controller sees the swing-foot force
  curve with no ground.
- **Output (7b.4).** Write the derived flags into `sp_->b_lfoot_contact_` and
  `b_rfoot_contact_`; log flags and the force estimate. `contact_source` in
  YAML selects `software`, `plant` (the simulator's or a future Kuavo sensor,
  7b.7) or `none`.
- Never read `wblc_data_->Fr_` for this (7b.3).

Done when: in the MuJoCo plant with `contact_source: software`, the detector's
truth table against simulated contact shows no false positive inside the
guarded window and touchdown latency under 15 ms (SOP stage 1 criterion);
with `contact_source: plant` the stage 3 logs are unchanged.

Closes: 7b.1, 7b.2, 7b.4. Leaves 7b.5 to 7b.9 (Kuavo sensor) as planned.

### R5. IMU mounting and drift: reference only

Owned by `controller-new-model` (fixed `imu` link, rotation through the model)
and tech_debt 7c.3 (complementary correction, measured with scenario S5).
This plan adds nothing except the requirement that R2 and R4 log in the torso
frame after that rotation, so their thresholds do not move when the mount is
applied.

### R6. Tuning: keep the baseline, retune on the Kuavo model only

Repo: IJRR_WBLC_DracoBip, all `CTRL_*.yaml`, `TEST_walking.yaml`.

- No weight or gain changes on the DracoBip model. The current `W_qddot_`,
  `W_rf_`, `W_xddot_`, `max_rf_z` 400 / `min_rf_z` 0 and transition times are
  the stage 2 to 4 reference and must stay reproducible.
- When the Kuavo model runs (stage 5): record the baseline values into a
  `KUAVO_*` config set, then tune in the SOP's order (hanging joint tracking,
  double-support stand, air stepping, in-place stepping, slow walk). The
  proposal's starting points that survive: knee bend 20 to 30 degrees for the
  stand, `Kd = 2 sqrt(Kp)` for CoM and body tasks, swing-foot `FootTask` Kp
  100 to 200, lift height from 0.04 m. Transition time starts at the current
  0.03 s and is lengthened only with a measured reason.
- Local MIT gains come from `LOW_LEVEL_CONFIG.yaml` (currently the "weak"
  set, Kp 9 to 70, Kd 0.4 to 4) and are already far below pure-PD values;
  the proposal's "20 to 40 % of pure PD" is a sanity check, not a new rule.

Done when: the Kuavo walking run becomes the new baseline in tech_debt.md as
`controller-new-model` already requires.

## 4. Order and gates

| Item | Earliest stage (Kuavo_simulation_plan) | Depends on | Size |
|---|---|---|---|
| R1 contact parameters | now (stage 2 parity must still pass) | nothing | small |
| R3 finite latch, latching faults, clamp fix | now | nothing | small |
| R3 ramp, tilt cut-off, `damp` stop | stage 3 (SHM plant) | 8.5 answered on Kuavo | medium |
| R2 base velocity filter | stage 3 | ground-truth base velocity in the plant log | small |
| R4 software touchdown | stage 3 to 4 | R1 (sole offset), plant contact truth | medium |
| R6 retune | stage 5 | `controller-new-model` merged | large |

R1 and the first half of R3 have no dependencies and can be one OpenSpec change
each. R2 and R4 are estimator work and fit one change together. The second half
of R3 waits on the Kuavo-side answer to 8.5 and is best folded into
`controller-kuavo-interface`.

## 5. Rejected from the proposal

Recorded so they are not reopened without new evidence.

1. A `SurfaceContact` / 6-DoF branch: the robot has no ankle roll.
2. New contact classes: `SingleContact` is already the 5-row line-foot contact.
3. Cloning `RobotSystems/DracoBip` into a `Kuavo` directory with its own
   `Definition.h`: contradicts the data-driven model package in
   `controller-new-model`.
4. Fixed foot links of 1e-4 kg: RBDL merges them; zero mass if ever added.
5. A hard-coded `R_imu_to_pelvis` in the estimator: the mount belongs in the
   URDF `imu` link.
6. `W_qddot_` 1 on the floating base and 100 on joints: untested regression
   from a working baseline.
7. Double-support transition 0.12 to 0.18 s: contradicts the SOP's cadence
   argument for a free-roll foot.
8. Touchdown at phase > 85 %: removes the margin the half-swing guard gives
   against a late false positive.
9. A separate 1 kHz MIT bridge: Kuavo `Legged.cpp` over SHM v8 is the bridge,
   at 400 Hz pipelined.
10. `_WeightedInverse` threshold 1e-4: already the default.

## 6. Open questions

1. Sole friction coefficient for the Kuavo foot material (R1 `mu`).
2. Robot mass: 30 kg quoted, about 37 kg in the URDF (R1 `max_Fz`, R4 `f_on`).
3. What a Damiao motor does when a slot is skipped: holds, free-wheels or
   faults (8.5). Decides whether R3 `damp` is implementable from the WBC.
4. Whether the base velocity filter should reset on stance switch or be fed
   the anchor jump (R2); measure both in stage 3.
5. Tilt thresholds per axis for a line foot (R3); start symmetric at 0.44 rad
   and split after air-stepping data exists.

## 7. Tech-debt entries to add

Append to `IJRR_WBLC_DracoBip/tech_debt.md`, in a new section:

| # | Severity | Repo | Item |
|---|---|---|---|
| 11.1 | Medium | WBC | Contact geometry (toe 0.07, heel 0.06, mu 0.3, max_Fz 1000) is hard-coded in four contact classes; Kuavo needs 0.045 / 0.045 and a model-derived max_Fz. R1. |
| 11.2 | Medium | WBC | Estimated base linear velocity (`curr_qdot_[0..2]`) is the raw stance-foot velocity with no filtering and no reset on stance switch. R2. |
| 11.3 | High | WBC | No torso tilt cut-off; `_SetStopCommand` is a position hold, not damping; no `stop_mode`. R3. |
| 11.4 | Info | Both | The 2026-12-25 review of the external integration proposal: ten items rejected, listed in `Kuavo/doc/controller_refactor_plan.md` section 5. |
