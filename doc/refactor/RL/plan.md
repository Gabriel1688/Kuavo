# PoC plan: RL locomotion policy on the Kuavo controller core

Status: proposal, 2026-12-13. Companion to `doc/refactor/CAN-over-SPI/plan.md`,
whose section 6 reserves CPU 1 of the Raspberry Pi 4 for `mercury_controller`.
This plan puts a learned locomotion policy inside that process, on that core.

## 1. Goal

Run a reinforcement-learning locomotion policy for the 12-joint Kuavo legs on
the Pi, inside `mercury_controller`, at 50 Hz policy rate with the existing
200 Hz MIT command loop, and prove it in three steps: standing on the stand,
standing on the ground, slow walking from the DriverStation joystick.

Constraints that shape everything below:

- **No ROS and no Python on the robot.** The runtime is C++ in the existing
  process. Python is used only offline, on a training workstation, to train the
  policy and to export it to a plain binary file that the C++ runtime loads.
- **CPU 1 only.** The controller already runs there alone at FIFO 84 with a
  wake-up p99 under 20 µs and max 109 µs under load (CAN plan, 6.5). The
  policy must fit inside the 5 ms period with the rest of the loop, leaving
  the sensor read, command write and safety checks untouched.
- **Existing interfaces stay.** The policy reads `SensorData` and writes
  `Command` through the shared-memory segment (`include/mercury_shm.h`), so
  `Kuavo`, the legs, the Composer and the CAN layer need no change for the
  policy itself. One addition is needed: a user-command block (section 4.6).

## 2. Reference: MEVITA (haraduka/mevita, MIT licence)

MEVITA is an open-source 10-joint biped (5 per leg, no ankle roll) with
T-MOTOR AK actuators in MIT mode on two CAN-USB adapters, a Livox Mid-360 whose
IMU drives the controller, and a Jetson Orin Nano running a Python 3 / ROS 1
node that executes a TorchScript policy on the CPU. What carries over, and what
does not:

| Topic | MEVITA | Kuavo PoC |
|---|---|---|
| Joints | 10 (hip Y-R-P, knee P, ankle P) | 12 (6 per leg, DM8009, device IDs 1 to 6 left, 7 to 12 right) |
| Actuator command | MIT: p, v = 0, kp, kd, tau = 0 | same; `Command` already carries jpos, jvel, kp, kd, jtorque per joint |
| Policy rate / command rate | 50 Hz / 200 Hz CAN thread resending the last target (decimation 4) | 50 Hz / 200 Hz: the existing loop runs the policy every 4th cycle |
| Observation (30) | gyro × 0.25 (3), projected gravity (3), command × [2, 2, 0.25] (3), (q − q0) × 1 (10), dq × 0.05 (10), standing flag (1); clip ±100 | same structure sized for 12 joints, plus last action (12): 46 values (section 4.2) |
| Action | target = default + 0.2 × action, clip ±100 | target = default + scale × action, scale from training, plus rate and range clamps (4.3) |
| PD gains | Kp [70, 100, 100, 100, 30], Kd [2, 3, 3, 3, 0.5] per leg | per-joint from the training config; Damiao MIT accepts Kp 0 to 500, Kd 0 to 5 |
| Attitude | quaternion from the Livox IMU | the LPMS-IG1 streams gyro and acceleration only (3 frames at 250 Hz); projected gravity comes from an onboard attitude filter (4.4) |
| Compute | Jetson Orin Nano, PyTorch on CPU | Cortex-A72 at 1.5 GHz, NEON; plain C++ MLP with Eigen (4.5) |
| Middleware | ROS 1 topics, rospy, Python | none; shared memory and the existing DriverStation packet over MQTT |
| State machine | STANDBY → STANDBY2 → STANDUP (1 s ramp) → WALK; gains ramp 0 to full in 3 s | same shape (4.7) |
| Safety | zero gains on missing or stale IMU (> 0.1 s) or tilt (R[2][2] < 0.6); temperature cut-off at 80 °C; URDF joint limits clamp the reference | same checks plus the existing heartbeat and staleness logic of `Legged`, `controller_emergency_stop`, action rate limit, torque clamp (section 5) |
| Training | IsaacGym / legged_gym fork, randomised mass, inertia, CoM, friction and command latency; MuJoCo sim-to-sim before the robot | same approach, offline (section 6) |

The MEVITA facts above come from `scripts/mevita_main.py`, `scripts/parameters.py`,
`scripts/mevita_utils.py` and the paper (arXiv 2508.17684). The network layer
sizes and the algorithm are not stated in that repository; legged_gym's default
is PPO with a [512, 256, 128] ELU actor, which is what section 4.5 budgets for.

## 3. Facts about the Kuavo side that the plan relies on

- `mercury_controller` (`tools/mercury_controller.cpp`) owns the shared-memory
  segment, runs a 200 Hz `clock_nanosleep` loop pinned to CPU 1 at FIFO 84,
  reads the composed `SensorData` double buffer, writes the `Command` double
  buffer and the heartbeat, and today generates a sinusoidal test trajectory
  with Kp 50 and Kd 1 on every joint.
- `SensorData` carries `imu_ang_vel[3]`, `imu_acc[3]` (and `imu_inc[3]`, not
  produced by the 3-frame IMU mode), `joint_jpos[12]`, `joint_jvel[12]`,
  `jtorque[12]`, per-source timestamps and sequence numbers. There is no
  attitude quaternion.
- `Legged::controllerPeriodic` sends `cmd.kp/kd/jpos_cmd/jvel_cmd/jtorque_cmd`
  as one MIT frame per joint per 5 ms cycle and skips joints with
  `enabled == 0`. It disables the motors on a stale controller heartbeat
  (100 ms), on `emergency_stop`, and on CAN bus-off.
- Protocol ranges in `mercury_shm.h`: P_MAX 12.5 rad, V_MAX 45 rad/s,
  T_MAX 18 N·m. `doc/IPC_communication_protection.md` quotes DM8009 at ±54 N·m;
  which value the motors are configured with must be read back (RID 23, TMAX)
  before any torque-related clamp is trusted.
- The Pi has Eigen 3.4 (system package and the build's own FetchContent copy),
  g++ 14, no ONNX Runtime, no libtorch. 8 GB RAM. `libMercury_Controller.so`
  and the DynaCoRE libraries (RBDL, URDF, filters) are installed in
  `/usr/local/lib`, so a model-based controller exists as a comparison path.
- Joint names, axis conventions, zero offsets and travel limits of the 12
  joints are not written down in the repository (only device IDs and the
  DM8009 type in `config/config.yaml`). No URDF of Kuavo is in the repository.

## 4. Design

### 4.1 Where the policy runs

Inside `mercury_controller`, in the existing loop, on CPU 1. Every cycle
(200 Hz) the loop reads `SensorData`, updates the attitude filter, applies
safety checks and writes the `Command`. Every fourth cycle (50 Hz) it also
builds the observation, runs the network and updates the joint targets. Between
policy ticks the same target is resent, as MEVITA's CAN thread does.

Why not a separate thread or process: the loop already has the timing budget,
the core and the priority; a second RT thread on CPU 1 would only add a
hand-off. Why not inside `Kuavo`: the leg threads are I/O schedulers on CPU 2
and the Composer is their consumer; the policy belongs with the controller
that the heartbeat protects.

New code lives in `lib/policy/` and is linked into the controller:

| File | Role |
|---|---|
| `lib/policy/MlpPolicy.h/.cpp` | load a `.kpol` file (4.5), hold the layers as Eigen matrices, `forward(const float* obs, float* act)` with no allocation |
| `lib/policy/AttitudeFilter.h/.cpp` | Mahony complementary filter on gyro and accelerometer, outputs a quaternion and projected gravity |
| `lib/policy/ObservationBuilder.h/.cpp` | `SensorData` + command + last action → scaled, clipped observation vector; owns the per-joint default pose and scales |
| `lib/policy/PolicyRuntime.h/.cpp` | state machine, decimation, action post-processing, safety clamps, produces the `Command` |
| `tools/mercury_controller.cpp` | `-policy FILE` selects the runtime instead of the sinusoid; the periodic line gains `infer_us` |
| `tools/export_policy.py` | offline only: TorchScript or ONNX → `.kpol` plus golden vectors |
| `tools/test_policy_runtime.cpp` | golden-vector check of `MlpPolicy`, attitude filter against the IMU capture, state machine and clamp tests on synthetic `SensorData` |

### 4.2 Observation (46 values, 50 Hz)

| Slice | Source | Scale |
|---|---|---|
| 0..2 base angular velocity | `imu_ang_vel`, rotated into the base frame by the IMU mounting rotation (4.4) | 0.25 |
| 3..5 projected gravity | attitude filter | 1 |
| 6..8 command vx, vy, wz | user-command block (4.6), joystick normalised to [−1, 1] | 2.0, 2.0, 0.25 |
| 9..20 joint position minus default | `joint_jpos` − `q_default` | 1.0 |
| 21..32 joint velocity | `joint_jvel` | 0.05 |
| 33..44 last action | previous network output (zeros at start) | 1 |
| 45 standing flag | 1 if ‖command‖ < 0.03 | 1 |

Clipped to ±100 as in MEVITA. The joint order is the `SensorData` index order
(device ID − 1), and the training environment must use that same order and the
same sign conventions; the mapping table is part of the policy file header so a
mismatch is detected at load time rather than on the robot. The last-action
slice is included because most current biped policies use it; if the trained
policy omits it the header says so and the builder leaves the slice out.

### 4.3 Action to command (every cycle, 200 Hz)

1. `target = q_default + action_scale × action`, with `action_scale` from the
   header (MEVITA uses 0.2 rad per unit).
2. Rate limit: `|target − previous_target| ≤ max_step` per 5 ms (configurable,
   start at 0.05 rad, which is 10 rad/s).
3. Range clamp to the joint travel limits minus a margin (MEVITA uses 0.1 rad).
4. `Command.jpos_cmd = target`, `jvel_cmd = 0`, `jtorque_cmd = 0`,
   `kp/kd = gains × ramp` where `ramp` goes 0 → 1 over 3 s after enable.
5. `enabled = 1` only in states that command the motors.

The policy is trained with the same PD gains, action scale and decimation, so
no gain is changed on the robot without retraining.

### 4.4 Attitude from gyro and accelerometer

The LPMS-IG1 in its current 3-frame mode gives no orientation, so projected
gravity is estimated onboard: a Mahony filter (gain Kp about 1, Ki about 0.01)
integrating `imu_ang_vel` at the IMU rate and correcting toward
`imu_acc` when ‖acc‖ is within 20 percent of 1 g. Its output is the base
quaternion; projected gravity is `R(q)ᵀ · (0, 0, −1)`. The IMU mounting
rotation relative to the base is a 3×3 matrix in the policy header.

The filter is verified offline against `test/LPMS_IG2.csv` on the Pi (the real
device capture): a stationary stretch must converge to gravity within 2 s and
hold within 1 degree; a tilt in the capture must be tracked without lag beyond
one IMU period. If the filter proves insufficient, the fallback is to switch
the IMU to a mode that streams its own quaternion (one more CAN frame per
cycle, about 3 percent of the shared bus) and make the filter optional.

### 4.5 Inference in plain C++

The actor is an MLP; legged_gym's default is 46 → 512 → 256 → 128 → 12 with ELU.
That is about 190 k multiply-adds, or roughly 40 to 150 µs on one Cortex-A72
core at 1.5 GHz in float32 with Eigen's NEON path, well inside the 5 ms period
even if it ran every cycle. No ONNX Runtime or libtorch is needed, which keeps
the controller's dependencies to what the Pi already has.

Policy file `.kpol` (little-endian, written by `tools/export_policy.py`):

| Field | Content |
|---|---|
| magic, version | `KPOL`, 1 |
| joints | 12, with the device-ID order, per-joint `q_default`, `kp`, `kd`, travel limits, sign |
| observation layout | list of (slice name, size, scale) in order; lets the loader refuse a policy whose layout the builder does not know |
| action | `action_scale`, clip, `max_step` |
| imu | mounting rotation 3×3, gyro scale, filter gains |
| layers | count, then per layer: in, out, activation id, row-major float32 weights, biases |
| golden | 8 observation vectors and their expected actions from the Python model |
| crc32 | over everything above |

`MlpPolicy::load` checks magic, version, dimensions, CRC and runs the golden
vectors; any mismatch refuses the policy before the robot is enabled. The
export script is the only Python in the pipeline and never runs on the Pi.

### 4.6 User command path

The controller has no input today except the sensor buffers. The joystick
already reaches `Kuavo` through the DriverStation packet over MQTT. Add to
`SharedMemoryLayout` a `UserCommand` double buffer written by `Robot` each
cycle: `vx, vy, wz` in [−1, 1], `mode` (0 standby, 1 stand, 2 policy),
`deadman` flag and a timestamp. The controller treats a `UserCommand` older
than 200 ms as zero velocity and, after 1 s, as a request to return to the
standing state. This bumps `SHM_VERSION` to 6; both binaries must be rebuilt
together.

### 4.7 State machine

| State | Entered | Commands | Exit |
|---|---|---|---|
| IDLE | start-up, or any fault | `enabled = 0` for all joints | operator sets mode 1 with the robot on the stand and joints near the standby pose |
| STANDBY | mode 1 and every joint within 0.3 rad of the standby pose | hold the measured pose, gains ramp 0 → full over 3 s | ramp done → STAND |
| STAND | | linear interpolation measured pose → `q_default` over 1 s, then hold with the PD only (no network) | mode 2 and a valid attitude → POLICY; mode 0 → ramp gains down → IDLE |
| POLICY | | observation, network at 50 Hz, targets per 4.3 | mode 0 or 1 → back to STAND; any fault → FAULT |
| FAULT | tilt, stale IMU or motors, stale `UserCommand`, policy NaN or clipped output, CAN bus-off | gains to 0 within one cycle, `controller_emergency_stop = true`, log the reason | operator restarts the controller |

The pose checks and ramps mirror MEVITA's STANDBY → STANDBY2 → STANDUP → WALK
sequence and its start-up refusals (temperature, torque, velocity and position
sanity before enabling).

## 5. Safety

- **Attitude**: FAULT when the base z-axis projection drops below 0.6 (about
  53 degrees), when the filter has not converged, or when the IMU data is
  older than 100 ms (sequence unchanged for 20 cycles).
- **Motors**: FAULT when a motor group's sequence stalls for 100 ms, when
  `jtorque` exceeds the configured limit for 3 consecutive cycles, or when the
  measured joint leaves its travel range. The existing `Legged` checks (heartbeat,
  emergency stop, bus-off) stay as the outer layer.
- **Network output**: NaN or any component beyond the clip → FAULT. A hard
  per-cycle rate limit bounds what one bad inference can do.
- **Gain ramps** on every transition into a motor-commanding state; no step
  changes in kp or kd.
- **Operator**: the DriverStation packet's enabled flag and the deadman stay as
  they are; releasing the deadman is mode 0. The physical e-stop and the
  motor power path are outside this plan.
- **First runs** on the stand with the feet off the ground and the gains at
  half of the trained values, then at full gains, before any ground contact.

## 6. Training side (offline, not on the Pi)

Owned by whoever runs the training workstation; the PoC needs these outputs:

1. A URDF (or MJCF) of the Kuavo legs with masses, inertias, joint limits and
   the DM8009 torque and velocity limits as configured on the motors (RID 23
   and 22 read back from each motor). None is in the repository today.
2. An environment in Isaac Lab or a legged_gym fork, as MEVITA did, with the
   observation of 4.2, the action of 4.3, decimation 4 at 200 Hz, the same PD
   gains, and domain randomisation over mass, CoM, friction, motor strength
   and a 10 to 25 ms command latency (two CAN round trips plus the SHM hop).
3. A standing-and-balance task first, then velocity tracking; PPO with the
   default actor.
4. A MuJoCo sim-to-sim check driven by the exported `.kpol` through a small
   C++ harness (MuJoCo has a C API), so that the file the robot loads is the
   file that was checked, not the TorchScript module.
5. `tools/export_policy.py` to write the `.kpol` and the golden vectors.

## 7. Phases and gates

| Phase | Work | Gate |
|---|---|---|
| R0 Infrastructure | `MlpPolicy` + loader + golden test with a random-weight network exported from Python; `AttitudeFilter` + offline test on `test/LPMS_IG2.csv`; `UserCommand` block and `Robot` writer; `-policy` option and `infer_us` in the controller's periodic line | tests pass on the Pi; controller runs on CPU 1 with the policy loaded and mode 0, wake-up p99 unchanged, `infer_us` recorded |
| R1 PD-only standing | STANDBY → STAND with the PD only, against the Damiao simulators on `vcan0`/`vcan1`, then on the robot on the stand | 10 min on the stand at full gains, no FAULT, joint error under 0.05 rad |
| R2 Policy in the loop, no robot | trained standing policy; sim-to-sim in MuJoCo through the C++ harness; on the Pi against the simulators with recorded IMU replay | identical actions to the Python model on the golden set; MuJoCo stands 60 s under pushes; controller cycle max under 1 ms with inference |
| R3 Robot on the stand | POLICY state with feet off the ground, half gains then full gains | no FAULT in 5 min, actions within the rate limit, no motor over 60 °C |
| R4 Ground standing | lowered to the ground, standing policy, gentle pushes | recovers from a 20 N push; 10 min without FAULT |
| R5 Walking | velocity-tracking policy; joystick through `UserCommand`; slow forward and turning | tracks 0.3 m/s within 30 percent; operator can stop into STAND at any time |

R0 and R1 need no training output and can start now. R0 also does not need
the robot. R2 waits for the first trained policy and the URDF.

## 8. Verification on CPU 1

- `infer_us` and the cycle time appear in the controller's periodic line and
  the exit histogram, next to `wake_p99` and `wake_max`; the targets are a
  cycle under 1 ms including inference, and wake-up figures unchanged from the
  CAN plan's 6.5 numbers (p99 under 20 µs, max under 200 µs).
- `perf stat -C 1` during R2 confirms the core stays under 25 percent busy.
- The 6.5 soak script is reused with the policy in STAND and POLICY states
  against the simulators, one hour each.

## 9. Open decisions

1. Joint names, axes, zero offsets, travel limits and the default standing pose
   of the 12 joints. Needed for the URDF, the observation order and the clamps.
2. The DM8009 limits as configured (TMAX 18 or 54 N·m, VMAX) and which torque
   limit the clamp in 5 uses.
3. IMU mounting orientation relative to the base, and whether to keep the
   gyro-and-acceleration mode with the onboard filter or stream the device
   quaternion (one more frame per cycle on the shared bus).
4. Training stack and machine: Isaac Lab versus a legged_gym fork, and who owns
   the URDF.
5. Whether `libMercury_Controller` (DynaCoRE) is wired up as the model-based
   comparison and fallback in STAND, or left out of the PoC.
6. Policy rate 50 Hz versus 100 Hz: the budget allows either; the training
   decimation must match.

## 10. Risks

| Risk | Impact | Mitigation |
|---|---|---|
| Attitude filter drift or lag with the gyro-and-acceleration IMU mode | wrong projected gravity, falls | offline test on the real capture; fallback to the device quaternion (4.4) |
| Joint order or sign mismatch between training and robot | immediate wrong motion | header-encoded order and signs checked at load; R1 PD-only phase shows each joint's direction before any policy runs |
| Sim-to-real gap (latency, motor model) | unstable on hardware although stable in MuJoCo | randomise latency and strength in training; start on the stand at half gains; rate limit |
| Shared-memory version bump | old `Kuavo` with new controller refuses to attach | both rebuilt and installed together; the version check already exists |
| CPU 1 budget | missed 5 ms deadlines | measured in R0 before any policy; the MLP is two orders of magnitude below the budget |
| T_MAX mismatch (18 versus 54 N·m) | torque clamp either useless or over-restrictive | read RID 23 from every motor before R1 |
