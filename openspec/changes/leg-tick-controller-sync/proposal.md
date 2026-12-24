# Proposal

## Why

The leg tick and the controller both run at 400 Hz on the Pi but on unrelated phases, so the age of the joint data the controller computes on wanders over a full period and a command is periodically dispatched twice while the next is skipped (Controller_Bip tech_debt 4.4a). Now that one tick drives both legs (`one-tick-leg-control-canfd`), a single publish moment exists per tick and the two loops can be phase-locked on the shared hardware clock with a bounded handshake, as designed in `doc/kuavo_DracoBip_sync_solution.md` (revised 2026-12-23 after review and interview).

## What Changes

- The leg tick wakes on grid points of `CLOCK_MONOTONIC` (multiples of the period) instead of a start-relative schedule, and re-bases to the next grid point after an overrun. The controller uses the same grid with a fixed offset, so the phase between the loops is set by the hardware timer, not by start order.
- After both legs have published, a per-tick epilogue installed by the robot writes the grid time and the wake time into the shared-memory header, increments a tick counter, and wakes any futex waiter on that counter. The scheduler itself stays free of the shared-memory layout. (2026-12-24: the hook runs after both legs have published and before either dispatches its command frames, so the controller is woken before the bus work.)
- Each leg samples and publishes before it reads and dispatches the command, records which command sequence it dispatched and which motors replied since the previous dispatch.
- **BREAKING**: shared-memory layout v8. Header gains `leg_tick_seq`, `leg_tick_ns`, `leg_wake_ns`; each motor staging block gains `cmd_sequence_applied` and `replies_mask`; the command gains `frame_tick_seq`. A v7 peer refuses to pair. Struct sizes and existing offsets are unchanged.
- **BREAKING**: a rate mismatch between `control.leg_hz` and the controller's published `control_freq_hz` becomes a refusal to enable the legs instead of a warning. The classic 1 Mbit/s fallback at 200 Hz (archived decision D13) is retired; CAN FD on the motor bus is required.
- `mercury_shm.h` is owned by Controller_Bip from v8 on; Kuavo fetches it at build time from a pinned commit and deletes its own copy.
- IMU rate 500 Hz: `imu.rate_hz`, the IMU simulator default and its unit flag, and the plan's frames-per-second figures.
- Kuavo-side counters in the per-second leg log: late commands, partial exchanges.

Out of scope here and proposed separately from the Controller_Bip repo: the v8 header itself, the controller's grid-aligned wake and futex check, the command tag, the MuJoCo plant's wake, `shm_inspect` and `shm_test_producer`, the IMU integration gating note. Also out of scope: the HAT bench items of TD-004, which this change does not need but which decide whether `replies_mask` ever reports a short exchange.

## Capabilities

### New Capabilities
- `leg-tick-controller-sync`: the per-tick contract between the leg tick and the controller: what the tick publishes when, how the controller is woken, how a dispatched command is tied to the frame it was computed from, and how the layout header is sourced.

### Modified Capabilities
- `leg-control-tick`: pacing becomes grid-aligned on the absolute clock, the late-tick re-base snaps to the grid, and the rate-mismatch scenario changes from a warning to a refusal to enable.
- `hardware-free-can-simulation`: the IMU simulator streams at the hardware rate of 500 Hz on `can1`.

## Impact

- Code: `lib/robot/ControlTick.{h,cpp}` (grid, frame hook between the publish and dispatch phases), `src/subsystems/Legged.cpp` (step order, new fields, counters), `src/Robot.cpp` (frame hook, refusal), `lib/common/Config.{h,cpp}` and `config/config.yaml` (`control.wake_controller`, `imu.rate_hz`), `CMakeLists.txt` (header fetch), `tools/test_shm_lifecycle.cpp`, `tools/mercury_controller.cpp`, `tools/test_control_tick.cpp`, `tools/imuSimulator.cpp`, `services/imu-simulator*`.
- Dependency: Controller_Bip must publish the v8 header at a commit Kuavo can pin before Kuavo builds. Kuavo's build gains a fetch from that repository, as it already has for spdlog, Eigen and libwebsockets.
- Prerequisite in this repo: `one-tick-leg-control-canfd` must be archived first so the `leg-control-tick` main spec exists for the modified requirements to apply to.
- Docs: `doc/tech-debt.md` TD-004, the archived `one-tick-leg-control-canfd` design (D12 superseded, D13 retired), `doc/refactor/CAN-over-SPI/plan.md`, `doc/thread_model_and_scheduling.md`.
- Behaviour on the robot: sense-to-act latency becomes a fixed one period plus exchange time per motor; a late controller is observed and counted instead of silently shifting the phase; a 200 Hz configuration no longer enables the legs against a 400 Hz controller.
