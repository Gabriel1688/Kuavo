# Tasks

## 1. Prerequisites outside this change

- [ ] 1.1 Archive `one-tick-leg-control-canfd` so the `leg-control-tick` and `hardware-free-can-simulation` main specs exist for the modified requirements here. Verify: `openspec list --specs` lists both.
- [ ] 1.2 Controller_Bip change published: v8 `mercury_shm.h` (fields of design D6, D7 plus `frame_tick_seq`, `SHM_VERSION 8`) at a commit to pin, controller grid wake and futex check, ShmPlant wake, `shm_inspect` and `shm_test_producer` at v8. Record the commit hash in design.md Open Questions. Verify: `shm_test_producer` from that build creates a segment reporting version 8.

## 2. Header sourcing

- [ ] 2.1 `CMakeLists.txt`: `FetchContent_Declare` of the Controller_Bip repository at the pinned commit from 1.2, include directory pointing at its header; delete `include/mercury_shm.h`. Verify: a fresh configure fetches once, `grep -rn mercury_shm.h include/` is empty, full build has 0 errors, `test_shm_lifecycle` and `mercury_controller` compile at v8.
- [ ] 2.2 `tools/mercury_controller.cpp`, `tools/test_shm_lifecycle.cpp`: write and check the v8 fields the bench producer must provide (counter, timestamps) so the lifecycle test still drives a consumer. Verify: `test_shm_lifecycle` passes against the bench producer.

## 3. Scheduler

- [ ] 3.1 `lib/robot/ControlTick.cpp`: first `next = (now / period + 1) * period`; overrun re-base to the next grid point instead of `t1 + period`; pass the grid time into `tickStep` unchanged as `tickStartNs`. Verify: `test_control_tick` gains a section asserting every scheduled wake is a multiple of the period and passes.
- [ ] 3.2 `lib/robot/ControlTick.{h,cpp}`: `setTickEpilogue(std::function<void(uint64_t gridNs)>)`, called once per tick after the last member stepped, before the overrun check. Verify: a `test_control_tick` section counts epilogue calls equal to ticks and sees them after the last member's step in every tick.

## 4. Legs

- [ ] 4.1 `src/subsystems/Legged.cpp`: reorder to validate, sample, publish, read command, dispatch; keep `controller_duration_us` over the whole step. Verify: `test_canbus_faults` and the fault scenarios still pass; the stage timestamp precedes the first command frame in a `candump -t a` capture.
- [ ] 4.2 `src/subsystems/Legged.cpp`: write `cmd_sequence_applied` (0 when disabled or stale) and `replies_mask` (bit i when the motor's last update is newer than the previous dispatch time) into the staging block; count repeats, skips, late commands (from `frame_tick_seq`) and incomplete exchanges; add them to the per-second `[legs]` log line. Verify: against `shm_test_producer` at v8 the applied sequence increases by one per tick and all four counters read 0 over 60 s.

## 5. Robot and configuration

- [ ] 5.1 `lib/common/Config.{h,cpp}`, `config/config.yaml`: `control.wake_controller` (default true); `imu.rate_hz` 500; `control.leg_hz` comment states that only 400 passes the attach guard against the shipped controller. Verify: the config dumper prints the new key and the default, and the strict range check is unchanged.
- [ ] 5.2 `src/Robot.cpp`: install the epilogue at attach (store `leg_tick_ns`, `leg_wake_ns`, `fetch_add` on `leg_tick_seq`, `FUTEX_WAKE` unless `wake_controller` is false); remove it at detach before the tick stops. Verify: `shm_inspect` shows the counter advancing by one per tick and the wake offset distribution while Kuavo runs.
- [ ] 5.3 `src/Robot.cpp`: replace `checkRate` warn-once with the refusal of design D4: error naming both rates, both legs held disabled, tick and staging continue. Verify: `test_canbus_faults` section 6d becomes "mismatch refuses enable" and passes; a Kuavo run against a producer publishing 200 logs the error once and never enables.

## 6. IMU rate

- [ ] 6.1 `tools/imuSimulator.cpp` default 500, `services/imu-simulator` and `imu-simulator.service` flag 500, plan and installation figures 750 to 1500 frames per second. Verify: `candump can1` shows 1500 frames per second and the `[imu]` log reports 500 cycles per second with 0 drops.

## 7. Documentation

- [ ] 7.1 `doc/tech-debt.md` TD-004: note that D13 is retired and FD is required; archived `one-tick-leg-control-canfd` design: D12 superseded by this change, D13 retired (a dated note, not a rewrite); `doc/refactor/CAN-over-SPI/plan.md` sections 3 and 7 and `doc/thread_model_and_scheduling.md`: tick grid, epilogue, v8 fields. Verify: `grep -n 'D13' doc/tech-debt.md` shows the retirement note.

## 8. Verification on this VM (logic)

- [ ] 8.1 60 s hardware-free run with the simulators and the v8 controller: applied sequence +1 per tick, repeats 0, skips 0, late commands 0, incomplete exchanges 0 apart from events both logs attribute to a VM pause; header counter equals ticks minus overruns. Record under plan 7.5.
- [ ] 8.2 Fault injection: SIGSTOP the controller 100 ms, expect repeat counts, heartbeat disable, counters stop after SIGCONT; SIGSTOP Kuavo 100 ms, expect the controller's late-frame counter to rise and recover without restart. Record under plan 7.5.

## 9. Verification on the Pi (timing, run by the owner)

- [ ] 9.1 Step 0 of the design: 60 s run with the per-tick controller cost in its status line and the `leg_wake_ns - leg_tick_ns` distribution from `shm_inspect`; hand both to the Controller_Bip change to set offset and wait cap. Record the numbers in `doc/kuavo_DracoBip_sync_solution.md` section 6.
- [ ] 9.2 Phase: histogram of controller check time minus `leg_tick_ns` peaks at the offset with p99 under offset plus 100 us and no second mode; controller syscalls per tick 0 in steady state (`perf stat -e raw_syscalls:sys_enter`); overruns 0 both sides. Record under plan 7.5.
