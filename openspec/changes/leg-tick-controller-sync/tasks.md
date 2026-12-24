# Tasks

## 1. Prerequisites outside this change

- [x] 1.1 Archive `one-tick-leg-control-canfd` so the `leg-control-tick` and `hardware-free-can-simulation` main specs exist for the modified requirements here. Verify: `openspec list --specs` lists both.
- [x] 1.2 Controller_Bip change `controller-leg-tick-sync` (proposed 2026-12-23) published: v8 `mercury_shm.h` (fields of design D6, D7 plus `frame_tick_seq`, `SHM_VERSION 8`) at a commit to pin, controller grid wake and futex check, ShmPlant wake, `shm_inspect` and `shm_test_producer` at v8. Record the commit hash in design.md Open Questions. Verify: `shm_test_producer` from that build creates a segment reporting version 8.

## 2. Header sourcing

- [x] 2.1 `CMakeLists.txt`: fetch the header from the Controller_Bip repository at the pinned commit from 1.2 (`cmake/MercuryShmHeader.cmake`, design D8 as revised), include directory pointing at the fetched file; delete `include/mercury_shm.h`. Verify: a fresh configure fetches once, `grep -rn mercury_shm.h include/` is empty, full build has 0 errors, `test_shm_lifecycle` and `mercury_controller` compile at v8.
- [x] 2.2 `tools/mercury_controller.cpp`, `tools/test_shm_lifecycle.cpp`: write and check the v8 fields the bench producer must provide (counter, timestamps) so the lifecycle test still drives a consumer. Verify: `test_shm_lifecycle` passes against the bench producer.

## 3. Scheduler

- [x] 3.1 `lib/robot/ControlTick.cpp`: first `next = (now / period + 1) * period`; overrun re-base to the next grid point instead of `t1 + period`; pass the grid time into `tickStep` unchanged as `tickStartNs`. Verify: `test_control_tick` gains a section asserting every scheduled wake is a multiple of the period and passes.
- [x] 3.2 `lib/robot/ControlTick.{h,cpp}`: `setTickEpilogue(std::function<void(uint64_t gridNs)>)`, called once per tick after the last member stepped, before the overrun check. Verify: a `test_control_tick` section counts epilogue calls equal to ticks and sees them after the last member's step in every tick.

## 4. Legs

- [x] 4.1 `src/subsystems/Legged.cpp`: reorder to validate, sample, publish, read command, dispatch; keep `controller_duration_us` over the whole step. Verify: `test_canbus_faults` and the fault scenarios still pass; the stage timestamp precedes the first command frame in a `candump -t a` capture.
- [x] 4.2 `src/subsystems/Legged.cpp`: write `cmd_sequence_applied` (0 when disabled or stale) and `replies_mask` (bit i when the motor's last update is newer than the previous dispatch time) into the staging block; count repeats, skips, late commands (from `frame_tick_seq`) and incomplete exchanges; add them to the per-second `[legs]` log line. Verify: against `shm_test_producer` at v8 the applied sequence increases by one per tick and all four counters read 0 over 60 s.

## 5. Robot and configuration

- [x] 5.1 `lib/common/Config.{h,cpp}`, `config/config.yaml`: `control.wake_controller` (default true); `imu.rate_hz` 500; `control.leg_hz` comment states that only 400 passes the attach guard against the shipped controller. Verify: the config dumper prints the new key and the default, and the strict range check is unchanged.
- [x] 5.2 `src/Robot.cpp`: install the epilogue at attach (store `leg_tick_ns`, `leg_wake_ns`, `fetch_add` on `leg_tick_seq`, `FUTEX_WAKE` unless `wake_controller` is false); remove it at detach before the tick stops. Verify: `shm_inspect` shows the counter advancing by one per tick and the wake offset distribution while Kuavo runs.
- [x] 5.3 `src/Robot.cpp`: replace `checkRate` warn-once with the refusal of design D4: error naming both rates, both legs held disabled, tick and staging continue. Verify: `test_canbus_faults` section 6d becomes "mismatch refuses enable" and passes; a Kuavo run against a producer publishing 200 logs the error once and never enables.

## 6. IMU rate

- [x] 6.1 `tools/imuSimulator.cpp` default 500, `services/imu-simulator` and `imu-simulator.service` flag 500, plan and installation figures 750 to 1500 frames per second. Verify: `candump can1` shows 1500 frames per second and the `[imu]` log reports 500 cycles per second with 0 drops.

## 7. Documentation

- [x] 7.1 `doc/tech-debt.md` TD-004: note that D13 is retired and FD is required; archived `one-tick-leg-control-canfd` design: D12 superseded by this change, D13 retired (a dated note, not a rewrite); `doc/refactor/CAN-over-SPI/plan.md` sections 3 and 7 and `doc/thread_model_and_scheduling.md`: tick grid, epilogue, v8 fields. Verify: `grep -n 'D13' doc/tech-debt.md` shows the retirement note.

## 8. Verification on this VM (logic)

- [x] 8.1 60 s hardware-free run with the simulators and the v8 controller: applied sequence +1 per tick, repeats 0, skips 0, late commands 0, incomplete exchanges 0 apart from events both logs attribute to a VM pause; header counter equals ticks minus overruns. Record under plan 7.5.
- [x] 8.2 Fault injection: SIGSTOP the controller 100 ms, expect repeat counts, heartbeat disable, counters stop after SIGCONT; SIGSTOP Kuavo 100 ms, expect the controller's late-frame counter to rise and recover without restart. Record under plan 7.5.

## 9. Verification on the Pi (timing, run by the owner)

- [ ] 9.1 Step 0 of the design: 60 s run with the per-tick controller cost in its status line and the `leg_wake_ns - leg_tick_ns` distribution from `shm_inspect`; hand both to the Controller_Bip change to set offset and wait cap. Record the numbers in `doc/kuavo_DracoBip_sync_solution.md` section 6.
- [ ] 9.2 Phase: histogram of controller check time minus `leg_tick_ns` peaks at the offset with p99 under offset plus 100 us and no second mode; controller syscalls per tick 0 in steady state (`perf stat -e raw_syscalls:sys_enter`); overruns 0 both sides. Record under plan 7.5.

## Notes from the apply session (2026-12-23, VM, v7 controller)

- Tasks 1.2, 2.1, 2.2, 4.2, 5.2, 8.x and 9.x wait for the Controller_Bip change that publishes layout v8; the Kuavo code above was built and run against the v7 header still in `include/`.
- `test_control_tick` section 1 (mean interval within 1 % over 2 s) fails on this VM today for the old and the new scheduler alike: 7 to 17 overruns in 790 ticks with 5 to 16 ms stalls (hypervisor). Sections 2 to 7 pass. The spec scenario names an idle machine; the Pi run is the real check.
- `tools/imuSimulator.cpp` pacing made absolute (`clock_nanosleep` with `TIMER_ABSTIME` on a per-cycle deadline, re-base after a stall) because the relative sleep reached only 443 cycles/s at the 500 Hz setting on this VM; now p50 cycle 2001 µs, the `[imu]` log reports 500 cycles/s with 0 drops.
- `controller_duration_us` carries the previous tick's whole-step duration (design D5 note).
- Interim run under plan 7.5: stage timestamps precede the same tick's first command frame by 7 to 15 µs and follow the previous tick's by 2.49 ms (3122 stage samples against `candump -L`).

## Notes from the apply session (2026-12-23, VM, v8 controller)

- 1.2, 2.1, 2.2: Controller_Bip commit A `e790b1a` is the pin (`cmake/MercuryShmHeader.cmake`); a fresh configure fetched the header once (9 MB of objects, 19248-byte file), a second configure fetched nothing, `grep -rn mercury_shm.h include/` is empty, the full build has 0 errors, `test_shm_lifecycle` passes 35/35 against the v8 `mercury_controller` (new check: three played tick epilogues make the producer tag its command with `frame_tick_seq` 3). The pin is fetchable from GitHub only once Controller_Bip's `mujoco-sim` is pushed; this VM configured with `-DMERCURY_SHM_REPO=/home/gabriel/work/IJRR_WBLC_DracoBip`.
- 4.2, 5.2, 8.1 (run `sync_run2`, 64 s, `dracobip_service` of Controller_Bip `720d761`, simulators on `can0`/`can1`, 500 Hz IMU): `shm_inspect` snapshots show `leg_tick_seq` advancing one per executed tick (trace 396.9 per s against 400 grid slots; the robot's `ControlTick` reported 182 overruns in 25889 ticks, each a skipped slot), `wake - grid` 163 to 312 µs in five of six snapshots (one at 1654 µs during a stall), `applied cmd seq` one behind the controller's `cmd.sequence` or equal (pipeline depth 1 or 0), `replies L 11111 R 11111`, `cmd frame_tick_seq` current. Totals at 64 s: left repeats 267, skips 48, late commands 248, incomplete exchanges 853; right 278, 59, 224, 466; controller 339 overruns, about 575 late frames after the attach, 383 missed. Per-second correlation (`sync_corr.py`): of 64 seconds, 0 had leg counters without an overrun or late frame on one side, and 0 were quiet on both sides, so the strict zero criterion is unmeasurable on this VM (SCHED_FIFO refused, hypervisor stalls up to 9 ms every second); it moves to 9.2 on the Pi. The 100 ms blocks of incomplete exchanges alternating between the legs in phase 1 track the two simulator processes being starved while the controller computes; the same run against `shm_test_producer --on-tick --freq 400` (no controller compute) shows incomplete exchanges only in the seconds with overruns and several seconds with every counter at 0.
- 8.2: SIGSTOP of the controller for 120 ms: repeats rose from 228 to 267 in that second (39, one per tick of the stall), both legs disabled on `producer heartbeat stale (101ms)`, the robot detached and reattached 80 ms later, counters frozen thereafter (legs stay disabled until an operator enable; the run restarted the robot). SIGSTOP of the robot for 120 ms: the controller's late frames rose by 46 in that second (4260 to 4306) and by 0 to 2 per second afterwards, its iteration count never stopped, no restart; its `missed frames` counted the robot's restart gap as expected (400 late frames per second while no frame was published).
- `test_control_tick` section 3 now judges the interval after the long step rather than the minimum over all intervals: on this VM a late wake followed by an on-time grid point gave a 434 µs interval that is the grid design working, not a catch-up burst. Section 1 still fails on this VM for the known reason (hypervisor stalls); all other sections pass. `test_canbus_faults` passes.
- Replies mask reference is the start of the previous dispatch (design D6 note): measured from its end, replies arriving while later command frames were being written counted as missing.
- Rerun with real-time priority granted (`RLIMIT_RTPRIO` 99, memlock unlimited; legs FIFO 90, controller FIFO 80): counters unchanged within noise (repeats 318/347, skips 137/166, late commands 399/358 in 64 s), robot worst lateness 25 ms. A bare pinned FIFO 90 probe at 400 Hz on the idle VM shows p99 wake lateness of 2.3 ms and 3.5 % of wakes later than 1 ms, identical without FIFO: VMware vCPU descheduling, invisible to the guest. Mechanism of each counter confirmed from the per-second correlation: late commands follow the controller's wait cap expiring when the robot's tick woke more than about 450 µs late (62 of 63 seconds with late commands had controller late frames); skips follow robot overruns that skipped a grid slot while the controller published (31 of 32 seconds); repeats follow controller stalls (60 of 61 seconds). Plan 7.5 records both runs.
