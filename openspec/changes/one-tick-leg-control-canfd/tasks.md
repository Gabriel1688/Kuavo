# Tasks

## 1. Baseline

- [x] 1.1 Record the baseline before any edit: build `Kuavo`, `DamiaoMotorTest`, `DamiaoSimulator` and `test_socketcan_transport` in a fresh build directory, run `test_socketcan_transport` on classic vcan `can0`, and save the 200 Hz hardware-free rehearsal summary (plan 7.5) for the before/after comparison. Verify: all targets build, the test exits 0, the summary is saved under the scratch directory.

## 2. Configuration

- [x] 2.1 Add `control.leg_hz` (default 400, accepted 100..1000, load fails outside the range naming the key), `can.buses[].fd` (default false), and remove `motor.max_can_device` from `Config.h`, `Config.cpp` and `config.yaml`. Rename `scheduling.threads` entries `left` and `right` to one `legs` entry. Set the committed topology: bus 0 `can0 fd: true`, bus 1 `can1`, both legs `server_id: 0`, `imu.interface: can1`. Update the comments in `config.yaml` and in `include/mercury_shm.h` (stage blocks: "leg tick, control.leg_hz"). Verify: the config dumper from the previous change prints the new keys, `leg_hz: 50` and `2000` are refused with the key named, and no source file references `maxCanDevice`.

## 3. Leg control tick

- [x] 3.1 Add `lib/robot/ControlTick.{h,cpp}`: period from `control.leg_hz`, ordered member list, thread `legs` through `rt::applyThreadConfig`, `clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME)` pacing, overrun counter and worst lateness, per-second log line with per-member step duration. Verify: a unit test runs a tick with two counting members for 2 s at 400 Hz and checks order (left before right every tick), mean interval within 1 % of 2500 µs, and no alternating 2/3 ms pattern.
- [x] 3.2 In `ControlledSubsystemBase`: add `attachTo(ControlTick&)` that suppresses the per-subsystem thread, split `Run()` into `drainMessages()` and `stepIfRunnable()` that the tick calls, keep `pause()`/`resume()` semantics per subsystem, replace the `poll()` sleep in the standalone `Run()` with the same absolute-time sleep, and delete `PERIOD_NS`. Verify: a paused member is skipped while the other still steps; the standalone path still works for a subsystem not attached to any tick.
- [x] 3.3 In `Robot`/`RobotBase`: create one `ControlTick`, attach `leftLeg` then `rightLeg`, start it where the two `startThread()` calls were, stop it before the buses close. In `Legged`: take the bus from the leg's `server_id`, and record the step's own duration in `controller_duration_us` and the tick interval in `controller_interval_us`. Verify: `ps -T -p $(pidof Kuavo)` shows `legs` and no `left`/`right`; `shm_inspect` shows both stage sequences within one of each other while running.
- [x] 3.4 Tick-level bus check and rate check: once per tick read the motor bus state and, on `BUS_OFF`, call both legs' disable path with a `BUS_OFF` reason (logged once per leg), leaving re-enable to the operator; at attach, compare `control.leg_hz` with the controller's published rate and warn once on mismatch. Verify: `test_canbus_faults` extended with a synthetic bus-off on the shared bus shows both legs disabled in the same tick and still disabled after the bus returns to OK; starting with `leg_hz: 200` against the 400 Hz controller logs exactly one warning and runs.

## 4. CAN FD motor bus

- [x] 4.1 `SocketCanTransport` FD mode behind the per-bus flag: `CAN_RAW_FD_FRAMES`, MTU check at open (fail with interface and expected 72 named), `canfd_frame` send with `CANFD_BRS` and `len 8`, receive into a `canfd_frame` buffer accepting 16- and 72-byte reads, payloads longer than 8 truncated and counted. Verify: `test_socketcan_transport` gains an FD run on `can0` (MTU 72) and a check that opening FD on a 16-byte MTU interface fails; both pass, the classic run still passes on `can1`.
- [x] 4.2 `CANAPI.cpp`: build the device-to-bus table from `motor.legs[].server_id` and `device_ids`, use it in the four send paths and for the accept filter (reply ids of the bus's devices plus `0x7FF`); `RobotBase.cpp` initialises only buses present in the table. Verify: with both legs on bus 0, `candump can0` shows ids 1..10 and 0x11..0x1A, `ss -f can` or `/proc/net/can/rcvlist_fil` shows no motor socket on `can1`, and an injected `0x515` on `can0` is not delivered to the motor layer (fault test extended).
- [x] 4.3 `DamiaoSimulator`: query the interface MTU at open; on 72 enable `CAN_RAW_FD_FRAMES` and answer with FD frames with BRS, otherwise classic. Verify: on FD vcan `candump can0` shows the simulator's replies with the FD and BRS markers and 8 bytes; on a classic vcan the replies are classic.

## 5. Units and link bring-up

- [x] 5.1 `services/can-interfaces`: `KUAVO_CAN_FD_IFACES` (default `can0`) and `KUAVO_CAN_DBITRATE` (default 5000000); FD interfaces get `fd on dbitrate`, others classic; `txqueuelen 32` for all; unit description updated. `services/vcan-interfaces.service`: `KUAVO_VCAN_FD_IFACES` (default `can0`) set to `mtu 72` before up. Verify: `sh -n` on the wrapper; on this VM, after recreating the vcan devices through the unit's command line, `ip link show can0` reports `mtu 72` and `can1` `mtu 16`.
- [x] 5.2 Move `damiao-simulator-right.service` to `can0` and `imu-simulator.service` to `can1`; update descriptions and the drop-in comments. Verify: `systemd-analyze verify` on the three units; `candump can1` shows only `0x515`..`0x517` with all three simulators running.

## 6. Hardware-free rehearsal at 400 Hz

- [x] 6.1 Rebuild `../IJRR_WBLC_DracoBip` if its binaries are older than its tree, start `dracobip_service`, the three simulators on FD `can0` / classic `can1`, and `Robot` with the committed config; enable both legs through the committed DS packet; run 60 s. Pass bar: zero kernel drops on both buses (`ip -s link`, `[can]` counters), all 10 motors answering every tick, both stage sequences advancing together, tick overruns and any stale events recorded with their count and attributed to VM scheduling where `candump` shows the reply arrived. Record the result under plan 7.5 next to the 200 Hz run. Verify: the recorded summary names the leg rate, the FD mode, drops, overruns, worst lateness and stale count.

## 7. Documentation

- [x] 7.1 Rewrite plan sections 3.2 and 3.3 for the FD single motor bus and the IMU bus (frame time table, 400 Hz utilisation, SPI object sizes), add the FD ring-size note to `doc/spi_dma_settings.md`, update the simulator and hardware-free sections of `doc/installation.md` including the two-key fallback block (same wiring, `fd: false`, `leg_hz: 200`) and the prerequisite that the motors' `can_br` is set to the FD rate with Damiao's PC tool, update TD-004 (items 1 and 3 narrowed to the HAT, thread layout and safety model recorded), and add the "blind on the FD bus" line to `tools/canbed_probe/README.md` and to the `canbed-probe-capture` proposal. Verify: `grep -n 'can1' doc/installation.md` shows the IMU on `can1` and no leg on it; `openspec validate --all` passes.

## 8. Validation

- [x] 8.1 `openspec validate one-tick-leg-control-canfd --strict`; every scenario of the three delta specs is covered by a verification above or by the rehearsal in 6.1; the TD-004 bench items remain open and are the gate for the first hardware run.
