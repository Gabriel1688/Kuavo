# Proposal

## Why

The DracoBip controller has run at 400 Hz since 2026-12-20, but the two leg threads in Kuavo still tick at 200 Hz (`ControlledSubsystemBase.h`, `PERIOD_NS` 5 ms), so the controller computes on a repeated leg sample every other cycle and the sensor-to-actuator chain is about 13 ms worst case. Raising the legs to 400 Hz on today's layout (5 motors per classic 1 Mbit/s bus, IMU sharing `can0`) leaves 0.1 to 0.8 ms of slack per 2.5 ms tick on `can0`, which is why the rate was lowered to 200 Hz on 2026-12-12 (plan item 14). The analysis of 2026-12-22 (TD-004 in `doc/tech-debt.md`) shows the budget works if all 10 motors share one CAN FD bus with a 5 Mbit/s data phase and the IMU moves to the other channel: 20 frames per tick cost 1.0 to 1.1 ms of wire and about 1 ms of slack remains.

Two threads sharing one bus would also add an uncontrolled phase offset between the legs' bursts and let the controller read left and right samples from different ticks. One tick that drives both legs in a fixed order removes both problems and makes the controller's existing frame-sync mode usable later.

Decided on 2026-12-22 with the user: one change covering the scheduler and the CAN FD single motor bus; leg rate as a config value with default 400. The FD premise is confirmed: the fitted Damiao motors have already run with a 5 Mbit/s data phase, all 10 on one harness, switched with Damiao's PC tool; the board on order is the Waveshare 2-CH CAN FD HAT Rev2.1 the plan assumes. A single motor bus is a single point of failure for both legs, and that is accepted: a bus fault is a whole-robot event and disables both legs.

## What Changes

- **One leg control tick.** A shared real-time scheduler thread (`legs`, FIFO 90, CPU 2) paced by `clock_nanosleep(TIMER_ABSTIME)` calls `controllerPeriodic()` on the left then the right `Legged` object every tick. The two `Legged` objects, their enable gating, per-leg staging blocks and the shared-memory v7 layout are unchanged. The whole-millisecond `poll()` sleep in `ControlledSubsystemBase::Run` is replaced for subsystems attached to the tick; standalone use keeps a per-subsystem thread.
- **Configurable leg rate.** `control.leg_hz` in `config/config.yaml`, default 400, validated to 100..1000. The SHM stage comments and logs report the configured rate.
- **CAN FD motor bus.** `SocketCanTransport` gains an FD mode: `CAN_RAW_FD_FRAMES`, FD frames with the bit-rate switch flag on transmit, receive of both classic and FD frames, MTU check at open. Payloads stay 8 bytes; `Motor.cpp` framing is untouched.
- **Topology.** Bus 0 (`can0`, SPI0) carries all 10 motors as CAN FD, 1 Mbit/s arbitration and 5 Mbit/s data. Bus 1 (`can1`, SPI1) carries the IMU alone at classic 1 Mbit/s. Motor-to-bus routing follows the leg's `server_id` instead of the `max_can_device` split, and the receive filter admits the replies of every motor on the bus plus `0x7FF`.
- **Link and virtual-bus units.** `can-interfaces` brings `can0` up with `fd on dbitrate 5000000` and `can1` classic; `vcan-interfaces` sets `can0` to MTU 72 so vcan carries FD frames. `txqueuelen 32` stays.
- **Simulators.** `DamiaoSimulator` answers in FD when the interface carries FD (MTU 72), and the right-leg simulator unit moves to `can0`; `imu-simulator.service` moves to `can1`.
- **Tests and docs.** `test_socketcan_transport` gains an FD run; a scheduler test checks the configured period; the hardware-free rehearsal is repeated at 400 Hz on FD vcan with the pass bar of the previous change. Plan sections 3.2 and 3.3, `installation.md`, `mercury_shm.h` comments, the `scheduling.threads` table and TD-004 are updated.

## Capabilities

### New Capabilities
- `leg-control-tick`: one scheduler tick drives both legs at a configured rate with absolute-time pacing, fixed order and per-leg timing published to the controller.
- `canfd-motor-bus`: the motor bus as CAN FD with classic-length payloads, the 10-motor single-bus topology, routing and filtering.

### Modified Capabilities
- `hardware-free-can-simulation`: virtual `can0` carries FD frames (MTU 72); all motor simulators sit on `can0` and the IMU simulator on `can1`; the "shared bus" filter scenario is replaced by the IMU-only bus scenario.

## Impact

- Code: `lib/robot/ControlledSubsystemBase.h` (tick attachment), new `lib/robot/ControlTick.{h,cpp}`, `src/subsystems/Legged.cpp` (bus from `server_id`), `lib/motor/SocketCanTransport.{h,cpp}`, `lib/motor/CANAPI.cpp` (routing, filters, which buses start), `lib/robot/RobotBase.cpp`, `lib/common/Config.{h,cpp}`, `include/mercury_shm.h` comments, `tools/DamiaoSimulator.cpp`, `tools/test_socketcan_transport.cpp`, new scheduler test.
- Config and units: `config/config.yaml` (`control.leg_hz`, `can.buses[].fd`, legs' `server_id`, IMU interface `can1`, `scheduling.threads.legs`), `services/can-interfaces`, `services/can-interfaces.service`, `services/vcan-interfaces.service`, `services/damiao-simulator-right.service`, `services/imu-simulator.service`.
- Docs: `doc/refactor/CAN-over-SPI/plan.md` 3.2 and 3.3, `doc/installation.md`, `doc/tech-debt.md` TD-004, `tools/canbed_probe/README.md` (probe is blind on the FD bus).
- Not changed: DracoBip repository, SHM v7 layout, Damiao frame packing, the UDP transport (unchanged, classic only), the CANBed probe firmware.
- Hardware verification (TD-004, narrowed: the HAT as the eleventh node, timing and SPI load at 8000 frames per second, the HAT transceiver datasheet) stays blocked on the HAT; this change is verified on vcan and leaves those items open.
- Prerequisite, not a task: the motors' `can_br` is set to the FD rate with Damiao's PC tool before the first hardware run, as was done for the earlier 5 Mbit/s run.

## Follow-ups outside this change

- DracoBip: make `dracobip_service` tick on the legs' frames (its existing frame-sync mode) once both staging blocks advance in one tick, removing the 0 to 2.5 ms beat between two free-running 400 Hz clocks. Depends on this change; planned in the DracoBip repository.
