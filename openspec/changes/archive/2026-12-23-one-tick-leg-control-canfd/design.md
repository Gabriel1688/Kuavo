# Design

## Context

See proposal.md for motivation. Facts that shape the approach, as read from the code on 2026-12-22:

- `ControlledSubsystemBase<...>` creates one `pthread` per subsystem in its constructor and again in `startThread()`; `Run()` sleeps with `poll()` on the message queue fd using a whole-millisecond timeout and runs `controllerPeriodic()` when `next_wake_ns` has passed. `pause()` spins on `m_inControllerPeriodic`; nothing outside the base class calls `pause()` or `resume()`. Both leg threads are configured `fifo 90 cpu 2`, so they never execute in parallel today.
- `Legged` is constructed twice in `Robot.h` (`leftLeg`, `rightLeg`) from the leg's `base_id`; it picks `CanBus::getInstance(baseId == 1 ? 0 : 1)` and publishes to its own staging block set by `setShmPointers()`. Each step records `controller_duration_us` and `controller_interval_us` into the stage data.
- `RobotBase.cpp` starts buses 0 and 1 unconditionally through `InitializeCANAPI()`. `CANAPI.cpp::makeTransport()` builds the interface name from `can.buses`, builds the accept filter from `max_can_device` (bus 0 gets devices 1..maxDev-1, bus 1 the rest), and the four HAL send paths route a frame to bus 0 or 1 by comparing `deviceId` with `max_can_device`.
- `SocketCanTransport` is classic only: `can_frame` on send and receive, a receive shorter than `sizeof(can_frame)` is skipped, SO_TIMESTAMPNS and SO_RXQ_OVFL are read per frame. `ImuReader` builds its own `SocketCanTransport` on `imu.interface`.
- `DamiaoSimulator` opens a `PF_CAN` raw socket itself and uses `can_frame` in two places. `vcan` carries FD frames once its MTU is 72.
- `dracobip_service` runs at 400 Hz and reads the two staging blocks without waiting; `DracoBipShmInterface::waitForFrame()` returns when either leg's sequence advances.
- Hardware is not available: the HAT is on order. The motors have run at FD 5 Mbit/s with all 10 on one harness (Damiao PC tool), so FD capability and 10-node signal integrity without the HAT are known; what TD-004 still needs is the HAT as a node, the 8000 frames per second timing and SPI load, and the HAT transceiver datasheet. Everything in this change is verifiable on `vcan`.

## Goals / Non-Goals

**Goals:**
- One scheduler tick for both legs with absolute-time pacing and a configured rate, default 400 Hz.
- All 10 motors on one CAN FD bus with 8-byte payloads; IMU alone on the second bus.
- No change to the SHM v7 layout, the DracoBip repository, or the Damiao frame encoding.
- The hardware-free rehearsal keeps working, now in FD on `can0`.

**Non-Goals:**
- Measuring the FD bus on hardware (TD-004 items 1 to 3).
- Making `dracobip_service` tick on the legs' frames (frame-sync) or any controller-side change.
- CAN FD payloads longer than 8 bytes, or FD for the UDP transport.
- Alternating the left and right commands inside one burst (see D3).
- Pinning the two legs to separate cores.

## Container view, before and after

```
 BEFORE (200 Hz, two threads, two classic buses)

 +---------------- Robot process ----------------+      +----- HAT -----+
 | left thread  (fifo 90, cpu 2) --+             |      |               |
 |   Legged L  --> CanBus 0 -------|--> socket can0 ----> MCP2518FD 0 ====> motors 1..5 + IMU
 | right thread (fifo 90, cpu 2) --+             |      |               |
 |   Legged R  --> CanBus 1 -----------> socket can1 ----> MCP2518FD 1 ====> motors 6..10
 | imu-reader  <-- SocketCanTransport(can0)      |      |               |
 +------------------------------------------------+      +---------------+

 AFTER (400 Hz, one tick, FD motor bus)

 +---------------- Robot process ----------------+      +----- HAT -----+
 | legs thread (fifo 90, cpu 2)                   |      |               |
 |   ControlTick: wait(abs) -> L.step -> R.step   |      |               |
 |   Legged L --+                                 |      |               |
 |              +--> CanBus 0 (FD) --> socket can0 -----> MCP2518FD 0 ====> motors 1..10  FD 1M/5M
 |   Legged R --+                                 |      |               |
 | imu-reader  <-- SocketCanTransport(can1) <-----|----- MCP2518FD 1 <==== IMU  classic 1M
 +------------------------------------------------+      +---------------+
 Hardware-free: the two MCP2518FD boxes are vcan devices of the same names; can0 has MTU 72.
```

## Component view of the scheduler

```
 lib/robot/ControlTick                         ControlledSubsystemBase (per leg)
 +-----------------------------------+         +------------------------------------+
 | period_ns (from control.leg_hz)   |         | attachTo(tick): no own thread      |
 | members: vector<Base*> in order   |  calls  | drainMessages(): send_queue_ pops  |
 | thread "legs": applyThreadConfig  | ------> | stepIfRunnable():                  |
 |   loop:                           |         |   if paused -> skip                |
 |     clock_nanosleep(ABS, next)    |         |   m_inControllerPeriodic = true    |
 |     t0 = now; overrun bookkeeping |         |   controllerPeriodic()             |
 |     for s in members:             |         |   m_inControllerPeriodic = false   |
 |        s->drainMessages()         |         | standalone: startThread() as today |
 |        s->stepIfRunnable()        |         |   but Run() paced like the tick    |
 |     next += period_ns             |         +------------------------------------+
 |     per-second log: overruns,     |
 |       worst late, per-leg dur     |
 +-----------------------------------+
```

## Decisions

**D1. A scheduler object drives the two existing `Legged` objects; the classes are not merged.**
`ControlTick` owns the thread, the period and the member list. `ControlledSubsystemBase` gains `attachTo(ControlTick&)`, which suppresses creation of the per-subsystem thread, and two small hooks the tick calls: drain the message queue, then run the step unless paused. `Legged`, its enable gate, its staging block and the SHM layout stay as they are, so the DracoBip side sees the same two stage blocks. Alternative rejected: one `Legs` class owning ten motors, which would touch the SHM layout comments, the DriverStation per-leg enables and every per-leg log line for no timing gain.

**D2. Absolute-time pacing with `clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME)`.**
The whole-millisecond `poll()` timeout cannot hold a 2.5 ms period (it alternates 2 and 3 ms). The tick sleeps to an absolute deadline, then checks the message queue fd non-blockingly before the steps. Overrun rule as today: if the deadline is already past when the step finishes, re-base to now plus one period and count the overrun. The standalone `Run()` path for subsystems that are not attached adopts the same sleep so the two paths do not diverge.

**D3. Burst order is left then right, fixed.**
Ten `write()` calls per tick enter the socket queue in step order; the hardware TX FIFO and the qdisc preserve it, and commands (ids 1..10) win arbitration over replies (0x11..0x1A). The right leg's last reply therefore lands about 0.25 ms after the left's. Alternating joints across legs would need the two steps to interleave their motor loops, which breaks D1's separation; it is deferred until a hardware measurement shows the asymmetry matters.

**D4. Rate from `control.leg_hz`, default 400, range 100..1000.**
Read in `Config`, validated at load, converted to a period in nanoseconds once. The staleness thresholds (100 ms heartbeat, 100 ms motor responsive) are absolute times and are not scaled. The old `PERIOD_NS` constant is deleted so nothing else carries a rate.

**D5. FD is a per-bus flag on the existing transport, not a second transport class.**
`can.buses[].fd: true` makes `SocketCanTransport` set `CAN_RAW_FD_FRAMES`, check `SIOCGIFMTU == CANFD_MTU` at open (fail otherwise), send `canfd_frame` with `CANFD_BRS` and `len 8`, and receive into a `canfd_frame`-sized buffer accepting both 16- and 72-byte reads. `CanMsg` keeps its 8-byte payload; a received FD frame longer than 8 bytes is truncated and counted. Error frames and timestamps are unchanged. Alternative rejected: a `SocketCanFdTransport` subclass, which duplicates the socket setup, filter, timestamp and overflow code for a two-line difference.

**D6. Routing by the leg's `server_id`; buses without motors are not started for motors.**
`CANAPI.cpp` builds a device-to-bus table from `motor.legs[].server_id` and `device_ids` at init and uses it in the four send paths instead of comparing with `max_can_device`. The accept filter of a bus is the reply id of every device routed to it plus `0x7FF`. `RobotBase.cpp` calls `InitializeCANAPI()` only for buses that appear in the table, so bus 1 stays free for the IMU reader. `Legged` takes `CanBus::getInstance(leg.serverId)`. `max_can_device` is removed from the config and the code.

**D7. Topology is configuration, not code.**
Committed `config.yaml`: bus 0 `can0 fd: true`, bus 1 `can1`, both legs `server_id: 0`, `imu.interface: can1`, `control.leg_hz: 400`, thread `legs: fifo 90 cpu 2` replacing `left` and `right`. The classic two-bus layout is reachable by editing the same keys (right leg `server_id: 1`, `fd: false`, `leg_hz: 200`, IMU back on `can0`) without a rebuild, which is the fallback if the FD bench fails.

**D8. Link bring-up per interface mode.**
`can-interfaces` reads `KUAVO_CAN_FD_IFACES` (default `can0`) and `KUAVO_CAN_DBITRATE` (default 5000000); an interface in that list gets `fd on dbitrate ... ` plus the shared `bitrate 1000000 restart-ms 100 berr-reporting on`, others stay classic. `txqueuelen 32` stays for both. `vcan-interfaces` sets `mtu 72` on the interfaces listed in `KUAVO_VCAN_FD_IFACES` (default `can0`) before bringing them up.

**D9. Simulators follow the interface.**
`DamiaoSimulator` queries the interface MTU: 72 enables `CAN_RAW_FD_FRAMES` and FD replies with BRS, 16 keeps classic; no new flag. `damiao-simulator-right.service` moves to `can0`, `imu-simulator.service` to `can1`. `ImuSimulator` is unchanged.

**D10. A bus fault disables both legs, explicitly.**
With every motor on bus 0 a bus-off, a shorted stub or a babbling node stops both legs; the user accepted this as the right response for a biped. The tick, not each leg, checks the motor bus state once per tick and calls both legs' disable path with a `BUS_OFF` reason when the bus is off, so the whole-robot disable is a stated rule rather than a side effect of each leg checking its own bus. Re-enable stays operator driven, as today.

**D11. Overrun policy: re-base and count, never double-step.**
When a tick starts later than one period, the missed slot is skipped, the next deadline is now plus one period, the overrun counter increments and the worst lateness is kept. Motors see one late burst, never two bursts back to back. No automatic disable on overrun count; the per-second log line is the signal.

**D12. Rate mismatch with the controller warns once.**
At attach time the tick compares `control.leg_hz` with the rate the controller publishes in the shared-memory header and logs one warning naming both when they differ, then runs. The 200 Hz fallback against a 400 Hz controller stays legal.
*Note 2026-12-23: superseded by `leg-tick-controller-sync` D4. The mismatch is now an error and the legs refuse to enable.*

**D13. Fallback keeps the wiring: classic 1 Mbit/s on the single motor bus at 200 Hz.**
`can.buses[0].fd: false` and `control.leg_hz: 200`; nothing else moves. Twenty classic frames per 5 ms tick is about 2.4 ms of wire, around 50 % load, with the IMU still alone on `can1`. The two-bus layout is no longer the documented fallback, because it needs the right-leg harness and the IMU cable moved. This replaces the five-key fallback named in D7.
*Note 2026-12-23: retired by `leg-tick-controller-sync`. The controller's rate is compile-time 400 Hz and a mismatch refuses enable, so there is no configuration-only fallback; CAN FD on the motor bus is required (TD-004).*

## Risks / Trade-offs

- **A stall in one leg's step delays the other leg's commands in that tick.** Same core and priority today, so not a regression; per-leg `controller_duration_us` names the culprit. Mitigation: the per-second log line prints both durations and the overrun count.
- **The vcan rehearsal cannot show FD timing or SPI load.** vcan delivers in zero time regardless of frame format. The 400 Hz pass bar on the VM is therefore zero kernel drops and explained staleness, as in the previous change; wire and SPI behaviour stay with TD-004.
- **`ethtool -G` ring sizes in `doc/spi_dma_settings.md` do not fit FD mode.** The 2 KiB object RAM holds about 26 76-byte objects. The doc gets a note; the actual sizes are a bench item.
- **Right leg replies always last.** About 0.25 ms systematic lag difference between legs (D3). Accepted; revisit with measurements.
- **Config fallback is manual.** Switching to classic 1 Mbit/s at 200 Hz touches two keys (D13). Documented in `installation.md` as one block to paste.
- **The CANBed probe cannot capture `can0` any more.** It stays useful on `can1` (IMU). One line in its README and in the probe change's proposal.

## Migration

1. Land code and config together; a mixed state (new code, old config) still runs because every key has a default equal to today's behaviour except `leg_hz` (400) and `fd` (false).
2. On the robot, after the HAT arrives: bring `can0` up in FD with the new unit, run the TD-004 bench items, then enable the legs.
3. Rollback: the D13 key pair, no rebuild.

## Open Questions

- Resolved 2026-12-22: the fitted Damiao motors accept a 5 Mbit/s data phase; they have run that way with all 10 on one harness, switched with Damiao's PC tool. Setting `can_br` on each motor before the first hardware run is a prerequisite recorded in the proposal.
- The Waveshare 2-CH CAN FD HAT Rev2.1 transceiver rating at a 5 Mbit/s data phase: datasheet check when the board arrives (TD-004 item 3, HAT half).
- Final mcp251xfd ring sizes in FD mode (`ethtool -G`), to be set on the bench.
