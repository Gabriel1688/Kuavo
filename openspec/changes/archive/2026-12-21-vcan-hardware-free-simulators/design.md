# Design

## Context

See proposal.md, Why. Facts that shape the approach, all observed in the tree on 2026-12-21:

- `tools/DamiaoSimulator.cpp` and `tools/imuSimulator.cpp` both accept `-can <ifname>` and then open a `PF_CAN` socket instead of UDP; the Damiao simulator takes up to 12 ids. `services/imu-simulator` already maps `IMU_SIMULATOR_CAN` to `-can`; `services/damiao-simulator` maps only ids and UDP ports.
- The three simulator units carry UDP ports as `Environment=` lines and `After=network.target`. `services/vcan-interfaces.service` creates `vcan0 vcan1` from `KUAVO_VCAN_IFACES` and is already `Before=` the three simulator units.
- `services/can-interfaces.service` is `After=sys-subsystem-net-devices-can0.device` and configures `can0`/`can1` with `ip link set ... type can bitrate 1000000`, which fails on a vcan device. Nothing today stops both units from being enabled on one box.
- `lib/robot/RobotBase.cpp` calls `Config::init("../config/config.yaml")`: the robot has one config file, relative to its working directory. `config/config.yaml` has `can.transport: udp`, buses `can0`/`can1`, `imu.transport: udp`, `imu.interface: can0`.
- `SocketCanTransport` installs a `CAN_RAW_FILTER` for the bus's device reply ids plus `0x7FF`; `test_socketcan_transport` proves that `0x515` is blocked on a shared bus, and defaults to `vcan0`.
- `Robot` enables legs only on `MSG_ENABLE_SUBSYSTEM` from the DriverStation path (`tools/DriverStation`, `tools/simDS.sh`), and attaches to the controller's shared-memory segment before anything else.
- The development VM user has no passwordless sudo and no `rtprio`; creating network devices needs `CAP_NET_ADMIN`.

Diagram style: lightweight C4-inspired, ASCII, deployment level only, as in `remove-srsimulator`. The containers are unchanged processes; what this change moves is their placement and wiring.

### Deployment, hardware-free box (development VM today, the Pi until the HAT arrives)

```
  +------------------------------------------------------------------------------+
  | systemd                                                                      |
  |   vcan-interfaces.service   ip link add can0 type vcan; add can1; set up     |
  |     Conflicts=can-interfaces.service                                         |
  |     ConditionPathExistsGlob=!/sys/bus/spi/drivers/mcp251xfd/spi*             |
  |        | Before=                                                             |
  |        v                                                                     |
  |   damiao-simulator-left   DamiaoSimulator -ids 1,2,3,4,5  -can can0          |
  |   imu-simulator           ImuSimulator -freq 250 -base_id 0x515 -can can0    |
  |   damiao-simulator-right  DamiaoSimulator -ids 6,7,8,9,10 -can can1          |
  |   dracobip-service        dracobip_service  (identical on both boxes)        |
  |                                                                              |
  |   kernel: can0 (vcan)  <---- 5 motors + IMU ---->  Robot CanBus 0 + ImuReader|
  |           can1 (vcan)  <---- 5 motors --------->  Robot CanBus 1            |
  |                                                                              |
  |   Robot   config.yaml: can.transport socketcan, imu.transport socketcan,     |
  |           buses can0/can1, imu.interface can0  -- the committed file        |
  +------------------------------------------------------------------------------+
```

### Deployment, robot with the HAT (plan phase 3 onward)

```
  +------------------------------------------------------------------------------+
  | systemd                                                                      |
  |   can-interfaces.service    ip link set can0/can1 type can bitrate 1000000   |
  |   can-rt-tune.service       IRQs to CPU 3                                    |
  |   dracobip-service          CPU 1, FIFO 84                                   |
  |   (vcan-interfaces skipped by its condition; simulator units not enabled)    |
  |                                                                              |
  |   kernel: can0 (mcp251xfd, SPI0) ==wire==> Damiao 1..5 + LPMS-IG1            |
  |           can1 (mcp251xfd, SPI1) ==wire==> Damiao 6..10                      |
  |                                                                              |
  |   Robot   same binary, same config.yaml                                      |
  +------------------------------------------------------------------------------+
```

- Boundary: everything above the kernel CAN driver is identical on the two boxes, by construction of the names and the config. The difference is which of two mutually exclusive network units is enabled.
- Responsibilities: `vcan-interfaces` owns the virtual devices and their lifetime; each simulator unit owns one device set on one bus; `Robot` and `dracobip_service` are unchanged containers.
- Assumption: nothing else on either box claims the names `can0`/`can1`. The udev path rule of plan decision 10.2 pins the hardware names; vcan devices are created with the name given.
- Assumption: the HAT loopback bench of plan 7.2 will later run the simulator units on the far channel by a drop-in changing the interface name; nothing here precludes it.

## Goals / Non-Goals

**Goals:**
- One robot configuration and one set of robot units for both boxes.
- A hardware-free run started by `systemctl enable --now` of four units, no hand-started processes.
- The exclusion between virtual and real CAN made explicit in the units rather than in a README.
- The rehearsal of plan 7.1 actually run once and its evidence kept.

**Non-Goals:**
- Timing fidelity on vcan (wire time, arbitration, bus-off): documented as a limitation, `netem` offered as an optional manual step.
- Removing the UDP transport or UDP simulator modes (plan phase 6).
- Physics in the device simulators.
- Changing `can-interfaces.service` or `can-rt-tune.service`.

## Decisions

**D1. Name the virtual devices `can0` and `can1`.**
A vcan device takes any name, so the committed `config.yaml`, the CAN filters, the IMU-shares-can0 arrangement and every `candump`/`canbusload` command are identical to the hardware setup. Alternative: keep `vcan0`/`vcan1` and carry a second config file. Rejected: `RobotBase.cpp` hard-codes the config path, so a second file needs a code change or a symlink dance, and every diagnostic command would differ between boxes. User decision 2026-12-21.

**D2. Make the two network units mutually exclusive twice over.**
`vcan-interfaces.service` gets `Conflicts=can-interfaces.service` (systemd enforces conflicts symmetrically, so `can-interfaces.service` is not edited) and `ConditionPathExistsGlob=!/sys/bus/spi/drivers/mcp251xfd/spi*`, which is true only when the HAT's controllers are bound. The condition protects against a hardware-free unit left enabled on the robot image; the conflict protects against an operator enabling both. Alternative: documentation only. Rejected: a vcan named `can0` on the robot would silently swallow the leg's traffic.

**D3. SocketCAN is the simulator units' default; UDP survives as a drop-in.**
The Damiao wrapper reads `DAMIAO_SIMULATOR_CAN`: set, it passes `-can` and omits `-local`/`-remote`; empty, it behaves as today. The units set the variable; a drop-in with `Environment="DAMIAO_SIMULATOR_CAN="` restores UDP. The UDP port variables stay in the wrapper defaults so the drop-in needs one line. Alternative: delete UDP now. Rejected: plan phase 6 owns that deletion together with `UdpCanTransport` and `ImuCanFrame`, as one revertible commit.

**D4. Flip `config.yaml` to `socketcan` for both motors and IMU.**
Plan phase 5 schedules this flip for the cut-over; bringing it forward costs nothing on the hardware-free box and makes the committed file the hardware file. The E810 UDP bridge remains reachable by setting `udp` locally. User decision 2026-12-21.

**D5. Rehearsal evidence lives in the plan, not in a new document.**
Plan section 7.1 is the checklist; its text is corrected (10 motors, no Composer, `can0`/`can1`, the units) and the run's evidence goes under 7.5 as a dated record, the way the scheduling activation was recorded. The evidence set: `candump -t d can0` and `can1` excerpts showing the per-cycle pattern, `canbusload can0@1000000 can1@1000000` (expected roughly 35 to 43 % on `can0`, about 20 % on `can1`), Robot's per-second `[can]` counter lines for both buses, the IMU staleness line, `ip -s link show can0 can1`, and `test_socketcan_transport` output.

**D6. On the development VM the rehearsal runs the same commands the units would run, as plain processes.**
Creating vcan devices needs `CAP_NET_ADMIN`, and installing system units needs root; the VM user has neither without a password. So the user creates the devices once (`modprobe vcan`, `ip link add can0 type vcan`, same for `can1`, `ip link set up`), the unit files are checked with `systemd-analyze verify`, and the simulators, `dracobip_service` and `Robot` run as foreground processes with exactly the arguments the wrappers produce. `Robot` runs from a directory whose parent holds `config/`, and its `SCHED_FIFO` refusals are expected on this VM. Legs are enabled with `tools/simDS.sh` (D7). On the Pi the same rehearsal later runs through the units.

**D7. Headless leg enable through committed DriverStation packets.**
`Robot` enables both legs on entering enabled teleop (`teleopInit`), and DriverStation data reaches it as a 26-byte packet over MQTT (`test/topic1`), which is what the old `tools/simDS.sh` published from files that only existed in an untracked build directory, from a hard-coded path under another user's home. `PackageGenerator` already writes those packets (`button_pressed.bin`, `button_released.bin`, enabled teleop with joystick button 1 pressed or released). The packets are committed under `tools/ds_packets/` with a task that regenerates them and checks byte identity, and `simDS.sh` publishes one chosen packet once from a path relative to its own location. Alternatives: a `--send` mode in `PackageGenerator` (one more C++ path to keep alive) or a gamepad on the DriverStation tool (not headless). User decision 2026-12-21 during the grill-me interview. The MQTT broker on the development VM is already active.

**D8. Pass bar on a machine without real-time privilege.**
Zero kernel drops on both buses (`ip -s link`, the `[can]` counters) is mandatory: it proves the simulated bus and the transport delivered everything. Stale-feedback events are not a failure on the development VM, where `SCHED_FIFO` is refused and no core is isolated, but each must be attributable to Robot scheduling jitter (the `candump` capture shows the reply arrived in time) and their count is recorded. The zero-stale bar of plan 7.1 applies when the rehearsal is repeated on the Pi. User decision 2026-12-21.

## Risks / Trade-offs

- [`ip link add can0 type vcan` succeeds on the robot before the HAT is fitted, then the HAT's driver cannot claim `can0`] → The condition in D2 only helps once the driver is bound; on the robot image the vcan unit is simply never enabled, and the installation document says so. The HAT bring-up checklist (plan 5.2) starts with `ip link show` to catch a leftover vcan.
- [Zero wire time on vcan hides pacing problems] → Stated limitation; the optional `tc qdisc add dev can0 root netem delay 120us` is documented with its caveat (no arbitration, no queueing), and the real numbers come from the HAT bench.
- [`canbusload` on a vcan reports load from frame counts only] → Acceptable: the number is the expected hardware load, which is exactly the quantity the plan wants to see before the HAT; the record says it is computed, not measured.
- [The committed DriverStation packets drift from the encoder] → The task regenerates them with `PackageGenerator` and diffs; `simDS.sh` refuses to run if the packet file is missing rather than publishing something else.
- [Flipping `config.yaml` breaks a box still using the E810 UDP bridge] → Called out as BREAKING in the proposal; the fix is two local lines, and the bridge is scheduled for removal.

Found during the rehearsal (2026-12-21), outside this change's scope and recorded for follow-up:

- [A Robot whose parent shell is killed keeps running with its legs enabled] → In the first attempt the stop signal went to a wrapping subshell; the orphaned Robot kept driving both buses for minutes with a controller segment that had been unlinked under it. On the robot, systemd kills the whole cgroup so this cannot happen through the unit; by hand, always signal the Robot process itself.
- [Two Robot instances share one MQTT `client_id` (`lwsMqttClient`)] → The broker disconnects one when the other connects, every 30 s in turn, so a DriverStation packet published while the intended Robot is disconnected is lost; in the second attempt the legs were never enabled for that reason. Candidate hardening, not done here: a per-host or per-pid client id, or an `MQTT_RX` acknowledgement in `simDS.sh`.
- [`DamiaoSimulator` installs no signal handler] → A background child of a non-interactive shell inherits SIGINT ignored, so Ctrl-C style stops do nothing; systemd sends SIGTERM, which terminates it, and `ImuSimulator` handles both. The rehearsal script therefore stops the simulators with SIGTERM.

## Migration Plan

1. Hardware-free box: install `vcan-interfaces.service` and the three simulator units, `systemctl enable --now vcan-interfaces damiao-simulator-left damiao-simulator-right imu-simulator`; ensure `can-interfaces.service` is disabled. Run `Robot` with the committed config.
2. Robot (later): do not install `vcan-interfaces.service` or the simulator units; `can-interfaces.service` as in plan 5.2.
3. Rollback: revert the commit; the UDP units and `transport: udp` return. No binary changes are involved, so no rebuild is needed to roll back the units; `test_socketcan_transport`'s default argument is the only compiled change.

## Open Questions

- Whether the Pi image should ship the simulator units installed but disabled, for HAT-loopback use with a drop-in changing the interface, or not ship them at all. Deployment-time choice; the units are the same either way.
