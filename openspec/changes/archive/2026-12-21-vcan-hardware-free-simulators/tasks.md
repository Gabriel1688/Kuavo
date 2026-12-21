# Tasks

## 1. Virtual buses (spec: virtual buses carry the hardware names)

- [x] 1.1 In `services/vcan-interfaces.service` set `KUAVO_VCAN_IFACES="can0 can1"`, add `Conflicts=can-interfaces.service` and `ConditionPathExistsGlob=!/sys/bus/spi/drivers/mcp251xfd/spi*`, and update the description and the `Before=` list to the three simulator units; verify `systemd-analyze verify services/vcan-interfaces.service` reports nothing and `grep -c vcan0 services/vcan-interfaces.service` prints 0.

## 2. Simulator wrapper and units (spec: device simulators sit on the buses as the hardware devices will)

- [x] 2.1 In `services/damiao-simulator` add `DAMIAO_SIMULATOR_CAN` (default empty): when set, exec with `-ids "$IDS" -can "$CANIF"`; when empty, keep `-ids -local -remote`; document the variable in the header comment; verify `DAMIAO_SIMULATOR=/bin/echo DAMIAO_SIMULATOR_CAN=can0 services/damiao-simulator` prints `-ids 1,2,3,4,5 -can can0` with no port arguments, and the same without the variable prints the three UDP arguments.
- [x] 2.2 Rewrite `services/damiao-simulator-left.service` (`DAMIAO_SIMULATOR_IDS=1,2,3,4,5`, `DAMIAO_SIMULATOR_CAN=can0`), `services/damiao-simulator-right.service` (`6,7,8,9,10`, `can1`) and `services/imu-simulator.service` (`IMU_SIMULATOR_CAN=can0`, keep `FREQ` and `BASE`): drop the `LOCAL`/`REMOTE` lines and `After=network.target`, add `After=vcan-interfaces.service` and `Wants=vcan-interfaces.service`, and a comment showing the one-line UDP drop-in; verify `systemd-analyze verify` on the three units reports only the missing binaries on this VM and `grep -c 'LOCAL\|REMOTE\|network.target' services/*simulator*.service` prints 0.

## 2b. Headless leg enable (design D7)

- [x] 2.3 Run `PackageGenerator` in a scratch directory, copy `button_pressed.bin` and `button_released.bin` to `tools/ds_packets/`, and rewrite `tools/simDS.sh` to publish one packet once (`mosquitto_pub -t test/topic1 -f <packet>`), resolving the packet path relative to the script, taking the packet name as an optional argument (default `button_pressed.bin`), and exiting non-zero if the file or `mosquitto_pub` is missing; verify a second `PackageGenerator` run produces byte-identical files (`cmp`) and `bash -n tools/simDS.sh` passes.

## 3. Robot configuration and test default (spec: Robot runs unchanged against the simulated buses)

- [x] 3.1 In `config/config.yaml` set `can.transport: socketcan` and `imu.transport: socketcan`, leaving interfaces `can0`/`can1` and `imu.interface: can0`; update the adjacent comments (the `udp:` block stays for the drop-in path); verify the config dumper from the previous change or `DamiaoMotorTest --config config/config.yaml` loads it and reports `socketcan` for both.
- [x] 3.2 Change the default interface in `tools/test_socketcan_transport.cpp` from `vcan0` to `can0` and its usage comment; verify it builds and `./test_socketcan_transport nonexistent0` still fails cleanly with the interface name in the message.

## 4. Documentation

- [x] 4.1 Rewrite section 7.1 of `doc/refactor/CAN-over-SPI/plan.md` for the units, `can0`/`can1`, 10 motors, no Composer, the IMU on `can0`, the expected `canbusload` figures, and the optional `netem` step with its caveat; update section 4.5's "simulators gain a vcan variant" to done; verify `grep -n 'Composer\|12 motors\|vcan0' doc/refactor/CAN-over-SPI/plan.md` prints only historical lines in sections 2 and 9. Done 2026-12-21: the remaining `vcan0` mentions are dated records of past runs (phase 4 exercise, the 2026-12-13 mixed-transport run, the step 8 note) and the section 6 scheduling text of the Composer era; every forward-looking line now says `can0`/`can1`.
- [x] 4.2 Add a "Hardware-free run" section to `doc/installation.md`: the four units to enable, `can-interfaces.service` must stay disabled, the UDP drop-in, how to run `Robot` and enable legs, and the `netem` note; verify every command in the section names files that exist in `services/`.

## 5. Rehearsal on the development VM (spec scenario: full loop on a hardware-free machine)

- [x] 5.1 Ask the user to run once, with sudo: `modprobe vcan; ip link add can0 type vcan; ip link add can1 type vcan; ip link set up can0; ip link set up can1` and to install `can-utils` if `candump` is missing; verify `ip link show can0` and `can1` report vcan UP and `which candump canbusload` resolves.
- [x] 5.2 Build the tree in a fresh directory and run `test_socketcan_transport` with no argument; verify exit 0 on `can0`.
- [x] 5.3 Start, as plain processes with the wrappers' arguments, `DamiaoSimulator -ids 1,2,3,4,5 -can can0`, `DamiaoSimulator -ids 6,7,8,9,10 -can can1`, `ImuSimulator -freq 250 -base_id 0x515 -can can0`, then `../IJRR_WBLC_DracoBip/build/dracobip_service`, then `Robot` from the build directory; enable both legs with `tools/simDS.sh`; run for 60 s; verify (design D8) `Robot` attaches to the v7 segment, all 10 motors report feedback, the IMU reader reports fresh data, the per-second `[can]` counters and `ip -s link` show zero dropped frames on both buses, and every stale-feedback event, if any, is matched against the `candump` capture and counted in the record; `SCHED_FIFO` refusals on this VM are expected and recorded. Done 2026-12-21, third run; the first two attempts were invalid because of the harness (stop signal sent to a wrapping subshell, then a surviving orphan Robot), see design Risks; evidence under plan 7.5.
- [x] 5.4 While 5.3 runs, capture `candump -t d can0` and `can1` excerpts, `canbusload can0@1000000 can1@1000000` for 10 s, `ip -s link show can0 can1`, and the filter check (`candump can0,515:7FF` shows IMU frames while Robot's left-leg log shows none); verify the `can0` load is in the predicted 35 to 43 % band and `can1` about 20 %, and record all of it with the date under plan section 7.5. Done 2026-12-21: `can0` 37 %, `can1` 27 % (above the 20 % guess; plan 7.1 corrected).
- [x] 5.5 Stop everything in reverse order; verify `/dev/shm/mercury_robot_ipc` is gone, no simulator or Robot process remains, and `ip -s link` shows no new errors.

## 6. Integration check

- [x] 6.1 Run `openspec validate vcan-hardware-free-simulators --strict`; verify it passes and the design's Risks section records anything 5.3 or 5.4 revealed.

## Workflow follow-up

- On the Pi, once the HAT arrives: do not enable `vcan-interfaces.service`; run plan 7.2 with the simulator units on the far channel via a drop-in.
- Plan phase 6 deletes UDP from the wrappers, units and transport.
