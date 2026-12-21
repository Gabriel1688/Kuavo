# hardware-free-can-simulation Specification

## Purpose

Defines the simulated CAN environment for a machine without the CAN HAT: virtual buses that carry the hardware interface names, device simulators placed on them as the hardware devices will be, and the robot software running against it unchanged.

## Requirements

### Requirement: Virtual buses carry the hardware interface names
On a machine without the CAN HAT, the virtual-bus unit SHALL create two vcan devices named `can0` and `can1`, so that the robot configuration, the CAN filters and the diagnostic commands are identical to the hardware setup.

#### Scenario: Virtual buses created at boot
- **WHEN** `vcan-interfaces.service` starts on a machine where no `mcp251xfd` controller is bound
- **THEN** `ip link show can0` and `ip link show can1` both report a `vcan` device in state UP

#### Scenario: Virtual buses never shadow real controllers
- **GIVEN** a machine where the `mcp251xfd` driver has bound at least one SPI controller
- **WHEN** `vcan-interfaces.service` is started
- **THEN** the unit is skipped by its condition and no vcan device is created

#### Scenario: Virtual and real CAN units are mutually exclusive
- **WHEN** `vcan-interfaces.service` and `can-interfaces.service` are both asked to start
- **THEN** systemd stops one because the units conflict, and the operator sees the conflict in the unit status

### Requirement: Device simulators sit on the buses as the hardware devices will
The simulator units SHALL place the left-leg motors 1 to 5 and the IMU on `can0` and the right-leg motors 6 to 10 on `can1`, speaking SocketCAN, with the same CAN identifiers the hardware devices use.

#### Scenario: Left bus traffic
- **WHEN** `damiao-simulator-left.service` and `imu-simulator.service` are running and a Robot enables the left leg
- **THEN** `candump can0` shows MIT commands and `0x11`-based feedback for motors 1 to 5 and IMU frames `0x515` to `0x517` at 250 Hz, and nothing from motors 6 to 10

#### Scenario: Right bus traffic
- **WHEN** `damiao-simulator-right.service` is running and a Robot enables the right leg
- **THEN** `candump can1` shows traffic for motors 6 to 10 only

#### Scenario: Simulator units start after the buses exist
- **WHEN** the three simulator units and `vcan-interfaces.service` are enabled and the machine boots
- **THEN** every simulator unit becomes active only after `vcan-interfaces.service` has completed

#### Scenario: UDP mode reachable by override only
- **WHEN** a drop-in sets the simulator's CAN interface variable to the empty string
- **THEN** the simulator runs in its UDP mode on its former ports, and without such a drop-in it runs on SocketCAN

### Requirement: Robot runs unchanged against the simulated buses
The robot software SHALL run on the simulated buses with the committed configuration, which defaults to SocketCAN on `can0` and `can1`, and SHALL behave as on hardware for everything above the kernel driver.

#### Scenario: Full loop on a hardware-free machine
- **GIVEN** `dracobip-service.service`, `vcan-interfaces.service` and the three simulator units are running
- **WHEN** `Robot` starts with the committed `config/config.yaml` and the operator enables both legs
- **THEN** `Robot` attaches to the controller's segment, all 10 motors report feedback every cycle, the IMU reader reports fresh data, and the per-second `[can]` counters show zero stale or dropped frames on both buses

#### Scenario: Motor sockets ignore IMU frames on the shared bus
- **WHEN** IMU frames are present on `can0` while the left leg runs
- **THEN** the left leg's motor socket receives no IMU frame, because its CAN_RAW_FILTER admits only the motor reply identifiers and `0x7FF`

#### Scenario: Transport test defaults to the hardware name
- **WHEN** `test_socketcan_transport` is run with no argument on a machine with the virtual buses
- **THEN** it runs its checks on `can0` and exits 0
