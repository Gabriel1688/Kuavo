# Spec Delta

## MODIFIED Requirements

### Requirement: Device simulators sit on the buses as the hardware devices will
The simulator units SHALL place all motors 1 to 10 on `can0` and the IMU on `can1`, speaking SocketCAN, with the same CAN identifiers the hardware devices use and the IMU at its hardware rate of 500 Hz, and the motor simulators SHALL answer in CAN FD when the interface carries FD frames.

#### Scenario: Left bus traffic
- **WHEN** `damiao-simulator-left.service` is running and a Robot enables the left leg
- **THEN** `candump can0` shows FD MIT commands for identifiers 1 to 5 and FD feedback `0x11` to `0x15`, and no IMU frame

#### Scenario: Right bus traffic
- **WHEN** `damiao-simulator-right.service` is running and a Robot enables the right leg
- **THEN** `candump can0` shows FD MIT commands for identifiers 6 to 10 and FD feedback `0x16` to `0x1A`, and `candump can1` shows no motor frame

#### Scenario: IMU bus traffic
- **WHEN** `imu-simulator.service` is running
- **THEN** `candump can1` shows classic frames `0x515` to `0x517` at 500 Hz, 1500 frames per second, and nothing else

#### Scenario: Simulator units start after the buses exist
- **WHEN** the three simulator units and `vcan-interfaces.service` are enabled and the machine boots
- **THEN** every simulator unit becomes active only after `vcan-interfaces.service` has completed

#### Scenario: UDP mode reachable by override only
- **WHEN** a drop-in sets the simulator's CAN interface variable to the empty string
- **THEN** the simulator runs in its UDP mode on its former ports, and without such a drop-in it runs on SocketCAN
