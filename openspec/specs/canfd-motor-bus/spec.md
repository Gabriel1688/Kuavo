# canfd-motor-bus Specification

## Purpose

Defines the motor bus as one CAN FD bus carrying all 10 Damiao motors with classic-length payloads, and the IMU bus as a separate classic bus, including the frame format on the wire, the routing of motors to the bus and the receive filter.

## Requirements

### Requirement: All motors share one CAN FD bus
The robot SHALL drive all 10 motors on bus 0 (`can0`), brought up as CAN FD with 1 Mbit/s arbitration and 5 Mbit/s data phase, and SHALL carry the IMU alone on bus 1 (`can1`) as classic CAN at 1 Mbit/s. A motor's bus SHALL follow its leg's `server_id` in the configuration, not a split by device number.

#### Scenario: Link settings on the robot
- **WHEN** `can-interfaces.service` has started on the robot
- **THEN** `ip -details link show can0` reports `fd on`, `bitrate 1000000`, `dbitrate 5000000` and `txqueuelen 32`, and `can1` reports classic `bitrate 1000000`

#### Scenario: Both legs routed to bus 0
- **WHEN** both legs have `server_id: 0` and the Robot enables them
- **THEN** `candump can0` shows commands for identifiers 1 to 10 and replies `0x11` to `0x1A`, and `candump can1` shows no motor frame

#### Scenario: A bus with no motors is not opened for motors
- **WHEN** no leg names bus 1 as its `server_id`
- **THEN** the motor layer opens no socket on `can1` and the IMU reader is the only user of `can1`

### Requirement: A motor bus fault disables both legs
When the motor bus reports bus-off, the leg tick SHALL disable both legs with a bus-off reason in the same tick, and SHALL leave re-enabling to the operator.

#### Scenario: Bus-off on the shared motor bus
- **WHEN** `can0` enters bus-off while both legs are enabled
- **THEN** both legs are disabled within one tick, each logging the bus-off reason once, and neither re-enables until the operator enables it

#### Scenario: Bus recovers without operator action
- **WHEN** the kernel restarts `can0` after bus-off (restart-ms) while the legs are disabled
- **THEN** the legs stay disabled and the per-second log shows the bus state back to OK

### Requirement: Motor frames are CAN FD frames with classic payloads
On an FD bus the motor transport SHALL send every command as a CAN FD frame with the bit-rate-switch flag and an 8-byte payload, SHALL accept both classic and FD frames on receive, and SHALL refuse to open in FD mode when the interface MTU is not the CAN FD MTU.

#### Scenario: Command on the wire
- **WHEN** a leg sends an MIT command on an FD bus
- **THEN** `candump can0` shows the frame with the FD and BRS markers and 8 data bytes identical to the classic encoding

#### Scenario: Reply decoding unchanged
- **WHEN** a motor answers with an FD frame of 8 bytes
- **THEN** the motor's position, velocity, torque and temperatures decode to the same values as from a classic frame with the same bytes

#### Scenario: FD requested on a classic interface
- **WHEN** bus 0 is configured with `fd: true` and `can0` has MTU 16
- **THEN** the transport fails to open with a message naming the interface and the expected MTU 72, and the Robot does not start

### Requirement: Receive filter admits every motor on the bus
The motor transport's receive filter SHALL admit the reply identifier of every motor routed to that bus plus `0x7FF`, and nothing else.

#### Scenario: Filter on the single motor bus
- **WHEN** 10 motors are routed to bus 0
- **THEN** the socket filter on `can0` admits `0x11` to `0x1A` and `0x7FF`, and a frame with identifier `0x515` injected on `can0` is not delivered to the motor layer
