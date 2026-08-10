## ADDED Requirements

### Requirement: Test tool executable
The system SHALL provide a `DamiaoMotorTest` executable built from `tools/`.

#### Scenario: Build target exists
- **WHEN** the project is built
- **THEN** `DamiaoMotorTest` is produced and links the required motor/UDP libraries.

### Requirement: Direct UDP-CAN test mode
The system SHALL support a `direct` mode that sends raw 13-byte CAN-over-UDP frames through `UdpServer::sendMsg()` without using the `Motor` or `CAN` classes.

#### Scenario: Direct enable command
- **WHEN** the user runs `DamiaoMotorTest direct -ids 1` and issues `enable 1`
- **THEN** the tool sends a UDP-CAN frame with CAN ID `0x01` and data `FF FF FF FF FF FF FF FC`, waits for a feedback frame, and displays the decoded motor status.

#### Scenario: Direct MIT command
- **WHEN** the user issues `mit 1 q=0.0 v=0.0 t=0.0 kp=50 kd=1`
- **THEN** the tool encodes the MIT parameters into an 8-byte CAN payload, sends it on the motor's CAN ID, and prints the received position, velocity, torque, and status.

### Requirement: Stack test mode
The system SHALL support a `stack` mode that uses the `Motor` class API to verify the full `Motor → CAN → CANAPI → UdpServer` command and response path.

#### Scenario: Stack enable and status
- **WHEN** the user runs `DamiaoMotorTest stack -ids 1` and issues `enable 1`
- **THEN** `Motor::enableMotor()` is called, the motor controller responds, and `Motor::getState()` reflects the enabled status.

#### Scenario: Stack MIT control
- **WHEN** the user issues `mit 1 q=0.0 v=0.0 t=0.0 kp=50 kd=1`
- **THEN** `Motor::setMitControl()` sends the command and the motor state updates through `Motor::callback()` so `Motor::getPosition()`, `getVelocity()`, and `getTorque()` return the received values.

#### Scenario: Stack advanced control modes
- **WHEN** the user issues `posvel 1 q=0.0 v=0.0 kp=50 kd=1`, `vel 1 v=0.0 kd=1`, or `posforce 1 q=0.0 v=0.0 t=0.0 kp=0 kd=0`
- **THEN** the tool encodes the command with the correct CAN ID offset (`+0x100` for `PosVel`, `+0x200` for `Velocity`, `+0x300` for `PosForce`) and the response is routed through the `Motor` subscriber.

#### Scenario: Stack parameter read
- **WHEN** the user issues `get 1 21`
- **THEN** `Motor::getRegParam(21)` is called, the parameter response is routed back through the stack, and the tool displays the value.

#### Scenario: Stack parameter write
- **WHEN** the user issues `write 1 7 0` and started the tool with `--allow-write`
- **THEN** the tool builds the correct parameter write frame and sends it through `UdpServer::sendMsg()`, and the updated parameter is returned.

### Requirement: Configurable motor IDs, UDP endpoints, and motor limits
The system SHALL accept a list of motor IDs via CLI, route each motor to the correct `UdpServer` instance based on the configured `max_can_device` boundary, and allow overriding the UDP remote IP/ports and the MIT motor limits from the command line.

#### Scenario: One leg
- **WHEN** the user passes `--ids 1,2,3,4,5,6`
- **THEN** all six motors use `UdpServer` instance 0.

#### Scenario: Both legs
- **WHEN** the user passes `--ids 1,2,3,4,5,6,7,8,9,10,11,12`
- **THEN** motors 1-6 use `UdpServer` instance 0 and motors 7-12 use `UdpServer` instance 1.

#### Scenario: Target a custom UDP endpoint
- **WHEN** the user passes `--remote-ip 192.168.1.100 --local-port 8008 --remote-port 8009`
- **THEN** the loaded `Config` UDP settings are overridden and all sent/received frames use the specified endpoint.

#### Scenario: Align motor limits with a simulator or real motor
- **WHEN** the user passes `--limits 12.5,50.0,18.0` or the tool targets `DamiaoSimulator` (which defaults to `tMax = 18.0`)
- **THEN** the direct-mode MIT encoder/decoder uses the supplied `pMax`, `vMax`, and `tMax` so the unpacked values are correct.

### Requirement: Interactive shell
The system SHALL provide an interactive command shell when no automatic script is supplied.

#### Scenario: Interactive commands
- **WHEN** the tool starts in interactive mode
- **THEN** the user can type `enable`, `disable`, `mit`, `posvel`, `vel`, `posforce`, `get`, `write`, `status`, `report`, and `quit`, and the tool executes each command immediately and prints results.

### Requirement: Automatic script mode
The system SHALL support running a sequence of commands from a script file and then exiting with a report.

#### Scenario: Scripted regression run
- **WHEN** the user runs `DamiaoMotorTest stack --ids 1 --allow-motion --script tools/damiao_test_scripts/basic.txt`
- **THEN** the tool executes every command in `basic.txt`, records all timings, prints a report, and exits.

### Requirement: Timing report
The system SHALL generate a timing report showing command counts, round-trip latencies, and per-motor sent/received frame counts.

#### Scenario: Report after interactive session
- **WHEN** the user types `report` or exits the tool
- **THEN** the tool prints per-command-type average/min/max latency in microseconds and per-motor `commandsSent` vs `feedbacksReceived` totals.

### Requirement: Sim-first and real-hardware safety gates
The system SHALL default to safe, simulator-friendly behavior and require explicit flags for motion or parameter writes against real hardware.

#### Scenario: Default motion block
- **WHEN** the tool is not started with `--allow-motion`
- **THEN** `mit`, `posvel`, `vel`, and `posforce` commands are rejected with an error message.

#### Scenario: Default write block
- **WHEN** the tool is not started with `--allow-write`
- **THEN** `write <RID>` commands are rejected with an error message.

#### Scenario: Cleanup on exit
- **WHEN** the tool receives `SIGINT` or exits after any motor was enabled
- **THEN** it sends `disable` to every tested motor ID before terminating.
