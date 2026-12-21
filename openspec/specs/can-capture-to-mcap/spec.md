# can-capture-to-mcap Specification

## Purpose

Defines the conversion of bus-analyser CSV captures of the robot's CAN buses into one MCAP file: which frames are decoded, into which channels, with what time base, and what the file must declare about itself so that any MCAP tool can use it without the robot source.

## Requirements

### Requirement: Analyser captures are read as exported
The converter SHALL accept one bus-analyser CSV per bus, read the serial number, time of day, CAN ID, DLC and hex payload by column position, decode the file as GBK and fall back to utf-8, and SHALL skip, count and report malformed rows instead of aborting.

#### Scenario: Export with mangled headers
- **WHEN** a CSV whose header row is unreadable but whose data rows follow the analyser's column order is given
- **THEN** every data row is parsed and the header text is ignored

#### Scenario: Malformed row
- **WHEN** a row has a DLC that does not match its payload byte count
- **THEN** the row is skipped, the skip count appears in the run summary, and the conversion completes

### Requirement: Frames decode as the robot decodes them
The converter SHALL decode IMU frames and Damiao MIT command and feedback frames with the same layouts and ranges the robot uses, and SHALL leave frames it does not recognise in the raw channel only.

#### Scenario: IMU cycle
- **WHEN** frames `0x515`, `0x516`, `0x517` of one cycle are present
- **THEN** one `/imu` message carries gyro x, y, z and acc x, y, z as the six little-endian float32 values in that order, and the sample row `0x515` `79 37 8b 3c e3 23 3b bc` yields gyro x 0.016994 and gyro y -0.011422

#### Scenario: MIT command
- **WHEN** a frame on ID 1 to 10 carries an 8-byte MIT payload
- **THEN** one `/motor/<id>/cmd` message carries q, dq, kp, kd and tau decoded with 16, 12, 12, 12 and 12 bits over the ranges plus or minus the motor's position, velocity and torque limits and 0 to 500, 0 to 5, and the value round-trips through the robot's encoding formula to the same integers

#### Scenario: Control payloads
- **WHEN** a frame on ID 1 to 10 is `FF FF FF FF FF FF FF` followed by `FC`, `FD`, `FE` or `FB`
- **THEN** the `/motor/<id>/cmd` message marks it as enable, disable, set-zero or clear-error respectively and carries no MIT values

#### Scenario: Feedback
- **WHEN** a frame on ID `0x11` to `0x1A` is present
- **THEN** one `/motor/<id>/fb` message, with id the ID minus `0x10`, carries status from the high nibble of byte 0 with its Damiao name, q, dq and tau decoded with the motor's limits, and MOS and rotor temperatures in degrees Celsius

#### Scenario: Register traffic
- **WHEN** a frame on ID `0x7FF` has byte 2 equal to `0x33` or `0x55`
- **THEN** one `/motor/params` message carries the motor id from bytes 0 and 1, the register id, whether it is a read or write, and the value as uint32 for the integer registers and float32 otherwise

#### Scenario: Motor type per id
- **WHEN** no override is given
- **THEN** the limits used for each motor id are those of the type assigned to that id by the robot configuration, and the metadata states them

### Requirement: One time-ordered file per session
The converter SHALL produce one MCAP file whose messages are in non-decreasing log time, with the analyser's millisecond timestamps spread within each millisecond by serial number per input file, the date taken from a flag or the input file's modification time, and no backward step across midnight.

#### Scenario: Two buses merged
- **WHEN** a motor capture and an IMU capture from the same session are given
- **THEN** the file holds both buses' channels and reading it with the mcap library in log-time order yields a non-decreasing sequence

#### Scenario: Frames within one millisecond
- **WHEN** several consecutive rows share one timestamp
- **THEN** their log times are strictly increasing in serial-number order and all lie within that millisecond

### Requirement: The file describes itself
The MCAP file SHALL use JSON message encoding with a JSON schema attached to every channel, zstd chunk compression, a `/can/raw` channel holding every input frame with its bus tag, and metadata naming the joint index map, the motor type and limits per id, the source file and bitrate per bus, the capture date and the converter revision.

#### Scenario: Opened without the robot source
- **WHEN** the file is opened in an MCAP viewer on a machine with none of the robot's code
- **THEN** every channel's fields are shown with their names and types from the attached schema, and the metadata answers which file and bus each channel came from

#### Scenario: Raw channel completeness
- **WHEN** the number of parsed rows across the inputs is N
- **THEN** `/can/raw` holds exactly N messages
