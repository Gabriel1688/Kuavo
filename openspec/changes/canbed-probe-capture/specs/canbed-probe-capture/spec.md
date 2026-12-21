# Spec Delta

## Purpose

Defines passive capture of the robot's CAN buses with CANBed RP2040 probes: what the probe does on the bus, what the host logger writes, how two buses captured in one session share a time base, and how losses are made visible.

## ADDED Requirements

### Requirement: The probe is invisible on the bus
The probe SHALL operate the CAN controller in listen-only mode at the bus bitrate, SHALL never acknowledge, transmit or generate error frames, and SHALL leave its termination off unless the operator enables it for an unterminated bench.

#### Scenario: Probe attached to a live two-node bus
- **WHEN** a probe is attached to a bus where the robot and the IMU are communicating
- **THEN** the robot's `[can]` counters and the IMU reader's counters are unchanged by the probe's presence, and the probe's controller error counters stay at zero

### Requirement: Every received frame is recorded with a counter and a microsecond stamp
The probe SHALL assign each received frame a running counter and a timestamp from its microsecond clock at reception, SHALL stream frames to the host without blocking reception, and SHALL report the controller's receive-overflow events.

#### Scenario: Full motor-bus load
- **WHEN** the probe listens to the motor bus at about 2 750 frames per second for 60 s
- **THEN** the counters in the written CSV have no gaps and the sidecar reports zero controller overflows

#### Scenario: Overflow is reported, not hidden
- **WHEN** the controller signals a receive-buffer overflow
- **THEN** the event is counted and appears in the sidecar summary, and the counter sequence in the CSV shows where frames are missing

### Requirement: Output is the analyser's CSV, one file per bus
The host logger SHALL write one CSV per bus with the analyser's nine columns in order (serial number, time of day, frame type, frame format, CAN type, ID as `0X` plus hex, status, DLC, hex payload), quoted fields, a header row, and time of day as `HH:MM:SS.mmmuuu`, so that the existing converter reads the file without change.

#### Scenario: Converter accepts the file
- **WHEN** a CSV written by the logger is given to the converter with `--imu` or `--motor`
- **THEN** every row parses, the skipped count is zero and the raw channel holds one message per row

#### Scenario: Serial number is the probe's counter
- **WHEN** the probe reports frames with counters 100, 101, 103
- **THEN** the CSV's first column holds 100, 101, 103 and the sidecar reports one gap of one frame

### Requirement: Two buses captured in one session share the host clock
When two probes are logged in one session, the logger SHALL derive every row's time of day from one host clock paired with each probe's microsecond counter at its first frame, SHALL record the pairing offset per bus in the sidecar, and SHALL unwrap the probe's counter so a session longer than the counter's period keeps monotonic time.

#### Scenario: Same event on both buses
- **WHEN** both probes are started in one logger session and a frame is received on each bus within the same millisecond of wall time
- **THEN** the two CSV rows carry times of day within the host's USB latency of each other, and the converter merges them into one time-ordered file without an offset flag

#### Scenario: Board identity does not depend on port order
- **WHEN** the two probes enumerate as serial ports in either order
- **THEN** the logger writes the motor probe's frames to the motor CSV and the IMU probe's frames to the IMU CSV, based on the bus label each probe reports in its handshake

### Requirement: The host logger can be tested without hardware
The logger SHALL accept a recorded binary probe stream from a file in place of a serial port and produce the same CSV and sidecar it would from the live probe.

#### Scenario: Replay fixture
- **WHEN** the committed fixture stream is replayed
- **THEN** the resulting CSV matches the committed expected CSV byte for byte apart from the date-dependent fields, and the sidecar counts match
