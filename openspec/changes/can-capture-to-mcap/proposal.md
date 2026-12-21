# Proposal

## Why

Captures from the bus-analyser (CSV, one file per bus, 1 ms timestamps, hex payloads) are the only record of what really crossed the motor and IMU buses on the bench, and today nobody can look at them except by reading hex. The frame layouts are known precisely from the robot source, so a small offline converter turns a session's captures into one MCAP file that Foxglove Studio or PlotJuggler open on any machine, and that any later script loads with the mcap library. Doing it now, before the HAT bench starts, means the first hardware captures are analysable on day one.

## What Changes

- **New tool `tools/can_analysis/`**, Python 3.12 on Linux, standard library plus `mcap` and `zstandard`: converts the bus-analyser CSV captures of one session into one MCAP file.
- **Inputs**: one CSV per bus from the same analyser session, each tagged on the command line (`--motor motor.csv --imu imu.csv`), read by column position (serial number, time, ID, DLC, payload) with GBK then utf-8 decoding. Both buses are classic CAN at 1 Mbit/s today; the bitrate is metadata, not a parser input.
- **Decoding from the source of truth**: IMU frames `0x515` to `0x517` (two little-endian float32 each, gyro xyz then acc xyz) as in `lib/imu/ImuReader.cpp`; Damiao MIT commands on IDs 1 to 10 and feedback on IDs `0x11` to `0x1A` with the bit packing of `lib/motor/Motor.cpp`, limits per motor type from `config/config.yaml`; the enable, disable, zero and clear-error payloads; `0x7FF` register read and write traffic.
- **Output channels**, JSON encoding with JSON schemas, zstd chunk compression: `/imu` one message per three-frame cycle; `/motor/<id>/cmd` and `/motor/<id>/fb` one message per frame; `/motor/params`; `/can/raw` for every frame of every input with its bus tag; aggregated `/joints/cmd` and `/joints/state` per command burst as a second layer. Metadata records the joint index map, motor types and limits, per-bus source file and bitrate, capture date and the converter's git revision.
- **Time**: the analyser's 1 ms timestamps are spread within each millisecond by serial number, per file; the two files share the analyser clock and are merge-sorted into one time-ordered MCAP; the date comes from a flag or the file's modification time; a capture across midnight does not go backwards.
- **Fixture and check**: a fixture CSV pair built from the user's sample IMU rows and motor rows encoded with the same bit packing; the converter's decoded values are checked against the source formulas and the MCAP is read back in order with the mcap library.

## Capabilities

### New Capabilities
- `can-capture-to-mcap`: turning bus-analyser captures of the robot's CAN buses into a self-describing MCAP file whose channels carry the decoded IMU and motor data and the raw frames.

### Modified Capabilities
<!-- none -->

## Impact

- **Code added**: `tools/can_analysis/` (package, `requirements.txt`, `README.md`, fixtures and a test script). No C++ change; no CMake change.
- **Dependencies**: `mcap` and `zstandard` from PyPI, installed into a venv under the tool directory; nothing system-wide.
- **Coupling**: the decoders duplicate the layouts of `ImuReader.cpp`, `Motor.cpp` and `DmFrame.h` in Python. A comment in each C++ file names the Python module so both change together; the metadata carries the converter revision so a file can be traced to a decoder version.
- **Not in this change**: plots, `candump` input, the real-time C++ logger in the robot, FlatBuffers or Protobuf encodings, Windows packaging, CAN FD.
