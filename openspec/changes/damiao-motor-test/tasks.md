## 1. Shared protocol helpers

- [x] 1.1 Create `tools/damiao_frame_utils.h` with encoding/decoding helpers: `double_to_uint`, `uint_to_double`, MIT pack/unpack, and parameter query/write packing.
- [x] 1.2 Verify the helpers produce the same byte output as `Motor.cpp` and `DamiaoSimulator.cpp` for sample enable, MIT, and `getRegParam` commands.

## 2. CLI and program skeleton

- [x] 2.1 Create `tools/DamiaoMotorTest.cpp` with `direct` and `stack` sub-commands.
- [x] 2.2 Parse CLI flags: `--ids`, `--config`, `--remote-ip`, `--remote-port`, `--local-port`, `--script`, `--report`, `--allow-motion`, `--allow-write`, `--limits`.
- [x] 2.3 Load `Config` and resolve the left/right `UdpServer` routing rule (`id < maxCanDevice ? 0 : 1`) for each requested motor ID.

## 3. Direct mode

- [x] 3.1 Start the required `UdpServer` instance(s) and subscribe a callback for every requested motor ID.
- [x] 3.2 Build `CANFrameId` for enable, disable, save-zero, clear-error, MIT, PosVel, Velocity, PosForce, and parameter commands.
- [x] 3.3 Send frames via `UdpServer::sendMsg()` with `reply=false` and route to the correct server instance based on motor ID.
- [x] 3.4 Decode incoming 8-byte payload in the subscriber callback and store motor status, position, velocity, torque, and temperature.
- [x] 3.5 Implement direct-mode interactive commands: `enable`, `disable`, `mit`, `posvel`, `vel`, `posforce`, `get`, `write`, `status`, `report`, `quit`.

## 4. Stack mode

- [x] 4.1 Initialize `Config` and the CAN/UdpServer stack for both legs (using `hal::init::InitializeCANAPI` to avoid the `InitializeHAL()` DriverStation wait).
- [x] 4.2 Create a `Motor` object for each requested ID.
- [x] 4.3 Implement stack-mode interactive commands using the `Motor` class API and direct `UdpServer` frames where the `Motor` API does not set the correct CAN ID offset (`setPosvelControl`/`writeRegParam`).
- [x] 4.4 Poll `Motor` state getters after each command and verify responses are updated via `Motor::callback()`.
- [x] 4.5 Verify parameter responses route through `Motor::callback()`.

## 5. Interactive shell and scripting

- [x] 5.1 Implement an interactive REPL with command parsing, help text, and graceful `quit`.
- [x] 5.2 Implement `--script <file>` mode that executes one command per line and exits without entering the REPL.
- [x] 5.3 Register `SIGINT`/`SIGTERM` handling that sends `disable` to all enabled motors before the process exits.

## 6. Timing and report

- [x] 6.1 Record monotonic send timestamp for each command and response receipt timestamp per motor.
- [x] 6.2 Aggregate per-command-type latency statistics (count, average, min, max) in microseconds.
- [x] 6.3 Capture per-motor `commandsSent` and `feedbacksReceived` from the tool's internal counters and, in stack mode, from `Motor` getters.
- [x] 6.4 Implement the `report` command and an end-of-run summary that prints latency and frame-count tables.

## 7. Safety gating

- [x] 7.1 Reject motion commands (`mit`, `posvel`, `vel`, `posforce`) unless the tool is started with `--allow-motion`.
- [x] 7.2 Reject parameter write commands (`write <RID> <value>`) unless started with `--allow-write`.
- [x] 7.3 Add an explicit warning when `--allow-motion` is used against a non-loopback remote IP.
- [x] 7.4 Ensure cleanup disables all tested motors even if a command throws or the user hits Ctrl-C.

## 8. Build and validation

- [x] 8.1 Add the `DamiaoMotorTest` target to `tools/CMakeLists.txt` linking the `framework` library.
- [x] 8.2 Build the tool in the existing `cmake-build-debug` directory.
- [x] 8.3 Run `DamiaoMotorTest direct --ids 1` against `DamiaoSimulator` for `enable`, `disable`, `get`, and `status`.
- [x] 8.4 Run `DamiaoMotorTest stack --ids 1` against `DamiaoSimulator` for `enable`, `mit`, `posvel`, `vel`, `posforce`, `get`, `write`, and `disable`.
- [x] 8.5 Add a sample regression script under `tools/damiao_test_scripts/basic.txt` for automated CI runs.
