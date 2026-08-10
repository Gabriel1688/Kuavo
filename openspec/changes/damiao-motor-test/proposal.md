## Why

The codebase has a passive `DamiaoSimulator` that responds to UDP-CAN commands, but no active test client exists to exercise a real Damiao motor controller end-to-end. We need a deterministic, safe, sim-first test program that can send commands, check responses, and produce a timing report so that motor hardware bring-up and stack regression testing do not depend on running the full `Kuavo` robot.

## What Changes

- Add a new `DamiaoMotorTest` executable under `tools/` and a small shared header `tools/damiao_frame_utils.h` for MIT/PosVel/Velocity/PosForce encoding and decoding.
- Implement **Mode 1 — Direct test**: construct raw 13-byte CAN-over-UDP frames and call `UdpServer::sendMsg()` directly, bypassing `Motor`/`CAN`/`CANAPI`. Receive and decode responses via `UdpServer` subscriber callbacks.
- Implement **Mode 2 — Stack test**: use the `Motor` class API (`enableMotor()`, `disableMotor()`, `setMitControl()`, `getRegParam()`) so the full `Motor → CAN → CANAPI → UdpServer` path is exercised. For commands that require a CAN ID offset (`PosVel`, `Velocity`, `PosForce`, parameter writes), the tool builds the correct frame and sends it through `UdpServer::sendMsg()` while routing responses through `Motor`.
- Support configurable motor IDs, UDP endpoints, and motor limits via CLI.
- Provide a human-driven interactive shell for manual testing and an automatic/scripted run mode for regression use.
- Generate a timing report at the end: command counts, round-trip latency statistics, and per-motor sent/received frame counts.
- Default to running against `DamiaoSimulator` first; gate real-hardware motion behind explicit safety flags (`--allow-motion`, `--allow-write`).

## Capabilities

### New Capabilities
- `damiao-motor-test`: Active test tool for Damiao motor controllers, covering both direct UDP-CAN frame injection and full `Motor` stack command/response verification.

### Modified Capabilities
- `lib/common/Config.h`: adds a non-const `udp()` accessor so the tool can override UDP endpoints from the CLI without duplicating the settings struct.

## Impact

- `tools/CMakeLists.txt`: add the new `DamiaoMotorTest` target.
- `tools/DamiaoMotorTest.cpp` and `tools/damiao_frame_utils.h`: new source files.
- `lib/common/Config.h`: minimal accessor addition (no runtime robot behavior change).
- Safety: the tool can send CAN commands that move or heat real motors; motion and parameter-write commands require explicit opt-in flags.
