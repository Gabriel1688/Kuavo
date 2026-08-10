## Context

The codebase already has a passive `DamiaoSimulator` (`tools/DamiaoSimulator.cpp`) that receives UDP-CAN frames, updates simulated motor state, and sends back feedback frames. It is a good receiver for protocol testing but not an active test client. The production motor stack is `Legged → Motor → CAN → CANAPI → UdpServer → UDP → motor controller`. There is no standalone tool that exercises this stack against a real or simulated motor controller in a controlled way.

## Goals / Non-Goals

**Goals:**
- Provide an active `DamiaoMotorTest` executable that can talk to `DamiaoSimulator` first, then to real Damiao motor controllers.
- Support two modes: direct `UdpServer` frame injection and full `Motor` class stack test.
- Allow configurable motor IDs and automatic left/right `UdpServer` routing.
- Provide an interactive shell for manual testing and a scripted mode for regression runs.
- Emit a timing/report at the end.
- Gate motion and parameter-write commands behind explicit flags for real hardware.

**Non-Goals:**
- Do not modify `Motor`, `CAN`, `CANAPI`, or `UdpServer` behavior in Option A.
- Do not add `Legged` or SHM entry points in Option A (they can be added later).
- Do not implement automated physical assertions (e.g. "motor must move 0.1 rad"); the tool reports values and lets the operator verify them.

## Decisions

### One executable with two sub-commands
- **Decision**: `DamiaoMotorTest` supports `direct` and `stack` sub-commands.
- **Rationale**: Keeps build and usage simple; shares protocol encoding/decoding and CLI parsing helpers. Two separate binaries would duplicate the frame helpers already present in `DamiaoSimulator.cpp`.

### `direct` mode bypasses `Motor`/`CAN` and uses `UdpServer::sendMsg` directly
- **Decision**: The direct mode builds a `CANFrameId` and an 8-byte payload and calls `UdpServer::getInstance(0/1).sendMsg(..., reply=false, ...)`.
- **Rationale**: This tests the protocol encoder/decoder and the network path without relying on `CANAPI` handle mapping or `Motor` state. It answers "does the motor controller understand our raw frames?"
- **Alternative considered**: Raw UDP socket with `sendto`. Rejected because `UdpServer` already manages socket lifecycle, port binding, and response dispatch, and the user explicitly requested `UdpServer::sendMsg()`.

### `stack` mode uses `Motor` class API (with direct UdpServer frames for CAN-ID-offset commands)
- **Decision**: The stack mode loads `Config`, initializes both `UdpServer` instances via `hal::init::InitializeCANAPI()` (which avoids blocking on `InitializeHAL()`'s DriverStation wait), creates `Motor` objects per CLI IDs, and calls `enableMotor()`, `setMitControl()`, `getRegParam()`, etc. For commands that require a CAN ID offset (`PosVel`, `Velocity`, `PosForce`, and parameter writes with values), the tool builds the correct `CANFrameId` and sends the frame directly through `UdpServer::sendMsg()` while the `Motor` subscriber still receives the state/parameter feedback via `Motor::callback()`.
- **Rationale**: `InitializeHAL()` waits for a DriverStation connection, which is undesirable for a standalone test tool. `InitializeCANAPI()` starts the UDP-CAN stack without that wait. Using the `Motor` API verifies the full `Motor → CAN → CANAPI → UdpServer` path for MIT and parameter reads; direct `UdpServer` frames are used only where the `Motor` class API does not set the required CAN ID offset or parameter payload.
- **Alternative considered**: `Legged` message/SHM entry point. Rejected for Option A because `Legged` is tied to 6-motor contiguous legs and requires SHM/staging setup. It will be a natural follow-up once `Motor` class tests are stable.

### One or two `UdpServer` instances chosen by motor ID
- **Decision**: In `direct` mode the tool computes `serverId = (id < Config::instance().motor().maxCanDevice) ? 0 : 1`, matching `CAN.cpp`/`CANAPI.cpp`. In `stack` mode this routing is inherited from `CAN::registrateCallback()`.
- **Rationale**: Keeps behavior identical to the production stack. Supports testing a single motor, one leg, or both legs.

### UDP and motor-limit overrides from the CLI
- **Decision**: The tool accepts `--remote-ip`, `--local-port`, `--remote-port`, and `--limits p,v,t`. It overrides the loaded `Config` UDP settings before starting `UdpServer` and uses the provided limits to encode/decode MIT frames in `direct` mode.
- **Rationale**: This lets a single binary target `DamiaoSimulator` (default loopback/ports) or real hardware without editing `config.yaml`. A small non-const `Config::udp()` accessor was added to `lib/common/Config.h` to enable in-process overrides without duplicating the UDP settings struct.
- **Trade-off**: Modifies `lib/common/Config.h` (not `lib/motor`), but only adds a non-const accessor; it does not change runtime robot behavior.

### Asynchronous feedback handling
- **Decision**: In `direct` mode, `UdpServer` receives UDP-CAN responses on a background thread. Responses are dispatched through `CANAPI` callback registration to a `DirectMotorState` whose `app` pointer routes back to `DamiaoMotorTest` for feedback decoding and per-command latency tracking. An `std::atomic<DamiaoMotorTest*>` is used for the global singleton to avoid data races when the receive thread invokes the static callback.
- **Rationale**: The production stack uses callbacks from the `UdpServer` reader thread; the test tool mirrors this. Latency is measured with `std::chrono` and correlated to the last-sent command in the response handler.

### Motion and write safety gating
- **Decision**: Any command that can energize or move the motor requires an explicit flag: `enable`/`mit`/`posvel`/`vel`/`posforce` require `--allow-motion`; `write` requires `--allow-write`.
- **Rationale**: This prevents accidental activation of real hardware during passive inspection (`status`/`get`).

### Interactive shell first, scriptable second
- **Decision**: Default to an interactive REPL. Add `-script <file>` for automatic runs.
- **Rationale**: Manual testing of real hardware is the first use case. A script mode re-uses the same command parser for regression tests against `DamiaoSimulator`.

### Timing/report at end, not per-command
- **Decision**: Aggregate latencies and per-motor frame counts and print them on `report` or exit.
- **Rationale**: Motor responses are asynchronous (fire-and-forget MIT, parameter replies via callback). Per-command blocking would distort timing and is not how the production loop works. Aggregated statistics are more useful for diagnosing packet loss and latency.

### Shared frame encoding helpers
- **Decision**: Put protocol helpers (`double_to_uint`, `uint_to_double`, MIT packing, parameter query packing) in a small header under `tools/` and reuse them from `DamiaoSimulator.cpp` if possible.
- **Rationale**: Avoids duplicating the Damiao protocol logic. The existing `DamiaoSimulator.cpp` has the same functions; extracting them into `tools/damiao_frame_utils.h` lets both tools stay consistent.

## Risks / Trade-offs

| Risk | Mitigation |
|---|---|
| Tool sends real motion commands to an unsecured motor | `mit`/`posvel`/`vel`/`posforce` require `--allow-motion`; `write` requires `--allow-write`. |
| Parameter write with wrong value bricks a controller | `--allow-write` is required and not enabled by default. |
| Tool exits while motor is enabled | SIGINT/SIGTERM handlers send `disable` to all tested IDs before `main` returns. |
| Hard to distinguish hardware failure from stack bug in `stack` mode | Start with `direct` mode against `DamiaoSimulator` to verify protocol; then run `direct` against real hardware; then `stack` mode. |
| `UdpServer` singleton state interferes with running `Kuavo` | The tool assumes the target UDP ports are free. Running against `DamiaoSimulator` avoids conflict. For real hardware, `Kuavo` must not be running. |
| Fire-and-forget makes per-command latency ambiguous | Report uses callback receipt time, not a synchronous round-trip. Document that latency includes dispatch + UDP RTT + controller processing. |

## Migration Plan

1. Implement and test `DamiaoMotorTest` against `DamiaoSimulator` on `127.0.0.1`.
2. Run scripted smoke tests in CI (no real hardware needed).
3. For real hardware, run `direct` mode read-only (`get`, `status`) first, then `enable`/`disable`, then `--allow-motion` with small setpoints.
4. Once stable, extend to `Legged`/SHM entry points in a follow-up change.

## Open Questions

1. Should the direct mode also expose the raw received 13-byte UDP-CAN frame (header + CAN ID + data), or only the decoded 8-byte payload? The current `UdpServer` subscriber callback only receives the 8-byte payload.
2. Should the MIT command in direct mode encode data using the same helpers as `Motor.cpp` or share a new `tools/damiao_frame_utils.h`? Extraction keeps the two in sync.
3. Should the timing report include per-motor `commandsSent`/`feedbacksReceived` from `Motor` in stack mode, or only tool-internal counters? `Motor` already exposes these counters, so we can reuse them.
