# Design

## Context

See proposal.md for motivation and `doc/kuavo_DracoBip_sync_solution.md` for the full timeline and budget. Facts that shape the Kuavo side:

- `ControlTick::run` schedules from `now + period` at start and re-bases to `t1 + period` after an overrun; the controller counts from its own start and re-bases to `now`. Nothing ties the two phases together.
- `Legged::controllerPeriodic` today validates, reads the command, dispatches, then samples and publishes.
- `Robot::attachSharedMemory` calls `checkRate` (warn once) and starts the tick; `detachSharedMemory` stops it. The tick's period is fixed at construction from `control.leg_hz`.
- The header has 44 bytes free between `lifecycle_state` (offset 16) and `imu_stage` (offset 64); the motor staging block has a 40-byte tail pad; the command has a 4-byte pad at offset 420. Kuavo's `include/mercury_shm.h` is today the only copy: Controller_Bip compiles against it through its `KUAVO_INCLUDE_DIR` build variable (corrected 2026-12-23; the earlier wording had it the other way round).
- Both machines run Linux with 64-bit lock-free atomics; glibc exposes `futex` only through `syscall()`.
- The controller's rate is a compile-time 400 Hz published in `control_freq_hz`, used in 26 places across eight controller and simulator files.

Containers after the change (lightweight C4 container sketch, ASCII):

```
  Pi 4B, PREEMPT_RT
  +------------------------------------------------------------------------------+
  |  core 2                        shared memory, layout v8          core 1       |
  |  +---------------------------+   +---------------------------+   +----------+|
  |  | Kuavo (Robot process)     |   | mercury_robot_ipc         |   | dracobip ||
  |  |  legs tick (ControlTick)  |   |  header: control_freq_hz, |   | _service ||
  |  |   grid wake G(N)          |-->|   leg_tick_seq (futex     |<--|  grid    ||
  |  |   left, right: publish    |   |   word), leg_tick_ns,     |   |  wake at ||
  |  |   frame hook (Robot):     |   |   leg_wake_ns             |   |  G(N)+off||
  |  |    timestamps, seq++,     |   |  motor_group_{a,b}_stage: |   |  futex   ||
  |  |    FUTEX_WAKE             |   |   + cmd_sequence_applied, |   |  check   ||
  |  |   left, right: dispatch   |   |     replies_mask          |   |  compute ||
  |  |  Legged: read cmd, sample,|   |  cmd_buffers: + frame_    |   |  publish ||
  |  |   publish, then dispatch  |   |     tick_seq              |   |  command ||
  |  |  ImuReader (can1, 500 Hz) |-->|  imu_stage                |   |          ||
  |  +---------------------------+   +---------------------------+   +----------+|
  +------------------------------------------------------------------------------+
            ^ builds against                                   ^ owns
            |  mercury_shm.h fetched at a pinned commit         |
            +--------------------- Controller_Bip repository ---+
```

- Boundaries: Kuavo writes the sensor side and the tick fields; the controller writes the command and its heartbeat. The header file has one owner.
- The futex word is the existing-style 32-bit atomic counter; no other synchronisation object exists.
- Assumption: the controller side (grid wake, futex wait, tag, plant wake) lands in the Controller_Bip change before Kuavo's verification runs.

## Goals / Non-Goals

**Goals:**
- Phase between the tick and the controller set by the shared clock; every controller tick computes on the frame published in the same tick, or knows it did not.
- Double dispatch and skipped commands become countable from the layout, not inferred from logs.
- The scheduler stays independent of the shared-memory layout and keeps its unit test.
- One source for the layout header.

**Non-Goals:**
- Controller-side code (separate change in Controller_Bip).
- Hardware exchange-time measurement (TD-004 items 1 to 3).
- A 200 Hz or classic-CAN fallback.
- Making the controller's rate runtime-configurable.

## Decisions

**D1. Wake mechanism is a futex on `leg_tick_seq`.** The counter is the truth about frame readiness; the futex only lets the controller sleep on it with an absolute `CLOCK_MONOTONIC` deadline. Kuavo's side is `fetch_add(1, release)` then `syscall(SYS_futex, &seq, FUTEX_WAKE, 1)`, one syscall of a few microseconds per tick, no private flag because the word is cross-process. Alternatives rejected: a named semaphore (second object with its own count and lifecycle; a controller restart under an attached Kuavo leaves Kuavo posting to an orphan unless detach and attach close and reopen it; stale `/dev/shm/sem.*` breaks `O_EXCL`), an unnamed `sem_t` in the header (ties the layout to the glibc ABI).

**D2. Grid alignment: `next = (now / period + 1) * period`; overrun re-base to the next grid point.** Both sides compute the grid from the same integer period, so the phase survives either side's restart or overrun. The tick's period stays the configured one; D4 guarantees it equals the controller's.

**D3. The epilogue is a hook, not part of ControlTick.** `ControlTick::setTickEpilogue(std::function<void(uint64_t gridNs)>)`, called once per tick after the last member stepped, mirrors `setBusMonitor`. Robot installs the function that writes `leg_tick_ns = gridNs`, `leg_wake_ns = now`, bumps the counter and wakes. Behind `control.wake_controller` (default true); when false the timestamps and counter are still written, only the wake is skipped. `test_control_tick` is unchanged and ControlTick has no include of the layout. **Revised 2026-12-24 (Pi run, tasks 9.1 and 9.2):** the hook is `setFrameHook` and runs between two member phases. `ControlTickMember::tickStep` is the publish phase (validate, read the command, sample, publish) and the new `tickDispatch` is the dispatch phase (the MIT frames); the tick runs every member's publish phase, then the hook, then every member's dispatch phase. Measured with the hook after the dispatch, the wake came 247 to 450 us after the grid (the ten socket writes of both legs), so a controller at offset 150 us waited in the futex every tick and read at about +300 us. With the hook before the dispatch the controller's phase depends only on sampling and publishing, which is the same on vcan and on the CAN FD bus. `test_control_tick` section 7 checks the order.

**D4. Rate mismatch refuses to enable.** At attach, if `control_freq_hz` differs from `control.leg_hz`, Robot logs an error naming both values and leaves both legs disabled: the tick runs (so staging and heartbeat observation continue) but the command path is gated off until the rates agree, which on a live system means a restart with matching configuration. This supersedes D12 of `one-tick-leg-control-canfd` and retires D13: under this scheme the controller's dt is the leg period, and 400 Hz on classic CAN does not fit the budget. The `control.leg_hz` range check stays; the config comment states that only 400 passes against the shipped controller.

**D5. Sample and publish before dispatch; the command is read and judged first.** Order of a step: validate, read the command (a copy) and decide whether it will be dispatched, sample the motors, publish the frame, dispatch. The controller gets the frame at the earliest useful point of the tick and the frame is independent of this tick's bus work. Reading the command before the publish costs a 440-byte copy and lets the frame carry this tick's `cmd_sequence_applied` (D6) instead of the previous tick's; the frame's motor data is still the replies to the previous dispatch. `controller_duration_us` keeps measuring the whole step; since the block is published before the dispatch, it carries the previous tick's whole-step duration, one tick behind. (Apply session 2026-12-23: the proposal's "sample, publish, read, dispatch" became "read, sample, publish, dispatch" for this reason.) (2026-12-24: the dispatch moved into `Legged::controllerDispatch`, the second phase, so both legs publish before either dispatches; the frame content is unchanged.)

**D6. Two new per-leg fields in the staging block.** `cmd_sequence_applied` (the `Command::sequence` this tick dispatches after publishing the frame, 0 when the leg is disabled, the command is stale or none has arrived) and `replies_mask` (bit i set when motor i's last update time is newer than the start of the previous tick's dispatch, the moment before its first command frame went out; 0 when the previous tick dispatched nothing. The start, not the end: on the simulated bus a motor's reply can arrive while the later command frames of the same dispatch are still being written, and measured from the end that reply counted as missing). An incomplete exchange is a tick whose `replies_mask` lacks a motor the previous tick commanded. The first makes double dispatch and skips countable; the second makes a partial exchange visible per tick instead of hiding behind the 100 ms responsiveness timeout. Both sit in the 40-byte tail pad; the block stays 192 bytes.

**D7. Header fields: grid time and wake time, both atomic 64-bit.** `leg_tick_ns` is the reference every reader measures lateness against; `leg_wake_ns - leg_tick_ns` is the distribution that sets the controller's offset. Plain 64-bit stores would be a data race in the language even where the hardware makes them atomic.

**D8. Kuavo fetches the header from Controller_Bip at a pinned commit.** (Controller_Bip change `controller-leg-tick-sync` first moves the file there, since it has no copy of its own today.) `cmake/MercuryShmHeader.cmake`: one `git fetch --depth 1` of the pinned commit (`MERCURY_SHM_COMMIT`) from `MERCURY_SHM_REPO`, then a checkout of the single file into the build directory; an `INTERFACE` target `mercury_shm` carries the include directory and `framework` links it publicly, so every target gets `<mercury_shm.h>`. `include/mercury_shm.h` is deleted. A layout bump is an explicit pin change in one line. Apply session 2026-12-23: the proposal named `FetchContent_Declare` of the repository, as for spdlog and Eigen; that clones the whole repository (a 66 MiB pack, since FetchContent cannot shallow-fetch a hash), where the depth-1 fetch of one commit moves about 9 MB. For development, `-DMERCURY_SHM_REPO=/path/to/clone` fetches from a local clone and `-DMERCURY_SHM_HEADER_DIR=` uses a file in place. Alternative rejected: two copies with a build-time hash check (works only when both repos are present).

**D9. Late commands counted on the Kuavo side from the tag.** When the dispatched command's `frame_tick_seq` is older than the previous tick's counter value, the leg counts a late command; when `cmd_sequence` equals the one dispatched last tick, it counts a repeat. Both go into the per-second `[legs]` log line next to the existing counters.

**D10. IMU at 500 Hz.** Alone on `can1` at 1 Mbit/s: 1500 frames per second, 17 to 20 % bus load, a 0.4 ms burst per 2 ms cycle, 6 to 12 % of CPU 3 in SPI1 interrupt rounds. Every controller tick then sees a fresh sample. Kuavo only changes the configured rate, the simulator default and the unit flag; the reader's cycle assembly and the 50 ms staleness timeout need no change.

## Risks / Trade-offs

- The whole verification of phase lock needs the Controller_Bip change. Kuavo alone can prove the grid, the fields and the counters against `shm_test_producer` and the existing bench producer, but the phase histogram needs the real controller on the Pi.
- Pinning the header to a Controller_Bip commit means a Kuavo build now needs network access once, like its other fetched dependencies; the VM and the Pi both have it.
- Refusing on a rate mismatch removes the only configuration-level fallback. If the HAT bench (TD-004) shows FD at 5 Mbit/s is not viable, the remedy is a controller rebuild at a lower rate together with `control.leg_hz`, not a config edit.
- The futex wake is a syscall on the tick thread every tick, a few microseconds on core 2. A waiter flag could skip it when the controller is not blocked; not worth the extra state until measured.
- The `replies_mask` compares motor update times with the previous dispatch time; a motor that replies after the grid point is reported as missing for that tick even though its data arrives microseconds later. That is the intended signal, but on a non-RT VM it will fire on scheduling pauses and must be read with the overrun counter.

## Open Questions

- Does the LPMS-IG1 CAN variant stream at 500 Hz? Confirmed with the vendor tool, not here. If its maximum is 400 Hz, D10 uses that value.
- Controller per-tick cost on the Pi and the `leg_wake_ns - leg_tick_ns` distribution: measured in the Pi run; they set the controller's offset and wait cap, which are Controller_Bip flags.
- Which Controller_Bip commit to pin: `e790b1aa29e9eec08ededf62f1c1dc2986ebacbe` (Controller_Bip commit A of `controller-leg-tick-sync`, "Own the shared-memory header: mercury_shm.h layout v8 with tick_wait/tick_wake", 2026-12-23; the controller behaviour is commit B, `720d761`). Resolved. The pin is fetchable from GitHub once Controller_Bip's `mujoco-sim` branch is pushed; until then builds use `-DMERCURY_SHM_REPO` pointing at the local clone.
