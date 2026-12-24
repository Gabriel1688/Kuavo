# Kuavo / Controller_Bip tick synchronisation: proposal

Status: proposal only, nothing implemented. First written 2026-12-23 against
Kuavo kuavo_spi aa3cc95 and Controller_Bip mujoco-sim f203526; revised the
same day after review and interview (decisions listed in section 13).
Shared-memory layout v7 was live when written; v8 landed on 2026-12-23 (Controller_Bip commits `e790b1a` and `720d761`, Kuavo change `leg-tick-controller-sync`).

## 1. Problem

Both loops run at 400 Hz on the same Pi but free-run against each other:

- Kuavo's `legs` tick (ControlTick, FIFO 90, core 2) wakes with
  `clock_nanosleep(TIMER_ABSTIME)` on a schedule that starts at
  `now + period` when the thread starts, and on an overrun re-bases to
  `t1 + period` (lib/robot/ControlTick.cpp:89,137).
- dracobip_service (FIFO 84, core 1) in its default clock mode counts from
  its own start time and on an overrun re-bases to `now`
  (DynaController/dracobip_service_main.cpp:114,135). Its `--frame-sync`
  mode instead spins with `sched_yield` until *either* leg sequence
  advances (DracoBipShmInterface.cpp:153-157), then re-bases to `now`.

The phase between the two loops is therefore arbitrary and drifts on every
overrun. The consequence is predicted in Controller_Bip tech_debt.md item
4.4a: the leg frame age at the controller read wanders over a full period,
and a command is periodically dispatched twice while the next is skipped.
No measurement of this exists yet on the Pi; the v8 counters in section 8
are what make it measurable. The either-leg wait can also read the right
leg one tick late, because the tick publishes left then right.

## 2. Principle

Two mechanisms, each doing the one thing it is good at:

1. **The hardware timer sets the phase.** CLOCK_MONOTONIC on the Pi 4 is
   the ARM generic timer, one 54 MHz system-wide counter. Both processes
   schedule their wakeups on the same absolute grid derived from that
   counter, so core 1 and core 2 are woken by the same timebase within a
   microsecond; the remaining spread is scheduler latency, about 20 to
   50 us a side on the RT kernel. No IPC is needed for the phase.
2. **The tick counter confirms readiness.** The tick increments
   `leg_tick_seq` in the header once both leg frames are published and
   wakes any waiter on that word with a futex. The controller, already awake
   on its grid slot, checks the counter before computing. In the normal case
   the counter has already advanced and the check is one atomic load with no
   syscall; in the late case the controller blocks on the futex for at most
   a short deadline instead of spinning or guessing.

Default data flow is pipelined: the frame published at tick N carries the
motor replies to the command dispatched at tick N-1; the controller computes
on it during tick N; the result is dispatched at tick N+1. Sense-to-act
latency is fixed at one period plus the exchange time, about 3.2 to 4.9 ms
depending on a motor's position in the burst, instead of wandering by a full
period. Per motor it is constant, because the dispatch order is fixed.

Only the tick advances the counter. The IMU reader never touches it
(section 5.3).

## 3. Timeline per 2.5 ms tick

| t (us)    | Core | Who         | Step |
|-----------|------|-------------|------|
| 0         | 2    | legs tick   | wake on grid point G(N) |
| 0-60      | 2    | legs tick   | read the Command written during tick N-1 (both legs), sample 10 motors (replies to tick N-1 are complete, see 7f.9), record the per-leg reply mask, publish left then right staging block; the frame hook writes `leg_tick_ns = G(N)`, `leg_wake_ns = now`, increments `leg_tick_seq`, `FUTEX_WAKE` |
| 60-150    | 2    | legs tick   | dispatch 10 MIT frames on can0 (left, then right), after the hook |
| offset    | 1    | controller  | wake on G(N) + offset (offset set from measurement, section 6) |
| offset+10 | 1    | controller  | counter already advanced: no wait, read three blocks, check both leg sequences advanced |
| ...       | 1    | controller  | estimator + WBC (cost on the Pi to be measured, section 6) |
| ...       | 1    | controller  | publish Command tagged with `frame_tick_seq = N` |
| 150-1900  | bus  | motors      | exchange for tick N completes (worst case 1.9 ms, modelled in 7f.9, measured by TD-004 item 2) |
| 2500      | 2    | legs tick   | G(N+1): sample, publish, wake, dispatch the command from tick N |

Controller compute window: period - offset - wake jitter - publish time,
about 2.2 ms with a 150 us offset. The only recorded controller cost is
0.25 ms per tick on an i7-7700 before the 4e fixes (tech_debt section 4e);
the Pi 4 figure is unmeasured and is the first measurement in section 11.

Why the pipeline is forced at 400 Hz (section 12): sample to command-ready
needs offset + compute + publish, about 1.1 ms; dispatch to last reply is
1.9 ms worst case. The sum, 3.0 ms, exceeds the 2.5 ms period, so no
same-tick scheme exists. The price is about 1.4 ms of idle between command
publish and the next grid point.

## 4. Kuavo side

### 4.1 Grid-aligned tick (ControlTick)

- Wake time is a grid point, not start-relative:
  `next = (now / period + 1) * period`.
- Overrun re-base snaps to the next grid point, never to `t1 + period`,
  so the phase survives an overrun. Overrun counting unchanged (D11).
- The period is derived from `control_freq_hz` in the header, which the
  controller publishes from its compile-time rate (400). Kuavo's
  `control.leg_hz` must equal it (4.4); both grids then use the same
  integer period and the alignment is structural.

### 4.2 Step order in Legged::controllerPeriodic

Today: validate, read command, dispatch, sample, publish. Proposed:
validate, **sample, publish**, then read command, dispatch. Reasons:

- The controller gets the frame at the earliest instant of the tick, which
  maximises its compute window.
- The sampled frame is independent of this tick's dispatch.
- The leg records `cmd_sequence_applied` (the controller command sequence
  it dispatched, 0 when disabled) into its staging block, which makes
  double dispatch and skipped commands countable (section 8).
- The leg records `replies_mask`: bit i set when motor i's last update is
  newer than the previous dispatch time. A partial exchange (a reply that
  did not make it before the grid point) is then visible per tick, instead
  of hiding behind the 100 ms responsiveness timeout.

`controller_duration_us` keeps measuring the whole step in the new order;
the field description moves with it.

### 4.3 Frame hook and wake

ControlTick gains `setFrameHook(fn(gridNs))` beside `setBusMonitor`. The tick runs two member phases, publish (`tickStep`) and dispatch (`tickDispatch`), and the hook runs between them (decision of 2026-12-24; the first build had it after the dispatch, see section 6).
Robot installs a function that, after both legs have published and before either dispatches:

1. stores `leg_tick_ns = G(N)` and `leg_wake_ns = now` (atomic 64-bit stores),
2. increments `leg_tick_seq` (release order),
3. calls `futex(&leg_tick_seq, FUTEX_WAKE, 1)`, one syscall of a few
   microseconds on core 2 per tick.

ControlTick itself stays free of the shared-memory layout and
`test_control_tick` section 7 checks the hook position. The hook is behind
`control.wake_controller` (default true). The IMU reader, the main thread
and the can-rx thread never touch the counter. A missing IMU sample does not
delay the wake: the CAN schedule is the master clock and is not coupled to
the IMU bus.

### 4.4 Rate guard

The controller's rate is a compile-time 400 Hz published in
`control_freq_hz`. Under this scheme the controller's dt is the leg period,
so a mismatch with `control.leg_hz` is a refusal to enable the legs, with a
message naming both values. This replaces the once-only warning of the
archived decision D12 and retires D13, the classic 1 Mbit/s fallback at
200 Hz: 400 Hz on classic CAN does not fit the budget, so CAN FD on the
motor bus becomes a requirement rather than the preferred layout. The
`control.leg_hz` range check (100..1000) stays, but only 400 passes the
attach guard; the config comment says so.

## 5. Controller side

### 5.1 Grid-aligned wake

dracobip_service wakes at `G(N) + offset` on CLOCK_MONOTONIC with
TIMER_ABSTIME, where `G(N) = (now / period + 1) * period` on first entry
and `+= period` afterwards. On overrun, re-base to the next grid point +
offset. `offset` is a flag; its default is set from the Pi measurement
(section 6).

### 5.2 Check-and-wait in the bridge

```
seq = leg_tick_seq.load(acquire)
if seq == last_seen:
    rc = futex(&leg_tick_seq, FUTEX_WAIT_BITSET, last_seen,
               deadline = G(N) + offset + wait_cap, CLOCK_MONOTONIC absolute)
    loop on EINTR; EAGAIN means the counter moved: re-load
if seq > last_seen:
    missed_frames += seq - last_seen - 1          // frames that went by unread
    read imu_stage, motor_group_a_stage, motor_group_b_stage (tear-safe reads)
    require both leg sequences > last read; else count partial_frame, re-read once
    frame_tick = seq; last_seen = seq
else (ETIMEDOUT):
    late_frames++; keep the previous leg frame; set the leg stale mask bits;
    read imu_stage anyway (fresh at 500 Hz); continue the tick
```

No `FUTEX_PRIVATE_FLAG`: the word is shared across processes. `wait_cap`
bounds the block; normal case: the counter advanced at about 60 us, the
controller wakes at the offset, the load sees the new value, no syscall.

The `--frame-sync` yield spin is removed. The frame-wait timeout of 100 ms
becomes `wait_cap`. A tick that ran on a timeout is counted as
`late_frames`, separately from overruns.

### 5.3 IMU data

The IMU moves from 250 Hz to 500 Hz. It is the only node on can1, so at
1 Mbit/s classic the cost is 1500 frames per second, 17 to 20 % bus load,
a 0.4 ms burst per 2 ms cycle, and 6 to 12 % of CPU 3 in threaded
interrupt rounds on SPI1 (one GPIO interrupt per event, 60 to 80 us each,
SPI transfers polled). The controller then sees a fresh sample on every
tick; one tick in five sees two and uses the latest. Kuavo-side changes:
`imu.rate_hz`, the IMU simulator default and its unit flag, the plan's
750 frames per second figures.

The estimator integrates the gyro with the servo period on every tick
(StateEstimator/BasicAccumulation.cpp:39) regardless of whether the IMU
sample changed. At 500 Hz this is time-correct. It is recorded in
Controller_Bip tech debt as a low-priority robustness note, since an IMU
that drops back to 250 Hz or stalls would reproduce the held-sample
integration silently; the fix is to advance only when `imu_stage.sequence`
changed, with dt from the IMU timestamp delta. Whether the CAN variant of
the LPMS-IG1 streams at 500 Hz is confirmed with the vendor tool, not here.

### 5.4 Command tag

`GetCommand` writes `frame_tick_seq = frame_tick` into the Command. If
`leg_tick_seq` has advanced between the read and the publish, the command
will be dispatched one tick late: count `late_commands`.

### 5.5 Kuavo absent or stalled

The controller keeps its grid. The futex wait times out every tick,
`late_frames` climbs, the stale mask is set, and the existing
`controller_heartbeat_ns` keeps Kuavo's side informed. When frames return,
the first successful check resumes normal operation with no restart and no
object to reopen. The MuJoCo ShmPlant increments the same counter and wakes
the same word after publishing its three blocks, so lockstep simulation and
hardware use one controller path.

## 6. Parameters

| Name | Default | Basis |
|------|---------|-------|
| period | 2.5 ms | `control_freq_hz` = 400 in the header; `control.leg_hz` must match |
| offset | measured 2026-12-24 on the Pi: the wake (`leg_wake_ns - leg_tick_ns`) is at +247 to +450 us (median 298, p99 429) because it follows both legs' dispatch; at 150 us the controller waits in the futex every tick and reads at about +300 us. Decision 2026-12-24: the wake moved before the dispatch (frame hook between the publish and dispatch phases), offset stays 150 us; measured 2026-12-24 after the change over ten minutes: min 61, median 90, p99 126, max 144 us, controller phase 155 to 181 us, frame age at read median 123 us | tick wake jitter + sample and publish of both legs |
| wait_cap | 300 us; with offset 150 the deadline (+450) equalled the max wake seen, 0 late frames in 60 s | covers a tick late by one worst-case cyclictest max (~100 us) twice over |
| wake_controller | true | Kuavo config |
| compute window | period - frame arrival | about 2.2 ms: the frame is read at about +300 us |
| slack after WBC | compute window - Pi per-tick cost | about 1.4 ms: controller compute mean 525 to 577 us, max 835 us (Pi, 2026-12-24) |

Offset too small: the controller blocks inside `wait_cap`, which costs one
futex wait plus the wake latency, tens of microseconds on the RT kernel,
every tick. Offset too large: compute window shrinks one-for-one. Measure
the distribution of (`leg_wake_ns` - `leg_tick_ns`) and set offset at its
p99.9 plus 50 us.

## 7. Wake mechanism

Chosen: **futex on `leg_tick_seq`**. The counter is already the truth about
frame readiness; the futex only lets the controller sleep on it with an
absolute CLOCK_MONOTONIC deadline (`FUTEX_WAIT_BITSET`, no private flag,
no `FUTEX_CLOCK_REALTIME`). Nothing is created, named, unlinked or
reopened; a restart of either side needs no handshake; missed frames are a
sequence difference, not a drained count. The cost is a raw `syscall()`
wrapper in each repo (glibc has no futex API) and Linux only, which both
targets are.

Rejected after review:

- Named semaphore: a second object with its own count, lifecycle and
  permissions. A controller restart while Kuavo stays attached leaves Kuavo
  posting to an orphaned semaphore and the new controller timing out every
  tick with no error unless detach and attach close and reopen it; a
  hand-started controller fails on O_EXCL against a stale
  `/dev/shm/sem.*` file; a drain loop reconciles its count with the counter.
- Unnamed `sem_t` in the header: ties the layout to the glibc ABI and cannot
  be re-initialised by a restarted controller under a live reader.

## 8. Shared-memory additions (layout v8)

| Field | Where | Size | Purpose |
|-------|-------|------|---------|
| `leg_tick_seq` | header, offset 20 | u32 atomic | tick counter, futex word, frame tag source |
| `leg_tick_ns` | header, offset 24 | u64 atomic | grid point G(N) of the latest tick |
| `leg_wake_ns` | header, offset 32 | u64 atomic | time of the wake; (`leg_wake_ns` - `leg_tick_ns`) tunes the offset |
| `cmd_sequence_applied` | MotorGroupStageData, offset 152 in the 40 B tail pad | u64 | command sequence this tick dispatched (0 = disabled) |
| `replies_mask` | MotorGroupStageData, offset 160 | u8 | bit i: motor i replied since the previous dispatch |
| `frame_tick_seq` | Command, in `_pad_cmd` at offset 420 | u32 | tick the controller computed from |

Struct sizes unchanged (64, 192 and 440); header offsets of every existing
field unchanged; 24 bytes of the header gap remain free; `version` bumps to
8 so a v7 peer refuses to pair. The header is owned by Controller_Bip from
v8 on; Kuavo fetches it at build time from a pinned commit instead of carrying
a copy: one shallow `git fetch` of that commit and a checkout of the single
file (`cmake/MercuryShmHeader.cmake`), about 9 MB, where a FetchContent clone
of the repository would move its whole 66 MiB pack. Before v8 the Kuavo
checkout held the only copy: Controller_Bip compiled against it through its
`KUAVO_INCLUDE_DIR` build variable, so the ownership move created the file
there and dropped that variable (Controller_Bip change
`controller-leg-tick-sync`, commit `e790b1a`; the pin in Kuavo).

## 9. Failure modes

| Event | Behaviour |
|-------|-----------|
| Tick late by < wait_cap | controller blocks briefly on the futex, frame consumed, no loss |
| Tick late by > wait_cap | controller computes on held legs plus fresh IMU, `late_frames++`, stale mask, command tagged with the old tick; next tick sees a sequence jump of 2 and counts `missed_frames` |
| Tick overrun | re-base to next grid point; one frame skipped; controller sees it as a late frame once |
| Partial exchange | `replies_mask` short by the late motors; counted per leg in the per-second log and by shm_inspect |
| Controller stalls | counter keeps advancing; on resume one read, `missed_frames` += the gap; Kuavo sees repeated `cmd_sequence`, existing heartbeat timeout disables legs |
| Controller dies | segment removed by unit StopPost; Kuavo detaches on heartbeat loss as today; nothing else to clean |
| Controller restarts | new segment, counter from 0; Kuavo reattaches as today, no handshake object to reopen |
| Kuavo dies | controller keeps its grid, times out each tick, stale mask set |
| Spurious wake / signal | EINTR loop; the sequence check guards against acting on an unchanged frame |
| Clock step (NTP) | none: both grids and the deadline are CLOCK_MONOTONIC |
| Rate mismatch | legs refuse to enable, message names both rates (4.4) |

## 10. Changes by file

Kuavo
- CMakeLists.txt, cmake/MercuryShmHeader.cmake: fetch `mercury_shm.h` from Controller_Bip at a pinned commit; delete include/mercury_shm.h.
- lib/robot/ControlTick.{h,cpp}: grid-aligned `next`, grid re-base, two member phases (`tickStep` publish, `tickDispatch` dispatch), `setFrameHook` between them.
- src/subsystems/Legged.cpp: `controllerPeriodic` reads and judges the command, samples and publishes; `controllerDispatch` sends the MIT frames in the second phase; write `cmd_sequence_applied` and `replies_mask`; pipeline and partial-exchange counters in the per-second `[legs]` log.
- src/Robot.cpp: install the frame hook (timestamps, counter, futex wake); rate mismatch becomes a refusal to enable.
- config/config.yaml, lib/common/Config.*: `control.wake_controller`; `imu.rate_hz` 500; comment on `control.leg_hz`.
- tools/imuSimulator.cpp, services/imu-simulator*: default 500 Hz.
- tools/test_shm_lifecycle.cpp, tools/mercury_controller.cpp: follow v8.
- doc/refactor/CAN-over-SPI/plan.md: IMU frames per second; doc/tech-debt.md TD-004 and the archived `one-tick-leg-control-canfd` design: D12 superseded, D13 retired.

Controller_Bip
- include/mercury_shm.h: v8 header, now the single source.
- DynaController/dracobip_service_main.cpp: grid-aligned wake with `--offset-us`, `--wait-cap-us`; remove the frame-sync spin; `late_frames` and per-tick cost in the 1 s status line.
- DynaController/DracoBip_Controller/DracoBipShmInterface.{hpp,cpp}: futex wrapper, check-and-wait per 5.2, both-legs condition, `frame_tick_seq` tag in `publishCommand`.
- DynaController/DracoBip_Controller/DracoBip_interface.cpp: pass the frame tick into `GetCommand`.
- Simulator/MuJoCo/ShmPlant.*: increment the counter and wake after publishing the three blocks.
- tools/shm_inspect.cpp, tools/shm_test_producer.cpp: v8; show tick counter, wake offset, frame tag, applied sequence, reply masks, derived pipeline depth.
- tech_debt.md: the IMU integration gating note (5.3).

## 11. Verification

Step 0, on the Pi, before the defaults are fixed: one 60 s run of
dracobip_service with the per-tick cost in its status line, and the
(`leg_wake_ns` - `leg_tick_ns`) distribution from Kuavo. Offset and wait_cap
in section 6 are set from these.

On this VM, hardware-free with the SocketCAN simulators (no real-time
privilege, so logic only), 60 s runs:

1. Pipeline: `cmd_sequence_applied` strictly increases by 1 per tick;
   applied-twice = 0, skipped = 0; `frame_tick_seq` of each dispatched
   command equals the tick before it, every tick.
2. Counters: `late_frames`, `missed_frames`, `late_commands`,
   partial exchanges all 0 apart from events attributable to VM pauses,
   which both logs show at the same instant.
3. Fault injection: SIGSTOP the controller 100 ms, expect Kuavo to disable
   on heartbeat and the controller to count the gap once on SIGCONT; SIGSTOP
   Kuavo, expect the controller to keep its grid, set the stale mask, and
   recover without restart.
4. Lockstep simulation parity run unchanged against the stage 3 baseline,
   proving the ShmPlant counter and wake do not alter controller behaviour.

On the Pi, hardware-free with the simulators installed there, 60 s runs:

5. Phase: histogram of (controller check time - `leg_tick_ns`), expect a
   peak at the offset with p99 under offset + 100 us and no second mode.
6. Syscalls per tick in the controller 0 in steady state, counted with
   `perf stat -e raw_syscalls:sys_enter` on its PID over 10 s (strace
   perturbs an RT loop).
7. Overruns 0 on both sides; 4.4a: leg frame age at the controller read is
   constant to within the wake jitter.

## 12. Alternatives considered

- Same-tick scheme (sample, compute and dispatch within one period): does
  not fit. Sample to command-ready is about 1.1 ms, dispatch to last reply
  1.9 ms worst case; the two must not overlap, and 3.0 ms exceeds 2.5 ms.
  Only possible if the measured exchange is under about 1.4 ms.
- Futex or semaphore alone (controller wakes only on the tick): no phase
  of its own, so a Kuavo overrun delays the controller instead of being
  observed; otherwise equivalent. The combined form keeps the controller
  on its own grid.
- Timers alone: phase without a handshake; the controller must guess the
  frame is present or spin on the sequence. The counter check makes it
  explicit and bounded.
- Controller as clock (tick waits on `cmd_sequence`): puts the CAN
  schedule behind controller jitter; rejected (also tech_debt 7f.9).
- Yield spin (current frame-sync): lowest latency, costs all of core 1
  and is exposed to RT throttling unless `sched_rt_runtime_us = -1`.
- Named or unnamed semaphore: section 7.
- Runtime-configurable controller rate so a 200 Hz fallback survives:
  the rate is a constexpr used in 26 places across eight files, including
  estimator filter cutoffs and the MuJoCo plant; not worth it for a
  fallback the budget rules out anyway.
- Both loops at different rates (e.g. controller 200 Hz): out of scope;
  the budget in 7f.9 is for 400/400.

## 13. Decisions (interview of 2026-12-23)

1. Wake mechanism: futex on `leg_tick_seq` (section 7).
2. Rate guard: controller stays at a compile-time 400 Hz; Kuavo refuses to
   enable on mismatch; D13 retired, CAN FD required (4.4).
3. IMU: 500 Hz on can1; integration gating recorded as tech debt (5.3).
4. Step order: sample, publish, then dispatch; per-leg `replies_mask` (4.2).
5. Wake owner: frame hook on ControlTick (between the publish and dispatch phases since 2026-12-24), installed by Robot; header
   carries both G(N) and the wake time (4.3, 8).
6. Header: owned by Controller_Bip, fetched pinned by Kuavo; layout v8 now (8).
7. Verification: logic on the VM, timing on the Pi; offset and wait_cap
   set from the Pi measurement, not fixed in advance (6, 11).
8. Late frame: compute on held legs plus fresh IMU, publish, tag (5.2, 9).

Open: whether the LPMS-IG1 CAN variant streams at 500 Hz (5.3); the Pi
per-tick controller cost (11, step 0); the measured exchange time
(TD-004 item 2), which decides whether `replies_mask` ever reports a
short exchange.

Related records: Controller_Bip tech_debt.md items 4.4, 4.4a, 7f.9, 4e;
Kuavo doc/tech-debt.md TD-004; openspec/changes/archive/*one-tick-leg-control-canfd/design.md
D11 to D13; doc/thread_model_and_scheduling.md for the core map.

Environment facts the proposal relies on: Pi 4B on Ubuntu with the
6.6.31-rt30 PREEMPT_RT kernel (aarch64); glibc there and on the VM (2.39)
both expose the futex syscall and 64-bit lock-free atomics; the unit in
Kuavo/services runs the controller at SCHED_FIFO 84 on CPU 1.
