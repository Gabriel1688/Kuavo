# Plan: CAN over SPI on the Raspberry Pi RT host

Branch: `kuavo_spi`. Written 2026-12-12, decisions confirmed 2026-12-12.

## 1. Goal

Move motor CAN traffic, and later the IMU, off the EByte E810 DTU CAN-to-UDP
bridges and onto the two MCP2518FD controllers of a Waveshare 2-CH CAN FD HAT
Rev2.1 on the Pi's SPI buses, while keeping the Damiao protocol, the
`Motor` / `CAN` / `CANAPI` layering, the lock-free feedback path and the
200 Hz leg loop unchanged. The UDP path is kept only during the transition and
is removed at the end.

## 2. Facts established on 2026-12-12

From the repo:

- Transport today is one `UdpServer` singleton per leg (`lib/motor/UdpServer.cpp`).
  Wire format is 13 bytes: `[DLC=0x08][CAN ID, big-endian u32][8 data bytes]`.
  Device IDs below `motor.max_can_device` (7) route to server 0, the rest to server 1.
- All protocol logic that matters lives in `UdpServer::dispatchMessage()`:
  pending-reply map (`m_frameIds`), subscriber table indexed by device ID,
  `0x7FF` parameter responses into `MotorParamCache`, unsolicited feedback
  via `canId - 0x10`. None of this is UDP-specific.
- Send path: `Legged::controllerPeriodic()` (SCHED_FIFO 90) → `Motor::sendMessage`
  → `HAL_WriteCANPacket` → `UdpServer::sendMsg` → `sendto`. Fire-and-forget.
- RX thread: epoll on the UDP socket, SCHED_FIFO 88, 128 KiB stack, 100 ms poll timeout.
- Leg control loop is 200 Hz (5 ms). `PERIOD_NS` in `ControlledSubsystemBase.h` and
  `Composer.h` were moved from 2.5 ms to 5 ms on 2026-12-12 (uncommitted on `kuavo_spi`).
- `ImuReader` (`lib/imu/ImuReader.cpp`) now runs on `CanTransport`. The device
  capture `test/LPMS_IG2.csv` (on the Pi, 133 s) shows 3 frames per cycle in
  the fixed order 0x515, 0x516, 0x517 at a measured 250.0 Hz, two IEEE-754
  float32 values per 8-byte frame, channels angular velocity (3) then linear
  acceleration (3): 0x515 gyro X/Y, 0x516 gyro Z / acc X, 0x517 acc Y/Z. No
  gravity component is present, so the acceleration is the device's
  gravity-compensated output. An earlier capture (`LPMS_IG1.csv`) showed a
  different device configuration (4 frames, int16 values); it is superseded.
- Simulators (`tools/DamiaoSimulator.cpp`, `tools/imuSimulator.cpp`) speak the UDP wire format only.

From the Pi (`ssh pi`):

| Item | Value |
|---|---|
| Board | Raspberry Pi 4 Model B Rev 1.5, 4 cores |
| Kernel | 6.6.31-rt30-v8+ PREEMPT_RT, `/sys/kernel/realtime` = 1 |
| SPI | not enabled (`dtparam=spi=on` missing, no `/dev/spidev*`) |
| CAN HAT | not fitted yet, no CAN overlay in `/boot/firmware/config.txt` |
| Drivers present | `mcp251x.ko` (MCP2515), `mcp251xfd/` (MCP2517FD/2518FD), `vcan.ko` |
| Overlays present | `mcp251xfd`, `spi1-3cs`, `mcp2515-can0/1`, `seeed-can-fd-hat-v1/v2` |
| Tools | `ip`, `chrt` present; `can-utils` not installed |
| cmdline | no `isolcpus`, no `irqaffinity` |

From the Waveshare wiki for the 2-CH CAN FD HAT (Rev2.1, April 2022 or later):

- Two MCP2518FD controllers, SPI clock up to 20 MHz, 5 kV isolation,
  120 Ω terminators on jumper caps, 3.3 V / 5 V logic level jumper.
- Default "A" mode, no hardware change: CAN_0 on SPI0 CE0 with interrupt
  GPIO 25, CAN_1 on SPI1 CE0 with interrupt GPIO 24. Needs `dtoverlay=spi1-3cs`.
- Requires kernel 5.4.77 or later. Our 6.6.31 is fine. The wiki's known
  segfault on kernel 6.6.51 only applies with CAN FD enabled; we run classic CAN.
- `dmesg` line "Detected MCP2518FD, but firmware specifies a MCP2517FD.
  Fixing up." is expected and harmless.

## 3. Decisions (confirmed by the owner)

### 3.1 SocketCAN through the kernel `mcp251xfd` driver, not userspace spidev

The application opens `socket(PF_CAN, SOCK_RAW, CAN_RAW)` on `can0` / `can1`.
The kernel driver owns the SPI transactions, the controller interrupt and the
RX FIFO. Reasons:

- Interrupt-driven RX. A userspace spidev driver would have to poll the chip
  or run its own GPIO interrupt thread, and would reimplement FIFO handling.
- PREEMPT_RT already runs every IRQ as a thread, so the SPI and CAN interrupt
  threads can be given FIFO priorities and pinned to a core from systemd.
- `candump`, `cansend`, `cangen`, `ip -s link` and `vcan` work out of the box,
  which gives a hardware-free test path for the whole stack.
- No new build dependency: `linux/can.h` and `linux/can/raw.h` come with the libc headers.

### 3.2 Hardware: Waveshare 2-CH CAN FD HAT Rev2.1 in default "A" mode

All 10 motors on CAN_0 (`can0`, SPI0) as one CAN FD bus; the IMU alone on
CAN_1 (`can1`, SPI1) as classic CAN (decided 2026-12-22, TD-004, change
`one-tick-leg-control-canfd`). One leg control tick drives both legs, so the
motor bus sees one deterministic burst of 10 commands per period and the
controller reads both legs' samples from the same tick. The MCP2518FD's 2 KiB
FIFO RAM holds about 26 FD receive objects (76 bytes each), enough for the 10
replies of one tick plus margin; the per-frame SPI cost is on the TX side,
which is what TD-004 item 2 measures.

Until 2026-12-22 the layout was one leg per channel with the IMU sharing
`can0`; `config/config.yaml` still reaches that layout (see 3.3, fallback).

### 3.3 CAN FD on the motor bus, classic CAN on the IMU bus

Motor bus: 1 Mbit/s arbitration, 5 Mbit/s data phase, 8-byte payloads (the
Damiao MIT and feedback frames are unchanged; only the frame format is FD with
the bit-rate switch). The fitted Damiao motors have run at this rate with all
10 on one harness, switched with Damiao's PC tool (`can_br` register). An FD
frame with 8 data bytes costs about 48 to 55 µs on the wire at these rates.

| Traffic | Frames / s | Wire time per tick | Bus utilisation |
|---|---|---|---|
| Motor bus, 400 Hz: 10 commands + 10 replies per tick | 8 000 | 1.0 to 1.1 ms of 2.5 ms | 40 to 45 % |
| IMU bus, classic 1 Mbit/s: 3 frames (0x515..0x517) at 500 Hz (250 Hz until 2026-12-23) | 1 500 | 0.33 to 0.41 ms burst per 2 ms cycle | 17 to 20 % |

Fallback with the same wiring: `can.buses[0].fd: false` and
`control.leg_hz: 200`. Classic 8-byte frames (110 to 135 bits with stuffing)
then cost about 2.4 ms of a 5 ms tick, around 50 % bus load.
`services/can-interfaces` takes the FD set from `KUAVO_CAN_FD_IFACES`
(default `can0`); an empty value brings both channels up classic.

### 3.4 IMU: alone on `can1` (SPI1) from phase 5, on the E810 DTU UDP path until then

The IMU keeps its current UDP + EByte E810 DTU link through phases 1 to 4.
At phase 5 it is wired onto CAN_1 (`can1`, SPI1), the HAT channel the motors
do not use, as classic CAN at 1 Mbit/s. There is no second HAT and no
`can2`. `ImuReader` opens its own raw CAN socket on `can1` with a filter for
0x515..0x517; no motor socket is opened on that bus (CANAPI starts a `CanBus`
only for buses a leg names as `server_id`). The reverse holds on `can0`: the
motor sockets filter on reply IDs and 0x7FF, so a stray IMU frame there is
counted and dropped. Until 2026-12-22 the IMU shared `can0` with the left leg;
that layout needed the IMU's 750 frames per second on the DMA-capable SPI0,
which the FD motor bus now fills instead.

### 3.5 The UDP bridge path is removed at the end

`UdpCanTransport` exists only to keep the robot and the simulators running
during the transition. Phase 6 deletes it, the `udp:` config block, the UDP
mode of both simulators and the `ImuCanFrame` struct. The simulators then run
on `vcan` only. Do not invest in the UDP transport beyond moving existing code.

### 3.6 Keep the dispatch logic, swap the transport underneath

`UdpServer` becomes `CanBus` with an injected `CanTransport`. Everything in
`dispatchMessage()`, the subscriber table, the pending-reply map and the
param-cache path moves over unchanged. `CANAPI.cpp` and `CAN.cpp` change only
in the class name they call.

### 3.7 Leg tick and controller on one grid (2026-12-23, OpenSpec change `leg-tick-controller-sync`)

Design in `doc/kuavo_DracoBip_sync_solution.md`. The leg tick wakes on grid
points of `CLOCK_MONOTONIC` (whole multiples of the 2.5 ms period) and
re-bases to the next grid point after an overrun, so its phase comes from the
clock, not from start order. Each leg samples and publishes its staging block
before it reads and dispatches the command. After both legs published, an
frame hook installed by `Robot` (after both legs publish, before either dispatches) writes the grid time and the wake time into the
shared-memory header, increments the header's tick counter and wakes the
controller, which waits on that counter with a futex and an absolute deadline
on the same grid plus a fixed offset. Layout v8 adds to the header
`leg_tick_seq`, `leg_tick_ns`, `leg_wake_ns`; to each motor staging block
`cmd_sequence_applied` and `replies_mask`; to the command `frame_tick_seq`.
The header is owned by the Controller_Bip repository from v8 on and fetched
at a pinned commit. The controller's rate stays compile-time 400 Hz; a
mismatch with `control.leg_hz` refuses to enable the legs, so the 200 Hz
classic fallback of TD-004 is retired and CAN FD on the motor bus is required.
The IMU streams at 500 Hz on `can1` so every controller tick sees a fresh
sample.

## 4. Software design

### 4.1 New files in `lib/motor/`

```
CanTransport.h          interface: open/close/fd/send/recv
UdpCanTransport.cpp     today's socket code and the 13-byte wire format (moved, temporary)
SocketCanTransport.cpp  PF_CAN raw socket on a named interface
CanBus.h/.cpp           renamed UdpServer; owns the RX thread and dispatch
```

```cpp
struct CanMsg {
    uint32_t id;        // 11-bit standard ID, host order (0x7FF for Damiao broadcast)
    uint8_t  len;       // 0..8
    uint8_t  data[8];
    uint64_t rx_ns;     // CLOCK_MONOTONIC receive timestamp, 0 on TX
    bool     is_error;  // SocketCAN error frame (bus-off, error-passive, ...)
};

class CanTransport {
public:
    virtual ~CanTransport() = default;
    virtual bool open() = 0;
    virtual void close() = 0;
    virtual int  fd() const = 0;                       // for epoll
    virtual bool send(const CanMsg& m) = 0;            // non-blocking, false on EAGAIN/ENOBUFS
    virtual int  recv(CanMsg* out, int max) = 0;       // drain, non-blocking
    virtual const char* name() const = 0;              // "udp:8887" or "can0"
};
```

`SocketCanTransport` details:

- `bind()` to the `ifindex` of the configured interface. Fail loudly at
  startup if the interface is missing or down, with the exact `ip link`
  command in the log.
- `CAN_RAW_FILTER`: accept `0x7FF` and the reply IDs of the devices on that
  bus (`deviceId + 0x10`).
- `CAN_RAW_ERR_FILTER` with `CAN_ERR_BUSOFF | CAN_ERR_CRTL | CAN_ERR_RESTARTED`
  so bus-off is observable in the app, not just in `dmesg`. Needs
  `berr-reporting on` on the interface (section 5.2).
- `SO_TIMESTAMPNS` and `recvmsg()` to drain all pending frames per wake-up
  with kernel receive timestamps. This replaces today's ms-resolution timestamps.
- Receive queue left at the kernel default; `SO_RXQ_OVFL` exposes kernel drops
  as a per-bus counter instead of hiding a stalled consumer behind a large buffer.
- `O_NONBLOCK`; `send()` reports `ENOBUFS` through a per-bus atomic counter
  and a rate-limited warning rather than blocking the 200 Hz thread.
- `CAN_RAW_RECV_OWN_MSGS` off, loopback off, classic frames only
  (`CAN_RAW_FD_FRAMES` not set).

`CanBus` (renamed `UdpServer`):

- Constructor takes bus id and a `std::unique_ptr<CanTransport>` built from
  config by a small factory in `CANAPI.cpp` (`hal::init::InitializeCANAPI`).
- RX thread: same epoll loop, same SCHED_FIFO 88 and 128 KiB stack, thread
  name `can-rx-0` / `can-rx-1`. Calls `transport->recv()` and feeds each
  `CanMsg` to the existing dispatch code.
- Error frames update `std::atomic<BusState> m_busState` (OK, WARNING,
  PASSIVE, BUS_OFF) and bump counters. No callbacks from the RX thread.
- `sendMsg()` builds a `CanMsg` and calls `transport->send()`. The UDP
  transport does the `__builtin_bswap32` and the 13-byte framing internally;
  SocketCAN passes `id` straight into `can_frame.can_id`.
- Device-to-bus routing (`deviceId < max_can_device`) stays in `CANAPI.cpp`.

### 4.2 Safety hook in `Legged`

Add `CAN_BUS_OFF` to `Legged::DisableReason`. In `controllerPeriodic()`, after
the heartbeat check, read `CanBus::getInstance(serverId).busState()`; on
`BUS_OFF` call `disableAllMotorsOnce(CAN_BUS_OFF)` and skip dispatch. Export
the bus state and the ENOBUFS / overrun counters through the existing
telemetry path so they appear in the MQTT status packet.

### 4.3 Configuration (`config/config.yaml`, `lib/common/Config.*`)

```yaml
can:
  transport: udp            # udp | socketcan   (udp removed in phase 6)
  buses:
    - id: 0                 # left leg, HAT CAN_0
      interface: can0
    - id: 1                 # right leg, HAT CAN_1
      interface: can1
  rx_filter: true           # CAN_RAW_FILTER on device reply IDs + 0x7FF
  # a bus may override the global transport during migration (step 5 in 8.2):
  #   - id: 1
  #     interface: can1
  #     transport: udp

imu:
  transport: udp            # udp | socketcan   (switches at phase 5)
  interface: can1           # the IMU's own channel (SPI1); motors are on can0
  base_id: 0x515
  num_frames: 3
```

Bitrate is not in the app config; it belongs to the interface setup in
section 5.2, like an IP address does today.

### 4.4 `ImuReader`

Same pattern, smaller: give it a `CanTransport` and a filter for
`base_id .. base_id + num_frames - 1` (0x515..0x517). Fix the constants to
the real device: 3 frames, 250 Hz (`kMaxFrames`, `kRateHz`, the `Idx` table,
and `ImuStageData` if its float count assumes 5 frames). Code lands in
phase 4 and is exercised on `vcan0` with `ImuSimulator -can vcan0` running
next to the left-leg `DamiaoSimulator` on the same interface, which also
proves the two-sockets-one-bus filtering. The hardware switch is phase 5.

### 4.5 Simulators and tests

- `DamiaoSimulator`: add `-can <ifname>` so it answers on a SocketCAN
  interface instead of UDP. Frame encode/decode already exists; only the I/O
  changes. In phase 6 the UDP mode is deleted and `-can` becomes mandatory.
- `ImuSimulator`: same `-can <ifname>` flag, same fate for its UDP mode.
  Its frame layout changes to 3 frames at 250 Hz to match the device.
- New `tools/test_socketcan_transport.cpp`: opens two sockets on a vcan (`can0` by default),
  checks send/recv round trip, filter behaviour, timestamp monotonicity,
  ENOBUFS handling with a 1-frame `txqueuelen`.
- `services/`: `damiao-simulator-left/right.service` and
  `imu-simulator.service` run on SocketCAN by default (`can0`/`can1`, vcan
  devices of those names from `vcan-interfaces.service` on a hardware-free
  box); UDP mode is a one-line drop-in until phase 6 deletes it. Done
  2026-12-21 (change `vcan-hardware-free-simulators`).

### 4.6 Build

- `lib/CMakeLists.txt`: add the new sources; no new link libraries.
- Option `KUAVO_WITH_SOCKETCAN` (default ON on Linux) guarding
  `SocketCanTransport.cpp`, so the code still builds on hosts without
  `linux/can.h`.

## 5. Pi host bring-up

### 5.1 Boot config (`/boot/firmware/config.txt`, `[all]` section)

Rev2.1 board, default "A" mode, straight from the Waveshare wiki:

```
dtparam=spi=on
dtoverlay=spi1-3cs
dtoverlay=mcp251xfd,spi0-0,interrupt=25
dtoverlay=mcp251xfd,spi1-0,interrupt=24
```

No further overlay is needed for the IMU; at phase 5 it is wired onto the
CAN_1 terminal block, the IMU's own channel (all motors are on CAN_0 since 2026-12-22).

Pin the interface names with a udev rule keyed on the SPI device path
(`/devices/platform/soc/*/spi0.0/net/can?` → `can0`, `spi1.0` → `can1`)
so a probe-order change can never swap the legs.

Verify after reboot:

```bash
ls /sys/class/net | grep can          # can0 can1
dmesg | grep mcp251xfd                # "... successfully initialized" for both
grep -E 'mcp251xfd|spi' /proc/interrupts
```

Set the 120 Ω terminator jumper on each channel only if that channel's bus
has no terminator at the far end, and set the logic-level jumper to 3.3 V.

### 5.2 Interface configuration

`services/can-interfaces` and `services/can-interfaces.service` (oneshot, `Before=` the robot service) do this:

```bash
ip link set can0 type can bitrate 1000000 restart-ms 100 berr-reporting on
ip link set can0 txqueuelen 32
ip link set up can0
# same for can1
```

Classic CAN only: no `fd on`, no `dbitrate`. `berr-reporting on` is what
delivers error frames to `CAN_RAW_ERR_FILTER`. `restart-ms 100` lets the
kernel auto-recover from bus-off; the app still disables the motors and
waits for an operator re-enable, per `safty_handling.md`. `txqueuelen 32`
bounds TX latency (the wiki's 65536 is for throughput demos, not control);
The socket receive queue stays at the kernel default (208 KiB, about 240
frames or 200 ms of one bus). Feedback older than the 100 ms staleness
threshold is useless for control, so a stalled consumer must show up as drops:
the transport enables `SO_RXQ_OVFL`, counts kernel drops and reports them as
`rxdrop` in the once-per-second `[can]` log line.
a cycle only ever queues 6 frames per bus.

### 5.3 Packages

```bash
sudo apt-get install -y can-utils rt-tests
```

Kernel-thread priorities and IRQ affinity for the CAN path are part of
bring-up too; they are specified in section 6 and applied by
`services/can-rt-tune.service`.

## 6. Scheduling and CPU affinity

### 6.1 Where we stand

Application threads already carry fixed `SCHED_FIFO` priorities: legs 90
(`ControlledSubsystemBase.h`), CAN RX 88 (`UdpServer.cpp`), Composer 85,
IMU reader 80, main loop 75 (`TimedRobot.cpp`); the MQTT logger is
`SCHED_OTHER` nice +10; DriverStation and EventLoop are `SCHED_OTHER`.

What is missing today:

- No CPU affinity anywhere. Every thread floats across the four cores.
- No `mlockall()`. A page fault in a leg thread is an unbounded stall.
- `mercury_controller` (the SHM command producer, separate process, 200 Hz,
  `tools/mercury_controller.cpp`, `services/mercury-controller.service`) runs
  as plain `SCHED_OTHER` with no affinity, yet its heartbeat gates motor
  actuation (`HEARTBEAT_STALE_NS` in `Legged.cpp`).
- Kernel IRQ threads are at the PREEMPT_RT default of FIFO 50, which is
  below every RT thread of ours. If a CAN interrupt thread lands on the same
  core as a leg or the Composer it is starved, the MCP2518FD FIFO fills, and
  frames are lost silently as `rx_over_errors`.

With UDP the network stack did this work far from our threads. With SPI CAN
every frame costs a threaded IRQ, an SPI transaction on a message-pump
kthread and a socket wake-up, about 2,400 times per second per channel, so
where that work runs is now part of the design.

### 6.2 Core map (Raspberry Pi 4, four cores)

| CPU | Role | Threads (policy / priority) |
|---|---|---|
| 0 | Housekeeping, non-RT, supervision | kernel housekeeping, `eth0` / `wlan0` IRQs, unbound workqueues, systemd, sshd, spdlog sinks, MQTT logger (OTHER nice +10), DriverStation, EventLoop, main robot loop (FIFO 75) |
| 1 | **Dedicated to `mercury_controller`** | the controller's 5 ms control thread (FIFO 84) and nothing else: no other process, no IRQ, no unbound work |
| 2 | Motor command relay and sensor fusion | left leg (FIFO 90), right leg (FIFO 90), Composer (FIFO 85) |
| 3 | CAN I/O | `irq/*-mcp251xfd` ×2 (FIFO 89), SPI0 and SPI1 controller IRQ threads (FIFO 89), `spi0` / `spi1` message-pump kthreads (FIFO 89), `ksoftirqd/3` (FIFO 87), `can-rx-0` / `can-rx-1` (FIFO 88), IMU reader (FIFO 80) |

The 5 ms pipeline then crosses the cores in order: motor feedback arrives on
CPU 3 (`can-rx` → `Motor::callback` → leg staging buffers), the Composer on
CPU 2 merges it into `SensorData` in shared memory, the controller on CPU 1
consumes `SensorData` and writes the next `Command`, and the legs on CPU 2
turn that into MIT frames whose transmission is completed on CPU 3.

Why this shape:

- **CPU 1 belongs to the controller alone.** It is the one stage of the
  pipeline that does real computation (whole-body dynamics on 12 joints,
  every 5 ms), and its heartbeat and command freshness gate motor actuation.
  A controller that is late by a cycle is not a performance problem, it is
  a motor disable. So it gets an exclusive core: the service is pinned to
  CPU 1, every other service is pinned away from it, and the kernel is told
  to keep IRQs and housekeeping off it (6.4).
- **CPU 3 is a CAN appliance.** Interrupt threads and SPI pumps sit above
  `can-rx` so the chip FIFO is always drained before userspace dispatch
  runs. Nothing we care about latency for shares the core, so the roughly
  4,800 interrupts per second cannot preempt a control thread. The IMU
  reader lives here too because it is also a socket reader fed by this
  core's kernel work (UDP today, `can1` from phase 5), and because it must
  not sit below the Composer on the Composer's core.
- **Leg TX never waits on CPU 3.** `write()` on the raw socket goes qdisc →
  `mcp251xfd` xmit → `spi_async()`, which only queues the SPI message and
  wakes the pump. The leg thread returns in microseconds and is never
  blocked behind SPI0 or SPI1.
- **Both legs on CPU 2.** A leg cycle is six SHM reads, six encodes and six
  non-blocking writes, well under 200 µs. Two FIFO 90 threads on one core
  means the second starts at most that late inside a 5 ms period, which
  closes Architecture Review Q1 without `SCHED_RR`. Fallback if a measured
  leg cycle exceeds 500 µs: move the Composer to CPU 3 below `can-rx`, never
  anything onto CPU 1.
- **Composer below the legs on CPU 2.** The legs produce the per-motor
  staging buffers the Composer consumes, so they must win when both wake on
  the same tick. The Composer's own consumer, the controller, is on CPU 1,
  so that hand-off is cross-core through the SHM double buffer and needs no
  priority relation.
- **CPU 0 absorbs what we cannot control**: network IRQs for MQTT, the
  DriverStation UDP socket and ssh, timers, RCU callbacks, writeback. The
  main loop is supervisory at 100 Hz and tolerates that noise.

### 6.3 Priority ladder

```
99  kernel migration / watchdog
90  left leg, right leg                       CPU 2
89  irq/*-mcp251xfd, irq/*-spi*, spi0, spi1   CPU 3
88  can-rx-0, can-rx-1                        CPU 3
87  ksoftirqd/3                               CPU 3
85  Composer                                  CPU 2
84  mercury_controller (new, was OTHER)       CPU 1 (alone)
80  IMU reader                                CPU 3
75  main robot loop                           CPU 0
50  all other IRQ threads (PREEMPT_RT default) CPU 0
--  SCHED_OTHER: DriverStation, EventLoop; nice +10: MQTT logger   CPU 0
```

Rule applied on every shared core: the producer sits above its consumer, so
a wake-up never queues behind the thread that will consume it. IRQ threads
above `can-rx` and the IMU reader on CPU 3; legs above the Composer on
CPU 2. CPU 1 has a single RT thread, so its priority only has to clear the
default IRQ-thread level (50) in case something is ever misrouted there.

### 6.4 Implementation

Application side:

- **Done 2026-12-13.** One `scheduling:` block in `config.yaml` (policy, priority,
  nice, cpu per thread name, plus `enabled`, `lock_memory`, `irq_cpu`), applied by
  `rt::applyThreadConfig(name, fallback, tid)` in `lib/common/ThreadPolicy.*` from
  `ControlledSubsystemBase::setThreadName()` (keys `left`, `right`), `CanBus::start()`
  (`can-rx-N`), `Composer` (`composer`), `ImuReader` (`imu-reader`), `TimedRobot`
  (`main`), `MqttClient` (`mqtt-client`) and `Logger` (`mqtt-logger`). The compiled-in
  fallback is the old hard-coded value, so a config without the block changes nothing.
  Every call logs one `[sched] name: fifo/90 cpu=2` line with what was obtained.
- **Done.** `rt::lockMemory()` in `InitializeHAL` right after `Config::init`, before
  any thread exists. Needs `RLIMIT_MEMLOCK` unlimited (`ulimit -l unlimited`,
  `LimitMEMLOCK=infinity`, or `cap_ipc_lock`); otherwise it logs the fix and goes on.| MCL_FUTURE)` in `RobotBase` before any RT thread
  starts. Thread stacks are already bounded (128 to 512 KiB), so the locked
  footprint stays small.
- **Done.** `rt::checkIrqPlacement()` at the top of `Robot::robotInit()` reads
  `/proc/interrupts` and `/proc/irq/N/smp_affinity_list` for every `mcp251*` and
  `spi` line and warns when one is not on `scheduling.irq_cpu`.

Kernel side: `services/can-rt-tune` + `can-rt-tune.service` (oneshot, `After=can-interfaces.service`,
written 2026-12-13, idempotent, skips lines that do not exist). In outline:

```bash
# CAN controller and SPI interrupts to CPU 3; on PREEMPT_RT the irq thread follows
for irq in $(awk -F: '/mcp251xfd|spi/ {gsub(/ /,"",$1); print $1}' /proc/interrupts); do
    echo 3 > /proc/irq/$irq/smp_affinity_list
done
for t in $(pgrep -f 'irq/[0-9]+-(mcp251xfd|spi)'); do chrt -f -p 89 $t; done
for t in $(pgrep -x 'spi0|spi1'); do chrt -f -p 89 $t; taskset -pc 3 $t; done
chrt -f -p 87 $(pgrep -x ksoftirqd/3)
# keep network and unbound work on CPU 0
for irq in $(awk -F: '/genet|mmc|xhci|brcmf/ {gsub(/ /,"",$1); print $1}' /proc/interrupts); do
    echo 0 > /proc/irq/$irq/smp_affinity_list
done
echo 1 > /sys/devices/virtual/workqueue/cpumask
```

Reserving CPU 1 for the controller takes three layers, all required:

1. **Pin the controller to it.** Done 2026-12-13: `tools/mercury_controller.cpp`
   takes `-cpu N` (default 1) and `-prio P` (default 84), pins and `mlockall`s the
   control thread before touching SHM, and records a wake-up latency histogram
   (p99, max, buckets) printed every 2 s and in the final report. The wrapper passes
   `MERCURY_CONTROLLER_CPU` / `MERCURY_CONTROLLER_PRIO`; the unit sets `CPUAffinity=1`,
   `LimitMEMLOCK=infinity` and `AmbientCapabilities=CAP_SYS_NICE CAP_IPC_LOCK`. The
   process has no helper threads, so nothing else needs pinning away.
2. **Pin everything else away from it.** Files written 2026-12-13, install is root:
   `services/system.conf.d/50-kuavo-cpuaffinity.conf` (`CPUAffinity=0 2 3`) and
   `services/user.slice.d/50-kuavo-cpuaffinity.conf` (`AllowedCPUs=0 2 3`). The first makes every service inherit a mask that
   excludes CPU 1; the `Kuavo` threads then narrow themselves further via
   the `scheduling:` block. User sessions (`user.slice`) get the same mask
   through a drop-in so an ssh login never lands on CPU 1.
3. **Keep the kernel off it.** Add to `/boot/firmware/cmdline.txt`:
   `isolcpus=1 nohz_full=1 rcu_nocbs=1 irqaffinity=0,2,3`. This removes
   CPU 1 from the general scheduler and load balancer, stops the periodic
   tick on it while a single task runs, moves RCU callbacks off it and
   keeps every IRQ away unless explicitly routed. It is no longer optional
   for CPU 1: without it the kernel's own per-CPU work can still land there.

Extending isolation to CPUs 2 and 3 (`isolcpus=1-3 nohz_full=1-3
rcu_nocbs=1-3`) stays optional and is applied only if 6.5 shows jitter from
housekeeping on those cores, because it also removes them from the
scheduler for everything we forget to pin.

### 6.5 Verifying the map

First activation, 2026-12-13, on the UDP transport with the simulator services
(`~/run_sched_test.sh` on the Pi): every thread on its configured core and
priority (`main` 75/CPU 0, legs 90 and Composer 85/CPU 2, `can-rx` 88 and
`imu-reader` 80/CPU 3), `mlockall` ok, the controller alone on CPU 1 at FIFO 84
with wake-up p99 under 20 µs and max 25 µs, buses tx = rx with no staleness.
Two install lessons went into `doc/installation.md` 3.4: `cmdline.txt` is one
line, and the root service must create the SHM segment world-writable. The
kernel lacks `nohz_full`; the arch timer still ticks on CPU 1 for the
controller's own 200 Hz wake-ups, which is expected.

One-hour soak, 2026-12-13 16:48 to 17:49 (`~/run_soak.sh` on the Pi), same
setup, with a busy loop pinned to CPU 0 for the second half-hour: every thread
stayed on its core, the controller alone on CPU 1 with wake-up p99 under 20 µs
and max 42.6 µs for the whole hour (unchanged by the CPU 0 load), bus 0 and
bus 1 each 4.37 million frames with tx = rx, no send failures, no drops, no
staleness, no error frames, clean exit. The Composer's `dropped=744` is the
same figure as in every short run, so it is a start-up burst into the telemetry
ring before the logger drains, not an ongoing loss. The `cyclictest` and
`stress-ng` items below still wait for `rt-tests` and `stress-ng` to be
installed (done below); the fault paths of 7.5 are covered by `tools/test_canbus_faults` on
a fake transport (no vcan needed).

Latency items, 2026-12-13 18:09 to 18:19 (`~/run_latency_test.sh`): Kuavo fully
on `vcan0`/`vcan1`, `cangen` adding 2 500 frames/s per bus with an ID no socket
accepts (generated on CPU 3), `stress-ng --cpu 1 --taskset 0`, and ten minutes
of `cyclictest -t1 -p 89 -i 1000` on each core. CPU 3 (above `can-rx`):
max 66 µs, avg 10 µs, target met. CPU 2 (below the legs at FIFO 90): max 345 µs,
which is the legs' own per-cycle compute time preempting the test thread, not
kernel latency; it bounds the leg work at about 0.35 ms of the 5 ms period.
Controller on CPU 1: p99 still under 20 µs, max rose to 108.8 µs under this
load (42.6 µs in the quiet soak), inside the 200 µs target. Buses 741 k frames
each tx = rx, no drops despite the junk traffic; no staleness; IMU unaffected.

- `ps -eLo tid,comm,psr,rtprio,policy | grep -E 'leg|can-rx|composer|imu|irq/|spi|mercury'`
  shows every thread on its intended core and priority.
- `ps -eLo tid,comm,psr | awk '$3==1'` lists exactly one runnable thread on
  CPU 1 apart from the kernel's own per-CPU threads (`cpuhp/1`, `migration/1`,
  `ksoftirqd/1`, `kworker/1:*`), and `/proc/interrupts` shows no counts
  growing in the CPU 1 column.
- Controller cycle jitter: `mercury_controller` should record its wake-up
  latency and compute time per cycle (CLOCK_MONOTONIC deltas) and export
  the p99 and max through the SHM heartbeat block or its log. Target: p99
  wake-up latency under 50 µs, max under 200 µs over a one-hour soak.
- `/proc/interrupts` per-CPU columns: `mcp251xfd` and SPI counts grow only
  on CPU 3; `genet` only on CPU 0.
- `cyclictest -t1 -p 89 -a 3 -i 1000 -D 10m` while `cangen can0 -g 0.4`
  and `cangen can1 -g 0.4` load both buses: max latency under 100 µs on CPU 3.
  Same test with `-a 2` for the leg core.
- `stress-ng --cpu 1 --taskset 0` during a soak: leg overrun counter,
  Composer staleness and controller wake-up p99 stay unchanged, proving
  CPU 0 noise does not bleed into CPUs 1 to 3.
- `trace-cmd record -e sched_switch -e irq_handler_entry` for one second
  during the soak: no leg thread is preempted by anything other than
  migration and timer threads.

## 7. Verification

### 7.1 Hardware-free (any Linux box, or the Pi before the HAT arrives)

The virtual buses carry the hardware names, so the committed `config.yaml`
(`transport: socketcan`, motors on `can0` as CAN FD, IMU on `can1`,
`control.leg_hz: 400`) and every diagnostic command are identical to the
robot. Everything below the kernel driver is absent: no SPI, no bitrate, no
arbitration, zero wire time. The vcan MTU stands in for the link mode: 72 on
`can0` (what `fd on` gives the HAT channel), 16 on `can1`.

```bash
# once per boot, or install services/vcan-interfaces.service (installation.md 7)
sudo modprobe vcan
sudo ip link add can0 type vcan && sudo ip link set can0 mtu 72 && sudo ip link set up can0
sudo ip link add can1 type vcan && sudo ip link set can1 mtu 16 && sudo ip link set up can1
```

1. `test_socketcan_transport` passes with no argument (classic sections on
   `can1`, CAN FD sections on `can0`, FD refused on the 16-byte `can1`).
2. Device simulators placed as the hardware will be, either through the units
   (`damiao-simulator-left`, `damiao-simulator-right`, `imu-simulator`, all
   SocketCAN by default) or by hand with the same arguments:
   `DamiaoSimulator -ids 1,2,3,4,5 -can can0`,
   `DamiaoSimulator -ids 6,7,8,9,10 -can can0`,
   `ImuSimulator -freq 250 -base_id 0x515 -can can1`. The motor simulators
   read the interface MTU and answer in FD with the bit-rate switch on `can0`.
3. `dracobip_service` (the shared-memory producer), then `Kuavo` with the
   committed config; enable both legs with `tools/simDS.sh` (publishes the
   enabled-teleop DriverStation packet, `teleopInit` enables both legs).
   All 10 motors answer every tick, the IMU reader reports fresh data, the
   per-second `[can]` and `[tick]` counters and `ip -s link show can0 can1`
   show zero dropped frames. `candump -t d can0` shows 10 command and 10
   feedback frames every 2.5 ms, left leg (1..5) before right leg (6..10),
   all FD with BRS; `can1` shows the IMU triple every 4 ms and nothing else.
   `ps -T -p $(pidof Kuavo)` shows one `legs` thread and no `left`/`right`;
   `shm_inspect` shows the two stage sequences within one of each other.
4. `canbusload can0@1000000,5000000 can1@1000000`: about 40 to 45 % on
   `can0`, 8 to 10 % on `can1` (the 200 Hz two-bus layout measured 37 % and
   27 % on vcan, 2026-12-21). On a vcan the figure is computed from frame
   counts, not measured; it is the load the HAT bench should reproduce.
5. Shared-bus filtering: `candump can0,515:7FF` shows the IMU frames while the
   left leg's log shows none, and the Damiao simulator's own filter keeps the
   IMU frames out of its socket.
6. Existing ASAN build and `test_shm_lifecycle` still pass.

Pass bar on a machine without real-time privilege (development VM): zero
dropped frames is mandatory; stale-feedback events are recorded with their
count and must each be explained by Robot scheduling jitter (the `candump`
capture shows the reply arrived). On the Pi the zero-stale bar applies.

Optional timing approximation: `sudo tc qdisc add dev can0 root netem delay
120us` adds roughly one classic frame time at 1 Mbit/s to every frame. It
models neither arbitration nor queueing, so use it only to shake out code that
assumes an instant reply; remove it with `tc qdisc del dev can0 root`.

### 7.2 Bench with the HAT, no motors

Wire CAN0_H to CAN1_H and CAN0_L to CAN1_L on the HAT, both terminators on:
`candump can0` while `cansend can1 001#1122334455667788`. This proves
overlays, both SPI controllers, interrupts and bitrate before any motor is involved.
`tools/can_hat_bench.sh check` and `listen` cover the same ground without
transmitting; `imu` decodes the real IMU and `motor` runs step 7.3 via `DamiaoMotorTest`.

### 7.3 Bench with one motor

1. `cansend can0 001#FFFFFFFFFFFFFFFC` (enable) and `candump can0` shows the
   `0x11` feedback frame.
2. Run `Kuavo` with only the left leg's first device configured; confirm
   enable, MIT command stream, feedback at 200 Hz, disable on exit.

### 7.4 Full system soak (both legs, 1 hour at 200 Hz)

Collect per channel and record in `doc/performance_tuning.md`:

- `ip -s -d link show can0` / `can1`: `rx_over_errors` must stay 0.
- Per-frame latency: `CanMsg.rx_ns` (kernel timestamp) vs
  `get_monotonic_ns()` in `Motor::callback()`. Target p99 under 200 µs.
- Command-to-feedback round trip: send time in `setMitControl` vs `rx_ns` of
  the reply. Target p99 under 1 ms, leaving headroom in the 5 ms period.
- Leg thread overrun counter in `ControlledSubsystemBase`: unchanged from the UDP baseline.
- `/proc/interrupts` delta per second (expect about 2,400 per CAN line) and
  `top -H` CPU of the IRQ threads and `spi0` / `spi1`. If CPU 3 exceeds
  roughly 60 %, tune the overlay's `rx_interrupt` batching before anything else.
- Pull a CAN connector mid-run: bus-off must disable that leg within one
  cycle, the other leg keeps running, reconnect leaves the leg disabled until
  the operator enables it.
- `canbusload can0@1000000 can1@1000000` from can-utils: record utilisation
  per channel. At the IMU step repeat with the IMU on its shared channel;
  expect about 35 to 43 % there, and confirm the motor round-trip p99 on that
  channel does not move.

### 7.5 Everything that can be verified before the HAT arrives

Phases 1, 2 and 4, the UDP baseline and the scheduling work need no CAN
hardware. Grouped by where it runs:

On any Linux box, or the Pi, with `vcan`:

- 7.1 in full: transport unit test, the three simulators on `can0` / `can1`
  (vcan), `dracobip_service` and `Kuavo` on the committed `transport:
  socketcan` config, ASAN build, `test_shm_lifecycle`.
  Done 2026-12-21 on the development VM (RHEL 10, no RT privilege, vcan
  `can0`/`can1`, change `vcan-hardware-free-simulators`), as plain processes
  with the wrappers' arguments; both legs enabled headlessly with
  `tools/simDS.sh` (one `MQTT_RX`, "Enabling Subsystem Left/Right" 1 ms later).
  62 s window after enable: `[can]` bus0 tx=62755 rx=64737, bus1 tx=62775
  rx=64759, `txfail=rxdrop=errframes=0` on both; `[imu]` frames=41250
  cycles=13750 `out_of_range=0 rxdrop=0`; zero stale, disable or emergency
  lines of any kind in the Robot log, so the D8 attribution step had nothing
  to attribute. `ip -s link` errors 0, dropped 0 on both devices before and
  after. `candump -t d` over 3 s: `can0` ids 001-005 at 600 each, 011-015 at
  618 each, 515-517 at 710 each, 7FF 90; `can1` ids 006-00A at 597 each,
  016-01A at 614 each, 7FF 90; no motor id of the other leg on either bus.
  `canbusload`: `can0` 37 % (2758 frames/s), `can1` 27 % (2050 frames/s).
  `candump can0,515:7FF` shows the IMU frames while the Robot's left-leg
  socket admits 6 ids and its log shows none. `shm_inspect`: version 7,
  RUNNING, all 10 slots `en=1`. Orderly stop: Robot exits on SIGINT, the
  controller exits on SIGINT and unlinks the segment, simulators exit on
  SIGTERM; `/dev/shm` empty, no process left. Controller: 297 overruns, worst
  23 ms, the known 4f.5 consequence of no RT privilege on this VM. The IMU
  simulator paced at about 237 Hz instead of 250 on this VM (its own
  summary said 234.5 Hz); the reader counted every frame it sent.
- 7.1 at 400 Hz on the CAN FD single motor bus (change
  `one-tick-leg-control-canfd`): done 2026-12-22 on the same development VM
  (RHEL 10, no RT privilege: SCHED_FIFO refused for `legs`, the controller
  and the readers), as plain processes with the wrappers' arguments, both
  legs enabled headlessly with `tools/simDS.sh`. Layout: `control.leg_hz`
  400, motors 1..10 on `can0` with `fd: true`, IMU on `can1`. On the host
  `can1` stayed at the vcan default MTU 72 (no root taken on this VM); the
  unit's own command line was run in a user network namespace and gave
  `can0` MTU 72, `can1` MTU 16, where `test_socketcan_transport` passed all
  eight sections including the FD refusal on the 16-byte interface.
  Run 1 (16 s enabled): a VM-wide pause at 14:59:53 made the controller
  heartbeat 266 ms stale (the controller logged 262 ms worst lateness, the
  tick 295 ms, at the same instant). Both legs were disabled in the same
  tick with reason `producer heartbeat stale`, the Robot detached, then
  re-attached 0.7 s later and the legs stayed disabled until an operator
  re-enable: the intended fault behaviour, so the run was repeated.
  Run 2, 62 s enabled: zero stale, disable, IMU-stale or error lines.
  `[can]` bus0 `can0` tx=246690 rx=246690 `txfail=rxdrop=errframes=0`;
  no bus1 (`motorBuses()` names `can0` only). `ip -s link` errors 0,
  dropped 0 on both devices. `[tick] legs 400Hz`: 24564 ticks, 208 overruns
  (0.85 %, re-based, never double-stepped), worst lateness 10.9 ms; step
  durations left mean 114 µs, right mean 77 µs. `ps -T`: one `legs` thread
  on CPU 2, no `left`/`right`. `shm_inspect` twice: left and right stage
  sequences equal in both snapshots (12708/12708, 12750/12750). `candump -L
  can0`: 495012 frames in 62.2 s (about 7960 frames/s), every one FD with
  flags FDF+BRS and 8 data bytes; commands 001..00A 24564 each (394.8 Hz
  effective), replies 011..01A 24750 each, 7FF 1866; command 006 followed
  command 005 within 2 ms in 24563 of 24564 ticks (left then right); last
  reply (01A) after the first command (001) p50 392 µs, p99 1337 µs, max
  2490 µs, with zero wire time on vcan. `/proc/net/can/rcvlist_sff`: `can1`
  carries only the IMU reader's 515, 516, 517; the motor filter (011..01A,
  7FF) and the simulators' filters sit on `can0`. `candump -L can1`: 47235
  frames, only 515/516/517, 707.7 frames/s (the IMU simulator paced at about
  236 Hz on this VM). Controller: 27728 iterations, 277 overruns, worst
  11.3 ms (no RT privilege). Orderly stop: Robot exits 0.5 s after SIGTERM
  (`ControlTick[legs]: stopped`, SHM detached), the controller exits on
  SIGINT and unlinks the segment, simulators exit on SIGTERM; `/dev/shm`
  empty, nothing left. Note for scripts: Robot handles SIGTERM only, and a
  background process started from a non-interactive shell ignores SIGINT.
- Shared-bus filtering: `ImuSimulator -can can0` next to the left-leg
  `DamiaoSimulator` on the same interface. The IMU socket must never see a
  motor frame and the leg socket must never see an IMU frame.
- Mixed-transport config: bus 0 on `vcan0`, bus 1 still on UDP to a
  simulator. This is the step 5 configuration of 8.2 rehearsed without hardware.
  Done 2026-12-13 (`~/run_mixed_transport_test.sh`): bus 0 on `vcan0` and bus 1 on
  UDP each 31.6 k frames tx = rx in 25 s, IMU on UDP at 250 Hz, no staleness,
  clean exit.
- Fault paths: inject error frames on `can0` (vcan) with `cansend` and the error
  flag set to drive `CAN_BUS_OFF` and the counters; bring `can0` down
  mid-run for refuse-to-start and bus-down handling; drive the `ENOBUFS`
  path with a stub transport that returns failure, since `vcan` never queues.
- Load: `cangen can0 -g 0.4` and the same on `can1` (vcan) give about 2,400
  frames per second each and exercise `can-rx` dispatch CPU and the latency
  instrumentation on the Pi's real cores, minus only the SPI cost.
- The 200 Hz constant change (challenge 14) gets its first run here, on the
  plain UDP simulators.

On the Pi, host preparation:

- Enable SPI now (`dtparam=spi=on`, `dtoverlay=spi1-3cs`), confirm
  `/dev/spidev0.0` and `/dev/spidev1.0`, and loop MOSI to MISO with
  `spidev_test` on each controller so the pins and both SPI blocks are
  proven before the HAT can be blamed.
- Install `can-utils` and `rt-tests`, add the `vcan.service`, run
  `cyclictest` per core for ten minutes for the kernel's own latency baseline.
- Write `can-interfaces.service`, `can-rt-tune.service` and the udev rule;
  check them with `systemd-analyze verify` and `udevadm test`, and exercise
  the IRQ-pinning loop against the existing `genet` and `mmc` interrupts.
- Confirm `CONFIG_CAN_RAW`, `CONFIG_CAN_MCP251XFD` and `CONFIG_SPI_BCM2835AUX`
  in the running kernel's config, not just that the module files exist.

On the robot, with the E810 bridges still in place:

- Step 0 of 8.2: the 30 minute UDP baseline, taken after the 200 Hz change.
- The section 6 scheduling work (code done 2026-12-13) is applied against that
  baseline instead of waiting for step 7; attribution is just as clean and it
  removes one variable from the HAT bring-up. The root-level layers are in
  `installation.md` section 3.4.
- Read each motor's `can_br` register (RID 35) through the existing 0x7FF
  parameter query so the 1 Mbit/s assumption comes from the motors.

Only these genuinely wait for the HAT: the SPI0 to SPI1 loopback (7.2), the
one-motor bench on the HAT (7.3), the per-channel CPU cost of SPI1 versus
SPI0, and bus-off on the real harness through the HAT.

**Interim run 2026-12-23 (VM, v7 controller, Kuavo with the grid tick, the new step order, IMU at 500 Hz):**
legs enabled 10 s against `dracobip_service` v7 and the SocketCAN simulators. Stage timestamps of both legs
precede the same tick's first command frame on `can0` by 7 to 15 µs (p10 to p90) and follow the previous
tick's by 2.49 ms (3122 samples read from the segment against `candump -L`), so the frame is published
before the dispatch. `[imu]` 2500 cycles in 5 s, 0 drops, 0 out of range at 500 Hz; `can1` carried 1442
frames/s over the whole run including hypervisor stalls (the simulator paces each cycle on an absolute
deadline and re-bases after a stall). The tick logged 43 overruns in 4043 ticks on this non-RT VM. A first
attempt lost the legs to a 110 ms hypervisor pause of the controller (heartbeat stale, detach, reattach,
legs stay disabled), which is the intended fault behaviour. The v8 items of this section are still open.

**2026-12-23, VM, leg-tick-controller-sync (section 7.6, logic part).** Controller_Bip `720d761` (`dracobip_service` with the grid wake, offset 150 µs and wait cap 300 µs placeholders) against this tree with layout v8 fetched at Controller_Bip `e790b1a`; simulators on `can0` (FD) and `can1` (IMU at 500 Hz). 64 s enabled: the header counter advanced once per executed tick (396.9 per s in a 3 s trace, 182 skipped slots in 25889 ticks), `wake - grid` 163 to 312 µs in steady snapshots, applied command one behind or equal to the controller's sequence, all replies present in every snapshot. Pipeline counters over 64 s: repeats 267/278, skips 48/59, late commands 248/224, incomplete exchanges 853/466 (left/right), against 182 robot overruns and 339 controller overruns; every second with counters had an overrun or late frame on one side, no second was quiet on both. Faults: controller stopped 120 ms: 39 repeats in that second, heartbeat disable, detach and reattach 80 ms later, counters frozen; robot stopped 120 ms: controller late frames +46 in that second, then 0 to 2 per second, no restart. Against `shm_test_producer --on-tick --freq 400` for 60 s: several seconds with every counter 0, counters otherwise only in seconds with overruns (406 robot overruns, worst lateness 61 ms). The zero-counter criterion is a Pi measurement (7.6 timing part).

**Same day, same VM, with real-time priority granted** (`RLIMIT_RTPRIO` 99 and unlimited memlock for the user; the robot's `legs` thread at FIFO 90 on CPU 2, `can-rx-0` FIFO 88, the controller FIFO 80 on CPU 1, `mlockall` ok): the counters did not improve. 64 s: repeats 318/347, skips 137/166, late commands 399/358, incomplete 878/731; robot 242 overruns with worst lateness 25 ms, controller 401 overruns, compute 206 µs mean and 1.8 ms max. A bare probe (one pinned thread, absolute `clock_nanosleep` at 400 Hz, 20 s, nothing else of ours running) explains why: FIFO 90 gives p50 63 µs but p99 2.3 ms, 277 of 7936 wakes later than 1 ms and a worst of 8.2 ms; FIFO 84 and SCHED_OTHER have the same tail (p99 2.5 ms, about 300 wakes later than 1 ms). The tail is the VMware host descheduling the vCPU, which the guest kernel cannot see or prevent (no steal time reported), so on this VM about 3.5 % of all wakes miss by more than a period regardless of priority. The counters are the designed response to that, and the zero criterion stays with the Pi run.

### 7.6 Phase lock between the leg tick and the controller (section 3.7)

Hardware-free, on any box with the simulators and a v8 `dracobip_service`
(logic): over 60 s the applied command sequence in each staging block rises by
one per tick; repeats, skips, late commands and incomplete exchanges read 0
apart from events both logs attribute to a VM pause; the header's tick
counter equals ticks minus overruns. Fault injection: `SIGSTOP` the controller
for 100 ms (repeat counts rise, the heartbeat timeout disables, counters stop
after `SIGCONT`); `SIGSTOP` Kuavo for 100 ms (the controller's late-frame
counter rises and recovers without a restart).

On the Pi (timing, run by the owner): the per-tick controller cost from its
status line and the `leg_wake_ns - leg_tick_ns` distribution from
`shm_inspect` set the controller's offset and wait cap; then the histogram of
controller check time minus `leg_tick_ns` peaks at the offset with p99 under
offset plus 100 µs and no second mode, controller syscalls per tick 0 in
steady state (`perf stat -e raw_syscalls:sys_enter`), overruns 0 on both
sides. Results are recorded under 7.5 as they come in.

## 8. Challenges and migration plan

### 8.1 Challenges

| # | Challenge | Impact if ignored | Mitigation |
|---|---|---|---|
| 1 | SPI1 is the BCM2835 auxiliary SPI: no DMA, 4-word FIFO, so `can1` costs more CPU per frame than `can0`. | Only the IMU bus pays this cost since 2026-12-22 (all motors are on `can0` / SPI0); was: asymmetric latency between legs; CPU 3 load higher than estimated. | Measure the two channels separately in 7.4. Since 2026-12-22 the IMU is the only user of `can1`, so its 750 frames per second are the whole SPI1 cost. |
| 2 | Interrupt load: about 2,400 frames per second per channel, each a threaded IRQ plus an SPI transaction. | Starved IRQ thread fills the chip FIFO; frames vanish as `rx_over_errors`. | Section 6: CPU 3 dedicated, IRQ threads at 89 above `can-rx`. The `mcp251xfd` driver already reads every pending frame per interrupt. |
| 3 | IMU shares a leg bus. | Fear of IMU frames delaying motor frames. | CAN arbitration favours the lower ID: motor commands (0x01..0x0C), replies (0x11..0x1C) and even 0x7FF parameter frames all sit below the IMU IDs 0x515..0x517, so the IMU can delay a motor frame by at most one frame time (about 135 µs) and never the reverse. Per-socket filters keep each consumer's queue clean. Confirm with `canbusload` and the round-trip p99 in 7.4. |
| 4 | Error semantics change. The UDP bridge dropped frames silently; SocketCAN reports bus-off, error-passive and `ENOBUFS`. | Untested fault paths on the first real wiring fault. | `CAN_BUS_OFF` disable reason, per-bus counters in telemetry, operator re-enable flow unchanged. Unplug test in 7.4 is mandatory before any loaded test. |
| 5 | Interface naming depends on probe order. | Legs swapped after a reboot. | udev rule keyed on the SPI device path (5.1). App refuses to start if a configured interface is missing or down. |
| 6 | TX from the 200 Hz leg thread could block. | Leg overruns. | `O_NONBLOCK`, `txqueuelen 32`, `ENOBUFS` counted not retried. TX path is `spi_async`, so the leg thread never waits for SPI. |
| 7 | Timestamp semantics change from millisecond bridge time to nanosecond kernel receive time. | Staleness thresholds misbehave. | Audit `Motor::updateState` (`m_lastUpdateTime`), `Composer` staleness windows and `CANData.timestamp` consumers in phase 2; keep thresholds in nanoseconds. |
| 8 | The RT kernel is a custom build (6.6.31-rt30). | A rebuild without the CAN options loses the drivers. | Add `CONFIG_CAN_RAW`, `CONFIG_CAN_VCAN`, `CONFIG_CAN_MCP251XFD=m`, `CONFIG_SPI_BCM2835`, `CONFIG_SPI_BCM2835AUX` to the kernel build checklist in `installation.md`. |
| 9 | Electrical: termination, 12-motor daisy chain, isolation ground, two possible power paths (HAT DC input can power the Pi). | Intermittent bus errors that look like software faults. | Exactly two 120 Ω terminators per bus (the HAT jumper is one end), shortest possible stubs, common ground on the isolated side, one declared power path. Checked with `candump` error counters at 7.2 before any software runs. |
| 10 | Developer workflow: `vcan` needs `CAP_NET_ADMIN`; CI hosts may lack `linux/can.h`. | Tests skipped or flaky. | `tools/vcan-up.sh` plus a `vcan.service` for dev boxes; `KUAVO_WITH_SOCKETCAN=OFF` builds everything but the SocketCAN transport. |
| 11 | Mixed-transport period (legs on CAN while the IMU, or one leg, is still on UDP). | Running the wrong config on the robot. | Per-source and per-bus `transport:` keys, a startup banner that logs the transport of every bus, and refuse-to-start on mismatch instead of silent fallback. |
| 12 | Scheduling regressions from new FIFO 89 kernel threads. | A mispinned IRQ thread above the legs on the same core starves a leg. | Affinity enforced by `can-rt-tune.service` and checked at startup by the health monitor (6.4). |
| 13 | Reserving CPU 1 exclusively for the controller leaves three cores for everything else, and `isolcpus=1` means nothing runs on CPU 1 unless explicitly pinned there, including the controller's own helper threads (logging, SHM lifecycle) which would then compete with its control loop. | Controller loop jittered by its own helpers; or CPU 0 overloaded by what used to spread over four cores. | Controller pins only its control thread to CPU 1 and its helpers to CPU 0; `top -H` per-core during the 7.4 soak must show CPU 0 below about 60 %; the CPU 1 exclusivity check in 6.5 is part of the step 7 gate. |
| 14 | Code said 400 Hz in two places (`ControlledSubsystemBase.h` `PERIOD_NS`, `Composer.h` `PERIOD_NS`). | Bus load twice what this plan assumes. | Done 2026-12-12: both constants and all related comments moved to 5 ms / 200 Hz (8 files, uncommitted). Commit it as the first change of phase 1. |

### 8.2 Migration plan

Each step has a gate (go / no-go evidence) and a rollback. Every step before
the last is reversible by a config change plus re-plugging the E810 DTU; no
step changes motor firmware or Damiao IDs. All first-power steps run with
the robot on the stand and legs unloaded; the emergency-stop path and the
SHM heartbeat gating are untouched, and bus-off disable is additive.

| Step | Action | Gate | Rollback |
|---|---|---|---|
| 0 | **Baseline on UDP.** Record 30 min of round-trip p99, leg overruns and Composer staleness on today's E810 path. | Numbers recorded in `performance_tuning.md`. | none |
| 1 | **Refactor on UDP** (phase 1): `CanTransport`, `CanBus`, 200 Hz constants. | Step 0 numbers reproduced within noise; simulators green. | revert the commit |
| 2 | **vcan end-to-end** (phase 2): SocketCAN transport, filters, error handling, `-can` simulators. **Done 2026-12-12 on the Pi.** | 7.1 passes on a dev box and on the Pi. | none, no hardware involved |
| 3 | **Pi bring-up without the robot** (phase 3 start): SPI on, overlays, udev, `can-interfaces.service`, `can-rt-tune.service`. | 7.2 loopback frames seen; both interfaces up; `mcp251xfd` IRQs counting only on CPU 3. | comment out the overlay lines, reboot |
| 4 | **One motor on the bench** on a lab supply. | 7.3 passes; round-trip p99 under 1 ms. | none |
| 5 | **Mixed run**: motors on `can0` (CAN FD), IMU still on UDP through the E810 (per-bus `transport` override; the two-leg split of the earlier layout no longer applies). 30 min on the stand, unloaded, then operator-enabled. | CAN leg equal or better than the UDP leg on round-trip p99 and overruns in the same run; `rx_over_errors` zero. | set bus 0 back to `udp`, re-plug its E810 |
| 6 | **Both legs on CAN**, 1 hour soak (7.4), then the existing supervised standing and walking procedure. | 7.4 targets met; unplug test passes. | both buses back to `udp`, re-plug both E810s |
| 7 | **Apply the scheduling map** (section 6): dedicated CPU 1 for `mercury_controller` (service affinity, system-wide `CPUAffinity=0 2 3`, `isolcpus=1` cmdline, FIFO 84), application-side affinity, `mlockall`. Done as its own step so its effect is attributable. | 6.5 checks pass, including the CPU 1 exclusivity check and controller wake-up p99; 7.4 numbers equal or better than step 6. | remove the cmdline isolation and `system.conf` mask, drop the `scheduling:` block, controller back to OTHER |
| 8 | **IMU onto its own channel** (phase 5): already proven on vcan in phase 4; wire the IMU to `can1` (classic 1 Mbit/s) and set `imu.transport: socketcan`; all motors are on `can0` as CAN FD (3.2). | IMU at a steady 250 Hz; `canbusload` 35 to 43 % on that channel; motor round-trip p99 on it unchanged. | `imu.transport: udp`, re-plug the IMU to its E810 |
| 9 | **Default flip and docs** (phase 5 end): `transport: socketcan` default everywhere, `installation.md` rewritten for the HAT. E810 units powered off but left wired for one week. | One week of normal operation without a CAN-related disable. | config flip, power the E810s back on |
| 10 | **Removal** (phase 6): delete `UdpCanTransport`, `udp:` config, UDP simulator modes and services, `ImuCanFrame`; remove the E810 hardware. | Build and 7.1 green with UDP gone. | `git revert` of the single removal commit |

Steps 1, 2 and the phase 4 IMU code need no HAT and can proceed now (7.5).
Steps 3 to 6 wait for the HAT. Step 7 deliberately follows step 6 so a
scheduling change can never be confused with a transport change in the numbers.

## 9. Phases and deliverables

| Phase | Deliverable | Depends on |
|---|---|---|
| 1. Refactor | **Done 2026-12-12, awaiting approval to commit.** `CanTransport`, `UdpCanTransport`, `CanBus` rename, `can:` config block, per-second `[can]` counter log. 200 Hz constant change included. Verified on the Pi against the simulator services: 26 s run, both buses tx = rx (31,610 and 31,606 frames), zero send failures, zero staleness, clean SIGTERM exit. | nothing |
| 2. SocketCAN | **Done 2026-12-12.** `SocketCanTransport` (filters, error frames, kernel timestamps), socketcan branch in the CANAPI factory, bus-state decoding and `CAN_BUS_OFF` leg disable, `-can IFNAME` in both simulators, `test_socketcan_transport`, parameter-response dispatch fix. Builds clean; UDP regression unchanged (tx = rx, zero failures). Verified on the Pi on `vcan0`/`vcan1`: transport test all green (2,400/2,400 frames, filters, timestamps), `Kuavo` with `transport: socketcan` against both simulators tx = rx (35,254 / 31,952), injected bus-off disabled only the right leg, clean exit. | 1 |
| 3. Pi bring-up | HAT fitted, overlays, udev names, `can-interfaces.service`, `can-rt-tune.service`, `can-utils`, loopback test, one-motor test, mixed run, two-leg soak with numbers recorded. Legs on CAN, IMU still on E810 UDP. | 2, hardware |
| 4. IMU code | **Done 2026-12-12.** `ImuReader` on `CanTransport` (udp or socketcan from `imu:` config), device layout from the capture (0x515..0x517, 250 Hz, gyro then linear acc), `ImuSimulator` on the same layout with `-can`, dead duplicate `src/subsystems/ImuReader.*` removed. Verified on the Pi: IMU reader on `vcan0` shared with the left-leg simulator at exactly 250 cycles/s, zero out-of-range frames, zero drops, motor buses unaffected (tx = rx); UDP path unchanged. IMU hardware untouched. | 2 |# Plan: CAN over SPI on the Raspberry Pi RT host
| 5. Cut-over | Scheduling map applied (section 6), IMU wired onto `can1` (its own channel since 2026-12-22) and taken off the E810 DTU, `transport: socketcan` default for motors and IMU, shared-bus soak repeated, `installation.md` rewritten for the HAT. | 3, 4 |
| 6a. Scheduling | **Done 2026-12-13, activated and verified on the Pi** (isolcpus=1, drop-ins, controller service on CPU 1 at FIFO 84: wake-up p99 under 20 µs, max 25 µs over 108 s; one-hour soak with CPU 0 load: p99 under 20 µs, max 42.6 µs, 4.37 M frames per bus tx = rx; every Kuavo thread on its configured core and priority; buses tx = rx). Code: `scheduling:` config block and `rt::applyThreadConfig` on every RT thread (`lib/common/ThreadPolicy.*`), `mlockall` in `RobotBase`, IRQ placement check in `robotInit`, `mercury_controller -cpu 1 -prio 84` with wake-up latency histogram, `can-rt-tune.service`, `mercury-controller.service` affinity and memlock, `system.conf.d` and `user.slice.d` drop-ins. Root-level install (drop-ins, `isolcpus=1` cmdline, `setcap`) and the 6.5 verification are pending; see `installation.md` section 3.4. | none for the code; root on the Pi to activate |
| 6. Removal | Delete `UdpCanTransport`, `udp:` config, UDP modes of both simulators, UDP simulator services, `ImuCanFrame`. Simulators run on `vcan` only. | 5, one clean week on CAN |

Phases 1, 2 and 4 need no hardware and can start now. Phase 3 is blocked on
the HAT arriving. Keep phase 6 as its own commit so it is trivially revertible.

## 10. Remaining small decisions (defaults chosen, change if wrong)

1. Sample point left at the kernel default (87.5 % at 1 Mbit/s). Damiao
   motors use the same default; only touch it if `candump` shows CRC errors.
2. Interface names `can0` / `can1` fixed by udev path, not probe order.
3. `txqueuelen 32` rather than the wiki's 65536.
4. IMU alone on `can1` (SPI1) since 2026-12-22; the FD motor bus takes `can0` / SPI0 (DMA, deeper FIFO) because it carries 8000 frames per second against the IMU's 750. Until then the IMU shared `can0` with the left leg.
5. `mercury_controller` alone on CPU 1 at FIFO 84. The priority value is
   secondary once the core is exclusive; 84 only has to clear the default
   IRQ-thread level in case something is ever misrouted onto CPU 1.
6. The IMU reader sits on CPU 3 with the CAN I/O rather than on CPU 2, so
   it is never below its consumer (the Composer) on a shared core.
