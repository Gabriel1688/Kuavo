# Installation and Controller/Robot Connection

## 1. Controller Service

The robot's whole-body controller is `dracobip_service` from the `IJRR_WBLC_DracoBip` repository (checked out beside this one as `../IJRR_WBLC_DracoBip`). It is the only process that creates and writes the shared-memory segment; Kuavo's `Robot` attaches to it as the consumer. The systemd unit that starts it on the robot lives in this repository, `services/dracobip-service.service`, because the unit is part of the robot's core map (CAN units, CPU-affinity drop-in) that this repository owns.

### 1.0 Prerequisites

- **DracoBip first.** Build and install the controller on the robot before anything in this section:

  ```bash
  cd ../IJRR_WBLC_DracoBip
  cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DDRACOBIP_BUILD_SIM=OFF
  cmake --build build -j4
  sudo cmake --install build          # puts dracobip_service and shm_inspect in /usr/local/bin
  ```

  The shared-memory contract, `mercury_shm.h` (layout v8), is owned by that repository (`include/mercury_shm.h`). Kuavo has no copy: its configure step fetches the file at the commit pinned in `cmake/MercuryShmHeader.cmake` (`MERCURY_SHM_COMMIT`) with one shallow `git fetch` over SSH from `MERCURY_SHM_REPO`, so the build host needs network and key access to that repository once per build directory. A layout bump is a change of the pin. Development overrides: `-DMERCURY_SHM_REPO=/path/to/IJRR_WBLC_DracoBip` fetches from a local clone, `-DMERCURY_SHM_HEADER_DIR=/path` uses a file in place. The controller and the robot must be built from the same header: both refuse to pair across a `SHM_VERSION` mismatch.
- **Motors at the CAN FD data rate.** All 10 motors share `can0` as CAN FD (1 Mbit/s arbitration, 5 Mbit/s data phase). Before the first hardware run set each motor's `can_br` register to that rate with Damiao's PC tool over USB-CAN; the robot never writes it. Fallback with the same wiring: `can.buses[0].fd: false` and `control.leg_hz: 200` in `config/config.yaml`, and `KUAVO_CAN_FD_IFACES=` (empty) for `can-interfaces.service`.
- **Kuavo needs only the header from DracoBip.** Kuavo's own build fetches its dependencies (spdlog, Eigen, nlohmann json, libwebsockets, yaml-cpp) and the pinned `mercury_shm.h` at configure time and has no simulator; it builds on a machine with no DynaCoRE install.
- **One producer only.** If the robot still has the retired Mercury producer installed, remove it before the next step, otherwise two processes fight over the segment:

  ```bash
  sudo systemctl disable --now mercury-controller 2>/dev/null || true
  sudo rm -f /etc/systemd/system/mercury-controller.service /usr/local/bin/mercury-controller /usr/local/bin/mercury_controller
  sudo systemctl daemon-reload
  ```

  `tools/mercury_controller` still exists in this repository as the bench producer for `test_shm_lifecycle`; it is never installed on the robot.

### 1.1 Install the service (system-wide)

```bash
cd /path/to/Kuavo
sudo cp services/dracobip-service.service /etc/systemd/system/
sudo cp services/can-interfaces.service services/can-rt-tune.service /etc/systemd/system/
sudo install -m 0755 services/can-interfaces services/can-rt-tune /usr/local/bin/
sudo mkdir -p /etc/systemd/system.conf.d
sudo cp services/system.conf.d/50-kuavo-cpuaffinity.conf /etc/systemd/system.conf.d/
sudo systemctl daemon-reexec
sudo systemctl daemon-reload
sudo systemctl enable --now can-interfaces can-rt-tune dracobip-service
```

The unit applies the dedicated-core settings of the CAN-over-SPI plan, section 6: `CPUAffinity=1`, `LimitMEMLOCK=infinity` and `AmbientCapabilities=CAP_SYS_NICE CAP_IPC_LOCK`, so the controller can pin its control thread to CPU 1, take `SCHED_FIFO` 84 and `mlockall`. It removes a stale `/dev/shm/mercury_robot_ipc` before start and after stop, and starts after `can-rt-tune.service`. `NoNewPrivileges=` is deliberately not set: it would strip the capabilities.

### 1.2 Point the unit at another binary

The binary path is the `DRACOBIP_SERVICE` variable of the unit (default `/usr/local/bin/dracobip_service`). Override it with a drop-in rather than editing the unit:

```bash
sudo systemctl edit dracobip-service
```

```ini
[Service]
Environment="DRACOBIP_SERVICE=/home/<user>/work/IJRR_WBLC_DracoBip/build/dracobip_service"
```

The controller reads its own configuration from a path compiled into it, so the unit needs no working directory or arguments.

### 1.3 User service (no sudo)

Without passwordless sudo you can run the unit under your user session. A user manager cannot grant ambient capabilities: left in, the unit fails with `status=218/CAPABILITIES`, so the override must clear them. `CPUAffinity=` and `LimitMEMLOCK=` are applied; the controller logs that `SCHED_FIFO` was refused (see DracoBip `tech_debt.md` 4f.5) but otherwise runs:

```bash
mkdir -p ~/.config/systemd/user
cp services/dracobip-service.service ~/.config/systemd/user/
systemctl --user daemon-reload
systemctl --user edit dracobip-service
```

```ini
[Service]
Environment="DRACOBIP_SERVICE=/home/<user>/work/IJRR_WBLC_DracoBip/build/dracobip_service"
AmbientCapabilities=
```

```bash
systemctl --user enable --now dracobip-service
```

### 1.4 Manage and inspect the service

```bash
sudo systemctl status dracobip-service       # main process must be dracobip_service
sudo journalctl -u dracobip-service -f
sudo systemctl restart dracobip-service
/usr/local/bin/shm_inspect                   # lifecycle, heartbeat age, layout version 8
```

For the user service drop `sudo` and add `--user`.

## 2. Robot–Controller Connection

The Robot does not create the shared memory segment. It waits for the controller service to publish it and then attaches as a consumer.

### 2.1 Shared memory segment

The controller creates a POSIX shared memory object named:

```
/dev/shm/mercury_robot_ipc
```

It publishes:
- `magic` = `0x4D455243` ("MERC")
- `version` = `8` (`SHM_VERSION` in Controller_Bip's `include/mercury_shm.h`, fetched by Kuavo at the pinned commit)
- `lifecycle_state` = `RUNNING`
- `controller_heartbeat_ns` updated every control cycle

### 2.2 Robot startup attach

In `Robot::robotInit()` the Robot calls `tryAttachSharedMemory()` in a loop:

- Polls every `100 ms`
- Times out after `30 s`
- Exits if no valid SHM appears within the timeout

This means the Robot tolerates the controller service taking up to 30 seconds to become ready. Once attached, `Robot::attachSharedMemory()` starts the IMU, logger and leg threads.

### 2.3 Runtime validation and reconnection

`Robot::robotPeriodic()` validates the SHM every cycle:
- `magic` matches `SHM_MAGIC`
- `version` matches `SHM_VERSION`
- `lifecycle_state` is `RUNNING`
- `controller_heartbeat_ns` is fresh (stale threshold: `100 ms`)

If any check fails, `Robot::detachSharedMemory()`:
- Disables both legs
- Pauses and clears leg SHM pointers
- Stops the IMU and logger threads
- Unmaps the SHM

Then `robotPeriodic()` retries `shm_open` every `10 cycles` (`100 ms`) until the controller service is back.

### 2.4 Manual leg re-enable

After reattachment, the legs stay disabled. The operator must explicitly enable them:
- Button press mapped to `MSG_ENABLE_SUBSYSTEM` for left/right leg
- `setEnable(true)` on the `Legged` subsystem re-arms the fault-disable flag and re-enables the motors

The Robot only resumes motor control after this explicit operator action.

### 2.5 Failure scenarios

| Event | Controller behavior | Robot behavior |
|---|---|---|
| Graceful shutdown (SIGTERM) | Sets `SHUTTING_DOWN` -> `emergency_stop=true` -> `TERMINATED`, then unlinks SHM | Detects lifecycle change, detaches, retries `shm_open` |
| Crash (`kill -9`) | Heartbeat stops | Detects stale heartbeat (>100 ms), detaches, disables motors, retries `shm_open` |
| Controller restart | Recreates SHM | Reattaches after up to 100 ms retry; legs stay disabled until operator enables |

## 3. Real-time Thread Scheduling

The robot uses `SCHED_FIFO` for several threads (CAN RX threads, IMU reader, Composer, leg subsystems, main loop); policy, priority and CPU come from the `scheduling:` block of `config/config.yaml` (section 3.4). If `pthread_setschedparam` fails you will see warnings such as `failed to set SCHED_FIFO/90: Operation not permitted`. Use one of the following setups.

### 3.1 Non-sudo mode (file capabilities)

Grant `CAP_SYS_NICE` to the binary:

```bash
sudo setcap cap_sys_nice+ep cmake-build-debug/Kuavo
./cmake-build-debug/Kuavo
```

**Important:** `setcap` puts the loader in secure-execution mode. If `LD_LIBRARY_PATH` is needed to find libraries (e.g. `/usr/local/lib` or `/opt/grpc/lib`), the variable is ignored and capabilities may be dropped. Instead, register those paths in the trusted linker cache:

```bash
echo '/usr/local/lib' | sudo tee /etc/ld.so.conf.d/usrlocal.conf
# only if you have libraries under /opt/grpc/lib:
echo '/opt/grpc/lib' | sudo tee /etc/ld.so.conf.d/opt-grpc.conf
sudo ldconfig
```

After `ldconfig`, verify the libraries resolve without `LD_LIBRARY_PATH`:

```bash
ldd cmake-build-debug/Kuavo | grep 'not found'    # expect no output
```

### 3.2 Sudo mode

If you prefer not to set file capabilities, run as root and explicitly preserve the library path:

```bash
sudo LD_LIBRARY_PATH=/usr/local/lib:/opt/grpc/lib ./cmake-build-debug/Kuavo
```

Or, if you already ran the `ldconfig` steps in section 3.1:

```bash
sudo ./cmake-build-debug/Kuavo
```

### 3.3 Cgroup v1 real-time bandwidth

Even with `cap_sys_nice` or `sudo`, the kernel can still deny `SCHED_FIFO` if the process cgroup has no real-time bandwidth allocated. On RHEL/CentOS 8 this is common for `user.slice`:

```bash
cat /sys/fs/cgroup/cpu,cpuacct/user.slice/cpu.rt_runtime_us
```

If the output is `0`, all `SCHED_FIFO` requests in your session will fail. Allow RT scheduling temporarily:

```bash
sudo bash -c 'echo 950000 > /sys/fs/cgroup/cpu,cpuacct/user.slice/cpu.rt_runtime_us'
```

To make this persistent across reboots, create a systemd one-shot unit:

```bash
sudo tee /etc/systemd/system/kuavo-rt-bandwidth.service << 'EOF'
[Unit]
Description=Allow real-time scheduling for user sessions
After=local-fs.target

[Service]
Type=oneshot
ExecStart=/bin/bash -c 'echo 950000 > /sys/fs/cgroup/cpu,cpuacct/user.slice/cpu.rt_runtime_us'
RemainAfterExit=yes

[Install]
WantedBy=multi-user.target
EOF
```

Then enable it:

```bash
sudo systemctl daemon-reload
sudo systemctl enable --now kuavo-rt-bandwidth
```

Confirm the value:

```bash
cat /sys/fs/cgroup/cpu,cpuacct/user.slice/cpu.rt_runtime_us
# expected: 950000
```

### 3.4 CPU core map and the dedicated controller core

Section 6 of `doc/refactor/CAN-over-SPI/plan.md` assigns the four Pi cores:

| CPU | Threads |
|---|---|
| 0 | main robot loop (FIFO 75), MQTT client and logger (nice +10), DriverStation, network and storage IRQs |
| 1 | `dracobip_service` control thread (FIFO 84) and nothing else |
| 2 | `legs` tick (FIFO 90): one thread steps the left leg, then the right leg, every 2.5 ms |
| 3 | CAN/SPI IRQ threads (FIFO 89), `can-rx-0/1` (FIFO 88), `ksoftirqd/3` (FIFO 87), IMU reader (FIFO 80) |

The robot side needs no installation: every thread reads its entry from the
`scheduling:` block of `config/config.yaml` and logs one line such as
`[sched] legs: fifo/90 cpu=2` at startup. `scheduling.enabled: false` restores
the old behaviour (priorities only, no affinity).

**Privileges for a hand-started `Kuavo`.** SCHED_FIFO and `mlockall` need
either a PAM limit for the user or file capabilities on the binary. Prefer the
limit during development: file capabilities are stripped every time the binary
is rebuilt.

```bash
# once; takes effect at the next login
sudo tee /etc/security/limits.d/50-kuavo-rt.conf <<'EOT'
gabriel  -  rtprio   95
gabriel  -  memlock  unlimited
EOT

# alternative, to repeat after every build
sudo setcap cap_sys_nice,cap_ipc_lock+ep cmake-build-debug/Kuavo
getcap cmake-build-debug/Kuavo
```

**Reserving CPU 1 for the controller** takes three root-level steps:

```bash
cd /home/gabriel/work/Kuavo

# 1. controller service: pinned to CPU 1, FIFO 84, memlock unlimited
#    (dracobip_service itself comes from `sudo cmake --install build` in ../IJRR_WBLC_DracoBip, section 1.0)
sudo install -m 644 services/dracobip-service.service /etc/systemd/system/

# 2. everything else off CPU 1 (services and ssh sessions)
sudo install -D -m 644 services/system.conf.d/50-kuavo-cpuaffinity.conf /etc/systemd/system.conf.d/50-kuavo-cpuaffinity.conf
sudo install -D -m 644 services/user.slice.d/50-kuavo-cpuaffinity.conf /etc/systemd/system/user.slice.d/50-kuavo-cpuaffinity.conf

# 3. CAN/SPI interrupts and their threads onto CPU 3, network onto CPU 0
sudo install -m 755 services/can-rt-tune /usr/local/bin/
sudo install -m 644 services/can-rt-tune.service /etc/systemd/system/

sudo systemctl daemon-reexec && sudo systemctl daemon-reload
sudo systemctl enable --now can-rt-tune dracobip-service
sudo usermod -aG systemd-journal gabriel     # lets the user read the controller's journal
```

Once the user.slice drop-in is active, nothing started from an ssh session can
be placed on CPU 1 (`taskset -c 1 true` fails with "Invalid argument"). The
controller therefore reaches its core only as the service; a hand-started
`dracobip_service` has its CPU 1 request refused and runs on CPUs 0, 2 and 3.
After rebuilding the controller, `sudo cmake --install build` in the DracoBip
tree and `sudo systemctl restart dracobip-service`. The service runs as root and
creates `/dev/shm/mercury_robot_ipc` world-writable, so `Kuavo` can attach as the
robot user; a segment showing `-rw-r--r-- root` comes from a controller built
before that fix and makes `Kuavo` log `SHM ... Permission denied`.

**Keeping the kernel off CPU 1.** `/boot/firmware/cmdline.txt` is a single
line; the firmware ignores everything after the first newline. Append to that
line, never on a new one, and reboot:

```bash
sudo sed -i '1s/$/ isolcpus=1 nohz_full=1 rcu_nocbs=1 irqaffinity=0,2,3/' /boot/firmware/cmdline.txt
# if the parameters ended up on a second line, join it onto the first:
sudo sed -i '1{N;s/\n/ /}' /boot/firmware/cmdline.txt
cat /boot/firmware/cmdline.txt     # exactly one line
sudo reboot
```

Check the result:

```bash
cat /sys/devices/system/cpu/isolated          # 1
ps -eLo tid,comm,psr,rtprio,policy | grep -E 'left|right|can-rx|composer|imu-reader|main|dracobip|irq/|spi|ksoftirqd/3'
ps -eLo tid,ppid,comm,psr | awk '$4==1 && $2!=2'   # only dracobip_service (kernel per-CPU threads have ppid 2)
journalctl -u dracobip-service -n 3                # the controller's scheduling line and its status line (overrun counter)
grep -E 'mcp251|spi|genet' /proc/interrupts        # counts grow on CPU 3 and CPU 0 only
```

The plan's targets on the dedicated core are p99 wake-up latency under 50 µs
and max under 200 µs; DracoBip's `tech_debt.md` 4f.5 records how its service
reports pacing overruns.

## 4. Damiao Simulator Services

For testing without real motor hardware, run one Damiao simulator process per leg as a systemd service.

### 4.1 Build and install the simulator binary

```bash
cd /home/gabriel_wang/work/Kuavo
cmake --build cmake-build-debug --target DamiaoSimulator
sudo cp cmake-build-debug/tools/DamiaoSimulator /usr/local/bin/
sudo cp services/damiao-simulator /usr/local/bin/
sudo chmod +x /usr/local/bin/damiao-simulator
```

### 4.2 Install the left and right leg unit files

```bash
sudo cp services/damiao-simulator-left.service /etc/systemd/system/
sudo cp services/damiao-simulator-right.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now damiao-simulator-left
sudo systemctl enable --now damiao-simulator-right
```

The wrapper reads the environment variables from each unit file and passes them to `DamiaoSimulator`:

| Service | Motor IDs | Bus | Simulated leg |
|---|---|---|---|
| `damiao-simulator-left` | `1,2,3,4,5` | `can0` (SocketCAN, CAN FD) | Left |
| `damiao-simulator-right` | `6,7,8,9,10` | `can0` (SocketCAN, CAN FD) | Right |

Both legs share the FD motor bus, as on the robot. The simulator reads the interface MTU at start: 72 (an `fd on` HAT channel or the vcan the unit creates) makes it answer with FD frames and the bit-rate switch, 16 keeps classic frames.

Both units run on SocketCAN and order themselves after
`vcan-interfaces.service` (section 7). The E810 UDP mode is still in the
wrapper for the bridge bench, until phase 6 of the CAN-over-SPI plan removes
it: a drop-in with `Environment="DAMIAO_SIMULATOR_CAN="` restores the UDP
defaults (`-local 8886 -remote 8887` left, `8888`/`8889` right).

### 4.3 Manage the simulators

```bash
sudo systemctl status damiao-simulator-left damiao-simulator-right
sudo journalctl -u damiao-simulator-left -f
sudo journalctl -u damiao-simulator-right -f

# Stop / restart
sudo systemctl restart damiao-simulator-left
sudo systemctl restart damiao-simulator-right
```

To override the motor IDs or ports for one service, edit the unit:

```bash
sudo systemctl edit damiao-simulator-left
```

## 5. IMU Simulator Service

The IMU simulator is managed by a systemd unit file so it starts automatically on boot for testing without real IMU hardware.

### 5.1 Install the service (system-wide)

Build the IMU simulator binary, then copy the service artifacts:

```bash
# Build the IMU simulator binary
cd /path/to/Kuavo
cmake --build cmake-build-debug --target ImuSimulator

# Install the IMU simulator binary and wrapper
sudo cp cmake-build-debug/tools/ImuSimulator /usr/local/bin/
sudo chmod +x /usr/local/bin/ImuSimulator
sudo cp services/imu-simulator /usr/local/bin/
sudo chmod +x /usr/local/bin/imu-simulator

# Install the systemd unit file
sudo cp services/imu-simulator.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable imu-simulator
sudo systemctl start imu-simulator
```

### 5.2 User service (no sudo)

If you do not have passwordless sudo, you can run the IMU simulator under your user session:

```bash
mkdir -p ~/.config/systemd/user
cp services/imu-simulator.service ~/.config/systemd/user/
systemctl --user daemon-reload
systemctl --user enable imu-simulator
systemctl --user start imu-simulator
```

You must set `IMU_SIMULATOR` to the built binary path inside the user unit file, e.g.:

```ini
Environment="IMU_SIMULATOR=/home/<user>/work/Kuavo/cmake-build-debug/tools/ImuSimulator"
```

### 5.3 Environment variables

| Variable | Default | Meaning |
|---|---|---|
| `IMU_SIMULATOR` | `/usr/local/bin/ImuSimulator` | Path to the IMU simulator binary |
| `IMU_SIMULATOR_FREQ` | `250` | Streaming frequency (Hz) |
| `IMU_SIMULATOR_BASE` | `0x515` | CAN base ID (hex) |
| `IMU_SIMULATOR_CAN` | `can1` (unit) / empty (wrapper) | SocketCAN interface (the IMU bus); empty selects UDP mode |
| `IMU_SIMULATOR_LOCAL` | `8891` | UDP mode only: local port bound by the simulator |
| `IMU_SIMULATOR_REMOTE` | `8890` | UDP mode only: remote port (ImuReader listens here) |

Override them with a systemd drop-in file:

```bash
sudo systemctl edit --full imu-simulator
# or, for user service:
systemctl --user edit --full imu-simulator
```

### 5.4 Manage the service

```bash
# Check status
sudo systemctl status imu-simulator
# journal logs
sudo journalctl -u imu-simulator -f

# Stop / restart
sudo systemctl stop imu-simulator
sudo systemctl restart imu-simulator
```

For the user service, drop `sudo` and add `--user`:

```bash
systemctl --user status imu-simulator
systemctl --user restart imu-simulator
```

### 5.5 Debug build quick install

To run the IMU simulator directly from the CMake build directory without installing the binary system-wide, create a user service that points at the debug build:

```bash
mkdir -p ~/.config/systemd/user
cat > ~/.config/systemd/user/imu-simulator.service << 'EOF'
[Unit]
Description=LPMS-IG1 IMU simulator (debug build)
After=network.target

[Service]
Type=simple
ExecStart=/home/gabriel_wang/work/Kuavo/cmake-build-debug/tools/ImuSimulator -freq 250 -base_id 0x515 -local 8891 -remote 8890
Restart=on-failure
RestartSec=2
StandardOutput=journal
StandardError=journal

[Install]
WantedBy=default.target
EOF

systemctl --user daemon-reload
systemctl --user enable imu-simulator
systemctl --user start imu-simulator
```

This is the fastest way to start the IMU simulator for development and testing.

## 6. MQTT Broker on Raspberry Pi

The Robot uses MQTT over WebSockets. On the Raspberry Pi, install and run Mosquitto as the broker.

### 6.1 Install Mosquitto

```bash
sudo apt-get update
sudo apt-get install -y mosquitto mosquitto-clients
```

### 6.2 Enable and start the broker

```bash
sudo systemctl enable --now mosquitto
systemctl status mosquitto
```

### 6.3 Configure WebSockets (optional but required for browser clients)

Edit `/etc/mosquitto/mosquitto.conf`:

```bash
sudo tee -a /etc/mosquitto/mosquitto.conf << 'EOF'
listener 1883
listener 9001
protocol websockets
allow_anonymous true
EOF
```

Restart Mosquitto:

```bash
sudo systemctl restart mosquitto
```

### 6.4 Quick test on the Pi

Open two terminals on the Pi.

Terminal 1 (subscribe):

```bash
mosquitto_sub -h 127.0.0.1 -p 1883 -t test/topic -v
```

Terminal 2 (publish):

```bash
mosquitto_pub -h 127.0.0.1 -p 1883 -t test/topic -m "hello from pi"
```

Terminal 1 should display:

```
test/topic hello from pi
```

### 6.5 Allow remote connections

If you publish from another host, edit the config and ensure the listener binds to all interfaces:

```bash
listener 1883 0.0.0.0
listener 9001 0.0.0.0
protocol websockets
allow_anonymous true
```

Then restart Mosquitto and open the firewall:

```bash
sudo systemctl restart mosquitto
sudo ufw allow 1883/tcp
sudo ufw allow 9001/tcp
```

## 7. Virtual CAN interfaces (hardware-free SocketCAN runs)

On a machine without the CAN HAT, `vcan-interfaces.service` creates two vcan
devices named `can0` and `can1`. The names match the HAT channels on the
robot, so the committed `config/config.yaml` (`transport: socketcan`), the CAN
filters and every `candump`/`canbusload` command are the same on both. The
unit skips itself where the `mcp251xfd` driver has bound a controller and
conflicts with `can-interfaces.service`; exactly one of the two is enabled on a
given box. Never enable it on the robot. The unit sets `can0` to MTU 72, the
CAN FD motor bus, and `can1` to MTU 16, the classic IMU bus, so an FD frame
is refused on `can1` exactly as on hardware (`KUAVO_VCAN_FD_IFACES` picks the
FD set; empty for the classic fallback).

### 7.1 Hardware-free run

```bash
cd /home/gabriel/work/Kuavo
sudo apt install can-utils            # candump, canbusload (dnf on RHEL)
sudo install -m 644 services/vcan-interfaces.service \
    services/damiao-simulator-left.service services/damiao-simulator-right.service \
    services/imu-simulator.service /etc/systemd/system/
sudo install -m 755 services/damiao-simulator services/imu-simulator /usr/local/bin/
sudo systemctl daemon-reload
sudo systemctl disable --now can-interfaces 2>/dev/null   # must not run beside the vcan unit
sudo systemctl enable --now vcan-interfaces damiao-simulator-left damiao-simulator-right imu-simulator
ip -br link show type vcan            # can0 and can1 UNKNOWN (up)
ip -d link show can0 | grep -o 'mtu [0-9]*'   # mtu 72 (FD motor bus); can1 reports mtu 16
candump -t d can1 | head             # IMU frames 0x515-0x517 every 4 ms
```

Then the robot side, exactly as on hardware (sections 1 and 2):
`dracobip-service` first, then `Kuavo` from a directory whose parent holds
`config/`. Enable both legs headlessly with `tools/simDS.sh`, which publishes
the enabled-teleop DriverStation packet from `tools/ds_packets/` over the
local MQTT broker (section 6); `teleopInit` enables both legs.

Without root for the units, the same run works with plain processes:
`modprobe vcan`, the two `ip link add ... type vcan` commands and
`ip link set can0 mtu 72`, `ip link set can1 mtu 16` once (MTU changes need
the link down), then `DamiaoSimulator -ids 1,2,3,4,5 -can can0`,
`DamiaoSimulator -ids 6,7,8,9,10 -can can0`, `ImuSimulator -freq 250
-base_id 0x515 -can can1`, which are the arguments the wrappers produce.
The simulated motors report the DM-J8009P-2EC register presets (PMAX 12.5,
VMAX 45, TMAX 54), so Kuavo's mapping read-back passes about 3 s after
start and the legs begin dispatching ("MIT mapping of every motor read back
and verified"). To rehearse the refusal, start one simulator with `-tmax 18`:
that leg must log "MIT mapping mismatch" for each of its motors and
"All motors disabled (fault shutdown): reason=9" and never dispatch.

### 7.2 Limits and the optional wire-time approximation

A vcan delivers every frame instantly: no bitrate, no arbitration, no bus-off,
no `rx_over_errors`. Timing numbers come from the HAT bench (plan 7.2 and
7.4). To shake out code that assumes an instant reply,
`sudo tc qdisc add dev can0 root netem delay 120us` adds about one classic
frame time at 1 Mbit/s; it is not part of any unit. Remove it with
`sudo tc qdisc del dev can0 root`.

`sudo systemctl stop vcan-interfaces` deletes the devices again.

### 7.3 Rehearsal without root: UDP transport and a stand-in broker

A box with no `sudo` (the robot VM used for the simulator runs) has neither
vcan devices nor Mosquitto. The same rehearsal runs over the UDP transport,
which needs nothing but loopback sockets:

```bash
# a copy of config/ with both transports set to udp (the Robot reads ../config/config.yaml)
mkdir -p ~/rehearsal/run && cp -r config ~/rehearsal/config
sed -i 's/^  transport: socketcan/  transport: udp/' ~/rehearsal/config/config.yaml   # can: and imu:
tools/mqtt_stub_broker.py &                                   # stand-in for Mosquitto on 1883
build/tools/DamiaoSimulator -ids 1,2,3,4,5,6,7,8,9,10 -local 8886 -remote 8887 &   # one bus (udp ports of server_id 0)
build/tools/ImuSimulator -freq 250 -base_id 0x515 -local 8891 -remote 8890 &
(cd ~/rehearsal/run && ../../work/Kuavo/build/Kuavo) &        # from a directory whose ../config is the copy
tools/simDS.sh                                                # enables both legs; falls back to a Python publisher
# the controller side: the real service, or the test producer from the controller repository
(cd ../IJRR_WBLC_DracoBip && build/shm_test_producer --freq 400 --dur 50 --kp 0 --kd 0 --tau 0)
```

Expected in the Robot log, in this order: `holding MIT dispatch until every
motor's PMAX/VMAX/TMAX are read back`, about 2 to 3 s later `MIT mapping of
every motor read back and verified; dispatch allowed` for each leg, and after
the first full sweep (about 15 s) one `identity:` line per motor ending in
`mapping OK`. The producer's shutdown ends the run with `reason=3 (SHM
lifecycle not RUNNING)`, which is the normal stop path. With the simulator
started as `-tmax 18` the legs instead log `reason=9 (MIT mapping registers
differ from the host's encoding table)` about 2 s after the enable, every
identity line ends in `mapping MISMATCH`, and the bus carries only the register
reads and the disable frames (no MIT dispatch). Run on the robot VM on
2026-12-26 with both outcomes as described (Controller_Bip tech_debt 5.4).

A register reply lost in the first pass shows as `?` in that motor's identity
line (the line is logged once; later passes fill the value but do not log
again); the mapping verdict needs only the three range registers. The UDP
path has no CAN timing at all, so it says nothing about bus load.

## 8. SPI0 DMA on Raspberry Pi 4B

How SPI DMA works on the Pi 4B, how to enable the SPI controller so DMA is available, and how to verify it. Written against Raspberry Pi OS Bookworm on the Kuavo controller Pi (hostname `Kuavo`), December 2026.

### 8.1 What you can and cannot configure

- There is **no DMA toggle** in `raspi-config` or `config.txt`. DMA for SPI0 comes from the `dmas` / `dma-names` properties that the base device tree already gives the `fe204000.spi` node. The `spi-bcm2835` controller driver requests those two channels when it probes and holds them for as long as it is loaded.
- The only user-facing switch is the SPI controller itself: `dtparam=spi=on`. Without it the `spi_bcm2835` module is never loaded, so there is no controller, no `spi0.x` device and nothing for DMA to attach to.
- The CAN driver (`mcp251xfd`, `mcp2515`) and `spidev` never decide about DMA. They build `spi_message`s with DMA-safe buffers; the controller driver picks the mechanism **per transfer**.

#### Per-transfer mechanism chosen by `spi-bcm2835`

| Transfer | Mechanism | Driver constant |
| :-- | :-- | :-- |
| Wire time under 30 µs | Polling in the caller's context | `BCM2835_SPI_POLLING_LIMIT_US = 30` |
| 30 µs or more, under 96 bytes | Interrupt-driven FIFO | |
| 96 bytes or more, buffer DMA-capable | DMA | `BCM2835_SPI_DMA_MIN_LENGTH = 96` |

Both constants are compile-time values in `drivers/spi/spi-bcm2835.c`, not device-tree or module parameters. Short transfers are polled on purpose: DMA setup costs more than a 20-byte transfer.

Consequence for the CAN driver: 22-byte TX object writes are polled, RX and TEF bulk reads cross 96 bytes once about five frames are pending and then use DMA. `ethtool -C can0 rx-usecs-irq 100` makes those reads larger, which is the real lever.

Pi 5 note: its SPI controllers live in the RP1 chip under a different driver with different thresholds. Everything here applies to the Pi 4B and earlier.

### 8.2 Enable the SPI controller

Either:

```bash
sudo raspi-config nonint do_spi 0
```

or add to `/boot/firmware/config.txt`:

```
dtparam=spi=on
```

Then add the overlay for what sits on SPI0:

| Hardware on SPI0 | Overlay line |
| :-- | :-- |
| Nothing yet, plain `/dev/spidev0.x` | default with `dtparam=spi=on`; `dtoverlay=spi0-1cs` for a single CS |
| MCP2518FD / MCP2517FD board, 40 MHz crystal, INT on GPIO25 | `dtoverlay=mcp251xfd,spi0-0,oscillator=40000000,interrupt=25` |
| MCP2515 module, 8 MHz crystal, INT on GPIO25 | `dtoverlay=mcp2515-can0,oscillator=8000000,interrupt=25` |

Reboot after editing.

### 8.3 Verify, in order

```bash
lsmod | grep -E "spi_bcm2835|mcp251"
```
Expected: `spi_bcm2835` listed. `mcp251xfd` or `mcp251x` appears only with a CAN overlay.

```bash
ls /sys/bus/platform/drivers/spi-bcm2835/ /sys/bus/spi/devices/
```
Expected: `fe204000.spi` in the driver directory; `spi0.0` (and `spi0.1` with two chip selects) in the devices directory.

```bash
sudo mount -t debugfs none /sys/kernel/debug 2>/dev/null; sudo cat /sys/kernel/debug/dmaengine/summary
```
Expected, as recorded on the Kuavo Pi on 2026-12-21:

```
dma0 (fe007000.dma-controller): number of channels: 8
 dma0chan0    | fe300000.mmcnr:rx-tx
 dma0chan1    | fe204000.spi:tx
 dma0chan2    | fe204000.spi:rx
```

The summary lists only channels a driver currently holds. If the two `fe204000.spi` lines are missing:

- No `fe204000.spi` in the driver directory → SPI is still disabled; recheck `config.txt` and reboot.
- Controller present but no DMA client → look for the one message the driver prints in that case:

```bash
dmesg | grep -iE "spi|dma mode"
```
"not using dma mode" means an overlay or custom device tree removed the `dmas` property.

Note: `dmesg | grep spi0` shows nothing on a *successful* probe. Silence is not evidence either way; use the sysfs and debugfs checks above.

### 8.4 Exercise DMA with a spidev loopback

Jumper MOSI (header pin 19) to MISO (pin 21). A 256-byte transfer is above the 96-byte threshold, so it goes through DMA. Standard library only:

```python
import fcntl, struct, array, os
fd = os.open("/dev/spidev0.0", os.O_RDWR)
fcntl.ioctl(fd, 0x40046B04, struct.pack("I", 8_000_000))   # SPI_IOC_WR_MAX_SPEED_HZ
tx = array.array("B", range(256))
rx = array.array("B", [0] * 256)
tb, _ = tx.buffer_info(); rb, _ = rx.buffer_info()
msg = struct.pack("QQIIHBBI", tb, rb, 256, 8_000_000, 0, 8, 0, 0)
fcntl.ioctl(fd, 0x40206B00, msg)                            # SPI_IOC_MESSAGE(1)
print("loopback OK" if tx == rx else "MISMATCH")
```

DMA interrupt counts should rise by one or two per transfer:

```bash
grep -i dma /proc/interrupts
```

All-zero or all-one `rx` means the jumper is missing, not a DMA fault. For per-transfer detail:

```bash
sudo trace-cmd record -e spi:spi_transfer_start -e spi:spi_transfer_stop sleep 2 && trace-cmd report | head
```

### 8.5 SocketCAN loopback once the controller board is attached

With the CAN overlay loaded, `spi0.0` becomes `can0`. Controller-internal loopback needs no bus and no transceiver:

```bash
sudo apt install -y can-utils
sudo ip link set can0 type can bitrate 1000000 loopback on
sudo ip link set can0 up
candump can0 &
cansend can0 123#DEADBEEF
ip -s -details link show can0
```

For CAN FD on the MCP2518FD add `fd on dbitrate 5000000` to the link command and send with `cansend can0 123##1DEADBEEF`.

### 8.6 Interrupts per SPI transfer

- Up to three leading bytes of an unaligned buffer are pushed through the FIFO by polling, no interrupt.

For comparison, the same 130 bytes in interrupt mode (no DMA) would raise about three interrupts: RXR when 48 of the 64 FIFO bytes are received, plus DONE. Under 30 µs of wire time the driver polls and raises none. That is why the DMA threshold sits at 96 bytes.

### 8.7 mcp251xfd without DMA, per CAN frame

The driver does **not** chunk SPI data into 13-byte pieces; 13 bytes is the Kuavo UDP-over-CAN packing, not anything on SPI. The SPI unit is one chip object per CAN frame, command and address included:

| SPI transfer | Bytes | Wire time at 16.7 MHz | Mechanism |
| :-- | :-- | :-- | :-- |
| TX object load | 18 | 9 µs | polled |
| FIFOCON write (TXREQ + UINC) | 3–4 | 2 µs | polled |
| RX object read (with timestamp) | 22 | 11 µs | polled |
| TEF entry read | 14 | 7 µs | polled |
| Bulk read of 3–5 objects | 62–110 | 30–53 µs | interrupt mode below 96 bytes, DMA above |

Per CAN frame, at 16.7 MHz SPI:

| Event | SPI interrupts | GPIO interrupt (chip INT pin) |
| :-- | :-- | :-- |
| Transmit: object load + FIFOCON write | 0 | 0 at send time |
| Transmit complete: TEF entry | 0 | 1 |
| Receive one frame | 0 | 1 |

SPI interrupts are zero because every per-frame transfer is under 30 µs and is polled. The cost is the chip's INT line: one hard GPIO interrupt per CAN event, each waking the driver's threaded handler for a 60–80 µs round of polled reads. The handler loops until the chip's INT register is clear, so events arriving during a round are absorbed.

Per 10-command / 10-feedback tick:

| Setup | GPIO interrupts | SPI interrupts |
| :-- | :-- | :-- |
| Classic CAN 1 Mbps, no coalescing | 15–20 (events 125 µs apart, little absorption) | 0 |
| CAN FD 5 Mbps, no coalescing | 8–12 (events 50 µs apart, rounds absorb neighbours) | 0–2 |
| Either, with coalescing (8.8) | 2–4 | 2–4 without DMA; 2–4 DMA completions with DMA |

Coalescing is an order-of-magnitude lever. DMA only changes the mechanism of the few large reads that coalescing creates.

### 8.8 Interrupt coalescing

Coalescing lets several events accumulate and handles them with one interrupt. Borrowed from Ethernet drivers ("interrupt moderation"); `ethtool -C` is the knob.

- **Without:** the MCP2518FD asserts INT as soon as one frame lands in the RX FIFO. One interrupt, one handler round, one object read, repeat 50 µs later.
- **With:** the driver holds INT until either threshold is reached, whichever comes first:
  - a count, `rx-frames-irq`: the FIFO reached N objects (chip half-full flag);
  - a time, `rx-usecs-irq`: a deadline since the first frame, enforced by an hrtimer in the driver that re-enables the interrupt.
  Then one interrupt, one bulk SPI read of all pending objects, large enough for DMA.
- Same on the transmit side for the TEF: `tx-frames-irq`, `tx-usecs-irq`.

**Trade-off: latency.** A coalesced frame waits up to `rx-usecs-irq`. At 500 Hz the last feedback lands about 1 ms into the tick; a 100 µs window moves it to 1.1 ms, which the budget absorbs. A 1 ms window would not.

**Setting it** (the interface must exist; see 8.9). The frame-count thresholds must equal half the ring size on this driver, so size the rings first:

```bash
sudo ip link set can0 down && sudo ethtool -G can0 rx 32 tx 16
sudo ethtool -C can0 rx-frames-irq 16 rx-usecs-irq 100 tx-frames-irq 8 tx-usecs-irq 100
sudo ip link set can0 up && ethtool -c can0
```

With ten frames per tick the count threshold of 16 is never reached, so the 100 µs timer is what fires.

### 8.9 "Cannot find device can0"

Seen on the Kuavo Pi on 2026-12-21 after SPI0 was enabled: `can0` only exists once a CAN controller is on SPI0 and its overlay is loaded. Until then `spi0.0` / `spi0.1` are plain `spidev` nodes:

```bash
cat /sys/bus/spi/devices/spi0.0/modalias   # spi:spidev today, spi:mcp2518fd after the overlay
```

After wiring the MCP2518FD board and adding `dtoverlay=mcp251xfd,spi0-0,oscillator=40000000,interrupt=25`, reboot and check:

```bash
dmesg | grep -i mcp251 && ip -details link show can0
```

A healthy probe logs the chip revision and SPI clock; the link shows `can0` in state `STOPPED`. Usual probe failures, in order: wrong `oscillator` for the crystal on the board, INT on a different GPIO than the overlay names, board wired to SPI1 or CE1 while the overlay says `spi0-0`.

### 8.10 Side finding from the same boot log

The Kuavo Pi kernel reported `nohz_full=1` and `rcu_nocbs=1` as unknown parameters, so it was built without `CONFIG_NO_HZ_FULL` and `CONFIG_RCU_NOCB_CPU`. Only `isolcpus=1` and `irqaffinity=0,2,3` are in effect. Check the rest with:

```bash
sudo modprobe configs; zcat /proc/config.gz | grep -E "CONFIG_(PREEMPT_RT|NO_HZ_FULL|RCU_NOCB_CPU|HIGH_RES_TIMERS)="
```

If `PREEMPT_RT` is also unset, install `linux-image-rpi-v8-rt` or build with those options; the 500 Hz timing budget in the commissioning notes assumes the RT kernel.

## 9. Controller data logging (DracoBip DataManager to a remote receiver)

The DracoBip controller (`dracobip_service` on the Pi) does not write log files itself. Its
`DataManager` thread sends two UDP streams: one `DATA_SETUP` datagram on port 61124 when the
controller's test initialises and then once a second (variable names and widths), and one sample
of every registered variable on port 61125 every 5 ms (25 variables, 132 doubles). A receiver,
`Status_Display` from `Addition/Data_Manager` in the controller repository, listens on both ports
and writes `experiment_data/<name>.txt` under its own source tree: one file per variable, one
tab-separated line per sample. Joint arrays are 10 wide in the controller order (left hip yaw,
hip roll, hip pitch, knee, ankle, then the right leg).

Since 2026-12-22 the receiver runs on the simulator VM, not on the Pi, so the file writing stays
off the robot. The path is: Pi → Windows host (192.168.18.9) → VMware NAT forward → VM
(192.168.9.129). The Pi cannot reach the VM directly (the VM sits behind VMware NAT on the host),
so the forward on the host is required and every check of the files is done from the host, not
from the Pi.

### 9.1 One-time setup

On the Windows host, as administrator, add the forwards inside the `[incomingudp]` section of
`C:\ProgramData\VMware\vmnetnat.conf` (the section is not the last one; the lines must stay
inside it), restart the NAT service, and open the two ports on the host firewall:

```
61124 = 192.168.9.129:61124
61125 = 192.168.9.129:61125
```

```
net stop "VMware NAT Service" && net start "VMware NAT Service"
netsh advfirewall firewall add rule name="DracoBip datalog UDP" dir=in action=allow protocol=UDP localport=61124,61125
netstat -ano -p udp | findstr 6112
```

The last command must list 61124 and 61125 bound by the NAT service (`vmnat.exe`).

On the VM, the receiver is a user service, `~/.config/systemd/user/dracobip-datalog.service`. It
holds stdin open for `Status_Display` (the program exits when stdin closes), moves a non-empty
`experiment_data/` to `experiment_data_<timestamp>` before each start, and runs at low priority.
Enable it and let it survive logout:

```bash
systemctl --user daemon-reload
systemctl --user enable --now dracobip-datalog.service
loginctl enable-linger "$USER"
ss -ulpn | grep 61124          # Status_Display waiting for the setup message
```

On the Pi, `dracobip-service.service` carries the destination:

```
Environment=DRACOBIP_DATALOG_HOST=192.168.18.9
```

Unset or empty means loopback, for a receiver on the Pi itself (section 9.4).

### 9.2 Enable and disable logging

The switch is the receiver. The controller keeps sending whether or not anything listens; the
datagrams are dropped at the first closed port and cost nothing further. On the VM (or from the
Windows host over ssh):

```bash
systemctl --user stop dracobip-datalog       # pause: nothing is written
systemctl --user start dracobip-datalog      # resume: new files, previous run kept as experiment_data_<timestamp>
systemctl --user disable dracobip-datalog    # do not start at boot (enable to undo)
systemctl --user status dracobip-datalog
journalctl --user -u dracobip-datalog -n 20
```

A restarted receiver learns the layout from the controller's once-a-second setup resend, so no
controller restart is needed. The first write of a new receiver truncates the files, which is
why the unit moves the previous run aside.

To silence the sender itself (about 2 percent of CPU 1 on the Pi), point it at loopback with a
drop-in and restart the controller. A controller restart recreates the shared-memory segment, so
Kuavo must be restarted too and the legs re-enabled with a Driver Station packet:

```bash
sudo systemctl edit dracobip-service         # add:  [Service]
                                             #       Environment=DRACOBIP_DATALOG_HOST=
sudo systemctl restart dracobip-service && sleep 2 && sudo systemctl restart Kuavo && sleep 4
~/work/Kuavo/tools/simDS.sh
```

Remove the drop-in (`sudo systemctl revert dracobip-service`) and repeat the restarts to send
again. There is no runtime switch inside the controller: `DataManager::start()` is called
unconditionally in `DracoBip_interface.cpp`.

### 9.3 Verify

From the Windows host:

```bash
ssh gabriel@192.168.9.129 "wc -l ~/work/IJRR_WBLC_DracoBip/experiment_data/*.txt | tail -3"
```

Expect 25 files growing by about 200 lines per second (the sampler runs at 200 Hz, so at a 400 Hz
controller tick every second tick is recorded). About 70 MB per hour. On the Pi,
`journalctl -u dracobip-service | grep "DataManager] streaming"` shows the destination and the
variable count. If the files do not grow: `netstat -ano -p udp | findstr 6112` on the host must
show both ports bound (forward in place), and `ss -ulpn | grep 6112` on the VM must show
`Status_Display` on 61124 (and on 61125 once it has received a setup).

### 9.4 Receiver on the Pi instead

`dracobip-datalog.service` in the controller repository root is the same receiver as a system
unit on the Pi, ordered before and restarted with `dracobip-service`, writing under
`~/work/Controller_Bip/experiment_data/`. To use it: install the unit, leave
`DRACOBIP_DATALOG_HOST` unset in `dracobip-service.service`, `sudo systemctl enable --now
dracobip-datalog`, then restart the controller and Kuavo as in 9.2. It reopens 25 files 200 times
a second on the Pi's disk, which is the load the remote receiver avoids.

### 9.5 Caveats

- UDP through the NAT drops silently: if the VM or the host is down the controller does not
  notice. Check that `time.txt` is growing before a run that must be logged.
- The sampler copies the controller's variables without a lock, so a row can mix two adjacent
  ticks (controller tech_debt.md 4g.8, 7h.2).
- `temperature.txt` and `motor_current.txt` are always zero: shared-memory layout v7 carries no
  motor telemetry.
