# Installation and Controller/Robot Connection

## 1. Controller Service

The controller is managed by a systemd unit file so it starts automatically on boot.

### 1.1 Install the service (system-wide)

Build the controller binary, then copy the service artifacts:

```bash
# Build the controller binary
cd /path/to/Kuavo
cmake --build cmake-build-debug --target mercury_controller

# Install the controller binary and wrapper
sudo cp cmake-build-debug/tools/mercury_controller /usr/local/bin/
sudo chmod +x /usr/local/bin/mercury_controller
sudo cp services/mercury-controller /usr/local/bin/
sudo chmod +x /usr/local/bin/mercury-controller

# Install the systemd unit file
sudo cp services/mercury-controller.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable mercury-controller
sudo systemctl start mercury-controller
```

### 1.2 User service (no sudo)

If you do not have passwordless sudo, you can run the controller under your user session:

```bash
mkdir -p ~/.config/systemd/user
cp services/mercury-controller.service ~/.config/systemd/user/
systemctl --user daemon-reload
systemctl --user enable mercury-controller
systemctl --user start mercury-controller
```

You must set `MERCURY_CONTROLLER` to the built binary path inside the user unit file, e.g.:

```ini
Environment="MERCURY_CONTROLLER=/home/<user>/work/Kuavo/cmake-build-debug/tools/mercury_controller"
```

### 1.3 Environment variables

| Variable | Default | Meaning |
|---|---|---|
| `MERCURY_CONTROLLER` | `/usr/local/bin/mercury_controller` | Path to the controller binary |
| `MERCURY_CONTROLLER_FREQ` | `200` | Control loop frequency (Hz) |
| `MERCURY_CONTROLLER_DUR` | `100000` | Maximum run duration (seconds) |
| `MERCURY_CONTROLLER_JOINTS` | `12` | Number of active joints |

Override them with a systemd drop-in file:

```bash
sudo systemctl edit --full mercury-controller
# or, for user service:
systemctl --user edit --full mercury-controller
```

### 1.4 Manage the service

```bash
# Check status
sudo systemctl status mercury-controller
# journal logs
sudo journalctl -u mercury-controller -f

# Stop / restart
sudo systemctl stop mercury-controller
sudo systemctl restart mercury-controller
```

For the user service, drop `sudo` and add `--user`:

```bash
systemctl --user status mercury-controller
systemctl --user restart mercury-controller
```

### 1.5 Debug build quick install

To run the controller directly from the CMake build directory without installing the binary system-wide, create a user service that points at the debug build:

```bash
mkdir -p ~/.config/systemd/user
cat > ~/.config/systemd/user/mercury-controller.service << 'EOF'
[Unit]
Description=Mercury controller SHM producer (debug build)
After=network.target

[Service]
Type=simple
ExecStart=/home/gabriel_wang/work/Kuavo/cmake-build-debug/tools/mercury_controller -freq 200 -dur 100000 -joints 12
Restart=on-failure
RestartSec=2
StandardOutput=journal
StandardError=journal

[Install]
WantedBy=default.target
EOF

systemctl --user daemon-reload
systemctl --user enable mercury-controller
systemctl --user start mercury-controller
```

This is the fastest way to start the controller for development and testing.

## 2. Robot–Controller Connection

The Robot does not create the shared memory segment. It waits for the controller service to publish it and then attaches as a consumer.

### 2.1 Shared memory segment

The controller creates a POSIX shared memory object named:

```
/dev/shm/mercury_robot_ipc
```

It publishes:
- `magic` = `0x4D455243` ("MERC")
- `version` = `3`
- `lifecycle_state` = `RUNNING`
- `controller_heartbeat_ns` updated every control cycle

### 2.2 Robot startup attach

In `Robot::robotInit()` the Robot calls `tryAttachSharedMemory()` in a loop:

- Polls every `100 ms`
- Times out after `30 s`
- Exits if no valid SHM appears within the timeout

This means the Robot tolerates the controller service taking up to 30 seconds to become ready. Once attached, `Robot::attachSharedMemory()` starts the IMU, Composer, Logger, and leg threads.

### 2.3 Runtime validation and reconnection

`Robot::robotPeriodic()` validates the SHM every cycle:
- `magic` matches `SHM_MAGIC`
- `version` matches `SHM_VERSION`
- `lifecycle_state` is `RUNNING`
- `controller_heartbeat_ns` is fresh (stale threshold: `100 ms`)

If any check fails, `Robot::detachSharedMemory()`:
- Disables both legs
- Pauses and clears leg SHM pointers
- Stops IMU, Composer, Logger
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
ldd cmake-build-debug/Kuavo | grep -E 'Mercury_Controller|dynacore'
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
sudo tee /etc/systemd/system/mercury-rt-bandwidth.service << 'EOF'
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
sudo systemctl enable --now mercury-rt-bandwidth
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
| 1 | `mercury_controller` 5 ms control thread (FIFO 84) and nothing else |
| 2 | left and right leg (FIFO 90), Composer (FIFO 85) |
| 3 | CAN/SPI IRQ threads (FIFO 89), `can-rx-0/1` (FIFO 88), `ksoftirqd/3` (FIFO 87), IMU reader (FIFO 80) |

The robot side needs no installation: every thread reads its entry from the
`scheduling:` block of `config/config.yaml` and logs one line such as
`[sched] left: fifo/90 cpu=2` at startup. `scheduling.enabled: false` restores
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
sudo install -m 755 cmake-build-debug/tools/mercury_controller /usr/local/bin/
sudo install -m 755 services/mercury-controller /usr/local/bin/
sudo install -m 644 services/mercury-controller.service /etc/systemd/system/

# 2. everything else off CPU 1 (services and ssh sessions)
sudo install -D -m 644 services/system.conf.d/50-kuavo-cpuaffinity.conf /etc/systemd/system.conf.d/50-kuavo-cpuaffinity.conf
sudo install -D -m 644 services/user.slice.d/50-kuavo-cpuaffinity.conf /etc/systemd/system/user.slice.d/50-kuavo-cpuaffinity.conf

# 3. CAN/SPI interrupts and their threads onto CPU 3, network onto CPU 0
sudo install -m 755 services/can-rt-tune /usr/local/bin/
sudo install -m 644 services/can-rt-tune.service /etc/systemd/system/

sudo systemctl daemon-reexec && sudo systemctl daemon-reload
sudo systemctl enable --now can-rt-tune mercury-controller
sudo usermod -aG systemd-journal gabriel     # lets the user read the controller's journal
```

Once the user.slice drop-in is active, nothing started from an ssh session can
be placed on CPU 1 (`taskset -c 1 true` fails with "Invalid argument"). The
controller therefore reaches its core only as the service; a hand-started
`mercury_controller -cpu 1` logs `affinity cpu=1 refused` and runs on CPUs 0,
2 and 3. After rebuilding the controller, reinstall it with step 1 and
`sudo systemctl restart mercury-controller`. The service runs as root and creates
`/dev/shm/mercury_robot_ipc` world-writable, so `Kuavo` can attach as the robot
user; a segment showing `-rw-r--r-- root` comes from a controller built before
that fix and makes `Kuavo` log `SHM ... Permission denied`.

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
ps -eLo tid,comm,psr,rtprio,policy | grep -E 'left|right|can-rx|composer|imu-reader|main|mercury|irq/|spi|ksoftirqd/3'
ps -eLo tid,ppid,comm,psr | awk '$4==1 && $2!=2'   # only mercury_controller (kernel per-CPU threads have ppid 2)
journalctl -u mercury-controller -n 3              # "[sched] control thread: fifo/84 cpu=1" and wake_p99/wake_max
grep -E 'mcp251|spi|genet' /proc/interrupts        # counts grow on CPU 3 and CPU 0 only
```

The controller prints its wake-up latency (p99 bucket and max) every two
seconds, and a histogram at exit when run with a duration. The plan's targets
on the dedicated core are p99 under 50 µs and max under 200 µs.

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

| Service | Motor IDs | Local port | Remote port | Simulated leg |
|---|---|---|---|---|
| `damiao-simulator-left` | `1,2,3,4,5,6` | `8886` | `8887` | Left |
| `damiao-simulator-right` | `7,8,9,10,11,12` | `8888` | `8889` | Right |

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
| `IMU_SIMULATOR_LOCAL` | `8891` | Local UDP port bound by the simulator |
| `IMU_SIMULATOR_REMOTE` | `8890` | Remote UDP port (ImuReader listens here) |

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

`vcan0` and `vcan1` let the whole stack run on `transport: socketcan` without
the HAT: the simulators take `-can vcan0` / `-can vcan1`, `Kuavo` uses the
`can.buses[].interface` names, and `tools/test_socketcan_transport vcan0`
checks the transport alone. The interfaces do not survive a reboot unless the
unit below is installed.

```bash
cd /home/gabriel/work/Kuavo
sudo install -m 644 services/vcan-interfaces.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now vcan-interfaces
ip -br link show type vcan        # vcan0 and vcan1 UNKNOWN (up)
```

`sudo systemctl stop vcan-interfaces` deletes them again. The unit is ordered
before the simulator services and `Kuavo.service`, so a simulator unit that is
switched to `-can` finds its interface at boot.
