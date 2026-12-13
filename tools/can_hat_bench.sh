grep -E "mcp251|spi" /proc/interrupts || echo "  no mcp251xfd interrupt registered"#!/bin/bash
# HAT bring-up bench (plan sections 7.2 and 7.3): Waveshare 2-CH CAN FD HAT,
# one real Damiao motor on can0 and the real LPMS-IG1 on the IMU interface.
#
# Nothing in here sends a frame to the motor until step 4, which you run by hand.
#
#   ./can_hat_bench.sh check    interfaces, bitrate, driver, IRQ placement
#   ./can_hat_bench.sh listen   passive listen on both buses for 10 s (no transmit)
#   ./can_hat_bench.sh imu      10 s of the real IMU through Kuavo's ImuReader path (python decode)
#   ./can_hat_bench.sh motor    one-motor test with DamiaoMotorTest (asks before enabling motion)
set -u
ROOT=/home/gabriel/work/Kuavo
BUILD=$ROOT/cmake-build-debug
MOTOR_IF=${MOTOR_IF:-can0}
IMU_IF=${IMU_IF:-can0}   # IMU shares can0 with the left leg from phase 5
SECS=${SECS:-10}

check() {
    for ifc in $MOTOR_IF $IMU_IF; do
        echo "=== $ifc"
        ip -details link show "$ifc" 2>/dev/null | grep -E "state|bitrate|can " || echo "  missing: check the dtoverlay lines and the HAT seating"
        ethtool -i "$ifc" 2>/dev/null | grep -E "driver|bus-info"
    done
    echo "=== SPI CAN interrupts (expect the mcp251xfd lines on CPU 3 after can-rt-tune):"
    grep -E "mcp251|spi" /proc/interrupts || echo "  no mcp251x interrupt registered"
    echo "=== rx/tx errors so far:"; ip -s link show "$MOTOR_IF" | tail -4; ip -s link show "$IMU_IF" | tail -4
}

# Passive listener: counts frames per ID per second, decodes IMU frames as float pairs.
listen_py() {
    python3 -I - "$1" "$2" <<'PY'
import socket, struct, sys, time, collections
ifc, secs = sys.argv[1], float(sys.argv[2])
s = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
s.bind((ifc,)); s.settimeout(0.5)
counts = collections.Counter(); first = None; last = None; n = 0; sample = {}
t0 = time.monotonic()
while time.monotonic() - t0 < secs:
    try:
        frame = s.recv(16)
    except socket.timeout:
        continue
    cid, dlc = struct.unpack("=IB3x", frame[:8]); data = frame[8:8+dlc]
    cid &= 0x1FFFFFFF
    counts[cid] += 1; n += 1
    if 0x515 <= cid <= 0x517 and dlc == 8:
        sample[cid] = struct.unpack("<ff", data)
print(f"{ifc}: {n} frames in {secs:.0f} s ({n/secs:.0f} frames/s)")
for cid in sorted(counts):
    print(f"  ID 0x{cid:03X}: {counts[cid]:6d} frames  {counts[cid]/secs:7.1f}/s")
if sample:
    g = sample.get(0x515, (0,0)); h = sample.get(0x516, (0,0)); a = sample.get(0x517, (0,0))
    print(f"  IMU last cycle: gyro=({g[0]:.4f}, {g[1]:.4f}, {h[0]:.4f}) acc=({h[1]:.4f}, {a[0]:.4f}, {a[1]:.4f})")
PY
}

case "${1:-}" in
check)  check ;;
listen) echo "=== passive listen, no transmit"; listen_py "$MOTOR_IF" "$SECS"; listen_py "$IMU_IF" "$SECS" ;;
imu)    echo "=== real IMU on $IMU_IF for $SECS s (expect 750 frames/s, 250/s per ID)"; listen_py "$IMU_IF" "$SECS" ;;
motor)
    echo "=== one real motor on $MOTOR_IF through the full stack (DamiaoMotorTest, stack mode)"
    echo "    config copy with transport socketcan and bus 0 on $MOTOR_IF:"
    mkdir -p "$ROOT/hat-bench/config" "$ROOT/hat-bench/run"
    sed -e 's/^  transport: udp$/  transport: socketcan/' -e "s/^      interface: can0$/      interface: $MOTOR_IF/" \
        "$ROOT/config/config.yaml" > "$ROOT/hat-bench/config/config.yaml"
    grep -n "transport: socketcan\|interface:" "$ROOT/hat-bench/config/config.yaml" | head -3
    read -r -p "    Motor 1 WILL be enabled and commanded (unloaded, on the bench)? type yes: " ok
    [ "$ok" = "yes" ] || { echo "aborted"; exit 1; }
    cd "$ROOT/hat-bench/run" && "$BUILD/tools/DamiaoMotorTest" stack --ids 1 --allow-motion \
        --script "$ROOT/tools/damiao_test_scripts/basic.txt" --config ../config/config.yaml
    ;;
*) sed -n 2,12p "$0" ;;
esac
