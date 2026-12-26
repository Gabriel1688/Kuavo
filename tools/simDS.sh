#!/bin/bash
# Publish one DriverStation packet to the robot over the local MQTT broker.
#
# Usage:
#   tools/simDS.sh [packet]       packet is a file name in tools/ds_packets/
#                                  (default: button_pressed.bin) or a path
#
# The robot receives DriverStation data on MQTT topic test/topic1 (see
# config/config.yaml, mqtt.topics).  Uses mosquitto_pub when installed, else a
# stdlib Python publisher (SIMDS_PORT selects the broker port, default 1883).  Every packet in ds_packets/ carries the
# enabled-teleop control word, so publishing one puts the Robot into teleop
# and Robot::teleopInit enables both legs.  The packets are written by
# tools/PackageGenerator (Test 5 writes button_pressed.bin and
# button_released.bin); regenerate and compare with cmp if the encoder changes.
set -e

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
pkt="${1:-button_pressed.bin}"
case "$pkt" in
    */*) ;;                             # path given
    *)   pkt="$here/ds_packets/$pkt" ;;
esac
topic="${SIMDS_TOPIC:-test/topic1}"
host="${SIMDS_HOST:-127.0.0.1}"

if [ ! -r "$pkt" ]; then
    echo "Error: packet file not readable: $pkt" >&2
    exit 1
fi

if command -v mosquitto_pub >/dev/null 2>&1; then
    mosquitto_pub -h "$host" -p "${SIMDS_PORT:-1883}" -t "$topic" -f "$pkt"
else
    # No mosquitto-clients (robot VM, section 7.3): one QoS 0 PUBLISH over plain TCP, stdlib only.
    python3 - "$topic" "$pkt" "$host" "${SIMDS_PORT:-1883}" <<'PY'
import socket, sys
topic, path, host, port = sys.argv[1], sys.argv[2], sys.argv[3], int(sys.argv[4])
payload = open(path, 'rb').read()
def varint(n):
    out = bytearray()
    while True:
        b = n % 128; n //= 128
        if n: b |= 0x80
        out.append(b)
        if not n: return bytes(out)
cid = b'simds'
connect = b'\x00\x04MQTT\x04\x02\x00\x3c' + len(cid).to_bytes(2, 'big') + cid
s = socket.create_connection((host, port)); s.sendall(b'\x10' + varint(len(connect)) + connect); s.recv(4)
t = topic.encode()
s.sendall(b'\x30' + varint(2 + len(t) + len(payload)) + len(t).to_bytes(2, 'big') + t + payload)
s.sendall(b'\xe0\x00'); s.close()
PY
fi
echo "published $(basename "$pkt") ($(stat -c %s "$pkt") bytes) to $topic on $host"
