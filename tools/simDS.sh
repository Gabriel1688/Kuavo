#!/bin/bash
# Publish one DriverStation packet to the robot over the local MQTT broker.
#
# Usage:
#   tools/simDS.sh [packet]       packet is a file name in tools/ds_packets/
#                                  (default: button_pressed.bin) or a path
#
# The robot receives DriverStation data on MQTT topic test/topic1 (see
# config/config.yaml, mqtt.topics).  Every packet in ds_packets/ carries the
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

if ! command -v mosquitto_pub >/dev/null 2>&1; then
    echo "Error: mosquitto_pub not found (install mosquitto-clients)" >&2
    exit 1
fi
if [ ! -r "$pkt" ]; then
    echo "Error: packet file not readable: $pkt" >&2
    exit 1
fi

mosquitto_pub -h "$host" -t "$topic" -f "$pkt"
echo "published $(basename "$pkt") ($(stat -c %s "$pkt") bytes) to $topic on $host"
