#!/usr/bin/env bash
# Run an ArduPilot vehicle built for the desktop-io board on this PC with the
# peripherals of a USB I/O bridge (DLN2). Not for flight.
#
#   ./waf configure --board desktop-io && ./waf copter
#   Tools/scripts/desktop-io/run.sh [-s SERIAL] [-v copter|plane|rover|sub] [-- extra args]
#
# Picks the bridge by USB serial (default: the only one present), maps the
# logical SPI/I2C buses to its /dev/dln2 links, uses its uart0 as GPS
# (SERIAL3) and sends MAVLink to UDP 127.0.0.1:14550 (QGC/MAVProxy).
# State (eeprom, logs) goes to ./desktop-io-state.
set -euo pipefail

ROOT=$(cd "$(dirname "$0")/../../.." && pwd)
VEHICLE=copter
SERIAL=
GCS=udp:127.0.0.1:14550
STATE=$PWD/desktop-io-state

usage() { sed -n '2,13p' "$0"; exit "${1:-0}"; }

while [ $# -gt 0 ]; do
    case "$1" in
        -s) SERIAL=$2; shift 2 ;;
        -v) VEHICLE=$2; shift 2 ;;
        -g) GCS=$2; shift 2 ;;
        -d) STATE=$2; shift 2 ;;
        -h) usage ;;
        --) shift; break ;;
        *) usage 1 ;;
    esac
done

case "$VEHICLE" in
    copter) BIN=arducopter ;;
    plane) BIN=arduplane ;;
    rover) BIN=ardurover ;;
    sub) BIN=ardusub ;;
    *) echo "unknown vehicle $VEHICLE" >&2; exit 1 ;;
esac
EXE=$ROOT/build/desktop-io/bin/$BIN
[ -x "$EXE" ] || { echo "$EXE missing: ./waf configure --board desktop-io && ./waf $VEHICLE" >&2; exit 1; }

if [ -z "$SERIAL" ]; then
    mapfile -t serials < <(ls /dev/dln2/ 2>/dev/null | sed -n 's/^\(spidev\|i2c\|uart0\)-//p' | sort -u)
    case ${#serials[@]} in
        0) echo "no USB bridge under /dev/dln2" >&2; exit 1 ;;
        1) SERIAL=${serials[0]} ;;
        *) echo "several bridges, pick one with -s: ${serials[*]}" >&2; exit 1 ;;
    esac
fi

args=(--bus-path "spi0.0=/dev/dln2/spidev-$SERIAL,i2c0=/dev/dln2/i2c-$SERIAL"
      --serial0 "$GCS")
[ -e "/dev/dln2/uart0-$SERIAL" ] && args+=(--serial3 "/dev/dln2/uart0-$SERIAL")

mkdir -p "$STATE/logs" "$STATE/terrain"
echo "bridge $SERIAL, state in $STATE"
exec "$EXE" "${args[@]}" -s "$STATE" -l "$STATE/logs" -t "$STATE/terrain" "$@"
