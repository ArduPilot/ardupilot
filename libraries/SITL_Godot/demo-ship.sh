#!/bin/bash
# Copyright (C) 2026 David Buzz
# SPDX-License-Identifier: GPL-3.0-or-later
# Part of ArduPilot and released under its licence: see COPYING.txt.

# A quadplane lands on a ship's stern deck, in a swell, in one maximised Godot window.
# usage: demo-ship.sh [autotest.py options]
set -u
cd "$(dirname "${BASH_SOURCE[0]}")/../.."

SPEEDUP=${SPEEDUP:-10}
BUILD_JOBS=${BUILD_JOBS:-6}
SCREEN=${SCREEN:-0} # monitor, as xrandr --listmonitors numbers them
RECORD=${RECORD-$HOME/Videos/godot-ship-$(date +%Y%m%d-%H%M%S).mp4} # RECORD= for none

./modules/waf/waf-light plane -j"$BUILD_JOBS" || exit 1 # incremental, never cleans

REAL_GODOT=$(command -v "${GODOT:-godot}") || { echo "Godot not found: put it on the PATH or set GODOT"; exit 1; }
WRAP=$(mktemp -d)
printf '#!/bin/sh\nexec "%s" --maximized --screen %s "$@"\n' "$REAL_GODOT" "$SCREEN" > "$WRAP/godot-maximized"
chmod +x "$WRAP/godot-maximized"
export GODOT="$WRAP/godot-maximized"

REC_PID=
if [ -n "$RECORD" ]; then
    GEOM=$(xrandr --listmonitors | awk -v n="$SCREEN:" '$1 == n {print $3}') # e.g. 2560/336x1600/210+230+1440
    W=${GEOM%%/*}; H=${GEOM#*x}; H=${H%%/*}; X=${GEOM#*+}; X=${X%%+*}; Y=${GEOM##*+}
    VENC=(-c:v libx264 -preset veryfast -crf 20)
    ffmpeg -hide_banner -encoders 2>/dev/null | grep -q h264_nvenc && VENC=(-c:v h264_nvenc -preset p5 -b:v 12M)
    ffmpeg -hide_banner -loglevel error -f x11grab -framerate 30 -video_size "${W}x${H}" -i "${DISPLAY:-:0}+$X,$Y" \
        "${VENC[@]}" -pix_fmt yuv420p -movflags +frag_keyframe+empty_moov "$RECORD" < /dev/null &
    REC_PID=$!
    echo "recording monitor $SCREEN (${W}x${H}) to $RECORD"
fi
trap '[ -n "$REC_PID" ] && kill -INT "$REC_PID" 2>/dev/null; wait; rm -rf "$WRAP"' EXIT # ffmpeg closes the file cleanly

Tools/autotest/autotest.py --godot --speedup="$SPEEDUP" "$@" test.QuadPlane.ShipDeckLanding
