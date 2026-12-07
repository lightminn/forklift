#!/usr/bin/env bash
# Hardware day row 12a (docs/plans/2026-12-07-teleop-video-mode.md design 8): the D435i colour delay bound.
#   JETSON_USER=zetin JETSON_HOST=zetin@forklift-jetson.local HW_DAY=<date> bash tools/hwday/jetson_colour_delay.sh
# The D435i on the Jetson with the operating config/real files (camera_owner.yaml unchanged), a screen on the
# Jetson's display ($JETSON_DISPLAY, default :0) that the camera sees whole, the truck standing. About 3.5 minutes.
# Needs pyrealsense2 and tkinter in the Jetson's venv; without either it stops (installing is the user's call).
source "$(dirname -- "${BASH_SOURCE[0]}")/jetson_lib.sh"
jsync
jssh 'cd ~/forklift && .venv/bin/python -c "import pyrealsense2, tkinter" 2>/dev/null' \
  || { echo "pyrealsense2 or tkinter missing in the Jetson venv: not measured"; exit 3; }
day="${HW_DAY:-$(date +%F)}"
set +e
jssh "cd ~/forklift && DISPLAY=${JETSON_DISPLAY:-:0} PYTHONPATH=src:tools .venv/bin/python tools/hwday/colour_delay.py --out data/hwday/$day/colour_delay.json" 2>&1 | tee "$HW_OUT/colour_delay.txt"
rc=${PIPESTATUS[0]}
set -e
jssh "cat ~/forklift/data/hwday/$day/colour_delay.json" > "$HW_OUT/colour_delay.json" || true
echo "exit $rc (0 = max <= 0.25 s; 1 = measured but over; else not measured) -> $HW_OUT/colour_delay.json"
exit "$rc"
