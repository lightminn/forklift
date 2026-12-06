#!/usr/bin/env bash
# 2026-12-07 (scan mode plan 2-5, Codex implementation r1 P2-4): before the 7a-3 bench, after forklift-scan.service is
# installed on the Jetson -- syncs this tree (its lidar.yaml) and reads the mode from the service's own new start.
#   bash tools/hwday/jetson_scan_mode.sh
# The verdict lines come back here; the exit is the Jetson script's (0 verdict, 3 no service or start, 4 no verdict).
source "$(dirname -- "${BASH_SOURCE[0]}")/jetson_lib.sh"
jsync
rc=0
jssh "cd ~/forklift && bash tools/hwday/scan_service_mode.sh" 2>&1 | tee "$HW_OUT/scan_service_mode.txt" || rc=$?
exit "$rc"
