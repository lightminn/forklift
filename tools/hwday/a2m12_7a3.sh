#!/usr/bin/env bash
# 7a-3 hardware day (docs/plans/2026-12-07-7a3-bench-day.md): the one capture for the A2M12 timing bound, on THIS
# machine (the Jetson, through tools/hwday/jetson_7a3.sh). For <seconds> (default 100) at the same time:
#   the patched driver on its SDK topic with patch 0002's receive record (FORKLIFT_SCAN_SOURCE=sdk,
#   FORKLIFT_SDK_RX_LOG_DIR), scan_check --record, and imu_record (the D435i gyro);
# prints the hand cues (still, then four slow turns left and back, then still). The driver is stopped before the end
# so the receive record gets its closing E line. Results: data/a2m12_check/7a3_<date>_<time>/ (named in
# data/a2m12_check/7a3_latest.txt). Nothing drives; the LiDAR spins and a person turns the truck by hand.
#   bash tools/hwday/a2m12_7a3.sh [seconds]
source "$(dirname -- "${BASH_SOURCE[0]}")/a2m12_lib.sh"
secs="${1:-100}"
(( secs >= 90 )) || { echo "at least 90 s (the cues take 84 s)" >&2; exit 2; }
"$A_PY" -c 'import pyrealsense2' 2>/dev/null || { echo "pyrealsense2 missing in $A_PY: no gyro, no capture" >&2; exit 3; }
a_device
out="data/a2m12_check/7a3_$(date +%F_%H%M%S)"
mkdir -p "$out"
echo "$out" > data/a2m12_check/7a3_latest.txt
# the USB serial's latency_timer (FTDI has one; the A2M12's CP210x has none -> "absent")
lt="/sys/bus/usb-serial/devices/$(basename -- "$(readlink -f "$DEV")")/latency_timer"
if [[ -r "$lt" ]]; then cat "$lt" > "$out/latency_timer.txt"; else echo absent > "$out/latency_timer.txt"; fi
export FORKLIFT_SCAN_SOURCE=sdk FORKLIFT_SDK_RX_LOG_DIR="$A_REPO/$out"
a_start_driver "$out/driver.log"
a_first_scans "$out"
"$A_PY" tools/imu_record.py --out "$out/imu.jsonl" --seconds "$secs" > "$out/imu.out" 2>&1 &
imu=$!
"$A_PY" tools/scan_check.py --socket "$A_SOCK_DIR/scan.sock" --seconds "$secs" --record "$out/scans.scan.jsonl" \
  --out "$out/scan_summary.json" --launch-record "$A_SOCK_DIR/_scan_launch.json" > "$out/scan_check.out" 2>&1 &
scan=$!
t0=$SECONDS
cue() { while (( SECONDS - t0 < $1 )); do sleep 0.2; done; echo "[$(( SECONDS - t0 )) s] $2"; }
cue 0 "STILL (20 s)"
for c in 0 1 2 3; do
  b=$(( 20 + 16 * c ))
  cue "$b" "turn LEFT slowly, about 30 deg (3 s)"
  cue $(( b + 3 )) "STOP (5 s)"
  cue $(( b + 8 )) "turn RIGHT back (3 s)"
  cue $(( b + 11 )) "STOP (5 s)"
done
cue 84 "STILL to the end ($(( secs - 84 )) s)"
rc=0
wait "$scan" || rc=$?
wait "$imu" || rc=$?
docker stop -t 5 "$A_NAME" > /dev/null 2>&1 || true
wait "$A_CLIENT" 2>/dev/null || true
A_CLIENT=""
ls "$out"/sdk_rx_*.log > /dev/null 2>&1 || { echo "no receive record in $out" >&2; rc=3; }
tail -3 "$out/scan_check.out" "$out/imu.out" || true
echo "capture: $out (exit $rc)"
exit "$rc"
