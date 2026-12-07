#!/usr/bin/env bash
# 7a-3 hardware day (docs/plans/2026-12-07-7a3-bench-day.md): the one capture for the A2M12 timing bound, on THIS
# machine (the Jetson, through tools/hwday/jetson_7a3.sh). For <seconds> (default 100) at the same time:
#   the patched driver on its SDK topic with patch 0002's receive record (FORKLIFT_SCAN_SOURCE=sdk,
#   FORKLIFT_SDK_RX_LOG_DIR), scan_check --record, and imu_record (the D435i gyro);
# prints the hand cues (still, then four slow turns left and back, then still).
# - The device is station.yaml's lidar_device (the operating service's own link, so the frames' usb fact is the
#   service's -- Codex r1 P2-2); DEV=... overrides. A running forklift-scan.service is stopped for the capture and
#   started again on every exit.
# - The driver is ended with SIGINT and the receive record's closing E line is waited for before the container goes
#   (docker stop alone may kill it before its destructor writes E -- Codex r1 P2-1).
# Exit 3: no capture or no E line; 4: the capture ended but forklift-scan did not start again.
# Results: data/a2m12_check/<name>/ (name given by the caller, default 7a3_<date>_<time>). Nothing drives; the LiDAR
# spins and a person turns the truck by hand.
#   bash tools/hwday/a2m12_7a3.sh [seconds] [name]
source "$(dirname -- "${BASH_SOURCE[0]}")/a2m12_lib.sh"
secs="${1:-100}"
name="${2:-7a3_$(date +%F_%H%M%S)}"
(( secs >= 90 )) || { echo "at least 90 s (the cues take 84 s)" >&2; exit 2; }
[[ "$name" =~ ^7a3_[0-9_-]+$ ]] || { echo "name must be 7a3_<date>_<time>, not '$name'" >&2; exit 2; }
out="data/a2m12_check/$name"
[[ ! -e "$out" ]] || { echo "$out exists already" >&2; exit 2; }
"$A_PY" -c 'import pyrealsense2' 2>/dev/null || { echo "pyrealsense2 missing in $A_PY: no gyro, no capture" >&2; exit 3; }
station="$HOME/.config/forklift-station/station.yaml"
if [[ -z "${DEV:-}" && -r "$station" ]]; then
  DEV="$("$A_PY" -c 'import sys, yaml; print(yaml.safe_load(open(sys.argv[1]))["lidar_device"])' "$station")"
fi
a_device
mkdir -p "$out"
echo "device: $DEV -> $(readlink -f "$DEV")" | tee "$out/device.txt"
# the operating scan service hands the device over and gets it back on every exit
restart=0 restore_failed=0
if systemctl --user is-active --quiet forklift-scan 2>/dev/null; then
  # a service that does not stop still holds the device: no capture (Codex r2 P2-3)
  systemctl --user stop forklift-scan || { echo "FAIL  forklift-scan did not stop: no capture" >&2; exit 3; }
  restart=1
  echo "forklift-scan stopped for the capture (started again at the end)"
fi
b_cleanup() {
  a_cleanup
  if (( restart )); then
    restart=0
    if systemctl --user start forklift-scan && systemctl --user is-active --quiet forklift-scan; then
      echo "forklift-scan started again: active"
    else
      echo "FAIL  forklift-scan did not start again: systemctl --user start forklift-scan" >&2
      restore_failed=1
    fi
  fi
}
trap 'b_cleanup; (( restore_failed == 0 )) || exit 4' EXIT
trap 'b_cleanup; exit 130' INT TERM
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
# end the node itself (its destructor closes the receive record with E), then the container
docker exec "$A_NAME" bash -c \
  'for p in /proc/[0-9]*; do [ "$(cat $p/comm 2>/dev/null)" = sllidar_node ] && kill -INT ${p#/proc/}; done' || true
log="$(find "$out" -maxdepth 1 -name 'sdk_rx_*.log' | head -1)"
for _ in $(seq 1 40); do
  [[ -n "$log" ]] && tail -1 "$log" | grep -q '^E ' && break
  sleep 0.5
  log="$(find "$out" -maxdepth 1 -name 'sdk_rx_*.log' | head -1)"
done
if [[ -z "$log" ]]; then echo "no receive record in $out" >&2; rc=3
elif ! tail -1 "$log" | grep -q '^E '; then echo "the receive record has no closing E line ($log)" >&2; rc=3
else echo "receive record closed: $(tail -1 "$log")"; fi
tail -3 "$out/scan_check.out" "$out/imu.out" || true
echo "capture: $out (exit $rc)"
exit "$rc"
