#!/usr/bin/env bash
# 2026-12-07 (docs/plans/2026-12-07-scan-standard-mode-c14-key.md 2-5, Codex implementation r1 P2-4): the scan mode
# the Jetson's installed forklift-scan.service runs -- the stream the bench, survey and operating run read. Runs on
# the Jetson (tools/hwday/jetson_scan_mode.sh calls it from the laptop): restarts the service so it rereads lidar.yaml,
# waits for its new run, then reads that run's scan_sdk.sock for 10 s with scan_check --mode-check. A fresh temporary
# driver (a2m12_mode.sh) does not show this: a service started before the switch keeps the old mode until restarted.
# Exit 0 with the verdict lines, 3 when the service is not installed or no new run came up, 4 when the check failed.
set -euo pipefail
cd "$(dirname -- "${BASH_SOURCE[0]}")/../.."
PY="${SCAN_PY:-$HOME/forklift/.venv/bin/python}"  # the service's Python (PyYAML), deploy/jetson/scan_service_run.sh
systemctl --user cat forklift-scan >/dev/null 2>&1 \
  || { echo "forklift-scan.service is not installed (deploy/jetson/README.md): install it, then run this again" >&2; exit 3; }
scan_dir="$("$PY" tools/scan_service.py --print-scan-dir)"
status="$scan_dir/service_status.json"
run_of() { "$PY" -c 'import json,sys
try: d = json.load(open(sys.argv[1]))
except Exception: d = {}
print(d.get("run_id") or "", d.get("state") or "")' "$status"; }
read -r old _ <<< "$(run_of)" || true
out="data/a2m12_check/2026-11-17_jetson/service_mode_$(date +%H%M%S)"
mkdir -p "$out"
"$PY" -c 'import hashlib,sys; print(hashlib.sha256(open(sys.argv[1],"rb").read()).hexdigest(), sys.argv[1])' \
  config/real/lidar.yaml | tee "$out/lidar_sha256.txt"
systemctl --user restart forklift-scan
run="" state=""
for _ in $(seq 1 60); do
  read -r run state <<< "$(run_of)" || true
  [[ -n "$run" && "$run" != "$old" && "$state" == running ]] && break
  sleep 1
done
if [[ -z "$run" || "$run" == "$old" || "$state" != running ]]; then
  echo "no new running service start in 60 s (state ${state:-none}); journalctl --user -u forklift-scan -n 30" >&2
  exit 3
fi
echo "service run $run"
rc=0
"$PY" tools/scan_check.py --socket "$scan_dir/scan_sdk.sock" --seconds 10 --out "$out/summary.json" --mode-check \
  > "$out/scan_check.out" 2> "$out/mode.txt" || rc=$?
if (( rc != 0 )); then
  echo "WARNING: the mode check did not run (scan_check exit $rc): no verdict -- see $out/mode.txt" >&2
  tail -5 "$out/mode.txt" >&2
  exit 4
fi
cat "$out/mode.txt"
seen_run="$("$PY" -c 'import json,sys; print(json.load(open(sys.argv[1]))["mode_check"]["seen"].get("run") or "")' \
  "$out/summary.json")"
if [[ "$seen_run" != "$run" ]]; then
  echo "WARNING: the scans came from run ${seen_run:-none}, not the service's new run $run -- run this again" >&2
  exit 4
fi
