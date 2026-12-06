#!/usr/bin/env bash
# 2026-12-07 (docs/plans/2026-12-07-scan-standard-mode-c14-key.md 2-5, Codex implementation r1 P2-4 / r2 P2-2): the
# scan mode the Jetson's installed forklift-scan.service runs -- the stream the bench, survey and operating run read.
# Runs on the Jetson (tools/hwday/jetson_scan_mode.sh calls it from the laptop): restarts the service so it rereads
# lidar.yaml, waits for its new run, reads that run's scan_sdk.sock for 10 s with scan_check --mode-check, and prints
# the verdict only when the same run is still the service's afterwards, from this checkout. The lidar.yaml hash
# recorded is the one the service read at that start (service_status.json), not this tree's.
# A fresh temporary driver (a2m12_mode.sh) does not show this: a service started before the switch keeps the old mode.
# Exit 0 with the verdict lines, 3 when the service is not installed / systemd does not answer / no new run came up,
# 4 when there is no verdict to trust (the check failed, another run's scans, the run ended, another checkout).
set -euo pipefail
cd "$(dirname -- "${BASH_SOURCE[0]}")/../.."
PY="${SCAN_PY:-$HOME/forklift/.venv/bin/python}"  # the service's Python (PyYAML), deploy/jetson/scan_service_run.sh
if ! load="$(systemctl --user show -p LoadState --value forklift-scan 2>&1)"; then
  echo "systemctl --user did not answer (no user bus over this ssh? loginctl enable-linger): $load" >&2; exit 3
fi
if [[ "$load" != loaded ]]; then
  echo "forklift-scan.service is not installed (LoadState $load; deploy/jetson/README.md): install it, then run this again" >&2
  exit 3
fi
scan_dir="$("$PY" tools/scan_service.py --print-scan-dir)"
status="$scan_dir/service_status.json"
# one line: run state repo lidar_sha256 ('-' for an absent field; exit 2 when the file exists but does not parse)
status_of() { "$PY" -c 'import json,sys,os
p = sys.argv[1]
if not os.path.exists(p): print("- - - -"); sys.exit(0)
try: d = json.load(open(p))
except Exception: sys.exit(2)
print(*[(d.get(k) or "-") for k in ("run_id", "state", "repo", "lidar_sha256")])' "$status"; }
if ! line="$(status_of)"; then echo "cannot read $status" >&2; exit 4; fi
read -r old _ _ _ <<< "$line"
out="data/a2m12_check/2026-11-17_jetson/service_mode_$(date +%H%M%S)"
mkdir -p "$out"
systemctl --user restart forklift-scan
run=- state=- repo=- sha=-
for _ in $(seq 1 60); do
  if line="$(status_of)"; then
    read -r run state repo sha <<< "$line"
    [[ "$run" != - && "$run" != "$old" && "$state" == running ]] && break
  fi
  sleep 1
done
if [[ "$run" == - || "$run" == "$old" || "$state" != running ]]; then
  echo "no new running service start in 60 s (state $state); journalctl --user -u forklift-scan -n 30" >&2
  exit 3
fi
echo "service run $run, repo $repo, lidar.yaml $sha" | tee "$out/service_run.txt"
echo "$sha $repo/config/real/lidar.yaml" > "$out/lidar_sha256.txt"
here="$(pwd -P)"
if [[ "$repo" != "$here" ]]; then
  echo "WARNING: the service runs from $repo, not this synced tree $here (SCAN_REPO in ~/.config/forklift-station/env)" >&2
  exit 4
fi
rc=0
"$PY" tools/scan_check.py --socket "$scan_dir/scan_sdk.sock" --seconds 10 --out "$out/summary.json" --mode-check \
  > "$out/scan_check.out" 2> "$out/mode.txt" || rc=$?
if (( rc != 0 )); then
  echo "WARNING: the mode check did not run (scan_check exit $rc): no verdict -- see $out/mode.txt" >&2
  tail -5 "$out/mode.txt" >&2
  exit 4
fi
seen_run="$("$PY" -c 'import json,sys; print(json.load(open(sys.argv[1]))["mode_check"]["seen"].get("run") or "-")' \
  "$out/summary.json")"
end_run=- end_state=-
if line="$(status_of)"; then read -r end_run end_state _ _ <<< "$line"; fi
if [[ "$seen_run" != "$run" || "$end_run" != "$run" || "$end_state" != running ]]; then
  echo "WARNING: no verdict -- scans from run $seen_run, the service's run $run at the start and $end_run ($end_state)" \
       "at the end: run this again" >&2
  exit 4
fi
cat "$out/mode.txt"
