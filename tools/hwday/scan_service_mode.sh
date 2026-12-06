#!/usr/bin/env bash
# 2026-12-07 (docs/plans/2026-12-07-scan-standard-mode-c14-key.md 2-5, Codex implementation r1 P2-4 / r2 P2-2 /
# r3): the scan mode the Jetson's installed forklift-scan.service runs -- the stream the bench, survey and operating
# run read. Runs on the Jetson (tools/hwday/jetson_scan_mode.sh calls it from the laptop): restarts the service so it
# rereads lidar.yaml, waits for its new run, reads that run's scan_sdk.sock for 10 s with scan_check --mode-check, and
# prints the verdict only when
#   - the service runs from this checkout,
#   - the scans came from that run and the service wrote a fresh "running" row for it after the window,
#   - the lidar.yaml bytes the launcher took the mode from (_scan_launch.json, one read) are the bytes the check judged.
# The hash recorded is that one. A fresh temporary driver (a2m12_mode.sh) does not show this: a service started
# before the switch keeps the old mode until restarted.
# Exit 0 with the verdict lines, 3 when the service is not installed / systemd does not answer / no new run came up,
# 4 when there is no verdict to trust.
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
# status_of: "<run> <state> <same_repo yes|no|-> <mono>" ('-' when absent; exit 2 when the file does not parse). The
# checkout is compared here, in Python, so a path with spaces is never split (r3 P3).
status_of() { "$PY" -c 'import json,os,sys
p = sys.argv[1]
if not os.path.exists(p): print("- - - -"); sys.exit(0)
try: d = json.load(open(p))
except Exception: sys.exit(2)
repo = d.get("repo")
same = "-" if not repo else ("yes" if os.path.realpath(repo) == os.path.realpath(os.getcwd()) else "no")
print(d.get("run_id") or "-", d.get("state") or "-", same, d.get("mono") if d.get("mono") is not None else "-")' "$status"; }
if ! line="$(status_of)"; then echo "cannot read $status" >&2; exit 4; fi
read -r old _ _ _ <<< "$line"
out="data/a2m12_check/2026-11-17_jetson/service_mode_$(date +%H%M%S)"
mkdir -p "$out"
systemctl --user restart forklift-scan
run=- state=- same=-
for _ in $(seq 1 60); do
  if line="$(status_of)"; then
    read -r run state same _ <<< "$line"
    [[ "$run" != - && "$run" != "$old" && "$state" == running ]] && break
  fi
  sleep 1
done
if [[ "$run" == - || "$run" == "$old" || "$state" != running ]]; then
  echo "no new running service start in 60 s (state $state); journalctl --user -u forklift-scan -n 30" >&2
  exit 3
fi
echo "service run $run" | tee "$out/service_run.txt"
if [[ "$same" != yes ]]; then
  echo "WARNING: the service does not run from this synced tree $(pwd -P) (SCAN_REPO in ~/.config/forklift-station/env)" >&2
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
# after the window: the scans' run, a "running" row of that run written after now (a run that ended writes
# "stopping" first -- r3 P2-2), and the launcher's lidar.yaml hash equal to the one judged (r3 P2-1)
if ! "$PY" - "$status" "$scan_dir/_scan_launch.json" "$out/summary.json" "$run" "$out/lidar_sha256.txt" <<'EOF'
import json, re, sys, time
status, launch, summary, run, sha_out = sys.argv[1:6]
since = time.monotonic()
check = json.load(open(summary))["mode_check"]
seen = check["seen"].get("run")
if seen != run:
    sys.exit(f"WARNING: no verdict -- the scans came from run {seen}, the service's is {run}: run this again")
fresh = None
for _ in range(60):  # the service writes a row every poll (0.5 s)
    try:
        d = json.load(open(status))
    except (OSError, ValueError):
        d = {}
    if d.get("run_id") == run and isinstance(d.get("mono"), (int, float)) and d["mono"] > since:
        fresh = d
        break
    time.sleep(0.05)
if fresh is None or fresh.get("state") != "running":
    sys.exit(f"WARNING: no verdict -- run {run} wrote no running row after the window "
             f"(last: {(fresh or d).get('state')}): run this again")
try:
    started = json.load(open(launch))
except (OSError, ValueError):
    sys.exit("WARNING: no verdict -- no _scan_launch.json of the launcher (tools/ros2_dev.sh in the service's checkout is older?)")
sha = started.get("lidar_sha256")
if started.get("run_id") != run or not (isinstance(sha, str) and re.fullmatch(r"[0-9a-f]{64}", sha)):
    sys.exit(f"WARNING: no verdict -- _scan_launch.json is of run {started.get('run_id')}, not {run}")
if sha != check.get("lidar_sha256"):
    sys.exit(f"WARNING: no verdict -- the launcher took its mode from lidar.yaml {sha[:12]}, the check judged "
             f"{str(check.get('lidar_sha256'))[:12]}: lidar.yaml changed in between, run this again")
open(sha_out, "w").write(f"{sha} lidar.yaml (run {run}, mode {started.get('scan_mode')})\n")
EOF
then
  exit 4
fi
cat "$out/lidar_sha256.txt"
cat "$out/mode.txt"
