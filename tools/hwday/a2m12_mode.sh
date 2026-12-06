#!/usr/bin/env bash
# 2026-12-07 (docs/plans/2026-12-07-scan-standard-mode-c14-key.md 2-5, lead decision 1): which answer the A2M12 gives
# in the mode config/real/lidar.yaml scan_mode names. Run it once, right after the first A2M12 run (hw-day step 2):
#   bash tools/hwday/a2m12_mode.sh [label, default laptop]
# 10 s of the patched node's sdk source; scan_check --mode-check reads its scan_sdk_info (ans_type, sample period,
# ranges) against lidar.yaml. On an Ultra answer (0x84: no-return clearing stays off) it prints the one line that
# switches to Standard -- run that line, then this script again (it should say "scan mode ok", ranges nr1). A warning
# and a hint only: the exit is 0 whatever the verdict says, 3 when no scan came, 4 when the check itself failed (no
# verdict). The judged runs (a2m12_run / probe / permit) keep the raw source. This is a temporary driver: the
# installed scan service's own mode is read by jetson_scan_mode.sh before the bench (Codex implementation r1 P2-4).
source "$(dirname -- "${BASH_SOURCE[0]}")/a2m12_lib.sh"
label="${1:-laptop}"
a_device
out=$(a_rundir "$label" mode)
export FORKLIFT_SCAN_SOURCE=sdk
# the lidar.yaml this check ran with (its sha256: the file the next bench, survey and approvals bind)
"$A_PY" -c 'import hashlib,sys; print(hashlib.sha256(open(sys.argv[1],"rb").read()).hexdigest(), sys.argv[1])' \
  config/real/lidar.yaml | tee "$out/lidar_sha256.txt"
a_start_driver "$out/driver.log"
rc=0
"$A_PY" tools/scan_check.py --socket "$A_SOCK_DIR/scan.sock" --seconds 10 --out "$out/summary.json" --mode-check \
  > "$out/scan_check.out" 2> "$out/mode.txt" || rc=$?
if (( rc != 0 )); then
  echo "WARNING: the mode check did not run (scan_check exit $rc): no verdict -- see $out/mode.txt" >&2
  tail -5 "$out/mode.txt" >&2
  exit 4
fi
cat "$out/mode.txt"
n=$("$A_PY" -c 'import json,sys; print(json.load(open(sys.argv[1])).get("scans", 0))' "$out/summary.json" 2>/dev/null \
  || echo 0)
if (( n == 0 )); then echo "no scan in 10 s (driver log below)" >&2; tail -8 "$out/driver.log" >&2; exit 3; fi
