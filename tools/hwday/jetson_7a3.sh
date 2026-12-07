#!/usr/bin/env bash
# 7a-3 hardware day (docs/plans/2026-12-07-7a3-bench-day.md), from the laptop: sync the repo to the Jetson, run the
# capture there (tools/hwday/a2m12_7a3.sh, its hand cues shown here), copy it back and run the laptop's analysis:
# lidar_timing_bench.py rx, shift and propose (with the basis document's draft). Writes nothing into lidar.yaml --
# that is `lidar_timing_bench.py write` after the lead's decision.
#   HW_DAY=<date> bash tools/hwday/jetson_7a3.sh [seconds, default 100]
source "$(dirname -- "${BASH_SOURCE[0]}")/jetson_lib.sh"
secs="${1:-100}"
PY="${FORKLIFT_PY:-python3}"
[[ -x /home/light/anaconda3/bin/python ]] && PY=/home/light/anaconda3/bin/python
jsync
rc=0
jssh "cd ~/forklift && bash tools/hwday/a2m12_7a3.sh $secs" 2>&1 | tee "$HW_OUT/7a3_capture.txt" || rc=$?
d="$(jssh 'cat ~/forklift/data/a2m12_check/7a3_latest.txt')"
[[ "$d" =~ ^data/a2m12_check/7a3_[0-9_-]+$ ]] || { echo "no capture folder named on the Jetson ($d)" >&2; exit 3; }
jssh "cd ~/forklift && tar -cf - $d" | tar -xf - -C "$HW_REPO"
(( rc == 0 )) || echo "WARNING: the capture exited $rc; analysing what came back"
cd "$HW_REPO"
export PYTHONPATH="$HW_REPO/src"
lt="$(cat "$d/latency_timer.txt" 2>/dev/null || echo absent)"
lt_arg=()
[[ "$lt" =~ ^[0-9]+$ ]] && lt_arg=(--latency-timer-ms "$lt")
rx_log="$(find "$d" -maxdepth 1 -name 'sdk_rx_*.log' | head -1)"
"$PY" tools/lidar_timing_bench.py rx "$rx_log" --out "$d/rx.json" > /dev/null || true
"$PY" tools/lidar_timing_bench.py shift --scans "$d/scans.scan.jsonl" --imu "$d/imu.jsonl" --out "$d/shift.json" \
  > /dev/null || true
prc=0
"$PY" tools/lidar_timing_bench.py propose --rx "$d/rx.json" --shift "$d/shift.json" "${lt_arg[@]}" \
  --doc-out "$d/basis_draft.md" --out "$d/propose.json" > /dev/null || prc=$?
"$PY" - "$d" <<'EOF'
import json, sys
d = sys.argv[1]
for name in ("rx", "shift", "propose"):
    try:
        o = json.load(open(f"{d}/{name}.json"))
    except (OSError, ValueError) as exc:
        print(f"{name}: no result ({exc})")
        continue
    keys = {"rx": ("jitter_ms", "unit_period_ms", "units_fitted", "queue_full_lines", "end"),
            "shift": ("tau_ms", "tau_3sigma_ms", "rms_deg", "gain", "still_s", "turn_pos_s", "turn_neg_s",
                      "wall_share"),
            "propose": ("bound_ms", "budget_ms", "terms")}[name]
    print(f"{name}: {o.get('verdict')} {o.get('why') or ''}")
    print("   " + ", ".join(f"{k}={o.get(k)}" for k in keys))
try:
    print("next:", json.load(open(f"{d}/propose.json")).get("next", "-"))
except (OSError, ValueError):
    print("next: -")
EOF
echo "capture and analysis: $d (basis draft $d/basis_draft.md)"
exit "$prc"
