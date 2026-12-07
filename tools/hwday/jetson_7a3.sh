#!/usr/bin/env bash
# 7a-3 hardware day (docs/plans/2026-12-07-7a3-bench-day.md), from the laptop: sync the repo to the Jetson, run the
# capture there (tools/hwday/a2m12_7a3.sh, its hand cues shown here), copy it back and run the laptop's analysis:
# lidar_timing_bench.py rx, shift and propose (with the basis document's draft). Writes nothing into lidar.yaml --
# that is `lidar_timing_bench.py write` after the lead's decision.
#   HW_DAY=<date> bash tools/hwday/jetson_7a3.sh [seconds, default 100]
# IMU_FIXED_MS: the gyro's own delay in the bound -- the lead's assumption, 5 ms (lead 2026-12-07, until the IMU's
# delay bound, config/real/imu.yaml delay_bound_s, is measured). A failed capture stops here: the folder is this
# call's own, never an older capture's (Codex r1 P2-3).
source "$(dirname -- "${BASH_SOURCE[0]}")/jetson_lib.sh"
secs="${1:-100}"
imu_ms="${IMU_FIXED_MS:-5}"
PY="${FORKLIFT_PY:-python3}"
[[ -x /home/light/anaconda3/bin/python ]] && PY=/home/light/anaconda3/bin/python
name="7a3_$(date +%F_%H%M%S)"
d="data/a2m12_check/$name"
jsync
rc=0
jssh "cd ~/forklift && bash tools/hwday/a2m12_7a3.sh $secs $name" 2>&1 | tee "$HW_OUT/${name}_capture.txt" || rc=$?
mkdir -p "$HW_REPO/data/a2m12_check"
crc=0
jssh "cd ~/forklift && test -d $d && tar -cf - $d" | tar -xf - -C "$HW_REPO" || crc=$?
if (( rc == 0 && crc != 0 )); then
  echo "FAIL  the capture ended but copying it back failed ($crc): not analysed (Codex r2 P2-4)" >&2
  exit 3
fi
if (( rc != 0 )); then
  echo "FAIL  the capture exited $rc (what came back is in $d, not analysed); see $HW_OUT/${name}_capture.txt" >&2
  exit "$rc"
fi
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
  --imu-fixed-ms "$imu_ms" --doc-out "$d/basis_draft.md" --out "$d/propose.json" > /dev/null || prc=$?
"$PY" - "$d" <<'EOF'
import json, sys
d = sys.argv[1]
keys = {"rx": ("jitter_ms", "resid_p0_5_ms", "resid_p99_5_ms", "unit_period_ms", "units_fitted", "queue_full_lines",
               "end"),
        "shift": ("tau_ms", "tau_3sigma_ms", "end_gap_max_abs_ms", "rms_deg", "gain", "still_s", "turn_pos_s",
                  "turn_neg_s", "wall_share"),
        "propose": ("bound_ms", "budget_ms", "terms")}
for name, ks in keys.items():
    try:
        o = json.load(open(f"{d}/{name}.json"))
    except (OSError, ValueError) as exc:
        print(f"{name}: no result ({exc})")
        continue
    print(f"{name}: {o.get('verdict')} {o.get('why') or ''}")
    print("   " + ", ".join(f"{k}={o.get(k)}" for k in ks))
try:
    print("next:", json.load(open(f"{d}/propose.json")).get("next", "-"))
except (OSError, ValueError):
    print("next: -")
EOF
echo "capture and analysis: $d (basis draft $d/basis_draft.md)"
exit "$prc"
