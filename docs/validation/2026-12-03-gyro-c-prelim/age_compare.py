"""A6 checks for the preliminary C (gyro plan v5 9.3 A6/A7): the 10-27 model's table remade on this snapshot equals the
committed one, and the new table's summary (cumulative maxima, bias updates per run).

    python age_compare.py NEW_TABLE REPRO_TABLE COMMITTED_1027_TABLE
"""
import json
import sys

new, repro, old = (json.load(open(p)) for p in sys.argv[1:4])
keys = ["position_max_m", "yaw_max_rad", "cumulative_position_m", "cumulative_yaw_rad", "ages_s", "draws", "noise"]
diff = [k for k in keys if repro.get(k) != old.get(k)]
runs = [[r["max"], r.get("gyro_bias_updates")] for r in repro["runs"]] == \
    [[r["max"], r.get("gyro_bias_updates")] for r in old["runs"]]
print("REPRO 10-27", "same" if not diff and runs else f"DIFFER {diff} runs_same={runs}")
print("new model sha", new["noise"]["gyro_model_sha256"], "draws", new["draws"])
for age, p, y in zip(new["ages_s"], new["cumulative_position_m"], new["cumulative_yaw_rad"]):
    print(f"age {age:5.1f} s  position {p:.4f} m  yaw {y:.4f} rad")
print("bias updates per run", [r.get("gyro_bias_updates") for r in new["runs"]])
