"""The judge's run list (gyro_v5_runs/1) for C-b of the preliminary C: 15 main pairs, one attempt each (no re-run was
needed; cb2's three unstarted runs ran under their own names in bundle cb2b), external null (no bundle_infra, every
job COMPLETED except cb2's two, whose runs either ended or never started). C-a is left empty (cb_judge.py reads it
per attempt only).
    python make_cb_runs.py W > runs_cb.json
"""
import json
import sys

W = sys.argv[1]
scene = {"line_1": "line_1_m", "line_2": "line_2_m", "aisle": "aisle_rack"}
cb = [("line_1", s) for s in range(30, 35)] + [("line_2", s) for s in range(35, 40)] + [("aisle", s) for s in range(40, 45)]
rows = [{"scene": scene[sc], "seed": s,
         "attempts": [{a: f"{W}/cb/cb_{sc}_s{s}_{a}" for a in ("steer", "gyro")}
                      | {"external": {"steer": None, "gyro": None}}]} for sc, s in cb]
print(json.dumps({"format": "gyro_v5_runs/1", "cb": rows, "ca": []}, indent=1))
