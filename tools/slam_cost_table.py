#!/usr/bin/env python3
"""The SLAM window cost replays side by side (docs/plans/2026-12-11-jetson-compute-cost.md 2.2): each replay folder
(``deploy/slurm/slam_cost_replay.sbatch``'s output) with its window (from ``env.txt``'s SETS), keyframes and
``slam_wall_s`` mean / maximum / tail mean (``summary.json``), the replays' processed scan ids compared (the same scans,
else the cost compares different work), the mean of each window's replays and the 0.8 / 0.5 ratios; with
``--reference`` (this tool's JSON from another computer on the same input) the ratios against it and whether both
processed the same scans. Each replay's settings are checked (Codex impl review 1 P2): its ``slam.yaml`` must be the
online YAML with only the window's line changed, as ``env.txt``'s SETS asked, and every replay (and the reference)
must run the same sparse gate. ``--inputs DIR``: the record replayed, hashed and, with a reference that carries its
hashes, bound to it.

    slam_cost_table.py DIR... [--inputs DIR] [--reference REF.json] [--json OUT]
        exit 0; 1 when the replays (or the reference) processed different scans, ran other settings or other inputs
"""

from __future__ import annotations

import argparse
import hashlib
import json
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
BASE_YAML = ROOT / "ros2/src/forklift_bringup/config/slam_toolbox_isaac_online.yaml"
KEY = "correlation_search_space_dimension"
INPUTS = ("slam_records.json", "slam_log.npz")


def _yaml_window(text: str) -> str | None:
    """The window in a replay's YAML if it is the online YAML with only that line changed (slam_cost_replay.sbatch's
    sed), else None."""
    base = BASE_YAML.read_text().splitlines()
    got = text.splitlines()
    if len(base) != len(got):
        return None
    window = None
    for b, g in zip(base, got):
        if b.startswith(f"    {KEY}:") and g.startswith(f"    {KEY}:"):
            window = g.split(":", 1)[1].strip()
        elif b != g:
            return None
    return window


def read(d: Path) -> dict:
    env = (d / "env.txt").read_text()
    sets = re.search(r"sets=\[([^\]]*)\]", env).group(1)
    m = re.search(r"correlation_search_space_dimension=([0-9.]+)", sets)
    gate = re.search(r"sparse_min_returns=(\S*)", env)
    asked = m.group(1) if m else "0.5"
    used = _yaml_window((d / "slam.yaml").read_text()) if (d / "slam.yaml").exists() else None
    cost = json.loads((d / "summary.json").read_text())["cost"]
    ids = [json.loads(line)["scan_id"] for line in (d / "drive.jsonl").read_text().splitlines()
           if line.strip() and json.loads(line).get("slam_wall_s") is not None]
    return {"dir": str(d), "window": asked, "yaml_window": used,
            "settings_ok": used is not None and float(used) == float(asked),
            "sparse_min_returns": gate.group(1) if gate else None,
            "keyframes": cost["keyframes"], "mean_s": cost["unit_mean_s"][0], "max_s": cost["max_s"],
            "tail_mean_s": cost["last_tenth_mean_s"],
            "processed_sha256": hashlib.sha256(json.dumps(ids).encode()).hexdigest()}


def summarise(rows: list[dict]) -> dict:
    by = {}
    for w in sorted({r["window"] for r in rows}):
        rs = [r for r in rows if r["window"] == w]
        by[w] = {k: sum(r[k] for r in rs) / len(rs) for k in ("mean_s", "max_s", "tail_mean_s")}
        by[w]["replays"] = len(rs)
    gates = {r["sparse_min_returns"] for r in rows}
    out = {"replays": rows, "by_window": by, "same_scans": len({r["processed_sha256"] for r in rows}) == 1,
           "processed_sha256": rows[0]["processed_sha256"],
           "settings_ok": all(r["settings_ok"] for r in rows) and len(gates) == 1,
           "sparse_min_returns": rows[0]["sparse_min_returns"]}
    if "0.5" in by and "0.8" in by:
        out["ratio_08_over_05"] = {"mean": by["0.8"]["mean_s"] / by["0.5"]["mean_s"],
                                   "max": by["0.8"]["max_s"] / by["0.5"]["max_s"]}
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("dirs", nargs="+", type=Path)
    ap.add_argument("--reference", type=Path)
    ap.add_argument("--inputs", type=Path)
    ap.add_argument("--json", type=Path)
    a = ap.parse_args(argv)
    out = summarise([read(d) for d in a.dirs])
    out["base_yaml_sha256"] = hashlib.sha256(BASE_YAML.read_bytes()).hexdigest()
    if a.inputs is not None:
        out["inputs_sha256"] = {f: hashlib.sha256((a.inputs / f).read_bytes()).hexdigest() for f in INPUTS}
    bad = not out["same_scans"] or not out["settings_ok"]
    if a.reference is not None:
        ref = json.loads(a.reference.read_text())
        cmp = {"reference": str(a.reference), "same_scans": ref["processed_sha256"] == out["processed_sha256"],
               "same_gate": ref.get("sparse_min_returns") == out["sparse_min_returns"],
               "same_inputs": ref.get("inputs_sha256") is None or ref["inputs_sha256"] == out.get("inputs_sha256"),
               # the online YAML the replays were checked against (Codex impl review 2 P3: main may move by the day)
               "same_base_yaml": ref.get("base_yaml_sha256") in (None, out["base_yaml_sha256"])}
        for w, v in out["by_window"].items():
            if w in ref["by_window"]:
                cmp[w] = {k: v[k + "_s"] / ref["by_window"][w][k + "_s"] for k in ("mean", "max")}
        out["against_reference"] = cmp
        bad = bad or not (cmp["same_scans"] and cmp["same_gate"] and cmp["same_inputs"] and cmp["same_base_yaml"])
    for r in out["replays"]:
        print(f"{Path(r['dir']).name}: window {r['window']} gate {r['sparse_min_returns']} keyframes {r['keyframes']}"
              f" mean {r['mean_s']:.4f} s max {r['max_s']:.4f} s tail {r['tail_mean_s']:.4f} s")
    for w, v in out["by_window"].items():
        print(f"window {w}: mean {v['mean_s']:.4f} s, max {v['max_s']:.4f} s over {v['replays']} replays")
    if "ratio_08_over_05" in out:
        print(f"0.8 / 0.5: mean x{out['ratio_08_over_05']['mean']:.2f}, max x{out['ratio_08_over_05']['max']:.2f}")
    if "against_reference" in out:
        c = out["against_reference"]
        for w in out["by_window"]:
            if w in c:
                print(f"window {w} against the reference: mean x{c[w]['mean']:.2f}, max x{c[w]['max']:.2f}")
    if not out["same_scans"]:
        print("DIFFERENT SCANS among the replays: the costs compare different work")
    if not out["settings_ok"]:
        print("SETTINGS DIFFER: a replay's YAML is not the online YAML with only its window changed, or the gates differ: "
              + ", ".join(f"{Path(r['dir']).name} window {r['window']} yaml {r['yaml_window']} gate "
                          f"{r['sparse_min_returns']}" for r in out["replays"]))
    c_ = out.get("against_reference") or {}
    if c_ and not c_["same_gate"]:
        print("SETTINGS DIFFER from the reference's gate")
    if c_ and not c_["same_base_yaml"]:
        print("SETTINGS DIFFER: the online YAML is not the one the reference ran")
    if c_ and not c_["same_inputs"]:
        print("INPUTS differ from the reference's record (or were not named with --inputs)")
    if "against_reference" in out and not out["against_reference"]["same_scans"]:
        print("DIFFERENT SCANS from the reference: the ratios compare different work")
    if a.json is not None:
        a.json.write_text(json.dumps(out, indent=1) + "\n")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
