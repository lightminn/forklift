#!/usr/bin/env python3
"""isaac_bundle run lists of the SLAM localization accuracy test (docs/plans/2026-11-30-slam-localization-accuracy.md
2, 5.1): the pilot (5 sessions, seed 9, not in the tables), the base / change arms N + O (16, each pair adjacent) and
the start arm S (12 starts per scene).

    python make_runs.py SNAP_NAME OUT_DIR --o-dir O_SCENES --starts-dir STARTS [--pilot-starts-dir PILOT_STARTS]

N and O run the live console through test_runs/live/ct1_queue.sbatch (the post-fix baseline's L wrapper: the queue
scenario, MAX_EPOCHS=1), N on the registry's survey map, O on the same registry bundle folder named by hand (the
registry finds rows by the scene file's hash, and O's scene is the copy with the boxes) with
``--slam-map-scene-change``. S runs deploy/console/reloc_session.sh (B-P2d's shape) on the registry map with
START_POSE, unattended, one epoch, FACTOR 0.3 and HOLD_SIM_S 15 (plan 2).
"""

import argparse
import json
from pathlib import Path

P = "/home/projects/forklift"
A = f"{P}/artifacts/20261013_fork_spacing"
SCENES = f"{P}/test_runs/riibotics/scenes_ct1_a770031"
BUNDLES = f"{P}/artifacts/slam_bundles"
CYCLES = {"line_m": "P-1:D-1,P-2:D-2,P-3:D-3", "random_m": "P-4:D-1,P-5:D-2,P-3:D-3"}
# config/slam_map_bundles.yaml (the registry rows these runs localize on; checked against the file in main())
REGISTRY = {
    "line_m": {"folder": "line_m_team_spec_quantized_0ff9e3bdff13",
               "map_id": "0ff9e3bdff13383003d0bb521028a1ab29c1bed7e7c010f8a139a349121f6621"},
    "random_m": {"folder": "random_m_team_spec_quantized_0facac3eea66",
                 "map_id": "0facac3eea66c40cb86c8c41f03f4dd40b1558fab1051cea34d9e6bfba9e1d97"},
}
NEAR = ("--near-capture-redraw always --near-capture-redraw-lateral-m 0.10 --near-capture-expected on "
        "--near-capture-lower waive_far_confirmed")  # test_runs/live/ct1_queue.sbatch's NEAR, word for word
SCENE_CHANGE_REASON = "plan-2026-11-30-O"  # one word: the launcher splits EXTRA_ARGS on spaces


def registry_rows(snap: str) -> dict:
    """The registry's rows for the two scenes, from the snapshot's own config (start pose included)."""
    import yaml  # noqa: PLC0415 -- the snapshot venv has it

    book = yaml.safe_load(Path(f"{P}/snapshots/{snap}/config/slam_map_bundles.yaml").read_text())
    rows = {r["name"]: r for r in book["bundles"]}
    for scene, want in REGISTRY.items():
        row = rows[scene]
        assert row["folder"] == want["folder"] and row["map_id"] == want["map_id"], scene
        assert row["encoder_model"] == "team_spec_quantized", scene
    return rows


def live(snap, root, name, scene, seed, arm, o_dir, rows):
    out = f"{root}/{name}"
    env = {"SCENE_FILE": f"{SCENES}/{scene}_session.json", "SCENARIO": "queue", "CYCLE": CYCLES[scene],
           "SEED": str(seed), "MAP_BUNDLE": "registry", "SLAM_BUNDLE_ROOT": BUNDLES, "MAX_EPOCHS": "1",
           # the known start for both arms (plan 2): random_m's registry row is relocalizable at its start, and only
           # a bundle's token would turn that off -- named here so N and O never differ in it
           "START_RELOC": "off"}
    if arm == "O":
        row = rows[scene]
        env.update({"SCENE_FILE": f"{o_dir}/{scene}_session.json", "MAP_BUNDLE": f"{BUNDLES}/{row['folder']}",
                    "EXPECTED_MAP_ID": row["map_id"], "MAP_START_POSE": ",".join(repr(float(v)) for v in row["start_pose"]),
                    "MORE": f"--slam-map-scene-change {SCENE_CHANGE_REASON}"})
    return {"name": name, "cwd": f"{P}/snapshots/{snap}",
            "argv": ["bash", f"{P}/test_runs/live/ct1_queue.sbatch", out], "env": env, "retry_move": [out],
            "scan": [f"{out}/live.log", f"{out}/live/epoch_*/run.log"],
            "pace_log": f"{out}/live/epoch_*/run/live_log.jsonl",
            "first_record": f"{out}/live/epoch_1/run/scenario.json"}


def reloc(snap, root, name, scene, pose):
    out = f"{root}/{name}"
    x, y, yaw = pose["base_world"]
    env = {"BASE_SCENE": f"{A}/base_scene/scene.usda", "FORKLIFT_URDF": f"{A}/dd_cfg/old/dls08_measured/forklift.urdf",
           "VENV_PY": f"{P}/.venv/bin/python", "SCENE_FILE": f"{SCENES}/{scene}_session.json",
           "SLAM_BUNDLE_ROOT": BUNDLES, "MAP_BUNDLE": "registry", "SEED": "0", "FACTOR": "0.3",
           "START_POSE": f"{x!r},{y!r},{yaw!r}", "RELOC_UNATTENDED": "1", "MAX_EPOCHS": "1", "HOLD_SIM_S": "15",
           # the runner refuses a session scene file without the near capture's redraw (ct1_queue.sbatch's NEAR
           # words); no mission runs in these sessions, so they change nothing measured here
           "EXTRA_ARGS": NEAR}
    return {"name": name, "cwd": f"{P}/snapshots/{snap}", "argv": ["bash", "deploy/console/reloc_session.sh", out],
            "env": env, "retry_move": [out], "pace_log": f"{out}/epoch_*/run/live_log.jsonl"}


def starts(folder: Path, scene: str) -> list:
    return json.loads((folder / f"starts_{scene}.json").read_text())["poses"]


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("snap")
    ap.add_argument("out_dir", type=Path)
    ap.add_argument("--o-dir", required=True, help="the folder of the change arm's scene copies (<scene>_session.json)")
    ap.add_argument("--starts-dir", type=Path, required=True)
    ap.add_argument("--pilot-starts-dir", type=Path, default=None)
    a = ap.parse_args()
    rows = registry_rows(a.snap)
    root = f"{P}/test_runs/slac"
    lists = {}
    if a.pilot_starts_dir is not None:
        r = f"{root}/pilot_{a.snap}"
        lists["pilot"] = [live(a.snap, r, "O_line_m_s9", "line_m", 9, "O", a.o_dir, rows),
                          live(a.snap, r, "O_random_m_s9", "random_m", 9, "O", a.o_dir, rows),
                          live(a.snap, r, "N_random_m_s9", "random_m", 9, "N", a.o_dir, rows)]
        lists["pilot"] += [reloc(a.snap, r, f"S_{sc}_p0", sc, starts(a.pilot_starts_dir, sc)[0])
                           for sc in ("line_m", "random_m")]
    r = f"{root}/NO_{a.snap}"
    lists["NO"] = [live(a.snap, r, f"{arm}_{sc}_s{s}", sc, s, arm, a.o_dir, rows)
                   for s in range(4) for sc in ("line_m", "random_m") for arm in ("N", "O")]
    r = f"{root}/S_{a.snap}"
    # the folder is the start's id: tools/reloc_judge.py reads one session folder per start id (val0_*, val1_*)
    lists["S"] = [reloc(a.snap, r, p["id"], sc, p) for sc in ("line_m", "random_m")
                  for p in starts(a.starts_dir, sc)[:12]]
    want = {"pilot": 5, "NO": 16, "S": 24}
    for tag, rows_ in lists.items():
        assert len(rows_) == want[tag] and len({x["name"] for x in rows_}) == want[tag], tag
        (a.out_dir / f"RUNS_slac_{tag}_{a.snap}.jsonl").write_text("".join(json.dumps(x) + "\n" for x in rows_))
        print(tag, len(rows_))


if __name__ == "__main__":
    main()
