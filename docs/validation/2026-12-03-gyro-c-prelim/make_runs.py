#!/usr/bin/env python3
"""Run lists of the preliminary (pre-G4) gyro C (docs/plans/2026-12-03-gyro-c-prelim.md; plan v5 9.4 / 9.6).

    python make_runs.py SNAP_NAME riib c0|cb1..cb5|rerun:<scene>:<seed>[,...]  > RUNS.jsonl
    python make_runs.py SNAP_NAME survey c0|ca1..ca4|rerun:<seed>[,...]        > submit.sh

riib: isaac_bundle run lines (riib kind), both arms of every pair, the pair adjacent. survey: one sbatch line per
session of deploy/console/slam_survey.sbatch, run from the snapshot root. The two arms differ only in GYRO /
GYRO_MODEL / GYRO_LAYER (plan 9.3 A0); everything else is the launchers' defaults. A rerun names the pair's runs _r1
(9.5: both arms again, a spare seed or the same seed).
"""
import json
import shlex
import sys

P = "/home/projects/forklift"
W = f"{P}/test_runs/gyro_v5_c_prelim"
MODEL = "config/gyro_model_d435i_v5_prelim_c.yaml"
LAYER = "config/obstacle_layer_single_team_spec_gyro_v5_prelim_c.yaml"
GYRO = {"GYRO": "measured", "GYRO_MODEL": MODEL, "GYRO_LAYER": LAYER}
COMMON = {"BASE_SCENE": f"{P}/artifacts/20261013_fork_spacing/base_scene/scene.usda",
          "FORKLIFT_URDF": f"{P}/artifacts/20261013_fork_spacing/dd_cfg/old/dls08_measured/forklift.urdf",
          "VENV_PY": f"{P}/.venv/bin/python"}
RIIB = {**COMMON, "SCENE_DIR": f"{P}/test_runs/riibotics/scenes_gv5c_5c65191c",
        "ONNX": f"{P}/test_runs/s3/yolo_runs/yolo11s-seg_p15/weights/best.onnx",
        "LEARNED_PY": f"{P}/venvs/learned/bin/python"}
# 9.4 C-b in registration order (the launcher's SCENE; line_* run their marker and side-room copies by default)
CB = [("line_1", s) for s in range(30, 35)] + [("line_2", s) for s in range(35, 40)] + [("aisle", s) for s in range(40, 45)]
CB_BATCHES = {f"cb{i + 1}": CB[3 * i:3 * i + 3] for i in range(5)}  # 6 runs (3 pairs) each, scene order
CA_BATCHES = {"ca1": [20, 21], "ca2": [22, 23], "ca3": [24, 25], "ca4": [26, 27]}  # 4 sessions (2 pairs) each
U16 = f"{W}/restore/test_runs/live/pc_uc_u16_pc11_14a7db6/run"


def riib(snap, name, scene, seed):
    out = f"{W}/cb/{name}"
    env = {**RIIB, "SNAP": f"{P}/snapshots/{snap}", "SCENE": scene, "SEED": str(seed), **(GYRO if name.endswith(("_gyro", "_gyro_r1")) else {})}
    return {"name": name, "cwd": f"{P}/snapshots/{snap}",
            "argv": ["bash", f"{P}/snapshots/{snap}/deploy/riibotics/riib_scene.sbatch", out],
            "env": env, "retry_move": [out], "scan": [f"{out}/run.log"]}


def survey(snap, name, seed, port):
    out = f"{W}/ca/{name}"
    env = {**COMMON, "SEED": str(seed), "PORT": str(port), "TOUR": f"{W}/tours/tour_s{seed}.npz", "REFERENCE_RUN": U16,
           **(GYRO if "_gyro" in name else {})}
    words = " ".join(f"{k}={shlex.quote(v)}" for k, v in env.items())
    return (f"{words} sbatch --parsable --time=03:00:00 --job-name=gv5c_{name} "
            f"--output={out}.slurm-%j.out deploy/console/slam_survey.sbatch {out}")


def main(snap, kind, which):
    rerun = which.startswith("rerun:")
    if kind == "riib":
        pairs = ([("line_1", 99)] if which == "c0" else CB_BATCHES[which] if not rerun else
                 [(p.split(":")[0], int(p.split(":")[1])) for p in which[6:].split(",")])
        tag = "c0" if which == "c0" else "cb"
        for scene, seed in pairs:
            for arm in ("steer", "gyro"):
                print(json.dumps(riib(snap, f"{tag}_{scene}_s{seed}_{arm}{'_r1' if rerun else ''}", scene, seed)))
    elif kind == "survey":
        seeds = [98] if which == "c0" else CA_BATCHES[which] if not rerun else [int(s) for s in which[6:].split(",")]
        tag = "c0" if which == "c0" else "ca"
        print(f"set -e\nmkdir -p {W}/ca")  # Slurm does not make the --output folder
        for seed in seeds:
            for arm, base in (("steer", 8800), ("gyro", 8850)):
                print(survey(snap, f"{tag}_s{seed}_{arm}{'_r1' if rerun else ''}", seed, base + seed % 50))
    else:
        raise SystemExit("kind: riib or survey")


if __name__ == "__main__":
    main(*sys.argv[1:4])
