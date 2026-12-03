#!/usr/bin/env python3
"""Run lists of the preliminary (pre-G4) gyro C (docs/plans/2026-12-03-gyro-c-prelim.md; plan v5 9.4 / 9.6).

    python make_runs.py SNAP_NAME riib c0|cb1..cb5|rerunN:<scene>:<seed>[,...]  > RUNS.jsonl
    python make_runs.py SNAP_NAME survey c0|c0b|ca1..ca4|rerunN:<seed>               > submit.sh

riib: isaac_bundle run lines (riib kind), both arms of every pair, the pair adjacent; run `tools/isaac_bundle.py check`
on every list before its bundle (the bundle refuses a list without the check's .preflight.json). survey: one sbatch
line per session of deploy/console/slam_survey.sbatch, from the snapshot root, with every variable the launcher reads
unset first. The two arms differ only in GYRO / GYRO_MODEL / GYRO_LAYER (plan 9.3 A0) and a survey's PORT; everything
else is the launchers' defaults. A pair's N-th re-run (9.5: both arms again, a spare seed or the same seed) names its
runs _rN (rerun1:, rerun2:, ...), so a second re-run of the same seed gets its own folders.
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
# one pair (2 sessions) each (registration 6). C-a reduced (user decision 2026-12-03): seeds 20-22, seed 23 only
# under the registration's time rule; 24-27 are not run (trend only, no Ca1-Ca3 verdict)
CA_BATCHES = {f"ca{i + 1}": [s] for i, s in enumerate(range(20, 24))}
SURVEY_FACTOR, SURVEY_TIME = "0.3", "05:00:00"
U16 = f"{W}/restore/test_runs/live/pc_uc_u16_pc11_14a7db6/run"


def riib(snap, name, scene, seed, arm):
    out = f"{W}/cb/{name}"
    env = {**RIIB, "SNAP": f"{P}/snapshots/{snap}", "SCENE": scene, "SEED": str(seed), **(GYRO if arm == "gyro" else {})}
    return {"name": name, "cwd": f"{P}/snapshots/{snap}",
            "argv": ["bash", f"{P}/snapshots/{snap}/deploy/riibotics/riib_scene.sbatch", out],
            "env": env, "retry_move": [out], "scan": [f"{out}/run.log"]}


# every variable deploy/console/slam_survey.sbatch reads from its environment (Codex prelim P2): unset before the
# registered ones are set, so a stray FACTOR / EXTRA_ARGS / SCENE_FILE in the submitting shell cannot change both arms
LAUNCHER_ENV = ("CYCLE D7_HOLD ENCODER_MODEL EXTRA_ARGS F1_AUTONOMY FACTOR FAR_EXPECTED FORKLIFT_GRID_CLEAR_KERNEL "
                "FORKLIFT_PATH_DISPLAY_DIAGNOSTIC FORKLIFT_SHADOW_KERNEL GYRO GYRO_LAYER GYRO_MODEL LAYER_BUDGET LIDAR_CAST "
                "MAP_BUNDLE MAP_PARAMS NEAR_END_STAND NEAR_OBSERVE_ARRIVAL POSE_CHECK POSE_CHECK_CONTACTS RELOC RELOC_INJECT "
                "RELOC_UNATTENDED REQUIREMENTS_PROFILE RETURN_START RIGID_RUN RUNNER_CHECK SCENE_FILE "
                "SCENE_REQUIREMENTS_OVERRIDE SESSION_CPUS START_POSE START_POSE_KNOWN TOUR_CONFIG TYRE_CONTACT").split()


def survey(snap, name, seed, port, arm, original_c0=False):
    out = f"{W}/ca/{name}"
    # FACTOR 0.3 and 5 h (registration 6, after C0: the 0.4 steering session spent most of its time refused by the
    # pacing gate and hit 3 h at 209 of 330 m); both arms, every pair, spares and re-runs alike (A0). The original C0
    # (kind c0) ran the launcher's default FACTOR 0.4 with 3 h: kept as it ran, for the record.
    env = {**COMMON, "SEED": str(seed), "PORT": str(port), "TOUR": f"{W}/tours/tour_s{seed}.npz", "REFERENCE_RUN": U16,
           **({} if original_c0 else {"FACTOR": SURVEY_FACTOR}), **(GYRO if arm == "gyro" else {})}
    words = " ".join(f"{k}={shlex.quote(v)}" for k, v in env.items())
    unset = " ".join(f"-u {k}" for k in LAUNCHER_ENV)
    time = "03:00:00" if original_c0 else SURVEY_TIME
    return (f"(cd {P}/snapshots/{snap} && env {unset} {words} sbatch --parsable --time={time} --job-name=gv5c_{name} "
            f"--output={out}.slurm-%j.out deploy/console/slam_survey.sbatch {out})")


def main(snap, kind, which):
    suffix, items = "", None
    if which.startswith("rerun"):
        n, items = which[5:].split(":", 1)
        assert n.isdigit() and int(n) >= 1, "rerunN: N >= 1"
        suffix = f"_r{int(n)}"
    if kind == "riib":
        pairs = ([("line_1", 99)] if which == "c0" else CB_BATCHES[which] if items is None else
                 [(p.split(":")[0], int(p.split(":")[1])) for p in items.split(",")])
        tag = "c0" if which == "c0" else "cb"
        for scene, seed in pairs:
            for arm in ("steer", "gyro"):
                print(json.dumps(riib(snap, f"{tag}_{scene}_s{seed}_{arm}{suffix}", scene, seed, arm)))
    elif kind == "survey":
        # c0b: C0's survey pair again on the changed conditions (registration 6), in folders of its own
        seeds = ([98] if which in ("c0", "c0b") else CA_BATCHES[which] if items is None
                 else [int(s) for s in items.split(",")])
        # one pair at a time (registration 6, Codex): a survey re-run takes one seed per call
        if len(seeds) != 1:
            raise SystemExit("a survey list holds one pair: one seed per call")
        tag = which if which in ("c0", "c0b") else "ca"
        print(f"set -e\nmkdir -p {W}/ca")  # Slurm does not make the --output folder
        for seed in seeds:
            for arm, base in (("steer", 8800), ("gyro", 8850)):
                print(survey(snap, f"{tag}_s{seed}_{arm}{suffix}", seed, base + seed % 50, arm, original_c0=which == "c0"))
    else:
        raise SystemExit("kind: riib or survey")


if __name__ == "__main__":
    main(*sys.argv[1:4])
