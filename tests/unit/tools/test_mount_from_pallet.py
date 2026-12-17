"""The camera mount fitted from the bundled pallet's captures (tools/mount_from_pallet.py): a mount half a degree off is
found again, from rendered depth through the capture tool's own files."""

import json
import math
import os
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest
import yaml

from forklift_core.geometry import RigidTransform
from forklift_core.perception import bundled_decision as bd
from tools import bundled_scenes as S
from tools import capture_d435i_noise as cap
from tools import mount_from_pallet as mp
from tools import scene_rig as R

ROOT = Path(__file__).resolve().parents[3]
CELLS = yaml.safe_load((ROOT / "config/real/mount_fit_cells.yaml").read_text())
NOMINAL = {"xyz_m": [0.619, 0.0, 0.27], "rpy_rad": [0.0, 0.10, 0.0]}
K640 = {"fx": 388.8, "fy": 388.8, "ppx": 320.0, "ppy": 240.0, "model": "none", "coeffs": [0.0] * 5}


def truth_of(cell):
    t = cell["truth"]
    return t["x_m"], t["y_m"], math.radians(t["yaw_deg"])


def seen(move, truth):
    """What the mount off by ``move`` makes of a face that stands at ``truth``: the motion undone."""
    dx, dy, w = move
    c, s = math.cos(-w), math.sin(-w)
    x, y = truth[0] - dx, truth[1] - dy
    return c * x - s * y, s * x + c * y, truth[2] - w


def rows(move, noise=0.0, seed=0):
    rng = np.random.default_rng(seed)
    out = []
    for c in CELLS:
        f = np.array(seen(move, truth_of(c))) + noise * rng.normal(size=3) * (0.005, 0.003, math.radians(0.5))
        out.append({"label": c["label"], "distance_m": c["distance_m"], "truth": truth_of(c), "face": tuple(f)})
    return out


# --- the fit --------------------------------------------------------------------------------------------------------
def test_half_a_degree_and_a_few_mm_are_found_exactly_without_noise():
    move = (0.004, -0.006, math.radians(0.5))
    got = mp.judge(rows(move))
    assert got["move"] == pytest.approx(move, abs=1e-7) and got["verdict"] == "goal" and got["worst_m"] < 1e-6
    before = {t["label"]: t["before_m"] for t in got["captures"]}
    assert abs(before["mnt_0p80_centre"]) > 0.004  # it was worth finding


def test_a_capture_that_disagrees_with_the_others_is_over_the_limit():
    """The mount cannot explain one pose alone: judged by the fit of the others, its own error is not fitted away."""
    r = rows((0.0, 0.0, 0.0))
    x, y, w = r[1]["face"]
    r[1]["face"] = (x, y + 0.03, w)
    got = mp.judge(r)
    assert got["verdict"] == "over" and got["worst_m"] > 0.02
    assert max(abs(t["after_m"]) for t in got["captures"]) < got["worst_m"]


def test_too_few_read_is_not_a_verdict():
    r = rows((0.0, 0.0, 0.0))
    assert mp.judge(r[1:])["missing"] == ["mnt_0p80_centre"]  # one near pose never taken (Codex B3)
    r[0]["face"] = r[1]["face"] = None
    got = mp.judge(r)
    assert got["verdict"] == "not_judged" and got["unread"] == ["mnt_0p80_centre", "mnt_0p80_turn5"]


def test_the_error_at_the_pockets_mouth_counts_when_the_turn_takes_it_back_at_the_end():
    face = (1.42, 0.022, -math.asin(0.022 / mp.INSERT_M))
    assert mp.across_m(face, (1.42, 0.0, 0.0)) == pytest.approx(0.022)


def entry(x, y, yaw=0.0, **more):
    return bd.Entry(x, y, yaw, "confirmed_shape", (), True, 0.0, **more)


def test_the_operating_cs_own_choice_is_judged_not_the_read_nearest_the_tape():
    """Codex B1: most frames hold the face 25 mm aside, a few the one on the tape."""
    r = rows((0.0, 0.0, 0.0))
    x, y, w = r[0]["truth"]
    r[0]["reads"] = [bd.FrameRead((entry(x, y + (0.025 if k < 12 else 0.0)),), (), {}) for k in range(15)]
    got = mp.judge(r)
    assert got["verdict"] == "over" and got["worst_m"] == pytest.approx(0.025, abs=0.004)
    r[0]["reads"] = [bd.FrameRead((entry(x, y, blocked=True),), (), {})] * 15
    assert mp.judge(r)["undecided"] == {"mnt_0p80_centre": "opening_blocked"}
    r[0]["reads"] = [bd.FrameRead((), (), {})] * 15
    got = mp.judge(r)
    assert got["verdict"] == "not_judged" and "mnt_0p80_centre (c_unresolved)" in mp.report({**got, "mount": NOMINAL}, 0.34)[0]


def test_the_fit_is_of_the_operating_choice_and_a_rival_in_the_registration_range_is_no_verdict():
    """Codex P2-1, P2-2: reads the operating C leaves out do not set the mount, and what it refuses is not passed."""
    r = rows((0.0, 0.0, 0.0))
    for row in r:
        x, y, w = row["truth"]
        left_out = bd.Entry(x, y, w, "refused", ("exterior",), True, 0.0)
        row["reads"] = [bd.FrameRead((left_out if k < 8 else entry(x + 0.025, y, w),), (), {}) for k in range(15)]
    got = mp.judge(r)
    assert got["verdict"] == "goal" and got["move"][0] == pytest.approx(-0.025, abs=0.001)
    x, y, w = r[0]["truth"]
    r[0]["reads"] = [bd.FrameRead((entry(x, y, w), *((entry(x, y + 0.12, w),) if k < 2 else ())), (), {}) for k in range(15)]
    assert mp.judge(r)["undecided"] == {"mnt_0p80_centre": "c_ambiguous"}
    assert mp._spec().deck_depth_m == pytest.approx(mp.DEPTH_M)  # noqa: SLF001


def test_a_pose_is_judged_as_c_reads_it_whether_or_not_b_saw_through_the_openings():
    """Codex: with B unverified the unconfirmed faces vote too, and here they are the more, 25 mm aside."""
    r = rows((0.0, 0.0, 0.0))
    for row in r:
        x, y, w = row["truth"]
        aside = bd.Entry(x, y + 0.025, w, "unconfirmed", ("opening_unobserved",), True, 0.0)
        row["reads"] = [bd.FrameRead((aside if k < 8 else entry(x, y, w),), (), {}) for k in range(15)]
    got = mp.judge(r)
    assert got["verdict"] == "over" and got["move"][1] == pytest.approx(0.0, abs=1e-6)
    assert got["worst_m"] == pytest.approx(0.025, abs=0.001)
    # every read takes the reason: the fewest reasons decide between two faces of one frame
    for row in r:
        x, y, w = row["truth"]
        aside = bd.Entry(x, y + 0.025, w, "unconfirmed", ("opening_unobserved",), True, 0.0)
        both = (entry(x, y + 0.025, w), bd.Entry(x, y, w, "unconfirmed", ("opening_unobserved",), True, 0.0))
        row["reads"] = [bd.FrameRead((entry(x, y, w),) if k < 7 else both if k == 7 else (aside,), (), {}) for k in range(15)]
    assert mp.judge(r)["verdict"] == "over"


def test_the_mouth_is_where_the_read_line_crosses_the_real_face():
    assert mp.across_m((1.45, 0.0195, -0.05), (1.42, 0.0, 0.0)) == pytest.approx(0.0210, abs=1e-4)  # Codex: not 19.5 mm


def numbers(pose, rng=None, ruler=0.0):
    """The four numbers (mm) taped on a pallet whose face's middle stands at ``pose``, each off by ``ruler`` (sd, m) and
    each straight edge laid along its fork's 33 cm off by as much."""
    x, y, w = pose
    n = np.zeros(6) if rng is None else rng.normal(size=6) * ruler
    ahead = x - cap.TIP_X_M
    half = (cap.WALLS_M - (0.19 + cap.BLADE_M) / math.cos(w)) / 2
    v = (half + y + n[0] + n[4] / 0.33 * ahead, half - y + n[1] + n[5] / 0.33 * ahead,
         ahead - (0.095 - y) * math.tan(w) + n[2], ahead + (0.095 + y) * math.tan(w) + n[3])
    return " ".join(f"{1e3 * k:.0f}" for k in v)


@pytest.mark.parametrize("ruler, most", [(0.001, 0.010), (0.002, 0.012)])
def test_what_a_pass_really_leaves(ruler, most):
    """The four numbers off by ``ruler`` and read to the mm, the camera's reads by 3 mm, 3 mm and 0.5 deg at every pose,
    the pallet put down roughly: what a pass (the fit's and the stored mount's) leaves of a pallet straight ahead where
    the operating C looks last (docs/plans/2026-12-17-mount-from-pallet.md)."""
    rng, really = np.random.default_rng(4), []
    read = np.array((0.003, 0.003, math.radians(0.5)))
    for _ in range(300):
        move = (*rng.normal(0.0, 0.01, 2), math.radians(rng.normal(0.0, 1.0)))
        take = []
        for c in CELLS:
            stood = np.array(truth_of(c)) + rng.normal(size=3) * (0.005, 0.005, math.radians(1.0))
            t, _ = cap.gaps_truth(numbers(stood, rng, ruler), 0.19)
            take.append({"label": c["label"], "distance_m": c["distance_m"], "truth": truth_of({"truth": t}),
                         "face": tuple(np.array(seen(move, stood)) + rng.normal(size=3) * read)})
        got = mp.judge(take)
        again = mp.judge([{**r, "face": mp.moved(got["move"], r["face"])} for r in take], fitted=False)
        if {got["verdict"], again["verdict"]} <= {"goal", "limit"}:
            at = (1.42, 0.0, 0.0)
            really.append(abs(mp.across_m(mp.moved(got["move"], seen(move, at)), at)))
    print(len(really), np.quantile(really, (0.5, 0.95, 1.0)))
    assert len(really) > 240 and max(really) < most


# --- the four numbers -----------------------------------------------------------------------------------------------
@pytest.mark.parametrize("cell", CELLS, ids=[c["label"] for c in CELLS])
def test_the_four_numbers_make_the_pose_they_were_taped_on_and_nothing_is_doubted(cell):
    t, gaps = cap.gaps_truth(numbers(truth_of(cell)), 0.19)
    assert truth_of({"truth": t}) == pytest.approx(truth_of(cell), abs=0.004)
    assert cap.gaps_doubts(t, gaps, cell["truth"], 0.19) == []


@pytest.mark.parametrize("label, swap, said", [("mnt_0p80_turn5", (0, 1, 3, 2), "돌아"), ("mnt_0p80_left3", (1, 0, 2, 3), "왼쪽으로")])
def test_two_numbers_swapped_are_said_at_once_and_kept_on_enter(label, swap, said):
    cell = next(c for c in CELLS if c["label"] == label)
    right = numbers(truth_of(cell)).split()
    asked, answers = [], iter((" ".join(right[k] for k in swap), ""))
    t, _ = cap._ask_gaps(lambda m: asked.append(m) or next(answers), "first", cell, 0.19)  # noqa: SLF001
    assert len(asked) == 2 and "다시 재 보세요" in asked[1] and said in asked[1]
    assert t == cap.gaps_truth(" ".join(right[k] for k in swap), 0.19)[0]  # never refused


def test_a_gap_misread_or_another_fork_spacing_is_said_and_a_new_answer_taken():
    cell, asked = CELLS[0], []
    answers = iter(("", "46 46 470", "76 46 470 470", "46 46 470 470"))
    t, gaps = cap._ask_gaps(lambda m: asked.append(m) or next(answers), "first", cell, 0.19)  # noqa: SLF001
    assert len(asked) == 4 and "네 값을" in asked[1] and "네 값을" in asked[2] and "합이 122 mm" in asked[3]
    assert gaps["left_m"] == pytest.approx(0.046) and t["yaw_deg"] == 0.0
    assert any("17.0 cm" in d for d in cap.gaps_doubts(t, gaps, cell["truth"], 0.17))


def test_the_capture_keeps_the_four_numbers_and_the_pose_they_make(tmp_path):
    frames = [cap.Frame(np.full((480, 640), 900, np.uint16), k, 66.0 * k, "hardware") for k in range(2)]
    device = {"stream": {"width": 640, "height": 480, "fps": 15}, "intrinsics": K640, "depth_scale_m": 0.001,
              "post_processing": []}
    out = cap.run_cells(CELLS[:1], lambda n: frames, tmp_path, device, frames=2, distance_method="tape", mount=NOMINAL,
                        warmup_s=0.0, prompt=lambda m: "50 42 465 475")
    setup = json.loads((out[0] / "capture.json").read_text())["setup"]
    assert setup["taped_gaps"] == pytest.approx({"left_m": 0.05, "right_m": 0.042, "face_left_m": 0.465,
                                                 "face_right_m": 0.475, "fork_spacing_m": 0.19})
    assert setup["truth"]["y_m"] == pytest.approx(0.004) and setup["truth"]["yaw_deg"] == pytest.approx(3.01, abs=0.02)
    assert mp.captures(tmp_path, 640)[0]["truth"][1] == pytest.approx(0.004)


def test_the_camera_mount_command_is_taped_from_the_rear_axle():
    move = (0.004, -0.006, math.radians(0.5))
    x, y, yaw = mp.mount_args(NOMINAL, move, 0.34)
    assert yaw == pytest.approx(0.5)
    assert (x, y) == pytest.approx((0.34 + 0.619 * math.cos(move[2]) + 0.004, 0.619 * math.sin(move[2]) - 0.006))


# --- the lists ------------------------------------------------------------------------------------------------------
def test_the_lists_are_the_capture_tools_own():
    from tools.real_calibrate import chassis_frame, default_paths

    for name in ("mount_fit_cells.yaml", "mount_far_cells.yaml"):
        cells, head = cap.load_cell_list(yaml.safe_load((ROOT / "config/real" / name).read_text()))
        for width in (640, 848):
            cap.check_cells(cells, width=width, height=480, distance_method="tape", mount=NOMINAL, head=head)
        assert all(c["distance_m"] == pytest.approx(truth_of(c)[0] - 0.619, abs=0.003) for c in cells)
        assert all(("taped" in c) == (name == "mount_fit_cells.yaml") for c in cells)
    assert mp.needed() == [c["label"] for c in CELLS] and cap._fork_spacing_m() == pytest.approx(0.19)  # noqa: SLF001
    assert chassis_frame(default_paths())["rear_axle_offset_m"] != 0.0
    with pytest.raises(ValueError, match="fork_gaps"):
        cap.check_cells([{**CELLS[0], "taped": "floor"}], width=640, height=480, distance_method="tape", mount=NOMINAL)


def test_a_copied_folder_is_judged_without_the_jetsons_password(tmp_path):
    env = {k: v for k, v in os.environ.items() if not k.startswith("JETSON_")}
    env["PATH"] = f"{Path(sys.executable).parent}{os.pathsep}{env['PATH']}"  # the script's python3: this one
    got = subprocess.run(["bash", str(ROOT / "tools/hwday/jetson_mount_fit.sh"), "fit", str(tmp_path)], env=env,
                         capture_output=True, text=True)
    assert got.returncode == 2 and "판정 못 함" in got.stdout, got.stderr


# --- from depth -----------------------------------------------------------------------------------------------------
class Off(R.Camera):
    """The rig's camera turned about the vertical and shifted: the real mount, not the one the captures state."""

    def base_from_optical(self):
        t = R.Camera(xyz_m=tuple(NOMINAL["xyz_m"]), tilt_rad=NOMINAL["rpy_rad"][1]).base_from_optical()
        dx, dy, w = MOVE
        turn = np.array(((math.cos(w), -math.sin(w), 0.0), (math.sin(w), math.cos(w), 0.0), (0.0, 0.0, 1.0)))
        return RigidTransform(t.source_frame, t.target_frame, turn @ t.rotation, turn @ t.translation_m + (dx, dy, 0.0))


MOVE = (0.003, -0.004, math.radians(0.5))


def test_a_mount_half_a_degree_off_is_found_from_rendered_captures(tmp_path):
    from forklift_core.sensors.rgbd import PinholeIntrinsics

    k = PinholeIntrinsics(width=640, height=480, fx=388.8, fy=388.8, cx=320.0, cy=240.0, frame_id=R.OPTICAL_FRAME_ID)
    device = {"stream": {"width": 640, "height": 480, "fps": 15}, "intrinsics": K640, "depth_scale_m": 0.001,
              "post_processing": []}
    for i, c in enumerate(CELLS):
        x, y, w = truth_of(c)
        scene = S.Scene(**{**S.recipe("BP", 0, "dev").__dict__, "face_x": x, "y": y, "yaw_deg": math.degrees(w)})
        frames = []
        for f in range(3):
            d = R.render(S.boxes(scene, mp._spec()), camera=Off(), noise_k=S.NOISE_K, noise_seed=10 * i + f,  # noqa: SLF001
                         min_range_m=0.175, intrinsics=k).depth_m
            frames.append(cap.Frame(np.nan_to_num(np.round(d * 1000)).astype(np.uint16), f, 66.0 * f, "hardware"))
        setup = {"label": c["label"], "distance_m": c["distance_m"], "distance_method": "tape", "surface": c["surface"],
                 "reference_flat": False, "roi": None, "notes": "", "mount": NOMINAL, "truth": c["truth"]}
        cap.write_capture(tmp_path / f"{c['label']}_640", frames, device, setup, warmup_s=0.0)
    got = mp.run(tmp_path, frames=3, jobs=4)
    print("\n".join(mp.report(got, 0.34)))
    assert math.degrees(got["move"][2]) == pytest.approx(0.5, abs=0.15) and got["move"][1] == pytest.approx(-0.004, abs=0.003)
    assert got["verdict"] == "goal" and got["unread"] == []
    # the mount stored afterwards, judged as it is (Codex B4): the fitted one passes, one 1.5 deg off does not
    dx, dy, w = got["move"]
    x, y, yaw = mp.moved(got["move"], (*NOMINAL["xyz_m"][:2], 0.0))
    stored = {"xyz_m": [x, y, NOMINAL["xyz_m"][2]], "rpy_rad": [0.0, NOMINAL["rpy_rad"][1], yaw]}
    again = mp.run(tmp_path, frames=3, jobs=4, mount=stored)
    assert again["verdict"] == "goal" and again["move"] == (0.0, 0.0, 0.0)
    assert not any("camera-mount" in line for line in mp.report(again, 0.34))
    stored["rpy_rad"][2] += math.radians(1.5)
    assert mp.run(tmp_path, frames=3, jobs=4, mount=stored)["verdict"] == "over"
    with pytest.raises(ValueError, match="다른 카메라"):  # Codex P2-4
        mp.run(tmp_path, frames=3, jobs=4, mount=stored, serial="another")
    assert mp.widths(tmp_path) == []  # nothing was taken at a second width
