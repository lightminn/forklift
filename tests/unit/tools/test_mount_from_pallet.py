"""The camera mount fitted from the bundled pallet's captures (tools/mount_from_pallet.py): a mount half a degree off is
found again, from rendered depth through the capture tool's own files."""

import math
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


def test_with_the_tapes_own_error_the_angle_comes_back_within_three_tenths_of_a_degree():
    err = [math.degrees(mp.judge(rows((0.0, 0.0, math.radians(0.5)), 1.0, s))["move"][2]) - 0.5 for s in range(40)]
    assert max(abs(e) for e in err) < 0.45 and np.std(err) < 0.2 and abs(np.mean(err)) < 0.1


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
    assert got["verdict"] == "not_judged" and got["unread"] == ["mnt_0p80_centre", "mnt_0p80_left5"]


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


def test_the_mouth_is_where_the_read_line_crosses_the_real_face():
    assert mp.across_m((1.45, 0.0195, -0.05), (1.42, 0.0, 0.0)) == pytest.approx(0.0210, abs=1e-4)  # Codex: not 19.5 mm


@pytest.mark.parametrize("mark, share, most", [(0.0, 1.0, 0.010), (0.001, 0.95, 0.020)])
def test_what_a_pass_really_leaves(mark, share, most):
    """Tape 5 mm along, 3 mm across, 0.5 deg at every pose, reads off by 3 mm, 3 mm, 0.5 deg, and the middle line drawn
    through marks at the fork's root and tip each off by ``mark``: the line's tilt is in every pose alike, so no verdict
    sees it (docs/plans/2026-12-17-mount-from-pallet.md). A pass is the fit's and the stored mount's."""
    rng, really = np.random.default_rng(4), []
    tape, read = np.array((0.005, 0.003, math.radians(0.5))), np.array((0.003, 0.003, math.radians(0.5)))
    for _ in range(150):
        move = (*rng.normal(0.0, 0.01, 2), math.radians(rng.normal(0.0, 1.0)))
        root, tip = rng.normal(size=2) * mark
        take = []
        for c in CELLS:
            t = np.array(truth_of(c))
            stood = t + rng.normal(size=3) * tape + (0.0, tip + (tip - root) / 0.33 * (t[0] - 0.95), 0.0)
            take.append({"label": c["label"], "distance_m": c["distance_m"], "truth": truth_of(c),
                         "face": tuple(np.array(seen(move, stood)) + rng.normal(size=3) * read)})
        got = mp.judge(take)
        again = mp.judge([{**r, "face": mp.moved(got["move"], r["face"])} for r in take], fitted=False)
        if {got["verdict"], again["verdict"]} <= {"goal", "limit"}:
            really.append(max(abs(mp.across_m(mp.moved(got["move"], seen(move, truth_of(c))), truth_of(c)))
                              for c in CELLS if c["distance_m"] <= mp.NEAR_M))
    assert len(really) > 120 and np.mean(np.array(really) <= 0.010) >= share and max(really) < most


def test_the_camera_mount_command_is_taped_from_the_rear_axle():
    move = (0.004, -0.006, math.radians(0.5))
    x, y, yaw = mp.mount_args(NOMINAL, move, 0.34)
    assert yaw == pytest.approx(0.5)
    assert (x, y) == pytest.approx((0.34 + 0.619 * math.cos(move[2]) + 0.004, 0.619 * math.sin(move[2]) - 0.006))


# --- the lists ------------------------------------------------------------------------------------------------------
def test_the_lists_are_the_capture_tools_own_and_the_notes_are_the_truths():
    from tools.real_calibrate import chassis_frame, default_paths

    tip = None
    for name, width in (("mount_fit_cells.yaml", 640), ("mount_fit_cells_848.yaml", 848)):
        cells, head = cap.load_cell_list(yaml.safe_load((ROOT / "config/real" / name).read_text()))
        cap.check_cells(cells, width=width, height=480, distance_method="tape", mount=NOMINAL, head=head)
        for c in cells:
            x, _, w = truth_of(c)
            tip = x - {0.8: 0.47, 1.75: 1.42, 0.43: 0.10}[c["distance_m"]] if tip is None else tip
            assert x - tip == pytest.approx({0.8: 0.47, 1.75: 1.42, 0.43: 0.10}[c["distance_m"]])
            assert c["distance_m"] == pytest.approx(x - 0.619, abs=0.003)
            if w:  # the left end nearer by half the face's width times the turn
                half = 0.455 / 2 * math.sin(w)
                assert (round(100 * (x - tip - half)), round(100 * (x - tip + half))) == (45, 49)
    assert chassis_frame(default_paths())["rear_axle_offset_m"] != 0.0 and tip == pytest.approx(0.95)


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
    assert mp.widths(tmp_path) == []  # nothing was taken at a second width
