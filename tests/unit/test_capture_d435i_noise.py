# tests/unit/test_capture_d435i_noise.py
"""The parts of the D435i noise capture that run without a camera: frame checks and the saved record."""
import json

import numpy as np
import pytest
from PIL import Image

from tools import capture_d435i_noise as cap

SETUP = {"label": "wall_2m", "distance_m": 2.003, "distance_method": "laser rangefinder", "surface": "wall",
         "reference_flat": False, "roi": [200, 150, 440, 330], "notes": ""}
DEVICE = {"name": "Intel RealSense D435I", "serial_sha256": "ab", "firmware": "5.16", "sdk": "2.55",
          "depth_scale_m": 0.001, "stream": {"width": 640, "height": 480, "fps": 30, "format": "z16"},
          "intrinsics": {"fx": 385.0, "fy": 385.0, "ppx": 320.0, "ppy": 240.0, "model": "brown_conrady",
                         "coeffs": [0, 0, 0, 0, 0]},
          "options": {"visual_preset": 1, "enable_auto_exposure": 0, "exposure": 8500, "gain": 16,
                      "emitter_enabled": 1, "laser_power": 150}, "aligned_to_color": False,
          "post_processing": []}


def _frames(n=3):
    return [cap.Frame(np.full((480, 640), 2003 + i, np.uint16), 100 + i, 1000.0 + 33.3 * i, "global_time")
            for i in range(n)]


def test_the_record_keeps_raw_z16_and_every_setting(tmp_path):
    cap.write_capture(tmp_path / "wall_2m", _frames(), DEVICE, SETUP, warmup_s=300.0)
    meta = json.loads((tmp_path / "wall_2m" / "capture.json").read_text())
    assert meta["device"]["depth_scale_m"] == 0.001 and meta["setup"]["distance_m"] == 2.003
    assert [f["number"] for f in meta["frames"]] == [100, 101, 102] and meta["warmup_s"] == 300.0
    raw = np.asarray(Image.open(tmp_path / "wall_2m" / "z16_000000.png"))
    assert raw.dtype == np.uint16 and raw[0, 0] == 2003


def test_dropped_or_repeated_frames_are_reported():
    frames = _frames(4)
    frames[2] = frames[1]
    report = cap.frame_report(frames)
    assert report["repeated"] == 1 and report["gaps"] == [{"after": 101, "missing": 1}]


@pytest.mark.parametrize("change", [{"distance_m": None}, {"label": ""}, {"roi": [10, 10, 5, 20]}])
def test_the_setup_must_say_what_was_measured(change):
    with pytest.raises(ValueError):
        cap.check_setup({**SETUP, **change}, width=640, height=480)


def test_post_processing_must_be_off():
    with pytest.raises(ValueError, match="post-processing"):
        cap.write_capture("unused", _frames(), {**DEVICE, "post_processing": ["spatial"]}, SETUP, warmup_s=300.0)


# --- the device lock before the start (docs/design/2026-12-03-p3-calibrate-d435i-owner.md 2.1) -------------------------
class _FakeRs:
    """Just enough of pyrealsense2 to see the order: the device chosen, then the pipeline started on that serial."""

    def __init__(self, serial="SN7", *, start_ok=False, stop_ok=True, others=()):
        self.serial, self.events = serial, []
        self.serials = [serial, *others]  # connected devices, in query order
        self.start_ok, self.stop_ok = start_ok, stop_ok
        rs = self

        class Dev:
            def __init__(self, serial):
                self.sn = serial

            def get_info(self, key):
                return self.sn if key == "serial" else "x"

        class Ctx:
            def query_devices(self):
                return [Dev(s) for s in rs.serials]

        class Config:
            def enable_stream(self, *a):
                rs.events.append(("enable_stream",))

            def enable_device(self, serial):
                rs.events.append(("enable_device", serial))

        class Pipeline:
            def start(self, config):
                from forklift_core.sensors.device_lock import CameraBusy, DeviceLock

                try:
                    DeviceLock(rs.serial).acquire().release()
                    held = False
                except CameraBusy:
                    held = True
                rs.events.append(("start", held))
                if rs.start_ok:  # started; the capture body then breaks on the profile
                    return type("profile", (), {"get_device": lambda self: (_ for _ in ()).throw(
                        RuntimeError("capture broke"))})()
                raise RuntimeError("stop here")  # the rest of the capture needs a camera

            def stop(self):
                rs.events.append(("stop",))
                if not rs.stop_ok:
                    raise RuntimeError("stop failed")

        self.context, self.config, self.pipeline = Ctx, Config, Pipeline
        self.camera_info = type("ci", (), {"serial_number": "serial"})
        self.stream = type("st", (), {"depth": "depth"})
        self.format = type("fm", (), {"z16": "z16"})


def _args(serial=None):
    import argparse

    return argparse.Namespace(width=640, height=480, fps=30, color=False, serial=serial)


def test_the_capture_locks_the_serial_before_it_starts_that_device():
    from forklift_core.sensors.device_lock import CameraBusy, DeviceLock

    rs = _FakeRs()
    with pytest.raises(RuntimeError, match="stop here"):
        cap.capture(_args(), rs=rs)
    assert ("enable_device", "SN7") in rs.events
    assert ("start", True) in rs.events  # started under the lock, on the serial it locked
    DeviceLock("SN7").acquire().release()  # released once the pipeline is stopped
    held = DeviceLock("SN7").acquire()
    try:
        rs2 = _FakeRs()
        with pytest.raises(CameraBusy):
            cap.capture(_args(), rs=rs2)
        assert not any(e[0] == "start" for e in rs2.events)  # never started while another holds it
    finally:
        held.release()



def _locked(serial="SN7"):
    from forklift_core.sensors.device_lock import CameraBusy, DeviceLock

    try:
        DeviceLock(serial).acquire().release()
    except CameraBusy:
        return True
    return False


def test_several_cameras_without_a_serial_are_refused_before_any_lock_or_start():
    """Codex ⑤a r11 P2: the first device is not chosen blindly when more than one is connected."""
    rs = _FakeRs(others=("SN8",))
    with pytest.raises(RuntimeError, match="--serial"):
        cap.capture(_args(), rs=rs)
    assert rs.events == [] and not _locked("SN7") and not _locked("SN8")


def test_the_serial_given_is_the_device_locked_and_started():
    rs = _FakeRs("SN7", others=("SN8",))
    rs.serial = "SN8"  # the fake's start checks the lock of rs.serial
    with pytest.raises(RuntimeError, match="stop here"):
        cap.capture(_args(serial="SN8"), rs=rs)
    assert ("enable_device", "SN8") in rs.events and ("start", True) in rs.events  # SN8 held while it started
    assert not _locked("SN8") and not _locked("SN7")  # released after the clean stop; SN7 never taken


def test_a_serial_that_is_not_connected_is_refused():
    rs = _FakeRs("SN7")
    with pytest.raises(RuntimeError, match="SN9"):
        cap.capture(_args(serial="SN9"), rs=rs)
    assert rs.events == []


def test_a_start_that_fails_and_a_stop_that_fails_keep_the_lock():
    """Codex round 1 P2-1: a partial start then a failed stop may still stream -- the lock is not released."""
    with pytest.raises(RuntimeError):
        cap.capture(_args(), rs=_FakeRs(stop_ok=False))
    assert _locked()


def test_a_capture_that_fails_after_a_clean_stop_releases_the_lock():
    rs = _FakeRs(start_ok=True)
    with pytest.raises(RuntimeError, match="capture broke"):
        cap.capture(_args(), rs=rs)
    assert ("stop",) in rs.events and not _locked()


def test_a_capture_that_fails_and_a_stop_that_fails_keep_the_lock():
    with pytest.raises(RuntimeError):
        cap.capture(_args(), rs=_FakeRs(start_ok=True, stop_ok=False))
    assert _locked()


# body-mounted recognition captures (plan 2026-12-03-real-full-pipeline 3.12 P8a 2b)
MOUNT = {"xyz_m": [0.619, 0.0, 0.27], "rpy_rad": [0.0, 0.10, 0.0]}
TRUTH = {"x_m": 1.512, "y_m": -0.004, "yaw_deg": 1.5}


def _rgb_frames(n=2, shape=(480, 640, 3)):
    return [cap.Frame(np.full((480, 640), 1500, np.uint16), 10 + i, 500.0 + 33.3 * i, "global_time",
                      rgb=np.full(shape, 40 + i, np.uint8)) for i in range(n)]


def test_aligned_colour_mount_and_tape_truth_are_saved_with_the_depth(tmp_path):
    setup = {**SETUP, "label": "toy_1p50m", "surface": "pallet_front", "mount": MOUNT, "truth": TRUTH}
    cap.write_capture(tmp_path / "toy_1p50m", _rgb_frames(), {**DEVICE, "color_aligned_to_depth": True}, setup,
                      warmup_s=60.0)
    meta = json.loads((tmp_path / "toy_1p50m" / "capture.json").read_text())
    assert meta["setup"]["mount"] == MOUNT and meta["setup"]["truth"] == TRUTH
    assert [f["rgb_file"] for f in meta["frames"]] == ["rgb_000000.png", "rgb_000001.png"]
    rgb = np.asarray(Image.open(tmp_path / "toy_1p50m" / "rgb_000001.png"))
    assert rgb.shape == (480, 640, 3) and rgb[0, 0, 0] == 41


def test_colour_must_sit_on_the_depth_grid(tmp_path):
    with pytest.raises(ValueError, match="rgb"):
        cap.write_capture(tmp_path / "x", _rgb_frames(shape=(720, 1280, 3)), {**DEVICE, "color_aligned_to_depth": True},
                          SETUP, warmup_s=60.0)


def test_colour_on_some_frames_only_is_refused(tmp_path):
    frames = _rgb_frames() + _frames(1)
    with pytest.raises(ValueError, match="rgb"):
        cap.write_capture(tmp_path / "x", frames, {**DEVICE, "color_aligned_to_depth": True}, SETUP, warmup_s=60.0)


CELLS = [
    {"label": "toy_1p00m", "distance_m": 1.0, "surface": "pallet_front", "truth": {"x_m": 1.0, "y_m": 0.0,
                                                                                  "yaw_deg": 0.0}},
    {"label": "neg_empty_1p00m", "distance_m": 1.0, "surface": "floor"},
]


def test_cells_are_captured_on_one_open_camera_in_order(tmp_path):
    grabbed, prompts = [], []

    def grab(n):
        grabbed.append(n)
        return _rgb_frames(n)

    saved = cap.run_cells(CELLS, grab, tmp_path, {**DEVICE, "color_aligned_to_depth": True}, frames=2,
                          distance_method="tape", mount=MOUNT, warmup_s=60.0, prompt=prompts.append)
    assert grabbed == [2, 2]
    assert [p.name for p in saved] == ["toy_1p00m_640", "neg_empty_1p00m_640"]  # resolution suffix
    meta = json.loads((tmp_path / "toy_1p00m_640" / "capture.json").read_text())
    assert meta["setup"]["mount"] == MOUNT and meta["setup"]["truth"]["x_m"] == 1.0
    assert meta["setup"]["distance_method"] == "tape"
    assert "truth" not in json.loads((tmp_path / "neg_empty_1p00m_640" / "capture.json").read_text())["setup"]
    assert len(prompts) == 2 and "toy_1p00m" in prompts[0]


def test_the_cell_list_is_checked_before_any_frame(tmp_path):
    def grab(n):
        raise AssertionError("must not capture")

    bad = [{**CELLS[0]}, {"label": "toy_1p00m", "distance_m": 1.0, "surface": "pallet_front"}]
    with pytest.raises(ValueError, match="duplicate"):
        cap.run_cells(bad, grab, tmp_path, DEVICE, frames=2, distance_method="tape", mount=None, warmup_s=0.0,
                      prompt=lambda _: None)
    with pytest.raises(ValueError, match="unknown"):
        cap.run_cells([{**CELLS[1], "colour": "x"}], grab, tmp_path, DEVICE, frames=2, distance_method="tape",
                      mount=None, warmup_s=0.0, prompt=lambda _: None)


def test_the_pose_typed_at_the_prompt_is_the_cells_truth(tmp_path):
    # the pallet is placed again for each resolution pass: the operator types the pose measured this time
    answers = iter(["1.012 -0.004 1.5", ""])
    saved = cap.run_cells(CELLS, _rgb_frames, tmp_path, {**DEVICE, "color_aligned_to_depth": True}, frames=1,
                          distance_method="tape", mount=MOUNT, warmup_s=0.0, prompt=lambda _: next(answers))
    meta = json.loads((saved[0] / "capture.json").read_text())
    assert meta["setup"]["truth"] == {"x_m": 1.012, "y_m": -0.004, "yaw_deg": 1.5}


def test_a_typo_in_the_typed_pose_asks_again(tmp_path):
    answers = iter(["1.0 0.0", "1.0 0.0 nan", "1.0 0.0 0.0", ""])
    msgs = []

    def prompt(m):
        msgs.append(m)
        return next(answers)

    cap.run_cells(CELLS, _rgb_frames, tmp_path, DEVICE, frames=1, distance_method="tape", mount=MOUNT, warmup_s=0.0,
                  prompt=prompt)
    assert sum("x y yaw" in m for m in msgs) >= 2  # asked again after each bad answer


def test_a_rerun_skips_finished_cells_and_never_leaves_a_half_written_one(tmp_path):
    calls = []

    def grab(n):
        calls.append(n)
        if len(calls) == 2:
            raise RuntimeError("camera unplugged")
        return _rgb_frames(n)

    with pytest.raises(RuntimeError):
        cap.run_cells(CELLS, grab, tmp_path, DEVICE, frames=1, distance_method="tape", mount=MOUNT, warmup_s=0.0,
                      prompt=lambda _: "")
    assert (tmp_path / "toy_1p00m_640" / "capture.json").exists()
    assert not (tmp_path / "neg_empty_1p00m_640").exists()
    assert cap.pending_cells(CELLS, tmp_path, 640) == [CELLS[1]]
    calls.clear()
    cap.run_cells(CELLS, lambda n: calls.append(n) or _rgb_frames(n), tmp_path, DEVICE, frames=1,
                  distance_method="tape", mount=MOUNT, warmup_s=0.0, prompt=lambda _: "")
    assert calls == [1]  # only the missing cell
    assert (tmp_path / "neg_empty_1p00m_640" / "capture.json").exists()


def test_a_rerun_with_other_settings_is_refused_not_skipped(tmp_path):
    cap.run_cells(CELLS[:1], _rgb_frames, tmp_path, DEVICE, frames=1, distance_method="tape", mount=MOUNT,
                  warmup_s=0.0, prompt=lambda _: "")
    with pytest.raises(ValueError, match=r"toy_1p00m_640 \(frames\)"):
        cap.run_cells(CELLS, _rgb_frames, tmp_path, DEVICE, frames=2, distance_method="tape", mount=MOUNT,
                      warmup_s=0.0, prompt=lambda _: "")
    other = {"xyz_m": [0.5, 0.0, 0.3], "rpy_rad": [0.0, 0.1, 0.0]}
    with pytest.raises(ValueError, match="mount"):
        cap.pending_cells(CELLS, tmp_path, 640, frames=1, mount=other)
    assert cap.pending_cells(CELLS, tmp_path, 640, height=480, frames=1, mount=MOUNT,
                             distance_method="tape") == [CELLS[1]]


def test_zero_frames_is_refused(tmp_path):
    with pytest.raises(SystemExit):
        cap.main(["--out", str(tmp_path), "--distance-method", "tape", "--cells", str(tmp_path / "c.yaml"),
                  "--frames", "0"])


def test_a_write_that_fails_halfway_leaves_no_final_folder(tmp_path, monkeypatch):
    frames = _rgb_frames(2)
    real = cap._save_png
    seen = []

    def failing(img, path):
        seen.append(path)
        if len(seen) == 3:
            raise OSError("disk full")
        real(img, path)

    monkeypatch.setattr(cap, "_save_png", failing)
    with pytest.raises(OSError):
        cap.write_capture(tmp_path / "c", frames, DEVICE, SETUP, warmup_s=0.0)
    assert not (tmp_path / "c").exists()
    monkeypatch.setattr(cap, "_save_png", real)
    cap.write_capture(tmp_path / "c", frames, DEVICE, SETUP, warmup_s=0.0)  # the stale partial is replaced
    assert (tmp_path / "c" / "capture.json").exists()


def test_raw_colour_and_its_time_domain_are_saved_beside_the_aligned_one(tmp_path):
    f = cap.Frame(np.full((480, 640), 1500, np.uint16), 1, 10.0, "global_time", rgb=np.zeros((480, 640, 3), np.uint8),
                  rgb_timestamp_ms=12.5, rgb_domain="hardware_clock", rgb_raw=np.full((480, 640, 3), 7, np.uint8))
    cap.write_capture(tmp_path / "c", [f], {**DEVICE, "color_aligned_to_depth": True}, SETUP, warmup_s=0.0)
    row = json.loads((tmp_path / "c" / "capture.json").read_text())["frames"][0]
    assert row["rgb_domain"] == "hardware_clock" and row["rgb_raw_file"] == "rgb_raw_000000.png"
    assert np.asarray(Image.open(tmp_path / "c" / "rgb_raw_000000.png"))[0, 0, 0] == 7


def test_the_shipped_cell_list_is_row_0s_thirteen_cells():
    """P8b design 7: five B-C pairs (front 1.5->0.8, 2.0->0.5, yaw +-10 1.5->0.8, lateral +0.1 1.5->0.8) and three
    singles (30 face 0.8, shelf 1.0, legged stand 1.0); the recognition range once at the head."""
    import yaml

    from tools.recognition_rejudge import FACE

    raw = yaml.safe_load((cap.Path(cap.__file__).parents[1] / "config/real/bundled_pallet_capture_cells.yaml")
                         .read_text())
    cells, head = cap.load_cell_list(raw)
    cap.check_cells(cells, width=848, height=480, distance_method="tape", mount=MOUNT, head=head)
    assert len(cells) == 13
    kinds = [c["label"].split("_")[0] for c in cells]
    assert set(kinds) <= set(FACE) | {"wall"}  # the kinds the reproduction scripts read
    assert kinds.count("wall") == 2 and kinds.count("toy30") == 1
    pairs = {}
    for c in cells:
        if "pair_id" in c:
            pairs.setdefault(c["pair_id"], {})[c["role"]] = c["distance_m"]
    assert sorted(tuple(sorted(p.items())) for p in pairs.values()) == sorted(
        [(("B", 1.5), ("C", 0.8))] * 4 + [(("B", 2.0), ("C", 0.5))])
    assert head == {"centre": "lens_forward", "half_width_m": 0.15, "half_yaw_deg": 15.0, "b_distances_m": [1.5, 2.0]}


PAIR = [{"label": "toy_1p50m_front_B", "distance_m": 1.5, "surface": "pallet_front", "pair_id": "f", "role": "B"},
        {"label": "toy_0p80m_front_C", "distance_m": 0.8, "surface": "pallet_front", "pair_id": "f", "role": "C"}]
HEAD = {"centre": "lens_forward", "half_width_m": 0.15, "half_yaw_deg": 15.0, "b_distances_m": [1.5]}


def test_a_pair_records_the_range_on_b_and_the_taped_relative_pose_on_c(tmp_path):
    msgs = []
    answers = iter(["1.51 0.0 0.0", "0.81 0.0 0.0", "0.70 0.01 -0.5"])

    def prompt(m):
        msgs.append(m)
        return next(answers)

    saved = cap.run_cells(PAIR, _rgb_frames, tmp_path, DEVICE, frames=1, distance_method="tape", mount=MOUNT,
                          warmup_s=0.0, prompt=prompt, head=HEAD)
    b = json.loads((saved[0] / "capture.json").read_text())["setup"]
    c = json.loads((saved[1] / "capture.json").read_text())["setup"]
    assert b["pair"] == {"id": "f", "role": "B"}
    assert b["recognition_range"] == {"centre": "lens_forward", "distance_m": 1.5, "half_width_m": 0.15,
                                      "half_yaw_deg": 15.0}
    assert c["pair"] == {"id": "f", "role": "C", "b_label": "toy_1p50m_front_B",
                         "t_b_from_c": {"x_m": 0.70, "y_m": 0.01, "yaw_deg": -0.5}}
    assert "recognition_range" not in c and c["truth"]["x_m"] == 0.81
    assert len(msgs) == 3 and "B" in msgs[2] and "x y yaw" in msgs[2]


def test_a_c_cell_without_the_relative_pose_is_kept_and_says_so(tmp_path, capsys):
    answers = iter(["", "", ""])
    saved = cap.run_cells(PAIR, _rgb_frames, tmp_path, DEVICE, frames=1, distance_method="tape", mount=MOUNT,
                          warmup_s=0.0, prompt=lambda _: next(answers), head=HEAD)
    assert json.loads((saved[1] / "capture.json").read_text())["setup"]["pair"]["t_b_from_c"] is None
    assert "warning" in capsys.readouterr().out


def test_the_pair_rules_are_checked_before_any_frame():
    def check(cells, head=HEAD):
        cap.check_cells(cells, width=640, height=480, distance_method="tape", mount=MOUNT, head=head)

    check(PAIR)
    with pytest.raises(ValueError, match="pair"):
        check([PAIR[0]])  # a B without its C
    with pytest.raises(ValueError, match="pair"):
        check([PAIR[1], PAIR[0]])  # C listed before its B
    single = {"label": "wall_x", "distance_m": 1.0, "surface": "shelf"}
    with pytest.raises(ValueError, match="right after"):
        check([PAIR[0], single, PAIR[1]])  # another cell between: the pallet may have been moved
    with pytest.raises(ValueError, match="mount"):
        cap.check_cells(PAIR, width=640, height=480, distance_method="tape", mount=None, head=HEAD)
    with pytest.raises(ValueError, match="pair"):
        check([PAIR[0], {**PAIR[1], "distance_m": 1.6}])  # C not nearer than B
    with pytest.raises(ValueError, match="pair"):
        check([{**PAIR[0], "role": "A"}, PAIR[1]])
    with pytest.raises(ValueError, match="pair"):
        check([{k: v for k, v in PAIR[0].items() if k != "role"}, PAIR[1]])  # pair_id without role
    with pytest.raises(ValueError, match="pair"):
        check([{k: v for k, v in PAIR[0].items() if k != "pair_id"}, PAIR[1]])  # role without pair_id
    with pytest.raises(ValueError, match="recognition_range"):
        check(PAIR, head=None)  # a pair needs the range at the head
    with pytest.raises(ValueError, match="recognition_range"):
        check(PAIR, head={**HEAD, "b_distances_m": [2.0]})  # no range for this B distance
    with pytest.raises(ValueError, match="recognition_range"):
        check(PAIR, head={**HEAD, "half_width_m": -1})


def test_a_rerun_resumes_a_pair_at_c_only_on_a_matching_saved_b(tmp_path, capsys):
    # B saved by this list, C not yet: resume at C with a reminder
    setup_b = cap._cell_setup(PAIR[0], "tape", MOUNT, HEAD)  # noqa: SLF001
    cap.write_capture(tmp_path / "toy_1p50m_front_B_640", _rgb_frames(1), DEVICE, setup_b, warmup_s=0.0)
    todo = cap.pending_cells(PAIR, tmp_path, 640, height=480, frames=1, mount=MOUNT, distance_method="tape",
                             head=HEAD)
    assert [c["label"] for c in todo] == ["toy_0p80m_front_C"]
    answers = iter(["", "0.7 0 0"])
    cap.run_cells(PAIR, _rgb_frames, tmp_path, DEVICE, frames=1, distance_method="tape", mount=MOUNT, warmup_s=0.0,
                  prompt=lambda _: next(answers), head=HEAD)
    assert "resuming pair 'f'" in capsys.readouterr().out
    # a saved B without the pair fields (an older list) is not taken as this pair's half
    other = tmp_path / "o"
    plain = cap._cell_setup({k: v for k, v in PAIR[0].items() if k not in ("pair_id", "role")}, "tape", MOUNT)  # noqa: SLF001
    cap.write_capture(other / "toy_1p50m_front_B_640", _rgb_frames(1), DEVICE, plain, warmup_s=0.0)
    with pytest.raises(ValueError, match="pair"):
        cap.pending_cells(PAIR, other, 640, height=480, frames=1, mount=MOUNT, distance_method="tape", head=HEAD)
    # a saved C without its B (folder gone), or with a renamed B, or a moved C distance: never reused
    def save(root, cell, b_label=None):
        cap.write_capture(root / f"{cell['label']}_640", _rgb_frames(1), DEVICE,
                          cap._cell_setup(cell, "tape", MOUNT, HEAD, b_label), warmup_s=0.0)  # noqa: SLF001

    def refused(cells, root):
        with pytest.raises(ValueError) as e:
            cap.pending_cells(cells, root, 640, height=480, frames=1, mount=MOUNT, distance_method="tape", head=HEAD)
        return str(e.value)

    save(tmp_path / "lone", PAIR[1], "toy_1p50m_front_B")
    assert "C saved without its B" in refused(PAIR, tmp_path / "lone")
    renamed = [{**PAIR[0], "label": "toy_1p50m_front_B2"}, PAIR[1]]
    save(tmp_path / "ren", renamed[0])
    save(tmp_path / "ren", PAIR[1], "toy_1p50m_front_B")  # taped against the old B label
    got = refused(renamed, tmp_path / "ren")
    assert "toy_0p80m_front_C_640 (pair)" in got and "without its B" not in got
    moved = [PAIR[0], {**PAIR[1], "distance_m": 0.6}]
    save(tmp_path / "mov", PAIR[0])
    save(tmp_path / "mov", PAIR[1], "toy_1p50m_front_B")
    got = refused(moved, tmp_path / "mov")
    assert "toy_0p80m_front_C_640 (distance)" in got and "without its B" not in got


def test_the_old_plain_list_still_loads():
    cells, head = cap.load_cell_list(CELLS)
    assert cells == CELLS and head is None
    with pytest.raises(ValueError):
        cap.load_cell_list({"cells": CELLS, "extra": 1})


def test_batch_mode_refuses_single_capture_arguments_before_the_camera(tmp_path):
    cells = tmp_path / "cells.yaml"
    cells.write_text("- {label: a, distance_m: 1.0, surface: floor}\n")
    with pytest.raises(SystemExit):
        cap.main(["--out", str(tmp_path), "--cells", str(cells), "--distance-method", "tape", "--label", "x"])
    with pytest.raises(SystemExit):  # neither --cells nor the single-capture fields
        cap.main(["--out", str(tmp_path), "--distance-method", "tape"])


def test_colour_timestamps_are_kept_per_frame(tmp_path):
    frames = [cap.Frame(np.full((480, 640), 1500, np.uint16), 1, 10.0, "global_time",
                        rgb=np.zeros((480, 640, 3), np.uint8), rgb_timestamp_ms=12.5)]
    cap.write_capture(tmp_path / "c", frames, {**DEVICE, "color_aligned_to_depth": True}, SETUP, warmup_s=0.0)
    assert json.loads((tmp_path / "c" / "capture.json").read_text())["frames"][0]["rgb_timestamp_ms"] == 12.5


@pytest.mark.parametrize("change", [{"mount": {"xyz_m": [0.0, 0.27], "rpy_rad": [0, 0, 0]}},
                                    {"mount": {"xyz_m": [0.0, 0.0, 0.27]}},
                                    {"truth": {"x_m": 1.5, "y_m": float("nan"), "yaw_deg": 0.0}},
                                    {"truth": {"x_m": 1.5, "y_m": 0.0}}])
def test_a_stated_mount_or_truth_must_be_complete(change):
    with pytest.raises(ValueError):
        cap.check_setup({**SETUP, **change}, width=640, height=480)


def test_the_mount_comes_out_of_a_measured_depth_yaml_as_the_rejudge_reads_it(tmp_path):
    """The field types no mount numbers (the 640/848 comparison sheet): --mount-from inverts the rejudge's
    base<-optical = R(rpy) @ OPTICAL_TO_BODY on depth.yaml's measured camera-mount; unmeasured is refused."""
    import pytest
    import yaml

    from tools import recognition_rejudge as R

    xyz, rpy = [0.312, -0.021, 0.448], [0.012, 0.171, -0.034]
    t = np.eye(4)
    t[:3, :3] = R._rotation_rpy(*rpy) @ R.OPTICAL_TO_BODY  # noqa: SLF001
    t[:3, 3] = xyz
    path = tmp_path / "depth.yaml"
    measured = {"base_from_optical": t.tolist(), "rides_lift": True, "measured": True,
                "record": {"serial": "123456789012", "sha12": "abcdef012345"}}
    path.write_text(yaml.safe_dump({"mount": measured}))
    got_xyz, got_rpy, rides, serial = cap.mount_from_depth(path)
    assert got_xyz == pytest.approx(xyz, abs=1e-6) and got_rpy == pytest.approx(rpy, abs=1e-6) and rides is True
    assert serial == "123456789012"
    # the capture opens only the measured camera: another --serial is refused before anything opens
    with pytest.raises(SystemExit):
        cap.main(["--out", str(tmp_path / "o"), "--cells", "c.yaml", "--distance-method", "tape",
                  "--mount-from", str(path), "--serial", "999999999999"])
    path.write_text(yaml.safe_dump({"mount": {**measured, "record": {"serial": None, "sha12": None}}}))
    with pytest.raises(ValueError, match="names no camera"):
        cap.mount_from_depth(path)
    for mount in ({"base_from_optical": None, "measured": False}, {"base_from_optical": t.tolist(), "measured": False}):
        path.write_text(yaml.safe_dump({"mount": mount}))
        with pytest.raises(ValueError, match="not measured"):
            cap.mount_from_depth(path)
        with pytest.raises(SystemExit):
            cap.main(["--out", str(tmp_path / "o"), "--cells", "c.yaml", "--distance-method", "tape",
                      "--mount-from", str(path)])
    with pytest.raises(SystemExit):
        cap.main(["--out", str(tmp_path / "o"), "--cells", "c.yaml", "--distance-method", "tape",
                  "--mount-from", str(path), "--mount-xyz", "0", "0", "0", "--mount-rpy", "0", "0", "0"])
