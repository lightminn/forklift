"""The real survey build's mapping run without a mask (docs/plans/2026-12-03-real-survey-map.md 2.2 steps 4-5, PR-C2b):
the settings read once, the record checked against them, the choice sent to the mapping bridge one scan at a time with
each reply recorded, and the bundle written only when the run finished clean and every forced node is in the read-back
graph. The bridge and slam_toolbox are fakes here; the real stack runs on ws1 (deploy/slurm/real_survey_build.sbatch)."""

from __future__ import annotations

import hashlib
import json
import sys
from pathlib import Path

import numpy as np
import pytest

from tools import real_survey_build as rsb

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "tests" / "fixtures" / "survey"))
import make_survey as ms  # noqa: E402

VEHICLE = REPO / "config" / "real" / "vehicle.yaml"
LIDAR = ms.mr.LIDAR_YAML  # TEST ONLY: its mount is the fixture's


@pytest.fixture(scope="module")
def settings():
    return rsb.load_settings(VEHICLE, LIDAR)


def _header(settings):
    return {"lidar": {"sha256": settings.lidar_sha256}, "chassis_urdf": {"sha256": settings.chassis_sha256},
            "config": {"vehicle": {"calibration_id": settings.calibration_id}}}


def _survey(tmp_path, settings, **kw):
    folder = tmp_path / "hall-a_s1"
    folder.mkdir(parents=True, exist_ok=True)
    kw.setdefault("header", _header(settings))
    kw.setdefault("ok_marker", True)
    ms.write_survey(folder / "survey.jsonl", scan_lead_s=1.5, room=ms.ROOM, beams=90, **kw)
    return folder


def _drive(tmp_path, settings, folder, bridge=None, name="drive"):
    paths = rsb.survey_paths(folder)
    problems, records = rsb.check_records(paths, settings)
    assert problems == []
    return rsb.drive(rsb.make_inputs(paths, settings), bridge or FakeBridge(), tmp_path / name, records=records,
                     settings=settings)


class FakeBridge:
    """slam_toolbox's answers as the bridge gives them: start-up scans 2-4 skipped, every other processed (its pose the
    odometry sent), or ``failed`` / ``skipped`` where told."""

    def __init__(self, fail_at=None, skip=()):
        self.n = 0
        self.fail_at, self.skip = fail_at, set(skip)
        self.got = []

    def __call__(self, scan):
        from forklift_core.localization import slam_link

        self.n += 1
        self.got.append(scan)
        if self.n == self.fail_at:
            raise slam_link.SlamLinkFailure(f"scan {scan.scan_id}: slam_toolbox_stalled", "slam_toolbox_stalled")
        status = "skipped" if self.n in (2, 3, 4) or self.n in self.skip else "processed"
        return slam_link.Reply(scan.scan_id, scan.stamp_s, status, (0.0, 0.0, 0.0), self.n, 0.01)


def test_the_settings_are_read_once_and_give_the_bridges_laser(settings):
    from forklift_core.live.real_run import bridge_laser_xyz_yaw

    assert settings.lidar_sha256 == hashlib.sha256(LIDAR.read_bytes()).hexdigest()
    assert settings.laser_xyz_yaw == bridge_laser_xyz_yaw(settings.lidar_cfg, settings.rear_offset_m)
    assert settings.rear_offset_m > 0 and len(settings.calibration_id) == 16
    assert rsb.laser_arg(settings) == ",".join(repr(float(v)) for v in settings.laser_xyz_yaw)


def test_a_record_made_under_other_settings_is_not_built(tmp_path, settings):
    """The record's header names the lidar file, chassis URDF and calibration it was made with: the build uses those
    (a mount or gear changed since would place every scan wrongly)."""
    import hashlib

    ok = _survey(tmp_path, settings)
    problems, records = rsb.check_records(rsb.survey_paths(ok), settings)
    assert problems == [] and records == [
        {"name": "survey.jsonl", "sha256": hashlib.sha256((ok / "survey.jsonl").read_bytes()).hexdigest()}]
    other = _survey(tmp_path / "o", settings, header={"lidar": {"sha256": "0" * 64}})
    assert rsb.check_records(rsb.survey_paths(other), settings)[0] == [
        (0, "settings_lidar_file"), (0, "settings_chassis_urdf"), (0, "settings_vehicle_calibration")]


@pytest.mark.parametrize("over", [dict(ok_marker=False), dict(footer={"dropped": 1}), dict(footer={"ended": False})])
def test_a_record_that_did_not_close_cleanly_is_not_built(tmp_path, settings, over):
    """Codex C2b review P2 (plan 2.1): the build's input is a record its ``.ok`` names, with a clean footer -- a
    record whose marker never came (a failed sync) or that dropped a row is not one."""
    folder = _survey(tmp_path, settings, **over)
    assert rsb.check_records(rsb.survey_paths(folder), settings) == ([(0, "record_incomplete")], [])


def test_the_command_refuses_before_any_bridge_is_started(tmp_path, settings):
    """Codex C2b review P3 and P2: ``check`` runs before the bridge's container (a refused record never leaves it
    waiting on its socket), and the laser the bridge was given must be the settings' own."""
    folder = _survey(tmp_path, settings)
    args = ["--vehicle", str(VEHICLE), "--lidar", str(LIDAR)]
    assert rsb.main(["check", str(folder), "--laser=" + rsb.laser_arg(settings), *args]) == 0
    assert rsb.main(["check", str(folder), "--laser=0.0,0.0,0.3,0.0", *args]) == 2
    assert rsb.main(["drive", str(tmp_path / "no.sock"), str(folder), str(tmp_path / "d"),
                     "--laser=0.0,0.0,0.3,0.0", *args]) == 2
    assert json.loads((tmp_path / "d" / "drive.json").read_text())["problems"] == [[0, "laser_not_the_settings"]]
    bad = _survey(tmp_path / "b", settings, ok_marker=False)
    assert rsb.main(["check", str(bad), "--laser=" + rsb.laser_arg(settings), *args]) == 2


def test_the_supplement_is_the_folders_second_record(tmp_path, settings):
    folder = _survey(tmp_path, settings)
    assert rsb.survey_paths(folder) == [folder / "survey.jsonl"]
    ms.write_survey(folder / "survey_sup1.jsonl", supplement=True, t0_ns=ms.T0 + 60 * 10**9, header=_header(settings))
    assert rsb.survey_paths(folder) == [folder / "survey.jsonl", folder / "survey_sup1.jsonl"]


def test_the_drive_sends_the_choice_and_records_every_reply(tmp_path, settings):
    folder = _survey(tmp_path, settings)
    bridge = FakeBridge()
    out = _drive(tmp_path, settings, folder, bridge)
    rows = [json.loads(x) for x in (tmp_path / "drive" / "sends.jsonl").read_text().splitlines()]
    assert out["ok"] and out["complete"] and out["sent"] == len(rows) == bridge.n
    assert [r["status"] for r in rows[:5]] == ["processed", "skipped", "skipped", "skipped", "processed"]
    assert [r["scan_id"] for r in rows] == list(range(1, len(rows) + 1))
    forced = {f["role"]: f for f in out["forced"]}
    assert set(forced) == {"start", "mark_1", "mark_2", "mark_3", "end"}
    assert all(f["status"] == "processed" for f in forced.values())
    assert rows[-1]["roles"] == ["end"] and json.loads((tmp_path / "drive" / "drive.json").read_text()) == out
    assert out["records"] == rsb.check_records(rsb.survey_paths(folder), settings)[1]
    assert out["settings"] == rsb.settings_view(settings)
    # what went out is the scan the choice made: its odometry, stamp and ranges
    assert bridge.got[0].stamp_s == rows[0]["stamp_s"] and len(bridge.got[0].ranges_m) == 90


def test_a_failed_reply_ends_the_drive(tmp_path, settings):
    folder = _survey(tmp_path, settings)
    out = _drive(tmp_path, settings, folder, FakeBridge(fail_at=7))
    assert not out["ok"] and not out["complete"] and out["sent"] == 7
    assert out["failed"] == {"scan_id": 7, "reason": "slam_toolbox_stalled"}


def test_a_forced_node_slam_toolbox_did_not_process_fails_the_drive(tmp_path, settings):
    folder = _survey(tmp_path, settings)
    _drive(tmp_path, settings, folder, FakeBridge(), "d1")
    rows = [json.loads(x) for x in (tmp_path / "d1" / "sends.jsonl").read_text().splitlines()]
    k = next(i for i, r in enumerate(rows) if "mark_2" in r["roles"]) + 1
    out = _drive(tmp_path, settings, folder, FakeBridge(skip={k}), "d2")
    assert not out["ok"] and out["complete"] and (0, "mark_2_not_processed") in map(tuple, out["problems"])


def test_the_choices_problems_fail_the_drive_but_it_still_runs(tmp_path, settings):
    """A survey with a broken window still maps (the operator sees the map), but is not ok."""
    folder = _survey(tmp_path, settings, buttons={"mark_2": 10.0})  # two marks in one still
    out = _drive(tmp_path, settings, folder)
    assert out["complete"] and not out["ok"] and [0, "marks_share_a_still"] in out["problems"]


def test_an_end_that_is_not_still_fails_only_a_supplement(tmp_path, settings):
    """Codex C2b review P2 (plan 2.2-4): the end still blocks a supplement only -- the main drive alone still builds,
    its end problem reported apart."""
    folder = _survey(tmp_path, settings, buttons={"survey_end": 32.0})  # pressed while driving back
    out = _drive(tmp_path, settings, folder)
    assert out["ok"] and out["problems"] == [] and out["end_problems"] == [[0, "end_not_still"]]
    ms.write_survey(folder / "survey_sup1.jsonl", supplement=True, t0_ns=ms.T0 + 60 * 10**9, header=_header(settings),
                    ok_marker=True)
    out = _drive(tmp_path, settings, folder, name="d2")
    assert not out["ok"] and [0, "end_not_still"] in out["problems"] and [1, "supplement_unjoinable"] in out["problems"]


# --- the bundle -------------------------------------------------------------------------------------------------------
def _epoch(tmp_path, settings, *, drop_node=None, serialize="result=0\nserialize exit 0\n"):
    """A finished drive with a fake bridge's outputs and read-back: the graph's nodes are the processed scans."""
    folder = _survey(tmp_path, settings)
    _drive(tmp_path, settings, folder)
    rows = [json.loads(x) for x in (tmp_path / "drive" / "sends.jsonl").read_text().splitlines()]
    bridge, rb = tmp_path / "bridge", tmp_path / "readback"
    (bridge / "bundle").mkdir(parents=True)
    (bridge / "bundle" / "map.posegraph").write_bytes(b"graph")
    (bridge / "bundle" / "map.data").write_bytes(b"data")
    (bridge / "bridge_status.json").write_text(json.dumps({"ok": True, "pending": 0}))
    (bridge / "serialize.log").write_text(serialize)
    (tmp_path / "bridge_container_exit").write_text("0\n")
    (rb / "dump").mkdir(parents=True)
    cells = np.zeros((4, 5), np.uint8)
    (rb / "dump" / "grid.u8").write_bytes(cells.tobytes())
    (rb / "dump" / "graph.json").write_text(json.dumps({"width": 5, "height": 4, "origin": [-1.0, -2.0],
                                                        "resolution_m": 0.05, "scans": 3, "vertices": 3, "edges": 2}))
    np.savez(rb / "map.npz", data=rsb.ssb.karto_to_map(cells), origin=np.array([-1.0, -2.0, 0.0]), resolution_m=0.05)
    (rb / "map_grab.json").write_text(json.dumps({"settled": True}))
    (rb / "slam_toolbox_version.txt").write_text("2.8.5\n")
    done = [r for r in rows if r["status"] == "processed" and r["scan_id"] != drop_node]
    lines = ["unique_id,state_id,stamp_s,x,y,yaw,odom_x,odom_y,odom_yaw"]
    lines += [f"{i},{i},{r['stamp_s']!r},{r['odom'][0]},{r['odom'][1]},{r['odom'][2]},{r['odom'][0]},{r['odom'][1]},"
              f"{r['odom'][2]}" for i, r in enumerate(done)]
    (rb / "dump" / "nodes.csv").write_text("\n".join(lines) + "\n")
    return folder, rows


def _bundle(tmp_path, folder, settings, out=None):
    params = REPO / "ros2" / "src" / "forklift_bringup" / "config" / "slam_toolbox_real_survey.yaml"
    return rsb.bundle(survey=folder, drive_dir=tmp_path / "drive", bridge_dir=tmp_path / "bridge",
                      container_exit=tmp_path / "bridge_container_exit", readback=tmp_path / "readback",
                      slam_params=params, image="sha256:" + "b" * 64, settings=settings,
                      out=out or tmp_path / "bundle")


def test_a_clean_run_is_bundled_with_its_forced_nodes(tmp_path, settings):
    folder, rows = _epoch(tmp_path, settings)
    report = _bundle(tmp_path, folder, settings)
    assert report["ok"] and report["bundle_written"]
    man = json.loads((tmp_path / "bundle" / "manifest.json").read_text())
    assert man["format"] == "slam_map_bundle/1" and man["map_id"] == report["map_id"]
    assert set(man["files"]) == {"map.posegraph", "map.data", "grid.npz"}
    assert man["survey"]["records"][0]["sha256"] == hashlib.sha256((folder / "survey.jsonl").read_bytes()).hexdigest()
    assert man["settings"] == {"lidar_sha256": settings.lidar_sha256, "chassis_sha256": settings.chassis_sha256,
                               "calibration_id": settings.calibration_id,
                               "laser_xyz_yaw": list(settings.laser_xyz_yaw)}
    forced = report["forced"]["nodes"]
    assert set(forced) == {"start", "mark_1", "mark_2", "mark_3", "end"}
    end = next(r for r in rows if "end" in r["roles"])
    assert forced["end"]["stamp_s"] == end["stamp_s"] and forced["end"]["graph_pose"] == pytest.approx(end["odom"])
    assert report["frame"] == "odometry_from_site_start_unfitted"  # the site fit is the next PR's (plan 2.2-6)


@pytest.mark.parametrize("case", ["missing_forced_node", "not_serialized", "drive_incomplete", "records_changed",
                                  "settings_changed"])
def test_no_bundle_unless_the_run_and_its_graph_are_whole(tmp_path, settings, case):
    """Besides the run itself, Codex C2b review P2: the manifest names what was mapped -- a supplement added after the
    drive, or settings other than those the drive used, are no bundle of this run."""
    import dataclasses

    if case == "missing_forced_node":
        folder, rows = _epoch(tmp_path, settings, drop_node=None)
        mark = next(r for r in rows if "mark_1" in r["roles"])
        nodes = tmp_path / "readback" / "dump" / "nodes.csv"
        nodes.write_text("\n".join(x for x in nodes.read_text().splitlines() if repr(mark["stamp_s"]) not in x) + "\n")
    elif case == "not_serialized":
        folder, _ = _epoch(tmp_path, settings, serialize="result=1\nserialize exit 0\n")
    elif case == "drive_incomplete":
        folder, _ = _epoch(tmp_path, settings)
        d = json.loads((tmp_path / "drive" / "drive.json").read_text())
        (tmp_path / "drive" / "drive.json").write_text(json.dumps({**d, "complete": False, "ok": False}))
    elif case == "records_changed":
        folder, _ = _epoch(tmp_path, settings)
        ms.write_survey(folder / "survey_sup1.jsonl", supplement=True, t0_ns=ms.T0 + 60 * 10**9,
                        header=_header(settings), ok_marker=True)
    else:
        folder, _ = _epoch(tmp_path, settings)
        settings = dataclasses.replace(settings, laser_xyz_yaw=(0.0, 0.0, 0.3, 0.0))
    report = _bundle(tmp_path, folder, settings)
    assert not report["ok"] and not report["bundle_written"] and not (tmp_path / "bundle").exists()


def test_an_existing_bundle_is_never_replaced(tmp_path, settings):
    """Codex C2b review P2: a bundle folder that exists (a candidate) is left as it is; a new one appears whole or
    not at all."""
    folder, _ = _epoch(tmp_path, settings)
    old = tmp_path / "bundle"
    old.mkdir()
    (old / "manifest.json").write_text("{}")
    report = _bundle(tmp_path, folder, settings)
    assert not report["ok"] and report["out_exists"] and (old / "manifest.json").read_text() == "{}"
    report = _bundle(tmp_path, folder, settings, out=tmp_path / "bundle2")
    assert report["ok"] and sorted(p.name for p in (tmp_path / "bundle2").iterdir()) == [
        "grid.npz", "manifest.json", "map.data", "map.posegraph"]
    assert not [p for p in tmp_path.iterdir() if p.name.startswith(".bundle2")]


def test_the_drive_sends_the_copies_it_hashed(tmp_path, settings, monkeypatch):
    """Codex C2b review 2 P2: the drive copies the records into its folder, hashes the copies and sends from them --
    a record changed in the survey folder once the drive started is not what was sent, and drive.json names the
    bytes that were (the bundle then sees the folder's change as records_changed)."""
    from forklift_core.localization import slam_link

    folder = _survey(tmp_path, settings)
    original = (folder / "survey.jsonl").read_bytes()
    sent = []

    class Client:
        def __init__(self, path, timeout_s):
            self.bridge = FakeBridge()
            (folder / "survey.jsonl").write_bytes(original + b"\n")  # changed after the copy

        def exchange(self, scan):
            sent.append(scan.scan_id)
            return self.bridge(scan)

        def close(self):
            pass

    monkeypatch.setattr(slam_link, "SlamLinkClient", Client)
    sock = tmp_path / "slam.sock"
    sock.touch()
    out = tmp_path / "drive"
    assert rsb.main(["drive", str(sock), str(folder), str(out), "--laser=" + rsb.laser_arg(settings),
                     "--vehicle", str(VEHICLE), "--lidar", str(LIDAR)]) == 0
    d = json.loads((out / "drive.json").read_text())
    assert d["ok"] and d["sent"] == len(sent) > 0
    assert d["records"] == [{"name": "survey.jsonl", "sha256": hashlib.sha256(original).hexdigest()}]
    assert (out / "records" / "survey.jsonl").read_bytes() == original
    assert (out / "records" / "survey.jsonl.ok").exists()
    assert rsb.check_records(rsb.survey_paths(folder), settings)[0] == [(0, "record_incomplete")]


def test_a_report_that_exists_is_never_replaced(tmp_path, settings):
    """Codex C2b review 2 P2: running ``bundle`` again with the same report leaves the first one (and its bundle)."""
    folder, _ = _epoch(tmp_path, settings)
    params = REPO / "ros2" / "src" / "forklift_bringup" / "config" / "slam_toolbox_real_survey.yaml"
    args = ["bundle", str(folder), "--drive", str(tmp_path / "drive"), "--bridge", str(tmp_path / "bridge"),
            "--container-exit", str(tmp_path / "bridge_container_exit"), "--readback", str(tmp_path / "readback"),
            "--slam-params", str(params), "--vehicle", str(VEHICLE), "--lidar", str(LIDAR),
            "--out", str(tmp_path / "bundle"), "--report", str(tmp_path / "report.json")]
    assert rsb.main(args) == 0
    first = (tmp_path / "report.json").read_text()
    assert json.loads(first)["ok"]
    assert rsb.main(args) == 2
    assert (tmp_path / "report.json").read_text() == first


def _bundle_args(tmp_path, folder):
    params = REPO / "ros2" / "src" / "forklift_bringup" / "config" / "slam_toolbox_real_survey.yaml"
    return ["bundle", str(folder), "--drive", str(tmp_path / "drive"), "--bridge", str(tmp_path / "bridge"),
            "--container-exit", str(tmp_path / "bridge_container_exit"), "--readback", str(tmp_path / "readback"),
            "--slam-params", str(params), "--vehicle", str(VEHICLE), "--lidar", str(LIDAR),
            "--out", str(tmp_path / "bundle"), "--report", str(tmp_path / "report.json")]


def test_a_report_that_appears_meanwhile_is_not_replaced(tmp_path, settings, monkeypatch):
    """Codex C2b reviews 3-5: two runs naming one report -- the one that finds it taken leaves it, and the bundle it
    published still says what it is (its manifest carries the verdict)."""
    folder, _ = _epoch(tmp_path, settings)
    real = rsb._write_bundle

    def racing(*args, **kw):
        (tmp_path / "report.json").write_text("other")
        return real(*args, **kw)

    monkeypatch.setattr(rsb, "_write_bundle", racing)
    assert rsb.main(_bundle_args(tmp_path, folder)) == 2
    assert (tmp_path / "report.json").read_text() == "other"
    manifest = json.loads((tmp_path / "bundle" / "manifest.json").read_text())
    assert manifest["build"] == {"ok": True, "drive_ok": True, "forced_missing": [], "end_problems": []}
    assert not [p for p in tmp_path.iterdir() if p.name.startswith(".")]


def test_a_report_that_cannot_be_written_publishes_no_bundle(tmp_path, settings, monkeypatch):
    """Codex C2b reviews 4-5: the report is written whole (synced, closed) before the bundle is published, so a full
    disk while writing it leaves neither, and the same command can run again."""
    folder, _ = _epoch(tmp_path, settings)
    real_dumps = json.dumps

    def full_disk(obj, **kw):
        if isinstance(obj, dict) and "bundle_written" in obj:
            raise OSError(28, "No space left on device")
        return real_dumps(obj, **kw)

    monkeypatch.setattr(rsb.json, "dumps", full_disk)
    with pytest.raises(OSError):
        rsb.main(_bundle_args(tmp_path, folder))
    assert not (tmp_path / "bundle").exists() and not (tmp_path / "report.json").exists()
    assert not [p for p in tmp_path.iterdir() if p.name.startswith(".")]
    monkeypatch.setattr(rsb.json, "dumps", real_dumps)
    assert rsb.main(_bundle_args(tmp_path, folder)) == 0
    assert json.loads((tmp_path / "report.json").read_text())["ok"]


def test_a_report_inside_the_bundle_is_refused(tmp_path, settings):
    """Codex C2b review 6 P3: the report beside the bundle, never in it (the bundle's folder must not exist)."""
    folder, _ = _epoch(tmp_path, settings)
    args = _bundle_args(tmp_path, folder)
    args[args.index("--report") + 1] = str(tmp_path / "bundle" / "report.json")
    assert rsb.main(args) == 2
    assert not (tmp_path / "bundle").exists()


def test_a_drive_that_cannot_copy_its_records_refuses_before_connecting(tmp_path, settings):
    """Codex C2b review 3 P3: a record gone (or a full disk) between the check and the drive is a refusal (exit 2,
    no connection), so the batch does not wait on the bridge."""
    folder = tmp_path / "gone"
    folder.mkdir()
    out = tmp_path / "drive"
    assert rsb.main(["drive", str(tmp_path / "no.sock"), str(folder), str(out), "--laser=" + rsb.laser_arg(settings),
                     "--vehicle", str(VEHICLE), "--lidar", str(LIDAR)]) == 2
    assert json.loads((out / "drive.json").read_text())["problems"][0][1] == "records_unreadable"
