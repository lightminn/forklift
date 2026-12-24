"""The real survey build's mapping run without a mask (docs/plans/2026-12-03-real-survey-map.md 2.2 steps 4-5, PR-C2b):
the settings read once, the record checked against them, the choice sent to the mapping bridge one scan at a time with
each reply recorded, and the bundle written only when the run finished clean and every forced node is in the read-back
graph. The bridge and slam_toolbox are fakes here; the real stack runs on ws1 (deploy/slurm/real_survey_build.sbatch)."""

from __future__ import annotations

import dataclasses
import hashlib
import json
import math
import shutil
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


SITE_RECORD = REPO / "config" / "real" / "site" / "example_site_record.yaml"
SITE_SHA = hashlib.sha256(SITE_RECORD.read_bytes()).hexdigest()


def _survey(tmp_path, settings, **kw):
    """A survey folder as the recorder leaves it: the site record copied beside the record, its hash in the header,
    each press naming its mark (``mark_ids``)."""
    folder = tmp_path / "hall-a_s1"
    folder.mkdir(parents=True, exist_ok=True)
    kw.setdefault("header", {**_header(settings),
                             "survey": {"name": "hall-a", "drive": 1, "site_record_sha256": SITE_SHA}})
    kw.setdefault("ok_marker", True)
    ms.write_survey(folder / "survey.jsonl", scan_lead_s=1.5, room=ms.ROOM, beams=90, **kw)
    (folder / "site_record.yaml").write_bytes(SITE_RECORD.read_bytes())
    return folder


def _drive(tmp_path, settings, folder, bridge=None, name="drive", fit=None, pass_id=None):
    """``fit``: ``(fit path, first report path)`` for a second mapping."""
    paths = rsb.survey_paths(folder)
    problems, records = rsb.check_records(paths, settings)
    assert problems == []
    if fit is not None:
        fit, why = rsb.read_fit(fit[0], records=records, settings=settings, first_report=fit[1],
                                site_record=folder / "site_record.yaml")
        assert why is None
    origin = fit["origin_rear"] if fit else (0.0, 0.0, 0.0)
    return rsb.drive(rsb.make_inputs(paths, settings, origin_rear=origin), bridge or FakeBridge(), tmp_path / name,
                     records=records, settings=settings, fit=fit, pass_id=pass_id)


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


@pytest.mark.parametrize("case, why", [(("M1", "M1", "M3"), None), ((None, None, None), None), ("index_twice", None),
                                       ("no_site_record", "site_record_unreadable"),
                                       ("site_record_edited", "site_record_changed")])
def test_a_survey_of_another_site_record_is_refused_before_any_bridge(tmp_path, settings, case, why):
    """Codex C2c review 2 P3: the site record is the one the record was made with -- else ``check`` refuses before the
    first container. Marks that do not name each of its marks once are the fit's warning (keep-going audit B4)."""
    folder = _survey(tmp_path, settings, mark_ids=case if isinstance(case, tuple) else ("M1", "M2", "M3"))
    if case == "index_twice":
        rows = (folder / "survey.jsonl").read_text().splitlines()
        rows = [r.replace('"index": 3', '"index": 2') for r in rows]
        (folder / "survey.jsonl").write_text("\n".join(rows) + "\n")
        ok = hashlib.sha256((folder / "survey.jsonl").read_bytes()).hexdigest()
        (folder / "survey.jsonl.ok").write_text(ok + "\n")  # a record that closed cleanly with these rows
    elif case == "no_site_record":
        (folder / "site_record.yaml").unlink()
    elif case == "site_record_edited":
        (folder / "site_record.yaml").write_bytes(SITE_RECORD.read_bytes() + b"# edited\n")
    rc = rsb.main(["check", str(folder), "--laser=" + rsb.laser_arg(settings), "--vehicle", str(VEHICLE), "--lidar",
                   str(LIDAR)])
    assert rc == (2 if why else 0)
    assert [p[1] for p in rsb.check_site(folder)] == ([why] if why else [])


def test_the_supplement_is_the_folders_second_record(tmp_path, settings):
    folder = _survey(tmp_path, settings)
    assert rsb.survey_paths(folder) == [folder / "survey.jsonl"]
    ms.write_survey(folder / "survey_sup1.jsonl", supplement=True, t0_ns=ms.T0 + 60 * 10**9, header=_sup_header(settings))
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
    assert out["sends_sha256"] == hashlib.sha256((tmp_path / "drive" / "sends.jsonl").read_bytes()).hexdigest()
    assert out["records"] == rsb.check_records(rsb.survey_paths(folder), settings)[1]
    assert out["settings"] == rsb.settings_view(settings)
    # what went out is the scan the choice made: its odometry, stamp and ranges
    assert bridge.got[0].stamp_s == rows[0]["stamp_s"] and len(bridge.got[0].ranges_m) == 90


def test_a_failed_reply_ends_the_drive(tmp_path, settings):
    folder = _survey(tmp_path, settings)
    out = _drive(tmp_path, settings, folder, FakeBridge(fail_at=7))
    assert not out["ok"] and not out["complete"] and out["sent"] == 7
    assert out["failed"] == {"scan_id": 7, "reason": "slam_toolbox_stalled"}
    assert out["sends_sha256"] == hashlib.sha256((tmp_path / "drive" / "sends.jsonl").read_bytes()).hexdigest()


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
    ms.write_survey(folder / "survey_sup1.jsonl", supplement=True, t0_ns=ms.T0 + 60 * 10**9, header=_sup_header(settings),
                    ok_marker=True)
    out = _drive(tmp_path, settings, folder, name="d2")
    assert not out["ok"] and [0, "end_not_still"] in out["problems"] and [1, "supplement_unjoinable"] in out["problems"]


# --- the bundle -------------------------------------------------------------------------------------------------------
def _epoch(tmp_path, settings, *, drop_node=None, serialize="result=0\nserialize exit 0\n", folder=None, fit=None,
           pass_id="p" * 32):
    """A finished drive with a fake bridge's outputs and read-back: the graph's nodes are the processed scans; the
    bridge, the drive and the read-back name one pass token, as the sbatch's containers do."""
    folder = folder or _survey(tmp_path, settings)
    _drive(tmp_path, settings, folder, fit=fit, pass_id=pass_id)
    rows = [json.loads(x) for x in (tmp_path / "drive" / "sends.jsonl").read_text().splitlines()]
    bridge, rb = tmp_path / "bridge", tmp_path / "readback"
    (bridge / "bundle").mkdir(parents=True)
    (bridge / "bundle" / "map.posegraph").write_bytes(b"graph")
    (bridge / "bundle" / "map.data").write_bytes(b"data")
    (rb / "dump").mkdir(parents=True)
    (bridge / "pass_id").write_text(pass_id + "\n")
    (rb / "pass_id").write_text(pass_id + "\n")
    (rb / "input_sha256.txt").write_text("".join(f"{hashlib.sha256(b).hexdigest()}  /bundle/map.{ext}\n"
                                                 for b, ext in ((b"graph", "posegraph"), (b"data", "data"))))
    (bridge / "bridge_status.json").write_text(json.dumps({"ok": True, "pending": 0}))
    (bridge / "serialize.log").write_text(serialize)
    (tmp_path / "bridge_container_exit").write_text("0\n")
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
    _rehash_dump(tmp_path)
    return folder, rows


def _rehash_dump(tmp_path):
    """``dump_sha256.txt`` as the read-back container writes it right after the dumper (sha256sum of the three)."""
    dump = tmp_path / "readback" / "dump"
    (tmp_path / "readback" / "dump_sha256.txt").write_text(
        "".join(f"{hashlib.sha256((dump / n).read_bytes()).hexdigest()}  /out/dump/{n}\n"
                for n in ("nodes.csv", "graph.json", "grid.u8")))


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
    # the pass's own files, by hash: what the erase check reads back (C3c-2 Codex rounds 3-4)
    files = {k: hashlib.sha256((tmp_path / k).read_bytes()).hexdigest()
             for k in ("drive/sends.jsonl", "drive/drive.json", "readback/dump/nodes.csv")}
    assert report["pass_files"] == man["pass_files"] == files and report["pass_files_changed"] == []
    assert report["mask_sha256"] is None and man["mask_sha256"] is None
    end = next(r for r in rows if "end" in r["roles"])
    assert forced["end"]["stamp_s"] == end["stamp_s"] and forced["end"]["graph_pose"] == pytest.approx(end["odom"])
    assert report["frame"] == "odometry_from_site_start_unfitted" and report["fit"] is None  # a first mapping
    assert report["records"] == man["survey"]["records"] and report["settings"] == rsb.settings_view(settings)


@pytest.mark.parametrize("what", ["one_break", "many", "no_start_node", "not_complete"])
def test_a_map_that_came_out_is_used_with_the_drives_problems_told(tmp_path, settings, what):
    """Keep-going audit B1: one STATE gap in the whole drive (``odometry_break``) and the build stopped at its first
    pass, the map written and unused. Without the start's node, or on a drive cut short, it still does."""
    folder, _ = _epoch(tmp_path, settings)
    path = tmp_path / "drive" / "drive.json"
    d = json.loads(path.read_text())
    d.update(ok=False, problems=[[0, "odometry_break"]])
    if what == "many":
        d.update(problems=[[0, "odometry_break"], [0, "start_moved"], [0, "startup_not_still"], [0, "mark_2_not_still"]],
                 unexpected_status=[7])
    elif what == "not_complete":
        d["complete"] = False
    path.write_text(json.dumps(d))
    if what == "no_start_node":
        s = tmp_path / "drive" / "sends.jsonl"
        s.write_text(s.read_text().replace('"start"', '"keyframe"'))
        path.write_text(json.dumps({**d, "sends_sha256": hashlib.sha256(s.read_bytes()).hexdigest()}))
    report = _bundle(tmp_path, folder, settings)
    good = what in ("one_break", "many")
    assert report["ok"] is good, report["finalize"]
    if good:
        man = json.loads((tmp_path / "bundle" / "manifest.json").read_text())
        assert report["bundle_written"] and man["build"]["ok"] and man["build"]["problems"] == report["problems"]
    assert report["problems"] == (["odometry_break"] if what != "many" else [
        "odometry_break", "start_moved", "startup_not_still", "mark_2_not_still", "unexpected_status"])


@pytest.mark.parametrize("why, good", [("odometry_break", True), ("supplement_unjoinable", False)])
def test_a_supplement_build_goes_on_with_a_gap_and_stops_when_it_could_not_be_placed(tmp_path, settings, why, good):
    """A gap of the main record, taken in its own build, does not fail the supplement drive made after it (Codex)."""
    folder = _survey(tmp_path, settings)
    ms.write_survey(folder / "survey_sup1.jsonl", supplement=True, t0_ns=ms.T0 + 60 * 10**9, header=_sup_header(settings),
                    ok_marker=True)
    _epoch(tmp_path, settings, folder=folder)
    path = tmp_path / "drive" / "drive.json"
    d = json.loads(path.read_text())
    d.update(ok=False, problems=[[0 if good else 1, why]])
    path.write_text(json.dumps(d))
    report = _bundle(tmp_path, folder, settings)
    assert len(d["records"]) == 2 and not report["records_changed"] and report["bundle_written"], report["finalize"]
    assert report["ok"] is good and report["problems"] == [why]


def test_a_first_scan_of_after_the_truck_drove_on_does_not_move_the_start(tmp_path, settings):
    """Codex: no scan in the start's still and the first one 0.3 m on -- that node is the graph's, the T stays where
    the truck stood at the button."""
    nodes = {k: np.array(v) for k, v in {"unique_id": [0], "stamp_s": [5.0], "x": [1.0], "y": [2.0], "yaw": [np.pi / 2]}.items()}
    row = {"scan_id": 1, "stamp_s": 5.0, "record": 0, "roles": ["start"], "status": "processed", "odom": [0.3, 0.0, 0.0]}
    at = rsb._forced_nodes(nodes, [row])["nodes"]["start"]
    assert at["graph_pose"] == [1.0, 2.0, np.pi / 2]
    at = rsb._forced_nodes(nodes, [{**row, "start_odom": [0.0, 0.0, 0.0]}])["nodes"]["start"]
    assert at["graph_pose"] == pytest.approx([1.0, 1.7, np.pi / 2]) and at["odom"] == [0.0, 0.0, 0.0]
    assert at["node_pose"] == [1.0, 2.0, np.pi / 2]


@pytest.mark.parametrize("what", ["no_end", "torn", "dropped"])
def test_a_record_cut_short_is_built_up_to_there(tmp_path, settings, what):
    """Keep-going audit B1: the console killed on the way (no end, a torn last line) or a row dropped: ``finish_cut``
    ends it, the original stays, and the drive goes through with ``record_cut`` told."""
    from forklift_core.live import survey_record as sv

    folder = _survey(tmp_path, settings)
    path = folder / "survey.jsonl"
    path.with_name("survey.jsonl.ok").unlink()
    lines = path.read_bytes().splitlines(keepends=True)
    rows = [json.loads(x) for x in lines]
    end = next(i for i, r in enumerate(rows) if r["t"] == "survey_end")
    if what == "dropped":
        left = b"".join(lines[:-1]) + (json.dumps({**rows[-1], "dropped": 3}) + "\n").encode()
    else:
        left = b"".join(lines[:end - 5]) + (lines[end - 5][:20] if what == "torn" else b"")
    path.write_bytes(left)
    assert sv.survey_complete(path) is None and sv.closed(path) is (what == "dropped")
    cut = sv.finish_cut(folder)
    assert cut["end_added"] is (what != "dropped") and cut["torn"] == (what == "torn")
    assert (folder / sv.CUT_NAME).read_bytes() == left and sv.survey_complete(path) is not None
    assert sv.finish_cut(folder) is None  # once
    rep = _drive(tmp_path, settings, folder)
    assert rep["complete"] and [0, "record_cut"] in rep["problems"], rep["problems"]
    assert "start" in {f["role"] for f in rep["forced"]}


def test_a_survey_with_problems_is_registrable_with_a_warning_that_names_them(tmp_path, settings):
    folder, fit, final = _report_parts(tmp_path, settings)
    final["problems"] = ["odometry_break", "start_moved"]
    (tmp_path / "final.json").write_text(json.dumps(final))
    rc, rep = _write_report(tmp_path, folder, fit, final)
    assert rc == 1 and rep["registrable"] and rep["refusals"] == [] and rep["reasons"] == ["survey_problems"]
    assert rep["warnings"] == [{"what": "survey_problems", "source": "survey", "reasons": ["odometry_break", "start_moved"]}]


def test_a_second_mapping_is_bundled_as_site_fitted_with_its_fit(tmp_path, settings):
    """Codex C2c review 1 P2: the final report and manifest name the fit the drive placed the start with."""
    folder, _ = _epoch(tmp_path, settings)
    d = json.loads((tmp_path / "drive" / "drive.json").read_text())
    d["fit"] = {"origin_rear": [0.03, 0.0, 0.01], "sha256": "f" * 64}
    (tmp_path / "drive" / "drive.json").write_text(json.dumps(d))
    report = _bundle(tmp_path, folder, settings)
    assert report["ok"] and report["frame"] == "site_fitted" and report["fit"] == d["fit"]
    assert json.loads((tmp_path / "bundle" / "manifest.json").read_text())["frame"] == "site_fitted"


def test_the_bundle_summary_line_names_the_fit(tmp_path, settings, capsys):
    """The job log's one line: a second mapping's fit is shown by its sha256 (ws1 23710 printed ``"fit": null`` for a
    report that carried it, a dict without ``ok``)."""
    folder, _ = _epoch(tmp_path, settings)
    d = json.loads((tmp_path / "drive" / "drive.json").read_text())
    d["fit"] = {"origin_rear": [0.03, 0.0, 0.01], "sha256": "f" * 64}
    (tmp_path / "drive" / "drive.json").write_text(json.dumps(d))
    assert rsb.main(_bundle_args(tmp_path, folder)) == 0
    line = json.loads(capsys.readouterr().out.strip().splitlines()[-1])
    assert line["frame"] == "site_fitted" and line["fit"] == "f" * 64 and line["ok"] is True


@pytest.mark.parametrize("case", ["missing_forced_node", "not_serialized", "drive_incomplete", "records_changed",
                                  "settings_changed", "graph_of_another_pass", "readback_of_other_files",
                                  "bridge_of_another_pass", "nan_odometry"])
def test_no_bundle_unless_the_run_and_its_graph_are_whole(tmp_path, settings, case):
    """Besides the run itself, Codex C2b review P2: the manifest names what was mapped -- a supplement added after the
    drive, or settings other than those the drive used, are no bundle of this run."""
    import dataclasses

    if case == "missing_forced_node":
        folder, rows = _epoch(tmp_path, settings, drop_node=None)
        mark = next(r for r in rows if "mark_1" in r["roles"])
        nodes = tmp_path / "readback" / "dump" / "nodes.csv"
        nodes.write_text("\n".join(x for x in nodes.read_text().splitlines() if repr(mark["stamp_s"]) not in x) + "\n")
        _rehash_dump(tmp_path)
    elif case == "not_serialized":
        folder, _ = _epoch(tmp_path, settings, serialize="result=1\nserialize exit 0\n")
    elif case == "drive_incomplete":
        folder, _ = _epoch(tmp_path, settings)
        d = json.loads((tmp_path / "drive" / "drive.json").read_text())
        (tmp_path / "drive" / "drive.json").write_text(json.dumps({**d, "complete": False, "ok": False}))
    elif case == "graph_of_another_pass":
        # Codex C2c review 2 P2: the same record mapped on another start -- its stamps match, its odometry does not
        folder, _ = _epoch(tmp_path, settings)
        nodes = tmp_path / "readback" / "dump" / "nodes.csv"
        head, *lines = nodes.read_text().splitlines()
        moved = [",".join(c if i != 6 else repr(float(c) + 0.03) for i, c in enumerate(x.split(","))) for x in lines]
        nodes.write_text("\n".join([head, *moved]) + "\n")
        _rehash_dump(tmp_path)
    elif case == "bridge_of_another_pass":
        # Codex C2c review 3 P2: with no correction two passes send the same odometry -- the token tells them apart
        folder, _ = _epoch(tmp_path, settings)
        (tmp_path / "bridge" / "pass_id").write_text("q" * 32 + "\n")
    elif case == "nan_odometry":
        folder, _ = _epoch(tmp_path, settings)
        nodes = tmp_path / "readback" / "dump" / "nodes.csv"
        head, first, *lines = nodes.read_text().splitlines()
        first = ",".join(c if i != 6 else "nan" for i, c in enumerate(first.split(",")))
        nodes.write_text("\n".join([head, first, *lines]) + "\n")
        _rehash_dump(tmp_path)
    elif case == "readback_of_other_files":
        folder, _ = _epoch(tmp_path, settings)
        (tmp_path / "bridge" / "bundle" / "map.data").write_bytes(b"other data")
    elif case == "records_changed":
        folder, _ = _epoch(tmp_path, settings)
        ms.write_survey(folder / "survey_sup1.jsonl", supplement=True, t0_ns=ms.T0 + 60 * 10**9,
                        header=_sup_header(settings), ok_marker=True)
    else:
        folder, _ = _epoch(tmp_path, settings)
        settings = dataclasses.replace(settings, laser_xyz_yaw=(0.0, 0.0, 0.3, 0.0))
    report = _bundle(tmp_path, folder, settings)
    assert not report["ok"] and not report["bundle_written"] and not (tmp_path / "bundle").exists()


def test_a_pass_is_recognised_on_nanosecond_stamps(tmp_path):
    """Codex C2c review 3 P2: the SDK's first-beam stamps keep their nanoseconds -- the pass check matches them as
    nodes_check does (no rounding)."""
    for d in ("bridge/bundle", "readback"):
        (tmp_path / d).mkdir(parents=True)
    (tmp_path / "bridge" / "bundle" / "map.posegraph").write_bytes(b"g")
    (tmp_path / "bridge" / "bundle" / "map.data").write_bytes(b"d")
    (tmp_path / "readback" / "input_sha256.txt").write_text(
        f"{hashlib.sha256(b'g').hexdigest()}  /bundle/map.posegraph\n{hashlib.sha256(b'd').hexdigest()}  /bundle/map.data\n")
    for d in ("bridge", "readback"):
        (tmp_path / d / "pass_id").write_text("p" * 32 + "\n")
    stamps = [812.123456789, 812.223456789]
    rows = [{"status": "processed", "stamp_s": t, "odom": [0.1 * i, 0.0, 0.0]} for i, t in enumerate(stamps)]
    nodes = {"stamp_s": np.array(stamps), "odom_x": np.array([0.0, 0.1]), "odom_y": np.zeros(2),
             "odom_yaw": np.zeros(2)}
    got = rsb._graph_is_this_pass(nodes, rows, tmp_path / "bridge", tmp_path / "readback", "p" * 32)
    assert got["ok"] and got["unmatched"] == 0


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
    assert manifest["build"] == {"ok": True, "problems": [], "drive_ok": True, "forced_missing": [],
                                 "end_problems": []}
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
    assert rsb.main(_bundle_args(tmp_path, folder)) == 3  # the environment (Codex C3c-2 code round 1 P3)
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


def _site_survey(tmp_path, settings, mark_ids=("M1", "M2", "M3")):
    return _survey(tmp_path, settings, mark_ids=mark_ids)


def _forced_from(tape: dict, placement, rear_offset):
    """Forced nodes as a first build reports them: the odometry placed on the taped start, the truck set down at
    ``placement`` off it -- the graph's start is the tape's, each mark (reached exactly) is the tape's moved by the
    placement's inverse; poses are base_link."""
    from forklift_core.live import survey_site as ss

    inv = ss.invert(placement)
    out = {}
    for k, rear in tape.items():
        g = rear if k == "start" else ss.compose(inv, rear)
        base = [g[0] + rear_offset * np.cos(g[2]), g[1] + rear_offset * np.sin(g[2]), g[2]]
        out[k] = {"node": len(out), "graph_pose": base, "odom": base}
    return out


def _first_report(folder, settings, placement, **over):
    from forklift_core.live import site_record as sr

    record = sr.load_site_record(folder / "site_record.yaml")
    try:
        tape = rsb.tape_points(record, rsb.record_mark_ids(folder / "survey.jsonl"))
    except ValueError:  # a record whose presses do not name the marks: its nodes as if they had
        tape = rsb.tape_points(record, {f"mark_{k}": m.id for k, m in enumerate(record.marks, start=1)})
    records = rsb.check_records(rsb.survey_paths(folder), settings)[1]
    report = {"ok": True, "bundle_written": True, "frame": "odometry_from_site_start_unfitted", "fit": None,
              "records": records, "settings": rsb.settings_view(settings),
              "forced": {"ok": True, "nodes": _forced_from(tape, placement, settings.rear_offset_m), "missing": []}}
    return {**report, **over}


def _fit(tmp_path, folder, settings, report, name="fit.json"):
    (tmp_path / f"{name}.report").write_text(json.dumps(report))
    rc = rsb.main(["fit", str(tmp_path / f"{name}.report"), "--survey", str(folder), "--out", str(tmp_path / name),
                   "--vehicle", str(VEHICLE), "--lidar", str(LIDAR)])
    return rc, json.loads((tmp_path / name).read_text())


def test_each_mark_is_matched_by_the_id_its_press_named(tmp_path, settings):
    """Codex C2c review 1 P2: the operator names the mark at the press -- the tape side of ``mark_<k>`` is the site
    record's mark of that id, in whatever order they were visited; the graph side is the forced node at the rear
    axle (``O_mark = O_node``: the node's scan lies in the mark's still)."""
    from forklift_core.live import site_record as sr

    folder = _site_survey(tmp_path, settings, mark_ids=("M3", "M1", "M2"))
    ids = rsb.record_mark_ids(folder / "survey.jsonl")
    assert ids == {"mark_1": "M3", "mark_2": "M1", "mark_3": "M2"}
    record = sr.load_site_record(SITE_RECORD)
    tape = rsb.tape_points(record, ids)
    by_id = {m.id: m.pose for m in record.marks}
    assert list(tape) == ["start", "mark_1", "mark_2", "mark_3"] and tape["mark_1"] == by_id["M3"]
    forced = _forced_from(tape, (0.0, 0.0, 0.0), settings.rear_offset_m)
    graph = rsb.graph_points(forced, settings.rear_offset_m, keys=tuple(tape))
    for k in tape:
        assert graph[k] == pytest.approx(tape[k], abs=1e-9)
    with pytest.raises(ValueError, match="mark_3"):
        rsb.graph_points({k: v for k, v in forced.items() if k != "mark_3"}, settings.rear_offset_m, keys=tuple(tape))


def test_a_survey_without_marks_builds_with_its_start_as_driven(tmp_path, settings):
    """An autonomous survey from the start T (2026-12-22): no press, so nothing taped to fit to -- not a problem of the
    record; the fit keeps the start and is not ok, a warning in the report. Some of the marks stay refused."""
    folder = _survey(tmp_path, settings, buttons={"mark_1": None, "mark_2": None, "mark_3": None})
    assert rsb.check_site(folder) == []
    rc, fit = _fit(tmp_path, folder, settings, _first_report(folder, settings, (0.0, 0.0, 0.0)))
    assert fit["problems"] == [] and not fit["ok"] and fit["why"] == "no_marks" and fit["marks"] == {}
    assert fit["origin_rear"] == pytest.approx([0.0, 0.0, 0.0])
    assert rsb.usable_fit(fit, (0.0, 0.0, 0.0))


def test_the_fit_gives_the_start_for_the_second_mapping(tmp_path, settings):
    """Plan 2.2-6: a start set down 2 deg and 3 cm off -- the fit on the three marks returns that placement, ok within
    the operating start tolerance, and it is the rear-axle origin the second mapping starts the odometry from. The fit
    names what it was made from (Codex C2c review 1 P2): the records, the settings, the site record, the report."""
    import math

    folder = _site_survey(tmp_path, settings)
    placement = (0.03, 0.0, math.radians(2.0))
    report = _first_report(folder, settings, placement)
    rc, fit = _fit(tmp_path, folder, settings, report)
    assert rc == 0 and fit["ok"] and fit["problems"] == []
    assert fit["origin_rear"] == pytest.approx(list(placement), abs=1e-9)
    assert fit["transform"] == pytest.approx(list(placement), abs=1e-9)
    assert fit["site_record_sha256"] == hashlib.sha256(SITE_RECORD.read_bytes()).hexdigest()
    assert fit["records"] == report["records"] and fit["settings"] == rsb.settings_view(settings)
    assert fit["marks"] == {"mark_1": "M1", "mark_2": "M2", "mark_3": "M3"}
    assert fit["report_sha256"] == hashlib.sha256((tmp_path / "fit.json.report").read_bytes()).hexdigest()
    rc, fit = _fit(tmp_path, folder, settings, _first_report(folder, settings, (0.12, 0.0, 0.0)), name="fit2.json")
    assert rc == 1 and not fit["ok"] and fit["problems"] == [] and fit["transform"][0] == pytest.approx(0.12)
    assert rsb.main(["fit", str(tmp_path / "fit.json.report"), "--survey", str(folder), "--out",
                     str(tmp_path / "fit.json"), "--vehicle", str(VEHICLE), "--lidar", str(LIDAR)]) == 2  # exists


@pytest.mark.parametrize("what", ["first_build_not_ok", "not_a_first_build", "records_changed", "settings_changed",
                                  "site_record_changed", "forced_nodes"])
def test_a_fit_is_made_only_from_a_good_first_build_of_this_survey(tmp_path, settings, what):
    folder = _site_survey(tmp_path, settings)
    report = _first_report(folder, settings, (0.0, 0.0, 0.0))
    if what == "first_build_not_ok":
        report["ok"] = False
    elif what == "not_a_first_build":
        report["fit"] = {"origin_rear": [0, 0, 0], "sha256": "0" * 64}
    elif what == "records_changed":
        report["records"] = [{"name": "survey.jsonl", "sha256": "0" * 64}]
    elif what == "settings_changed":
        report["settings"] = {**report["settings"], "lidar_sha256": "0" * 64}
    elif what == "site_record_changed":
        (folder / "site_record.yaml").write_bytes(SITE_RECORD.read_bytes() + b"# edited\n")
    elif what == "forced_nodes":
        del report["forced"]["nodes"]["start"]
    rc, fit = _fit(tmp_path, folder, settings, report)
    assert rc == 2 and not fit["ok"] and what in [p[0] for p in fit["problems"]]
    assert "origin_rear" not in fit


@pytest.mark.parametrize("what", ["one_not_still", "named_twice"])
def test_marks_that_cannot_be_used_leave_the_map_on_the_start(tmp_path, settings, what):
    """Keep-going audit B4: two of the three marks pressed well, and there was no map at all. The fit is then a survey's
    without marks -- the map stays on the start as driven, a warning -- and the site check goes the same way."""
    folder = _site_survey(tmp_path, settings, mark_ids=("M1", "M1", "M3") if what == "named_twice" else ("M1", "M2", "M3"))
    report = _first_report(_site_survey(tmp_path / "good", settings), settings, (0.05, 0.0, 0.0))
    report["records"] = rsb.check_records(rsb.survey_paths(folder), settings)[1]
    if what == "one_not_still":
        del report["forced"]["nodes"]["mark_2"]
    rc, fit = _fit(tmp_path, folder, settings, report)
    assert rc == 1 and fit["problems"] == [] and fit["why"] == "no_marks" and fit["transform"] == [0.0, 0.0, 0.0]
    assert ("M2" in fit["marks_unused"]) and len(fit["origin_rear"]) == 3
    final = {**report, "frame": "site_fitted", "map_id": "m" * 16, "fit": {
        "origin_rear": fit["origin_rear"], "sha256": hashlib.sha256((tmp_path / "fit.json").read_bytes()).hexdigest()}}
    rc, check = _site_check(tmp_path, folder, final, tmp_path / "fit.json")
    assert rc == 1 and check["problems"] == [] and check["loo"]["why"] == check["direct"]["why"] == "no_marks"
    assert check["marks_unused"] == fit["marks_unused"] and check["start"]["ok"]


def _final_report(folder, settings, fit_path, graph_moves=None, **over):
    """A second build's report: placed on the fit's start, its marks where the tape says unless ``graph_moves``
    (``{key: (dx, dy, dyaw)}``) moves them."""
    from forklift_core.live import site_record as sr

    fit = json.loads(fit_path.read_text())
    record = sr.load_site_record(folder / "site_record.yaml")
    tape = rsb.tape_points(record, rsb.record_mark_ids(folder / "survey.jsonl"))
    tape = dict(tape, start=tuple(fit["origin_rear"]))  # the final start is the fitted one
    for k, (dx, dy, dyaw) in (graph_moves or {}).items():
        tape[k] = (tape[k][0] + dx, tape[k][1] + dy, tape[k][2] + dyaw)
    nodes = _forced_from(tape, (0.0, 0.0, 0.0), settings.rear_offset_m)
    report = {"ok": True, "bundle_written": True, "frame": "site_fitted",
              "fit": {"origin_rear": fit["origin_rear"], "sha256": hashlib.sha256(fit_path.read_bytes()).hexdigest()},
              "records": fit["records"], "settings": fit["settings"],
              "forced": {"ok": True, "nodes": nodes, "missing": []}, "map_id": "m" * 16}
    return {**report, **over}


def _site_check(tmp_path, folder, report, fit_path, name="check.json"):
    (tmp_path / f"{name}.report").write_text(json.dumps(report))
    rc = rsb.main(["site-check", str(tmp_path / f"{name}.report"), "--survey", str(folder), "--fit", str(fit_path),
                   "--out", str(tmp_path / name), "--vehicle", str(VEHICLE), "--lidar", str(LIDAR)])
    return rc, json.loads((tmp_path / name).read_text())


def _fitted(tmp_path, settings, placement, fit_rc=0):
    folder = _site_survey(tmp_path, settings)
    rc, _ = _fit(tmp_path, folder, settings, _first_report(folder, settings, placement))
    assert rc == fit_rc
    return folder, tmp_path / "fit.json"


def test_the_final_map_is_checked_on_its_marks_and_its_start(tmp_path, settings):
    """Plan 2.2-7 with Codex C2c review 1: the second build's marks leave-one-out and directly (0.10 m / 3 deg), its
    start against the site record's at the operating start tolerance; the report names the map, the fit and how."""
    import math

    folder, fit = _fitted(tmp_path, settings, (0.05, 0.05, math.radians(4.0)))
    report = _final_report(folder, settings, fit)
    rc, check = _site_check(tmp_path, folder, report, fit)
    assert rc == 0 and check["ok"] and check["problems"] == []
    assert check["loo"]["method"] == "graph_pose_loo" and check["loo"]["ok"] and check["loo"]["points"] == 3
    assert check["direct"]["method"] == "graph_pose_direct" and check["direct"]["ok"]
    assert check["start"]["ok"] and check["start"]["position_m"] == pytest.approx(math.hypot(0.05, 0.05))
    assert check["map_id"] == "m" * 16 and check["marks"] == {"mark_1": "M1", "mark_2": "M2", "mark_3": "M3"}
    for k in ("mark_1", "mark_2", "mark_3"):
        for how in ("loo", "direct"):
            assert check[how]["marks"][k]["node"] == report["forced"]["nodes"][k]["node"]
            assert check[how]["marks"][k]["id"] == check["marks"][k]


@pytest.mark.parametrize("move, failing", [({"mark_2": (0.12, 0.0, 0.0)}, "loo"),
                                           ({"mark_1": (0.0, 0.0, 0.06)}, "direct")])
def test_a_final_map_off_the_tape_fails_its_site_check(tmp_path, settings, move, failing):
    folder, fit = _fitted(tmp_path, settings, (0.0, 0.0, 0.0))
    rc, check = _site_check(tmp_path, folder, _final_report(folder, settings, fit, graph_moves=move), fit)
    assert rc == 1 and not check["ok"] and not check[failing]["ok"] and check["problems"] == []


@pytest.mark.parametrize("what", ["final_build_not_ok", "not_this_fit", "records_changed", "settings_changed",
                                  "forced_nodes"])
def test_a_site_check_is_made_only_on_a_good_second_build_with_this_fit(tmp_path, settings, what):
    folder, fit = _fitted(tmp_path, settings, (0.0, 0.0, 0.0))
    report = _final_report(folder, settings, fit)
    if what == "final_build_not_ok":
        report["ok"] = False
    elif what == "not_this_fit":
        report["fit"] = {**report["fit"], "sha256": "0" * 64}
    elif what == "records_changed":
        report["records"] = [{"name": "survey.jsonl", "sha256": "0" * 64}]
    elif what == "settings_changed":
        report["settings"] = {**report["settings"], "laser_xyz_yaw": [0.0, 0.0, 0.0, 0.0]}
    elif what == "forced_nodes":
        del report["forced"]["nodes"]["start"]
    rc, check = _site_check(tmp_path, folder, report, fit)
    assert rc == 2 and not check["ok"] and what in [p[0] for p in check["problems"]]


def test_the_room_survey_goes_through_both_mappings_and_its_site_check(tmp_path, settings):
    """The sbatch's order with the fake bridge (the graph is the odometry sent): the room survey ws1 runs on the real
    stack, mapped on the taped start, fitted, mapped again on the fitted start, checked -- every step ok."""
    room = ms.write_room_survey(tmp_path / "synth-room_s1", beams=90)
    out = {}
    for name, fit in (("first", None), ("final", (tmp_path / "fit.json", tmp_path / "first" / "report.json"))):
        (tmp_path / name).mkdir()
        _epoch(tmp_path / name, settings, folder=room, fit=fit)
        out[name] = _bundle(tmp_path / name, room, settings)
        assert out[name]["ok"], out[name]
        (tmp_path / name / "report.json").write_text(json.dumps(out[name]))
        if name == "first":
            assert rsb.main(["fit", str(tmp_path / "first" / "report.json"), "--survey", str(room), "--out",
                             str(tmp_path / "fit.json"), "--vehicle", str(VEHICLE), "--lidar", str(LIDAR)]) == 0
    assert out["final"]["frame"] == "site_fitted"
    fit = json.loads((tmp_path / "fit.json").read_text())
    assert out["final"]["fit"]["first_map_id"] == out["first"]["map_id"] == fit["first_map_id"]
    assert out["final"]["fit"]["report_sha256"] == hashlib.sha256((tmp_path / "first" / "report.json").read_bytes()
                                                                  ).hexdigest()
    man = json.loads((tmp_path / "final" / "bundle" / "manifest.json").read_text())
    assert man["frame"] == "site_fitted" and man["fit"] == out["final"]["fit"]
    assert rsb.main(["site-check", str(tmp_path / "final" / "report.json"), "--survey", str(room), "--fit",
                     str(tmp_path / "fit.json"), "--out", str(tmp_path / "check.json"), "--vehicle", str(VEHICLE),
                     "--lidar", str(LIDAR)]) == 0
    check = json.loads((tmp_path / "check.json").read_text())
    assert check["loo"]["position_max_m"] < 0.02 and check["direct"]["position_max_m"] < 0.02


def test_the_second_mapping_starts_the_odometry_on_the_fitted_start(tmp_path, settings, monkeypatch):
    """Plan 2.2-6: ``drive --fit FIT --first-report REPORT`` places the main record's start on the fit's
    ``origin_rear`` and names the fit in drive.json; a fit that is not ok, not of these records and settings, or not
    made from that first report (Codex C2c review 2 P2) is refused before connecting (exit 2)."""
    import math

    from forklift_core.localization import slam_link
    from forklift_core.localization.start_reloc import base_from_rear

    folder = _site_survey(tmp_path, settings)

    class Client:
        def __init__(self, path, timeout_s):
            self.bridge = FakeBridge()

        def exchange(self, scan):
            return self.bridge(scan)

        def close(self):
            pass

    monkeypatch.setattr(slam_link, "SlamLinkClient", Client)
    sock = tmp_path / "slam.sock"
    sock.touch()
    origin = [0.03, -0.01, math.radians(2.0)]
    records = rsb.check_records(rsb.survey_paths(folder), settings)[1]
    first = tmp_path / "first_report.json"
    first.write_text(json.dumps({"ok": True, "map_id": "f" * 16}))
    site_sha = hashlib.sha256(SITE_RECORD.read_bytes()).hexdigest()
    marks = {"mark_1": "M1", "mark_2": "M2", "mark_3": "M3"}
    from forklift_core.live import site_record as sr
    from forklift_core.live import survey_site

    tape_start = sr.load_site_record(folder / "site_record.yaml").start_rear
    transform = list(survey_site.compose(origin, survey_site.invert(tape_start)))  # origin = transform ∘ tape start
    good = {"ok": True, "problems": [], "origin_rear": origin, "transform": transform, "records": records,
            "settings": rsb.settings_view(settings), "report_sha256": hashlib.sha256(first.read_bytes()).hexdigest(),
            "first_map_id": "f" * 16, "site_record_sha256": site_sha, "marks": marks}
    fit = tmp_path / "fit.json"
    fit.write_text(json.dumps(good))
    args = ["--laser=" + rsb.laser_arg(settings), "--vehicle", str(VEHICLE), "--lidar", str(LIDAR), "--fit", str(fit),
            "--first-report", str(first)]
    assert rsb.main(["drive", str(sock), str(folder), str(tmp_path / "d"), *args]) == 0
    d = json.loads((tmp_path / "d" / "drive.json").read_text())
    assert d["ok"] and d["fit"] == {"origin_rear": origin, "sha256": hashlib.sha256(fit.read_bytes()).hexdigest(),
                                    "report_sha256": good["report_sha256"], "first_map_id": "f" * 16,
                                    "site_record_sha256": site_sha, "marks": marks}
    rows = [json.loads(r) for r in (tmp_path / "d" / "sends.jsonl").read_text().splitlines()]
    start = next(r for r in rows if "start" in r["roles"])
    assert start["odom"] == pytest.approx(list(base_from_rear(origin, settings.rear_offset_m)), abs=1e-6)
    fit.write_text(json.dumps({**good, "ok": False}))  # past the start tolerance: used, the report warns
    assert rsb.main(["drive", str(sock), str(folder), str(tmp_path / "d_warn"), *args]) == 0
    for n, (bad, why) in enumerate([({**good, "origin_rear": [0.5, 0.0, 0.0]}, "fit_not_usable"),
                                    ({**good, "problems": [["mark_ids"]]}, "fit_not_usable"),
                                    ({**good, "transform": [float("nan"), 0.0, 0.0]}, "fit_not_usable"),
                                    ({**good, "site_record_sha256": "0" * 64}, "fit_not_this_survey"),
                                    ({**good, "records": []}, "fit_not_this_survey"),
                                    ({**good, "settings": {}}, "fit_not_this_survey"),
                                    ({**good, "report_sha256": "0" * 64}, "fit_not_this_first_build"),
                                    ({**good, "first_map_id": "e" * 16}, "fit_not_this_first_build"),
                                    ({k: v for k, v in good.items() if k != "marks"}, "fit_unreadable")]):
        fit.write_text(json.dumps(bad))
        assert rsb.main(["drive", str(sock), str(folder), str(tmp_path / f"d{n}"), *args]) == 2
        assert json.loads((tmp_path / f"d{n}" / "drive.json").read_text())["problems"] == [[0, why]]


def test_a_drive_that_cannot_copy_its_records_refuses_before_connecting(tmp_path, settings):
    """Codex C2b review 3 P3: a record gone (or a full disk) between the check and the drive is a refusal (exit 2,
    no connection), so the batch does not wait on the bridge."""
    folder = tmp_path / "gone"
    folder.mkdir()
    out = tmp_path / "drive"
    assert rsb.main(["drive", str(tmp_path / "no.sock"), str(folder), str(out), "--laser=" + rsb.laser_arg(settings),
                     "--vehicle", str(VEHICLE), "--lidar", str(LIDAR)]) == 2
    assert json.loads((out / "drive.json").read_text())["problems"][0][1] == "records_unreadable"


# --- the site_survey/1 report (plan 2.2-9, 2.7-5) ----------------------------------------------------------------------
LAYOUT = REPO / "config" / "real" / "site" / "example_site_layout.yaml"


def _report_parts(tmp_path, settings, *, graph_end=None, drop_ok=False, lidar=None, placement=(0.0, 0.0, 0.0),
                  fit_rc=0, check_rc=0):
    """A finished build's parts: the final report (with an ``end`` node at ``graph_end``, rear axle, when given), its
    fit, its site check, and the build's input copies (``copy_inputs`` of the operating settings)."""
    folder, fit = _fitted(tmp_path, settings, placement, fit_rc=fit_rc)
    final = _final_report(folder, settings, fit, map_id="c" * 64)  # a full map id (the registry's shared verdicts)
    if graph_end is not None:
        end = _forced_from({"start": tuple(graph_end)}, (0.0, 0.0, 0.0), settings.rear_offset_m)["start"]
        final["forced"]["nodes"]["end"] = {**end, "node": 99}
    (tmp_path / "final.json").write_text(json.dumps(final))
    rc, _check = _site_check(tmp_path, folder, final, fit)
    assert rc == check_rc
    (tmp_path / "b1").mkdir()
    rsb.copy_inputs(tmp_path / "b1", vehicle=VEHICLE, lidar=lidar or LIDAR, layer=rsb.LAYER,
                    slam_params=rsb.SLAM_PARAMS, site_layout=LAYOUT)
    if drop_ok:
        (folder / "survey.jsonl.ok").unlink()
    return folder, fit, final


def _fixed_sha():
    from forklift_core.live import site_record as sr

    return sr.fixed_objects_sha256(sr.load_site_layout(LAYOUT))


def _l4_pass(folder, build, settings, map_id, image="sha256:img", **over):
    """An L4 pass bound to the build: its main record, its layer and SLAM parameter copies, its image and laser."""
    from forklift_core.live import site_record as sr

    kinds = json.loads((build / "inputs.json").read_text())["kinds"]
    block = {"verdict": "pass", "stage": "run", "reason": None, "map_id": map_id,
             "record_sha256": hashlib.sha256((folder / "survey.jsonl").read_bytes()).hexdigest(),
             "layer_sha256": hashlib.sha256((build / "inputs" / kinds["layer"]).read_bytes()).hexdigest(),
             "slam_params_sha256": hashlib.sha256((build / "inputs" / kinds["slam_params"]).read_bytes()).hexdigest(),
             "image": image, "laser_xyz_yaw": [float(v) for v in settings.laser_xyz_yaw],
             "lidar_sha256": settings.lidar_sha256, "chassis_sha256": settings.chassis_sha256,
             "calibration_id": settings.calibration_id, "bundle": str((build.parent / "bundle").resolve()),
             "bridge_token": "t" * 32, "socket": str((build / "l4_sock" / "slam.sock").resolve()),
             "code_sha256": rsb.code_sha256(), "client_pycache_prefix": str((build / "l4_pycache").resolve()),
             "start_rear": [float(v) for v in sr.load_site_record(folder / "site_record.yaml").start_rear],
             "no_return": rsb.l4_no_return_head(settings, build / "inputs" / kinds["layer"])}
    if over.pop("bridge", over.get("stage", "run") != "precheck") is False:  # the runner's pre-check: no bridge yet
        block.update(bridge_token=None, socket=None, client_pycache_prefix=str((build / "l4_pre_pycache").resolve()))
    return {**block, **over}


def bridge_params(params: Path, out: Path, pose, k: int = 1, edit=None, graph="/bundle/map") -> Path:
    """TEST ONLY: the ``params_<k>.yaml`` a real bridge writes from its mapping parameters (instance_params)."""
    import yaml
    from slam_localization_params import localization_params

    mapping = yaml.safe_load(params.read_text())
    p = dict(localization_params(mapping, graph, [float(v) for v in pose])["slam_toolbox"]["ros__parameters"])
    p.update(scan_topic=f"/slam_{k}/scan", map_name=f"/slam_{k}/map", transform_publish_period=0.0, use_sim_time=True)
    if edit:
        p.update(edit)
    out.mkdir(parents=True, exist_ok=True)
    (out / f"params_{k}.yaml").write_text(yaml.safe_dump({"/**": {"ros__parameters": p}}))
    return out


def _old_out(tmp_path, l4):
    """TEST ONLY: a container whose /out mount is an earlier run's folder (with a correct params file in it)."""
    c = _container(tmp_path / "b1", l4, out_dir=tmp_path / "old_run" / "l4_bridge")
    for m in c[0]["Mounts"]:
        if m["Destination"] == "/out":
            m["Source"] = str((tmp_path / "old_run" / "l4_bridge").resolve())
    import shutil

    shutil.rmtree(tmp_path / "b1" / "l4_bridge", ignore_errors=True)
    return c


def _extra_mount(container):
    container[0]["Mounts"].append({"Destination": "/workspace/ros2/src/forklift_ros", "Source": "/old/forklift_ros"})
    return container


def _remount(container, dest, source):
    for m in container[0]["Mounts"]:
        if m["Destination"] == dest:
            m["Source"] = source
    return container


def _stray(container, out):
    (out / "params_backup.yaml").write_text((out / "params_1.yaml").read_text())
    return container


def _l4_start(l4):
    from forklift_core.localization.start_reloc import base_from_rear

    return base_from_rear(tuple(l4.get("start_rear") or (0.0, 0.0, 0.0)), rsb.load_settings(VEHICLE, LIDAR).rear_offset_m)


def _container(build, l4, *, params_edit=None, pose=None, graph="/bundle/map", cmd=None, out_dir=None, **over):
    """TEST ONLY: the ``docker inspect`` record of the L4 bridge container the runner started, and its output folder
    with the instance parameters the bridge wrote."""
    kinds = json.loads((build / "inputs.json").read_text())["kinds"]
    params = (build / "inputs" / kinds["slam_params"]).resolve()
    out = bridge_params(params, out_dir or build / "l4_bridge", _l4_start(l4) if pose is None else pose,
                        edit=params_edit, graph=graph)
    c = {"Image": "sha256:img", "Config": {"Labels": {"forklift.l4_token": l4.get("bridge_token")},
                                           "Cmd": ["bash", "-c", rsb.L4_BRIDGE_SCRIPT if cmd is None else cmd]},
         "Mounts": [{"Destination": "/params/slam.yaml", "Source": str(params)},
                    {"Destination": "/workspace", "Source": str(rsb.ROOT)},
                    {"Destination": "/bundle", "Source": l4.get("bundle")},
                    {"Destination": "/run/slam", "Source": str(Path(l4.get("socket") or "/none/s").parent)},
                    {"Destination": "/out", "Source": str(out.resolve())}]}
    return [{**c, **over}]


def _write_report(tmp_path, folder, fit, final, *, l4=None, erase="pass", out="site_survey_b1.json",
                  container=None, layout=LAYOUT):
    from tools.real_survey_build import load_settings

    m = final["map_id"]
    settings = load_settings(VEHICLE, LIDAR)
    l4 = l4 if l4 is not None else _l4_pass(folder, tmp_path / "b1", settings, m)
    (tmp_path / "l4.json").write_text(json.dumps(l4))
    if container is None:  # the runner's pre-check starts no bridge and leaves no container record
        container = "ABSENT" if l4.get("stage") == "precheck" and l4.get("socket") is None else \
            _container(tmp_path / "b1", l4)
    text = '[{"Image": "sha256:img", "Con' if container == "TRUNCATED" else json.dumps(container)
    if container != "ABSENT":
        (tmp_path / "l4_container.json").write_text(text)
    args = ["report", "--survey", str(folder), "--final-report", str(tmp_path / "final.json"), "--fit", str(fit),
            "--site-check", str(tmp_path / "check.json"), "--l4", str(tmp_path / "l4.json"),
            "--inputs", str(tmp_path / "b1" / "inputs"), "--site-layout", str(layout),
            "--out", str(folder / out), "--vehicle", str(VEHICLE), "--lidar", str(LIDAR), "--image", "sha256:img",
            *([] if container == "ABSENT" else ["--l4-container", str(tmp_path / "l4_container.json")])]
    with pytest.MonkeyPatch.context() as mp:
        if erase is not None:
            # Codex C3c round 1 P1: the CLI takes no erase block (only `all` makes one, C3c-2); the test hands the
            # block to the wrapper the CLI calls, so the records' final comparison still runs (Codex C3c round 3 P2)
            e = dict(erase) if isinstance(erase, dict) else {"verdict": erase, "map_id": m, "reasons": [],
                                                             "fixed_objects_sha256": _fixed_sha()}
            e.setdefault("evidence", _evidence(e.get("map_id")))
            outer = rsb.site_survey_report
            mp.setattr(rsb, "site_survey_report", lambda **kw: outer(**{**kw, "erase": e, "build_k": 1}))
            # these blocks test the report's use of a block of the accepted form; that its evidence is the build's
            # own (C3c-2 D7) is tested on real passes below (test_the_erase_evidence_is_read_again_*)
            mp.setattr(rsb.rse, "erase_evidence_problem", lambda *a, **kw: None)
        rc = rsb.main(args)
    path = folder / out
    return rc, (json.loads(path.read_text()) if path.exists() else None)


def _evidence(map_id):
    """TEST ONLY: an erase block's evidence of the form the report accepts (survey_erase.erase_block_problem)."""
    return {"mask_sha256": "0" * 64, "final_map_id": map_id, "inputs": {"grid.npz": "1" * 64},
            "two_percent": {"kind": "first_fit", "map_id": "f" * 64}, "alignment": None, "supplement": None}


def test_the_report_command_takes_no_erase_block(tmp_path, settings, capsys):
    """Codex C3c round 1 P1: an erase block from outside the build is not evidence -- ``report --erase`` is a parser
    error, and a report the command writes says ``not_run``."""
    folder, fit, final = _report_parts(tmp_path, settings)
    rc, rep = _write_report(tmp_path, folder, fit, final, erase=None)
    assert rc == 2 and rep["erase"] == {"verdict": "not_run", "map_id": None} and "erase_not_run" in rep["reasons"]
    assert rep["registrable"] is False and rep["refusals"] == [{"what": "erase_not_run", "fix": "rebuild"}]
    (tmp_path / "erase.json").write_text("{}")
    with pytest.raises(SystemExit) as e:
        rsb.main(["report", "--survey", str(folder), "--final-report", str(tmp_path / "final.json"), "--fit", str(fit),
                  "--site-check", str(tmp_path / "check.json"), "--l4", str(tmp_path / "l4.json"), "--inputs",
                  str(tmp_path / "b1" / "inputs"), "--site-layout", str(LAYOUT), "--out", str(folder / "x.json"),
                  "--erase", str(tmp_path / "erase.json")])
    assert e.value.code == 2 and not (folder / "x.json").exists()


@pytest.mark.parametrize("block", [
    {"verdict": "typo", "reasons": ["person_suspected"]},
    {"verdict": "pass", "reasons": ["person_suspected"]},
    {"verdict": "fail", "reasons": ["person_suspected", "unheard_of"]},
    {"verdict": "fail", "reasons": ["person_suspected"], "evidence": None},
])
def test_an_inconsistent_erase_block_is_unbound_and_opens_no_supplement(tmp_path, settings, block):
    """Codex C3c round 2 P2: an inconsistent block's verdict and reasons are not taken -- `verdict: typo` with
    person_suspected cannot reach code 5; the report's ``erase`` does not carry the block (C3c-1 code round 1 P2)."""
    folder, fit, final = _report_parts(tmp_path, settings, graph_end=(0.02, 0.0, 0.0))
    e = {"map_id": final["map_id"], "fixed_objects_sha256": _fixed_sha(), **block}
    rc, rep = _write_report(tmp_path, folder, fit, final, erase=e)
    assert rc == 2 and not rep["ok"] and rep["supplement_possible"] is False and rep["registrable"] is False
    assert "erase_unbound" in rep["reasons"] and "person_suspected" not in rep["reasons"], rep["reasons"]
    if "unheard_of" in block["reasons"]:  # Codex code round 2 P2: an unknown reason is named, not only unbound
        assert rep["erase"] == {"verdict": "unbound", "map_id": None, "unknown_reasons": ["unheard_of"]}
        assert "report_reason_unknown:unheard_of" in [r["what"] for r in rep["refusals"]]
    else:
        assert rep["erase"] == {"verdict": "unbound", "map_id": None}


def test_an_erase_block_of_the_wrong_type_is_unbound_not_a_crash(tmp_path, settings):
    """Codex C3c-1 code round 1 P2: a list where the block should be."""
    folder, fit, final = _report_parts(tmp_path, settings)
    l4 = _l4_pass(folder, tmp_path / "b1", settings, final["map_id"])
    rep = rsb.site_survey_report(
        survey=folder, final_raw=json.dumps(final).encode(), fit_raw=fit.read_bytes(),
        site_check=json.loads((tmp_path / "check.json").read_text()), l4=l4,
        erase=[{"verdict": "pass", "reasons": []}], inputs=rsb.input_block(tmp_path / "b1" / "inputs", "sha256:img"),
        settings=settings, layout_path=LAYOUT, l4_container=_container(tmp_path / "b1", l4))
    assert not rep["ok"] and "erase_unbound" in rep["reasons"] and rep["erase"]["verdict"] == "unbound"


def test_a_build_whose_checks_all_passed_on_its_map_is_a_registrable_report(tmp_path, settings):
    """Plan 2.7-5: the report binds the final map, its checks (each naming the map it read), the records as they are
    now, the settings and layout the build used and the copies' hashes; the shared judgement finds nothing."""
    from forklift_core.live import real_site as rs
    from forklift_core.live import site_record as sr

    folder, fit, final = _report_parts(tmp_path, settings)
    rc, rep = _write_report(tmp_path, folder, fit, final)
    assert rc == 0 and rep["ok"] and rep["reasons"] == [], rep["reasons"]
    assert rep["kind"] == "site_survey/1" and rep["map_id"] == final["map_id"]
    assert rep["encoder_model"] == "real_wheel_odometry/1" and rep["site_record_sha256"] == SITE_SHA
    assert rep["start_pose"] == final["forced"]["nodes"]["start"]["graph_pose"]
    assert rep["fixed_objects_sha256"] == sr.fixed_objects_sha256(sr.load_site_layout(LAYOUT))
    assert [r["path"] for r in rep["raw"]] == ["survey.jsonl", "survey.jsonl.ok"]
    assert rep["raw"][0]["sha256"] == hashlib.sha256((folder / "survey.jsonl").read_bytes()).hexdigest()
    assert rep["site_check"]["points"] == 3 and rep["site_check"]["map_id"] == final["map_id"]
    assert rep["site_check"]["position_max_m"] >= rep["site_check"]["loo"]["position_max_m"]
    assert rep["inputs"]["files"][LIDAR.relative_to(REPO).as_posix()] == hashlib.sha256(
        LIDAR.read_bytes()).hexdigest() and rep["inputs"]["bridge_image"] == "sha256:img"
    assert rep["inputs"]["changed"] == [] and len(rep["inputs"]["files"]) == 6
    assert rep["fit"]["sha256"] == hashlib.sha256(fit.read_bytes()).hexdigest()
    assert rep["judgement"] == 2 and rep["registrable"] and rep["refusals"] == [] and rep["warnings"] == []
    assert rep["site_check"]["problems"] == [] and rep["fit"]["limits"]["position_m"] == pytest.approx(0.10)
    assert rs.survey_judgement(rep, final["map_id"]) == ([], [])
    assert rsb.main(["report", "--survey", str(folder), "--final-report", str(tmp_path / "final.json"), "--fit",
                     str(fit), "--site-check", str(tmp_path / "check.json"), "--l4", str(tmp_path / "l4.json"),
                     "--inputs", str(tmp_path / "b1" / "inputs"), "--site-layout", str(LAYOUT), "--out",
                     str(folder / "site_survey_b1.json"), "--vehicle", str(VEHICLE), "--lidar", str(LIDAR)]) == 2


@pytest.mark.parametrize("case, reason", [("erase_not_run", "erase_not_run"), ("l4_unjudged", "l4_not_passed"),
                                          ("l4_unjudged_other_record", "l4_inputs_mismatch"),
                                          ("l4_precheck_pass", "report_unreadable"),
                                          ("l4_run_relabelled_precheck", "l4_inputs_mismatch"),
                                          ("l4_run_relabelled_no_token", "l4_inputs_mismatch"),
                                          ("l4_precheck_with_a_container", "l4_inputs_mismatch"),
                                          ("l4_precheck_truncated_container", "l4_inputs_mismatch"),
                                          ("l4_precheck_bridge_folder", "l4_inputs_mismatch"),
                                          ("l4_other_map", "check_map_mismatch"),
                                          ("input_changed", "input_changed"), ("copy_gone", "input_changed"),
                                          ("copy_added", "input_changed"), ("no_list", "input_changed"),
                                          ("erase_other_layout", "check_layout_mismatch"),
                                          ("l4_other_record", "l4_inputs_mismatch"),
                                          ("l4_other_layer", "l4_inputs_mismatch"),
                                          ("l4_other_image", "l4_inputs_mismatch"),
                                          ("l4_other_lidar", "l4_inputs_mismatch"),
                                          ("l4_other_no_return", "l4_inputs_mismatch"),
                                          ("l4_other_code", "l4_inputs_mismatch"),
                                          ("l4_shared_pycache", "l4_inputs_mismatch"),
                                          ("layout_changed", "input_changed"),
                                          ("container_other_image", "l4_inputs_mismatch"),
                                          ("container_other_params", "l4_inputs_mismatch"),
                                          ("container_other_token", "l4_inputs_mismatch"),
                                          ("no_container", "l4_inputs_mismatch"),
                                          ("report_other_layout", "site_layout_changed"),
                                          ("bridge_other_params", "l4_inputs_mismatch"),
                                          ("bridge_other_socket", "l4_inputs_mismatch"),
                                          ("copies_other_lidar", "settings_changed"),  # the report reads the copies
                                          ("bridge_old_out", "l4_inputs_mismatch"),
                                          ("bridge_other_pose", "l4_inputs_mismatch"),
                                          ("bridge_other_graph", "l4_inputs_mismatch"),
                                          ("bridge_other_args", "l4_inputs_mismatch"),
                                          ("bridge_longer_path", "l4_inputs_mismatch"),
                                          ("bridge_second_value", "l4_inputs_mismatch"),
                                          ("bridge_nan_pose", "l4_inputs_mismatch"),
                                          ("bridge_stray_file", "l4_inputs_mismatch"),
                                          ("bridge_huge_pose", "l4_inputs_mismatch"),
                                          ("bridge_other_checkout", "l4_inputs_mismatch"),
                                          ("bridge_extra_mount", "l4_inputs_mismatch"),
                                          ("container_wrong_types", "l4_inputs_mismatch"),
                                          ("container_truncated", "l4_inputs_mismatch"),
                                          ("vehicle_copy_broken", "input_changed")])
def test_a_report_is_not_ok_unless_every_check_passed_on_this_map(tmp_path, settings, case, reason):
    """An L4 that could not judge, a check of another map, a copy whose operating original changed during the build:
    not ok, each by name. Warn-not-refuse plan 1.1: a quality verdict bound to this build is a warning (registrable,
    exit 1); a check not bound to this build, not run, or a changed input refuses (exit 2)."""
    from forklift_core.live import real_site as rs

    folder, fit, final = _report_parts(tmp_path, settings, lidar=(REPO / "config/real/lidar.yaml"
                                                                  if case == "copies_other_lidar" else None))
    m = final["map_id"]
    kw = {}
    if case == "erase_not_run":
        kw["erase"] = None
    elif case == "l4_unjudged":  # the pre-check on this build's inputs could not judge (no bridge): a warning
        kw["l4"] = _l4_pass(folder, tmp_path / "b1", settings, m, verdict="unjudged", stage="precheck",
                            reason="too_few_scene_scans")
    elif case == "l4_unjudged_other_record":  # Codex plan round 3 P1-1: bound whatever the verdict
        kw["l4"] = _l4_pass(folder, tmp_path / "b1", settings, m, verdict="unjudged", stage="precheck",
                            reason="too_few_scene_scans", record_sha256="0" * 64)
    elif case == "l4_run_relabelled_precheck":  # Codex code round 1 P1-3: a run's block, its stage set to precheck
        kw["l4"] = _l4_pass(folder, tmp_path / "b1", settings, m, verdict="fail", stage="precheck",
                            reason="not_localized", bridge=True)
        kw["container"] = _container(tmp_path / "b1", kw["l4"], Config={"Labels": {"forklift.l4_token": "u" * 32}})
    elif case == "l4_run_relabelled_no_token":  # Codex code round 2 P1: token and socket cleared, the run's cache
        kw["l4"] = _l4_pass(folder, tmp_path / "b1", settings, m, verdict="fail", stage="precheck",
                            reason="not_localized", bridge=True, bridge_token=None, socket=None)
        kw["container"] = _container(tmp_path / "b1", _l4_pass(folder, tmp_path / "b1", settings, m),
                                     Config={"Labels": {"forklift.l4_token": "u" * 32}})
    elif case in ("l4_precheck_with_a_container", "l4_precheck_truncated_container"):  # round 3 P1: a container
        # record beside the block means the bridge started, whatever the block's own fields say
        kw["l4"] = _l4_pass(folder, tmp_path / "b1", settings, m, verdict="fail", stage="precheck",
                            reason="not_localized")
        kw["container"] = "TRUNCATED" if case.endswith("truncated_container") else _container(
            tmp_path / "b1", _l4_pass(folder, tmp_path / "b1", settings, m),
            Config={"Labels": {"forklift.l4_token": "u" * 32}})
    elif case == "l4_precheck_bridge_folder":  # round 5 P2: no record given, the build's bridge folder decides
        kw["l4"] = _l4_pass(folder, tmp_path / "b1", settings, m, verdict="fail", stage="precheck",
                            reason="not_localized")
        (tmp_path / "b1" / "l4_bridge").mkdir()
    elif case == "l4_precheck_pass":  # a combination L4 never writes: the bridge binding would be skipped
        kw["l4"] = _l4_pass(folder, tmp_path / "b1", settings, m, stage="precheck")
    elif case == "l4_other_map":
        kw["l4"] = _l4_pass(folder, tmp_path / "b1", settings, "n" * 16)
    elif case == "l4_other_no_return":  # Codex 5b impl r1 P2-3: judged on another outline, same URDF and calibration
        # (the test lidar file clears nothing: the build's head is ``disabled``; the block reports a policy)
        other = dataclasses.replace(settings, lidar_cfg=dataclasses.replace(
            settings.lidar_cfg, no_return_clear_m=1.5, no_return_ring_margin_m=0.05))
        kw["l4"] = _l4_pass(folder, tmp_path / "b1", settings, m, no_return=rsb.l4_no_return_head(
            other, tmp_path / "b1" / "inputs" / json.loads((tmp_path / "b1" / "inputs.json").read_text())["kinds"][
                "layer"]))
    elif case.startswith("l4_other_"):  # Codex C3a round 3 P1: a pass of another record or other inputs, same map
        key = {"record": "record_sha256", "layer": "layer_sha256", "image": "image",
               "lidar": "lidar_sha256", "code": "code_sha256"}[case[len("l4_other_"):]]
        kw["l4"] = _l4_pass(folder, tmp_path / "b1", settings, m, **{key: "0" * 64})
    elif case == "l4_shared_pycache":  # Codex C3a round 16 P1: the client read the checkout's own bytecode cache
        kw["l4"] = _l4_pass(folder, tmp_path / "b1", settings, m, client_pycache_prefix=None)
    elif case == "input_changed":
        (tmp_path / "b1" / "inputs" / LIDAR.relative_to(REPO)).write_text("edited: true\n")
    elif case == "copy_gone":
        (tmp_path / "b1" / "inputs" / LIDAR.relative_to(REPO)).unlink()
    elif case == "copy_added":
        (tmp_path / "b1" / "inputs" / "config" / "real" / "extra.yaml").write_text("x: 1\n")
    elif case == "no_list":
        kw["l4"] = _l4_pass(folder, tmp_path / "b1", settings, m)  # made from the list before it goes
        kw["container"] = _container(tmp_path / "b1", kw["l4"])
        (tmp_path / "b1" / "inputs.json").unlink()
    elif case == "container_truncated":  # Codex C3a round 11 P2: an inspect file cut short
        kw["container"] = "TRUNCATED"
    elif case == "container_wrong_types":  # Codex C3a round 12 P2: JSON of the wrong shape
        kw["container"] = [{"Image": "sha256:img", "Config": "bash", "Mounts": 7}]
    elif case.startswith("container_") or case == "no_container":  # Codex C3a round 5 P1: not the runner's bridge
        l4 = _l4_pass(folder, tmp_path / "b1", settings, m)
        over = {"container_other_image": {"Image": "sha256:other"},
                "container_other_params": {"Mounts": [{"Destination": "/params/slam.yaml", "Source": "/elsewhere"},
                                                      {"Destination": "/bundle", "Source": l4["bundle"]}]},
                "container_other_token": {"Config": {"Labels": {"forklift.l4_token": "u" * 32}}},
                "no_container": None}[case]
        kw["container"] = {} if over is None else _container(tmp_path / "b1", l4, **over)
    elif case == "bridge_other_params":  # Codex C3a round 6 P1: the answering bridge read other mapping parameters
        kw["container"] = _container(tmp_path / "b1", _l4_pass(folder, tmp_path / "b1", settings, m),
                                     params_edit={"minimum_travel_distance": 9.0})
    elif case == "bridge_other_socket":  # Codex C3a round 6 P1: L4 talked to a socket outside this container
        kw["l4"] = _l4_pass(folder, tmp_path / "b1", settings, m, socket=str(tmp_path / "elsewhere" / "slam.sock"))
        l4c = _l4_pass(folder, tmp_path / "b1", settings, m)
        kw["container"] = _container(tmp_path / "b1", l4c)
    elif case.startswith("bridge_") and case not in ("bridge_other_params", "bridge_other_socket"):
        # Codex C3a round 7 P1: an earlier run's output folder, or instance files on another start or graph, or a
        # bridge started on other paths than the mounts
        l4 = _l4_pass(folder, tmp_path / "b1", settings, m)
        kw["container"] = {
            "bridge_old_out": lambda: _old_out(tmp_path, l4),
            "bridge_other_pose": lambda: _container(tmp_path / "b1", l4, pose=(0.3, 0.0, 0.0)),
            "bridge_other_graph": lambda: _container(tmp_path / "b1", l4, graph="/elsewhere/map"),
            "bridge_other_args": lambda: _container(tmp_path / "b1", l4,
                                                    cmd="-p mapping_params:=/workspace/other.yaml -p output_dir:=/o"),
            # Codex C3a round 8: a path that only starts with the mounted one, a second value after the right one,
            # a start pose of NaN, a stray file beside the instance files
            "bridge_longer_path": lambda: _container(tmp_path / "b1", l4, cmd=rsb.L4_BRIDGE_SCRIPT.replace(
                "output_dir:=/out", "output_dir:=/out-archive")),
            "bridge_second_value": lambda: _container(tmp_path / "b1", l4, cmd=rsb.L4_BRIDGE_SCRIPT.replace(
                "-p output_dir:=/out", "-p output_dir:=/o --param output_dir:=/elsewhere # -p output_dir:=/out")),
            "bridge_huge_pose": lambda: _container(tmp_path / "b1", l4, params_edit={"map_start_pose": [10 ** 400] * 3}),
            "bridge_nan_pose": lambda: _container(tmp_path / "b1", l4, pose=(float("nan"),) * 3),
            "bridge_stray_file": lambda: _stray(_container(tmp_path / "b1", l4), tmp_path / "b1" / "l4_bridge"),
            # Codex C3a round 11 P1: the bridge's code from another checkout
            "bridge_other_checkout": lambda: _remount(_container(tmp_path / "b1", l4), "/workspace", "/other/repo"),
            # Codex C3a round 12 P1: a mount under /workspace shadowing the bridge's package
            "bridge_extra_mount": lambda: _extra_mount(_container(tmp_path / "b1", l4)),
        }[case]()
    elif case == "vehicle_copy_broken":  # Codex C3a round 8 P2: a truncated copy is input_changed, not a crash
        kinds = json.loads((tmp_path / "b1" / "inputs.json").read_text())["kinds"]
        (tmp_path / "b1" / "inputs" / kinds["vehicle"]).write_text("chassis_model: [unclosed\n")
    elif case == "report_other_layout":  # Codex C3a round 5 P2: the layout parsed must be the one the build copied
        other = tmp_path / "other_layout.yaml"
        other.write_text(LAYOUT.read_text() + "\n")
        kw["layout"] = other
    elif case == "layout_changed":  # Codex C3a round 4 P2: the build's layout copy is not what it copied
        (tmp_path / "b1" / "site_layout.yaml").write_text((tmp_path / "b1" / "site_layout.yaml").read_text() + "\n")
    else:  # Codex C3a round 2 P1: an erase pass judged on another layout's fixed objects
        kw["erase"] = {"verdict": "pass", "map_id": m, "reasons": [], "fixed_objects_sha256": "f" * 64}
    rc, rep = _write_report(tmp_path, folder, fit, final, **kw)
    refused = reason in rs.SURVEY_REFUSE or reason == "report_unreadable"
    assert rc == (2 if refused else 1), rep["reasons"]
    # report_unreadable is the shared judgement's own (a block of a form the check never writes), not a build reason
    assert not rep["ok"] and rep["registrable"] is (not refused), rep["reasons"]
    assert reason in rep["reasons"] or reason == "report_unreadable", rep["reasons"]
    assert (reason in [r["what"] for r in rep["refusals"]]) is refused
    if case == "l4_unjudged":
        assert [w["what"] for w in rep["warnings"]] == ["l4_unjudged"]
    if case == "erase_not_run":
        assert rep["erase"] == {"verdict": "not_run", "map_id": None}
    if case in ("input_changed", "copy_gone"):
        assert rep["inputs"]["changed"] == [LIDAR.relative_to(REPO).as_posix()]
    if case == "copy_added":
        assert rep["inputs"]["changed"] == ["config/real/extra.yaml"]
    if case == "no_list":
        assert rep["inputs"]["changed"] == ["inputs.json"]
    if case == "layout_changed":
        assert rep["inputs"]["changed"] == ["site_layout.yaml"]


def test_a_fit_past_the_start_tolerance_places_the_build_and_warns_with_its_figures(tmp_path, settings):
    """Warn-not-refuse plan 1.1 / 2.2: a start placed 0.12 m off the tape (fit exit 1, written, no problems) is used by
    the later passes; the report is registrable with ``fit_not_ok`` (and the start check's ``site_check_not_ok``)."""
    from forklift_core.live import site_record as sr

    folder, fit, final = _report_parts(tmp_path, settings, placement=(0.12, 0.0, 0.0), fit_rc=1, check_rc=1)
    fitd = json.loads(fit.read_text())
    assert fitd["ok"] is False and rsb.usable_fit(fitd, sr.load_site_record(folder / "site_record.yaml").start_rear)
    rc, rep = _write_report(tmp_path, folder, fit, final)
    assert rc == 1 and not rep["ok"] and rep["registrable"] and rep["refusals"] == [], rep["reasons"]
    assert rep["reasons"] == ["fit_not_ok", "site_check_not_ok"]
    w = {x["what"]: x for x in rep["warnings"]}
    assert list(w) == ["fit_not_ok", "site_check_not_ok"]
    assert w["fit_not_ok"]["placement_m"] == pytest.approx(math.hypot(*fitd["transform"][:2]))
    assert w["fit_not_ok"]["limits"] == {"placement_m": pytest.approx(0.10), "placement_rad": pytest.approx(math.radians(5))}
    assert w["site_check_not_ok"]["start_m"] == pytest.approx(rep["site_check"]["start"]["position_m"])


def test_usable_fit_takes_a_fit_that_is_not_ok_but_never_a_broken_one():
    from forklift_core.live import survey_site

    tape = (0.0, 0.5, 0.1)
    t = [0.12, 0.0, 0.02]
    good = {"ok": False, "problems": [], "transform": t, "origin_rear": list(survey_site.compose(t, tape))}
    assert rsb.usable_fit(good, tape)
    for bad in ({**good, "problems": [["mark_ids", "x"]]}, {**good, "problems": None},
                {**good, "transform": [0.12, 0.0]}, {**good, "transform": [float("inf"), 0.0, 0.0]},
                {**good, "origin_rear": [0.0, 0.0, 0.0]}, {k: v for k, v in good.items() if k != "transform"}):
        assert not rsb.usable_fit(bad, tape), bad


@pytest.mark.parametrize("rep, code", [
    ({"ok": True}, 0),
    ({"ok": False, "registrable": True, "refusals": [], "supplement_possible": False}, 1),
    ({"ok": False, "registrable": True, "refusals": [], "supplement_possible": True}, 5),
    ({"ok": False, "registrable": False, "refusals": [{"what": "check_map_mismatch", "fix": "rebuild"}]}, 2),
    ({"ok": False, "registrable": False, "refusals": [{"what": "final_build_not_ok", "fix": "rebuild"},
                                                      {"what": "check_map_mismatch", "fix": "rebuild"}]}, 1),
    ({"ok": False, "registrable": False, "refusals": [{"what": "no_scans", "fix": "resurvey"}],
      "supplement_possible": True}, 1),
])
def test_the_report_exit_follows_the_judgement(rep, code):
    """Warn-not-refuse plan 2.3: 0 all passed; 1 no map or warnings only; 2 any other refusal; 5 warnings + supplement."""
    assert rsb.report_exit(rep) == code


def test_a_site_check_not_made_on_this_fit_refuses_with_the_rebuild(tmp_path, settings, capsys):
    """Warn-not-refuse plan 1.1: the site check's own problems (or another fit's hash) are no verdict to warn with."""
    folder, fit, final = _report_parts(tmp_path, settings)
    check = json.loads((tmp_path / "check.json").read_text())
    (tmp_path / "check.json").write_text(json.dumps({**check, "problems": [["records_changed"]]}))
    capsys.readouterr()
    rc, rep = _write_report(tmp_path, folder, fit, final)
    assert rc == 2 and "site_check_unbound" in rep["reasons"] and not rep["registrable"]
    assert rep["site_check"]["problems"] == [["records_changed"]]
    line = json.loads(capsys.readouterr().out.strip().splitlines()[-1])
    assert line["registrable"] is False and line["fix"] == "rebuild" and line["hint"] == rs_hint("rebuild")
    assert {"what": "site_check_unbound", "fix": "rebuild"} in line["refusals"]


def test_a_record_made_under_other_settings_refuses_with_restore_settings(tmp_path, settings, monkeypatch):
    """Codex plan round 5 P2-1: a record header naming other settings is not fixed by rebuilding on these."""
    folder, fit, final = _report_parts(tmp_path, settings)
    real = rsb.check_records
    monkeypatch.setattr(rsb, "check_records", lambda paths, st: ([(0, "settings_lidar_file")], real(paths, st)[1]))
    rc, rep = _write_report(tmp_path, folder, fit, final)
    assert rc == 2 and "records_settings_mismatch" in rep["reasons"] and "records_changed" not in rep["reasons"]
    assert {"what": "records_settings_mismatch", "fix": "restore_settings"} in rep["refusals"]


def test_the_runner_goes_on_from_a_fit_that_is_not_ok_only_when_it_was_written(tmp_path):
    """Warn-not-refuse plan 2.3: fit exit 1 with fit.json goes on (a warning); without it fit_error; 2 fit_refused."""
    import subprocess

    src = (REPO / "deploy/survey/real_survey_build.sh").read_text()
    stop = src[src.index("stop() {"):src.index("\n", src.index("stop() {"))]
    step = src[src.index("FRC=$?"):src.index("esac", src.index("FRC=$?")) + 4]
    for rc, have, code, why in [(0, True, 0, None), (1, True, 0, None), (1, False, 3, "fit_error"),
                                (2, True, 2, "fit_refused"), (7, True, 3, "fit_error")]:
        build = tmp_path / f"b{rc}{int(have)}"
        build.mkdir()
        if have:
            (build / "fit.json").write_text("{}")
        got = subprocess.run(["bash", "-c", f"BUILD={build}\n{stop}\n(exit {rc})\n{step}\necho WENT_ON"],
                             capture_output=True, text=True)
        assert got.returncode == code, (rc, have, got.stdout, got.stderr)
        assert ("WENT_ON" in got.stdout) is (code == 0)
        if why:
            assert (build / "runner_reason").read_text().strip() == why


def test_a_record_replaced_while_the_report_is_written_is_not_published(tmp_path, settings, monkeypatch):
    """Codex C3a round 2 P1: the checks, the scan summary and ``raw`` read one copy of the records; a record (with a
    matching .ok) put in place between the copy and the end of the writing is ``records_changed``."""
    folder, fit, final = _report_parts(tmp_path, settings)
    inner = rsb._site_survey_report

    def swap(**kw):
        out = inner(**kw)
        rec = folder / "survey.jsonl"
        rec.write_bytes(rec.read_bytes() + b"\n")
        return out

    monkeypatch.setattr(rsb, "_site_survey_report", swap)
    rc, rep = _write_report(tmp_path, folder, fit, final)
    assert rc == 2 and not rep["ok"] and rep["reasons"][0] == "records_changed", rep["reasons"]
    assert rep["raw"][0]["sha256"] != hashlib.sha256((folder / "survey.jsonl").read_bytes()).hexdigest()


def test_an_ok_withdrawn_while_the_report_is_written_closes_the_supplement(tmp_path, settings, monkeypatch):
    """Codex C3a round 3 P2: the final comparison covers each record's .ok (there or not, and its hash)."""
    folder, fit, final = _report_parts(tmp_path, settings, graph_end=(0.02, 0.0, 0.0))
    inner = rsb._site_survey_report

    def withdraw(**kw):
        out = inner(**kw)
        (folder / "survey.jsonl.ok").unlink()
        return out

    monkeypatch.setattr(rsb, "_site_survey_report", withdraw)
    erase = {"verdict": "fail", "map_id": final["map_id"], "reasons": ["person_suspected"],
             "fixed_objects_sha256": _fixed_sha()}
    rc, rep = _write_report(tmp_path, folder, fit, final, erase=erase)
    assert rc == 2 and rep["reasons"][0] == "records_changed" and rep["supplement_possible"] is False


@pytest.mark.parametrize("end, drop_ok, expect", [((0.02, 0.0, 0.0), False, True), ((0.20, 0.0, 0.0), False, False),
                                                  ((0.02, 0.0, 0.0), True, False), (None, False, False)])
def test_a_supplement_is_offered_only_for_a_person_on_a_drive_that_ended_on_its_start(tmp_path, settings, end, drop_ok,
                                                                                     expect):
    """Plan 2.2-9 (Codex 16th round P2): [보충 주행] only when the erase check's person_suspected is the one reason, the
    main drive's end node stopped within the start tolerance of the taped start (not 0.20 m off), and its .ok is
    there."""
    folder, fit, final = _report_parts(tmp_path, settings, graph_end=end, drop_ok=drop_ok)
    erase = {"verdict": "fail", "map_id": final["map_id"], "reasons": ["person_suspected"],
             "fixed_objects_sha256": _fixed_sha()}
    rc, rep = _write_report(tmp_path, folder, fit, final, erase=erase)
    assert rep["supplement_end_ok"] is (end == (0.02, 0.0, 0.0))
    # plan 2.7-3: 5 a supplement drive is needed; a record without its .ok is an input refusal (2)
    assert rc == (5 if expect else 2 if drop_ok else 1) and not rep["ok"], rep["reasons"]
    assert rep["supplement_possible"] is expect, rep["reasons"]


def rs_hint(fix):
    from forklift_core.live import real_site as rs

    return rs.FIX_HINT[fix]


# --- `all`: the build folder, the input copies, the runner and the report (plan 2.7-1/2) -------------------------------
FAKE_RUNNER = """#!/bin/bash
# TEST ONLY: stands in for deploy/survey/real_survey_build.sh -- leaves the parts FAKE_SRC holds in the build folder
BUILD=$1; SURVEY=$2; FINAL=$3
printf '%s\\n' "$VEHICLE" "$LIDAR" "$LAYER" "$PARAMS" "$SURVEY" "$FINAL" > "$BUILD/runner_args"
printf '%s\\n' "${NO_AUTO_ERASE:-}" > "$BUILD/runner_env"
printf '%s\\n' "${LAYOUT:-}" > "$BUILD/runner_layout"
[ -n "${FAKE_RC:-}" ] && { printf 'fake_reason\\n' > "$BUILD/runner_reason"; exit "$FAKE_RC"; }
mkdir -p "$BUILD/final"
cp "$FAKE_SRC/final.json" "$BUILD/final/build_report.json"
cp "$FAKE_SRC/fit.json" "$BUILD/fit.json"
cp "$FAKE_SRC/check.json" "$BUILD/site_check.json"
[ -n "${FAKE_L4:-}" ] && "$VENV_PY" "$FAKE_SRC/l4.py" "$BUILD" "$SURVEY" "$FINAL" "$FAKE_SRC/l4_bridge" > "$BUILD/l4.json"
printf 'sha256:fake\\n' > "$BUILD/image_id"
exit 0
"""


def _all(tmp_path, folder, fit, final, *, l4=True, rc=None, erase=None, **kw):
    src = tmp_path / "src"
    src.mkdir(exist_ok=True)
    (src / "final.json").write_text(json.dumps(final))
    (src / "fit.json").write_bytes(fit.read_bytes())
    (src / "check.json").write_bytes((tmp_path / "check.json").read_bytes())
    runner = tmp_path / "runner.sh"
    runner.write_text(FAKE_RUNNER)
    # the L4 pass the runner leaves: bound to the build's own copies (as the real l4 command writes it)
    st = rsb.load_settings(VEHICLE, LIDAR)
    (src / "l4.py").write_text(
        "import hashlib, json, sys\nfrom pathlib import Path\n"
        "build, survey = Path(sys.argv[1]), Path(sys.argv[2])\n"
        "k = json.loads((build / 'inputs.json').read_text())['kinds']\n"
        "h = lambda p: hashlib.sha256(p.read_bytes()).hexdigest()\n"
        f"print(json.dumps({{'verdict': 'pass', 'stage': 'run', 'map_id': {final['map_id']!r}, "
        "'record_sha256': h(survey / 'survey.jsonl'), 'layer_sha256': h(build / 'inputs' / k['layer']), "
        "'slam_params_sha256': h(build / 'inputs' / k['slam_params']), 'image': 'sha256:fake', "
        "'bundle': str(Path(sys.argv[3]).resolve()), 'bridge_token': 'tok', "
        f"'code_sha256': {rsb.code_sha256()!r}, 'client_pycache_prefix': str((build / 'l4_pycache').resolve()), "
        "'socket': str((build / 'l4_sock' / 'slam.sock').resolve()), "
        f"'laser_xyz_yaw': {[float(v) for v in st.laser_xyz_yaw]!r}, 'lidar_sha256': {st.lidar_sha256!r}, "
        f"'chassis_sha256': {st.chassis_sha256!r}, 'calibration_id': {st.calibration_id!r}, "
        # bundle 5b: the no-return policy the L4 judged with (the test lidar file clears nothing: disabled)
        f"'no_return': {rsb.l4_no_return_head(st, REPO / 'config/real/obstacle_layer_real.yaml')!r}}}))\n"
        "(build / 'l4_container.json').write_text(json.dumps([{'Image': 'sha256:fake', "
        "'Config': {'Labels': {'forklift.l4_token': 'tok'}, 'Cmd': ['bash', '-c', "
        f"{rsb.L4_BRIDGE_SCRIPT!r}]}}, 'Mounts': ["
        "{'Destination': '/params/slam.yaml', 'Source': str((build / 'inputs' / k['slam_params']).resolve())}, "
        "{'Destination': '/bundle', 'Source': str(Path(sys.argv[3]).resolve())}, "
        "{'Destination': '/run/slam', 'Source': str((build / 'l4_sock').resolve())}, "
        f"{{'Destination': '/workspace', 'Source': {str(rsb.ROOT)!r}}}, "
        "{'Destination': '/out', 'Source': str((build / 'l4_bridge').resolve())}]}]))\n"
        "import shutil\n(build / 'l4_bridge').mkdir(exist_ok=True)\n"
        "shutil.copyfile(Path(sys.argv[4]) / 'params_1.yaml', build / 'l4_bridge' / 'params_1.yaml')\n")
    from forklift_core.live import site_record as sr

    start = _l4_start({"start_rear": sr.load_site_record(folder / "site_record.yaml").start_rear})
    bridge_params(rsb.SLAM_PARAMS, src / "l4_bridge", start)  # what a bridge on the build's copy (same bytes) writes
    env = {"FAKE_SRC": str(src), "VENV_PY": sys.executable, **({"FAKE_L4": "1"} if l4 else {}),
           **({"FAKE_RC": str(rc)} if rc is not None else {})}
    # the fake passes have no files for the erase check: it is left out (``not_run``) unless a test gives one
    return rsb.build_all(folder, site_layout=LAYOUT, vehicle=VEHICLE, lidar=LIDAR, runner=runner, env=env,
                         erase=erase or (lambda *a, **kw: None), **kw)


def test_all_reserves_a_build_copies_the_inputs_and_writes_the_report(tmp_path, settings):
    """Plan 2.7-1/2: ``b<k>/`` is taken by making it, the settings are copied under ``b<k>/inputs/`` at their
    repository paths and the runner gets the copies; the final bundle is ``<folder>b<k>`` beside the folder; the
    report is ``site_survey_b<k>.json`` (before C3c the erase check has not run: not registrable)."""
    folder, fit, final = _report_parts(tmp_path, settings)
    rc, line = _all(tmp_path, folder, fit, final)
    build = folder / "b1"
    assert line["build"] == str(build) and line["report"] == str(folder / "site_survey_b1.json")
    args = (build / "runner_args").read_text().splitlines()
    rel = LIDAR.relative_to(REPO)
    assert args[:4] == [str(build / "inputs" / "config/real/vehicle.yaml"), str(build / "inputs" / rel),
                        str(build / "inputs" / "config/real/obstacle_layer_real.yaml"),
                        str(build / "inputs" / rsb.SLAM_PARAMS.relative_to(REPO))]
    assert args[4:] == [str(build / "survey"), str(folder.parent / f"{folder.name}b1")]  # the build's own copy
    assert sorted(f.name for f in (build / "survey").iterdir()) == ["site_record.yaml", "survey.jsonl",
                                                                  "survey.jsonl.ok"]
    rep = json.loads((folder / "site_survey_b1.json").read_text())
    assert rc == 2 and rep["reasons"] == ["erase_not_run"], rep["reasons"]  # the fake passes give no erase block
    assert line["registrable"] is False and line["fix"] == "rebuild" and line["hint"] == rs_hint("rebuild")
    assert rep["inputs"]["changed"] == [] and rep["inputs"]["bridge_image"] == "sha256:fake"
    assert json.loads((build / "inputs.json").read_text())["kinds"]["lidar"] == rel.as_posix()
    _rc2, line2 = _all(tmp_path, folder, fit, final)  # the next build is b2, the first left as it was
    assert line2["build"] == str(folder / "b2") and (folder / "site_survey_b2.json").exists()


@pytest.mark.parametrize("rc, l4, expect, reason", [(3, True, 3, "fake_reason"), (2, True, 2, "fake_reason"),
                                                    (None, False, 1, "build_incomplete: l4")])
def test_all_reports_a_runner_that_stopped_or_left_a_part_out(tmp_path, settings, rc, l4, expect, reason):
    folder, fit, final = _report_parts(tmp_path, settings)
    got, line = _all(tmp_path, folder, fit, final, l4=l4, rc=rc)
    assert got == expect and line["reason"] == reason and line["report"] is None
    assert line["registrable"] is False and line["refusals"] == [] and line["fix"] is None  # no report, no verdict
    assert not (folder / "site_survey_b1.json").exists()


def test_all_refuses_a_settings_file_outside_the_repository(tmp_path, settings):
    folder, fit, final = _report_parts(tmp_path, settings)
    outside = tmp_path / "lidar.yaml"
    outside.write_bytes(LIDAR.read_bytes())
    rc, line = rsb.build_all(folder, site_layout=LAYOUT, vehicle=VEHICLE, lidar=outside, runner=tmp_path / "none.sh")
    assert rc == 2 and line["reason"].startswith("input_refused: ValueError: input_outside_repo")


def test_all_refuses_a_folder_that_is_not_a_survey_with_its_line(tmp_path):
    """Codex C3a round 4 P2: exit 2 and the JSON line, no b<k>/ made."""
    rc, line = rsb.build_all(tmp_path / "nowhere", site_layout=LAYOUT, vehicle=VEHICLE, lidar=LIDAR)
    assert rc == 2 and line["reason"].startswith("input_refused: not a survey folder") and line["build"] is None


def test_a_vehicle_naming_its_chassis_by_an_absolute_path_is_refused(tmp_path):
    """Codex C3a round 4 P2: the copied vehicle.yaml would still read the original chassis files."""
    import yaml

    data = yaml.safe_load(VEHICLE.read_text())
    data["chassis_model"] = str((VEHICLE.parent / data["chassis_model"]).resolve())
    vehicle = tmp_path / "vehicle.yaml"
    vehicle.write_text(yaml.safe_dump(data))
    (tmp_path / "b1").mkdir()
    with pytest.raises(ValueError, match="input_chassis_absolute"):
        rsb.copy_inputs(tmp_path / "b1", vehicle=vehicle, lidar=LIDAR, layer=rsb.LAYER, slam_params=rsb.SLAM_PARAMS,
                        site_layout=LAYOUT)


def test_all_reports_a_build_folder_it_cannot_make_with_its_line(tmp_path, settings, monkeypatch):
    """Codex C3a round 5 P2: the folder reads but takes no b<k>/ -- exit 3 and the JSON line."""
    folder, _fit, _final = _report_parts(tmp_path, settings)

    def refuse(folder):
        raise PermissionError(13, "Permission denied", str(folder / "b1"))

    monkeypatch.setattr(rsb, "reserve_build", refuse)
    rc, line = rsb.build_all(folder, site_layout=LAYOUT, vehicle=VEHICLE, lidar=LIDAR)
    assert rc == 3 and line["reason"].startswith("environment: cannot reserve a build") and line["build"] is None


def test_the_instance_keys_are_the_bridge_s():
    """The keys the report leaves out of the bridge's parameter check are the ones real_slam_bridge.instance_params
    puts over the mapping parameters (read from its source: the module needs ROS)."""
    import ast

    src = (REPO / "ros2/src/forklift_ros/forklift_ros/real_slam_bridge.py").read_text()
    fn = next(n for n in ast.walk(ast.parse(src)) if isinstance(n, ast.FunctionDef) and n.name == "instance_params")
    calls = [n for n in ast.walk(fn) if isinstance(n, ast.Call) and getattr(n.func, "attr", None) == "update"]
    assert len(calls) == 1 and tuple(k.arg for k in calls[0].keywords) == rsb.INSTANCE_KEYS


def test_a_report_judged_with_settings_other_than_the_copies_is_refused(tmp_path, settings):
    """Codex C3a round 7 P2: the vehicle calibration read back from the build's copies must be the one judged with
    (the report command now reads the copies itself; the writer still checks a caller that passes others)."""
    import dataclasses

    folder, fit, final = _report_parts(tmp_path, settings)
    l4 = _l4_pass(folder, tmp_path / "b1", settings, final["map_id"])
    rep = rsb.site_survey_report(
        survey=folder, final_raw=json.dumps(final).encode(), fit_raw=fit.read_bytes(),
        site_check=json.loads((tmp_path / "check.json").read_text()), l4=l4, erase=None,
        inputs=rsb.input_block(tmp_path / "b1" / "inputs", "sha256:img"),
        settings=dataclasses.replace(settings, calibration_id="other"), layout_path=LAYOUT,
        l4_container=_container(tmp_path / "b1", l4))
    assert "settings_not_the_copies" in rep["reasons"] and rsb.report_exit(rep) == 2


def test_the_runner_starts_the_l4_bridge_with_the_command_the_report_checks(tmp_path):
    """Codex C3a round 9 P1: the runner passes the tool's script unchanged (command substitution keeps its final
    newline through the x guard) and the report accepts only that exact command."""
    import subprocess

    src = (REPO / "deploy/survey/real_survey_build.sh").read_text()
    assert '"$IMAGE_ID" bash -c "$L4SCRIPT"' in src and '--entrypoint ""' in src
    import re

    block = src[src.index('docker run -d --name "$L4N"'):src.index('bash -c "$L4SCRIPT"')]
    dests = [m.split(":")[1] for m in re.findall(r'-v "([^"]+)"', block)]
    assert sorted(dests) == sorted(rsb.L4_MOUNTS)  # the runner mounts exactly what the report checks
    capture = 'L4SCRIPT=$("$@" && printf x) || exit 3; L4SCRIPT=${L4SCRIPT%x}; printf %s "$L4SCRIPT"'
    assert 'L4SCRIPT=$("${TOOL[@]}" l4-script && printf x) || stop 3' in src
    got = subprocess.run(["bash", "-c", capture, "_", sys.executable, str(REPO / "tools/real_survey_build.py"),
                          "l4-script"], capture_output=True, text=True, check=True).stdout
    ok = {"Cmd": ["bash", "-c", got], "Entrypoint": None}
    assert got == rsb.L4_BRIDGE_SCRIPT and rsb._bridge_command_is_the_runner_s(ok)
    assert not rsb._bridge_command_is_the_runner_s({**ok, "Cmd": ["bash", "-c", got + "# -p output_dir:=/out\n"]})
    # Codex C3a round 10: an image entrypoint in front of the command; a tool that fails is not an empty script
    assert not rsb._bridge_command_is_the_runner_s({**ok, "Entrypoint": ["/ros_entrypoint.sh"]})
    failed = subprocess.run(["bash", "-c", capture, "_", "false"], capture_output=True, text=True, check=False)
    assert failed.returncode == 3 and failed.stdout == ""
    # Codex C3a rounds 16-17: every l4 call (the pre-check and the check) reads an empty bytecode cache the runner
    # made for it with mkdir (which fails on an existing folder), not the checkout's older .pyc
    calls = [ln for ln in src.splitlines() if '"${L4ARGS[@]}"' in ln]
    assert len(calls) == 2
    for ln in calls:
        cache = re.match(r'PYTHONPYCACHEPREFIX="\$BUILD/(\w+)" "\$\{TOOL\[@\]\}" "\$\{L4ARGS\[@\]\}"', ln)
        assert cache, ln
        made = [m for m in re.findall(r'^mkdir ([^|]+)\|\|', src, re.M) if f'"$BUILD/{cache[1]}"' in m]
        assert made and src.index(made[0]) < src.index(ln)
    assert len({re.match(r'PYTHONPYCACHEPREFIX="([^"]+)"', ln)[1] for ln in calls}) == 2


def test_the_code_hash_follows_the_code_l4_runs(tmp_path):
    """Codex C3a round 13 P1: a change to any file of the judged code changes the hash L4 records."""
    import shutil

    root = tmp_path / "root"
    for t in rsb.CODE_TREES:
        shutil.copytree(REPO / t, root / t, ignore=shutil.ignore_patterns("__pycache__"))
    for f in rsb.CODE_FILES:
        (root / f).parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(REPO / f, root / f)
    before = rsb.code_sha256(root)
    assert before == rsb.code_sha256(REPO)
    f = root / "src/forklift_core/localization/slam_map.py"
    f.write_text(f.read_text() + "\n# changed\n")
    assert rsb.code_sha256(root) != before



# --- the pass's files bound where they are made (C3c-2 Codex rounds 3-4) ---------------------------------------------
@pytest.mark.parametrize("edit", ["sends", "nodes", "no_sends_hash", "no_listing"])
def test_pass_files_changed_after_they_were_made_are_no_bundle(tmp_path, settings, edit):
    """The drive hashes the rows as it writes them and the read-back container the dump right after the dumper: rows
    or nodes edited after that (or a pass without the hashes) are no bundle of this pass."""
    folder, _ = _epoch(tmp_path, settings)
    if edit == "sends":
        p = tmp_path / "drive" / "sends.jsonl"
        p.write_text(p.read_text().replace('"processed"', '"processed" ', 1))
        want = "drive/sends.jsonl"
    elif edit == "nodes":
        p = tmp_path / "readback" / "dump" / "nodes.csv"
        p.write_text(p.read_text() + "\n")
        want = "readback/dump/nodes.csv"
    elif edit == "no_sends_hash":
        d = json.loads((tmp_path / "drive" / "drive.json").read_text())
        del d["sends_sha256"]
        (tmp_path / "drive" / "drive.json").write_text(json.dumps(d))
        want = "drive/sends.jsonl"
    else:
        (tmp_path / "readback" / "dump_sha256.txt").unlink()
        want = "readback/dump/nodes.csv"
    report = _bundle(tmp_path, folder, settings)
    assert want in report["pass_files_changed"]
    assert not report["ok"] and not report["bundle_written"] and not (tmp_path / "bundle").exists()


@pytest.mark.parametrize("name", ["graph.json", "grid.u8"])
def test_a_dump_edited_after_the_dumper_fails_the_finalize(tmp_path, settings, name):
    folder, _ = _epoch(tmp_path, settings)
    p = tmp_path / "readback" / "dump" / name
    p.write_bytes(p.read_bytes()[:-1] + bytes([p.read_bytes()[-1] ^ 1]) if name == "grid.u8"
                  else p.read_bytes().replace(b'"scans": 3', b'"scans": 4'))
    report = _bundle(tmp_path, folder, settings)
    assert report["finalize"]["dump_changed"] == [name] and not report["finalize"]["ok"]
    assert not report["bundle_written"] and not (tmp_path / "bundle").exists()


def test_a_graph_replaced_after_its_check_is_not_published(tmp_path, settings, monkeypatch):
    """The bundle publishes the graph the read-back loaded: its copies are hashed against ``input_sha256.txt`` before
    the rename, so a file replaced between the pass check and the copy is not published."""
    folder, _ = _epoch(tmp_path, settings)
    real = rsb._graph_is_this_pass

    def then_replaced(*args, **kw):
        out = real(*args, **kw)
        (tmp_path / "bridge" / "bundle" / "map.data").write_bytes(b"other data")
        return out

    monkeypatch.setattr(rsb, "_graph_is_this_pass", then_replaced)
    report = _bundle(tmp_path, folder, settings)
    assert report["this_pass"]["ok"] and report["graph_not_the_readbacks"] == ["map.data"]
    assert not report["ok"] and not report["bundle_written"] and not (tmp_path / "bundle").exists()
    assert not [p for p in tmp_path.iterdir() if p.name.startswith(".")]


def _fsync_log(monkeypatch):
    """Each fsync by the path its descriptor names, and each rename / link, in order."""
    import os

    log = []
    real_fsync, real_rename, real_link = os.fsync, os.rename, os.link

    def fsync(fd):
        log.append(("fsync", os.readlink(f"/proc/self/fd/{fd}")))
        return real_fsync(fd)

    def rename(a, b):
        log.append(("rename", str(b)))
        return real_rename(a, b)

    def link(a, b):
        log.append(("link", str(b)))
        return real_link(a, b)

    monkeypatch.setattr(rsb.os, "fsync", fsync)
    monkeypatch.setattr(rsb.os, "rename", rename)
    monkeypatch.setattr(rsb.os, "link", link)
    return log


def test_the_bundle_and_its_report_are_synced_before_and_after_they_are_named(tmp_path, settings, monkeypatch):
    """Each bundle file and its folder are synced before the rename, the parent after it; the report's folder after
    the link -- a power cut leaves the published names pointing at whole files (plan 2.6, lead 2026-12-04)."""
    folder, _ = _epoch(tmp_path, settings)
    log = _fsync_log(monkeypatch)
    assert rsb.main(_bundle_args(tmp_path, folder)) == 0
    at = {e: i for i, e in enumerate(log)}
    renamed = at[("rename", str(tmp_path / "bundle"))]
    linked = at[("link", str(tmp_path / "report.json"))]
    synced = [(i, Path(p)) for i, (kind, p) in enumerate(log) if kind == "fsync"]
    names = {"map.posegraph", "map.data", "grid.npz", "manifest.json"}
    files = {p.name for i, p in synced if i < renamed and p.parent.name.startswith(".bundle.")}
    assert files == names
    assert any(i < renamed and p.name.startswith(".bundle.") and p.parent == tmp_path for i, p in synced)
    assert any(i > renamed and p == tmp_path for i, p in synced)
    assert any(i > linked and p == tmp_path for i, p in synced)


def test_a_folder_that_cannot_be_synced_is_an_environment_failure(tmp_path, settings, monkeypatch, capsys):
    """The parent's sync failing after the rename: the bundle may not survive a power cut -- exit 3, named."""
    import os

    folder, _ = _epoch(tmp_path, settings)
    real = os.fsync

    def fsync(fd):
        if os.readlink(f"/proc/self/fd/{fd}") == str(tmp_path):
            raise OSError(5, "Input/output error")
        return real(fd)

    monkeypatch.setattr(rsb.os, "fsync", fsync)
    assert rsb.main(_bundle_args(tmp_path, folder)) == 3
    assert "report_not_durable" in capsys.readouterr().out



# --- the mask (C3c-2 D3-D5) ------------------------------------------------------------------------------------------
PARAMS = REPO / "ros2" / "src" / "forklift_bringup" / "config" / "slam_toolbox_real_survey.yaml"
PERSON = (7.5, 0.5, 0.2)  # outside the example zone [-1, 6, -2.5, 2.5], in front of the room's x = 9 wall


def _karto_readback(pass_dir, settings, folder, origin=(0.0, 0.0, 0.0), keep_masked=False, keys=None):
    """Replace a fake pass's read-back with the map Karto makes of the scans the drive sent and slam_toolbox
    processed, at the poses sent (a perfect graph: nodes = odometry)."""
    se = rsb.survey_erase
    rows = [json.loads(x) for x in (pass_dir / "drive" / "sends.jsonl").read_text().splitlines()]
    d = json.loads((pass_dir / "drive" / "drive.json").read_text())
    params = rsb.rse.karto_params(PARAMS)
    laser = se.laser_model(d["laser"]["range_min_m"], d["laser"]["range_max_m"], params["max_laser_range"])
    lx, ly, _z, lyaw = settings.laser_xyz_yaw
    inputs = rsb.make_inputs(rsb.survey_paths(folder), settings, origin_rear=origin, send_all=keys)
    scans = []
    for s, r in zip(inputs.sends(), rows, strict=True):
        if r["status"] != "processed":
            continue
        ranges = np.array(s.scan.ranges_m, float)
        if not keep_masked:
            ranges[r.get("nan_beams") or []] = np.nan
        pose = rsb.rse.compose(s.candidate.base, (lx, ly, lyaw))
        scans.append(se.karto_scan(pose, ranges, s.scan.angle_min_rad, s.scan.angle_increment_rad))
    grid = se.karto_dims(scans, laser, params["resolution"])
    values = se.occupancy(se.recount(grid, scans, laser), params["min_pass_through"], params["occupancy_threshold"])
    cells = np.select([values == 100, values == 0], [100, 255], 0).astype(np.uint8)
    rb = pass_dir / "readback"
    (rb / "dump" / "grid.u8").write_bytes(cells.tobytes())
    graph = json.loads((rb / "dump" / "graph.json").read_text())
    graph.update(width=grid.width, height=grid.height, origin=list(grid.offset), resolution_m=params["resolution"])
    (rb / "dump" / "graph.json").write_text(json.dumps(graph))
    np.savez(rb / "map.npz", data=values, origin=np.array([*grid.offset, 0.0]), resolution_m=params["resolution"])
    _rehash_dump(pass_dir)


def _person_survey(tmp_path, settings, people):
    folder = tmp_path / "hall-a_s1"
    folder.mkdir(parents=True)
    ms.write_survey(folder / "survey.jsonl", scan_lead_s=1.5, room=ms.ROOM_WIDE, beams=720, ok_marker=True,
                    people=tuple(people), header={**_header(settings), "survey": {"name": "hall-a", "drive": 1,
                                                                                  "site_record_sha256": SITE_SHA}})
    (folder / "site_record.yaml").write_bytes(SITE_RECORD.read_bytes())
    return folder


def _zone_of(folder):
    from forklift_core.live import site_record as sr

    return tuple(float(v) for v in sr.load_site_record(Path(folder) / "site_record.yaml").zone)


def _pass(pass_dir, settings, folder, *, fit=None, mask=None, out=None, keep_masked=False, send_all=None,
          fallback=None):
    """One pass of a build as the runner leaves it: drive (with ``fit`` = (fit, first report), ``mask``, the
    selection ``send_all`` (a select.json) and the mask's ``fallback`` pass), a Karto read-back of what it sent, the
    bundle and its build report."""
    from forklift_core.localization import slam_link

    paths = rsb.survey_paths(folder)
    _p, records = rsb.check_records(paths, settings)
    view = None
    if fit is not None:
        view, why = rsb.read_fit(fit[0], records=records, settings=settings, first_report=fit[1],
                                 site_record=folder / "site_record.yaml")
        assert why is None
    keys = sent = None
    if send_all is not None:
        raw = Path(send_all).read_bytes()
        keys = [tuple(k) for k in json.loads(raw)["keys"]]
        sent = {"sha256": hashlib.sha256(raw).hexdigest(), "keys": len(keys)}
    masker = sha = None
    if mask is not None:
        masker, sha = rsb.rse.load_masker(mask, first_report_sha256=view["report_sha256"], fit_sha256=view["sha256"],
                                          slam_params=PARAMS, laser_xyz_yaw=settings.laser_xyz_yaw,
                                          origin_cur=view["origin_rear"], zone=_zone_of(folder),
                                          mask_sha256=hashlib.sha256(Path(mask).read_bytes()).hexdigest(),
                                          transform=json.loads(Path(fit[0]).read_text())["transform"],
                                          records=records, fallback_pass=fallback,
                                          send_all_sha256=None if sent is None else sent["sha256"])
    origin = view["origin_rear"] if view else (0.0, 0.0, 0.0)
    bridge = FakeBridge()
    rsb.drive(rsb.make_inputs(paths, settings, origin_rear=origin, send_all=keys), bridge, pass_dir / "drive",
              records=records, settings=settings, fit=view, pass_id="p" * 32, masker=masker, mask_sha256=sha,
              send_all=sent)
    rows = [json.loads(x) for x in (pass_dir / "drive" / "sends.jsonl").read_text().splitlines()]
    bridge_dir, rb = pass_dir / "bridge", pass_dir / "readback"
    (bridge_dir / "bundle").mkdir(parents=True)
    (bridge_dir / "bundle" / "map.posegraph").write_bytes(b"graph" + pass_dir.name.encode())
    (bridge_dir / "bundle" / "map.data").write_bytes(b"data" + pass_dir.name.encode())
    (rb / "dump").mkdir(parents=True)
    (bridge_dir / "pass_id").write_text("p" * 32 + "\n")
    (rb / "pass_id").write_text("p" * 32 + "\n")
    (rb / "input_sha256.txt").write_text("".join(
        f"{hashlib.sha256((bridge_dir / 'bundle' / n).read_bytes()).hexdigest()}  /bundle/{n}\n"
        for n in ("map.posegraph", "map.data")))
    (bridge_dir / "bridge_status.json").write_text(json.dumps({"ok": True, "pending": 0}))
    (bridge_dir / "serialize.log").write_text("result=0\nserialize exit 0\n")
    (pass_dir / "bridge_container_exit").write_text("0\n")
    (rb / "dump" / "graph.json").write_text(json.dumps({"scans": 3, "vertices": 3, "edges": 2}))
    (rb / "map_grab.json").write_text(json.dumps({"settled": True}))
    lines = ["unique_id,state_id,stamp_s,x,y,yaw,odom_x,odom_y,odom_yaw"]
    lines += [f"{i},{i},{r['stamp_s']!r},{r['odom'][0]!r},{r['odom'][1]!r},{r['odom'][2]!r},{r['odom'][0]!r},"
              f"{r['odom'][1]!r},{r['odom'][2]!r}" for i, r in enumerate(x for x in rows if x["status"] == "processed")]
    (rb / "dump" / "nodes.csv").write_text("\n".join(lines) + "\n")
    _karto_readback(pass_dir, settings, folder, origin, keep_masked=keep_masked, keys=keys)
    report = rsb.bundle(survey=folder, drive_dir=pass_dir / "drive", bridge_dir=bridge_dir,
                        container_exit=pass_dir / "bridge_container_exit", readback=rb, slam_params=PARAMS,
                        image="sha256:" + "b" * 64, settings=settings, out=out or pass_dir / "bundle",
                        report_out=pass_dir / "build_report.json")
    assert report["bundle_written"], report
    return report, bridge


def _build(folder, settings, k, F=(0.0, 0.0, 0.0), edit=None):
    """b<k> up to its mask: the survey copy, the first pass and a fit with transform ``F``."""
    b = folder / f"b{k}"
    (b / "survey").mkdir(parents=True)
    for n in ("survey.jsonl", "survey.jsonl.ok", "site_record.yaml"):
        (b / "survey" / n).write_bytes((folder / n).read_bytes())
    report, _ = _pass(b / "first", settings, folder)
    raw = (b / "first" / "build_report.json").read_bytes()
    fit = {"ok": True, "problems": [], "transform": list(F), "origin_rear": list(F), "records": report["records"],
           "settings": rsb.settings_view(settings), "report_sha256": hashlib.sha256(raw).hexdigest(),
           "first_map_id": report["map_id"], "site_record_sha256": SITE_SHA,
           "marks": {"mark_1": "M1", "mark_2": "M2", "mark_3": "M3"}}
    (b / "fit.json").write_text(json.dumps(fit))
    if edit is not None:
        (b / "mask_edit.json").write_text(json.dumps(edit))
    return b


def _mask(b, *extra):
    return rsb.main(["mask", str(b), "--slam-params", str(PARAMS), "--vehicle", str(VEHICLE), "--lidar", str(LIDAR),
                     *extra])


def _final(b, settings, folder, keep_masked=False):
    return _pass(b / "final", settings, folder, fit=(b / "fit.json", b / "first" / "build_report.json"),
                 mask=b / "mask.json", out=folder.parent / f"{folder.name}{b.name}", keep_masked=keep_masked)


def _control(b, settings, folder):
    return _pass(b / "control", settings, folder, fit=(b / "fit.json", b / "first" / "build_report.json"))


SYNTH_LAYOUT = REPO / "tests" / "fixtures" / "survey" / "synth_room_layout.yaml"


def _copies(b):
    """The build's copies of the SLAM parameters and the layout where ``all`` makes them (``copy_inputs``:
    b<k>/inputs/<parameters> and b<k>/site_layout.yaml -- Codex C3c-2b-2 code round 3)."""
    (b / "inputs").mkdir(exist_ok=True)
    params, layout = b / "inputs" / PARAMS.name, b / "site_layout.yaml"
    for src, dest in ((PARAMS, params), (SYNTH_LAYOUT, layout)):
        if not dest.exists():
            dest.write_bytes(src.read_bytes())
    return params, layout


def _erase(b, settings, folder):
    params, layout = _copies(b)
    return rsb.rse.erase_check(b, final_bundle=folder.parent / f"{folder.name}{b.name}", settings=settings,
                               slam_params=params, layout_path=layout, make_inputs=rsb.make_inputs)


@pytest.fixture(scope="module")
def person_build(tmp_path_factory, settings):
    """A person outside the zone for the first 7 s: b1 run through as the runner does -- the first pass, the fit, the
    mask, the control pass and the final pass with the mask. ``(folder, b1, the final's bridge)``."""
    tmp = tmp_path_factory.mktemp("person")
    folder = _person_survey(tmp, settings, [(*PERSON, 0.0, 7.0)])
    b = _build(folder, settings, 1)
    assert _mask(b) == 0
    _control(b, settings, folder)
    _report, bridge = _final(b, settings, folder)
    return folder, b, bridge


def test_the_mask_takes_a_person_seen_and_then_seen_through(person_build):
    """Plan 2.3-1: the 0.25 s samples pass the person's cells after it left -- one person-sized auto entry there, on
    the first map, in the first chain bound to the first pass's files."""
    folder, b, _ = person_build
    mask = json.loads((b / "mask.json").read_text())
    assert mask["kind"] == "survey_mask/1" and mask["build"] == 1 and not mask["empty"]
    assert [e["source"] for e in mask["entries"]] == ["auto"]
    e = mask["entries"][0]
    assert math.dist(e["centre"], PERSON[:2]) < PERSON[2] + 0.1 and 0.2 <= e["diameter_m"] <= 0.8
    first = json.loads((b / "first" / "build_report.json").read_text())
    assert e["map_id"] == first["map_id"] == mask["first_map_id"]
    chain = mask["chains"]["first"]
    assert chain["folder"] == "b1/first" and chain["P"] == [0.0, 0.0, 0.0]
    assert chain["files"] == {f"b1/first/{k}": hashlib.sha256((b / "first" / k).read_bytes()).hexdigest()
                              for k in (*rsb.rse.PASS_FILES, "build_report.json")}
    assert mask["fit_sha256"] == hashlib.sha256((b / "fit.json").read_bytes()).hexdigest()
    assert rsb.main(["mask-empty", str(b / "mask.json"), "--sha256",
                     hashlib.sha256((b / "mask.json").read_bytes()).hexdigest()]) == 1


def test_the_final_drive_sends_the_masked_beams_as_nan(person_build, settings):
    """C3c-2 D5: the beams ending on the person go as NaN while it was there, none after; every row names its NaN
    beams and drive.json the mask; the bundle records the mask it was made with."""
    folder, b, bridge = person_build
    report = json.loads((b / "final" / "build_report.json").read_text())
    rows = [json.loads(x) for x in (b / "final" / "drive" / "sends.jsonl").read_text().splitlines()]
    d = json.loads((b / "final" / "drive" / "drive.json").read_text())
    sha = hashlib.sha256((b / "mask.json").read_bytes()).hexdigest()
    assert d["mask"]["sha256"] == sha == report["mask_sha256"]
    assert all("nan_beams" in r for r in rows) and d["mask"]["scans_with_nan"] > 0
    assert d["mask"]["beams"] == sum(len(r["nan_beams"]) for r in rows)
    t0 = rows[0]["stamp_s"]
    for r, got in zip(rows, bridge.got, strict=True):
        assert np.flatnonzero(np.isnan(got.ranges_m)).tolist() == sorted(
            set(r["nan_beams"]) | set(np.flatnonzero(~np.isfinite(_sent_ranges(folder, settings, r))).tolist()))
        if r["nan_beams"]:
            assert r["stamp_s"] - t0 < 9.0  # the person left at 7 s (the record starts 1.5 s before the first scan)
    manifest = json.loads((folder.parent / f"{folder.name}b1" / "manifest.json").read_text())
    assert manifest["mask_sha256"] == sha


_SENT: dict = {}


def _sent_ranges(folder, settings, row):
    """The unmasked ranges of a sent scan (the drive regenerated)."""
    key = str(folder)
    if key not in _SENT:
        fit = json.loads((folder / "b1" / "fit.json").read_text())
        inputs = rsb.make_inputs(rsb.survey_paths(folder), settings, origin_rear=fit["origin_rear"])
        _SENT[key] = {s.scan.scan_id: np.asarray(s.scan.ranges_m, float) for s in inputs.sends()}
    return _SENT[key][row["scan_id"]]


def test_a_person_there_the_whole_time_is_not_auto_erased(tmp_path, settings):
    folder = _person_survey(tmp_path, settings, [(*PERSON, 0.0, 600.0)])
    b = _build(folder, settings, 1)
    assert _mask(b) == 0
    mask = json.loads((b / "mask.json").read_text())
    assert mask["empty"] and mask["entries"] == [] and mask["chains"] == {} and mask["dilated"] == {}
    assert rsb.main(["mask-empty", str(b / "mask.json"), "--sha256",
                     hashlib.sha256((b / "mask.json").read_bytes()).hexdigest()]) == 0


def test_the_mask_step_runs_on_a_fit_past_the_start_tolerance(tmp_path, settings):
    """Codex code round 1 P2: the chain past a placement warning -- the mask places with the fit as the drive does."""
    folder = _person_survey(tmp_path, settings, [(*PERSON, 0.0, 600.0)])
    b = _build(folder, settings, 1, F=(0.12, 0.0, 0.0))
    fit = json.loads((b / "fit.json").read_text())
    (b / "fit.json").write_text(json.dumps({**fit, "ok": False}))
    assert _mask(b, "--no-auto-erase") == 0 and (b / "mask.json").is_file()


def test_no_auto_erase_leaves_the_person_and_a_second_mask_is_refused(tmp_path, settings):
    folder = _person_survey(tmp_path, settings, [(*PERSON, 0.0, 7.0)])
    b = _build(folder, settings, 1)
    assert _mask(b, "--no-auto-erase") == 0
    mask = json.loads((b / "mask.json").read_text())
    assert mask["empty"] and mask["no_auto_erase"] is True
    assert _mask(b) == 2  # never over a mask written


@pytest.mark.parametrize("edit", ["first_sends", "first_nodes", "fit", "params"])
def test_a_mask_not_of_these_files_refuses_the_final_drive(person_build, settings, tmp_path, edit):
    """The drive re-reads every chain file and the mask's own bindings before it connects (exit 2)."""
    import shutil

    folder0, b0, _ = person_build
    folder = tmp_path / folder0.name
    shutil.copytree(folder0, folder)
    b = folder / b0.name
    params = PARAMS
    if edit == "first_sends":
        p = b / "first" / "drive" / "sends.jsonl"
        p.write_text(p.read_text() + "\n")
        why = "mask_source_mismatch"
    elif edit == "first_nodes":
        p = b / "first" / "readback" / "dump" / "nodes.csv"
        p.write_text(p.read_text() + "\n")
        why = "mask_source_mismatch"
    elif edit == "fit":
        m = json.loads((b / "mask.json").read_text())
        m["fit_sha256"] = "0" * 64
        (b / "mask.json").write_text(json.dumps(m))
        why = "mask_not_this_build"
    else:
        params = tmp_path / "params.yaml"
        params.write_text(PARAMS.read_text().replace("max_laser_range: 12.0", "max_laser_range: 11.0"))
        why = "mask_not_this_build"
    _p, records = rsb.check_records(rsb.survey_paths(folder), settings)
    view, _ = rsb.read_fit(b / "fit.json", records=records, settings=settings,
                           first_report=b / "first" / "build_report.json", site_record=b / "survey" / "site_record.yaml")
    with pytest.raises(rsb.rse.Refused) as e:
        rsb.rse.load_masker(b / "mask.json", first_report_sha256=view["report_sha256"], fit_sha256=view["sha256"],
                            slam_params=params, laser_xyz_yaw=settings.laser_xyz_yaw, origin_cur=view["origin_rear"],
                            zone=_zone_of(folder), mask_sha256=hashlib.sha256((b / "mask.json").read_bytes()).hexdigest(),
                            transform=json.loads((b / "fit.json").read_text())["transform"])
    assert e.value.reason == why


def test_the_drive_command_refuses_a_mask_before_connecting(person_build, settings, tmp_path, capsys):
    folder, b, _ = person_build
    m = json.loads((b / "mask.json").read_text())
    other = tmp_path / "mask.json"
    other.write_text(json.dumps({**m, "first_report_sha256": "0" * 64}))
    sock = tmp_path / "slam.sock"  # no bridge: a refusal never waits for one
    rc = rsb.main(["drive", str(sock), str(folder), str(tmp_path / "d"), "--laser=" + rsb.laser_arg(settings),
                   "--vehicle", str(VEHICLE), "--lidar", str(LIDAR), "--fit", str(b / "fit.json"),
                   "--first-report", str(b / "first" / "build_report.json"), "--mask", str(other),
                   "--mask-sha256", hashlib.sha256(other.read_bytes()).hexdigest(), "--slam-params", str(PARAMS)])
    assert rc == 2
    assert json.loads((tmp_path / "d" / "drive.json").read_text())["problems"][0][1] == "mask_not_this_build"


def test_a_hand_rectangle_on_an_earlier_build_masks_with_that_builds_chain(person_build, settings):
    """b2 erases with a rectangle drawn on b1's final map: the chain is b1's final pass (site-fitted, P identity),
    bound to its files and its fit; the final drive of b2 masks the beams ending there."""
    folder, b1, _ = person_build
    rect = [PERSON[0] - 0.4, PERSON[0] + 0.4, PERSON[1] - 0.4, PERSON[1] + 0.4]
    edit = {"kind": "survey_mask_edit/1", "rects": [{"build": 1, "rect": rect, "at": "2026-12-05T10:00:00+09:00"}]}
    b2 = _build(folder, settings, 2, edit=edit)
    assert _mask(b2, "--no-auto-erase") == 0
    mask = json.loads((b2 / "mask.json").read_text())
    assert [(e["source"], e["chain"]) for e in mask["entries"]] == [("manual", "b1")]
    final1 = json.loads((b1 / "final" / "build_report.json").read_text())
    chain = mask["chains"]["b1"]
    assert chain["folder"] == "b1/final" and chain["P"] == [0.0, 0.0, 0.0] and mask["entries"][0]["map_id"] == \
        final1["map_id"]
    assert chain["files"]["b1/fit.json"] == hashlib.sha256((b1 / "fit.json").read_bytes()).hexdigest()
    assert mask["mask_edit_sha256"] == hashlib.sha256((b2 / "mask_edit.json").read_bytes()).hexdigest()
    _final(b2, settings, folder)
    d = json.loads((b2 / "final" / "drive" / "drive.json").read_text())
    assert d["mask"]["scans_with_nan"] > 0


def test_a_mask_whose_dilation_touches_the_zone_is_refused_with_its_cells(person_build, settings):
    """A rectangle 3 cm from the zone (x <= 6.0): its cells begin at 6.05, the dilation at 6.0 touches -- exit 4,
    mask_refusal.json naming the cells, no mask."""
    folder, b1, _ = person_build
    edit = {"kind": "survey_mask_edit/1", "rects": [{"build": 1, "rect": [6.03, 6.3, 0.0, 0.2], "at": "t"}]}
    b3 = _build(folder, settings, 3, edit=edit)
    assert _mask(b3, "--no-auto-erase") == 4
    refusal = json.loads((b3 / "mask_refusal.json").read_text())
    assert refusal["kind"] == "survey_mask_refusal/1" and not (b3 / "mask.json").exists()
    assert {round(t["xy"][0], 3) for t in refusal["touching"]} == {6.0}
    assert all(t["chain"] == "b1" and t["sources"][0]["source"] == "manual" for t in refusal["touching"])


def test_a_hand_rectangle_on_a_build_without_a_final_map_is_refused(person_build, settings):
    folder, _b, _ = person_build
    edit = {"kind": "survey_mask_edit/1", "rects": [{"build": 8, "rect": [7.0, 7.2, 0.0, 0.2], "at": "t"}]}
    b9 = _build(folder, settings, 9, edit=edit)
    assert _mask(b9, "--no-auto-erase") == 2
    assert not (b9 / "mask.json").exists() and not (b9 / "mask_refusal.json").exists()



# --- the erase check on real passes (C3c-2 D6-D7) --------------------------------------------------------------------
def test_the_erase_check_passes_a_person_auto_erased_outside_the_zone(person_build, settings):
    """A-b1: the person is gone from the final map (no residual), the zone kept cell for cell against the first map
    carried by the fit and against the control, the pillars exempt as the layout's fixed objects."""
    folder, b, _ = person_build
    block = _erase(b, settings, folder)
    assert block["verdict"] == "pass" and block["reasons"] == [], (block["reasons"], block["metrics"])
    assert block["metrics"]["mask_residual"] == 0 and block["zone_occupancy_lost"] == []
    assert block["alignment"] == {"uncovered": []}
    assert {s_["exempt"] for s_ in block["suspects"]} <= {"P1", "P2", "P3"}
    final = json.loads((b / "final" / "build_report.json").read_text())
    control = json.loads((b / "control" / "build_report.json").read_text())
    fit = json.loads((b / "fit.json").read_text())
    ev = block["evidence"]
    assert block["map_id"] == ev["final_map_id"] == final["map_id"]
    assert ev["two_percent"] == {"kind": "first_fit", "map_id": fit["first_map_id"]}
    assert ev["alignment"] == {"kind": "control", "map_id": control["map_id"]} and ev["supplement"] is None
    assert ev["mask_sha256"] == hashlib.sha256((b / "mask.json").read_bytes()).hexdigest()
    for rel in ("b1/mask.json", "b1/fit.json", "b1/final/build_report.json", "b1/control/build_report.json",
                "b1/first/drive/sends.jsonl", "b1/final/readback/dump/nodes.csv", "b1/first/bundle/grid.npz",
                "b1/control/bundle/grid.npz", "b1/survey/survey.jsonl", "b1/inputs/slam_toolbox_real_survey.yaml"):
        assert ev["inputs"][rel] == hashlib.sha256((folder / rel).read_bytes()).hexdigest(), rel
    assert rsb.survey_erase.erase_block_problem(block) is None
    assert rsb.rse.erase_evidence_problem(block, folder, 1, (b / "fit.json").read_bytes(),
                                          (b / "final" / "build_report.json").read_bytes()) is None


def _removed_xy(block, bundle):
    """The block's removed cells as site points, each free or unknown on the final map ``bundle``."""
    with np.load(bundle / "grid.npz") as m:
        data, origin, res = np.asarray(m["data"]), np.asarray(m["origin"], float), float(m["resolution_m"])
    assert block["removed"] and all(data[r, c] < 65 for r, c in block["removed"])
    return [(origin[0] + c * res, origin[1] + r * res) for r, c in block["removed"]]


def test_the_erase_check_names_the_cells_of_the_final_map_the_mask_emptied(person_build, settings):
    """docs/plans/2026-12-22-drive-area-whole-map.md: the final's own scans at its own poses, with and without the
    mask -- where the person stood, whatever cells the mask named."""
    folder, b, _ = person_build
    xy = _removed_xy(_erase(b, settings, folder), folder.parent / f"{folder.name}b1")
    assert len(xy) >= 3 and all(math.dist(p, PERSON[:2]) <= PERSON[2] + 0.1 for p in xy)


def _tree(person_build, tmp_path):
    import shutil

    folder0, b0, _ = person_build
    folder = tmp_path / folder0.name
    shutil.copytree(folder0, folder)
    final0 = folder0.parent / f"{folder0.name}b1"
    shutil.copytree(final0, tmp_path / final0.name)
    return folder, folder / b0.name


@pytest.mark.parametrize("edit", ["input_file", "two_percent", "alignment_null", "supplement", "mask_sha",
                                  "pass_file"])
def test_the_erase_evidence_is_read_again_and_bound_to_the_build(person_build, settings, tmp_path, edit):
    """C3c-2 D7: the report takes a block only when every input it names still has its hash, every build report's
    pass files theirs, the 2 % map is the fit's first map, the alignment the control's, and no supplement."""
    folder, b = _tree(person_build, tmp_path)
    block = _erase(b, settings, folder)
    fit_raw, final_raw = (b / "fit.json").read_bytes(), (b / "final" / "build_report.json").read_bytes()
    assert rsb.rse.erase_evidence_problem(block, folder, 1, fit_raw, final_raw) is None
    ev = block["evidence"]
    if edit == "input_file":
        p = b / "first" / "bundle" / "grid.npz"
        p.write_bytes(p.read_bytes() + b"\0")
    elif edit == "two_percent":
        ev["two_percent"] = {"kind": "first_fit", "map_id": "e" * 64}
    elif edit == "alignment_null":
        ev["alignment"] = None
    elif edit == "supplement":
        ev["supplement"] = {"kind": "main_only_final", "map_id": "e" * 64}
    elif edit == "mask_sha":
        ev["mask_sha256"] = "e" * 64
    else:  # a pass file its report bound, not itself named in the inputs
        del ev["inputs"]["b1/control/drive/drive.json"]
        p = b / "control" / "drive" / "drive.json"
        p.write_text(p.read_text() + " ")
    assert rsb.rse.erase_evidence_problem(block, folder, 1, fit_raw, final_raw) == "erase_unbound"
    assert rsb.rse.erase_evidence_problem(block, folder, 2, fit_raw, final_raw) == "erase_unbound"  # another build's


@pytest.mark.parametrize("edit", ["final_rows", "mask", "control_rows"])
def test_the_erase_check_refuses_files_that_are_not_the_builds(person_build, settings, tmp_path, edit):
    """D6: no block when a pass's files are not the ones its report bound, the final was not made with this mask, or
    the control did not send the final's scans (exit 3 in ``all``)."""
    folder, b = _tree(person_build, tmp_path)
    if edit == "final_rows":
        p = b / "final" / "drive" / "sends.jsonl"
        p.write_text(p.read_text().replace('"nan_beams": []', '"nan_beams": [0]', 1))
    elif edit == "mask":
        m = json.loads((b / "mask.json").read_text())
        (b / "mask.json").write_text(json.dumps({**m, "entries": []}))
    else:
        d = b / "control"
        rep_ = json.loads((d / "build_report.json").read_text())
        rows = [json.loads(x) for x in (d / "drive" / "sends.jsonl").read_text().splitlines()]
        rows[-1]["roles"] = ["keyframe", "other"]
        raw = "".join(json.dumps(r) + "\n" for r in rows).encode()
        (d / "drive" / "sends.jsonl").write_bytes(raw)
        rep_["pass_files"]["drive/sends.jsonl"] = hashlib.sha256(raw).hexdigest()  # re-bound: the rows differ
        (d / "build_report.json").write_text(json.dumps(rep_))
    with pytest.raises(rsb.rse.Refused) as e:
        _erase(b, settings, folder)
    assert e.value.reason == "erase_inputs_mismatch"


def test_a_person_standing_in_the_zone_is_suspected_where_it_stood(tmp_path, settings):
    """B: the person never leaves, so nothing erases it -- an empty mask, no control, the final map holds it in the
    zone: person_suspected, its blob within 0.15 m of the person (the pillars exempt)."""
    person = (3.0, 1.0, 0.2)
    folder = _person_survey(tmp_path, settings, [(*person, 0.0, 600.0)])
    b = _build(folder, settings, 1)
    assert _mask(b) == 0 and json.loads((b / "mask.json").read_text())["empty"]
    _final(b, settings, folder)
    block = _erase(b, settings, folder)
    assert block["reasons"] == ["person_suspected"] and block["alignment"] is None
    assert block["evidence"]["alignment"] is None
    near = [s_ for s_ in block["suspects"] if s_["exempt"] is None]
    assert near and all(math.dist(s_["centre"], person[:2]) < person[2] + 0.15 for s_ in near)
    assert rsb.rse.erase_evidence_problem(block, folder, 1, (b / "fit.json").read_bytes(),
                                          (b / "final" / "build_report.json").read_bytes()) is None


def test_a_final_map_that_kept_the_masked_beams_is_no_block(tmp_path, settings):
    """The final map Karto made from the beams the drive sent as NaN (the same size: the walls bound the grid either
    way) is not the masked recount cell for cell: erase_recount_mismatch, no block (Codex C3c-2 code round 1 P2-3).
    ``mask_residual`` itself is ``zone_metrics``' (tests/unit/live/test_survey_erase.py)."""
    folder = _person_survey(tmp_path, settings, [(*PERSON, 0.0, 7.0)])
    b = _build(folder, settings, 1)
    assert _mask(b) == 0
    _control(b, settings, folder)
    _final(b, settings, folder, keep_masked=True)
    with pytest.raises(rsb.rse.Refused) as e:
        _erase(b, settings, folder)
    assert e.value.reason == "erase_recount_mismatch" and "cells other than" in str(e.value)


# --- `all` with the mask and the erase check (C3c-2) -----------------------------------------------------------------
def test_all_builds_a_supplement_folder_on_its_main_record_copy(tmp_path, settings):
    """C3c-2b-2 (plan 2.9): a folder with its supplement is built -- b<k>/survey holds both records and their .ok,
    b<k>/survey_main the main record alone (copied from b<k>/survey, never the folder again) for the main-only
    passes, and the runner gets the layout copy (select reads it)."""
    folder, fit, final = _report_parts(tmp_path, settings)
    ms.write_survey(folder / "survey_sup1.jsonl", supplement=True, t0_ns=ms.T0 + 60 * 10**9, header=_sup_header(settings),
                    ok_marker=True)
    _rc, line = _all(tmp_path, folder, fit, final)
    b = folder / "b1"
    assert line["build"] == str(b) and "supplement build" not in str(line["reason"])
    assert sorted(p.name for p in (b / "survey").iterdir()) == sorted(
        ["survey.jsonl", "survey.jsonl.ok", "survey_sup1.jsonl", "survey_sup1.jsonl.ok", "site_record.yaml"])
    assert sorted(p.name for p in (b / "survey_main").iterdir()) == ["site_record.yaml", "survey.jsonl",
                                                                     "survey.jsonl.ok"]
    for n in ("survey.jsonl", "survey.jsonl.ok", "site_record.yaml"):
        assert (b / "survey_main" / n).read_bytes() == (b / "survey" / n).read_bytes()
    assert (b / "runner_layout").read_text().strip() == str(b / "site_layout.yaml")


def test_all_ends_a_main_record_without_its_ok_and_refuses_one_never_started(tmp_path, settings):
    """The main record of a supplement folder without its .ok (its console killed) is ended where it stopped and built
    (keep-going audit B2), the original kept; one that holds no survey is an input refusal (2) before the main
    record's copy, not the environment (3; Codex C3c-2b-2 code round 1 P2-4)."""
    folder, fit, final = _report_parts(tmp_path, settings)
    ms.write_survey(folder / "survey_sup1.jsonl", supplement=True, t0_ns=ms.T0 + 60 * 10**9, header=_sup_header(settings),
                    ok_marker=True)
    (folder / "survey.jsonl.ok").unlink()
    rows = (folder / "survey.jsonl").read_text().splitlines(keepends=True)
    _rc, line = _all(tmp_path, folder, fit, final)
    assert (folder / "b1" / "survey_main").exists() and (folder / "survey.jsonl.ok").exists(), line
    assert (folder / "survey.cut.jsonl").read_text() == "".join(rows)
    (folder / "survey.jsonl.ok").unlink()
    (folder / "survey.jsonl").write_text(rows[0])
    rc, line = _all(tmp_path, folder, fit, final)
    assert rc == 2 and line["reason"].startswith("input_refused") and not (folder / "b2").exists()


def test_all_reports_the_runners_reason_for_a_main_drive_off_its_start(tmp_path, settings):
    """C3c-2b-2 (Codex C3c-2b sketch round 3 item 3): the runner's exit 1 with a reason (select:
    supplement_end_not_at_start) is reported as that reason, code 1 (survey again), before the parts check."""
    folder, fit, final = _report_parts(tmp_path, settings)
    rc, line = _all(tmp_path, folder, fit, final, rc=1)
    assert rc == 1 and line["reason"] == "fake_reason"


def test_all_refuses_a_hand_rectangle_meeting_the_zone_before_reserving(tmp_path, settings):
    folder, fit, final = _report_parts(tmp_path, settings)
    edit = tmp_path / "edit.json"
    edit.write_text(json.dumps({"kind": "survey_mask_edit/1",
                                "rects": [{"build": 1, "rect": [6.0, 6.5, 0.0, 0.5], "at": "t"}]}))
    rc, line = _all(tmp_path, folder, fit, final, manual=edit)
    assert rc == 2 and line["reason"].startswith("mask_inside_zone") and not (folder / "b1").exists()


def test_all_copies_the_hand_edit_it_checked_and_passes_no_auto_erase(tmp_path, settings):
    folder, fit, final = _report_parts(tmp_path, settings)
    (folder / "b1").mkdir()  # an earlier build: this one is b2
    edit = tmp_path / "edit.json"
    edit.write_text(json.dumps({"kind": "survey_mask_edit/1",
                                "rects": [{"build": 1, "rect": [7.0, 7.5, 0.0, 0.5], "at": "t"}]}))
    _rc, line = _all(tmp_path, folder, fit, final, manual=edit, no_auto_erase=True)
    assert line["build"] == str(folder / "b2")
    assert (folder / "b2" / "mask_edit.json").read_bytes() == edit.read_bytes()
    assert (folder / "b2" / "runner_env").read_text() == "1\n"


def test_all_refuses_a_hand_edit_naming_its_own_or_a_later_build(tmp_path, settings):
    folder, fit, final = _report_parts(tmp_path, settings)
    edit = tmp_path / "edit.json"
    edit.write_text(json.dumps({"kind": "survey_mask_edit/1",
                                "rects": [{"build": 1, "rect": [7.0, 7.5, 0.0, 0.5], "at": "t"}]}))
    rc, line = _all(tmp_path, folder, fit, final, manual=edit)
    assert rc == 2 and line["reason"].startswith("mask_edit_unreadable") and line["build"] == str(folder / "b1")
    assert not (folder / "b1" / "mask_edit.json").exists()


def test_all_stops_on_a_mask_touching_the_zone_with_its_refusal(tmp_path, settings):
    folder, fit, final = _report_parts(tmp_path, settings)
    rc, line = _all(tmp_path, folder, fit, final, rc=4)
    assert rc == 2 and line["reason"] == "mask_inside_zone" and line["refusal"] == str(folder / "b1" /
                                                                                         "mask_refusal.json")


def test_all_writes_the_erase_block_and_stops_on_changed_inputs(tmp_path, settings):
    folder, fit, final = _report_parts(tmp_path, settings)
    block = {"verdict": "pass", "reasons": [], "map_id": final["map_id"], "fixed_objects_sha256": _fixed_sha(),
             "evidence": _evidence(final["map_id"])}
    seen = {}

    def erase(build, **kw):
        seen.update(build=build, **kw)
        return block

    rc, line = _all(tmp_path, folder, fit, final, erase=erase)
    assert json.loads((folder / "b1" / "erase.json").read_text()) == block
    assert seen["build"] == folder / "b1" and seen["final_bundle"] == folder.parent / f"{folder.name}b1"
    assert seen["slam_params"].is_relative_to(folder / "b1" / "inputs")
    rep = json.loads((folder / "site_survey_b1.json").read_text())
    assert "erase_unbound" in rep["reasons"]  # the stub's evidence is no build's

    def refuse(build, **kw):
        raise rsb.rse.Refused("erase_inputs_mismatch", "a pass file changed")

    rc, line = _all(tmp_path, folder, fit, final, erase=refuse)
    assert rc == 3 and line["reason"].startswith("erase_inputs_mismatch") and line["report"] is None


def test_all_reports_a_survey_folder_it_cannot_sync(tmp_path, settings, monkeypatch):
    import os

    folder, fit, final = _report_parts(tmp_path, settings)
    real = os.fsync

    def fsync(fd):
        if os.readlink(f"/proc/self/fd/{fd}") == str(folder):
            raise OSError(5, "Input/output error")
        return real(fd)

    monkeypatch.setattr(rsb.os, "fsync", fsync)
    rc, line = _all(tmp_path, folder, fit, final)
    assert rc == 3 and line["reason"].startswith("environment: report_not_durable")
    assert (folder / "site_survey_b1.json").exists()  # visible, not known durable


def test_masked_scans_that_do_not_give_the_final_grid_are_no_block(person_build, settings, monkeypatch):
    """D6: the recount stands for Karto only on the grid Karto made of the masked scans -- another size is exit 3."""
    folder, b, _ = person_build
    real = rsb.survey_erase.karto_dims

    def wider(scans, laser, res):
        g = real(scans, laser, res)
        return rsb.survey_erase.KartoGrid(g.offset, g.resolution, g.width + 1, g.height)

    monkeypatch.setattr(rsb.survey_erase, "karto_dims", wider)
    with pytest.raises(rsb.rse.Refused) as e:
        _erase(b, settings, folder)
    assert e.value.reason == "erase_recount_mismatch"


def test_the_recount_diagnostic_gives_each_pass_its_own_grid(person_build, settings):
    """The ws1 diagnostic (not part of ``all``): each pass's sent scans (NaN beams included) at its graph's poses
    recount to its own grid cell for cell, and the first map carried by the fit against the unmasked control gives
    the 2 % metrics with an empty mask."""
    folder, b, _ = person_build
    params, _layout = _copies(b)
    out = rsb.rse.recount_diagnostic(b, final_bundle=folder.parent / f"{folder.name}{b.name}", settings=settings,
                                     slam_params=params, make_inputs=rsb.make_inputs)
    assert set(out["passes"]) == {"first", "control", "final"}
    for name, p in out["passes"].items():
        assert p["dims_match"] is True, name
        assert p["cells_differ"] == 0, (name, p)
        assert p["processed"] > 0
    assert out["passes"]["final"]["nan_beams"] > 0 and out["passes"]["control"]["nan_beams"] == 0
    noise = out["first_fit_vs_control"]
    assert noise["zone_occupied_ref"] > 0 and noise["mask_residual"] == 0
    assert set(noise) >= {"zone_wall_lost", "zone_unknown_new", "zone_wall_lost_pct", "zone_unknown_new_pct"}


# --- Codex C3c-2 code round 1 ----------------------------------------------------------------------------------------
def _zone(b):
    from forklift_core.live import site_record as sr

    return tuple(float(v) for v in sr.load_site_record(b / "survey" / "site_record.yaml").zone)


def _masker_of(b, folder, settings, mask=None, sha=None):
    _p, records = rsb.check_records(rsb.survey_paths(folder), settings)
    view, _ = rsb.read_fit(b / "fit.json", records=records, settings=settings,
                           first_report=b / "first" / "build_report.json", site_record=b / "survey" / "site_record.yaml")
    path = b / "mask.json" if mask is None else mask
    return rsb.rse.load_masker(path, first_report_sha256=view["report_sha256"], fit_sha256=view["sha256"],
                               slam_params=PARAMS, laser_xyz_yaw=settings.laser_xyz_yaw,
                               origin_cur=view["origin_rear"], zone=_zone(b),
                               mask_sha256=sha or hashlib.sha256(path.read_bytes()).hexdigest(),
                               transform=json.loads((b / "fit.json").read_text())["transform"])


@pytest.mark.parametrize("edit", ["zone_cell", "not_the_dilation", "unknown_chain"])
def test_the_mask_cells_are_checked_again_where_they_are_used(person_build, settings, tmp_path, edit):
    """P2-1: the mask's dilated cells are the one-cell dilation of its entries' cells, per chain, and touch no zone
    cell -- checked again by the drive before it connects and by the erase check, not only by ``mask``."""
    folder, b = _tree(person_build, tmp_path)
    m = json.loads((b / "mask.json").read_text())
    cells = m["dilated"]["first"]
    if edit == "zone_cell":
        m["dilated"]["first"] = [*cells, [60, 0]]  # (3.0, 0.0): inside the zone
        why = "mask_inside_zone"
    elif edit == "not_the_dilation":
        m["dilated"]["first"] = cells[1:]
        why = "mask_unreadable"
    else:
        m["dilated"]["b7"] = cells
        why = "mask_unreadable"
    (b / "mask.json").write_text(json.dumps(m))
    with pytest.raises(rsb.rse.Refused) as e:
        _masker_of(b, folder, settings)
    assert e.value.reason == why
    with pytest.raises(rsb.rse.Refused) as e:
        _erase(b, settings, folder)
    assert e.value.reason == "erase_inputs_mismatch"


def test_a_hand_edit_changed_after_the_mask_is_no_erase_block(person_build, settings, tmp_path):
    """P2-1: b<k>/mask_edit.json is the edit the mask was made from (its ``mask_edit_sha256``)."""
    folder, b = _tree(person_build, tmp_path)
    (b / "mask_edit.json").write_text(json.dumps({"kind": "survey_mask_edit/1", "rects": []}))
    with pytest.raises(rsb.rse.Refused) as e:
        _erase(b, settings, folder)
    assert e.value.reason == "erase_inputs_mismatch"


def test_the_erase_check_replays_the_record_bytes_it_hashed(person_build, settings, tmp_path, monkeypatch):
    """P2-2: the records are replayed from the bytes read and hashed, so a record replaced after its hash (here: the
    moment the replay starts) changes nothing the check reads."""
    folder, b = _tree(person_build, tmp_path)
    real = rsb.make_inputs
    seen = []

    def swapped(paths, settings_, **kw):
        rec = b / "survey" / "survey.jsonl"
        rec.write_bytes(rec.read_bytes().replace(b'"ranges"', b'"ranges" ', 1))
        seen.extend(Path(p) for p in paths)
        return real(paths, settings_, **kw)

    params, layout = _copies(b)
    block = rsb.rse.erase_check(b, final_bundle=folder.parent / f"{folder.name}{b.name}", settings=settings,
                                slam_params=params, layout_path=layout, make_inputs=swapped)
    assert block["verdict"] == "pass"
    assert seen and all(not p.resolve().is_relative_to(folder.resolve()) for p in seen)


def test_the_mask_replays_the_first_records_it_hashed(tmp_path, settings, monkeypatch):
    folder = _person_survey(tmp_path, settings, [(*PERSON, 0.0, 7.0)])
    b = _build(folder, settings, 1)
    real = rsb.make_inputs
    seen = []

    def spy(paths, settings_, **kw):
        seen.extend(Path(p) for p in paths)
        return real(paths, settings_, **kw)

    monkeypatch.setattr(rsb, "make_inputs", spy)
    assert _mask(b) == 0
    assert seen and all(not p.resolve().is_relative_to(folder.resolve()) for p in seen)


def test_a_final_grid_cell_the_masked_recount_does_not_give_is_no_block(person_build, settings, monkeypatch):
    """P2-3: same size and origin are not enough -- the masked recount must give the final grid cell for cell."""
    folder, b, _ = person_build
    real = rsb.survey_erase.recount
    calls = []

    def off_by_one(grid, scans, laser):
        c = real(grid, scans, laser)
        calls.append(1)
        if len(calls) == 1:  # the first recount the check makes: the masked scans on the final grid
            passes, hits = c.passes.copy(), c.hits.copy()
            i = np.argwhere(hits > 0)[0]
            hits[tuple(i)] = 0
            return rsb.survey_erase.Counts(passes, hits)
        return c

    monkeypatch.setattr(rsb.survey_erase, "recount", off_by_one)
    with pytest.raises(rsb.rse.Refused) as e:
        _erase(b, settings, folder)
    assert e.value.reason == "erase_recount_mismatch"


@pytest.mark.parametrize("name", ["../../escape.json", "absolute", "drive/extra.json"])
def test_a_build_reports_pass_files_never_leave_its_pass(person_build, settings, tmp_path, tmp_path_factory, name):
    """P2-4: a build report's ``pass_files`` are exactly the pass files, each inside its pass folder."""
    folder, b = _tree(person_build, tmp_path)
    block = _erase(b, settings, folder)
    fit_raw, final_raw = (b / "fit.json").read_bytes(), (b / "final" / "build_report.json").read_bytes()
    p = b / "control" / "build_report.json"
    rep_ = json.loads(p.read_text())
    if name == "absolute":  # a file of the test's own outside the survey folder, named by its absolute path
        name = str(tmp_path_factory.mktemp("elsewhere") / "outside.json")
    target = p.parent / name  # an absolute name replaces the folder
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_text("{}")
    rep_["pass_files"][name] = hashlib.sha256(target.read_bytes()).hexdigest()
    p.write_text(json.dumps(rep_))
    block["evidence"]["inputs"]["b1/control/build_report.json"] = hashlib.sha256(p.read_bytes()).hexdigest()
    assert rsb.rse.erase_evidence_problem(block, folder, 1, fit_raw, final_raw) == "erase_unbound"


def test_the_erase_evidence_is_of_the_final_report_the_report_took(person_build, settings, tmp_path):
    """P2-5: the report's final build report (``final_raw``) is the one the erase evidence bound."""
    folder, b = _tree(person_build, tmp_path)
    block = _erase(b, settings, folder)
    fit_raw, final_raw = (b / "fit.json").read_bytes(), (b / "final" / "build_report.json").read_bytes()
    assert rsb.rse.erase_evidence_problem(block, folder, 1, fit_raw, final_raw) is None
    assert rsb.rse.erase_evidence_problem(block, folder, 1, fit_raw, final_raw + b" ") == "erase_unbound"


def test_a_hand_rectangle_on_a_build_whose_bundle_is_gone_is_refused(person_build, settings, tmp_path):
    """P3-1: the earlier build's final bundle must still be there and be its final's ``map_id``."""
    import shutil

    folder, b1 = _tree(person_build, tmp_path)
    shutil.rmtree(folder.parent / f"{folder.name}b1")
    edit = {"kind": "survey_mask_edit/1", "rects": [{"build": 1, "rect": [7.0, 7.4, 0.0, 0.4], "at": "t"}]}
    b7 = _build(folder, settings, 7, edit=edit)  # the shared build's folder may hold b2 already
    assert _mask(b7, "--no-auto-erase") == 2
    assert not (b7 / "mask.json").exists()


@pytest.mark.parametrize("edit", ["graph_json_broken", "nodes"])
def test_a_pass_file_changed_under_the_bundle_is_an_environment_exit(tmp_path, settings, capsys, edit):
    """P3-2: the build's own files changed (a dump, the rows, the nodes) end the bundle step with exit 3 -- not 1,
    which ``all`` would read as an incomplete build -- and a broken graph.json is not parsed."""
    folder, _ = _epoch(tmp_path, settings)
    if edit == "graph_json_broken":
        (tmp_path / "readback" / "dump" / "graph.json").write_text("{not json")
    else:
        p = tmp_path / "readback" / "dump" / "nodes.csv"
        p.write_text(p.read_text() + "\n")
    rc = rsb.main(["bundle", str(folder), "--drive", str(tmp_path / "drive"), "--bridge", str(tmp_path / "bridge"),
                   "--container-exit", str(tmp_path / "bridge_container_exit"), "--readback",
                   str(tmp_path / "readback"), "--slam-params", str(PARAMS), "--vehicle", str(VEHICLE),
                   "--lidar", str(LIDAR), "--out", str(tmp_path / "bundle"), "--report", str(tmp_path / "rep.json")])
    assert rc == 3
    assert not (tmp_path / "bundle").exists()


def test_with_a_mask_the_two_percent_rule_reads_the_control_and_then_what_the_mask_changed(person_build, settings,
                                                                                           monkeypatch):
    """Codex C3c-2 code rounds 1b (i) and 2: the 2 % rule on the net change (the first map carried by the fit against
    the final) always, and with a mask on each step too -- the refit (first carried against the unmasked control, on
    the control's own lattice) and what the mask changed (the control against the final: its pose change too, ws1
    24624 b2); a zone cell the control knew and the final does not fails the net and the mask step."""
    folder, b, _ = person_build
    block = _erase(b, settings, folder)
    assert block["verdict"] == "pass"
    assert block["metrics"]["against"] == "final" and block["metrics_refit"]["against"] == "control"
    assert block["metrics_control"]["against"] == "final"
    real = rsb.survey_erase.on_lattice
    calls = []

    def one_unknown(values, grid, lat, outside=rsb.survey_erase.UNKNOWN):
        out = real(values, grid, lat, outside)
        calls.append(1)
        if len(calls) == 1:  # the final map on the check's lattice
            zone = rsb.survey_erase.zone_cells(lat, (-1.0, 6.0, -2.5, 2.5))
            r, c = np.argwhere(zone & (out == rsb.survey_erase.FREE))[0]
            out = out.copy()
            out[r, c] = rsb.survey_erase.UNKNOWN
        return out

    monkeypatch.setattr(rsb.survey_erase, "on_lattice", one_unknown)
    monkeypatch.setattr(rsb.survey_erase, "_over", lambda count, n: count > 0)  # one cell is over here
    block = _erase(b, settings, folder)
    assert "zone_unknown_new" in block["reasons"] and block["metrics_control"]["zone_unknown_new"] == 1
    assert block["metrics"]["zone_unknown_new"] == 1 and block["metrics_refit"]["zone_unknown_new"] == 0


def test_each_two_percent_step_carries_its_one_to_one_figures_which_never_fail_a_build(person_build, settings,
                                                                                       monkeypatch):
    """Codex C3c-2 round 4 (b): beside each step of the 2 % rule the same comparison with a cell of slack, one to one,
    recorded under ``one_to_one`` and never a reason -- however large."""
    folder, b, _ = person_build
    block = _erase(b, settings, folder)
    keys = {f"{p}_{k}" for p in ("zone", "outside")
            for k in ("wall_uncovered", "known_uncovered", "known_ref", "known_uncovered_ratio")}
    assert set(block["one_to_one"]) == {"metrics", "metrics_refit", "metrics_control"}
    assert all(set(block["one_to_one"][k]) == keys for k in block["one_to_one"])
    assert block["one_to_one"]["metrics"]["zone_known_ref"] > 0
    big = dict.fromkeys(keys, 10 ** 6)
    monkeypatch.setattr(rsb.survey_erase, "one_to_one_metrics", lambda *a, **k: dict(big))
    again = _erase(b, settings, folder)
    assert again["verdict"] == block["verdict"] == "pass" and again["reasons"] == block["reasons"]
    assert again["one_to_one"]["metrics_control"] == big


def test_the_refit_step_is_read_on_the_controls_own_lattice(person_build, settings):
    """Codex C3c-2 code round 2 P2-2: the refit's metrics do not depend on where the masked final's grid lies."""
    from forklift_core.live import site_record as sr

    folder, b, _ = person_build
    block = _erase(b, settings, folder)
    params = rsb.rse.karto_params(PARAMS)
    res = params["resolution"]
    fit = json.loads((b / "fit.json").read_text())
    first = rsb.rse.read_pass(b / "first")
    control = rsb.rse.read_pass(b / "control")
    fb = rsb.rse.read_bundle(b / "first" / "bundle", first.report["map_id"])
    cb = rsb.rse.read_bundle(b / "control" / "bundle", control.report["map_id"])
    zone = tuple(float(v) for v in sr.load_site_record(b / "survey" / "site_record.yaml").zone)
    se = rsb.survey_erase
    F = tuple(fit["transform"])
    lat = se.Lattice.around(cb.karto_grid(res), zone, also=[se.carried_box(fb.karto_grid(res), F)])
    ref = se.carry(fb.values, fb.karto_grid(res), F, lat)
    zl = se.zone_cells(lat, zone)
    want = se.zone_metrics(se.occupied(ref), se.known(ref), se.on_lattice(cb.values, cb.karto_grid(res), lat),
                           np.zeros(zl.shape, bool), zl)
    assert {k: v for k, v in block["metrics_refit"].items() if k != "against"} == want


def test_the_check_counts_every_reference_cell_of_the_first_map_and_the_control(person_build, settings):
    """Codex C3c-2 round 5 P2: the outside counts are those of a lattice covering everything (the lattices are made
    by ``check_lattices``, which spans the references beyond a final grid the mask made smaller)."""
    from forklift_core.live import site_record as sr

    folder, b, _ = person_build
    se = rsb.survey_erase
    block = _erase(b, settings, folder)
    res = rsb.rse.karto_params(PARAMS)["resolution"]
    fit = json.loads((b / "fit.json").read_text())
    first, control, final = (rsb.rse.read_pass(b / n) for n in ("first", "control", "final"))
    fb = rsb.rse.read_bundle(b / "first" / "bundle", first.report["map_id"])
    cb = rsb.rse.read_bundle(b / "control" / "bundle", control.report["map_id"])
    fin = rsb.rse.read_bundle(b.parent.parent / f"{b.parent.name}{b.name}", final.report["map_id"])
    zone = tuple(float(v) for v in sr.load_site_record(b / "survey" / "site_record.yaml").zone)
    big = se.Lattice.covering(res, -40.0, 40.0, -40.0, 40.0, phase=fin.karto_grid(res).offset)
    outside = ~se.zone_cells(big, zone)
    ref = se.carry(fb.values, fb.karto_grid(res), tuple(fit["transform"]), big)
    assert block["one_to_one"]["metrics"]["outside_known_ref"] == int((se.known(ref) & outside).sum()) > 0
    ctl = se.on_lattice(cb.values, cb.karto_grid(res), big)
    assert block["one_to_one"]["metrics_control"]["outside_known_ref"] == int((se.known(ctl) & outside).sum())


@pytest.mark.parametrize("edit", ["first_P", "first_origin", "max_laser_range"])
def test_a_mask_whose_chain_placement_is_not_the_fits_refuses(person_build, settings, tmp_path, edit):
    """Codex C3c-2 code round 2 P2-1: a chain's transform and origin come from the fit and the passes the mask was
    made from (first: the fit's transform, origin 0; b<j>: identity, b<j>'s fitted start), its laser range from the
    parameters -- an edited mask is refused by the drive and gives no erase block."""
    folder, b = _tree(person_build, tmp_path)
    m = json.loads((b / "mask.json").read_text())
    if edit == "first_P":
        m["chains"]["first"]["P"] = [0.0, 0.3, 0.0]
    elif edit == "first_origin":
        m["chains"]["first"]["origin"] = [0.1, 0.0, 0.0]
    else:
        m["max_laser_range"] = 6.0
    (b / "mask.json").write_text(json.dumps(m))
    with pytest.raises(rsb.rse.Refused) as e:
        _masker_of(b, folder, settings)
    assert e.value.reason in ("mask_not_this_build", "mask_source_mismatch")
    with pytest.raises(rsb.rse.Refused) as e:
        _erase(b, settings, folder)
    assert e.value.reason == "erase_inputs_mismatch"


def test_the_drive_takes_only_the_mask_the_mask_step_published(person_build, settings, tmp_path):
    """Codex C3c-2 code round 2 P2-1: the runner passes the hash ``mask`` printed; a mask.json of other bytes (even
    one that passes every check) is refused before connecting, and ``mask-empty`` refuses it too (exit 3)."""
    folder, b, _ = person_build
    raw = (b / "mask.json").read_bytes()
    other = tmp_path / "mask.json"
    other.write_bytes(raw + b"\n")
    sha = hashlib.sha256(raw).hexdigest()
    with pytest.raises(rsb.rse.Refused) as e:
        _masker_of(b, folder, settings, mask=other, sha=sha)
    assert e.value.reason == "mask_not_this_build"
    _masker_of(b, folder, settings, sha=sha)
    assert rsb.main(["mask-empty", str(b / "mask.json"), "--sha256", sha]) == 1  # not empty, the one published
    assert rsb.main(["mask-empty", str(other), "--sha256", sha]) == 3


def test_the_runner_hands_the_published_mask_hash_to_mask_empty_and_the_final_drive(tmp_path):
    """Codex C3c-2 code round 2 P2-1: the runner reads the hash from the mask step's last line and passes it on."""
    import subprocess

    src = (REPO / "deploy/survey/real_survey_build.sh").read_text()
    assert '"${TOOL[@]}" mask-empty "$BUILD/mask.json" --sha256 "$MSHA"' in src
    assert '--mask "$BUILD/mask.json" --mask-sha256 "$MSHA"' in src
    line = src[src.index("MSHA=$("):src.index('|| stop 3 "mask_hash_unread"')].rstrip(" \\\n")
    log = tmp_path / "mask.log"
    sha = "ab" * 32
    log.write_text("noise\n" + json.dumps({"ok": True, "mask": "x", "empty": False, "sha256": sha}) + "\n")
    got = subprocess.run(["bash", "-c", f'BUILD={tmp_path}; {line} && printf %s "$MSHA"'.replace(
        '"$BUILD/mask.log"', str(log))], capture_output=True, text=True)
    assert got.returncode == 0 and got.stdout == sha
    log.write_text(json.dumps({"ok": True}) + "\n")
    assert subprocess.run(["bash", "-c", f"{line}".replace('"$BUILD/mask.log"', str(log))]).returncode != 0


# --- C3c-2b: the supplement build -------------------------------------------------------------------------------------
def _sup_header(settings, **survey):
    return {**_header(settings), "survey": {"name": "hall-a", "drive": 1, "site_record_sha256": SITE_SHA,
                                            "supplement": 1, **survey}}


@pytest.mark.parametrize("survey, why", [({}, None), ({"name": "hall-b"}, "supplement_other_survey"),
                                         ({"drive": 2}, "supplement_other_survey"),
                                         ({"site_record_sha256": "0" * 64}, "supplement_other_settings")])
def test_the_build_checks_the_pair_by_the_registrations_rule(tmp_path, settings, survey, why):
    """Codex C3c-2b sketch round 2 P2-5: check_records (every pass's and the full snapshot's) refuses a supplement
    that is not its survey's pair, as the registration would."""
    folder = _survey(tmp_path, settings)
    ms.write_survey(folder / "survey_sup1.jsonl", supplement=True, t0_ns=ms.T0 + 60 * 10**9,
                    header=_sup_header(settings, **survey), ok_marker=True)
    bad, records = rsb.check_records(rsb.survey_paths(folder), settings)
    assert bad == ([] if why is None else [(1, why)]) and len(records) == 2


def test_a_fit_is_the_main_records_and_serves_its_supplement():
    """Codex C3c-2b sketch round 2 P2-1: the fit is made from the main record alone (the first pass maps it alone) and
    places the build of that record or of that record with its supplement; nothing else."""
    main = {"name": "survey.jsonl", "sha256": "a" * 64}
    sup = {"name": "survey_sup1.jsonl", "sha256": "b" * 64}
    assert rsb.fit_records_ok([main], [main]) and rsb.fit_records_ok([main], [main, sup])
    assert not rsb.fit_records_ok([main, sup], [main, sup])  # a fit is never the two records'
    assert not rsb.fit_records_ok([main], [sup]) and not rsb.fit_records_ok([main], [])
    assert not rsb.fit_records_ok([main], [{**main, "sha256": "c" * 64}, sup])
    assert not rsb.fit_records_ok([main], [main, {**sup, "name": "survey_sup2.jsonl"}])
    assert not rsb.fit_records_ok([main], [main, sup, sup]) and not rsb.fit_records_ok(None, [main])
    assert not rsb.fit_records_ok([{**main, "name": "x.jsonl"}], [{**main, "name": "x.jsonl"}])


def test_select_takes_the_supplement_scans_within_three_metres_of_a_suspect():
    """Plan 2.3-6 (Codex C3c-2b sketch round 1 D1-4): a supplement scan's site pose for the choice is the main end
    node's graph pose times its sent odometry's inverse times the scan's sent odometry; within 3 m of a suspect's
    centre it is sent whatever the keyframe gate says. The main record's scans are never chosen here."""
    from types import SimpleNamespace as NS

    end_graph, end_odom = (1.0, 2.0, math.pi / 2), (0.5, 0.0, 0.0)

    def cand(n, stamp, site_xy):  # the sent odometry whose site pose is (x, y, yaw 0)
        T = survey_site.compose(end_graph, survey_site.invert(end_odom))
        return NS(n=n, stamp_ns=stamp, base=survey_site.compose(survey_site.invert(T), (*site_xy, 0.0)))

    centre = (4.0, 1.0)
    cands = [cand(1, 1, (4.0 + 2.99, 1.0)), cand(1, 2, (4.0 + 3.01, 1.0)), cand(0, 3, (4.0, 1.0)),
             cand(1, 4, (4.0, 1.0 - 2.99))]
    assert rsb.supplement_keys(cands, end_graph, end_odom, [centre]) == [[1, 1], [1, 4]]
    assert rsb.supplement_keys(cands, end_graph, end_odom, []) == []


from forklift_core.live import survey_site  # noqa: E402

SUSPECT = (4.0, 1.0, 0.25)  # in the example zone [-1, 6, -2.5, 2.5], beside the drive's line, person-sized


def _sup_build(tmp_path, settings, *, sup_people=(), main_legs=None, main_people=(), room=None, edit=None, k=1):
    """b1 of a survey with a person standing in the zone throughout the main drive and a supplement drive (its own
    people): the first pass, the fit, the mask and the main pass (main record alone, fitted and masked) as the runner
    leaves them, b1/survey holding both records. ``main_legs``: the main drive's (``ms.LEGS`` by default); ``room``
    (``ms.ROOM_WIDE`` by default) both drives'; ``edit`` the build's mask_edit.json; ``k`` the build (b1)."""
    room = room or ms.ROOM_WIDE
    folder = tmp_path / "hall-a_s1"
    folder.mkdir(parents=True)
    ms.write_survey(folder / "survey.jsonl", scan_lead_s=1.5, room=room, beams=720, ok_marker=True,
                    people=((*SUSPECT, 0.0, 1e9), *main_people), legs=main_legs or ms.LEGS,
                    header={**_header(settings), "survey": {"name": "hall-a", "drive": 1,
                                                            "site_record_sha256": SITE_SHA}})
    (folder / "site_record.yaml").write_bytes(SITE_RECORD.read_bytes())
    ms.write_survey(folder / "survey_sup1.jsonl", supplement=True, t0_ns=ms.T0 + 60 * 10**9, ok_marker=True,
                    header=_sup_header(settings), room=room, beams=720, scan_lead_s=1.5,
                    people=tuple(sup_people))
    main_only = tmp_path / "main_only" / folder.name
    main_only.mkdir(parents=True)
    for n in ("survey.jsonl", "survey.jsonl.ok", "site_record.yaml"):
        (main_only / n).write_bytes((folder / n).read_bytes())
    b = _build(main_only, settings, k, edit=edit)
    assert _mask(b) == 0
    _pass(b / "main", settings, main_only, fit=(b / "fit.json", b / "first" / "build_report.json"),
          mask=b / "mask.json")
    for n in ("survey_sup1.jsonl", "survey_sup1.jsonl.ok"):
        (b / "survey" / n).write_bytes((folder / n).read_bytes())
    return folder, b


def _select(b):
    params, layout = _copies(b)
    return rsb.main(["select", str(b), "--slam-params", str(params), "--site-layout", str(layout),
                     "--vehicle", str(VEHICLE), "--lidar", str(LIDAR)])


def test_select_writes_the_suspects_of_the_main_only_map_and_the_keys_near_them(tmp_path, settings, capsys):
    folder, b = _sup_build(tmp_path, settings)
    assert _select(b) == 0
    line = json.loads(capsys.readouterr().out.strip().splitlines()[-1])
    raw = (b / "select.json").read_bytes()
    sel = json.loads(raw)
    assert line["sha256"] == hashlib.sha256(raw).hexdigest() and line["ok"] is True
    main = json.loads((b / "main" / "build_report.json").read_bytes())
    assert sel["kind"] == rsb.SELECT_KIND and sel["main"]["map_id"] == main["map_id"]
    assert sel["main"]["report_sha256"] == hashlib.sha256((b / "main" / "build_report.json").read_bytes()).hexdigest()
    assert set(sel["main"]["bundle"]) == {"manifest.json", *rsb.ssb.BUNDLE_FILES}
    assert sel["fit_sha256"] == hashlib.sha256((b / "fit.json").read_bytes()).hexdigest()
    assert [r["name"] for r in sel["records"]] == ["survey.jsonl", "survey_sup1.jsonl"]
    assert len(sel["suspects"]) == 1 and sel["suspects"][0]["exempt"] is None
    assert math.dist(sel["suspects"][0]["centre"], SUSPECT[:2]) < 0.3
    assert sel["keys"] and all(n == 1 for n, _ in sel["keys"])
    assert sel["end"]["check"]["ok"] is True


def test_select_refuses_a_main_drive_that_did_not_end_on_its_start(tmp_path, settings, capsys):
    """Codex C3c-2b sketch rounds 2-3 P2-2: the supplement is placed on the main drive's end node; a main drive that
    stopped 0.3 m short of the start mark is supplement_end_not_at_start (exit 1: survey again), nothing written."""
    legs = [*ms.LEGS[:7], (6.8, -0.25), ms.LEGS[8]]  # 1.2 s less reversing: the end still 0.3 m ahead of the start
    _folder, b = _sup_build(tmp_path, settings, main_legs=legs)
    assert _select(b) == 1
    line = json.loads(capsys.readouterr().out.strip().splitlines()[-1])
    assert line["ok"] is False and line["reason"] == "supplement_end_not_at_start"
    assert line["end"]["check"]["ok"] is False and line["end"]["check"]["position_m"] == pytest.approx(0.3, abs=0.05)
    assert not (b / "select.json").exists()


def test_the_end_node_is_judged_on_the_bound_pass_files(tmp_path, settings):
    """Codex C3c-2b-1 code round 1 P2-3: the drive's forced end of record 0, processed, no end problem, the record's
    last processed row that scan with the end role, one node at its stamp -- a last row that is a keyframe after the
    end, an end problem, an unprocessed end or a missing node each refuse."""
    _folder, b = _sup_build(tmp_path, settings)
    main = rsb.rse.read_pass(b / "main")
    args = (settings, (0.0, 0.0, 0.0))
    why, end = rsb.main_end_problem(main.drive, main.rows, main.nodes, *args)
    assert why is None and end["check"]["ok"]
    last = max(i for i, r in enumerate(main.rows) if r["record"] == 0 and r["status"] == "processed")
    after = {**main.rows[last], "scan_id": main.rows[last]["scan_id"] + 1, "roles": ["keyframe"],
             "stamp_s": main.rows[last]["stamp_s"] + 0.1}
    bad_drives = [{**main.drive, "end_problems": [[0, "end_not_still"]]},
                  {**main.drive, "forced": [{**f, "status": "skipped"} if f["role"] == "end" else f
                                            for f in main.drive["forced"]]},
                  {**main.drive, "forced": [f for f in main.drive["forced"] if f["role"] != "end"]}]
    for d in bad_drives:
        assert rsb.main_end_problem(d, main.rows, main.nodes, *args)[0] == "supplement_end_not_at_start"
    assert rsb.main_end_problem(main.drive, [*main.rows, after], main.nodes, *args)[0] == \
        "supplement_end_not_at_start"
    keep = np.abs(main.nodes["stamp_s"] - main.rows[last]["stamp_s"]) > 1e-6
    nodes = {k: v[keep] for k, v in main.nodes.items()}
    assert rsb.main_end_problem(main.drive, main.rows, nodes, *args)[0] == "supplement_end_not_at_start"


def test_select_binds_the_main_pass_to_this_builds_mask(tmp_path, settings, capsys):
    """Codex C3c-2b-1 code round 1 P2-1: a main pass made with another mask is refused; select.json names the mask,
    the main pass files and every input it read by hash."""
    _folder, b = _sup_build(tmp_path, settings)
    mask = json.loads((b / "mask.json").read_text())
    (b / "mask.json").write_text(json.dumps({**mask, "note": "another"}))
    assert _select(b) == 2
    assert json.loads(capsys.readouterr().out.strip().splitlines()[-1])["reason"] == "main_build_not_ok"
    _folder, b = _sup_build(tmp_path / "again", settings)
    assert _select(b) == 0
    sel = json.loads((b / "select.json").read_text())
    assert sel["mask_sha256"] == hashlib.sha256((b / "mask.json").read_bytes()).hexdigest()
    assert set(sel["inputs"]) == {"fit.json", "mask.json", "survey/site_record.yaml", f"inputs/{PARAMS.name}",
                                  "site_layout.yaml"}
    assert set(sel["main"]["pass_files"]) == {*rsb.rse.PASS_FILES, "build_report.json"}


def _fake_client(monkeypatch):
    from forklift_core.localization import slam_link

    class Client:
        def __init__(self, path, timeout_s):
            self.bridge = FakeBridge()

        def exchange(self, scan):
            return self.bridge(scan)

        def close(self):
            pass

    monkeypatch.setattr(slam_link, "SlamLinkClient", Client)


def test_a_pass_with_both_records_sends_the_selected_supplement_scans(tmp_path, settings, monkeypatch, capsys):
    """Plan 2.3-6 (Codex C3c-2b sketch round 1 D1-5/6, round 3 item 6): ``drive --send-all select.json
    --send-all-sha256`` sends every chosen supplement scan (role ``send_all``) and names the file's hash in drive.json;
    a file other than the one printed, or one made of other records or another fit, is refused before connecting."""
    _folder, b = _sup_build(tmp_path, settings)
    assert _select(b) == 0
    sha = json.loads(capsys.readouterr().out.strip().splitlines()[-1])["sha256"]
    sel = json.loads((b / "select.json").read_text())
    _fake_client(monkeypatch)
    sock = tmp_path / "slam.sock"
    sock.touch()
    args = ["--laser=" + rsb.laser_arg(settings), "--vehicle", str(VEHICLE), "--lidar", str(LIDAR),
            "--fit", str(b / "fit.json"), "--first-report", str(b / "first" / "build_report.json")]

    def run(out, *extra):
        return rsb.main(["drive", str(sock), str(b / "survey"), str(tmp_path / out), *args, *extra])

    assert run("plain") == 0
    plain = [json.loads(r) for r in (tmp_path / "plain" / "sends.jsonl").read_text().splitlines()]
    assert run("sel", "--send-all", str(b / "select.json"), "--send-all-sha256", sha) == 0
    d = json.loads((tmp_path / "sel" / "drive.json").read_text())
    rows = [json.loads(r) for r in (tmp_path / "sel" / "sends.jsonl").read_text().splitlines()]
    assert d["ok"] and d["send_all"] == {"sha256": sha, "keys": len(sel["keys"])}
    assert json.loads((tmp_path / "plain" / "drive.json").read_text())["send_all"] is None
    chosen = [r for r in rows if "send_all" in r["roles"]]
    assert chosen and all(r["record"] == 1 for r in chosen) and len(rows) > len(plain)
    # refused before connecting (exit 2): another hash, a missing hash, a file of another build's records or fit
    assert run("x1", "--send-all", str(b / "select.json"), "--send-all-sha256", "0" * 64) == 2
    assert run("x2", "--send-all", str(b / "select.json")) == 2
    for n, edit in enumerate([{"records": sel["records"][:1]}, {"fit_sha256": "0" * 64}, {"kind": "other/1"}]):
        f = tmp_path / f"sel{n}.json"
        f.write_bytes(json.dumps({**sel, **edit}).encode())
        assert run(f"y{n}", "--send-all", str(f), "--send-all-sha256", hashlib.sha256(f.read_bytes()).hexdigest()) == 2
        assert json.loads((tmp_path / f"y{n}" / "drive.json").read_text())["problems"][0][1] == "select_not_this_build"


def test_a_select_not_written_is_not_a_drive_verdict(tmp_path, settings, monkeypatch, capsys):
    """Codex C3c-2b-1 code round 1 P2-5: exit 1 is the main drive's end only; a publish that cannot be synced is 3,
    one that finds a select.json already there 2."""
    _folder, b = _sup_build(tmp_path, settings)

    def fail(dest, raw):
        raise rsb.NotDurable(5, "report_not_durable: test")

    monkeypatch.setattr(rsb, "_publish", fail)
    assert _select(b) == 3
    assert json.loads(capsys.readouterr().out.strip().splitlines()[-1])["reason"] == "select_not_written"

    def race(dest, raw):
        raise FileExistsError(17, "File exists", str(dest))

    monkeypatch.setattr(rsb, "_publish", race)
    assert _select(b) == 2
    assert json.loads(capsys.readouterr().out.strip().splitlines()[-1])["reason"] == "select_exists"


@pytest.mark.parametrize("content", [None, [], {"kind": "x"}, "keys"])
def test_a_select_file_of_another_shape_is_refused_before_connecting(tmp_path, settings, monkeypatch, capsys, content):
    """Codex C3c-2b-1 code round 1 P3: a select file whose hash matches but is not an object of integer key pairs is
    select_not_this_build (exit 2), not a traceback."""
    _folder, b = _sup_build(tmp_path, settings)
    assert _select(b) == 0
    sel = json.loads((b / "select.json").read_text())
    if content == "keys":
        content = {**sel, "keys": [[1, 2.5]]}
    f = tmp_path / "other.json"
    f.write_text(json.dumps(content))
    _fake_client(monkeypatch)
    sock = tmp_path / "slam.sock"
    sock.touch()
    rc = rsb.main(["drive", str(sock), str(b / "survey"), str(tmp_path / "d"), "--laser=" + rsb.laser_arg(settings),
                   "--vehicle", str(VEHICLE), "--lidar", str(LIDAR), "--fit", str(b / "fit.json"),
                   "--first-report", str(b / "first" / "build_report.json"), "--send-all", str(f),
                   "--send-all-sha256", hashlib.sha256(f.read_bytes()).hexdigest()])
    assert rc == 2
    assert json.loads((tmp_path / "d" / "drive.json").read_text())["problems"][0][1] == "select_not_this_build"


def test_each_record_has_one_start_and_one_end_button(tmp_path, settings):
    """Codex C3c-2b-1 code round 2 P2-2: a supplement with two survey_end rows passed the build (the replay reads the
    last) and failed the registration; check_records refuses it as the registration does."""
    folder = _survey(tmp_path, settings)
    sup = folder / "survey_sup1.jsonl"
    ms.write_survey(sup, supplement=True, t0_ns=ms.T0 + 60 * 10**9, header=_sup_header(settings))
    rows = [json.loads(x) for x in sup.read_text().splitlines()]
    end = next(i for i, r in enumerate(rows) if r.get("t") == "survey_end")
    rows.insert(end, {"t": "survey_end", "host_ns": rows[end]["host_ns"] - 10**9})
    sup.write_text("".join(json.dumps(r) + "\n" for r in rows))
    (folder / "survey_sup1.jsonl.ok").write_text(hashlib.sha256(sup.read_bytes()).hexdigest() + "\n")
    assert (1, "record_buttons") in rsb.check_records(rsb.survey_paths(folder), settings)[0]


def test_select_takes_relative_paths_and_reports_a_broken_parameter_file(tmp_path, settings, monkeypatch, capsys):
    """Codex C3c-2b-1 code round 2 P2-1/P2-3: the build's copies by a relative path are the same files; a parameter
    file that is not YAML is an input refusal (2) with its line, never exit 1 (the end verdict)."""
    _folder, b = _sup_build(tmp_path, settings)
    params, layout = _copies(b)
    monkeypatch.chdir(b)
    base = ["select", ".", "--site-layout", str(layout.relative_to(b)), "--vehicle", str(VEHICLE), "--lidar",
            str(LIDAR), "--slam-params"]
    (b / "inputs" / "broken.yaml").write_text("a: [1,\n")
    assert rsb.main([*base, "inputs/broken.yaml"]) == 2
    assert json.loads(capsys.readouterr().out.strip().splitlines()[-1])["reason"] == "select_unreadable"
    assert rsb.main([*base, str(tmp_path / "outside.yaml")]) == 2
    assert json.loads(capsys.readouterr().out.strip().splitlines()[-1])["reason"] == "select_input_outside_build"
    assert rsb.main([*base, str(params.relative_to(b))]) == 0


@pytest.mark.parametrize("record, kind, value", [(0, "survey_start", True), (1, "survey_end", 11.5),
                                                 (0, "survey_start", "1")])
def test_a_button_time_that_is_not_an_integer_is_refused(tmp_path, settings, record, kind, value):
    """Codex C3c-2b-1 code round 3 P2: a button time true, 11.5 or "1" is record_buttons (the registration refuses
    it too), not a pass nor a TypeError."""
    folder = _survey(tmp_path, settings)
    ms.write_survey(folder / "survey_sup1.jsonl", supplement=True, t0_ns=ms.T0 + 60 * 10**9, header=_sup_header(settings),
                    ok_marker=True)
    path = rsb.survey_paths(folder)[record]
    rows = [json.loads(x) for x in path.read_text().splitlines()]
    rows = [{**r, "host_ns": value} if r.get("t") == kind else r for r in rows]
    path.write_text("".join(json.dumps(r) + "\n" for r in rows))
    Path(str(path) + ".ok").write_text(hashlib.sha256(path.read_bytes()).hexdigest() + "\n")
    assert (record, "record_buttons") in rsb.check_records(rsb.survey_paths(folder), settings)[0]


def test_a_hand_rectangle_on_a_supplement_builds_map_is_taken(tmp_path, settings, capsys):
    """C3c-2b-2 (Codex C3c-2b sketch round 2 P2-3): a hand rectangle's source is checked against the build's whole
    survey snapshot (both records), so a rectangle drawn on an earlier supplement build's final map is taken; the
    auto entries still replay the first pass's records (the main record alone)."""
    folder, b1 = _sup_build(tmp_path, settings)
    main_only = b1.parent
    assert json.loads((b1 / "mask.json").read_text())["empty"] is True
    _pass(b1 / "final", settings, b1 / "survey", fit=(b1 / "fit.json", b1 / "first" / "build_report.json"),
          mask=b1 / "mask.json", out=main_only.parent / f"{main_only.name}b1")
    edit = {"kind": "survey_mask_edit/1", "rects": [{"build": 1, "rect": [7.0, 7.5, 0.0, 0.5], "at": "t"}]}
    b2 = _build(main_only, settings, 2, edit=edit)
    for n in ("survey_sup1.jsonl", "survey_sup1.jsonl.ok"):
        (b2 / "survey" / n).write_bytes((folder / n).read_bytes())
    capsys.readouterr()
    assert _mask(b2) == 0, capsys.readouterr().out
    mask = json.loads((b2 / "mask.json").read_text())
    assert "b1" in mask["chains"] and not mask["empty"]
    # a source that mapped a record this snapshot does not hold is still refused
    (b2 / "survey" / "survey_sup1.jsonl").unlink()
    (b2 / "survey" / "survey_sup1.jsonl.ok").unlink()
    (b2 / "mask.json").unlink()
    assert _mask(b2) == 2


def test_the_final_drive_places_the_supplement_through_the_control_pass(tmp_path, settings, monkeypatch, capsys):
    """C3c-2b-2 (plan 2.9, Codex C3c-2b sketch round 2 P2-4): the auto mask's chain (the first pass) maps the main
    record alone; the final drive of both records needs --fallback-pass BUILD/control (this build's unmasked control
    of the same records and fit) to place the supplement's beams, else mask_fallback_missing before connecting; a
    pass that is not that control is mask_fallback_mismatch; drive.json names the control used."""
    _folder, b = _sup_build(tmp_path, settings, main_people=[(*PERSON, 0.0, 7.0)])
    mask = json.loads((b / "mask.json").read_text())
    assert not mask["empty"] and set(mask["chains"]) == {"first"}
    msha = hashlib.sha256((b / "mask.json").read_bytes()).hexdigest()
    _pass(b / "control", settings, b / "survey", fit=(b / "fit.json", b / "first" / "build_report.json"))
    _fake_client(monkeypatch)
    sock = tmp_path / "slam.sock"
    sock.touch()
    args = ["--laser=" + rsb.laser_arg(settings), "--vehicle", str(VEHICLE), "--lidar", str(LIDAR),
            "--fit", str(b / "fit.json"), "--first-report", str(b / "first" / "build_report.json"),
            "--mask", str(b / "mask.json"), "--mask-sha256", msha, "--slam-params", str(PARAMS)]

    def run(out, *extra):
        return rsb.main(["drive", str(sock), str(b / "survey"), str(tmp_path / out), *args, *extra])

    assert run("none") == 2
    assert json.loads((tmp_path / "none" / "drive.json").read_text())["problems"][0][1] == "mask_fallback_missing"
    assert run("main", "--fallback-pass", str(b / "main")) == 2  # masked, of the main record alone
    assert json.loads((tmp_path / "main" / "drive.json").read_text())["problems"][0][1] == "mask_fallback_mismatch"
    # Codex C3c-2b-2 code round 1 P2-3: the same control's files in another folder are not this build's control
    shutil.copytree(b / "control", tmp_path / "elsewhere" / "control")
    assert run("other", "--fallback-pass", str(tmp_path / "elsewhere" / "control")) == 2
    assert json.loads((tmp_path / "other" / "drive.json").read_text())["problems"][0][1] == "mask_fallback_mismatch"
    assert run("ok", "--fallback-pass", str(b / "control")) == 0
    d = json.loads((tmp_path / "ok" / "drive.json").read_text())
    control = json.loads((b / "control" / "build_report.json").read_text())
    assert d["ok"] and d["fallback"] == {
        "report_sha256": hashlib.sha256((b / "control" / "build_report.json").read_bytes()).hexdigest(),
        "map_id": control["map_id"]}
    rows = [json.loads(r) for r in (tmp_path / "ok" / "sends.jsonl").read_text().splitlines()]
    assert any(r["record"] == 1 for r in rows) and any(r["nan_beams"] for r in rows if r["record"] == 0)


def _sup_passes(b, settings, *, people_main=True):
    """A supplement build run on as the runner does after ``_sup_build``: select, the control (both records, no mask,
    the selection sent) when the mask is not empty, and the final (the mask, the selection, the control as the
    mask's fallback) -- its bundle beside the survey folder (``b.parent``)."""
    assert _select(b) == 0
    mask = json.loads((b / "mask.json").read_text())
    fit = (b / "fit.json", b / "first" / "build_report.json")
    if not mask["empty"]:
        _pass(b / "control", settings, b / "survey", fit=fit, send_all=b / "select.json")
    _pass(b / "final", settings, b / "survey", fit=fit, mask=b / "mask.json", send_all=b / "select.json",
          fallback=None if mask["empty"] else b / "control", out=b.parent.parent / f"{b.parent.name}{b.name}")
    return b.parent


BARE_ROOM = {**ms.ROOM_WIDE, "pillars": ()}


def test_the_erase_check_takes_a_supplement_that_cleared_the_suspect(tmp_path, settings):
    """C3c-2b-2 (plan 2.9): on a supplement build the 2 % rule runs on the main record alone (first -> main-only map,
    ``against`` main, no refit), the supplement may clear the main map's suspect and nothing else, and the evidence
    names the main-only map, the main pass and the selection; the final map holds no person. A room without pillars:
    with them the supplement's extra views clear pillar edge cells (the next test)."""
    _folder, b = _sup_build(tmp_path, settings, room=BARE_ROOM)
    survey = _sup_passes(b, settings)
    block = _erase(b, settings, survey)
    assert block["verdict"] == "pass", block["reasons"]
    assert block["metrics"]["against"] == "main" and block["metrics_refit"] is None and block["metrics_control"] is None
    assert block["supplement_cleared_other"] == [] and block["alignment_main"]["uncovered"] == []
    assert block["metrics_supplement"]["against"] == "final" and block["metrics_supplement"]["reasons"] == []
    assert len(block["suspects_before"]) == 1 and math.dist(block["suspects_before"][0]["centre"], SUSPECT[:2]) < 0.3
    assert block["suspects"] == []
    assert any(math.dist(p, SUSPECT[:2]) <= SUSPECT[2] + 0.1 for p in _removed_xy(block, survey.parent / f"{survey.name}b1"))
    main = json.loads((b / "main" / "build_report.json").read_text())
    ev = block["evidence"]
    assert ev["supplement"] == {"kind": "main_only_final", "map_id": main["map_id"]} and ev["alignment"] is None
    assert {"b1/select.json", "b1/main/build_report.json", "b1/survey/survey_sup1.jsonl"} <= set(ev["inputs"])
    assert rsb.survey_erase.erase_block_problem(block) is None
    fit_raw, final_raw = (b / "fit.json").read_bytes(), (b / "final" / "build_report.json").read_bytes()
    copies = {f"inputs/{PARAMS.name}", "site_layout.yaml"}
    assert rsb.rse.erase_evidence_problem(block, survey, 1, fit_raw, final_raw, copies=copies) is None
    # the copies are required by path: none given, or other files than the parameter and layout copies
    assert rsb.rse.erase_evidence_problem(block, survey, 1, fit_raw, final_raw) == "erase_unbound"
    assert rsb.rse.erase_evidence_problem(block, survey, 1, fit_raw, final_raw,
                                          copies={"inputs/vehicle.yaml", "site_layout.yaml"}) == "erase_unbound"
    for bad in ({**ev, "supplement": None}, {**ev, "supplement": {**ev["supplement"], "map_id": "0" * 64}},
                # Codex C3c-2b-2 code round 1 P2-2: the main bundle and the files the selection read are required
                {**ev, "inputs": {r: d for r, d in ev["inputs"].items() if not r.startswith("b1/main/bundle/")}},
                {**ev, "inputs": {r: d for r, d in ev["inputs"].items() if r != "b1/survey/site_record.yaml"}}):
        assert rsb.rse.erase_evidence_problem({**block, "evidence": bad}, survey, 1, fit_raw, final_raw,
                                              copies=copies) == "erase_unbound"
    # Codex C3c-2b-2 code round 2 P2: the lists are this check's, not select.json's -- a selection naming a part of
    # the main bundle, no main pass files or no inputs (the final sent it, so its hash agrees) is not taken
    sel = json.loads((b / "select.json").read_text())
    for cut in ({**sel, "main": {**sel["main"], "bundle": {"grid.npz": sel["main"]["bundle"]["grid.npz"]}}},
                {**sel, "main": {**sel["main"], "pass_files": {}}}, {**sel, "inputs": {}}):
        assert not rsb.rse._select_bound(cut, ev["inputs"], 1, copies=copies)
    assert rsb.rse._select_bound(sel, ev["inputs"], 1, copies=copies)
    # Codex round 4 P2-1: a path missing from the evidence never matches a null hash in the selection
    nulled = {**sel, "inputs": {**sel["inputs"], "survey/site_record.yaml": None}}
    gone = {r: d for r, d in ev["inputs"].items() if r != "b1/survey/site_record.yaml"}
    assert not rsb.rse._select_bound(nulled, gone, 1, copies=copies)


def test_a_supplement_that_cleared_more_than_its_suspect_fails(tmp_path, settings):
    """Plan 2.9 (Codex C3c-2b-2 design round P2-1/2/3): the supplement's extra views clear cells the main record's
    scans held -- pillar P1 and P3 edge cells and the residue of a person masked outside the zone -- and the rule stays
    strict: ``supplement_cleared_other`` (zone and outside alike) and the main map not covered one to one by the final
    (``alignment_lost``). The mask is not empty: the control (both records, the selection sent) is the final's
    fallback and its alignment, and the final's residual is judged against it."""
    _folder, b = _sup_build(tmp_path, settings, main_people=[(*PERSON, 0.0, 7.0)])
    survey = _sup_passes(b, settings)
    block = _erase(b, settings, survey)
    assert block["reasons"] == ["alignment_lost", "supplement_cleared_other"] and block["verdict"] == "fail"
    # the ws1 diagnostic gives every pass its own grid again, the selection sent where a pass sent it
    params, _layout = _copies(b)
    diag = rsb.rse.recount_diagnostic(b, final_bundle=survey.parent / f"{survey.name}{b.name}", settings=settings,
                                      slam_params=params, make_inputs=rsb.make_inputs)
    assert set(diag["passes"]) == {"first", "main", "control", "final"}
    assert all(p["dims_match"] and p["cells_differ"] == 0 for p in diag["passes"].values()), diag["passes"]
    # both kinds: the person the mask took out of the main record, and what the supplement cleared besides
    gone = _removed_xy(block, survey.parent / f"{survey.name}{b.name}")
    assert any(math.dist(p, PERSON[:2]) <= PERSON[2] + 0.1 for p in gone)
    assert all(any(math.dist(p, c) <= 0.01 for p in gone) for c in block["supplement_cleared_other"])
    pillars = {p[:2]: p[2] for p in ms.ROOM_WIDE["pillars"]}
    assert all(math.dist(c, xy) <= r + 0.1 for c in block["alignment_main"]["uncovered"]
               for xy, r in [min(pillars.items(), key=lambda kv: math.dist(c, kv[0]))])
    near_pillar = [c for c in block["supplement_cleared_other"] if any(math.dist(c, xy) <= r + 0.1
                                                                       for xy, r in pillars.items())]
    assert near_pillar and all(c in near_pillar or math.dist(c, PERSON[:2]) <= PERSON[2] + 0.1
                               for c in block["supplement_cleared_other"])
    assert block["metrics_control"]["against"] == "final" and block["metrics_control"]["mask_residual"] == 0
    assert block["alignment"]["uncovered"] == []
    control = json.loads((b / "control" / "build_report.json").read_text())
    assert block["evidence"]["alignment"] == {"kind": "control", "map_id": control["map_id"]}
    d = json.loads((b / "final" / "drive" / "drive.json").read_text())
    assert d["fallback"]["map_id"] == control["map_id"]
    assert rsb.rse.erase_evidence_problem(block, survey, 1, (b / "fit.json").read_bytes(),
                                          (b / "final" / "build_report.json").read_bytes(),
                                          copies={f"inputs/{PARAMS.name}", "site_layout.yaml"}) is None


def test_the_erase_check_refuses_a_final_not_sent_the_selection(tmp_path, settings):
    """The final's drive must name select.json's hash (and a main-only build none): a select.json changed after the
    final is erase_inputs_mismatch."""
    _folder, b = _sup_build(tmp_path, settings, main_people=[(*PERSON, 0.0, 7.0)])
    survey = _sup_passes(b, settings)
    sel = json.loads((b / "select.json").read_text())
    (b / "select.json").write_text(json.dumps({**sel, "radius_m": 9.0}))
    with pytest.raises(rsb.rse.Refused) as exc:
        _erase(b, settings, survey)
    assert exc.value.reason == "erase_inputs_mismatch"


def test_the_report_command_reading_a_missing_file_prints_a_judgement_line(tmp_path, capsys):
    """Codex code round 1 P2: an unreadable step file is a refusal line with its fix, not a traceback."""
    folder = tmp_path / "survey"
    folder.mkdir()
    rc = rsb.main(["report", "--survey", str(folder), "--final-report", str(tmp_path / "final.json"),
                   "--fit", str(tmp_path / "fit.json"), "--site-check", str(tmp_path / "check.json"),
                   "--l4", str(tmp_path / "l4.json"), "--inputs", str(tmp_path / "inputs"),
                   "--site-layout", str(LAYOUT), "--out", str(folder / "site_survey_b1.json"),
                   "--vehicle", str(VEHICLE), "--lidar", str(LIDAR)])
    line = json.loads(capsys.readouterr().out.strip().splitlines()[-1])
    assert rc == 2 and line["registrable"] is False and line["fix"] == "rebuild" and line["hint"]
    assert line["refusals"] == [{"what": "input_unreadable", "fix": "rebuild"}]
    assert line["reason"].startswith("input_unreadable: FileNotFoundError")


def test_all_turns_an_unreadable_step_file_into_an_environment_line(tmp_path, monkeypatch):
    def broken(folder, **kw):
        raise ValueError("Expecting value: line 1 column 1 (char 0)")

    monkeypatch.setattr(rsb, "_build_all", broken)
    rc, line = rsb.build_all(tmp_path, site_layout=LAYOUT, vehicle=VEHICLE, lidar=LIDAR)
    assert rc == 3 and line["registrable"] is False and line["reason"].startswith("environment: ValueError")



@pytest.mark.parametrize("bad", ["final", "fit", "site_check", "l4"])
def test_a_step_file_that_is_not_a_json_object_is_an_input_line(tmp_path, settings, capsys, bad):
    """Codex code round 2 P2: ``[]`` where a step's result belongs is a refusal line, not a traceback."""
    folder, fit, final = _report_parts(tmp_path, settings)
    path = {"final": tmp_path / "final.json", "fit": fit, "site_check": tmp_path / "check.json",
            "l4": tmp_path / "l4.json"}[bad]
    (tmp_path / "l4.json").write_text(json.dumps(_l4_pass(folder, tmp_path / "b1", settings, final["map_id"])))
    path.write_text("[]")
    rc = rsb.main(["report", "--survey", str(folder), "--final-report", str(tmp_path / "final.json"), "--fit", str(fit),
                   "--site-check", str(tmp_path / "check.json"), "--l4", str(tmp_path / "l4.json"),
                   "--inputs", str(tmp_path / "b1" / "inputs"), "--site-layout", str(LAYOUT),
                   "--out", str(folder / "site_survey_b1.json"), "--vehicle", str(VEHICLE), "--lidar", str(LIDAR)])
    line = json.loads(capsys.readouterr().out.strip().splitlines()[-1])
    assert rc == 2 and line["reason"] == f"input_unreadable: ValueError: {bad}: not a JSON object"
    assert line["registrable"] is False and line["fix"] == "rebuild"


def test_the_report_command_with_unreadable_fallback_settings_prints_its_line(tmp_path, capsys):
    folder = tmp_path / "survey"
    folder.mkdir()
    rc = rsb.main(["report", "--survey", str(folder), "--final-report", str(tmp_path / "final.json"),
                   "--fit", str(tmp_path / "fit.json"), "--site-check", str(tmp_path / "check.json"),
                   "--l4", str(tmp_path / "l4.json"), "--inputs", str(tmp_path / "inputs"),
                   "--site-layout", str(LAYOUT), "--out", str(folder / "site_survey_b1.json"),
                   "--vehicle", str(VEHICLE), "--lidar", str(tmp_path / "no_lidar.yaml")])
    line = json.loads(capsys.readouterr().out.strip().splitlines()[-1])
    assert rc == 2 and line["reason"].startswith("input_unreadable:") and line["fix"] == "rebuild"


@pytest.mark.parametrize("bad", ["final_fit_list", "layout_gone"])
def test_a_wrong_value_inside_a_step_file_or_a_layout_gone_is_an_input_line(tmp_path, settings, capsys, bad):
    """Codex code round 3 P2: past the object check, a list where the final's fit belongs or the layout removed after
    the step files were read still ends in the refusal line."""
    folder, fit, final = _report_parts(tmp_path, settings)
    (tmp_path / "l4.json").write_text(json.dumps(_l4_pass(folder, tmp_path / "b1", settings, final["map_id"])))
    layout = LAYOUT
    if bad == "final_fit_list":
        (tmp_path / "final.json").write_text(json.dumps({**final, "fit": [1]}))
    else:
        layout = tmp_path / "gone_layout.yaml"
    rc = rsb.main(["report", "--survey", str(folder), "--final-report", str(tmp_path / "final.json"), "--fit", str(fit),
                   "--site-check", str(tmp_path / "check.json"), "--l4", str(tmp_path / "l4.json"),
                   "--inputs", str(tmp_path / "b1" / "inputs"), "--site-layout", str(layout),
                   "--out", str(folder / "site_survey_b1.json"), "--vehicle", str(VEHICLE), "--lidar", str(LIDAR)])
    line = json.loads(capsys.readouterr().out.strip().splitlines()[-1])
    assert rc == 2 and line["reason"].startswith("input_unreadable:") and line["fix"] == "rebuild", line


def test_a_missing_container_record_beside_the_bridge_folders_is_a_bridge_that_started(tmp_path):
    """Codex code round 4 P1: ``docker inspect`` failed after the bridge started -- no record, but not a pre-check."""
    b = tmp_path / "b1"
    b.mkdir()
    assert rsb.l4_container_record(b) is None  # the runner stopped at its pre-check
    (b / "l4_bridge").mkdir()
    assert rsb.l4_container_record(b) == {}
    (b / "l4_container.json").write_text('[{"Image": "sha256:img", "Con')
    assert rsb.l4_container_record(b) == {}  # truncated
    (b / "l4_container.json").write_text('[{"Image": "sha256:img"}]')
    assert rsb.l4_container_record(b) == [{"Image": "sha256:img"}]


def test_the_report_command_with_a_broken_input_manifest_prints_its_line(tmp_path, capsys):
    """Codex code round 4 P2: the first read of ``inputs.json`` is inside the input line too."""
    folder, inputs = tmp_path / "survey", tmp_path / "inputs"
    folder.mkdir()
    inputs.mkdir()
    kinds = {**{k: f"config/{k}.yaml" for k in rsb.INPUT_KINDS}, "lidar": []}  # every kind, one of the wrong type
    (tmp_path / "inputs.json").write_text(json.dumps({"kinds": kinds, "files": {}, "site_layout": {}}))
    rc = rsb.main(["report", "--survey", str(folder), "--final-report", str(tmp_path / "final.json"),
                   "--fit", str(tmp_path / "fit.json"), "--site-check", str(tmp_path / "check.json"),
                   "--l4", str(tmp_path / "l4.json"), "--inputs", str(inputs),
                   "--site-layout", str(LAYOUT), "--out", str(folder / "site_survey_b1.json"),
                   "--vehicle", str(VEHICLE), "--lidar", str(LIDAR)])
    line = json.loads(capsys.readouterr().out.strip().splitlines()[-1])
    assert rc == 2 and line["reason"].startswith("input_unreadable: TypeError") and line["fix"] == "rebuild", line


def test_the_l4_policy_head_follows_the_chassis_outline(settings):
    """Codex 5b impl r1 P2-3: the outline the mount ring is judged against comes from the chassis model's parameters,
    which the URDF hash does not hold -- another outline is another head, so the L4 binding tells them apart."""
    import copy

    layer = REPO / "config/real/obstacle_layer_real.yaml"
    on = dataclasses.replace(settings, lidar_cfg=dataclasses.replace(
        settings.lidar_cfg, no_return_clear_m=1.5, no_return_ring_margin_m=0.05))
    chassis = copy.deepcopy(on.chassis)
    chassis["catalogue"]["overall_width_m"] = float(chassis["catalogue"]["overall_width_m"]) + 0.2
    wider = dataclasses.replace(on, chassis=chassis)
    a, b = rsb.l4_no_return_head(on, layer), rsb.l4_no_return_head(wider, layer)
    assert a is not None and b is not None and "body" in a and a != b
    assert rsb.l4_no_return_head(settings, layer) == {"rule": a["rule"], "disabled": True}


def test_the_scan_losses_of_a_survey_are_one_command(tmp_path, capsys):
    """Lead 2026-12-17: the field sheet's line after the survey; a survey folder, no build needed, one line."""
    import make_record as mr

    rec = tmp_path / "obs.jsonl"
    mr.write_record(rec, seconds=2.0, imu=False, synthetic=False)
    got = [r for r in map(json.loads, rec.read_text().splitlines()) if r.get("t") == "scan"]
    folder = tmp_path / "hall_s1"
    folder.mkdir()
    rows = [{"t": "header"}, {"t": "survey_start", "host_ns": int(got[0]["host_recv_ns"]) - 1}]
    rows += [{"t": "survey_scan", "host_recv_ns": int(r["host_recv_ns"]), "frame": r["frame"]} for r in got]
    (folder / "survey.jsonl").write_text("".join(json.dumps(r) + "\n" for r in rows))
    assert rsb.main(["scan-losses", str(folder), "--lidar", str(mr.LIDAR_YAML)]) == 0
    line = json.loads(capsys.readouterr().out)
    assert line["frames"] > 0 and line["lost"] == 0 and line["too_long"] == 0
