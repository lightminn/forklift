"""The real truck's registration (docs/plans/2026-12-03-real-survey-map.md 2.7-1..3, C3b): a site survey's build is
checked as a candidate on a copy of the operating registry (add-site's checks and the REAL prepare_run), then committed
under the registry's lock through a journal and a pending marker to the registry and the current site pointer; a stop
anywhere is recovered by the next run, a rerun of a finished registration returns it, and a restore registers an old
journal's S10-A again."""

from __future__ import annotations

import dataclasses
import hashlib
import json
import math
import os
from pathlib import Path

import numpy as np
import pytest
import yaml

from test_slam_bundle_registry import (LIDAR_TEST, REPO, _report_for, _site_report, _survey_head,  # noqa: F401
                                       _survey_rows, _write_survey, adapter_frames)
from tools import real_survey_register as rsr

from forklift_core.live import real_run as rr
from forklift_core.live import site_pointer as sp
from forklift_core.live.real_assembly import AssemblyRefused
from forklift_core.live.real_site import REAL_ENCODER_MODEL

VEHICLE = REPO / "config/real/vehicle.yaml"
LAYOUT = {"kind": "site_layout/1", "site": "hall-a",
          "pallets": [{"id": "P1", "type": "s10_pallet", "xy": [3.0, 0.0], "yaw_deg": 0.0, "depth_m": 0.6,
                       "width_m": 0.4, "surface_m": 0.13}],
          "drop_slots": [{"id": "D1", "xy": [4.0, -1.5], "yaw_deg": -90.0, "surface_m": 0.0}],
          "fixed_objects": [{"id": "F1", "xy": [2.5, -2.0], "size_m": 0.3}], "photos": []}


def sha(path) -> str:
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


class Crash(BaseException):
    """A stop in the middle (as a kill would: nothing below catches it)."""


def _grid_bundle(folder: Path, tag: bytes):
    from forklift_core.localization import slam_map as sm

    folder.mkdir(parents=True)
    (folder / "map.posegraph").write_bytes(b"graph")
    (folder / "map.data").write_bytes(tag)
    np.savez(folder / "grid.npz", data=np.zeros((50, 70), np.int8), origin=np.asarray((-1.0, -2.5, 0.0)),
             resolution_m=0.1)
    hashes = {n: sm.file_sha256(folder / n) for n in sm.BUNDLE_FILES}
    (folder / "manifest.json").write_text(json.dumps({"format": sm.FORMAT, "map_id": sm.map_id_of(hashes),
                                                      "files": hashes}))
    return sm.map_id_of(hashes)


def _setup(tmp_path, frames, *, site="hall-a", survey_name="hall_s1", root=None, layout=None):
    """A bundle root with a survey folder (record, .ok, site record) and its build 1 (bundle + report); returns the
    registration argv and the pieces. ``build(k)`` adds build k of the same survey (another map)."""
    from forklift_core.live import site_record as sr
    from forklift_core.live.real_run import chassis_reference
    from forklift_core.localization.start_reloc import base_from_rear
    from forklift_core.plant.real_vehicle import chassis_model_path, load_real_vehicle

    urdf = chassis_model_path(VEHICLE).parent / "forklift.urdf"
    root = root or tmp_path.resolve() / "bundles"
    survey = root / survey_name
    survey.mkdir(parents=True)
    record = survey / "site_record.yaml"
    text = (REPO / "config/real/site/example_site_record.yaml").read_text()
    record.write_text(text.replace("site: hall-a", f"site: {site}"))
    layout_path = tmp_path / f"layout_{survey_name}.yaml"
    layout_path.write_text(yaml.safe_dump({**LAYOUT, "site": site, **(layout or {})}, sort_keys=False))
    rec = sr.load_site_record(record)
    _tip, rear_offset, _c = chassis_reference(urdf)
    p = {"urdf": urdf, "record": record, "layout": layout_path, "survey": survey, "root": root,
         "registry": root / sp.REGISTRY, "cal": load_real_vehicle(VEHICLE).calibration_id, "lidar": LIDAR_TEST,
         "start": base_from_rear(tuple(rec.start_rear), rear_offset), "zone": list(rec.zone)}
    _write_survey(survey / "survey.jsonl", _survey_rows(_survey_head(p), frames))

    def build(k):
        map_id = _grid_bundle(root / f"{survey_name}b{k}", f"{survey_name}-{k}".encode())
        p["body"] = _site_report(site_record_sha256=sha(record), start_pose=list(p["start"]), map_id=map_id,
                                 site=site, encoder_model=REAL_ENCODER_MODEL,
                                 config_sha256={"lidar": sha(LIDAR_TEST), "chassis": sha(urdf)},
                                 vehicle_calibration_id=p["cal"], zone=p["zone"],
                                 fixed_objects_sha256=sr.fixed_objects_sha256(sr.load_site_layout(layout_path)))
        body = _report_for(p, ["survey.jsonl", "survey.jsonl.ok"])
        (survey / f"site_survey_b{k}.json").write_text(json.dumps(body))
        return map_id

    p["build"] = build
    p["map_id"] = build(1)
    return argv(p, 1), p


def argv(p, k):
    return [str(p["survey"]), "--build", str(k), "--site-layout", str(p["layout"]), "--registry", str(p["registry"]),
            "--vehicle", str(VEHICLE), "--lidar", str(LIDAR_TEST)]


def restore_argv(p, journal):
    return ["--restore", str(journal), "--site-layout", str(p["layout"]), "--registry", str(p["registry"]),
            "--vehicle", str(VEHICLE), "--lidar", str(LIDAR_TEST)]


def run(argv_, capsys) -> tuple[int, dict]:
    code = rsr.main(argv_)
    out = capsys.readouterr().out.strip().splitlines()
    return code, json.loads(out[-1])


def prepared(p):
    """The operating run's own preparation on what the pointer names (as the sequencer would start it)."""
    ptr = sp.read_pointer(p["root"])
    paths = rr.RunPaths(s10a=Path(ptr["s10a"]), hil=False, site_record=Path(ptr["site_record"]),
                        registry=Path(ptr["registry"]), bundle_root=Path(ptr["bundle_root"]), vehicle=VEHICLE,
                        lidar_config=LIDAR_TEST)
    return rr.prepare_run(paths, jobs_factory=rsr._NoJobs)  # noqa: SLF001 -- no plan worker for a check


def stale(prep) -> list:
    return sp.current_site_refusal(prep.paths, row=prep.site.row, s10a_sha256=prep.hashes["s10a"],
                                   site_record_sha256=prep.hashes["site_record"])


def journal(p, k, j) -> Path:
    return p["survey"] / f"register_b{k}_r{j}.json"


def jread(path) -> dict:
    return json.loads(Path(path).read_text())


def live_row(p):
    book = yaml.safe_load(p["registry"].read_text())
    [row] = [r for r in book["bundles"] if r["site_record_sha256"] == sha(p["record"])]
    return row


# --- the happy path ----------------------------------------------------------------------------------------------
def test_a_registration_writes_the_s10a_the_row_the_pointer_and_its_journal(tmp_path, adapter_frames, capsys):
    a, p = _setup(tmp_path, adapter_frames)
    code, out = run(a, capsys)
    assert code == 0 and out["ok"] is True and out["state"] == "committed", out
    j1 = journal(p, 1, 1)
    assert out["journal"] == str(j1) and jread(j1)["state"] == "committed" and out["recovered"] == []
    s10a = p["survey"] / "s10a_b1_r1.yaml"
    assert out["s10a"] == str(s10a) and out["map_id"] == p["map_id"] and out["bundle"] == str(p["root"] / "hall_s1b1")
    d = yaml.safe_load(s10a.read_text())
    # the plan's fields from the layout, the record and the report (layout yaw degrees -> radians)
    assert d["map_id"] == p["map_id"] and d["bounds"] == p["zone"] and d["start_rear"] == d["wait_pose"] == [0, 0, 0]
    assert d["pallet"] == {"id": "P1", "kind": "s10_pallet", "depth_m": 0.6, "width_m": 0.4, "surface_m": 0.13}
    assert d["check_pallet_pose"] == [3.0, 0.0, 0.0]
    assert d["destination"]["id"] == "D1" and d["destination"]["pose"] == pytest.approx([4.0, -1.5, -math.pi / 2])
    assert d["destination"]["surface_m"] == 0.0  # 17-a: both support heights copied from the layout
    book = yaml.safe_load(p["registry"].read_text())
    assert book["operating"] is True
    row = live_row(p)
    assert row["registration_id"] == out["registration_id"] and len(row["registration_id"]) == 32
    assert row["s10a_sha256"] == sha(s10a) and row["folder"] == "hall_s1b1" and row["name"] == "hall_s1b1"
    ptr = sp.read_pointer(p["root"])
    assert ptr["journal"] == str(j1) and ptr["registration_id"] == row["registration_id"]
    assert ptr["s10a_sha256"] == sha(s10a) and ptr["site_record_sha256"] == sha(p["record"])
    assert not (p["root"] / sp.PENDING).exists()
    assert not list(p["root"].glob(".site_registry.cand-*"))  # the candidate copy is gone
    prep = prepared(p)  # C6 passes on what was registered, and the pointer is current
    assert stale(prep) == []


def test_a_rerun_of_a_finished_registration_returns_it(tmp_path, adapter_frames, capsys):
    a, p = _setup(tmp_path, adapter_frames)
    _, first = run(a, capsys)
    code, again = run(a, capsys)
    assert code == 0 and again["journal"] == first["journal"] and again["registration_id"] == first["registration_id"]
    assert not journal(p, 1, 2).exists()


def test_a_changed_layout_registers_again_as_the_next_j(tmp_path, adapter_frames, capsys):
    a, p = _setup(tmp_path, adapter_frames)
    _, first = run(a, capsys)
    d = yaml.safe_load(p["layout"].read_text())
    d["drop_slots"][0]["xy"] = [4.0, -1.0]
    p["layout"].write_text(yaml.safe_dump(d, sort_keys=False))
    code, out = run(a, capsys)
    assert code == 0 and out["journal"] == str(journal(p, 1, 2)) and out["registration_id"] != first["registration_id"]
    assert live_row(p)["registration_id"] == out["registration_id"]


def test_the_rerun_checks_the_candidate_again(tmp_path, adapter_frames, capsys):
    """Plan 2.7-2 (Codex C3 round 4 P1): a rerun after the fixed objects changed is not a success."""
    a, p = _setup(tmp_path, adapter_frames)
    run(a, capsys)
    d = yaml.safe_load(p["layout"].read_text())
    d["fixed_objects"][0]["size_m"] = 0.5
    p["layout"].write_text(yaml.safe_dump(d, sort_keys=False))
    code, out = run(a, capsys)
    assert code == 6 and out["ok"] is False and "fixed objects" in out["reason"]


def test_a_rerun_whose_registration_was_replaced_meanwhile_registers_anew(tmp_path, adapter_frames, capsys,
                                                                         monkeypatch):
    """Codex C3b round 2 P2: the rerun keeps prepare_run's outcome, success or refusal, and applies it only when the
    row and the pointer still name its journal under the lock; else a new registration."""
    a, p = _setup(tmp_path, adapter_frames)
    _, first = run(a, capsys)
    real = rsr.prepare_run
    calls = {"n": 0}

    def prepare(paths, **kw):
        calls["n"] += 1
        if calls["n"] == 1:  # the rerun's own check: another registration replaces this key's row meanwhile
            book = yaml.safe_load(p["registry"].read_text())
            book["bundles"][0].update(registration_id="f" * 32, s10a_sha256="0" * 64)
            p["registry"].write_bytes(rsr.reg.dump(book))
        return real(paths, **kw)

    monkeypatch.setattr(rsr, "prepare_run", prepare)
    code, out = run(a, capsys)
    assert code == 0 and out["journal"] == str(journal(p, 1, 2)) and calls["n"] >= 2
    assert live_row(p)["registration_id"] == out["registration_id"] != first["registration_id"]


# --- refusals before anything is written ---------------------------------------------------------------------------
def test_the_registry_must_be_the_roots_site_registry(tmp_path, adapter_frames, capsys):
    a, p = _setup(tmp_path, adapter_frames)
    other = p["root"] / "bundles.yaml"
    a[a.index("--registry") + 1] = str(other)
    code, out = run(a, capsys)
    assert code == 2 and out["reason"].startswith("registry_name")
    elsewhere = tmp_path / "x" / sp.REGISTRY
    elsewhere.parent.mkdir()
    a[a.index("--registry") + 1] = str(elsewhere)
    code, out = run(a, capsys)
    assert code == 2 and out["reason"].startswith("outside_root")


def test_a_registry_that_is_not_operating_is_never_written(tmp_path, adapter_frames, capsys):
    a, p = _setup(tmp_path, adapter_frames)
    p["registry"].write_text(yaml.safe_dump({"bundles": []}))
    before = p["registry"].read_bytes()
    code, out = run(a, capsys)
    assert code == 2 and out["reason"].startswith("not_operating_registry")
    assert p["registry"].read_bytes() == before and not journal(p, 1, 1).exists()


@pytest.mark.parametrize("over", [{"pallets": []}, {"drop_slots": []}, {"pallets": [], "drop_slots": []}])
def test_a_layout_without_a_pallet_or_a_drop_slot_registers_and_the_operating_run_starts(tmp_path, adapter_frames,
                                                                                         capsys, over):
    """Map placement D7: both are placed on the operating console's map; the S10-A has the size and the support of the
    kind and no pose -- no made-up one."""
    a, p = _setup(tmp_path, adapter_frames, layout=over)
    code, out = run(a, capsys)
    assert code == 0 and out["state"] == "committed", out
    assert not [w for w in out["warnings"] if w["what"] == "check_plan_failed"]
    d = yaml.safe_load(Path(out["s10a"]).read_text())
    assert (d["check_pallet_pose"] is None) == ("pallets" in over)
    assert (d["destination"]["pose"] is None) == ("drop_slots" in over)
    if "pallets" in over:
        assert d["pallet"] == {"id": "P-S10", "kind": "bundled", "depth_m": 0.295, "width_m": 0.455, "surface_m": 0.0}
    prep = prepared(p)
    assert prep.check_plan == "not_placed" and prep.check_plan_ok is None and prep.check_legs_m == {}
    assert rr.run_time_budget_s(dataclasses.replace(prep, paths=dataclasses.replace(prep.paths, full_transport=True))) > 0


def test_the_supports_of_what_the_layout_has_not_are_options(tmp_path, adapter_frames, capsys):
    a, p = _setup(tmp_path, adapter_frames, layout={"pallets": [], "drop_slots": []})
    code, out = run([*a, "--pick-surface-m", "0.05", "--drop-surface-m", "0.0"], capsys)
    assert code == 0 and out["state"] == "committed", out
    d = yaml.safe_load(Path(out["s10a"]).read_text())
    assert d["pallet"]["surface_m"] == 0.05 and d["destination"]["surface_m"] == 0.0
    b, q = _setup(tmp_path / "with", adapter_frames)
    code, out = run([*b, "--pick-surface-m", "0.05"], capsys)
    assert code == 2 and out["reason"].startswith("arguments") and not journal(q, 1, 1).exists()


def test_a_name_the_layout_gave_away_is_not_the_unplaced_ones():
    from types import SimpleNamespace

    from forklift_core.live.site_record import DropSlot

    rec = SimpleNamespace(start_rear=(0.0, 0.0, 0.0), zone=(-1.0, 6.0, -2.5, 2.5))
    layout = SimpleNamespace(pallets=(), drop_slots=(DropSlot("P-S10", (4.0, -1.5, 0.0), 0.0),), fixed_objects=())
    d = yaml.safe_load(rsr.s10a_bytes(record=rec, layout=layout, map_id="m"))
    assert d["destination"]["id"] == "P-S10" and d["pallet"]["id"] == "P-S10-1"


def test_the_kinds_size_is_the_measured_one():
    book = yaml.safe_load(rsr.KINDS.read_text())
    width, depth = yaml.safe_load((REPO / "config/real/bundled_pallet_measurements.yaml").read_text())[
        "deck_outline_cm"]["value"]
    assert book["default"] == "bundled" and list(book["kinds"]) == ["bundled"]
    assert book["kinds"]["bundled"] == pytest.approx({"depth_m": depth / 100, "width_m": width / 100, "insert_m": 0.275, "on_site": 1})


def _edit_report(p, change, k=1):
    rpath = p["survey"] / f"site_survey_b{k}.json"
    body = json.loads(rpath.read_text())
    change(body)
    rpath.write_text(json.dumps(body))


def test_a_report_the_judgement_refuses_is_refused_before_a_journal_with_its_fix(tmp_path, adapter_frames, capsys):
    """Warn-not-refuse plan 2.5: exit 6 names the reason, the way to fix it and the hint (lead 12-05)."""
    a, p = _setup(tmp_path, adapter_frames)
    _edit_report(p, lambda b: b.update(erase={"verdict": "not_run", "map_id": None}))
    code, out = run(a, capsys)
    assert code == 6 and out["reason"] == "report_not_accepted:erase_not_run" and not journal(p, 1, 1).exists()
    assert out["fix"] == "rebuild" and out["hint"] == rsr.rs.FIX_HINT["rebuild"]
    _edit_report(p, lambda b: b.update(reasons=["records_changed", "no_scans"]))
    code, out = run(a, capsys)
    assert code == 6 and out["reason"] == "report_not_accepted:no_scans" and out["fix"] == "resurvey"


def test_a_failed_check_plan_registers_with_a_warning_and_the_operating_run_starts(tmp_path, adapter_frames, capsys,
                                                                                   monkeypatch):
    """Lead 2026-12-08 (hardware-day mock review 15): the reference plan to the layout's pallet fails -- the survey is
    registered with ``check_plan_failed`` on the line and the journal; the operating run starts all the same:
    the pallet is placed elsewhere on its map (map placement D7)."""
    from types import SimpleNamespace

    a, p = _setup(tmp_path, adapter_frames)
    monkeypatch.setattr(rr, "check_plan", lambda *_a, **_k: SimpleNamespace(success=False, status="no_path"))
    code, out = run(a, capsys)
    assert code == 0 and out["state"] == "committed", out
    want = {"what": "check_plan_failed", "source": "register", "status": "no_path", "fix": "move_layout"}
    assert want in out["warnings"] and want in jread(out["journal"])["warnings"]
    prep = prepared(p)
    assert prep.check_plan == "no_path" and prep.check_plan_ok is False
    code, again = run(a, capsys)  # the rerun returns it, warning and all
    assert code == 0 and again["journal"] == out["journal"] and want in again["warnings"]


def test_a_report_with_failed_checks_registers_with_its_warnings(tmp_path, adapter_frames, capsys):
    """Warn-not-refuse plan 2.5: L4 failed and the erase check failed on this build -- registered; the row, the
    journal, the line and the operating run's preparation carry the warnings; a rerun returns them again."""
    a, p = _setup(tmp_path, adapter_frames)

    def failed(b):
        b["reasons"] = ["l4_not_passed", "erase_not_passed"]
        b["l4"] = {**b["l4"], "verdict": "fail", "reason": "not_localized"}
        b["erase"] = {**b["erase"], "verdict": "fail", "reasons": ["person_suspected"]}
    _edit_report(p, failed)
    code, out = run(a, capsys)
    assert code == 0 and out["state"] == "committed", out
    want = [("l4_failed", "survey"), ("erase_not_passed", "survey")]
    assert [(w["what"], w["source"]) for w in out["warnings"]] == want
    assert [(w["what"], w["source"]) for w in live_row(p)["warnings"]] == want
    assert [(w["what"], w["source"]) for w in jread(out["journal"])["warnings"]] == want
    assert [(w["what"], w["source"]) for w in prepared(p).site.warnings] == want
    code, again = run(a, capsys)
    assert code == 0 and again["journal"] == out["journal"] and again["warnings"] == out["warnings"]


def test_a_start_off_the_tape_registers_with_the_registrys_start_warning(tmp_path, adapter_frames, capsys):
    a, p = _setup(tmp_path, adapter_frames)
    x, y, yaw = p["start"]
    _edit_report(p, lambda b: b.update(start_pose=[x + 0.12, y, yaw]))
    code, out = run(a, capsys)
    assert code == 0, out
    assert [(w["what"], w["source"]) for w in out["warnings"]] == [("start", "registry")]  # not again from C6


def test_settings_changed_while_registering_refuses_with_reregister(tmp_path, adapter_frames, capsys, monkeypatch):
    """Codex plan round 3 P2-6: a settings file changed between the candidate check and prepare_run is no
    ``config_changed`` warning at registration -- it refuses, the registry and the pointer left as they were."""
    a, p = _setup(tmp_path, adapter_frames)
    real = rsr.prepare_run

    def changed(*args, **kw):
        prep = real(*args, **kw)
        prep.site.warnings.append({"what": "config_changed", "source": "c6", "which": "lidar", "survey": "0" * 12,
                                   "now": "1" * 12})
        return prep
    monkeypatch.setattr(rsr, "prepare_run", changed)
    code, out = run(a, capsys)
    assert code == 6 and out["reason"] == "settings_changed_while_registering" and out["fix"] == "reregister"
    assert out["state"] == "refused" and not p["registry"].exists() and not (p["root"] / sp.POINTER).exists()
    assert jread(journal(p, 1, 1))["state"] == "refused"


def test_a_settings_file_changed_after_prepare_run_refuses_before_the_commit(tmp_path, adapter_frames, capsys,
                                                                             monkeypatch):
    """Codex code round 1 P1-4: the lidar file changed after the candidate check and prepare_run passed, before the
    commit -- read again in the lock, it refuses; the registry and the pointer left as they were."""
    a, p = _setup(tmp_path, adapter_frames)
    lidar = tmp_path / "lidar_copy.yaml"
    lidar.write_bytes(Path(p["lidar"]).read_bytes())
    a[a.index("--lidar") + 1] = str(lidar)
    real = rsr._sync_inputs

    def sync_then_edit(*args, **kw):
        real(*args, **kw)
        lidar.write_bytes(lidar.read_bytes() + b"\n# edited during the registration\n")
    monkeypatch.setattr(rsr, "_sync_inputs", sync_then_edit)
    code, out = run(a, capsys)
    assert code == 6 and out["reason"] == "settings_changed_while_registering" and out["fix"] == "reregister", out
    assert not p["registry"].exists() and not (p["root"] / sp.POINTER).exists()
    assert jread(journal(p, 1, 1))["state"] == "refused"


def _older_lidar(p, a, tmp_path, change, *, kept=True):
    """The survey as made with the test's lidar file, its copy kept by the build; the file given now changed since."""
    if kept:
        copy = p["survey"] / "b1/inputs/config/real/lidar.yaml"
        copy.parent.mkdir(parents=True)
        copy.write_bytes(Path(p["lidar"]).read_bytes())
    _edit_report(p, lambda r: r.update(inputs={"dir": "/another/host/hall_s1/b1/inputs",
                                               "kinds": {"lidar": "config/real/lidar.yaml"}}))
    raw = yaml.safe_load(Path(p["lidar"]).read_text())
    change(raw)
    now = tmp_path / "lidar_now.yaml"
    now.write_text(yaml.safe_dump(raw))
    a[a.index("--lidar") + 1] = str(now)


def test_a_survey_from_before_the_empty_directions_distance_changed_registers_with_a_warning(tmp_path, adapter_frames,
                                                                                            capsys):
    """Lead 2026-12-24: the distance an empty direction is cleared to draws no part of the map, so its change does not
    ask for the room to be driven round again."""
    a, p = _setup(tmp_path, adapter_frames)
    _older_lidar(p, a, tmp_path, lambda raw: raw.update(no_return={"clear_m": 2.75, "ring_margin_m": 0.05}))
    code, out = run(a, capsys)
    assert code == 0 and out["ok"] is True, out
    assert [(w["what"], w["which"]) for w in out["warnings"] if w["what"] == "config_changed"] == [("config_changed", "lidar")]
    code, out = run(a, capsys)  # the rerun returns it
    assert code == 0 and out["state"] == "committed", out


@pytest.mark.parametrize("change, kept", [
    (lambda raw: raw["mount"].update(yaw_deg=90.0), True),
    (lambda raw: raw["mount"].update(xyz=[0.3, 0.0, 1.05]), True),
    (lambda raw: raw.update(self_mask_deg=[[-10.0, 10.0]]), True),
    (lambda raw: raw.update(no_return={"clear_m": 2.75, "ring_margin_m": 0.05}), False),
])
def test_a_survey_under_another_mount_or_without_its_kept_settings_is_refused(tmp_path, adapter_frames, capsys,
                                                                             change, kept):
    a, p = _setup(tmp_path, adapter_frames)
    _older_lidar(p, a, tmp_path, change, kept=kept)
    code, out = run(a, capsys)
    assert code == 6 and out["ok"] is False and "another lidar file" in out["reason"], out
    assert not p["registry"].exists()


def test_a_kept_copy_that_is_not_the_surveys_is_not_read(tmp_path, adapter_frames, capsys):
    a, p = _setup(tmp_path, adapter_frames)
    _older_lidar(p, a, tmp_path, lambda raw: raw.update(no_return={"clear_m": 2.75, "ring_margin_m": 0.05}))
    copy = p["survey"] / "b1/inputs/config/real/lidar.yaml"
    copy.write_bytes(copy.read_bytes() + b"\n# edited\n")
    code, out = run(a, capsys)
    assert code == 6 and "another lidar file" in out["reason"], out


def test_the_settings_are_held_against_the_calibration_writer_through_the_commit(tmp_path, adapter_frames, capsys,
                                                                                 monkeypatch):
    """Codex code round 2 P1: patch_config's lock (``<file>.lock``) cannot be taken while the commit writes."""
    import fcntl

    a, p = _setup(tmp_path, adapter_frames)
    lidar = tmp_path / "lidar_copy.yaml"
    lidar.write_bytes(Path(p["lidar"]).read_bytes())
    a[a.index("--lidar") + 1] = str(lidar)
    real, seen = rsr._commit, []

    def commit(*args, **kw):
        with open(f"{lidar}.lock", "a+") as f:  # noqa: PTH123
            try:
                fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)
                seen.append("taken")
            except BlockingIOError:
                seen.append("held")
        return real(*args, **kw)
    monkeypatch.setattr(rsr, "_commit", commit)
    code, out = run(a, capsys)
    assert code == 0 and seen == ["held"], (out, seen)


def test_a_broken_settings_file_at_the_last_check_counts_as_moved(tmp_path):
    import argparse

    vehicle = tmp_path / "vehicle.yaml"
    vehicle.write_text("chassis_model: [unclosed\n")
    s10a = Path(rsr.__file__).resolve().parents[1] / "config/real/s10a.yaml"  # a valid S10-A: the vehicle is read
    a = argparse.Namespace(lidar=LIDAR_TEST, vehicle=vehicle)
    with pytest.raises(yaml.YAMLError):  # the branch under test: the vehicle file is parsed and refused
        rsr.reg._s10a_start(s10a, vehicle)
    assert rsr._settings_moved(a, {"config_sha256": {}}, s10a) is True


def test_a_rerun_refuses_when_the_settings_moved_after_its_prepare_run(tmp_path, adapter_frames, capsys, monkeypatch):
    """Codex code round 2 P2: the rerun of a finished registration reads the settings again in the lock."""
    a, p = _setup(tmp_path, adapter_frames)
    lidar = tmp_path / "lidar_copy.yaml"
    lidar.write_bytes(Path(p["lidar"]).read_bytes())
    a[a.index("--lidar") + 1] = str(lidar)
    code, _first = run(a, capsys)
    assert code == 0
    real = rsr.prepare_run

    def prepare_then_edit(*args, **kw):
        prep = real(*args, **kw)
        lidar.write_bytes(lidar.read_bytes() + b"\n# edited during the rerun\n")
        return prep
    monkeypatch.setattr(rsr, "prepare_run", prepare_then_edit)
    code, out = run(a, capsys)
    assert code == 6 and out["reason"] == "settings_changed_while_registering" and out["fix"] == "reregister", out
    assert out["state"] == "committed"


def test_an_older_reports_registration_reruns_and_restores_as_it_was(tmp_path, adapter_frames, capsys):
    """Independent review P2-12: a judgement-1 report (no ``judgement``), its row and journal without ``warnings``
    stay usable byte for byte -- the rerun returns it and a restore registers it again."""
    a, p = _setup(tmp_path, adapter_frames)

    def older(b):
        for key in ("judgement", "reasons", "fit"):
            b.pop(key)
        b.update(l4={"verdict": "pass", "map_id": p["map_id"]}, erase={"verdict": "pass", "map_id": p["map_id"]},
                 site_check={"points": 3, "position_max_m": 0.05, "yaw_max_rad": 0.02,
                             "limits": {"position_m": 0.10, "yaw_rad": 0.05}, "map_id": p["map_id"]})
    _edit_report(p, older)
    code, first = run(a, capsys)
    assert code == 0 and first["warnings"] == [], first
    # the row and journal as an older tool wrote them: no warnings field
    book = yaml.safe_load(p["registry"].read_text())
    for row in book["bundles"]:
        row.pop("warnings", None)
    p["registry"].write_text(yaml.safe_dump(book, sort_keys=False))
    j = jread(first["journal"])
    j.pop("warnings", None)
    Path(first["journal"]).write_text(json.dumps(j, indent=1))
    code, again = run(a, capsys)
    assert code == 0 and again["journal"] == first["journal"], again
    p["build"](2)
    assert run(argv(p, 2), capsys)[0] == 0
    code, back = run(restore_argv(p, first["journal"]), capsys)
    assert code == 0 and back["map_id"] == p["map_id"] and back["warnings"] == [], back


def test_a_refused_candidate_leaves_the_registry_and_the_pointer(tmp_path, adapter_frames, capsys, monkeypatch):
    a, p = _setup(tmp_path, adapter_frames)

    def refuse(paths, **kw):
        raise AssemblyRefused(["check_plan:no_path"])

    monkeypatch.setattr(rsr, "prepare_run", refuse)
    code, out = run(a, capsys)
    assert code == 6 and "check_plan:no_path" in out["reason"] and out["state"] == "refused"
    assert jread(journal(p, 1, 1))["state"] == "refused"
    assert not p["registry"].exists() and not (p["root"] / sp.POINTER).exists()


def test_a_registry_that_keeps_changing_is_contended(tmp_path, adapter_frames, capsys, monkeypatch):
    a, p = _setup(tmp_path, adapter_frames)
    real = rsr.prepare_run
    n = {"i": 0}

    def busy(paths, **kw):
        n["i"] += 1
        p["registry"].write_bytes(rsr.reg.dump({"operating": True, "bundles": [], "noise": n["i"]}))
        return real(paths, **kw)

    monkeypatch.setattr(rsr, "prepare_run", busy)
    code, out = run(a, capsys)
    assert code == 6 and out["reason"] == "registry_contended" and n["i"] == 3


def test_two_registrations_never_take_the_same_j(tmp_path, adapter_frames, capsys):
    a, p = _setup(tmp_path, adapter_frames)
    journal(p, 1, 1).write_text("")  # another registration reserved r1 (O_CREAT|O_EXCL) and has not written it yet
    assert rsr.reserve(p["survey"], 1)[0] == 2 and rsr.reserve(p["survey"], 1)[0] == 3
    code, out = run(a, capsys)
    assert code == 0 and out["journal"] == str(journal(p, 1, 4))
    assert journal(p, 1, 1).read_text() == ""  # the other one's file is left alone


# --- stops, exit 7 and recovery ------------------------------------------------------------------------------------
STAGES = ["committing", "pending", "registry", "pointer", "committed", "unlink"]


def _crash_after(monkeypatch, p, stage):
    real_write, real_unlink = rsr.reg.durable_write, rsr._unlink  # noqa: SLF001

    def write(path, data):
        real_write(path, data)
        path = Path(path)
        hit = {"committing": path.name.startswith("register_") and b'"committing"' in data,
               "committed": path.name.startswith("register_") and b'"committed"' in data,
               "pending": path.name == sp.PENDING, "registry": path.name == sp.REGISTRY,
               "pointer": path.name == sp.POINTER}
        if hit.get(stage):
            raise Crash(stage)

    def unlink(path):
        real_unlink(path)
        if stage == "unlink" and Path(path).name == sp.PENDING:  # not the candidate copy's removal
            raise Crash(stage)

    monkeypatch.setattr(rsr.reg, "durable_write", write)
    monkeypatch.setattr(rsr, "_unlink", unlink)


@pytest.mark.parametrize("stage", STAGES)
def test_a_stop_after_any_write_is_recovered_by_the_next_run(tmp_path, adapter_frames, capsys, monkeypatch, stage):
    a, p = _setup(tmp_path, adapter_frames)
    with monkeypatch.context() as m:
        _crash_after(m, p, stage)
        with pytest.raises(Crash):
            rsr.main(a)
    capsys.readouterr()
    code, out = run(a, capsys)
    assert code == 0 and out["ok"] is True, out
    replaced = stage in ("registry", "pointer", "committed", "unlink")
    # replaced: the stopped registration is the one in force (recovered, then returned by the rerun rule); else a
    # new registration in the next j, the stopped one aborted (pending seen) or left as an attempt that never started
    assert out["journal"] == str(journal(p, 1, 1 if replaced else 2))
    want = {"committing": [], "pending": [{"journal": str(journal(p, 1, 1)), "result": "aborted"}]}.get(
        stage, [{"journal": str(journal(p, 1, 1)), "result": "committed"}] if stage != "unlink" else None)
    if want is not None:
        assert out["recovered"] == want
    assert jread(out["journal"])["state"] == "committed" and not (p["root"] / sp.PENDING).exists()
    assert live_row(p)["registration_id"] == out["registration_id"] == sp.read_pointer(p["root"])["registration_id"]
    assert stale(prepared(p)) == []


def test_exit_7_when_the_pointer_fails_and_the_rerun_finishes_it(tmp_path, adapter_frames, capsys, monkeypatch):
    a, p = _setup(tmp_path, adapter_frames)
    real_write = rsr.reg.durable_write

    def write(path, data):
        if Path(path).name == sp.POINTER:
            raise OSError("disk")
        real_write(path, data)

    with monkeypatch.context() as m:
        m.setattr(rsr.reg, "durable_write", write)
        code, out = run(a, capsys)
    assert code == 7 and out["state"] == "committing" and (p["root"] / sp.PENDING).exists()
    code, out = run(a, capsys)
    assert code == 0 and out["journal"] == str(journal(p, 1, 1))
    assert out["recovered"] == [{"journal": str(journal(p, 1, 1)), "result": "committed"}]


def test_a_registry_renamed_but_not_synced_is_replaced(tmp_path, adapter_frames, capsys, monkeypatch):
    """Codex C3b round 1 P2: ReplacedNotSynced on the registry is exit 7 with the marker kept, never an abort."""
    a, p = _setup(tmp_path, adapter_frames)
    real_write = rsr.reg.durable_write

    def write(path, data):
        real_write(path, data)
        if Path(path).name == sp.REGISTRY:
            raise rsr.reg.ReplacedNotSynced("folder fsync")

    with monkeypatch.context() as m:
        m.setattr(rsr.reg, "durable_write", write)
        code, out = run(a, capsys)
    assert code == 7 and (p["root"] / sp.PENDING).exists()
    code, out = run(a, capsys)
    assert code == 0 and out["journal"] == str(journal(p, 1, 1))


def test_a_registry_write_that_failed_before_the_rename_aborts(tmp_path, adapter_frames, capsys, monkeypatch):
    a, p = _setup(tmp_path, adapter_frames)
    real_write = rsr.reg.durable_write

    def write(path, data):
        if Path(path).name == sp.REGISTRY:
            raise OSError("no space")
        real_write(path, data)

    with monkeypatch.context() as m:
        m.setattr(rsr.reg, "durable_write", write)
        code, out = run(a, capsys)
    assert code == 3 and out["state"] == "aborted" and jread(journal(p, 1, 1))["state"] == "aborted"
    assert not (p["root"] / sp.PENDING).exists() and not p["registry"].exists()
    code, out = run(a, capsys)
    assert code == 0 and out["journal"] == str(journal(p, 1, 2))


def test_a_marker_that_cannot_be_removed_is_exit_7(tmp_path, adapter_frames, capsys, monkeypatch):
    a, p = _setup(tmp_path, adapter_frames)

    def unlink(path):
        raise OSError("busy")

    with monkeypatch.context() as m:
        m.setattr(rsr, "_unlink", unlink)
        code, out = run(a, capsys)
    assert code == 7 and (p["root"] / sp.PENDING).exists()
    code, out = run(a, capsys)
    assert code == 0 and out["journal"] == str(journal(p, 1, 1)) and not (p["root"] / sp.PENDING).exists()


def test_a_marker_removed_but_the_root_not_synced_is_exit_7_and_reruns_clean(tmp_path, adapter_frames, capsys,
                                                                            monkeypatch):
    """Codex C3b round 2 P3: the unlink succeeded, the root's fsync failed -- the marker is already gone."""
    a, p = _setup(tmp_path, adapter_frames)
    real_sync, real_unlink = rsr.reg.sync_dir, rsr._unlink  # noqa: SLF001
    state = {"unlinked": False}

    def unlink(path):
        real_unlink(path)
        state["unlinked"] |= Path(path).name == sp.PENDING  # the marker (the candidate copy goes the same way)

    def sync(path):
        if state["unlinked"] and Path(path) == p["root"].resolve():
            raise OSError("root fsync")
        real_sync(path)

    with monkeypatch.context() as m:
        m.setattr(rsr, "_unlink", unlink)
        m.setattr(rsr.reg, "sync_dir", sync)
        code, out = run(a, capsys)
    assert code == 7 and not (p["root"] / sp.PENDING).exists()
    code, out = run(a, capsys)
    assert code == 0 and out["journal"] == str(journal(p, 1, 1)) and out["recovered"] == []


def test_recovery_syncs_the_journals_folder_before_it_removes_the_marker(tmp_path, adapter_frames, capsys,
                                                                       monkeypatch):
    """Codex C3b round 2 P2: a committed journal seen by recovery is only trusted once its folder is synced; a
    failure keeps the marker (exit 3, the journal named) and the next run finishes."""
    a, p = _setup(tmp_path, adapter_frames)
    with monkeypatch.context() as m:
        _crash_after(m, p, "committed")
        with pytest.raises(Crash):
            rsr.main(a)
    capsys.readouterr()
    real_sync = rsr.reg.sync_dir

    def sync(path):
        if Path(path) == p["survey"].resolve():
            raise OSError("survey fsync")
        real_sync(path)

    with monkeypatch.context() as m:
        m.setattr(rsr.reg, "sync_dir", sync)
        code, out = run(a, capsys)
    assert code == 3 and out["reason"].startswith("recovery_io:") and str(journal(p, 1, 1)) in out["reason"]
    assert (p["root"] / sp.PENDING).exists()
    code, out = run(a, capsys)
    assert code == 0 and out["journal"] == str(journal(p, 1, 1))


# --- restore ------------------------------------------------------------------------------------------------------
def test_restore_a_then_b_then_a_on_one_site(tmp_path, adapter_frames, capsys):
    a1, p = _setup(tmp_path, adapter_frames)
    _, r1 = run(a1, capsys)
    map2 = p["build"](2)
    _, r2 = run(argv(p, 2), capsys)
    assert live_row(p)["map_id"] == map2 != p["map_id"]
    code, back = run(restore_argv(p, r1["journal"]), capsys)
    assert code == 0 and back["map_id"] == p["map_id"] and back["journal"] == str(journal(p, 1, 2))
    j = jread(back["journal"])
    assert j["restores"] == r1["journal"] and j["state"] == "committed"
    assert Path(back["s10a"]).read_bytes() == Path(r1["s10a"]).read_bytes()  # the old S10-A bytes, in a new j
    assert live_row(p)["registration_id"] == back["registration_id"] not in (r1["registration_id"],
                                                                             r2["registration_id"])
    assert stale(prepared(p)) == []
    code, again = run(restore_argv(p, r1["journal"]), capsys)  # a rerun of the same restore returns it
    assert code == 0 and again["journal"] == back["journal"]


def test_restore_moves_the_pointer_back_after_another_site(tmp_path, adapter_frames, capsys):
    a, pa = _setup(tmp_path, adapter_frames)
    b, pb = _setup(tmp_path, adapter_frames, site="hall-b", survey_name="hallb_s1", root=pa["root"])
    _, ra = run(a, capsys)
    code, back = run(restore_argv(pa, ra["journal"]), capsys)  # restoring the current one is a new registration
    assert code == 0
    _, rb = run(b, capsys)
    assert sp.read_pointer(pa["root"])["registration_id"] == rb["registration_id"]
    code, again = run(restore_argv(pa, ra["journal"]), capsys)
    assert code == 0 and again["journal"] != back["journal"]  # the pointer had moved: a new activation
    assert sp.read_pointer(pa["root"])["journal"] == again["journal"]


def test_a_restore_needs_a_committed_journal_whose_files_are_unchanged(tmp_path, adapter_frames, capsys, monkeypatch):
    a, p = _setup(tmp_path, adapter_frames)

    def refuse(paths, **kw):
        raise AssemblyRefused(["check_plan:no_path"])

    with monkeypatch.context() as m:
        m.setattr(rsr, "prepare_run", refuse)
        _, refused = run(a, capsys)
    code, out = run(restore_argv(p, refused["journal"]), capsys)
    assert code == 2 and out["reason"].startswith("restore_not_committed")
    _, ok = run(a, capsys)
    s10a = Path(ok["s10a"])
    s10a.write_text(s10a.read_text() + "# edited\n")
    code, out = run(restore_argv(p, ok["journal"]), capsys)
    assert code == 2 and out["reason"].startswith("restore_changed:s10a")


# --- the current site pointer ---------------------------------------------------------------------------------------
def test_the_pointer_goes_stale_when_another_site_registers(tmp_path, adapter_frames, capsys):
    a, pa = _setup(tmp_path, adapter_frames)
    b, _ = _setup(tmp_path, adapter_frames, site="hall-b", survey_name="hallb_s1", root=pa["root"])
    run(a, capsys)
    prep = prepared(pa)
    run(b, capsys)
    assert "current_site_stale:registration_id" in stale(prep)


def test_the_pointer_goes_stale_while_a_same_key_registration_is_unfinished(tmp_path, adapter_frames, capsys,
                                                                           monkeypatch):
    """Codex C3b round 4 P2: the same key's row replaced and the pointer not yet written (exit 7)."""
    a, p = _setup(tmp_path, adapter_frames)
    run(a, capsys)
    prep = prepared(p)
    p["build"](2)
    real_write = rsr.reg.durable_write

    def write(path, data):
        if Path(path).name == sp.POINTER:
            raise OSError("disk")
        real_write(path, data)

    with monkeypatch.context() as m:
        m.setattr(rsr.reg, "durable_write", write)
        code, _ = run(argv(p, 2), capsys)
    assert code == 7
    assert stale(prep) == ["current_site_stale:pending"]
    (p["root"] / sp.PENDING).unlink()  # a marker lost by hand: the live row still tells
    assert "current_site_stale:registration_id" in stale(prep)


def test_the_pointer_must_name_the_runs_own_paths(tmp_path, adapter_frames, capsys):
    a, p = _setup(tmp_path, adapter_frames)
    run(a, capsys)
    prep = prepared(p)
    other = tmp_path / "copy.yaml"
    other.write_bytes(Path(prep.paths.s10a).read_bytes())
    prep.paths.s10a = other
    assert stale(prep) == ["current_site_stale:paths:s10a"]


def test_a_pointer_check_without_any_registration_refuses(tmp_path):
    paths = rr.RunPaths(s10a=tmp_path / "s.yaml", hil=False, site_record=tmp_path / "r.yaml",
                        registry=tmp_path / sp.REGISTRY, bundle_root=tmp_path)
    assert sp.current_site_refusal(paths, row={}, s10a_sha256="a" * 64, site_record_sha256="b" * 64) == [
        "current_site_stale:lock_missing"]
    (tmp_path / (sp.REGISTRY + ".lock")).write_text("")
    assert sp.current_site_refusal(paths, row={}, s10a_sha256="a" * 64, site_record_sha256="b" * 64) == [
        "current_site_stale:pointer_unreadable"]


def test_the_operating_registry_takes_no_add_site(tmp_path, adapter_frames, capsys):
    """Plan 2.7-2: after a registration the registry says operating: true and add-site refuses it."""
    a, p = _setup(tmp_path, adapter_frames)
    run(a, capsys)
    before = p["registry"].read_bytes()
    with pytest.raises(ValueError, match="operating_registry"):
        rsr.reg.main(["mark", str(p["registry"]), "--name", "hall_s1b1", "--relocalizable", "no"])
    assert p["registry"].read_bytes() == before
    assert os.path.exists(str(p["registry"]) + ".lock")


@pytest.mark.parametrize("stage", STAGES)
def test_a_stopped_restore_is_recovered_by_the_next_run(tmp_path, adapter_frames, capsys, monkeypatch, stage):
    """Plan 2.7-2 tests: the same stops in a restore (Codex C3b code round 1 P2)."""
    a, p = _setup(tmp_path, adapter_frames)
    _, r1 = run(a, capsys)
    p["build"](2)
    run(argv(p, 2), capsys)
    back = restore_argv(p, r1["journal"])
    with monkeypatch.context() as m:
        _crash_after(m, p, stage)
        with pytest.raises(Crash):
            rsr.main(back)
    capsys.readouterr()
    code, out = run(back, capsys)
    assert code == 0 and out["map_id"] == p["map_id"], out
    replaced = stage in ("registry", "pointer", "committed", "unlink")
    assert out["journal"] == str(journal(p, 1, 2 if replaced else 3))
    assert jread(out["journal"])["restores"] == r1["journal"] and not (p["root"] / sp.PENDING).exists()
    assert live_row(p)["registration_id"] == out["registration_id"] == sp.read_pointer(p["root"])["registration_id"]
    assert stale(prepared(p)) == []


def test_recovery_never_writes_a_journal_of_another_root(tmp_path, adapter_frames, capsys, monkeypatch):
    """Codex C3b code round 1 P2: a marker naming a journal outside this root (a copied root) is left for a person."""
    import shutil

    a, p = _setup(tmp_path, adapter_frames)
    with monkeypatch.context() as m:
        _crash_after(m, p, "registry")
        with pytest.raises(Crash):
            rsr.main(a)
    capsys.readouterr()
    copy = tmp_path.resolve() / "copied" / "bundles"
    shutil.copytree(p["root"], copy, symlinks=True)
    before = journal(p, 1, 1).read_bytes()
    a2 = list(a)
    a2[0] = str(copy / "hall_s1")
    a2[a2.index("--registry") + 1] = str(copy / sp.REGISTRY)
    code, out = run(a2, capsys)
    assert code == 3 and out["reason"].startswith("recovery_io:foreign:")
    assert journal(p, 1, 1).read_bytes() == before and not (copy / sp.POINTER).exists()


def test_the_rerun_returns_only_what_a_start_would_take(tmp_path, adapter_frames, capsys):
    """Codex C3b code round 1 P2: a pointer that names the journal but another S10-A path is no prior result."""
    a, p = _setup(tmp_path, adapter_frames)
    run(a, capsys)
    ptr = sp.read_pointer(p["root"])
    other = p["survey"] / "elsewhere.yaml"
    other.write_bytes(Path(ptr["s10a"]).read_bytes())
    fields = {k: ptr[k] for k in sp.POINTER_FIELDS}
    fields["s10a"] = str(other)
    (p["root"] / sp.POINTER).write_bytes(sp.pointer_bytes(**fields))
    code, out = run(a, capsys)
    assert code == 0 and out["journal"] == str(journal(p, 1, 2))
    assert stale(prepared(p)) == []


@pytest.mark.parametrize("bad", [["--build", "nope"], ["--frobnicate"]])
def test_bad_arguments_still_end_with_the_result_line(capsys, bad):
    code = rsr.main(["x", *bad, "--site-layout", "l", "--registry", "r", "--vehicle", "v", "--lidar", "l"])
    out = json.loads(capsys.readouterr().out.strip().splitlines()[-1])
    assert code == 2 and out["ok"] is False and out["reason"].startswith("arguments:")


def test_a_symlinked_settings_file_is_held_by_its_link_and_its_target_name(tmp_path):
    """Codex code round 4 P1: the register tool given a link, the calibration tool given its target (or the other way
    round), both writers wait."""
    import argparse
    import fcntl

    target, middle = tmp_path / "profile" / "lidar.yaml", tmp_path / "lidar.yaml"
    link, vehicle = tmp_path / "active_lidar.yaml", tmp_path / "vehicle.yaml"
    target.parent.mkdir()
    target.write_text("a: 1\n")
    vehicle.write_text("b: 1\n")
    middle.symlink_to(Path("profile") / "lidar.yaml")  # relative, as a link in the repository would be
    link.symlink_to(middle)  # two links: round 5 P1, a writer given the middle one replaces it
    with rsr._settings_held(argparse.Namespace(lidar=link, vehicle=vehicle)):
        for name in (target, middle, link, vehicle):
            with open(f"{name}.lock", "a+") as f, pytest.raises(BlockingIOError):  # noqa: PTH123
                fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)



def test_a_relative_link_under_a_linked_directory_is_held_where_the_kernel_resolves_it(tmp_path):
    """Codex code round 6 P1: ``run -> deploy/real/profiles`` and ``active.yaml -> ../lidar.yaml``: the middle entry is
    ``deploy/real/lidar.yaml`` (itself a link), not ``run/../lidar.yaml`` folded by hand."""
    real = tmp_path / "deploy" / "real"
    (real / "profiles").mkdir(parents=True)
    (real / "store").mkdir()
    (real / "store" / "lidar.yaml").write_text("a: 1\n")
    (real / "lidar.yaml").symlink_to(Path("store") / "lidar.yaml")
    (real / "profiles" / "active.yaml").symlink_to(Path("..") / "lidar.yaml")
    (tmp_path / "run").symlink_to(real / "profiles")
    names = rsr._link_chain(tmp_path / "run" / "active.yaml")
    assert str(real / "lidar.yaml") in names and str(real / "store" / "lidar.yaml") in names
    assert str(real / "profiles" / "active.yaml") in names and str(tmp_path / "lidar.yaml") not in names


def test_a_busy_registry_lock_is_waited_on_only_to_the_given_bound_or_signal(tmp_path):
    """2026-12-08 slam launch hook (Codex impl round 1 P2-1): the operating run's check takes the registry's lock
    without blocking past its start deadline or a signal -- a registration holding it is ``registry_busy``."""
    import fcntl
    import threading
    import time

    paths = rr.RunPaths(s10a=tmp_path / "s.yaml", hil=False, site_record=tmp_path / "r.yaml",
                        registry=tmp_path / sp.REGISTRY, bundle_root=tmp_path)
    lock_path = tmp_path / (sp.REGISTRY + ".lock")
    lock_path.write_text("")
    kw = dict(row={}, s10a_sha256="a" * 64, site_record_sha256="b" * 64)
    with open(lock_path, "rb") as held:
        fcntl.flock(held.fileno(), fcntl.LOCK_EX)
        t0 = time.monotonic()
        assert sp.current_site_refusal(paths, **kw, wait_s=0.2) == ["current_site_stale:registry_busy"]
        assert 0.15 <= time.monotonic() - t0 < 2.0
        stop = threading.Event()
        threading.Timer(0.1, stop.set).start()
        t0 = time.monotonic()
        assert sp.current_site_refusal(paths, **kw, wait_s=30.0, stop=stop) == ["current_site_stale:stopped"]
        assert time.monotonic() - t0 < 2.0
    # released: the check goes on to the pointer as before
    assert sp.current_site_refusal(paths, **kw, wait_s=0.2) == ["current_site_stale:pointer_unreadable"]
