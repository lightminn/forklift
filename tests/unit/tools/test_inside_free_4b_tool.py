"""tools/hwday/inside_free_4b.py (transport plan PR-c C-hw row 4b): ``shot`` turns one observation record into an
endpoint record, ``approve`` turns a state's two endpoint records into the layer file's mapping. The record must name
the lidar.yaml it judged its scans with (header ``lidar.sha256``) and that must be the file given; a synthetic
(bench-marked) record approves nothing."""

import hashlib
import importlib.util
import json
import os
import sys
from pathlib import Path

import pytest
import yaml

from forklift_core.live.real_layer import inside_free_gate_from
from forklift_core.sensors import scan_feed as sf

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "tests" / "unit" / "sensors"))
sys.path.insert(0, str(REPO / "tests" / "unit" / "live"))
from test_inside_free_shot import CPM, EVIDENCE, rec_at  # noqa: E402
from test_scan_feed import MS, frame  # noqa: E402

spec = importlib.util.spec_from_file_location("inside_free_4b", REPO / "tools" / "hwday" / "inside_free_4b.py")
tool = importlib.util.module_from_spec(spec)
spec.loader.exec_module(tool)

LIDAR = REPO / "config" / "real" / "lidar.yaml"
LIDAR_SHA = hashlib.sha256(LIDAR.read_bytes()).hexdigest()


def record(tmp_path, *, header=None, rows=()):
    p = tmp_path / "obs.jsonl"
    head = {"t": "header", "tool": "real_observe.py", "synthetic": False,
            "lidar": {"path": str(LIDAR), "sha256": LIDAR_SHA}}
    head.update(header or {})
    p.write_text("\n".join(json.dumps(r) for r in (head, *rows)) + "\n", encoding="utf-8")
    return p


def run_shot(tmp_path, rec, capsys):
    out = tmp_path / "shot.json"
    code = tool.main(["shot", "--record", str(rec), "--state", "unloaded", "--end", "low", "--out", str(out)])
    return code, json.loads(capsys.readouterr().out), out


def test_a_record_without_the_lidar_hash_is_refused(tmp_path, capsys):
    rec = record(tmp_path, header={"lidar": {"path": str(LIDAR)}})
    code, printed, out = run_shot(tmp_path, rec, capsys)
    assert code == 2 and printed["refused"] == "record_without_lidar_sha256" and not out.exists()


def test_a_lidar_file_changed_since_the_record_is_refused(tmp_path, capsys):
    rec = record(tmp_path, header={"lidar": {"path": str(LIDAR), "sha256": "0" * 64}})
    code, printed, out = run_shot(tmp_path, rec, capsys)
    assert code == 2 and printed["refused"] == "lidar_file_differs_from_record" and not out.exists()


def test_a_synthetic_record_is_refused(tmp_path, capsys):
    code, printed, _ = run_shot(tmp_path, record(tmp_path, header={"synthetic": "bench"}), capsys)
    assert code == 2 and printed["refused"] == "synthetic_record"


def test_the_shot_is_written_and_says_why_it_approves_nothing(tmp_path, capsys):
    # the shipped vehicle file has no measured turns_per_m yet: the shot is kept, with its reason
    code, printed, out = run_shot(tmp_path, record(tmp_path), capsys)
    rec = json.loads(out.read_text())
    assert code == 2 and rec["usable"] is False and rec["reason"] == printed["reason"]
    assert rec["observe_record"]["sha256"] == hashlib.sha256((tmp_path / "obs.jsonl").read_bytes()).hexdigest()
    assert rec["lidar_sha256"] == LIDAR_SHA


def test_raw_source_frames_carry_their_refusal_from_the_operating_conversion():
    cfg, sha = tool.lidar_config(LIDAR, REPO / "config" / "real" / "vehicle.yaml",
                                 REPO / "config" / "real" / "obstacle_layer_real.yaml")
    assert sha == LIDAR_SHA  # the hash of the very bytes parsed
    rows = [{"t": "scan", "host_recv_ns": 10_000 * MS + k * 100 * MS,
             "frame": __import__("base64").b64encode(frame(k)).decode("ascii")} for k in range(sf.ESTABLISH_COUNT + 2)]
    scans = tool.shot_scans(rows, cfg)
    assert len(scans) == len(rows) and all(s.scan is None and s.why for s in scans)
    assert len({s.frame_sha256 for s in scans}) == len(rows)


def test_state_rows_become_lift_samples_on_the_host_clock():
    row = {"t": "state", "host_ns": 12_345_000_000, "delay_bound_s": 0.004, "boot_id": 5, "vehicle_calibration": 77,
           "lift_count": 10240, "lift_origin_count": 3, "lift_epoch": 1, "lift_status": 1, "lift_count_age_us": 500,
           "mcu_time_us": 999, "state_slot": 42}
    (s,) = tool.lift_samples([row, {"t": "scan"}])
    assert (s.rx_s, s.delay_s, s.count, s.origin, s.slot, s.mcu_time_us) == (12.345, 0.004, 10240, 3, 42, 999)


def _write(p, rec):
    p.write_text(json.dumps(rec), encoding="utf-8")
    return p


def shots(tmp_path, monkeypatch, capsys, state="unloaded", counts=(0.090, 0.110)):
    """Two real ``shot`` runs over observation records whose STATEs read ``counts`` (metres); the scan conversion and
    the vehicle file's scale stood in (the shipped file has no measured turns_per_m yet)."""
    from test_inside_free_shot import good, states

    monkeypatch.setattr(tool, "shot_scans", lambda rows, cfg: [good()])
    monkeypatch.setattr(tool, "_vehicle", lambda path: (CPM, 77))
    out = []
    for end, h in zip(("low", "high"), counts, strict=True):
        rows = [{"t": "state", "host_ns": int(round(s.rx_s * 1e9)), "delay_bound_s": s.delay_s, "boot_id": s.boot_id,
                 "vehicle_calibration": s.vehicle_calibration, "lift_count": int(h * CPM), "lift_origin_count": 0,
                 "lift_epoch": s.epoch, "lift_status": s.status, "lift_count_age_us": s.age_us,
                 "mcu_time_us": s.mcu_time_us, "state_slot": s.slot} for s in states(9.8, 10.4)]
        folder = tmp_path / end
        folder.mkdir(parents=True)
        # a whole observe record on a verified MCU clock rate, sealed by its .ok (plan 2026-12-10 D5b)
        rec, _, _ = _sealed(folder, [{"t": "rate", "verdict": "verified", "host_ns": 0, "boot_id": rows[0]["boot_id"]},
                                     *rows,
                                     {"t": "end", "complete": True, "rate": {"verdict": "verified"}}])
        dest = folder / f"{state}_{end}.json"
        assert tool.main(["shot", "--record", str(rec), "--state", state, "--end", end, "--out", str(dest)]) == 0
        capsys.readouterr()
        out.append(dest)
    return out


def layer_copy(tmp_path):
    layer = tmp_path / "layer.yaml"
    layer.write_text((REPO / "config" / "real" / "obstacle_layer_real.yaml").read_text(encoding="utf-8"))
    return layer


def seen(record) -> str:
    """The picture an endpoint record names -- the file the operator looked at (an older tool's record names none)."""
    return (json.loads(Path(record).read_text()).get("picture") or {}).get("path", str(Path(record).with_suffix(".png")))


def approve_argv(lo, hi, layer, state="unloaded", *extra):
    # "--seen-clean" alone stands for the operator having looked at the two pictures these records name (round 6 P1)
    extra = [x for e in extra for x in (["--seen-clean", seen(lo), seen(hi)] if e == "--seen-clean" else [e])]
    return ["approve", "--state", state, "--travel-height-m", "0.100", "--low", str(lo), "--high", str(hi),
            "--lift-speed-bound-mps", "0.03", "--reading-error-m", "0.002", "--layer-config", str(layer), *extra]


def test_approve_writes_the_state_into_a_layer_file_the_operating_reader_takes(tmp_path, monkeypatch, capsys):
    lo, hi = shots(tmp_path, monkeypatch, capsys)
    layer = layer_copy(tmp_path)
    assert tool.main(approve_argv(lo, hi, layer)) == 2  # not seen clean: nothing written
    assert json.loads(capsys.readouterr().out)["refused"] == "not_seen_clean"
    assert yaml.safe_load(layer.read_text())["grid"]["inside_free_observed"] == "clean_scan"
    assert tool.main(approve_argv(lo, hi, layer, "unloaded", "--seen-clean")) == 0
    printed = json.loads(capsys.readouterr().out)
    m = yaml.safe_load(layer.read_text())["grid"]["inside_free_observed"]
    assert printed["approval"]["lift_m"] == m["unloaded"]["lift_m"]
    band = 0.002 + 0.03 * 0.0245  # the shots' own band (round 2 P1-4)
    assert m["unloaded"]["lift_m"] == [pytest.approx(0.090 + band, abs=2e-5), pytest.approx(0.110 - band, abs=2e-5)]
    assert m["reading_error_m"] == 0.002 and m["lift_speed_bound_mps"] == 0.03
    gate = inside_free_gate_from({"grid": {"inside_free_observed": m}}, counts_per_m=CPM, lidar_sha256=LIDAR_SHA)
    assert set(gate.approvals) == {"unloaded"} and m["unloaded"]["binding"]["lidar_sha256"] == LIDAR_SHA


# --- Codex PR-c2 impl round 1 -----------------------------------------------------------------------------------------
def test_a_synthetic_frame_refuses_the_shot(tmp_path, capsys):
    import base64

    rows = [{"t": "scan", "host_recv_ns": 10_000 * MS + k * 100 * MS,
             "frame": base64.b64encode(frame(k, synthetic=True)).decode("ascii")} for k in range(3)]
    code, printed, out = run_shot(tmp_path, record(tmp_path, rows=rows), capsys)
    assert code == 2 and printed["refused"] == "scan_synthetic" and not out.exists()


def test_the_board_calibration_is_the_given_vehicle_files():
    from forklift_core.plant.real_vehicle import load_real_vehicle

    cpm, board = tool._vehicle(REPO / "config" / "real" / "vehicle.yaml")  # noqa: SLF001
    assert board == int(load_real_vehicle(REPO / "config" / "real" / "vehicle.yaml").calibration_id[:8], 16)


def test_approve_never_writes_a_layer_file_it_cannot_read_back(tmp_path, monkeypatch, capsys):
    lo, hi = shots(tmp_path, monkeypatch, capsys)
    layer = layer_copy(tmp_path)
    text = layer.read_text().replace("  inside_free_observed: clean_scan",
                                     "  inside_free_observed:\n    reading_error_m: 0.002")
    layer.write_text(text)
    code = tool.main(approve_argv(lo, hi, layer, "unloaded", "--seen-clean"))
    assert code == 2 and json.loads(capsys.readouterr().out)["refused"] == "layer_file_not_written"
    assert layer.read_text() == text


def test_capture_runs_the_observation_then_the_shot_on_its_record(tmp_path, monkeypatch, capsys):
    calls = []

    def fake_run(cmd, check):
        calls.append(cmd)
        out = Path(cmd[cmd.index("--out") + 1])
        out.write_text(json.dumps({"t": "header", "synthetic": False,
                                   "lidar": {"path": str(LIDAR), "sha256": LIDAR_SHA}}) + "\n")
        return type("Done", (), {"returncode": 0})()

    monkeypatch.setattr(tool.subprocess, "run", fake_run)
    code = tool.main(["capture", "--device", "/dev/forklift-mcu", "--scan-socket", "/tmp/s.sock", "--state", "loaded",
                      "--end", "high", "--dir", str(tmp_path / "4b")])
    (cmd,) = calls
    assert cmd[1].endswith("tools/real_observe.py") and "--scan-socket" in cmd and "--bench" not in cmd
    assert cmd[cmd.index("--out") + 1].endswith("4b/loaded_high.jsonl")
    rec = json.loads((tmp_path / "4b" / "loaded_high.json").read_text())
    assert code == 2 and rec["state"] == "loaded" and rec["end"] == "high"  # no scans in the fake record


# --- Codex PR-c2 impl round 2 -----------------------------------------------------------------------------------------
def test_an_endpoint_record_without_its_observation_record_approves_nothing(tmp_path, monkeypatch, capsys):
    # P1-3: an endpoint file of an older tool (here: no observe_record) never stands for evidence the checks of now
    # have not judged
    _, hi = shots(tmp_path, monkeypatch, capsys)
    lo = _write(tmp_path / "old.json", rec_at(int(0.090 * CPM), end="low"))
    layer = layer_copy(tmp_path)
    assert tool.main(approve_argv(lo, hi, layer, "unloaded", "--seen-clean")) == 2
    assert json.loads(capsys.readouterr().out)["refused"] == "observe_record_missing"


def test_an_endpoint_record_the_checks_of_now_would_not_write_approves_nothing(tmp_path, monkeypatch, capsys):
    # Codex's case: heights written with another scale (45 / 55 mm read as 90 / 110 mm) -- approve judges the
    # observation record again and the stored heights are not what it reads
    lo, hi = shots(tmp_path, monkeypatch, capsys)
    for path in (lo, hi):
        rec = json.loads(path.read_text())
        rec["height_m"] = [2 * v for v in rec["height_m"]]
        path.write_text(json.dumps(rec))
    layer = layer_copy(tmp_path)
    assert tool.main(approve_argv(lo, hi, layer, "unloaded", "--seen-clean")) == 2
    printed = json.loads(capsys.readouterr().out)
    assert printed["refused"] == "shot_record_differs" and "height_m" in printed["keys"]


def test_an_observation_record_changed_since_its_shot_approves_nothing(tmp_path, monkeypatch, capsys):
    lo, hi = shots(tmp_path, monkeypatch, capsys)
    obs = Path(json.loads(lo.read_text())["observe_record"]["path"])
    obs.write_text(obs.read_text() + "\n")
    layer = layer_copy(tmp_path)
    assert tool.main(approve_argv(lo, hi, layer, "unloaded", "--seen-clean")) == 2
    assert json.loads(capsys.readouterr().out)["refused"] == "observe_record_changed"


def test_an_approval_waits_for_another_and_keeps_its_state(tmp_path, monkeypatch, capsys):
    # P2: the loaded and unloaded approvals of one layer file never lose each other's update
    import threading
    import time

    lo, hi = shots(tmp_path, monkeypatch, capsys)
    layer = layer_copy(tmp_path)
    codes = []
    with tool.layer_lock(layer):
        th = threading.Thread(target=lambda: codes.append(tool.main(approve_argv(lo, hi, layer, "unloaded",
                                                                                 "--seen-clean"))))
        th.start()
        time.sleep(0.3)
        assert th.is_alive() and not codes  # waiting for the lock
        loaded = {"lift_speed_bound_mps": 0.03, "reading_error_m": 0.002,
                  "loaded": {"lift_m": [0.19, 0.21], "binding": json.loads(lo.read_text())["binding"]}}
        from forklift_core.live.inside_free_shot import write_layer_text

        layer.write_text(write_layer_text(layer.read_text(), loaded))  # the other approval, finished meanwhile
    th.join(10)
    assert codes == [0]
    m = yaml.safe_load(layer.read_text())["grid"]["inside_free_observed"]
    assert set(m) >= {"loaded", "unloaded"}
    assert not [p for p in tmp_path.iterdir() if p.name.endswith(".tmp")]


# --- Codex PR-c2 impl round 3 -----------------------------------------------------------------------------------------
def test_an_approval_never_changes_the_error_terms_another_states_range_was_proven_with(tmp_path, monkeypatch, capsys):
    # P1-1: the terms are the layer file's, common to both states; unloaded proven with e 3 mm stays proven with it
    lo, hi = shots(tmp_path, monkeypatch, capsys)
    layer = layer_copy(tmp_path)
    argv = approve_argv(lo, hi, layer, "unloaded", "--seen-clean")
    argv[argv.index("--reading-error-m") + 1] = "0.003"
    assert tool.main(argv) == 0
    capsys.readouterr()
    before = layer.read_text()
    lo2, hi2 = shots(tmp_path / "loaded", monkeypatch, capsys, state="loaded")
    assert tool.main(approve_argv(lo2, hi2, layer, "loaded", "--seen-clean")) == 2  # e 2 mm asked
    printed = json.loads(capsys.readouterr().out)
    assert printed["refused"] == "error_terms_differ_from_approved_state", printed
    assert layer.read_text() == before


def test_the_picture_looked_at_must_be_the_one_drawn_for_the_scan_approved(tmp_path, monkeypatch, capsys):
    # P1-2: the endpoint record names its picture's hash and scan; a picture replaced (an older shot's, a failed
    # redraw) approves nothing
    lo, hi = shots(tmp_path, monkeypatch, capsys)
    rec = json.loads(lo.read_text())
    png = Path(rec["picture"]["path"])
    assert png.is_file() and rec["picture"]["frame_sha256"] == rec["scan"]["frame_sha256"]
    png.write_bytes(png.read_bytes() + b"\0")
    layer = layer_copy(tmp_path)
    assert tool.main(approve_argv(lo, hi, layer, "unloaded", "--seen-clean")) == 2
    assert json.loads(capsys.readouterr().out)["refused"] == "picture_differs"


def test_a_shot_that_pairs_nothing_names_no_picture(tmp_path, monkeypatch, capsys):
    # round 6 P2: pictures are named by their content and never deleted by a publish (a late cleanup could remove the
    # newest record's); a record that pairs nothing names none, so an older picture beside it approves nothing
    lo, _ = shots(tmp_path, monkeypatch, capsys)
    png = Path(json.loads(lo.read_text())["picture"]["path"])
    obs = Path(json.loads(lo.read_text())["observe_record"]["path"])
    monkeypatch.setattr(tool, "_vehicle", lambda path: (None, 77))  # this time nothing pairs
    assert tool.main(["shot", "--record", str(obs), "--state", "unloaded", "--end", "low", "--out", str(lo)]) == 2
    assert "picture" not in json.loads(lo.read_text()) and png.is_file()


def test_the_approval_needs_the_very_pictures_the_operator_looked_at(tmp_path, monkeypatch, capsys):
    # round 6 P1: the operator saw picture A; the low end shot again on the same --out (picture B, its record
    # replaced) -- an approval naming A approves nothing, B has not been looked at
    lo, hi = shots(tmp_path, monkeypatch, capsys)
    looked_at = seen(lo)
    obs = Path(json.loads(lo.read_text())["observe_record"]["path"])
    real_picture = tool._picture

    def other_picture(rec, scan, path, evidence):
        real_picture(rec, scan, path, evidence)
        with open(path, "ab") as f:
            f.write(b"another drawing")  # the redraw's bytes differ from the one looked at

    monkeypatch.setattr(tool, "_picture", other_picture)
    assert tool.main(["shot", "--record", str(obs), "--state", "unloaded", "--end", "low", "--out", str(lo)]) == 0
    capsys.readouterr()
    assert seen(lo) != looked_at
    layer = layer_copy(tmp_path)
    before = layer.read_text()
    argv = approve_argv(lo, hi, layer, "unloaded", "--seen-clean")
    argv[argv.index("--seen-clean") + 1] = looked_at
    assert tool.main(argv) == 2
    assert json.loads(capsys.readouterr().out)["refused"] == "seen_picture_differs"
    assert layer.read_text() == before


def test_the_observation_record_is_judged_from_the_very_bytes_its_hash_was_checked_on(tmp_path, monkeypatch, capsys):
    # P2-2: one read -- bytes changed after the hash check never reach the judgement
    lo, hi = shots(tmp_path, monkeypatch, capsys)
    obs = Path(json.loads(lo.read_text())["observe_record"]["path"])
    good = obs.read_bytes()
    real_read = Path.read_bytes

    def swapped(self):
        data = real_read(self)
        if self == obs:
            obs.write_bytes(good + b'{"t": "scan"}\n')  # changed right after this read
        return data

    monkeypatch.setattr(Path, "read_bytes", swapped)
    seen = []
    endpoint_ = tool.endpoint
    monkeypatch.setattr(tool, "endpoint", lambda *a, **k: seen.append(k.get("raw")) or endpoint_(*a, **k))
    layer = layer_copy(tmp_path)
    assert tool.main(approve_argv(lo, hi, layer, "unloaded", "--seen-clean")) == 0, capsys.readouterr().out
    assert seen and all(r is not None for r in seen) and seen[0] == good


# --- Codex PR-c2 impl round 5 -----------------------------------------------------------------------------------------
def test_a_shots_picture_hash_is_of_the_bytes_it_drew_whatever_another_shot_publishes_meanwhile(tmp_path, monkeypatch,
                                                                                                  capsys):
    # P1: two shots on one --out -- B's picture published right after A's never takes A's scan hash: A hashes what it
    # drew, at a path named by that hash, and the record names that path
    drawn = []
    real_picture, real_replace = tool._picture, os.replace

    def picture(rec, scan, path, evidence):
        real_picture(rec, scan, path, evidence)
        drawn.append(hashlib.sha256(Path(path).read_bytes()).hexdigest())

    def replace(src, dst):
        real_replace(src, dst)
        if str(dst).endswith(".png"):
            Path(dst).write_bytes(b"another shot's picture")  # B, right after A's publish
            (Path(dst).parent / (Path(dst).stem.split(".")[0] + ".png")).write_bytes(b"B at the shared name")

    monkeypatch.setattr(tool, "_picture", picture)
    monkeypatch.setattr(tool.os, "replace", replace)
    lo, _ = shots(tmp_path, monkeypatch, capsys)
    pic = json.loads(lo.read_text())["picture"]
    assert pic["sha256"] == drawn[0], (pic, drawn)
    assert drawn[0][:16] in Path(pic["path"]).name  # its own path, by the content's hash


# --- Codex PR-c2 impl round 7 -----------------------------------------------------------------------------------------
def test_the_picture_shows_every_beam_out_to_the_range_the_operating_layer_uses(tmp_path, monkeypatch, capsys):
    # P1: the layer marks and clears to 5 m; a return 4 m ahead past the mast must be in the picture the operator
    # approves from -- the full view reaches the layer's range around the sensor, the body view stays beside it
    lo, _ = shots(tmp_path, monkeypatch, capsys)
    rec = json.loads(lo.read_text())
    layer = yaml.safe_load((Path(tool.LAYER)).read_text())["grid"]
    want = max(float(layer["max_mark_m"]), float(layer["max_clear_m"]))
    assert rec["view_m"] == want
    (x_lo, x_hi), (y_lo, y_hi) = tool.full_view_limits(rec)
    x0, y0 = rec["mount"][0], rec["mount"][1]
    assert x_hi >= x0 + want and x_lo <= x0 - want and y_hi >= y0 + want and y_lo <= y0 - want


def test_a_shot_prints_the_picture_it_published(tmp_path, monkeypatch, capsys):
    # P3: the exact picture path to look at and pass to --seen-clean (older pictures stay in the folder)
    lo, _ = shots(tmp_path, monkeypatch, capsys)
    obs = Path(json.loads(lo.read_text())["observe_record"]["path"])
    assert tool.main(["shot", "--record", str(obs), "--state", "unloaded", "--end", "low", "--out", str(lo)]) == 0
    printed = json.loads(capsys.readouterr().out)
    assert printed["picture"] == seen(lo) and Path(printed["picture"]).is_file()


# --- Codex PR-c2 impl round 8 -----------------------------------------------------------------------------------------
def _four_beams():
    import math

    import numpy as np

    from forklift_core.live.real_layer import RealScan

    # ahead a return at 4 m; left a +inf the source marked invalid (the layer drops it); behind a valid no-return
    # cleared only to its 1.5 m limit; right the mast's own return (masked)
    return RealScan(sensor="lidar", first_s=0.0, last_s=0.1, angles_rad=np.array([0.0, math.pi / 2, math.pi, -math.pi / 2]),
                    ranges_m=np.array([4.0, np.inf, np.inf, 0.5]), valid=np.array([True, False, True, True]),
                    self_hit=np.array([False, False, False, True]), limit_m=np.array([5.7, 5.7, 1.5, 5.7]))


def _pic_rec():
    return {"mount": [0.22, 0.0, 1.05, 0.0], "body": [0.9, 0.3, 0.3], "view_m": 5.0, "state": "unloaded", "end": "low",
            "height_m": [0.09, 0.09], "scan": {"returns_inside_body": 0}}


def test_the_picture_draws_what_the_operating_layer_uses_from_each_beam(tmp_path):
    # P2: the marks and clear lengths are the layer's own (valid, not masked, each beam's limit): a dropped +inf draws
    # nothing, a valid no-return draws only to its limit, the 4 m return ahead is a mark
    import numpy as np

    lay = tool.picture_layers(_pic_rec(), _four_beams(), EVIDENCE)
    assert np.allclose(lay["returns"], [[4.22, 0.0]])
    assert np.allclose(lay["masked"], [[0.22, -0.5]])
    ends = {round(x1, 2): (x1, y1) for (_x0, _y0, x1, y1) in lay["clears"]}
    assert len(lay["clears"]) == 2 and -1.28 in ends  # behind: 1.5 m only; the left +inf: none
    ahead = max(lay["clears"], key=lambda c: c[2])
    assert 3.5 < ahead[2] < 4.22  # ahead: up to the return less its range bound and a cell (the grid's own rule)


def test_the_drawn_picture_puts_the_far_return_in_its_full_view(tmp_path):
    # P3: the rendering itself -- its full panel's axes hold the 4 m return, its marks and lines are the layer's
    drawn = tool._picture(_pic_rec(), _four_beams(), tmp_path / "p.png", EVIDENCE)
    x_lo, x_hi = drawn["full_xlim"]
    assert x_lo <= 4.22 <= x_hi and drawn["returns"] == 1 and drawn["clears"] == 2
    assert (tmp_path / "p.png").stat().st_size > 0


# --- Codex PR-c2 impl round 9 -----------------------------------------------------------------------------------------
def test_a_near_return_is_drawn_as_the_occupied_stretch_the_grid_marks(tmp_path):
    # P2: a valid 0.15 m return is nearer than range_min -- the grid marks the beam from the sensor to range_min
    import math

    import numpy as np

    from forklift_core.live.real_layer import RealScan

    scan = RealScan(sensor="lidar", first_s=0.0, last_s=0.1, angles_rad=np.array([0.0, math.pi]),
                    ranges_m=np.array([0.15, 3.0]), valid=np.array([True, True]), self_hit=np.array([False, False]),
                    limit_m=np.array([5.7, 5.7]))
    lay = tool.picture_layers(_pic_rec(), scan, EVIDENCE)
    rmin = float(EVIDENCE[1].range_min_m)
    assert 0.15 < rmin and len(lay["near"]) == 1
    x0, y0, x1, y1 = lay["near"][0]
    assert (x0, y0) == (0.22, 0.0) and math.isclose(x1, 0.22 + rmin) and math.isclose(y1, 0.0, abs_tol=1e-9)
    drawn = tool._picture(_pic_rec(), scan, tmp_path / "n.png", EVIDENCE)
    assert drawn["near"] == 1


def test_the_full_panel_really_shows_the_far_return(tmp_path):
    # P3: read back from the panel itself -- its applied x range and the red points it plotted
    drawn = tool._picture(_pic_rec(), _four_beams(), tmp_path / "p.png", EVIDENCE)
    x_lo, x_hi = drawn["full_xlim"]
    pts = drawn["full_return_points"]
    assert any(abs(x - 4.22) < 1e-9 and abs(y) < 1e-9 for x, y in pts), pts
    assert x_lo <= 4.22 <= x_hi


def test_an_endpoint_record_drawn_by_an_older_picture_rule_approves_nothing(tmp_path, monkeypatch, capsys):
    # P2: the record names the picture rule; one drawn before the rule of now (no rule, or another) is refused --
    # shot it again from its kept observation record to draw the picture of now
    lo, hi = shots(tmp_path, monkeypatch, capsys)
    rec = json.loads(lo.read_text())
    assert rec["picture_rule"] == tool.PICTURE_RULE
    del rec["picture_rule"]
    lo.write_text(json.dumps(rec))
    layer = layer_copy(tmp_path)
    assert tool.main(approve_argv(lo, hi, layer, "unloaded", "--seen-clean")) == 2
    printed = json.loads(capsys.readouterr().out)
    assert printed["refused"] == "shot_record_differs" and "picture_rule" in printed["keys"], printed


# --- Codex PR-c2 impl round 10 ----------------------------------------------------------------------------------------
def test_a_layer_change_that_changes_the_drawing_makes_the_older_picture_approve_nothing(tmp_path, monkeypatch, capsys):
    # P1: max_mark_m 5 -> 3 changes which returns are marks (the 4 m return no longer one) with the rule and view_m
    # unchanged -- the record's drawing hash differs, so the picture drawn before approves nothing
    lo, hi = shots(tmp_path, monkeypatch, capsys)
    assert json.loads(lo.read_text())["drawing_sha256"]
    layer = layer_copy(tmp_path)
    cfg = yaml.safe_load(layer.read_text())
    cfg["grid"]["max_mark_m"] = 1.0  # the max_clear_m stays: view_m unchanged
    layer.write_text(yaml.safe_dump(cfg, sort_keys=False))
    assert tool.main(approve_argv(lo, hi, layer, "unloaded", "--seen-clean")) == 2
    printed = json.loads(capsys.readouterr().out)
    assert printed["refused"] == "shot_record_differs" and "drawing_sha256" in printed["keys"], printed


def test_the_near_stretch_is_read_back_from_both_panels(tmp_path):
    # P3: the thick red lines each panel holds, not the array drawn from
    import math

    import numpy as np

    from forklift_core.live.real_layer import RealScan

    scan = RealScan(sensor="lidar", first_s=0.0, last_s=0.1, angles_rad=np.array([0.0]), ranges_m=np.array([0.15]),
                    valid=np.array([True]), self_hit=np.array([False]), limit_m=np.array([5.7]))
    drawn = tool._picture(_pic_rec(), scan, tmp_path / "n.png", EVIDENCE)
    rmin = float(EVIDENCE[1].range_min_m)
    assert len(drawn["near_lines"]) == 2  # one per panel
    for (x0, y0), (x1, y1) in drawn["near_lines"]:
        assert (x0, y0) == (0.22, 0.0) and math.isclose(x1, 0.22 + rmin) and math.isclose(y1, 0.0, abs_tol=1e-9)


def _sealed(tmp_path, rows):
    """An observe record of ``rows`` after the header, sealed as the run seals it (its .ok names its bytes)."""
    p = record(tmp_path, rows=rows)
    raw = p.read_bytes()
    Path(str(p) + ".ok").write_text(hashlib.sha256(raw).hexdigest() + "\n", encoding="ascii")
    return p, [json.loads(x) for x in raw.decode().splitlines()], raw


def test_record_trust_needs_a_whole_record_with_a_verified_rate(tmp_path):
    """plan 2026-12-10-rate-guard-autonomy-observe D5b: the 4b pairing and height error rest on observe's delay
    bounds, which hold only on a verified MCU clock rate; a cut record could hide a later out_of_range."""
    verified = {"t": "rate", "verdict": "verified"}
    end_ok = {"t": "end", "complete": True, "rate": {"verdict": "verified"}}
    p, rows, raw = _sealed(tmp_path, [verified, end_ok])
    assert tool.record_trust(rows, raw, p) is None
    p, rows, raw = _sealed(tmp_path, [verified, {"t": "rate", "verdict": "out_of_range"},
                                      {"t": "end", "complete": True, "rate": {"verdict": "out_of_range"}}])
    assert tool.record_trust(rows, raw, p) == "rate_out_of_range"
    p, rows, raw = _sealed(tmp_path, [{"t": "end", "complete": True, "rate": {"verdict": "unverified"}}])
    assert tool.record_trust(rows, raw, p) == "rate_unverified"
    p, rows, raw = _sealed(tmp_path, [verified])  # no end row: the run did not finish its record
    assert tool.record_trust(rows, raw, p) == "observe_record_incomplete"
    p, rows, raw = _sealed(tmp_path, [verified, end_ok])
    Path(str(p) + ".ok").write_text("0" * 64, encoding="ascii")  # the .ok names other bytes
    assert tool.record_trust(rows, raw, p) == "observe_record_incomplete"


def test_a_shot_from_an_unverified_rate_record_approves_nothing(tmp_path, monkeypatch, capsys):
    """The same scans and STATEs as a usable shot, on a record whose rate never verified: written, not usable."""
    from test_inside_free_shot import good, states

    monkeypatch.setattr(tool, "shot_scans", lambda rows, cfg: [good()])
    monkeypatch.setattr(tool, "_vehicle", lambda path: (CPM, 77))
    rows = [{"t": "state", "host_ns": int(round(s.rx_s * 1e9)), "delay_bound_s": s.delay_s, "boot_id": s.boot_id,
             "vehicle_calibration": s.vehicle_calibration, "lift_count": int(0.09 * CPM), "lift_origin_count": 0,
             "lift_epoch": s.epoch, "lift_status": s.status, "lift_count_age_us": s.age_us,
             "mcu_time_us": s.mcu_time_us, "state_slot": s.slot} for s in states(9.8, 10.4)]
    rec, _, _ = _sealed(tmp_path, [*rows, {"t": "end", "complete": True, "rate": {"verdict": "unverified"}}])
    dest = tmp_path / "unloaded_low.json"
    assert tool.main(["shot", "--record", str(rec), "--state", "unloaded", "--end", "low", "--out", str(dest)]) == 2
    shot = json.loads(dest.read_text())
    assert shot["usable"] is False and shot["reason"] == "rate_unverified"


def test_a_shot_needs_the_verified_verdict_of_its_own_boot(tmp_path, monkeypatch, capsys):
    """Codex impl r1 P1: a record whose rate verified only after a reboot (or a new connection) approves no shot taken
    on the earlier boot -- the verdict standing at each STATE of the shot must be verified on that STATE's boot."""
    from test_inside_free_shot import good, states

    monkeypatch.setattr(tool, "shot_scans", lambda rows, cfg: [good()])
    monkeypatch.setattr(tool, "_vehicle", lambda path: (CPM, 77))
    st = states(9.8, 10.4)
    boot = st[0].boot_id
    rows = [{"t": "state", "host_ns": int(round(s.rx_s * 1e9)), "delay_bound_s": s.delay_s, "boot_id": s.boot_id,
             "vehicle_calibration": s.vehicle_calibration, "lift_count": int(0.09 * CPM), "lift_origin_count": 0,
             "lift_epoch": s.epoch, "lift_status": s.status, "lift_count_age_us": s.age_us,
             "mcu_time_us": s.mcu_time_us, "state_slot": s.slot} for s in st]
    end = {"t": "end", "complete": True, "rate": {"verdict": "verified"}}
    cases = {"later": [*rows, {"t": "rate", "verdict": "verified", "host_ns": int(11e9), "boot_id": boot + 1}],
             "other_boot": [{"t": "rate", "verdict": "verified", "host_ns": 0, "boot_id": boot + 1}, *rows],
             "reset_before": [{"t": "rate", "verdict": "verified", "host_ns": 0, "boot_id": boot},
                              {"t": "rate", "verdict": "unverified", "host_ns": int(9e9), "boot_id": boot}, *rows],
             "good": [{"t": "rate", "verdict": "verified", "host_ns": 0, "boot_id": boot}, *rows]}
    got = {}
    for name, body in cases.items():
        folder = tmp_path / name
        folder.mkdir()
        rec, _, _ = _sealed(folder, [*body, end])
        dest = folder / "unloaded_low.json"
        code = tool.main(["shot", "--record", str(rec), "--state", "unloaded", "--end", "low", "--out", str(dest)])
        capsys.readouterr()
        shot = json.loads(dest.read_text())
        got[name] = (shot["usable"], shot["reason"])
        assert code == (0 if shot["usable"] else 2)
    assert got == {"later": (False, "rate_unverified"), "other_boot": (False, "rate_unverified"),
                   "reset_before": (False, "rate_unverified"), "good": (True, None)}
