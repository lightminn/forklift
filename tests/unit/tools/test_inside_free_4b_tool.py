"""tools/hwday/inside_free_4b.py (transport plan PR-c C-hw row 4b): ``shot`` turns one observation record into an
endpoint record, ``approve`` turns a state's two endpoint records into the layer file's mapping. The record must name
the lidar.yaml it judged its scans with (header ``lidar.sha256``) and that must be the file given; a synthetic
(bench-marked) record approves nothing."""

import hashlib
import importlib.util
import json
import sys
from pathlib import Path

import yaml

from forklift_core.live.real_layer import inside_free_gate_from
from forklift_core.sensors import scan_feed as sf

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "tests" / "unit" / "sensors"))
sys.path.insert(0, str(REPO / "tests" / "unit" / "live"))
from test_inside_free_shot import CPM, SHA, rec_at  # noqa: E402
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
    cfg = tool.lidar_config(LIDAR, REPO / "config" / "real" / "vehicle.yaml",
                            REPO / "config" / "real" / "obstacle_layer_real.yaml")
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


def test_approve_writes_the_state_into_a_layer_file_the_operating_reader_takes(tmp_path, capsys):
    lo = _write(tmp_path / "lo.json", rec_at(int(0.090 * CPM), end="low"))
    hi = _write(tmp_path / "hi.json", rec_at(int(0.110 * CPM), end="high"))
    layer = tmp_path / "layer.yaml"
    layer.write_text((REPO / "config" / "real" / "obstacle_layer_real.yaml").read_text(encoding="utf-8"))
    argv = ["approve", "--state", "unloaded", "--low", str(lo), "--high", str(hi), "--lift-speed-bound-mps", "0.03",
            "--reading-error-m", "null", "--layer-config", str(layer)]
    assert tool.main(argv) == 2  # not seen clean: nothing written
    assert json.loads(capsys.readouterr().out)["refused"] == "not_seen_clean"
    assert yaml.safe_load(layer.read_text())["grid"]["inside_free_observed"] is False
    assert tool.main([*argv, "--seen-clean"]) == 0
    printed = json.loads(capsys.readouterr().out)
    m = yaml.safe_load(layer.read_text())["grid"]["inside_free_observed"]
    assert printed["approval"]["lift_m"] == m["unloaded"]["lift_m"]
    assert m["reading_error_m"] is None and m["lift_speed_bound_mps"] == 0.03
    gate = inside_free_gate_from({"grid": {"inside_free_observed": m}}, counts_per_m=CPM, lidar_sha256=SHA)
    assert set(gate.approvals) == {"unloaded"}
