"""The offline gate replay (plan 2026-12-08-gate-replay-tool, PR-1): a recorded run's observations recomputed through
the real worker, the baseline checked against the record bit for bit, the corrections recovered from run.jsonl, and a
window counted unchanged only when every gate-read field is identical."""
import json
import math
import sys
from contextlib import contextmanager
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "perception"))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "live"))

from forklift_core.live import real_recognition_feed as feed  # noqa: E402
from forklift_core.live import recognition_record as rec  # noqa: E402
from forklift_core.live import recognition_worker as rw  # noqa: E402
from forklift_core.perception import bundled_decision as bd  # noqa: E402
from tools import gate_replay as gr  # noqa: E402

REAR = 0.2
CORR = (0.012, -0.021, 0.004)  # map <- odom at the commit and the registration, recovered from run.jsonl
C_REG = (0.012, -0.021, 0.0041)  # a C registration's correction as the loop froze it in c_region


def _frames(spec, face_x, n=3):
    from test_real_recognition_feed import BASE_Z, MOUNT, _z16_frames

    out, m = [], None
    for i, (z, intr, m) in enumerate(_z16_frames(spec, n, face_x=face_x)):
        out.append({"frame_number": 100 + i, "t0_ns": i * 10, "t1_ns": i * 10 + 5, "z16": z, "intrinsics": intr,
                    "depth_scale": 0.001, "lift_m": 0.0})
    return out, feed.Mount(transform=m, record=MOUNT, rides_lift=False, base_z_m=BASE_Z)


def _frozen(spec, stage, frames, rear, handoff=None):
    from test_real_loop_recognition import DEC

    rng = bd.Range(1.75 + spec.deck_depth_m / 2, 0.0, 0.0, 0.15, 15.0)
    return rw.Frozen(stage=stage, pallet_id="P", stop_id=("s", 1 if stage == "B" else 2), frames=tuple(frames),
                     t_first_ns=0, t_last_ns=25, token=(1, 1), odom_rear=rear, rear_offset_m=REAR,
                     correction=(0.0, 0.0, 0.0), reloc_key=("r",), mount_record="m", spec=spec, spec_hash="s",
                     config_hash="c", range_map=rng, range_revision=1, decision=dict(DEC), params=None,
                     handoff=handoff, deck_depth_m=spec.deck_depth_m, start_ref_odom=(0.0, 0.0, 0.0))


@pytest.fixture(scope="module")
def run(tmp_path_factory):
    """A run folder as the operating run leaves it: two observations (B then C on B's face) recorded by the real
    recorder, and the rows the recognition writes for their commits and registrations."""
    from test_bundled_layered_front import _spec

    spec = _spec()
    folder = tmp_path_factory.mktemp("run")
    fb, mount = _frames(spec, 1.75)
    fc, _ = _frames(spec, 0.8)
    read = feed.make_read(mount)
    recorder = rec.ObservationRecorder(folder / "recognition", mount=mount, disk_free=lambda p: 10 ** 12)
    b_fz = _frozen(spec, "B", fb, (-REAR, 0.0, 0.0))
    b = rw.compute(b_fz, read=read)
    recorder(b_fz, b)
    cb = b.candidates[0]
    h = rw.Handoff(b_face_base=cb.face_odom, b_openings_through=cb.openings_through, parent_serial=1,
                   b_face_odom=cb.face_odom)
    c_fz = _frozen(spec, "C", fc, (0.95 - REAR, 0.0, 0.0), h)
    c = rw.compute(c_fz, read=read)
    recorder(c_fz, c)
    assert recorder.close()["written"] == 2
    rows = []
    for k, res in enumerate((b, c), start=1):
        cl = res.candidates[0]
        face_map = rw.compose(CORR, cl.face_odom)
        why = rw.b_gate(cl, res, CORR) if res.frozen.stage == "B" else rw.c_gate(cl)
        rows.append({"t": "recognition_observed", "observe_id": k, "pallet_id": "P", "stage": res.frozen.stage,
                     "range_revision": 1,
                     "status": res.status, "frames": list(res.frames), "counts": dict(res.counts),
                     "dropped": dict(res.dropped),
                     "clusters": [{"candidate_id": cl.candidate_id, "face_map": list(face_map), "why": why}]})
        reg = {"t": "recognition_registered", "observe_id": k, "register_serial": 10 + k,
               "candidate_id": cl.candidate_id, "stage": res.frozen.stage, "rank": 0,
               "pose": list(bd.pallet_centre(face_map, spec.deck_depth_m))}
        if res.frozen.stage == "C":  # the loop's frozen region keeps the correction it registered under
            reg["c_region"] = {"correction": list(C_REG)}
        rows.append(reg)
    (folder / "run.jsonl").write_text("".join(json.dumps(r) + "\n" for r in rows))
    return {"dir": folder, "b": b, "c": c, "mount": mount, "spec": spec, "frames_b": fb}


def test_the_baseline_reproduces_the_record_and_the_corrections_come_back(run):
    out = gr.replay_run(run["dir"], ["base"], short=False)
    assert out["excluded"] == {}
    obs = out["observations"]
    assert [o["stage"] for o in obs] == ["B", "C"] and all(o["baseline"] == "reproduced" for o in obs)
    assert [o["observe_id"] for o in obs] == [1, 2]
    assert [o["linked_by"] for o in obs] == ["candidate_id", "candidate_id"]
    for o in obs:
        assert o["corrections"]["commit"] == pytest.approx(list(CORR), abs=1e-12) and o["correction_mismatch"] == []
    assert obs[0]["corrections"]["register_11"] == pytest.approx(list(CORR), abs=1e-12)
    assert obs[1]["corrections"]["register_12"] == list(C_REG) and obs[1]["correction_how"] == {
        "register_12": "recorded"}
    # the C row reaches the physical gate and the range re-check, both open, under every correction
    (w,) = obs[1]["windows"]
    g = w["variants"]["base"]["gates"]
    assert set(g) == {"frozen", "commit", "register_12"}
    for per in g.values():
        assert per["G1_registrable"] and per["candidates"][0]["G2_c_gate"] is None
        assert per["candidates"][0]["G3_recheck"] is None


def test_a_record_the_tree_does_not_reproduce_is_excluded_with_why(run, tmp_path):
    import shutil

    folder = tmp_path / "run"
    shutil.copytree(run["dir"], folder)
    path = sorted((folder / "recognition").glob("obs_*_B.pkl"))[0]
    payload = rec.load(path)
    payload["result"]["candidates"][0]["face_odom"][0] += 1e-3
    (tmp_path / "re").mkdir()
    fake = rec.ObservationRecorder(tmp_path / "re", mount=payload["mount"], disk_free=lambda p: 10 ** 12)
    fake._write(payload["seq"], payload["frozen"], payload["result"])  # noqa: SLF001 -- the record's own writer
    fake.close()
    path.unlink()
    shutil.move(str(next((tmp_path / "re").glob("obs_*.pkl"))), path)
    out = gr.replay_run(folder, ["base"], short=False)
    assert out["excluded"] == {"baseline:face": 1}
    b = [o for o in out["observations"] if o["stage"] == "B"][0]
    assert b["baseline"].startswith("face:differs") and "windows" not in b


def test_the_cached_read_is_make_read_frame_by_frame(run):
    spec, mount, frames = run["spec"], run["mount"], run["frames_b"]
    want = feed.make_read(mount)(frames, spec, "B", None, None)
    cached = gr.CachedRead(gr.ring_scene(mount))
    got = cached(frames, spec, "B", None, None)
    assert gr.canon(list(got)) == gr.canon(list(want)) and got.warnings == want.warnings
    again = cached(frames[1:], spec, "B", None, None)  # a shorter window reuses the frames' reads
    assert gr.canon(list(again)) == gr.canon(list(want)[1:])
    assert cached.reads == 3 and cached.hits == 2


def test_short_windows_are_every_shorter_run_with_the_wanted_count(run):
    fz = run["b"].frozen
    got = list(gr.windows(fz, short=True))
    assert got[0][0] == ("full", 0, 3) and got[0][1] is fz
    assert [lab for lab, _ in got[1:]] == [("short", 0, 1), ("short", 1, 1), ("short", 2, 1), ("short", 0, 2),
                                           ("short", 1, 2)]
    assert all(w.frames_wanted == fz.decision["n_b_frames"] for _, w in got[1:])
    assert [len(w.frames) for _, w in got[1:]] == [1, 1, 1, 2, 2]


def test_the_gate_inputs_leave_out_the_id_the_execution_warnings_and_the_record_only_fields(run):
    import dataclasses

    b = run["b"]
    a = gr.gate_inputs(b)
    renamed = dataclasses.replace(b, candidates=tuple(dataclasses.replace(c, candidate_id="other")
                                                      for c in b.candidates),
                                  warnings={**b.warnings, "read_pool": "not_ready"},
                                  counts={"fit:x": 99}, dropped={"y": 1})
    assert gr.digest(gr.gate_inputs(renamed)) == gr.digest(a)
    assert gr.digest(gr.record_only(renamed)) != gr.digest(gr.record_only(b))
    moved = dataclasses.replace(b, candidates=(dataclasses.replace(b.candidates[0], spread=(0.0, 0.0, 1e-12)),))
    assert gr.digest(gr.gate_inputs(moved)) != gr.digest(a)  # one bit of a gate-read field is a change
    other_handoff = dataclasses.replace(b, frozen=dataclasses.replace(b.frozen, start_ref_odom=(0.0, 0.0, 1e-9)))
    assert gr.digest(gr.gate_inputs(other_handoff)) != gr.digest(a)


@contextmanager
def _nudge():
    """A variant that moves every read 1 mm along x: a changed output the tool must not count as unchanged."""
    real = bd.read_frame

    def read_frame(*a, **k):
        fr = real(*a, **k)
        return bd.moved(fr, (0.001, 0.0, 0.0))

    bd.read_frame = read_frame
    try:
        yield
    finally:
        bd.read_frame = real


def test_a_variant_that_moves_the_face_is_changed_and_an_identical_one_unchanged(run, monkeypatch):
    real_variant = gr.variant
    monkeypatch.setattr(gr, "variant", lambda n: _nudge if n == "nudge" else real_variant(n))
    out = gr.replay_run(run["dir"], ["base", "stride1", "nudge"], short=True)
    s = gr.summarise([out], ["base", "stride1", "nudge"])
    assert s["stride1"]["verdict"] == "unchanged" and s["stride1"]["scenes"] == {
        "total": 2, "unchanged": 2, "cp95_upper_changed": pytest.approx(0.7764, abs=1e-3)}
    assert s["stride1"]["windows"]["full"] == {"total": 2, "unchanged": 2}
    assert s["stride1"]["windows"]["short_1"] == {"total": 6, "unchanged": 6}
    assert s["nudge"]["verdict"] == "changed" and s["nudge"]["scenes"]["unchanged"] == 0
    full = [c for c in s["nudge"]["changed"] if c["window"]["kind"] == "full" and c["stage"] == "B"]
    (along, lateral, yaw), = full[0]["face_delta"]
    assert along == pytest.approx(0.001, abs=2e-4) and lateral < 2e-4 and yaw < 1e-3


def test_the_tool_calls_the_real_worker_not_a_copy(run, monkeypatch):
    calls = []
    real = rw.compute

    def spy(fz, **kw):
        calls.append(fz.stage)
        return real(fz, **kw)

    monkeypatch.setattr(rw, "compute", spy)
    gr.replay_run(run["dir"], ["base"], short=False)
    assert calls.count("B") >= 2 and calls.count("C") >= 2  # the baseline check and the window, per observation


def test_unknown_variants_are_refused():
    with pytest.raises(ValueError):
        gr.variant("stride0")
    with pytest.raises(ValueError):
        gr.variant("half")


def test_the_report_states_its_claim(run, tmp_path):
    out = tmp_path / "r.json"
    assert gr.main([str(run["dir"]), "--variants", "stride1", "--json", str(out)]) == 0
    rep = json.loads(out.read_text())
    assert rep["schema"] == gr.SCHEMA and "operating timing unchecked" in rep["claim"]
    assert rep["summary"]["stride1"]["verdict"] == "unchanged"


def test_clopper_pearson_upper_bound():
    assert gr.cp_upper(0, 18) == pytest.approx(0.1532, abs=1e-3)
    assert gr.cp_upper(0, 0) is None and gr.cp_upper(3, 3) == 1.0
    assert math.isclose(gr.cp_upper(1, 46), 0.0999, abs_tol=2e-3)


def _rewrite(run, tmp_path, edit=None, rows=None, stage="B"):
    """A copy of the run with one observation's payload edited (by the record's own writer) or other run rows."""
    import shutil

    folder = tmp_path / "run"
    shutil.copytree(run["dir"], folder)
    if edit is not None:
        path = sorted((folder / "recognition").glob(f"obs_*_{stage}.pkl"))[0]
        payload = rec.load(path)
        edit(payload)
        (tmp_path / "re").mkdir()
        fake = rec.ObservationRecorder(tmp_path / "re", mount=payload["mount"], disk_free=lambda p: 10 ** 12)
        fake._write(payload["seq"], payload["frozen"], payload["result"])  # noqa: SLF001
        fake.close()
        path.unlink()
        shutil.move(str(next((tmp_path / "re").glob("obs_*.pkl"))), path)
    if rows is not None:
        (folder / "run.jsonl").write_text("".join(json.dumps(r) + "\n" for r in rows))
    return folder


def _rows(run):
    return [json.loads(line) for line in (run["dir"] / "run.jsonl").read_text().splitlines()]


def test_an_observation_no_row_matches_is_excluded_and_an_uncommitted_one_links_by_its_fields(run, tmp_path):
    rows = [r for r in _rows(run) if not (r["t"] == "recognition_observed" and r["stage"] == "B")]
    rows = [r for r in rows if not (r["t"] == "recognition_registered" and r["stage"] == "B")]
    out = gr.replay_run(_rewrite(run, tmp_path / "a", rows=rows), ["base"], short=False)
    assert out["excluded"] == {"link:unmatched": 1} and "windows" not in out["observations"][0]
    # the same B observation lost at the apply: its row has no candidate ID, its face under the frozen correction,
    # and the apply's end as its status
    b = run["b"]
    lost = {"t": "recognition_observed", "observe_id": 7, "pallet_id": "P", "stage": "B", "status": "camera_changed",
            "range_revision": 1,
            "frames": list(b.frames), "counts": dict(b.counts), "dropped": dict(b.dropped),
            "clusters": [{"candidate_id": None, "face_map": list(rw.compose(b.frozen.correction, c.face_odom))}
                         for c in b.candidates]}
    out = gr.replay_run(_rewrite(run, tmp_path / "b", rows=[lost] + rows), ["base"], short=False)
    ob = out["observations"][0]
    assert out["excluded"] == {} and ob["observe_id"] == 7 and ob["linked_by"] == "fingerprint"
    assert ob["corrections"]["commit"] is None
    # two rows that fit equally: not one, so unlinked
    out = gr.replay_run(_rewrite(run, tmp_path / "c", rows=[lost, {**lost, "observe_id": 8}] + rows), ["base"],
                        short=False)
    assert out["excluded"] == {"link:unmatched": 1}
    # two observations that fit one row: neither takes it
    import shutil

    folder = _rewrite(run, tmp_path / "d", rows=[lost] + rows)
    b_file = sorted((folder / "recognition").glob("obs_*_B.pkl"))[0]
    shutil.copy(b_file, folder / "recognition" / "obs_0009_B.pkl")
    out = gr.replay_run(folder, ["base"], short=False)
    assert out["excluded"] == {"link:unmatched": 2}
    # a row of another range revision is another observation
    out = gr.replay_run(_rewrite(run, tmp_path / "e", rows=[{**lost, "range_revision": 2}] + rows), ["base"],
                        short=False)
    assert out["excluded"] == {"link:unmatched": 1}


def test_a_recovered_commit_correction_that_does_not_give_the_recorded_verdict_is_dropped(run, monkeypatch):
    b, c = run["b"], run["c"]
    cl = b.candidates[0]
    rank, sug = rw.b_ranked(b, CORR)[cl.candidate_id]
    ok = {"commit_correction": CORR, "registered": [],
          "commit_clusters": [{"why": rw.b_gate(cl, b, CORR), "rank": int(rank), "suggested": bool(sug)}]}
    assert gr.check_corrections(b, ok) == []
    flipped = {**ok, "commit_clusters": [{**ok["commit_clusters"][0], "suggested": not sug}]}
    assert gr.check_corrections(b, flipped) == ["commit"]
    reg = {"candidate_index": 0, "register_serial": 3, "correction": CORR, "rank": int(rank)}
    assert gr.check_corrections(b, {**ok, "registered": [reg]}) == []
    assert gr.check_corrections(b, {**ok, "registered": [{**reg, "rank": int(rank) + 1}]}) == ["register_3"]
    c_facts = {"commit_correction": CORR, "registered": [], "commit_clusters": []}
    assert gr.check_corrections(c, c_facts) == []
    monkeypatch.setattr(rw, "recheck", lambda *a: "range_changed")
    assert gr.check_corrections(c, c_facts) == ["commit"]


def test_the_baseline_compares_every_recorded_field(run, tmp_path):
    def edit(p):
        p["result"]["dropped"]["distance"] += 1

    out = gr.replay_run(_rewrite(run, tmp_path, edit=edit), ["base"], short=False)
    assert out["excluded"] == {"baseline:summary": 1}


def test_a_negative_zero_in_the_record_is_not_the_recomputed_zero(run):
    import dataclasses

    b = run["b"]
    zero = dataclasses.replace(b, candidates=(dataclasses.replace(b.candidates[0],
                                                                  face_odom=(*b.candidates[0].face_odom[:2], 0.0)),))
    summ = rec.result_summary(zero)
    assert gr.baseline_check(zero, summ) is None
    summ["candidates"][0]["face_odom"][2] = -0.0
    assert gr.baseline_check(zero, summ) is not None


def test_a_record_of_another_schema_is_excluded(run, tmp_path):
    import shutil

    folder = tmp_path / "run"
    shutil.copytree(run["dir"], folder)
    real = rec.load

    def load(path):
        p = real(path)
        p["schema"] = "recognition_obs/2"
        return p

    rec_load = rec.load
    rec.load = load
    try:
        out = gr.replay_run(folder, ["base"], short=False)
    finally:
        rec.load = rec_load
    assert out["excluded"] == {"load:schema": 2}


def test_a_worker_error_is_an_error_result_not_a_crash(run, tmp_path, monkeypatch):
    def boom(*a, **k):
        raise ValueError("fx")

    res = gr.compute(run["b"].frozen, boom)
    assert res.status == "error:ValueError" and res.candidates == ()

    def edit(p):
        p["result"] = rec.result_summary(gr.compute(p["frozen"], boom))
    folder = _rewrite(run, tmp_path, edit=edit)
    rows = _rows(run) + [{"t": "recognition_observed", "observe_id": 9, "pallet_id": "P", "stage": "B",
                          "status": "worker_failed", "range_revision": 1, "frames": None, "counts": {}, "dropped": {}, "clusters": []}]
    (folder / "run.jsonl").write_text("".join(json.dumps(r) + "\n" for r in rows))
    from forklift_core.perception import bundled_decision as bd_mod

    monkeypatch.setattr(bd_mod, "read_frame", lambda *a, **k: boom())
    out = gr.replay_run(folder, ["base", "stride2"], short=True)
    assert out["excluded"].get("baseline:error_result") == 1


def test_the_read_cache_keeps_reads_of_different_specs_apart(run):
    import dataclasses

    spec, mount, frames = run["spec"], run["mount"], run["frames_b"]
    cached = gr.CachedRead(gr.ring_scene(mount))
    cached(frames, spec, "B", None, None)
    wide = dataclasses.replace(spec, deck_width_m=spec.deck_width_m * 2)
    cached(frames, wide, "B", None, None)
    assert cached.reads == 6 and cached.hits == 0


# --- the truth arm (plan 5.5, the field's truth line #849) --------------------------------------------------------
def test_the_truth_tape_reads_the_field_line_and_skips_what_it_cannot_read():
    text = "\n".join([
        "run_143005 앞 182 좌 +3 각 -2 toy",
        "# a comment",
        "",
        "run_150000 앞 95.5 좌 -1.5 각 0",
        "run_150100 앞 120 좌 2",               # no 각
        "run_150200 앞 abc 좌 2 각 1",          # not a number
        "run_150300 앞 120 좌 2 각 1 toy extra",  # a token too many
        "run_143005 앞 150 좌 0 각 0",          # measured once: the second line is skipped
        "앞 120 좌 2 각 1",                     # no run name
        "run_150400 앞 0 좌 2 각 1",            # not ahead of the tips
        "run_150500 각 3 좌 -2 앞 140",         # any order
    ])
    got, warn = gr.parse_truth_tape(text)
    assert sorted(got) == ["run_143005", "run_150000", "run_150500"]
    t = got["run_143005"]
    assert (t.ahead_m, t.left_m, t.yaw_rad, t.label, t.line) == (1.82, 0.03, math.radians(-2.0), "toy", 1)
    assert got["run_150000"].label is None and got["run_150000"].ahead_m == pytest.approx(0.955)
    assert len(warn) == 6 and all(w.startswith("line ") and "skipped" in w for w in warn)
    assert "run_143005 already on line 1" in warn[3]


def test_the_tape_face_is_ahead_of_the_fork_tips_from_where_the_truck_stood():
    t = gr.TapeTruth("r", 1.0, 0.1, math.radians(10.0), None, 1)
    face = gr.truth_face_odom(t, (2.0, 1.0, math.pi / 2), 0.5)  # truck at (2, 1) facing +y
    assert face == pytest.approx((2.0 - 0.1, 1.0 + 0.5 + 1.0, math.pi / 2 + math.radians(10.0)))


def _tape_for(run, axle, face=None, name=None):
    """A tape line that puts the truth on the B baseline's face (or ``face``), from where the run started (the odom
    origin)."""
    b = run["b"]
    face = b.candidates[0].face_odom if face is None else face
    tip = rw.compose(gr.START_REAR_ODOM, (axle, 0.0, 0.0))
    ahead, left, yaw = rw.compose(rw.inverse(tip), tuple(face))
    return f"{name or run['dir'].name} 앞 {ahead * 100!r} 좌 {left * 100!r} 각 {math.degrees(yaw)!r} toy\n"


def test_the_truth_arm_measures_each_variant_against_the_tape(run, monkeypatch):
    axle = 0.5
    tape, warn = gr.parse_truth_tape(_tape_for(run, axle))
    assert warn == []
    real_variant = gr.variant
    monkeypatch.setattr(gr, "variant", lambda n: _nudge if n == "nudge" else real_variant(n))
    out = gr.replay_run(run["dir"], ["base", "nudge"], short=False, tape=tape, axle_to_fork_tip_m=axle)
    assert out["truth"]["start_rear_odom"] == [0.0, 0.0, 0.0] and out["truth"]["line"] == 1
    b = [o for o in out["observations"] if o["stage"] == "B"][0]
    (w,) = b["windows"]
    base, nudge = w["variants"]["base"]["truth"], w["variants"]["nudge"]["truth"]
    assert max(base["error"]) < 1e-9 and base["fit_why"] is None and base["margin_m"] > 0
    assert base["stand"] == "square"
    assert nudge["error"][0] == pytest.approx(0.001, abs=2e-4) and nudge["error"][1] < 2e-4
    s = gr.truth_summary([out], ["base", "nudge"])
    assert s["base"]["rows"] == 2 and s["base"]["max"][0] >= 0 and set(s) == {"base", "nudge"}


def test_a_tape_line_too_far_sideways_fails_the_truth_arm(run):
    axle = 0.5
    face = run["b"].candidates[0].face_odom
    off = rw.compose(tuple(face), (0.0, 0.30, 0.0))  # the true face 30 cm to the left of what was recognised
    tape, _ = gr.parse_truth_tape(_tape_for(run, axle, off))
    out = gr.replay_run(run["dir"], ["base"], short=False, tape=tape, axle_to_fork_tip_m=axle)
    b = [o for o in out["observations"] if o["stage"] == "B"][0]
    tr = b["windows"][0]["variants"]["base"]["truth"]
    assert tr["error"][1] == pytest.approx(0.30, abs=1e-9) and tr["fit_why"] == "lateral" and tr["margin_m"] < 0


def test_a_run_without_a_tape_line_says_so_and_replays_as_before(run):
    out = gr.replay_run(run["dir"], ["base"], short=False, tape={}, axle_to_fork_tip_m=0.5)
    assert out["truth"] == {"why": "no_tape_line"} and out["excluded"] == {}
    assert "truth" not in out["observations"][0]["windows"][0]["variants"]["base"]


def test_the_report_carries_the_tape_and_its_warnings(run, tmp_path):
    tape = tmp_path / "truth_tape.txt"
    tape.write_text(_tape_for(run, 1.29) + "run_x 앞 1\n", encoding="utf-8")
    out = tmp_path / "r.json"
    assert gr.main([str(run["dir"]), "--variants", "stride1", "--truth-tape", str(tape), "--json", str(out)]) == 0
    rep = json.loads(out.read_text())
    assert rep["truth_tape"]["runs"] == [run["dir"].name] and len(rep["truth_tape"]["warnings"]) == 1
    assert rep["truth"]["base"]["rows"] == 2


def test_a_bom_does_not_hide_the_first_line():
    got, warn = gr.parse_truth_tape("\ufeffrun_143005 앞 182 좌 +3 각 -2 toy\n")
    assert list(got) == ["run_143005"] and warn == []


def test_the_odometry_breaks_come_from_the_state_rows():
    from forklift_core.live.odom_history import ENCODER_CUT

    st = [{"t": "state", "boot": 9, "mcu_us": us, "faults": 0} for us in (1_000_000, 1_100_000, 1_100_000, 1_300_000)]
    assert gr.odom_breaks(st) == []  # 200 ms is not past the gap; the duplicate is skipped
    gap = st + [{"t": "state", "boot": 9, "mcu_us": 1_500_001, "faults": 0}]
    assert [b["why"] for b in gr.odom_breaks(gap)] == ["gap"]
    boot = st + [{"t": "state", "boot": 10, "mcu_us": 5, "faults": 0}]
    assert [b["why"] for b in gr.odom_breaks(boot)] == ["reboot"]
    cut = st + [{"t": "state", "boot": 9, "mcu_us": 1_350_000, "faults": int(ENCODER_CUT)}]
    assert [b["why"] for b in gr.odom_breaks(cut)] == ["encoder_cut"]
    # one STATE is one break, in the odometry's order: a cut after a gap is the cut
    cut_gap = st + [{"t": "state", "boot": 9, "mcu_us": 1_700_000, "faults": int(ENCODER_CUT)}]
    assert [b["why"] for b in gr.odom_breaks(cut_gap)] == ["encoder_cut"]
    from forklift_core.mcu_link.messages import FaultFlag

    steer = [{"t": "state", "boot": 9, "mcu_us": us, "faults": f}
             for us, f in ((1_000_000, 0), (1_100_000, int(FaultFlag.STEER_SENSOR_INVALID)), (1_200_000, 0))]
    assert [b["why"] for b in gr.odom_breaks(steer)] == ["steering_invalid"]


def test_a_retry_stand_counts_for_its_root_registration():
    rows = [{"t": "c_mission", "mission_id": "m2", "register_serial": 3},
            {"t": "c_retry_registered", "register_serial": 3, "root_serial": 2},
            {"t": "end", "results": [{"mission_id": "m2", "c_mission": {"transition": {"fit": {
                "along_m": -1.3, "offset_m": 0.007, "yaw_rad": 0.0}}}}]}]
    assert gr.recorded_stands(rows) == {3: (-1.3, 0.007, 0.0), 2: (-1.3, 0.007, 0.0)}


def test_a_reboot_in_the_run_leaves_the_truth_out(run, tmp_path):
    rows = _rows(run) + [{"t": "state", "boot": 1, "mcu_us": 10}, {"t": "state", "boot": 2, "mcu_us": 10}]
    folder = _rewrite(run, tmp_path, rows=rows)
    tape, _ = gr.parse_truth_tape(_tape_for(run, 0.5, name=folder.name))
    out = gr.replay_run(folder, ["base"], short=False, tape=tape, axle_to_fork_tip_m=0.5)
    assert out["truth"]["why"] == "odom_break" and out["truth"]["first"]["why"] == "reboot"
    assert out["excluded"] == {}


def test_a_recorded_c_stand_is_put_on_the_variant_face(run, tmp_path):
    """C registered as serial 12; its mission's transition stood 0.30 m left of the registered face: on the tape's
    (= the C baseline's) face that stand does not fit, where the square stand would."""
    axle = 0.5
    c_face = run["c"].candidates[0].face_odom
    stand = {"along_m": -axle, "offset_m": 0.30, "yaw_rad": 0.0}
    rows = _rows(run) + [{"t": "c_mission", "mission_id": "m1", "register_serial": 12},
                         {"t": "end", "results": [{"mission_id": "m1", "c_mission": {"transition": {"fit": stand}}}]}]
    assert gr.recorded_stands(rows) == {12: (-axle, 0.30, 0.0)}
    folder = _rewrite(run, tmp_path, rows=rows)
    tape, _ = gr.parse_truth_tape(_tape_for(run, axle, c_face, name=folder.name))
    out = gr.replay_run(folder, ["base"], short=False, tape=tape, axle_to_fork_tip_m=axle)
    c = [o for o in out["observations"] if o["stage"] == "C"][0]
    tr = c["windows"][0]["variants"]["base"]["truth"]
    assert max(tr["error"]) < 1e-9 and tr["stand"] == "recorded" and tr["fit_why"] == "lateral"
    assert tr["offset_at_face_m"] == pytest.approx(0.30, abs=1e-9)
