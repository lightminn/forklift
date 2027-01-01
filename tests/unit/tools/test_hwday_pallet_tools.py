"""The hardware day's pallet look and straight legs, moved in from the 2026-12-21 truck day (plan
docs/plans/2026-12-21-recognition-start-over-refusal.md 4.1): the look reads as the operating C reads (the nominal mount
with each frame's own floor, the blades' way, the C fit's gap on the spec), and the forward leg goes at most to 10 cm
before a face it read."""

import dataclasses
import importlib.util
import json
import math
import os
import subprocess
import sys
import threading
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "tools" / "hwday"))


def _load(name):
    spec = importlib.util.spec_from_file_location(name, REPO / "tools" / "hwday" / f"{name}.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


pl = _load("pallet_look")


@pytest.fixture(scope="module")
def look2():
    """The truck day's second stand (tips about 14.5 cm before the face), read through the nominal mount (0.27 m)
    while the lens stood 0.34 m over the floor."""
    from tools import recognition_margin as rm

    f = rm.load()
    s = pl.setup(REPO)
    z = f.sets["look2"]
    return s, [pl.one((str(REPO), z[i], f.scale, f.k)) for i in range(len(z))]


def test_the_look_reads_through_the_nominal_mount_on_its_own_floor(look2):
    s, rows = look2
    assert all(r["floor_found"] for r in rows)
    assert all(abs(r["height_m"] - 0.34) < 0.01 for r in rows)  # the stated 0.27 m is moved to the floor's 0.34
    g = pl.judge(rows, (0.0, 0.0, 0.0), s)
    assert g["ok"] and g["reads"] == 4
    assert 0.12 < g["tip_to_face_m"] < 0.17 and abs(g["across_m"]) < 0.02
    assert g["way"]["why"] is None and max(g["way"]["points"]) == 0
    # the C fit's gap: m_eff less the offset and the turn over the insert depth
    from forklift_core.live import fork_trial as ft
    assert g["side_left_m"] == pytest.approx(ft.insert_gap_m(
        s["fit"], offset_m=-g["face"][1] / np.cos(g["face"][2]), yaw_rad=g["face"][2], depth_m=s["insert_m"]))


def test_reads_that_doubt_only_the_legs_depth_give_the_place_when_most_frames_agree(look2):
    """The truck under bright lamps, 2026-12-23: the deck's place within mm in every frame, its 14 mm of legs in none."""
    s, rows = look2
    g = pl.judge(rows, (0.0, 0.0, 0.0), s)
    doubt = [{**r, "faces": [], "kind": [[*f[:3], "unconfirmed", False, ["setback_mismatch"], f[6]] for f in r["faces"]]} for r in rows]
    assert "face" not in pl.judge(doubt, (0.0, 0.0, 0.0), s)  # --teach's own reading takes none of them
    got = pl.judge(doubt, (0.0, 0.0, 0.0), s, kind=True)
    assert got["ok"] and got["kind"] and got["reads"] == 4 and got["face"] == pytest.approx(g["face"])
    assert not pl.judge([*doubt[:2], *[{**r, "kind": []} for r in [*doubt[2:], doubt[0]]]], (0.0, 0.0, 0.0), s, kind=True)["reads"]  # 2 of 5
    far = [{**r, "kind": [[f[0] + 0.05 * i, *f[1:]] for f in r["kind"]]} for i, r in enumerate(doubt)]
    assert "face" not in pl.judge(far, (0.0, 0.0, 0.0), s, kind=True)  # they do not agree
    tip, at = s["tip_x"] + g["tip_to_face_m"] / 2, s["blades"][0][0]
    block = [[round((tip + 0.005 * (i % 4)) * 1000), round((at + 0.005 * (i // 4 % 4)) * 1000)] for i in range(40)]
    got = pl.judge([{**r, "low": r["low"] + block} for r in doubt], (0.0, 0.0, 0.0), s, kind=True)
    assert not got["ok"] and got["way"]["why"] == "blade_way_blocked"  # every other check stands


def test_a_thing_on_the_blades_way_stops_the_look(look2):
    s, rows = look2
    g = pl.judge(rows, (0.0, 0.0, 0.0), s)
    tip, at = s["tip_x"] + g["tip_to_face_m"] / 2, s["blades"][0][0]
    # 40 returns in 2 x 2 cm halfway between the left tip and the face, at the blades' height, in every frame
    block = [[round((tip + 0.005 * (i % 4)) * 1000), round((at + 0.005 * (i // 4 % 4)) * 1000)] for i in range(40)]
    rows_ = [{**r, "low": r["low"] + block} for r in rows]
    g = pl.judge(rows_, (0.0, 0.0, 0.0), s)
    assert not g["ok"] and g["way"]["why"] == "blade_way_blocked"
    assert "포크가 지나갈 자리에 물건이 보임" in g["say"][0]


def test_what_lies_low_beside_the_way_is_told_for_a_bend(look2):
    """Beside the left blade's way, 6 cm off it: straight on goes clear, and where it lies is kept for pallet_go.py's bend."""
    s, rows = look2
    plain = pl.judge(rows, (0.0, 0.0, 0.0), s)
    at, wide = s["blades"][0]
    x, y = s["tip_x"] + 0.04, at + math.copysign(wide / 2 + 0.06, at)
    g = pl.judge([{**r, "low": r["low"] + [[round(x * 1000), round(y * 1000)]] * 20} for r in rows], (0.0, 0.0, 0.0), s)
    assert g["ok"] and g["face"] == plain["face"]
    assert all([round((x + s["rear_x"]) * 1000), round(y * 1000)] in f for f in g["ahead_mm"])
    assert not any([round((x + s["rear_x"]) * 1000), round(y * 1000)] in f for f in plain["ahead_mm"])


def test_the_insert_depth_comes_from_the_spec():
    s = pl.setup(REPO)
    deck = float(s["spec"].deck_depth_m)
    assert s["insert_m"] == pytest.approx(deck - 0.02) and s["deepest_m"] == pytest.approx(deck - 0.005)


def test_openings_blocked_in_most_frames_stop_the_look_as_c_does(look2):
    s, rows = look2
    rows_ = [{**r, "faces": [[*f[:4], True, sorted({*f[5], "opening_blocked"})] for f in r["faces"]]} for r in rows]
    g = pl.judge(rows_, (0.0, 0.0, 0.0), s)
    assert not g["ok"] and any("입구" in m for m in g["say"])
    one = [rows_[0], *rows[1:]]  # one frame of four is left out
    assert pl.judge(one, (0.0, 0.0, 0.0), s)["ok"]
    # far reads left out of the face do not dilute the blocked ones: three of four kept are blocked
    far = [{**r, "faces": [[f[0] + 0.07, *f[1:]] for f in r["faces"]]} for r in rows[:3]]
    g = pl.judge([*rows_[:3], rows[3], *far], (0.0, 0.0, 0.0), s)
    assert g["reads"] == 4 and not g["ok"]


def test_a_fork_wider_than_the_pockets_stops_the_look(look2):
    s, rows = look2
    unfit = dataclasses.replace(s["fit"], m_eff_m=-0.0025, not_ready=["m_eff_negative"])
    g = pl.judge(rows, (0.0, 0.0, 0.0), {**s, "fit": unfit})
    assert not g["ok"] and any("m_eff" in m for m in g["say"])


def test_the_nearer_tip_comes_first_when_turned(look2):
    s, rows = look2
    g = pl.judge(rows, (0.0, 0.0, 0.0), s)
    assert g["near_tip_to_face_m"] <= g["tip_to_face_m"]


# --- the straight legs --------------------------------------------------------------------------------------------
@pytest.fixture
def ir(monkeypatch):
    pytest.importorskip("websockets")
    return _load("insert_run")


def args(tmp_path, kind, number=None, **look):
    looks = tmp_path / "looks"
    looks.mkdir(parents=True, exist_ok=True)
    if look:
        (looks / "latest.json").write_text(json.dumps({"from": time.time() - 1.0, "at": time.time(), "live": True,
                                                       **{"counts": None, **look}}))
    return SimpleNamespace(kind=kind, number=number, looks=looks, seen=None, insert=0.275, deepest=0.29)


def test_forward_goes_10_cm_and_keeps_its_stop_10_cm_before_the_nearer_tip(ir, tmp_path):
    face = {"face": [1.4, 0.0, 0.0], "ok": False, "say": ["서로 맞는 읽기가 2 장이 안 됨"], "counts": [0, 0]}
    _, far = ir.plan(args(tmp_path, "forward", 0.10, tip_to_face_m=0.40, near_tip_to_face_m=0.40, **face))
    assert far == pytest.approx(0.10)
    # the goal, its cap and the brake stay 10 cm before the nearer tip, not the tips' mean
    _, far = ir.plan(args(tmp_path, "forward", 0.10, tip_to_face_m=0.22, near_tip_to_face_m=0.20, **face))
    assert far == pytest.approx(0.20 - ir.FACE_KEEP - ir.OVERRUN)
    assert far + ir.FORWARD_CAP + 0.013 <= 0.20 - ir.FACE_KEEP + 1e-9
    with pytest.raises(ir.End, match="앞으로 가지 않습니다"):
        ir.plan(args(tmp_path, "forward", 0.10, tip_to_face_m=0.17, near_tip_to_face_m=0.17, **face))


def test_forward_needs_the_face_a_clear_way_and_the_counts(ir, tmp_path):
    with pytest.raises(ir.End, match="앞면을 모르면"):
        ir.plan(args(tmp_path, "forward", 0.10, ok=False, say=["x"]))
    with pytest.raises(ir.End, match="본 기록이 없음"):
        ir.plan(args(tmp_path / "none", "forward", 0.10))
    face = {"face": [1.4, 0.0, 0.0], "tip_to_face_m": 0.40, "ok": False, "say": ["x"]}
    with pytest.raises(ir.End, match="물건이 보임"):
        ir.plan(args(tmp_path, "forward", 0.10, **face, counts=[0, 0], way={"why": "blade_way_blocked"}))
    with pytest.raises(ir.End, match="카운트를 몰라"):
        ir.plan(args(tmp_path, "forward", 0.10, **face))
    with pytest.raises(ir.End, match="옛 기록"):  # a look without the nearer tip is looked again
        ir.plan(args(tmp_path, "forward", 0.10, **face, counts=[0, 0]))


def test_deep_goes_the_spec_insert_behind_the_face(ir, tmp_path):
    seen = {"tip_to_face_m": 0.14, "face": [0.9, 0.0, 0.0], "across_m": 0.0, "yaw_deg": 0.0}
    _, far = ir.plan(args(tmp_path, "deep", **seen, ok=True, say=[]))
    assert far == pytest.approx(0.14 + 0.275)
    with pytest.raises(ir.End, match="조건 밖"):
        ir.plan(args(tmp_path, "deep", **seen, ok=False, say=["막힘"]))


# --- the relook order (plan 3.2: the program moves, a person watches) ----------------------------------------------
class FakeTruck:
    """Looks in order; legs recorded; ``check`` refuses forward when the look before it had no face."""

    def __init__(self, looks, refuse=None):
        self.looks, self.legs, self.refuse, self.last = list(looks), [], refuse or {}, None
        self.a = SimpleNamespace(looks=Path("/nowhere"))

    def look(self):
        self.last = self.looks.pop(0) if self.looks else None
        return self.last

    def check(self, kind, metres):
        if kind == "forward" and "face" not in (self.last or {}):
            return "앞면을 모르면 앞으로 가지 않습니다"
        return self.refuse.get(kind)

    def leg(self, kind, metres):
        self.legs.append((kind, metres))
        return 0


def unread():
    return {"ok": False, "stops": ["not_read"], "reads": 0, "frames": 15, "say": ["서로 맞는 읽기가 2 장이 안 됨"],
            "not_read": []}


def blocked(lens):
    return {"ok": False, "stops": ["opening_blocked"], "reads": 15, "frames": 15, "say": ["입구 막힘"], "not_read": [],
            "face": [lens + 0.62, 0.0, 0.0], "lens_to_face_m": lens, "tip_to_face_m": lens - 0.33,
            "near_tip_to_face_m": lens - 0.33, "across_m": 0.0, "yaw_deg": 0.0, "side_left_m": 0.04}


def ready():
    return {**blocked(0.6), "ok": True, "stops": [], "say": ["들어가도 됩니다"]}


@pytest.fixture
def rl():
    pytest.importorskip("websockets")
    return _load("relook")


def test_a_read_pallet_is_not_moved_for(rl):
    t = FakeTruck([ready()])
    assert rl.relook(t)["end"] == "ready" and t.legs == []


def test_not_read_looks_again_then_backs_10_then_goes_on_20_when_a_face_came(rl):
    t = FakeTruck([unread(), unread(), blocked(0.9), ready()])
    out = rl.relook(t)
    assert out["end"] == "ready" and out["looks"] == 4
    assert t.legs == [("out", 0.10), ("forward", 0.20)]  # unknown distance: back first; then the other way


def test_far_from_the_face_the_first_move_is_on(rl):
    t = FakeTruck([blocked(0.9), blocked(0.9), ready()])
    assert rl.relook(t)["end"] == "ready" and t.legs == [("forward", 0.10)]


def test_near_the_face_the_first_move_is_back(rl):
    t = FakeTruck([blocked(0.5), blocked(0.5), ready()])
    rl.relook(t)
    assert t.legs == [("out", 0.10)]


def test_two_moves_at_most_then_the_person(rl):
    t = FakeTruck([blocked(0.9)] * 6)
    out = rl.relook(t)
    assert out["end"] == "person" and t.legs == [("forward", 0.10), ("out", 0.20)] and out["looks"] == 4


def test_no_face_after_backing_never_goes_on_it_asks_the_person(rl):
    t = FakeTruck([unread(), unread(), unread()])
    out = rl.relook(t)
    assert out["end"] == "person" and t.legs == [("out", 0.10)] and "앞면을 모르면" in out["why"]


def test_on_too_near_the_face_for_the_least_forward_backs_first(rl):
    near = {**blocked(0.9), "near_tip_to_face_m": 0.17}  # 0.17 - 0.10 - 0.035 < 0.05
    t = FakeTruck([near, near, ready()])
    rl.relook(t)
    assert t.legs == [("out", 0.10)]


def test_a_leg_its_own_check_refuses_goes_to_the_person_unmoved(rl):
    t = FakeTruck([blocked(0.9), blocked(0.9)], refuse={"forward": "본 뒤에 차가 움직였음"})
    out = rl.relook(t)
    assert out["end"] == "person" and t.legs == []


def test_a_look_naming_no_stop_is_never_taken_as_not_read(rl):
    old = {k: v for k, v in blocked(0.9).items() if k != "stops"}  # an older camera process's look
    t = FakeTruck([old])
    assert rl.relook(t)["end"] == "person" and t.legs == []


def test_a_stop_moving_does_not_change_goes_to_the_person_unmoved(rl):
    for stop in ("gap", "blade_way", "m_eff_negative"):
        t = FakeTruck([{**blocked(0.9), "stops": [stop], "say": [stop]}])
        out = rl.relook(t)
        assert out["end"] == "person" and t.legs == [] and out["looks"] == 1


def test_a_leg_that_stops_ends_the_order(rl):
    t = FakeTruck([blocked(0.9), blocked(0.9), ready()])
    t.leg = lambda kind, metres: 1
    assert rl.relook(t)["end"] == "leg_stopped"


def test_no_look_ends_it(rl):
    assert rl.relook(FakeTruck([]))["end"] == "no_look"


def test_the_look_names_why_it_stopped(look2):
    s, rows = look2
    assert pl.judge(rows, (0.0, 0.0, 0.0), s)["stops"] == []
    assert pl.judge([{**r, "faces": []} for r in rows], (0.0, 0.0, 0.0), s)["stops"] == ["not_read"]


def test_relooks_back_leg_drives_only_on_its_own_unmoved_look(ir, tmp_path):
    a = args(tmp_path, "out", 0.10, id="mine", face=[1.4, 0.0, 0.0])
    a.look_id = "mine"
    assert ir.plan(a)[1] == pytest.approx(0.10)
    a.seen, a.look_id = None, "another"
    with pytest.raises(ir.End, match="요청한 보기가 아닌"):
        ir.plan(a)
    (a.looks / "moved.json").write_text(json.dumps({"at": time.time() + 1.0}))
    a.seen, a.look_id = None, "mine"
    with pytest.raises(ir.End, match="움직였음"):
        ir.plan(a)
    plain = args(tmp_path / "plain", "out", 0.45)  # insert_run.py out by hand: no look needed, as before
    assert ir.plan(plain)[1] == pytest.approx(0.45)


def test_relook_looks_only_standing_with_the_counts_known(rl, tmp_path, monkeypatch):
    looks = tmp_path / "looks"
    looks.mkdir()
    (looks / "live.jpg").write_bytes(b"x")
    t = rl.Truck(SimpleNamespace(looks=looks))
    monkeypatch.setattr(rl.time, "sleep", lambda s: None)
    counts = iter([[0, 0], [5, 5]])
    monkeypatch.setattr(rl.pl, "wheel_counts", lambda: next(counts))
    assert t.look() is None and not (looks / "ask.json").exists()  # rolling: not asked
    monkeypatch.setattr(rl.pl, "wheel_counts", lambda: None)
    assert t.look() is None and not (looks / "ask.json").exists()  # counts unknown: not asked


def test_relooks_back_leg_needs_the_counts_of_its_look(ir, tmp_path):
    import asyncio

    a = args(tmp_path, "out", 0.10, id="mine", face=[1.4, 0.0, 0.0])
    a.look_id = "mine"
    with pytest.raises(ir.End, match="카운트를 몰라"):
        asyncio.run(ir.run(SimpleNamespace(), None, a))


def test_relook_drops_a_look_the_wheels_turned_during(rl, tmp_path, monkeypatch):
    looks = tmp_path / "looks"
    looks.mkdir()
    (looks / "live.jpg").write_bytes(b"x")
    t = rl.Truck(SimpleNamespace(looks=looks))
    monkeypatch.setattr(rl.time, "sleep", lambda s: None)
    seq = iter([[0, 0], [0, 0], [6000, 6000]])  # standing at the ask, rolled by the answer
    monkeypatch.setattr(rl.pl, "wheel_counts", lambda: next(seq))

    def answered(*_):
        me = json.loads((looks / "ask.json").read_text())["id"]
        (looks / "answer.json").write_text(json.dumps({"id": me}))
        (looks / "latest.json").write_text(json.dumps({"id": me, "counts": [0, 0], "ok": True}))

    monkeypatch.setattr(rl.os, "replace", lambda a, b: (Path(a).rename(b), answered()))
    assert t.look() is None


def test_a_look_beside_the_console_runs_behind_the_loop_on_the_operating_pools_share(monkeypatch, tmp_path):
    """2026-12-21 22:21: four look processes at the control loop's own priority went with its 40-70 ms gaps and a
    COMMAND_TIMEOUT stop. With the camera: the operating read pool's workers and nice, set before the children start."""
    from forklift_core.live import read_pool

    assert (pl.WORKERS, pl.NICE) == (read_pool.WORKERS, read_pool.NICE)
    calls = []

    class Stop(Exception):
        pass

    def pool(n, *a, **kw):
        calls.append(("pool", n))
        raise Stop

    monkeypatch.setattr(pl.os, "nice", lambda n: calls.append(("nice", n)))
    monkeypatch.setattr(pl, "ProcessPoolExecutor", pool)
    for argv, want in ((["--serve"], [("nice", 10), ("pool", 3)]), ([], [("nice", 10), ("pool", 3)]),
                       (["--jobs", "2"], [("nice", 10), ("pool", 2)]),
                       (["--folder", str(tmp_path), "--jobs", "8"], [("pool", 8)])):  # saved frames: no console beside
        calls.clear()
        monkeypatch.setattr(sys, "argv", ["pallet_look.py", "--out", str(tmp_path / "o"), *argv])
        with pytest.raises(Stop):
            pl.main()
        assert calls == want, argv
    monkeypatch.setattr(sys, "argv", ["pallet_look.py", "--serve", "--jobs", "4"])
    with pytest.raises(SystemExit):
        pl.main()

    pc = _load("pallet_cam")
    calls.clear()
    monkeypatch.setattr(pc, "ProcessPoolExecutor", pool)
    monkeypatch.setattr(sys, "argv", ["pallet_cam.py", "--out", str(tmp_path / "o"), "--rec", str(tmp_path / "r")])
    with pytest.raises(Stop):
        pc.main()
    assert calls == [("nice", 10), ("pool", 3)]


def _far(s, *reads):
    """Frames of a look from afar: each the faces read in it, lens to face / aside / deg, none of them sure."""
    return [{"faces": [], "far": [(s["lens_x"] + d, y, np.radians(w), "unknown", False, ["identity_unresolved"]) for d, y, w in frame]}
            for frame in reads]


def test_a_far_look_gives_a_rough_place_and_never_a_go():
    s = pl.setup(REPO)
    rows = _far(s, [(1.50, 0.45, -4.0)], [], [(1.52, 0.44, -7.0)], [(1.51, 0.45, -5.0)], [(1.1, -0.5, 20.0)], [(1.5, 0.4, 0), (1.2, 0, 0)])
    far = pl.rough(rows, (0.0, 0.0, 0.0), s)
    assert far["reads"] == 3 and far["lens_to_face_m"] == pytest.approx(1.51)  # the lone stray and the double are not in it
    assert far["face"][1] == pytest.approx(0.45) and np.degrees(far["face"][2]) == pytest.approx(-5.0)
    g = {**pl.judge(rows, (0.0, 0.0, 0.0), s), "rough": far}
    assert not g["ok"] and g["stops"] == ["not_read"] and "face" not in g and "대강의 자리" in pl.lines(g)[0]


def test_a_frame_the_near_reader_does_not_read_is_read_by_the_far_one(monkeypatch):
    from forklift_core.perception import bundled_decision as bd
    from tools import recognition_margin as rm

    f, asked, real = rm.load(), [], bd.read_frame

    def read(scene, spec, *, stage, **k):
        asked.append(stage)
        got = real(scene, spec, stage=stage, **k)
        return dataclasses.replace(got, entries=()) if stage == "C" else got

    task = (str(REPO), f.sets["look2"][0], f.scale, f.k, True)
    near = pl.one(task)
    assert near["far"] == near["faces"] != []
    monkeypatch.setattr(bd, "read_frame", read)
    got = pl.one(task)
    assert asked == ["C", "B"] and got["faces"] == [] and got["far"][0][0] == pytest.approx(near["faces"][0][0], abs=0.02)
    asked.clear()
    assert "far" not in pl.one(task[:4]) and asked == ["C"]  # the console's camera asks for none: one reading as before


def test_a_far_look_takes_no_thing_that_reads_as_no_pallet():
    s = pl.setup(REPO)
    rows = _far(s, [(1.5, 0.0, 0.0)], [(1.5, 0.0, 0.0)])
    assert pl.rough(rows, (0.0, 0.0, 0.0), s)
    for r in rows:
        r["far"][0][5].append("material_fill")
    assert pl.rough(rows, (0.0, 0.0, 0.0), s) is None


def test_a_far_look_needs_two_frames_that_agree_within_reach():
    s = pl.setup(REPO)
    for reads in ([[(1.5, 0.0, 0.0)], []], [[(1.5, 0.0, 0.0)], [(1.1, 0.3, 20.0)]], [[(2.0, 0.0, 0.0)]] * 3, [[(1.5, 0.7, 0.0)]] * 3):
        assert pl.rough(_far(s, *reads), (0.0, 0.0, 0.0), s) is None, reads


def test_a_near_look_has_a_rough_place_where_the_sure_one_is(look2):
    s, rows = look2
    rows = [{**r, "far": r["faces"]} for r in rows]
    assert pl.rough(rows, (0.0, 0.0, 0.0), s)["face"] == pytest.approx(pl.judge(rows, (0.0, 0.0, 0.0), s)["face"], abs=0.02)


def _wide(s, *reads):
    return [{"faces": [], "far": [(s["lens_x"] + d, y, np.radians(w), "unconfirmed", True, ["deck_span_long", "opening_not_through"], span)
                                  for d, y, w, span in frame]} for frame in reads]


def test_a_deck_read_too_wide_from_afar_counts_only_where_the_pallet_is_taken_to_be():
    """2026-12-22 at 1.72 m: 34 of 53 frames read the 45.5 cm deck 48.5-50 cm wide, the place as good as the others'."""
    s = pl.setup(REPO)
    rows = _wide(s, [(1.72, 0.0, 1.0, 0.49)], [(1.73, 0.01, -1.0, 0.495)], [])
    assert pl.rough(rows, (0.0, 0.0, 0.0), s) is None
    got = pl.rough(rows, (0.0, 0.0, 0.0), s, (s["lens_x"] + 1.5, 0.3, 0.2))
    assert got["reads"] == got["wide"] == 2 and got["span_m"] == pytest.approx(0.4925) and not got["beside"]
    for off in ((1.0, 0.0, 0.0), (1.72, 0.7, 0.0), (1.72, 0.0, 0.6)):
        assert pl.rough(rows, (0.0, 0.0, 0.0), s, (s["lens_x"] + off[0], *off[1:])) is None, off
    g = {**pl.judge(rows, (0.0, 0.0, 0.0), s), "rough": got}
    assert not g["ok"] and g["stops"] == ["not_read"]  # never a word on going in


def test_a_deck_wider_than_its_edges_blur_is_told():
    s = pl.setup(REPO)
    rows = _wide(s, [(1.5, 0.0, 0.0, 0.60)], [(1.5, 0.0, 0.0, 0.61)])
    got = pl.rough(rows, (0.0, 0.0, 0.0), s, (s["lens_x"] + 1.5, 0.0, 0.0))
    assert got["beside"] and "붙어" in pl.lines({**pl.judge(rows, (0.0, 0.0, 0.0), s), "rough": got})[0]


def test_the_far_reader_gives_the_wide_decks_and_the_near_one_does_not(monkeypatch):
    from forklift_core.perception import bundled_decision as bd
    from tools import recognition_margin as rm

    f, real = rm.load(), bd.read_frame

    def read(scene, spec, *, stage, **k):
        got = real(scene, spec, stage=stage, **k)
        return dataclasses.replace(got, entries=tuple(dataclasses.replace(e, evidence_only=True, reasons=("deck_span_long",)) for e in got.entries))

    monkeypatch.setattr(bd, "read_frame", read)
    got = pl.one((str(REPO), f.sets["look2"][0], f.scale, f.k, True))
    assert got["faces"] == [] and got["far"] and got["far"][0][5] == ["deck_span_long"] and 0.40 < got["far"][0][6] < 0.50


def _camera(monkeypatch, tmp_path, frames, *argv, refused=()):
    """pallet_cam.py's process on a camera that gives ``frames`` (each a step to run first, or an error raised): the module, the rows
    it saved, how often the camera was opened; ``refused``: which of the openings fail."""
    import concurrent.futures as cf

    pc = _load("pallet_cam")
    rows, opened, clock, refused = [], [], [100.0], list(refused)
    out = tmp_path / "o"
    out.mkdir(parents=True, exist_ok=True)
    picture = SimpleNamespace(get_data=lambda: np.zeros((4, 4), np.uint16), get_timestamp=lambda: 0.0, get_frame_number=lambda: 1)

    class Pipe:
        def wait_for_frames(self, ms):
            if not frames:
                raise KeyboardInterrupt
            step = frames.pop(0)
            if isinstance(step, Exception):
                raise step
            step(out)
            clock[0] += 1 / 15
            return SimpleNamespace(get_depth_frame=lambda: picture, get_color_frame=lambda: picture)

        def stop(self):
            pass

    def stream(a):
        opened.append(1)
        if refused and refused.pop(0):
            raise RuntimeError("busy")
        return Pipe(), {"depth_scale_m": 0.001, "intrinsics": dict.fromkeys(("fx", "fy", "ppx", "ppy"), 1.0)}, (SimpleNamespace(release=lambda: None), None)

    monkeypatch.setattr(pc, "stream", stream)
    monkeypatch.setattr(pc, "write_all", lambda q, rec, stats: [rows.append(x[0]) for x in iter(q.get, None)])
    monkeypatch.setattr(pc, "show_all", lambda *a: None)
    monkeypatch.setattr(pc, "judge_asked", lambda a, asked, some, *k: rows.append(("look", len(some), [j.result() for j in k[-1]])))
    monkeypatch.setattr(pc.pl, "one", lambda task: task[1].shape)
    monkeypatch.setattr(pc.pl, "serve", lambda *a: None)
    monkeypatch.setattr(pc.pl, "setup", lambda repo: {})
    monkeypatch.setattr(pc.pl, "wheel_counts", lambda: None)
    monkeypatch.setattr(pc.os, "nice", lambda n: None)
    monkeypatch.setattr(pc.signal, "signal", lambda *a: None)
    monkeypatch.setattr(pc.time, "sleep", lambda s: None)
    monkeypatch.setattr(pc.time, "monotonic_ns", lambda: int(clock[0] * 1e9))
    monkeypatch.setattr(sys, "argv", ["pallet_cam.py", "--out", str(out), "--rec", str(tmp_path / "r"), *argv])

    class Now:  # a reading is done as it is begun: the camera's end calls off those that wait, and here it ends right after the look
        def submit(self, f, *task):
            job = cf.Future()
            job.set_result(f(*task))
            return job

        def map(self, f, *over):
            return map(f, *over)

        def shutdown(self, **how):
            pass

    monkeypatch.setattr(pc, "ProcessPoolExecutor", lambda n, **k: Now())

    class End:
        __globals__ = pc.main.__globals__  # the tests change the module by it

        def __call__(self):
            before = set(threading.enumerate())
            code = pc.main()
            for t in set(threading.enumerate()) - before:  # the look is judged on a thread of its own, which main() leaves
                if not t.daemon:
                    t.join(20)
            return code

    return End(), rows, opened


def test_the_camera_rests_while_the_truck_is_driven_over_the_map(monkeypatch, tmp_path):
    go, rows, opened = _camera(monkeypatch, tmp_path, [lambda o: None] * 5 + [lambda o: (o / "rest.json").touch()] * 20
                               + [lambda o: (o / "rest.json").unlink(missing_ok=True)] * 5)
    assert go() == 0 and len(rows) == 10 and len(opened) == 1  # open all along


def test_a_look_is_answered_even_while_it_rests_and_a_dead_drives_mark_is_no_rest(monkeypatch, tmp_path):
    def ask(o):
        (o / "rest.json").touch()
        if not getattr(ask, "once", False):
            ask.once = True
            (o / "ask.json").write_text(json.dumps({"id": "x", "teach": None}))

    go, rows, _ = _camera(monkeypatch, tmp_path, [ask] * 12)
    # asked before the camera runs would be dropped; here it is asked with the first frame
    assert go() == 0 and ("look", 8, [(4, 4)] * 8) in rows  # each frame's reading was begun as it came
    old = lambda o: ((o / "rest.json").touch(), __import__("os").utime(o / "rest.json", (1.0, 1.0)))  # noqa: E731
    go, rows, _ = _camera(monkeypatch, tmp_path / "b", [old] * 6)
    assert go() == 0 and len(rows) == 6


def test_the_camera_is_opened_again_when_its_frames_stop(monkeypatch, tmp_path):
    go, rows, opened = _camera(monkeypatch, tmp_path, [lambda o: None, RuntimeError("no frame"), lambda o: None])
    assert go() == 0 and len(rows) == 2 and len(opened) == 2
    # often, and for long: opened again all the same, the camera process does not end by it
    go, rows, opened = _camera(monkeypatch, tmp_path / "b", [RuntimeError("no frame")] * 9 + [lambda o: None] * 3, refused=[False] * 5 + [True] * 6)
    assert go() == 0 and len(rows) == 3 and len(opened) == 1 + 9 + 6


def test_a_camera_that_cannot_be_opened_at_the_start_is_told(monkeypatch, tmp_path):
    go, _, opened = _camera(monkeypatch, tmp_path, [], refused=[True] * 9)
    with pytest.raises(RuntimeError):
        go()
    assert len(opened) == 4


def test_the_waits_between_the_openings_grow_and_begin_anew_once_frames_came_for_a_while(monkeypatch, tmp_path):
    lost, frame = RuntimeError("no frame"), lambda o: None
    go, _, _ = _camera(monkeypatch, tmp_path, [lost] * 7 + [frame] * 200 + [lost, frame])
    import time

    waits = []
    monkeypatch.setattr(time, "sleep", waits.append)
    assert go() == 0
    assert waits == [2.0, 4.0, 8.0, 16.0, 30.0, 30.0, 30.0, 2.0]


@pytest.mark.parametrize("before", [0, 3])
def test_a_look_the_camera_was_lost_in_is_taken_anew_with_the_next_frames(monkeypatch, tmp_path, before):
    """2026-12-23: the request was dropped with the camera and whoever asked waited 120 s for nothing."""
    ask, frame = [lambda o: (o / "ask.json").write_text(json.dumps({"id": "x", "teach": None}))], lambda o: None
    go, rows, opened = _camera(monkeypatch, tmp_path, ask + [frame] * before + [RuntimeError("no frame")] + [frame] * 9)
    assert go() == 0 and len(opened) == 2
    assert [r for r in rows if isinstance(r, tuple)] == [("look", 8, [(4, 4)] * 8)]  # all of them from after it


def test_a_look_asked_for_while_the_camera_was_away_goes_before_the_lost_one(monkeypatch, tmp_path):
    def ask(name):
        return lambda o: (o / "ask.json").write_text(json.dumps({"id": name, "teach": None}))

    frame, told = lambda o: None, []
    go, rows, _ = _camera(monkeypatch, tmp_path, [ask("old"), frame, ask("new"), RuntimeError("no frame")] + [frame] * 20)
    pc = sys.modules.get("pallet_cam") or go.__globals__
    monkeypatch.setitem(go.__globals__, "judge_asked", lambda a, asked, some, *k: told.append(asked["id"]))
    assert pc and go() == 0 and told == ["new"]


@pytest.mark.parametrize("fails,cells", ((False, False), (True, False), (False, True)))
def test_a_platform_asked_for_is_looked_at_and_no_pallet_read(monkeypatch, tmp_path, fails, cells):
    asked = {"id": "p", "teach": None, "far": False, "platform": 0.03, "n": 5, **({"cells": True} if cells else {})}
    ask, frame = lambda o: (o / "ask.json").write_text(json.dumps(asked)), lambda o: None
    go, rows, _ = _camera(monkeypatch, tmp_path, [ask] + [frame] * 9)
    pc, given = go.__globals__["pl"], []

    def platform(task):
        given.append(task)
        if fails:
            raise ValueError("torn")
        got = {"front": [1.8, 0.0, 0.1], "edges": ["front", "left"], "width_m": 0.8}
        return got if cells else (got, None)

    monkeypatch.setattr(pc, "platform_cells" if cells else "platform_told", platform)
    monkeypatch.setattr(pc, "platform_told" if cells else "platform_cells", lambda task: 1 / 0)
    monkeypatch.setattr(pc, "one", lambda task: 1 / 0)
    assert go() == 0
    for th in __import__("threading").enumerate():
        if th is not __import__("threading").current_thread() and not th.daemon:
            th.join(5.0)
    said = json.loads((tmp_path / "o" / "answer.json").read_text())
    assert said["id"] == "p" and said["ok"] is not fails and len(given[0][1]) == 5 and given[0][4] == 0.03
    assert not [r for r in rows if isinstance(r, tuple)] and (said["platform"] is None) is fails


def test_one_frame_that_could_not_be_read_is_left_out_of_its_look(monkeypatch, tmp_path):
    import concurrent.futures as cf

    pc = _load("pallet_cam")
    k = dict(zip(("fx", "fy", "ppx", "ppy"), (388.8, 388.8, 320.0, 240.0), strict=True))
    a, dev = SimpleNamespace(out=tmp_path, repo=REPO, setup=pl.setup(REPO)), {"depth_scale_m": 0.001, "intrinsics": k}
    blank, given = np.zeros((480, 640), np.uint16), []
    monkeypatch.setattr(pc, "on_depth", lambda *a: None)
    monkeypatch.setattr(pc.pl, "seen", lambda *a: None)
    monkeypatch.setattr(pc.pl, "picture", lambda *a: None)
    was = pc.pl.judge
    monkeypatch.setattr(pc.pl, "judge", lambda rows, *a, **k: given.append(rows) or was(rows, *a, **k))
    row = pl.one((str(REPO), blank, 0.001, (388.8, 388.8, 320.0, 240.0), False))

    def job(ok):
        j = cf.Future()
        j.set_result(row) if ok else j.set_exception(ValueError("torn"))
        return j

    for bad, answered in ((1, True), (4, True), (5, False)):  # of 8: with more than half gone it says nothing of the pallet
        for name in ("answer.json", "latest.json"):
            (tmp_path / name).unlink(missing_ok=True)
        pc.judge_asked(a, {"id": "me", "teach": None}, [(blank, None)] * 8, 0.0, None, dev, None, [job(n >= bad) for n in range(8)])
        assert (tmp_path / "answer.json").exists() and (tmp_path / "latest.json").exists() is answered
        assert not answered or len(given[-1]) == 8 and "torn" in given[-1][0]["why"]


def test_reading_processes_that_died_are_begun_anew_and_the_frame_read_again(monkeypatch):
    import os

    pc = _load("pallet_cam")
    readers = pc.Readers(str(REPO), begin=None)
    try:
        assert readers.submit(math.sqrt, 4.0).result(30) == 2.0
        with pytest.raises(pc.BrokenProcessPool):
            readers.submit(os._exit, 1).result(30)
        assert readers.submit(math.sqrt, 9.0).result(30) == 3.0
    finally:
        readers.close()


def test_fewer_frames_to_the_disk_but_every_one_of_a_look(monkeypatch, tmp_path):
    ask = [lambda o: (o / "ask.json").write_text(json.dumps({"id": "x", "teach": None}))]
    go, rows, _ = _camera(monkeypatch, tmp_path, [lambda o: None] * 30, "--save-fps", "3")
    assert go() == 0 and 5 <= len(rows) <= 8
    go, rows, _ = _camera(monkeypatch, tmp_path / "b", ask + [lambda o: None] * 9, "--save-fps", "3")
    assert go() == 0 and sum(isinstance(r, dict) for r in rows) >= 9


def test_the_deck_is_read_and_kept_while_the_way_in_asks(monkeypatch, tmp_path):
    from forklift_core.perception.deck_tracking import DeckRead

    want = {"id": "a", "face": [0.97, 0.0, 0.0], "on_m": 0.0}
    asked, was = [], json.dumps(want)
    go, rows, _ = _camera(monkeypatch, tmp_path, [lambda o: None] * 3 + [lambda o: (o / "track.json").write_text(was)] * 30
                          + [lambda o: (o / "track.json").unlink(missing_ok=True)] * 10, "--save-fps", "0.1")
    pl_ = go.__globals__["pl"]

    def deck(task):
        asked.append(task)
        return (DeckRead((0.93, 0.004, 0.0), "", ("left", "right"), 4000, 0.001, 0.455) if len(asked) != 2 else DeckRead(None, "no_plane")), "pose"

    monkeypatch.setattr(pl_, "deck", deck, raising=False)
    done = lambda f, task: SimpleNamespace(done=lambda: True, result=lambda got=f(task): got)  # noqa: E731
    monkeypatch.setitem(go.__globals__, "ProcessPoolExecutor", lambda n, **k: SimpleNamespace(submit=done, map=map, shutdown=lambda *a, **k: None))
    monkeypatch.setattr(pl_, "setup", lambda repo: {"tip_x": 0.95, "spec": None})
    monkeypatch.setattr(pl_, "deck_of", lambda s: None, raising=False)
    assert go() == 0
    assert 8 <= len(asked) <= 12 and len(rows) == len(asked) + 1  # 2 s at 5 a second, each on the disk (and the first frame of all)
    assert [t[6] for t in asked[:4]] == [None, "pose", "pose", "pose"]  # the floor once
    got = json.loads((tmp_path / "o" / "tracked.json").read_text())
    assert got["id"] == "a" and got["tip_m"] == pytest.approx(-0.02) and got["missed"] == 1 and got["reads"] >= 7
    assert asked[0][4] == pytest.approx((0.97, 0.0, 0.0)) and asked[1][4][0] == pytest.approx(0.93)


def test_a_deck_read_that_fails_ends_nothing(monkeypatch, tmp_path):
    go, rows, _ = _camera(monkeypatch, tmp_path, [lambda o: (o / "track.json").write_text('{"id": "a"}')] * 20 + [lambda o: None])
    assert go() == 0 and len(rows) == 21  # every frame saved as without it


def test_deeps_stop_may_roll_a_little_past_its_cap(ir):
    """2026-12-22: 4 mm past 0.37 m, the forks in, and it ended as a failure."""
    assert ir.ROLL_OUT_M == pytest.approx(0.02)


def test_the_camera_process_reads_with_one_thread_a_worker():
    """Looks took 27-29 s on the truck with one per core, 5-6 s without (2026-12-22, 12-21)."""
    import os
    import subprocess

    code = "import sys; sys.path.insert(0, 'tools/hwday'); import pallet_cam, os; from threadpoolctl import threadpool_info as i; " \
           "print(os.environ['OPENBLAS_NUM_THREADS'], max([1, *(x['num_threads'] for x in i())]))"
    env = {k: v for k, v in os.environ.items() if not k.endswith("_NUM_THREADS")}
    r = subprocess.run([sys.executable, "-c", code], cwd=REPO, env=env, capture_output=True, text=True, timeout=60)
    if "threadpoolctl" in r.stderr:
        pytest.skip("no threadpoolctl")
    assert r.stdout.split() == ["1", "1"], r.stderr


def test_forks_off_the_floor_are_told_and_hold_nothing(look2):
    """The truck of 2026-12-23: the lens 0.333 to 0.340 m over the floor with the forks down, 0.374 with them 4 cm up."""
    s, rows = look2
    down = pl.judge(rows, (0.0, 0.0, 0.0), s)
    assert down["forks_up"] is None and not any("떠 있음" in x for x in pl.lines(down))
    up = [{**r, "height_m": 0.374, "fork_m": 0.04} for r in rows]
    g = pl.judge(up, (0.0, 0.0, 0.0), s)
    assert g["forks_up"] == (pytest.approx(0.04), pl.LENS_DOWN_M + 0.04) and "약 4 cm 떠 있음" in pl.lines(g)[1]
    assert g["lens_m"] == pl.LENS_DOWN_M + 0.04 and pl.lens_height([{**r, "floor_found": False} for r in up]) == pytest.approx(pl.LENS_DOWN_M + 0.04)
    assert g["floor_m"] == pytest.approx(0.04) and pl.judge([{**r, "fork_m": None} for r in up], (0.0, 0.0, 0.0), s)["floor_m"] is None
    untold = [{**r, "fork_m": None} for r in up]  # put off, or no floor for it: by the reading's own floor, as before
    assert pl.lens_height(untold) == 0.374 and pl.lens_height([{**r, "floor_found": False} for r in untold]) is None
    assert {k: v for k, v in g.items() if k not in ("forks_up", "lens_m", "floor_m")} == {k: v for k, v in down.items() if k not in ("forks_up", "lens_m", "floor_m")}
    assert pl.forks_up([{**r, "floor_found": False} for r in untold]) is None  # the nominal height is no reading
    assert pl.forks_up([{"why": "x"}] * 8) is None and pl.forks_up(up[:1] + [{"why": "x"}] * 7) is None
    assert pl.judge([{**r, "faces": []} for r in up], (0.0, 0.0, 0.0), s)["forks_up"]  # also when the pallet is not read


def test_the_answer_is_out_before_the_picture_is_drawn(monkeypatch, tmp_path):
    """Nobody drives by the picture; a failure of it takes nothing from the answer."""
    import concurrent.futures as cf

    pc = _load("pallet_cam")
    k = dict(zip(("fx", "fy", "ppx", "ppy"), (388.8, 388.8, 320.0, 240.0), strict=True))
    seen = []

    def picture(path, *_):
        seen.append(json.loads((tmp_path / "answer.json").read_text())["id"])
        raise OSError("no room")

    monkeypatch.setattr(pc.pl, "picture", picture)
    monkeypatch.setattr(pc, "on_depth", lambda *a: None)
    monkeypatch.setattr(pc.pl, "seen", lambda *a: None)
    a = SimpleNamespace(out=tmp_path, repo=REPO, setup=pl.setup(REPO))
    blank = np.zeros((480, 640), np.uint16)
    with cf.ThreadPoolExecutor(1) as pool:
        pc.judge_asked(a, {"id": "me", "teach": None, "far": True}, [(blank, None)] * 2, 0.0, None,
                       {"depth_scale_m": 0.001, "intrinsics": k}, pool)
    assert seen == ["me"] and json.loads((tmp_path / "latest.json").read_text())["id"] == "me"
    (tmp_path / "answer.json").unlink()  # the pool shut, as when a reading process died: still an answer
    pc.judge_asked(a, {"id": "me", "teach": None}, [(blank, None)], 0.0, None, {"depth_scale_m": 0.001, "intrinsics": k}, pool)
    assert json.loads((tmp_path / "answer.json").read_text())["id"] == "me"


def test_the_second_stage_goes_on_from_the_firsts_work_and_reads_the_same():
    from forklift_core.perception import bundled_decision as bd
    from forklift_core.perception import geometric_proposals as gp
    from tools import recognition_margin as rm

    f, s = rm.load(), pl.setup(REPO)
    for z in f.sets["look2"][:3]:
        scene = _scene_of(z, f, s)
        shared, k = {}, dict(params=s["cfg"]["params"], b_openings_through=True)
        for stage in ("C", "B"):
            alone = bd.read_frame(scene, s["spec"], stage=stage, **k)
            assert repr(bd.read_frame(scene, s["spec"], stage=stage, shared=shared, **k)) == repr(alone)
            near = bd.read_frame(scene, s["spec"], stage=stage, crop=s["crop"], **k)  # the walls behind left out
            assert repr(near.entries) == repr(alone.entries)
            less = bd.read_frame(scene, s["spec"], stage=stage, crop=s["crop"], oversize=False, **k)  # as pallet_look.one asks
            mixed = {}  # a stage that asks for the wide ones after one that did not
            bd.read_frame(scene, s["spec"], stage="C", shared=mixed, oversize=False, **k)
            assert repr(bd.read_frame(scene, s["spec"], stage=stage, shared=mixed, **k)) == repr(alone)
            assert less.oversize == () and repr((less.entries, less.counts, less.floor)) == repr((near.entries, near.counts, near.floor))
    assert isinstance(s["crop"], gp.ProposalCrop)


def _scene_of(z16, f, s):
    from forklift_core.geometry import RigidTransform
    from forklift_core.perception.scene_dataset import SceneInput
    from forklift_core.sensors.rgbd import PinholeIntrinsics

    d = z16.astype(float) * f.scale
    d[z16 == 0] = np.nan
    m = s["mount"]
    return SceneInput(np.zeros((*d.shape, 3), np.uint8), d, PinholeIntrinsics(d.shape[1], d.shape[0], *f.k, "camera_optical_frame"),
                      RigidTransform("camera_optical_frame", "base_link", m[:3, :3], m[:3, 3]), 0, "device", "replay")


def test_a_camera_that_does_not_open_keeps_no_lock_from_this_program(monkeypatch):
    """The device's lock is an open file of this process: left held, every later opening here would find the camera busy."""
    from forklift_core.sensors import device_lock
    from tools import capture_d435i_noise as cap

    pc, held = _load("pallet_cam"), []

    class Lock:
        def __init__(self, serial):
            pass

        def acquire(self):
            assert not held
            held.append(self)
            return self

        def release(self):
            held.remove(self)

    def streaming(*a):
        raise RuntimeError("options")
        yield

    rs = SimpleNamespace(pipeline=lambda: SimpleNamespace(stop=lambda: None), stream=SimpleNamespace(depth=0, color=1), format=SimpleNamespace(z16=0, rgb8=1),
                         config=lambda: SimpleNamespace(enable_device=lambda s: None, enable_stream=lambda *a: None))
    monkeypatch.setattr(device_lock, "DeviceLock", Lock)
    monkeypatch.setattr(cap, "_choose_serial", lambda rs, want: "s")
    monkeypatch.setattr(cap, "_streaming", streaming)
    monkeypatch.setattr(pc.time, "sleep", lambda s: None)
    for _ in range(2):
        with pytest.raises(RuntimeError, match="options"):
            pc.stream(SimpleNamespace(), rs)
    assert not held


@pytest.mark.parametrize("back", [True, False])
def test_a_camera_that_does_not_open_twice_is_reset_once_under_its_lock(monkeypatch, back, capsys):
    """2026-12-30: ``get_xu`` failed for over a minute until a person reset the device by hand. ``back`` False: the reset fails too, and it is tried on."""
    monkeypatch.syspath_prepend(str(REPO / "tools"))
    import d435i_owner

    from forklift_core.sensors import device_lock
    from tools import capture_d435i_noise as cap

    pc, held, did = _load("pallet_cam"), [], []

    class Lock:
        def __init__(self, serial):
            pass

        def acquire(self):
            held.append(self)
            return self

        def release(self):
            held.remove(self)

    def streaming(*a):
        did.append("open")
        if "reset" not in did or not back:
            raise RuntimeError("get_xu(ctrl=1) failed!")
        yield None, "the first row"

    def reset(serial, *, rs=None):
        assert serial == "s" and held  # no other program takes it in between
        did.append("reset")
        if not back:
            raise d435i_owner.CameraResetFailed("camera_reset_failed: s not back within 15 s")
        return {"gone_s": 0.4, "back_s": 2.1}

    rs = SimpleNamespace(pipeline=lambda: SimpleNamespace(stop=lambda: did.append("stop")), stream=SimpleNamespace(depth=0, color=1),
                         format=SimpleNamespace(z16=0, rgb8=1), config=lambda: SimpleNamespace(enable_device=lambda s: None, enable_stream=lambda *a: None))
    monkeypatch.setattr(device_lock, "DeviceLock", Lock)
    monkeypatch.setattr(cap, "_choose_serial", lambda rs, want: "s")
    monkeypatch.setattr(cap, "_streaming", streaming)
    monkeypatch.setattr(d435i_owner, "reset_device", reset)
    monkeypatch.setattr(pc.time, "sleep", lambda s: None)
    if back:
        assert pc.stream(SimpleNamespace(), rs)[1] == "the first row"
        assert did == ["open", "stop", "open", "stop", "reset", "open"] and len(held) == 1
    else:
        with pytest.raises(RuntimeError, match="get_xu"):
            pc.stream(SimpleNamespace(), rs)
        assert did.count("reset") == 1 and did.count("open") == 4 and not held
    assert "카메라 장치를 다시 시작" in capsys.readouterr().out


def test_the_reset_is_reached_from_where_the_truck_starts_the_camera():
    """tools/hub_round.py starts the script by its path: only its own folder is on the search path, not tools/ or src/."""
    code = """
import sys
sys.path.insert(0, sys.argv[1])
import pallet_cam
class rs:
    @staticmethod
    def context():
        raise RuntimeError("no bus here")
pallet_cam.reset(rs, "s")
"""
    env = {k: v for k, v in os.environ.items() if k != "PYTHONPATH"}
    said = subprocess.run([sys.executable, "-c", code, str(REPO / "tools/hwday")], capture_output=True, text=True, env=env, cwd="/", timeout=60)
    assert said.returncode == 0 and "camera_reset_failed: context RuntimeError: no bus here" in said.stdout, said
