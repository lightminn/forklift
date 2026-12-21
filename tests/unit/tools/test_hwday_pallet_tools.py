"""The hardware day's pallet look and straight legs, moved in from the 2026-12-21 truck day (plan
docs/plans/2026-12-21-recognition-start-over-refusal.md 4.1): the look reads as the operating C reads (the nominal mount
with each frame's own floor, the blades' way, the C fit's gap on the spec), and the forward leg goes at most to 10 cm
before a face it read."""

import dataclasses
import importlib.util
import json
import sys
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
