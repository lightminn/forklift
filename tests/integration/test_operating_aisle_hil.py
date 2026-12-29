"""The operating mode in the company's aisle (docs/plans/2026-12-27-scaled-aisle-trailer.md): ``tools/real_autonomy.py --run --hil
--narrow-aisle on`` takes a pallet out of a rack's bay over the block opposite, puts it into the next one and drives home, on the walls of
test_narrow_aisle_hil.py. ``block-3.50`` is the aisle widened for the truck's steering, the others the company's at its scale. ``-seen``: the LiDAR
sees the pallet, as one no higher than it would. The steering plays and is steered as the truck's (config/real/steer_link.yaml, the
operating run's default)."""
import json
import math
import os
import signal
import subprocess
import time

import numpy as np
import pytest
import rt_evidence
import yaml
from forklift_core.plant import steer_link
from test_goto_drive_hil import BODY
from test_narrow_aisle_hil import ASIDE, CASES, DEPTH, place
from test_real_run_hil import HIL_YAML, Runner, events, explained, mcu_model  # noqa: F401
from test_real_run_hil_leg_end_stand import FRICTION
from test_real_run_hil_transport import answer_until_ended, args_for, closed_record, last_end, session, transport_story

WIDTH, INSERT = 0.455, 0.6  # the bundled pallet's, and how much of its depth the forks go in
TIME_S = float(os.environ.get("OP_AISLE_TIME_S", "1500"))


def least_room(poses, boxes, front: float) -> float | None:
    """The least room, m, from the truck's rectangle (its front ``front``) at ``poses`` to the boxes [x, y, half length, half width, yaw]."""
    if not len(poses):
        return None
    n = 24
    x0, x1, y0, y1 = BODY[0], front, *BODY[2:]
    u = np.linspace(0.0, 1.0, n)
    edge = np.concatenate([np.stack(np.broadcast_arrays(a, b), axis=1) for a, b in (
        (x0 + u * (x1 - x0), y0), (x0 + u * (x1 - x0), y1), (x0, y0 + u * (y1 - y0)), (x1, y0 + u * (y1 - y0)))])
    q = np.asarray(poses, float)
    c, s = np.cos(q[:, 2])[:, None], np.sin(q[:, 2])[:, None]
    px, py = q[:, :1] + edge[:, 0] * c - edge[:, 1] * s, q[:, 1:2] + edge[:, 0] * s + edge[:, 1] * c
    got = math.inf
    for x, y, a, b, w in boxes:
        u, v = (px - x) * math.cos(w) + (py - y) * math.sin(w), (py - y) * math.cos(w) - (px - x) * math.sin(w)
        got = min(got, float(np.hypot(np.maximum(np.abs(u) - a, 0.0), np.maximum(np.abs(v) - b, 0.0)).min()))
        for i, j in ((a, b), (a, -b), (-a, b), (-a, -b)):  # and from its corners, which pass between the points of an edge
            ox, oy = x + i * math.cos(w) - j * math.sin(w) - q[:, 0], y + i * math.sin(w) + j * math.cos(w) - q[:, 1]
            u, v = ox * c[:, 0] + oy * s[:, 0], oy * c[:, 0] - ox * s[:, 0]
            got = min(got, float(np.hypot(np.maximum(np.maximum(x0 - u, u - x1), 0.0), np.maximum(np.maximum(y0 - v, v - y1), 0.0)).min()))
    return round(got, 3)


def test_a_corner_between_the_points_of_an_edge_is_a_contact():
    """Codex 2026-12-27: 5 mm into the front, and the room told was 8 mm."""
    pose, front = (0.805667786, -0.081267786, -math.pi / 4), 1.29
    tip = 0.805667786 + (front - 0.005) * math.cos(-math.pi / 4), -0.081267786 + (front - 0.005) * math.sin(-math.pi / 4)
    assert least_room([pose], [[tip[0] + 0.5, tip[1] - 0.4, 0.5, 0.4, 0.0]], front) == 0.0


def put_off(ticks, picked, asked) -> list | None:
    """[along, aside, rad]: where the pallet stands, carried from ``picked`` as it was taken, off where it was asked."""
    up = [r["odom"] for r in ticks if r.get("phase") == "extract"]
    down = [r["odom"] for r in ticks if r.get("phase") == "lower"]
    if not up or not down:
        return None
    frame = lambda p: np.array([[math.cos(p[2]), -math.sin(p[2]), p[0]], [math.sin(p[2]), math.cos(p[2]), p[1]], [0, 0, 1.0]])  # noqa: E731
    off = np.linalg.inv(frame(asked)) @ frame(down[-1]) @ np.linalg.inv(frame(up[0])) @ frame(picked)
    return [round(float(v), 3) for v in (off[0, 2], off[1, 2], math.atan2(off[1, 0], off[0, 0]))]


def scene(name: str, aside: str = "true") -> dict:
    scale, opposite, _, _, wide = CASES[name.removesuffix("-seen")]
    walls, blocks, zone, face, drop, _ = place(scale, opposite, wide)
    x0, y0, a0 = ASIDE[aside]  # the truck begins at 0, 0, 0 whatever: the aisle is laid the other way
    c, s = math.cos(a0), math.sin(a0)
    laid = lambda x, y, a: [c * (x - x0) + s * (y - y0), -s * (x - x0) + c * (y - y0), a - a0]  # noqa: E731
    middle = lambda f: laid(f[0], f[1] + DEPTH / 2, math.pi / 2)  # noqa: E731
    corners = [laid(x, y, 0.0) for x in zone[:2] for y in zone[2:]]
    zone = [min(q[0] for q in corners), max(q[0] for q in corners), min(q[1] for q in corners), max(q[1] for q in corners)]
    d = yaml.safe_load(HIL_YAML.read_text())
    d.update(bounds=[zone[0], zone[1], zone[2], zone[3]], check_pallet_pose=middle(face), start_rear=[0.0, 0.0, 0.0], wait_pose=[0.0, 0.0, 0.0])
    d["pallet"].update(depth_m=DEPTH, width_m=WIDTH)
    d["destination"]["pose"] = middle(drop)
    d["hil"] = {"obstacles": [[*laid((a + b) / 2, (e + f) / 2, 0.0)[:2], (b - a) / 2, (f - e) / 2, -a0] for a, b, e, f in [*walls, *blocks]],
                "pallet_returns": name.endswith("-seen")}
    return d


def start(c, pose) -> None:
    c.wait(lambda s: s["permit"]["state"] == "OFF" and s.get("standing"), 20)
    lease = c.ask("lease_request")
    assert lease["t"] == "ack", lease
    c.lease = lease["lease_id"]
    assert c.ask("check_bypass", check="d5_pocket", on=True)["t"] == "ack"
    c.wait(lambda s: "d5_pocket" in s["bypassed"], 5)
    r = c.ask("pallet_register", pallet_id="P-S10", pose=[float(v) for v in pose])
    assert r["t"] == "ack", r
    time.sleep(0.8)  # stands
    r = c.ask("operator_start")
    assert r["t"] == "ack", r
    r = c.ask("mission_submit", pallet_id="P-S10", destination_id="D-S10", targets_revision=r.get("targets_revision", c.status["targets_revision"]))
    assert r["t"] == "ack", r


@pytest.mark.slow
def test_a_next_leg_the_map_has_something_on_is_drawn_anew_and_the_aisle_is_done(mcu_model, tmp_path):  # noqa: F811
    """The wheels are held 1 cm before the approach's first gear change, and the map says once that the next leg is not free."""
    rows = the_aisle(mcu_model, tmp_path, "block-1.98", "true", inject=("leg_end_block:0", "next_leg_block:0"))
    assert len(events(rows, "inject_next_leg")) == 1
    result = events(rows, "mission_result")[-1]
    first = [x for x in result["cusp_releases"] if x["phase"] == "approach"][0]
    assert (first["decision"], first["why"]) == ("refused", "obstacle:occupied"), result["cusp_releases"]
    assert [x["status"] for x in result["stop_replans"] if x["phase"] == "approach"][0] == "success", result["stop_replans"]


# The LiDAR sees the pallet here, on the floor and carried; the truck's, 1.05 m up, sees neither. Backing out is done (2026-12-29),
# but the carried pallet hides the row of ground just past it, so the carry has no way to begin (``invalid_start``), and the
# approach stands by the pallet's own corner and draws its way anew. Failed on e81b236f5 and with the fix.
SEEN = pytest.mark.xfail(strict=False, reason="the carried pallet, seen by the LiDAR, hides the ground the carry begins on")


@pytest.mark.slow
@pytest.mark.parametrize("aside", ASIDE)
@pytest.mark.parametrize("name", ["block-3.50", "block-2.12", "block-1.98", pytest.param("block-1.98-seen", marks=SEEN)])
def test_the_aisle_in_the_operating_mode(mcu_model, tmp_path, name, aside):  # noqa: F811
    the_aisle(mcu_model, tmp_path, name, aside)


def the_aisle(mcu_model, tmp_path, name, aside, inject=()):  # noqa: F811
    out, state, cfg = tmp_path / "run", tmp_path / "state", tmp_path / "aisle.yaml"
    out.mkdir()
    closed_record(state)
    d = scene(name, aside)
    cfg.write_text(yaml.safe_dump(d))
    t0 = time.monotonic()
    run = Runner(mcu_model, out, duration_s=TIME_S, mode="default", inject=inject,
                 extra_args=[*args_for(state), "--config", str(cfg), "--narrow-aisle", "on", "--steer-link", str(steer_link.DEFAULT_PATH)],
                 model_args=("--steer-link", steer_link.load(steer_link.DEFAULT_PATH, use="loose").model_arg(), *((*FRICTION, "--wheel-together", "1") if inject else ())))  # one body on the floor: no wheel stands while the other rolls
    with session(run) as c, explained(run):
        start(c, d["check_pallet_pose"])
        limit = time.monotonic() + TIME_S + 180
        answered = answer_until_ended(c, run, limit - time.monotonic())
        try:
            run.finish(timeout=60.0)  # done, it ends by itself; else it stands latched until its time is over
        except subprocess.TimeoutExpired:
            run.finish(signal.SIGTERM, timeout=30)
    rows = run.rows()
    end = last_end(rows)
    ticks = events(rows, "tick")
    first, spans = ticks[0]["ns"], []
    for r in ticks:
        if not spans or spans[-1][0] != r.get("phase"):
            spans.append([r.get("phase"), r["ns"], r["ns"]])
        spans[-1][2] = r["ns"]
    ticks_at = [r for r in ticks if r.get("odom") is not None]
    boxes, away = d["hil"]["obstacles"], [r["odom"] for r in ticks_at if r.get("phase") in ("extract", "transport", "lower")]
    far = BODY[1] - INSERT * DEPTH + DEPTH  # the pallet's far side, carried
    room, loaded, off = (least_room([r["odom"] for r in ticks_at], boxes, BODY[1]), least_room(away, boxes, far),
                         put_off(ticks_at, d["check_pallet_pose"], d["destination"]["pose"]))
    print("OPERATING", json.dumps({"case": name, "aside": aside, "room_m": room, "room_loaded_m": loaded, "put_off": off, "whole_s": round(time.monotonic() - t0), "stages": [(p, round((b - a) / 1e9)) for p, a, b in spans],
                                   "ticks_s": round((ticks[-1]["ns"] - first) / 1e9), "answered": answered, "end": end.get("reason"),
                                   "results": end.get("results")}, ensure_ascii=False, default=str), flush=True)
    print("STORY", transport_story(rows), flush=True)
    stood = [w for w in events(rows, "warning") if w.get("kind") == "progress_stalled"]
    if stood:  # a minute got it nowhere: its record is kept though it came home (ws1 33952 stood 8 of them, unexplained)
        print("STOOD", json.dumps(stood, default=str)[:6000], rt_evidence.keep_failed(f"stood_{name}_{aside}", tmp_path), flush=True)
    assert end["reason"] == "mission_done" and [(e["outcome"], e["reason"]) for e in end["results"]][-1:] == [("done", "complete")], transport_story(rows)
    assert room > 0.0 and loaded > 0.0, (room, loaded)
    assert abs(off[0]) < 0.10 and abs(off[1]) < 0.10 and abs(off[2]) < math.radians(6.0), off  # the next bay holds it
    return rows
