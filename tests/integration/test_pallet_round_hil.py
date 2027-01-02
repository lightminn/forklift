"""tools/hwday/pallet_round.py on the mock truck, the whole round: test_pallet_go_map_hil.py's room, camera and true pose, the
lift as fast as the truck's with a floor that holds its motor, and what the truck did on 2026-12-22 put in: a turn its wheels
do not tell (0.55 m and 9.3 deg off after 8 m), a steering motor that stands short, wheels that stand at a small duty.

Not on it: the pallet's weight and its rubbing on the blades and the floor, the steering's 3 deg jump by itself, the camera's
own trouble with a turned pallet (no recording of one yet). The pallet follows the true pose from raised to set down."""

import asyncio
import json
import math
import os
import re
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
import rt_evidence
import test_goto_drive_hil as hil
from test_goto_drive_hil import (  # noqa: F401
    REPO,
    STALL,
    STIFF,
    _attempt,
    _touched,
    mcu_model,
    run,
)
from test_pallet_go_map_hil import (
    BACK_M,
    ROOM,
    Eye,
    before,
    cleared,
    off,
    on,
    page,
    rolled_a_little,
    seen_from,
    struck,
)
from forklift_core.plant.put_down import UNDER_BLADES_M
from test_pallet_put_hil import DOWN, HELD_A, ON_IT_MOST_A, PRESS_MOST_A, TOUCH, TOUCH_A, UP, on_the_hub, pressed

BEND = 0.0203  # 1/m: 9.3 deg in 8 m
JUMP = 3.3  # deg: the motor's angle in 0.15 s while it drove (record speed_inv of 2026-12-22, MCU 6843.05 s: -15.9 to -19.2)
DROPS = {"beside": (2.0, -1.0, 0.0), "turned": (1.5, -2.0, -90.0), "demo": (7.25, -0.80, 20.0)}  # the face (m, m, deg): mostly backwards; a quarter turn on the way
LIFT = ("--lift-wired-reverse", "1", "--lift-open", f"{UP:.6f}:{DOWN:.6f}:0:{HELD_A}")
# the goal before the pallet (rear axle: m, m, deg), the mark off it (m beyond, m left, deg), the turn the wheels do not tell,
# the drive wheels' friction, the drop place
ROUNDS = {
    "0": ((2.9, -0.5, 0.0), (0.0, 0.0, 0.0), BEND, None, "turned"),
    "0-near": ((0.8, 0.3, 0.0), (0.1, 0.1, 5.0), -BEND, None, "beside"),
    "20-left": ((2.9, 0.9, 20.0), (0.0, 0.0, 0.0), -BEND, None, "turned"),
    "20-right": ((2.9, -0.9, -20.0), (0.0, 0.0, 0.0), BEND, None, "beside"),
    "30-left": ((2.9, 0.0, 30.0), (0.0, 0.0, -12.0), BEND, None, "turned"),
    "30-right": ((2.9, -1.1, -30.0), (0.0, 0.0, 12.0), -BEND, None, "beside"),
    "0-stall": ((2.9, -0.5, 0.0), (0.1, -0.1, 5.0), -BEND, STALL, "beside"),
    "20-left-stall": ((2.9, 0.9, 20.0), (0.0, 0.0, -10.0), BEND, STALL, "turned"),
}


def loaded_room(path, faces, shape):
    """(m, the pose) the least true room to the walls and blocks from raised to carried: the body's rectangle, its front the
    pallet's far side. Told, not judged. None: never carried."""
    if len(faces) < 3:
        return None
    p = np.array([q for t, q in path if faces[1][0] <= t < faces[2][0]], float)
    x0, x1, y0, y1 = hil.BODY[0], max(hil.BODY[1], shape.axle_tip - shape.insert + shape.depth), *hil.BODY[2:]
    c, s = np.cos(p[:, 2])[:, None], np.sin(p[:, 2])[:, None]

    def far(x, y, a0, a1, b0, b1):
        return np.hypot(np.maximum(np.maximum(a0 - x, x - a1), 0.0), np.maximum(np.maximum(b0 - y, y - b1), 0.0)).min(axis=1)

    bx, by = np.array([x0, x1, x1, x0]), np.array([y0, y0, y1, y1])
    px, py, room = p[:, :1] + bx * c - by * s, p[:, 1:2] + bx * s + by * c, np.full(len(p), np.inf)
    for a0, a1, b0, b1 in hil.boxes():  # apart, two rectangles are nearest at a corner of one of them
        dx, dy = np.array([a0, a1, a1, a0]) - p[:, :1], np.array([b0, b0, b1, b1]) - p[:, 1:2]
        room = np.minimum(room, np.minimum(far(px, py, a0, a1, b0, b1), far(dx * c + dy * s, dy * c - dx * s, x0, x1, y0, y1)))
    k = int(np.argmin(room))
    return round(float(room[k]), 3), [round(float(v), 3) for v in p[k]]


def round_(run, base, case, *, calls=(("start",),), then=None, seed=0, jump_deg=0.0, more=(), together=True, room=ROOM, eye=(), zone=hil.ZONE, platforms=(), forks=None, lift=LIFT, kept_blocks=(), time_s=1500.0, trouble=None, through=True):  # noqa: F811
    """One round; ``kept_blocks``: what stands there though on the floor before the pallet; ``calls``: pallet_round.py's, one after the other whatever each gave (the last one's code counts; ``through`` False: none after one that failed); ``eye``: the camera's other errors (``Eye``'s)."""
    goal, wrong, bend, load, drop = case
    face, drop = before(goal), DROPS[drop]
    mark = off(face, *wrong)
    looks, kept = base / "looks", {}
    looks.mkdir(parents=True)
    goes = (drop[0], drop[1], math.radians(drop[2]))

    def drive(port, truth):
        cam = kept["cam"] = Eye(looks, truth, face, **{"noise": 1.0, "seed": seed, "near": (0.0, 0.0, 0.0), **dict(eye)})
        cam.boards = [[*q["pose"], q["depth_m"], q["width_m"], q["surface_m"]] for q in platforms]
        record = base / "a" / "runs" / "one" / "teleop.jsonl"
        cam.forks, cam.lifted = None if forks is None else forks(record), Forks(record)
        threading.Thread(target=cam.loop, daemon=True).start()
        if trouble is None or "--ready" not in calls[0]:  # else the round's own first stage does, with the link gone in it
            asyncio.run(rolled_a_little(port))
        kept["began"] = truth.now()
        where = ["--port", str(port), "--repo", str(REPO), "--looks", str(looks), "--runs-dir", str(base / "a" / "runs"), "--log-dir",
                 str(base / "logs")]
        first = ["--pallet", str(mark[0]), str(mark[1]), str(math.degrees(mark[2])), "--drop", *map(str, drop)]
        argvs = [[sys.executable, str(REPO / "tools/hwday/pallet_round.py"), c[0], *(first if c[0] == "start" else ()), *c[1:], *where] for c in calls]
        script = f"import subprocess, sys\nfor a in {argvs!r}:\n    code = subprocess.run(a).returncode\n    if code and not {through}: break\nsys.exit(code)"
        p = subprocess.Popen([sys.executable, "-u", "-c", script], stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)

        def pallet():  # with the truck from raised to about to be lowered, in each round of ``calls``
            rel, before_, up = None, 0, False
            lowerings = lambda: sum(f.read_bytes().count(b'"e": "lower"') for f in (base / "logs").glob("*_pallet_put_*.jsonl"))  # noqa: E731
            while p.poll() is None:
                try:
                    done = json.loads((looks / "round.json").read_text())["done"]
                except (OSError, ValueError):
                    done = []
                up = up and "lift" in done
                if "lift" in done and not up:
                    up = True
                    rel = seen_from(truth.now(), cam.faces[-1][1])
                    cam.place(None)
                    before_ = lowerings()
                if "carry" in done and cam.faces[-1][1] is None and lowerings() > before_:
                    cam.place(on(truth.now(), rel))
                time.sleep(0.02)
        threading.Thread(target=pallet, daemon=True).start()
        if then is not None:
            kit = SimpleNamespace(p=p, looks=looks, logs=base / "logs", cam=cam, truth=truth, port=port, base=base, at=None)
            kept["kit"] = kit
            threading.Thread(target=then, args=(kit,), daemon=True).start()
        return p

    with pytest.MonkeyPatch.context() as mp:
        mp.setattr(hil, "BLOCKS", [*cleared(face, mark, goes, room=room), *kept_blocks])
        mp.setattr(hil, "ZONE", zone)
        mp.setattr(hil.tb, "open_press_board", lambda product: True)
        try:
            a = _attempt(run, base / "a", drive=drive, friction=STIFF, view="measured", real=True, load=load, bend=bend, time_s=time_s, zone=zone, platforms=platforms, trouble=trouble,
                         lift=(*lift, "--axis-push-steer-rad", f"{math.radians(jump_deg):.5f}", *(("--wheel-together", "1") if load and together else ()), *more))
        finally:
            if "cam" in kept:
                kept["cam"].ends.set()
        touched, cam = _touched(a["truth_path"]), kept["cam"]
        room_loaded = loaded_room(a["truth_path"], cam.faces, cam.shape)
    with open(base / "logs" / "goto_goals.jsonl", "a") as f:  # each move over the map, its searches and legs: kept with the round's logs
        for p in sorted((base / "a").rglob("goto_drive.json")):
            f.writelines(json.dumps(g, default=str) + "\n" for g in (json.loads(p.read_text()).get("goto") or {}).get("goals") or ())
    state = json.loads((looks / "round.json").read_text())
    hit, last = struck(a["truth_path"], cam.faces, cam.shape), cam.faces[-1][1]
    put = None if len(cam.faces) < 3 or last is None else seen_from(goes, last)  # None: never put down
    away = None if last is None else cam.shape.tip(seen_from(last, a["truth"]))
    home = seen_from(kept["began"], a["truth"])
    # asked for on a platform of the map: judged by the one that stands there, as far off as it is from where it was drawn
    drawn = put and next((q["pose"] for q in platforms if past_edge_m([*q["pose"], q["depth_m"], q["width_m"]], on(goes, (cam.shape.depth / 2, 0.0, 0.0)), None) <= 0.0), None)
    real = drawn and (cam.platform or min(cam.boards, key=lambda b: math.dist(b[:2], drawn[:2])))
    edge, drawn_off = (past_edge_m(real, last, cam.shape), [math.dist(real[:2], drawn[:2]), abs(math.degrees(math.remainder(real[2] - drawn[2], 2 * math.pi)))]) if drawn else (None, [0.0, 0.0])
    evidence = {"done": state["done"], "tries": [(t["stage"], t["s"], t["code"]) for t in state["tries"]], "put_off": put, "past_edge_m": edge, "drawn_off": drawn_off, "tips_away_m": away, "home_off": home, "room_loaded": room_loaded,
                "stood": stood(a["truth_path"], state["tries"]), "touched": touched or hit, "looks": cam.asked, "why": [x for x in a["page"]["out"].splitlines() if "중단" in x],
                # the loop's cycles over 60 ms late [s after the last look was asked for, ms], and what the process stood still for itself
                "late": [[since(cam.at, x["ns"] / 1e9), round(x["gap_ms"] or 0.0), x["ms"]] for x in a["slow"] if (x["gap_ms"] or 0.0) > 60.0][:20],
                "gc": [[since(cam.at, t), g, ms, name] for g, ms, name, t in a["gc"] if ms > 20.0][:20]}
    rt_evidence._line({"pallet_round": a["page"]["code"]}, evidence)
    print(a["page"]["out"])
    print("ROUND", json.dumps(evidence, ensure_ascii=False, default=str), flush=True)
    evidence["kit"] = kept.get("kit")
    return a, cam, evidence


def past_edge_m(board, face, shape):
    """How far the pallet's corners are past the edges of the platform as it stands ([x, y, rad, depth, width, ...]), its face at ``face``;
    ``shape`` None: that point alone."""
    far = -math.inf
    for a, b in [(0.0, 0.0)] if shape is None else [(u, v) for u in (0.0, shape.depth) for v in (-shape.width / 2, shape.width / 2)]:
        u, v, _ = seen_from(board[:3], on(face, (a, b, 0.0)))
        far = max(far, abs(u) - board[3] / 2, abs(v) - board[4] / 2)
    return far


def stood(path, tries):
    """{stage: [s it stood in all, the longest at once]} of a round's tries, stands of under 2 s left out. Told, not judged."""
    lag, stands, k = time.time() - time.monotonic(), [], 0
    for i, (t, q) in enumerate(path):
        t0, p = path[k]
        if math.hypot(q[0] - p[0], q[1] - p[1]) > 0.003 or abs(q[2] - p[2]) > math.radians(0.3) or i == len(path) - 1:
            if t - t0 > 2.0:
                stands.append((t0 + lag, t + lag))
            k = i
    out = {}
    for w in tries:
        for a, b in stands:
            both = min(b, w["at"] + w["s"]) - max(a, w["at"])
            if both > 0.0:
                q = out.setdefault(w["stage"], [0.0, 0.0])
                q[:] = round(q[0] + both, 1), round(max(q[1], both), 1)
    return out


def since(times, t):
    return round(t - max((x for x in times if x <= t), default=math.inf), 2) if any(x <= t for x in times) else None


def stages(k):
    """The round's stages done, by its own file: none before it is there, or while it is being written."""
    try:
        return json.loads((k.looks / "round.json").read_text()).get("done", ())
    except (OSError, ValueError):
        return ()


def judge(a, cam, ev):
    assert ev["touched"] is None and a["page"]["code"] == 0, ev
    assert ev["done"][-1] == "home", ev
    assert ev["past_edge_m"] is None or ev["past_edge_m"] <= 0.05, ev  # put on a platform: on it as it stands, wherever it was drawn (lead 2027-01-01)
    # the pallet where it was to go, as much farther as its platform is from where it was drawn; the truck where it began
    for (x, y, w), (far, turned) in ((ev["put_off"], ev["drawn_off"]), (ev["home_off"], (0.0, 0.0))):
        assert math.hypot(x, y) < 0.35 + far and abs(math.degrees(w)) < 12.0 + turned, ev
    assert not a["r"].b.arbiter.armed and a["r"].b.arbiter.lease is None


@pytest.mark.slow
@pytest.mark.parametrize("name", ROUNDS)
def test_round(run, tmp_path, name):  # noqa: F811
    judge(*round_(run, tmp_path, ROUNDS[name], seed=int(os.environ.get("ROUND_SEED", "0"))))


@pytest.mark.slow
def test_the_buttons_round_readies_itself(run, tmp_path):  # noqa: F811
    """As the console hub begins it: the camera sees no floor, so the forks are lowered on what holds them first."""
    a, cam, ev = round_(run, tmp_path, ROUNDS["0-near"], calls=(("start", "--ready"),))
    judge(a, cam, ev)
    assert ev["done"][0] == "ready" and "바닥이 안 보여" in a["page"]["out"], ev


# the demonstration's places (2026-12-23, from the rear axle where the round begins): the face at (4.19, -1.50, -25 deg), down at
# (7.25, -0.80, 20 deg) and back to (0, 0, 0), in a hall 12 m long ahead with a wall 2.95 m to the right; the mark off the pallet
DEMO_FACE = (4.19, -1.50, math.radians(-25.0))
DEMO_WALLS = [(-6.0, 12.0, 5.0, 5.4), (-6.0, 12.0, -3.35, -2.95), (11.6, 12.0, -2.95, 5.0), (-6.4, -6.0, -2.95, 5.0)]
DEMO_BLOCKS = [(2.5, 3.5, 3.5, 4.5), (-2.5, -1.9, 2.5, 3.3), (-6.0, -5.2, 0.8, 2.8), (9.0, 9.6, 3.6, 4.4)]
DEMO = {"a": ((0.0, 0.0, 0.0), BEND, None, 71), "b": ((0.03, 0.03, 3.0), -BEND, None, 72), "stall": ((0.0, 0.03, -2.0), BEND, STALL, 73),
        "off+": ((0.05, 0.14, 10.0), BEND, None, 74), "off-": ((-0.05, -0.14, -10.0), -BEND, None, 75)}  # put down 15 cm and 10 deg off its place


@pytest.mark.slow
@pytest.mark.parametrize("name", DEMO)
def test_the_demonstrations_round(run, tmp_path, name, monkeypatch):  # noqa: F811
    by, bend, load, seed = DEMO[name]
    monkeypatch.setattr(hil.bscan_t, "WALLS", DEMO_WALLS)
    x, y, w = on(off(DEMO_FACE, *(-v for v in by)), (-BACK_M, 0.0, 0.0))  # the pallet is off, the mark where it was to stand
    judge(*round_(run, tmp_path, ((x, y, math.degrees(w)), by, bend, load, "demo"), seed=seed, zone=[-5.9, 11.5, -2.9, 4.9], room=DEMO_BLOCKS))


class Forks:
    """The forks' true height: the model board's axis log (its 1 ms ticks; ``at``: host monotonic s, m)."""

    def __init__(self, record):
        self.log, self.at, self.high, self.off = Path(record).parents[2] / "axis.log", [], 0.0, 0
        self.guard = threading.Lock()

    def __call__(self):
        if not self.log.exists():
            return 0.0  # no board yet
        with self.guard, open(self.log, "rb") as f:
            f.seek(self.off)
            *whole, rest = f.read().split(b"\n")
            self.off = f.tell() - len(rest)
            self.at += [(int(m[7]) / 1e9, float(m[3])) for m in (x.split() for x in whole) if len(m) >= 10]
            self.high = self.at[-1][1] if self.at else 0.0
            return self.high


@pytest.mark.slow
@pytest.mark.parametrize("high, fast, slack_ms, marked", [(0.05, 1.1, 320, 0.0), (0.12, 1.1, 320, 0.0), (0.12, 1.2, 320, 0.0), (0.18, 0.9, 320, 0.0), (0.05, 1.1, 0, 0.0),
                                                          (0.12, 1.0, 320, -0.15)])
def test_a_pallet_on_a_platform_is_picked_up_from_it_and_put_down_on_the_floor(run, tmp_path, high, fast, slack_ms, marked):  # noqa: F811
    """``marked``: so far (m) before its face it was marked: it comes off the platform as far as where it was read asks for. ``slack_ms``: what the forks wind off before they leave the floor (0: none left, so they are pressed 2 cm too high). The lift a tenth faster or slower than its table (at 20 % faster the count mostly has over 1.25 cm left at the end of the way down): the camera brings the forks over the platform, and the pallet comes down past its edge."""
    case, lip = (ROUNDS["0"][0], marked if isinstance(marked, tuple) else (marked, 0.0, 0.0), *ROUNDS["0"][2:]), 0.05
    face = before(case[0])
    x, y, w = on(face, (0.5 / 2 - lip, 0.0, 0.0))
    platform, kept = {"id": "p1", "pose": [x, y, w], "depth_m": 0.5, "width_m": 0.7, "surface_m": high}, []

    def forks(record):
        kept.append(Forks(record))
        return kept[0]

    a, cam, ev = round_(run, tmp_path, case, platforms=[platform], forks=forks,
                        lift=("--lift-wired-reverse", "1", "--lift-open", f"{UP * fast:.6f}:{DOWN * fast:.6f}:0:{HELD_A}:{slack_ms}"))
    kept[0]()
    path = [json.loads(q) for f in sorted((tmp_path / "logs").glob("*_pallet_go_*.jsonl")) for q in f.read_text().splitlines()]
    print("PLATFORM", json.dumps({"high": high, "fast": fast, "taps": [(m["way"], round(m["m"], 4)) for m in path if m["e"] == "lift_tap"],
                                  "over_mm": [None if m["over_m"] is None else round(m["over_m"] * 1000, 1) for m in path if m["e"] == "raised"],
                                  "highest_m": round(max(h for _, h in kept[0].at), 3), "at_the_end_m": round(kept[0].high, 3)}), flush=True)
    judge(a, cam, ev)
    # the blades in the pallet's hole as they went in, the pallet over the platform's edge while any of it is above it, and off the floor on its way
    (_, face0), (t_up, _), (t_down, _) = cam.faces[:3]
    heights, sh, least, inside = np.array(kept[0].at), cam.shape, math.inf, []
    rel = None
    for t, q in a["truth_path"]:
        h = float(heights[max(0, np.searchsorted(heights[:, 0], t) - 1), 1])
        own = seen_from(face0, q)
        if t < t_up:
            if 0.0 < -sh.tip(own) and abs(own[1]) < 0.3:
                inside.append(h - high)
            rel = own
        elif t < t_down:
            c, s = math.cos(own[2] - rel[2]), math.sin(own[2] - rel[2])
            moved = [(own[0] + (u - rel[0]) * c - (v - rel[1]) * s, own[1] + (u - rel[0]) * s + (v - rel[1]) * c)
                     for u in np.linspace(0.0, sh.depth, 7) for v in np.linspace(-sh.width / 2, sh.width / 2, 9)]
            over_it = any(-lip <= x_ <= 0.5 - lip and abs(y_) <= 0.35 for x_, y_ in moved)
            least = min(least, h - (high if over_it else 0.0))
    print("CLEARANCES", json.dumps({"in_the_hole_mm": [round(min(inside) * 1000, 1), round(max(inside[:max(1, len(inside) // 2)]) * 1000, 1)],
                                    "least_under_the_pallet_mm": round(least * 1000, 1)}), flush=True)
    # the camera tells the forks' height to 2 to 3 mm: so near the platform's top the blades may graze it
    assert -0.003 < min(inside) and max(inside[:max(1, len(inside) // 2)]) < 0.0125 and least > 0.005
    assert ev["done"] == ["goto", "raise", "in", "lift", "clear", "carry", "down", "home"], ev
    over = [m["over_m"] for m in path if m["e"] == "raised" and m["over_m"] is not None][-1]
    assert -0.003 < over < 0.012 and kept[0].high < 0.01
    left = float(a["page"]["out"].split("끝까지 내려옴 (세어 온 높이 ")[-1].split()[0])  # cm, the presses before scatter it: 1.2 to 1.5 at 20 % fast
    assert left <= 1.3 or "다 내려온 것으로 보고 이어 갑니다" in a["page"]["out"], ev


@pytest.mark.slow
@pytest.mark.parametrize("ends", [True, False], ids=["then-read", "never-read"])
def test_a_pallet_on_a_platform_not_read_is_gone_to_once_more_with_the_forks_down(run, tmp_path, ends):  # noqa: F811
    """Not read before the forks were up and down again, or never. They go over the platform's edge nowhere but above it."""
    case, lip, high = ROUNDS["0"], 0.05, 0.10
    face = before(case[0])
    x, y, w = on(face, (0.5 / 2 - lip, 0.0, 0.0))
    platform, kept = {"id": "p1", "pose": [x, y, w], "depth_m": 0.5, "width_m": 0.7, "surface_m": high}, []

    def forks(record):
        kept.append(Forks(record))
        return kept[0]

    class Refused:
        def __contains__(self, k):
            up = next((n for n, (_, h) in enumerate(kept[0].at) if h > high), None)
            return not ends or up is None or min(h for _, h in kept[0].at[up:]) > 0.01

    a, cam, ev = round_(run, tmp_path, case, platforms=[platform], forks=forks, eye={"refuse": Refused()},
                        lift=("--lift-wired-reverse", "1", "--lift-open", f"{UP:.6f}:{DOWN:.6f}:0:{HELD_A}:320"))
    kept[0]()
    out, heights, sh = a["page"]["out"], np.array(kept[0].at), cam.shape
    up = heights[next(n for n, (_, h) in enumerate(heights) if h > high), 0]
    until = cam.faces[1][0] if len(cam.faces) > 1 else math.inf  # raised with the pallet: another's test
    over = [float(heights[max(0, np.searchsorted(heights[:, 0], t) - 1), 1]) - high for t, q in a["truth_path"]
            if t < until and -0.4 < sh.nearer_tip(seen_from(face, q)) < lip]
    low = float(min(h for t, h in heights if up < t < until))
    print("AGAIN", json.dumps({"ends": ends, "least_over_the_platform_mm": round(min(over) * 1000, 1) if over else None, "lowest_between_m": round(low, 3),
                               "tries": ev["tries"], "forks_at_the_end_m": round(kept[0].high, 3)}, default=str), flush=True)
    assert low < 0.01, ev  # they were let down before it was gone to again
    assert out.count("앞자리로 다시 가서 봅니다") == 1 and all(q > 0.0 for q in over), ev
    assert [t[0] for t in ev["tries"]][:6] == ["goto", "raise", "in", "ready", "goto", "raise"], ev
    if ends:
        return judge(a, cam, ev)
    assert ev["touched"] is None and ev["done"] == ["ready", "goto", "raise"] and a["page"]["code"] == 5 and kept[0].high > high, ev


@pytest.mark.slow
@pytest.mark.parametrize("why", ["held", "from_back", "never"])
def test_forks_not_at_the_platforms_height_end_the_round_only_where_they_do_not_move(run, tmp_path, why):  # noqa: F811
    """``held``: something stops the lift 1.2 cm under the height, its motor held there. Else the camera sees no platform before the truck has gone a
    little back, or not at all: the round is gone on with."""
    case, lip, high = ROUNDS["0"], 0.05, 0.12
    x, y, w = on(before(case[0]), (0.5 / 2 - lip, 0.0, 0.0))
    platform, kept = {"id": "p1", "pose": [x, y, w], "depth_m": 0.5, "width_m": 0.7, "surface_m": high}, []
    logs = tmp_path / "logs"

    def forks(record):
        f = Forks(record)
        kept.append(f)
        if why == "held":
            return f

        def told():  # far off any height asked for: nothing told
            back = [m["m"] for g in logs.glob("*_pallet_go_*.jsonl") for m in map(json.loads, g.read_text().splitlines()) if m["e"] == "shift"][:1]
            return f() if why == "from_back" and back and back[0] <= -0.1 else f() + 1.0

        return told

    a, cam, ev = round_(run, tmp_path, case, platforms=[platform], forks=forks,
                        lift=("--lift-wired-reverse", "1", "--lift-open", f"{UP:.6f}:{DOWN:.6f}:0:{HELD_A}:320", *(("--lift-top", "0.114") if why == "held" else ())))
    path = [json.loads(q) for f in sorted(logs.glob("*_pallet_go_*.jsonl")) for q in f.read_text().splitlines()]
    print("HEIGHT", json.dumps({"why": why, "taps": [(m["way"], round(m["m"], 4), round(m["press_s"], 2)) for m in path if m["e"] == "lift_tap"],
                                "over_mm": [None if m["over_m"] is None else round(m["over_m"] * 1000, 1) for m in path if m["e"] == "raised"],
                                "shifts": [m["m"] for m in path if m["e"] == "shift"], "stuck": [m for m in path if m["e"] == "lift_stuck"]}), flush=True)
    if why == "held":
        assert a["page"]["code"] != 0 and "raise" not in ev["done"] and ev["touched"] is None, ev
        assert "포크가 안 움직임" in ev["why"][-1] and "이어 가기" in a["page"]["out"] and [m for m in path if m["e"] == "lift_stuck"][0]["current_ma"] >= 3000, ev
        return
    judge(a, cam, ev)
    said = [m["over_m"] if m["e"] == "raised" else "back" if m["m"] <= -0.1 else "on" for m in path if m["e"] in ("raised", "shift")]
    assert ev["done"] == ["goto", "raise", "in", "lift", "clear", "carry", "down", "home"] and said.count("back") == 1, (ev, said)
    if why == "from_back":  # back first, then the height seen
        assert said[said.index("back") + 1] is not None, said


@pytest.mark.slow
@pytest.mark.parametrize("sees", [False, True])
@pytest.mark.parametrize("drawn, real, fast, moved", [
    (0.12, 0.12, 1.1, None), (0.17, 0.17, 0.9, None), (0.12, 0.09, 1.0, None), (0.08, 0.10, 1.0, None),
    (0.03, 0.03, 1.0, (0.10, 0.05, -3.5)), (0.03, 0.03, 1.0, (-0.08, -0.12, 5.0))])
def test_a_pallet_is_put_down_on_a_platform(run, tmp_path, drawn, real, fast, moved, sees, cuts=None, by_hand=None):  # noqa: F811
    """Up before it, straight in, down until the lift's current says it stands, off it and out, and the forks to the floor: also with the
    platform 3 cm lower or 2 cm higher than it is drawn. ``moved``: it stands so far (m on, m left, deg) from where it is drawn, and the
    camera sees it, as on 2026-12-29; without it the camera sees none, and the one on the map is gone by: the camera measured it once.
    ``by_hand``: drawn by hand all the same; the round asks then, and goes on as it is pressed."""
    by_hand = moved is not None if by_hand is None else by_hand
    lip, case, there = 0.05, ROUNDS["0-near"], tmp_path / "under_the_forks"
    drop = DROPS[case[4]]
    x, y, w = on((drop[0], drop[1], math.radians(drop[2])), (0.5 / 2 - lip, 0.0, 0.0))
    platform = {"id": "p1", "pose": [x, y, w], "depth_m": 0.5, "width_m": 0.7, "surface_m": drawn, **({} if by_hand else {"measured": True})}
    if moved is not None:
        x, y, w = on((x, y, w), (moved[0], moved[1], math.radians(moved[2])))

    def over(q, ahead):
        u, v, _ = seen_from((x, y, w), on(q, (ahead, 0.0, 0.0)))
        return abs(u) <= 0.25 and abs(v) <= 0.35

    def surface(kit):
        kit.cam.boards = [[x, y, w, 0.5, 0.7, real]]  # as it really stands, for the pictures drawn (FK_LOOKS)
        if moved is not None:
            kit.cam.platform = [x, y, w, 0.5, 0.7, real]
        while kit.p.poll() is None:
            here = over(kit.truth.now(), kit.cam.shape.axle_tip)
            if here != there.exists():
                there.touch() if here else there.unlink()
            time.sleep(0.01)

    def forks(record):  # ``sees``: the camera tells how high over the platform's top they are, near over it, else nothing
        f = Forks(record)
        f.platform_m = real
        return f

    asks = by_hand and moved is None
    a, cam, ev = round_(run, tmp_path, case, platforms=[platform], then=surface, forks=forks if sees else None, trouble=cuts, calls=(("start",), ("next",)) if asks else (("start",),),
                        lift=("--lift-wired-reverse", "1", "--lift-open", f"{UP * fast:.6f}:{DOWN * fast:.6f}:0:{TOUCH_A}", *TOUCH, "--lift-platform", f"{real - UNDER_BLADES_M:.4f}:{there}"))
    path = [json.loads(q) for f in sorted((tmp_path / "logs").glob("*_pallet_put_*.jsonl")) for q in f.read_text().splitlines()]
    rows = np.array([[float(f[7]) / 1e9, float(f[3])] for f in (x_.split() for x_ in kept_axis(tmp_path).read_text().splitlines()) if len(f) >= 10])
    down = next(m["mono_ns"] / 1e9 for m in path if m["e"] == "lower")
    felt = next(m["mono_ns"] / 1e9 for m in path if m["e"] == "on_platform")
    poses = [(t, q) for t, q in a["truth_path"] if over(q, cam.shape.axle_tip)]
    high = np.interp([t for t, _ in poses], rows[:, 0], rows[:, 1])
    going_in = [h for (t, _), h in zip(poses, high, strict=True) if t < down]
    out = [h for (t, _), h in zip(poses, high, strict=True) if t > felt + 1.0]
    # the drive there alone: the one home is written by the same program
    spots = [m["snap"].get("reason") for m in path if m["e"] == "snap" and m["mono_ns"] / 1e9 < down]
    states = [json.loads(q) for q in next((tmp_path / "a" / "runs").glob("*/teleop.jsonl")).read_bytes().split(b"\n") if b'"t": "state"' in q and q.endswith(b"}")]
    lift = [m for m in states if m["duty_e4"][3] and m["host_ns"] / 1e9 > down]
    press = {"on_it": pressed([m for m in lift if m["host_ns"] / 1e9 <= felt]), "to_the_end": pressed([m for m in lift if m["host_ns"] / 1e9 > felt + 1.0])}
    print("PUT_ON", json.dumps({"drawn": drawn, "press": press, "real": real, "fast": fast, "in_least_mm": round((min(going_in) - real) * 1000, 1),
                                "out_mm": [round((min(out) - real) * 1000, 1), round((max(out) - real) * 1000, 1)], "end_mm": round(rows[-1, 1] * 1000, 1),
                                "put_off": ev["put_off"], "moved": spots,
                                "on_it": seen_from((x, y, w), cam.faces[-1][1]),
                                "said": [m for m in path if m["e"] in ("on_platform", "over_platform", "platform_look")]}), flush=True)
    judge(a, cam, ev)
    assert ("손으로 그린 플랫폼이 카메라에 안 보임" in a["page"]["out"]) is asks, ev
    if sees and real <= drawn:  # stopped over it: never pressed on at all
        assert press["on_it"]["top_a"] <= 1.2, press
    # what presses on a platform lifts the truck's front: the truck's own record ends at 1.6 to 1.7 A by the rule; at the rail's end 3.5 to 3.7
    assert press["on_it"]["top_a"] <= ON_IT_MOST_A and press["to_the_end"]["top_a"] <= PRESS_MOST_A, press
    assert ev["done"] == ["goto", "in", "lift", "carry", "down", "home"], ev
    assert min(going_in) > real + 0.0125  # the pallet's own underside clear of the edge
    assert real - 0.003 < min(out) and max(out) < real + 0.0125 and rows[-1, 1] < 0.01  # off the platform, the pallet not lifted, and on the floor at the end
    u, v, turn = seen_from((x, y, w), cam.faces[-1][1])  # the face on it as it really stands: 5 cm past its edge, or 7 cm
    # aside of its middle: judged by the pallet's own corners, for the truck lines up anew only where they would hang over
    corners = [(u + a_ * math.cos(turn) - b_ * math.sin(turn), v + a_ * math.sin(turn) + b_ * math.cos(turn))
               for a_ in (0.0, cam.shape.depth) for b_ in (-cam.shape.width / 2, cam.shape.width / 2)]
    hangs = max(max(abs(p_) - 0.25, abs(q_) - 0.35) for p_, q_ in corners)
    print("HANGS_OVER_MM", round(hangs * 1000, 1), flush=True)
    far = moved is not None and (math.hypot(*moved[:2]) > 0.15 or abs(moved[2]) > 5.0)  # as far off as a person may draw it: on it is what is asked
    assert far or -0.25 + 0.02 < u < -0.25 + 0.10 and abs(math.degrees(turn)) < 6.0 and hangs < 0.03, (u, v, turn, hangs)  # its place not seen (``sees``: its height alone): gone in from 30 cm farther back, 3 deg askew is 10 cm aside
    anew = a["page"]["out"].count("그 자리에 맞춰 다시 섭니다")  # each said, and for 7 cm aside or the pallet over the edge alone
    assert anew <= 2, anew
    # lined up anew before one seen elsewhere, twice at most; back once to look again for one not seen, and there from where the round is gone on with
    # far off, the place before it may be taken by what stands there: the nearest free one
    assert set(spots) <= {"as_clicked", *(("moved",) if far else ())} and len(spots) <= (3 if moved is not None or asks else 2) + anew, (spots, anew)


@pytest.mark.slow
def test_a_platform_drawn_by_hand_and_not_seen_is_put_on_when_a_person_says_so(run, tmp_path):  # noqa: F811
    test_a_pallet_is_put_down_on_a_platform(run, tmp_path, 0.05, 0.05, 1.0, None, False, by_hand=True)


BOARD = (2.36, 0.12, math.radians(11.0))  # the middle of its front edge on 2026-12-29: 0.80 m wide, 0.94 m deep, 3 cm high
DROPS |= {"on_the_board": (2.41, 0.13, 11.0), "by_the_board": (2.48, -0.80, -2.5)}


@pytest.mark.slow
@pytest.mark.parametrize("unseen", [["back"], []], ids=["far_end_unseen", "all_seen"])
@pytest.mark.parametrize("way", ["onto", "off"])
def test_the_truck_days_board_measured_from_its_front_alone_is_put_on_and_picked_off(run, tmp_path, way, unseen):  # noqa: F811
    """The two rounds of 2026-12-29, from the floor beside the board onto it and back. Its far end not seen it is drawn as deep as it is wide, and
    ways over the map keep 0.8 m more off behind it: that takes neither the way before it nor the place on it. ``all_seen``: beside it, for the ways."""
    lip, there, high = 0.05, tmp_path / "under_the_forks", 0.03
    face = {"onto": (2.41, -0.84, math.radians(-4.4)), "off": on(BOARD, (lip, 0.0, 0.0))}[way]
    x, y, w = on(face, (-BACK_M, 0.0, 0.0))
    case = ((x, y, math.degrees(w)), (0.0, 0.0, 0.0), BEND, None, {"onto": "on_the_board", "off": "by_the_board"}[way])
    deep = 0.80 if unseen else 0.94
    x, y, w = on(BOARD, (deep / 2, 0.0, 0.0))
    platform = {"id": "p1", "pose": [x, y, w], "depth_m": deep, "width_m": 0.80, "surface_m": high, **({"unseen": unseen} if unseen else {})}
    real = on(BOARD, (0.47, 0.0, 0.0))

    def surface(kit):
        if way == "onto":
            kit.cam.platform = [*real, 0.94, 0.80, high]
        while kit.p.poll() is None:
            u, v, _ = seen_from(real, on(kit.truth.now(), (kit.cam.shape.axle_tip, 0.0, 0.0)))
            here = abs(u) <= 0.47 and abs(v) <= 0.40
            if here != there.exists():
                there.touch() if here else there.unlink()
            time.sleep(0.01)

    def forks(record):
        f = Forks(record)
        f.platform_m = high
        return f

    lift = {"onto": ("--lift-open", f"{UP:.6f}:{DOWN:.6f}:0:{TOUCH_A}", *TOUCH, "--lift-platform", f"{high - UNDER_BLADES_M:.4f}:{there}"),
            "off": ("--lift-open", f"{UP:.6f}:{DOWN:.6f}:0:{HELD_A}:320")}[way]
    a, cam, ev = round_(run, tmp_path, case, platforms=[platform], then=surface, forks=forks, lift=("--lift-wired-reverse", "1", *lift))
    rows = [json.loads(q) for f in sorted((tmp_path / "logs").glob("*.jsonl")) for q in f.read_text().splitlines()]
    snaps = [(m["snap"].get("reason"), m["snap"].get("moved_m"), m["snap"].get("length_m")) for m in rows if m.get("e") == "snap"]
    path = np.array([q[:2] for _, q in a["truth_path"]])
    print("BOARD", json.dumps({"way": way, "unseen": unseen, "snaps": snaps, "driven_m": round(float(np.hypot(*np.diff(path, axis=0).T).sum()), 2),
                               "tries": ev["tries"], "s": round(sum(t[1] for t in ev["tries"]), 1), "put_off": ev["put_off"]}), flush=True)
    judge(a, cam, ev)
    assert ev["done"] == (["goto", "in", "lift", "carry", "down", "home"] if way == "onto" else ["goto", "raise", "in", "lift", "clear", "carry", "down", "home"]), ev
    assert all(moved <= 0.25 for _, moved, _ in snaps), snaps  # the drop beside the board went 0.20 m aside on the day too


def kept_axis(base):
    return next(iter(base.rglob("axis.log")))


# the truck stands before the pallet to begin with (the lens 0.8 and 1.4 m off): the goal the drive over the map would have had. The
# face's middle is 0.24 m beside the lens's axis at 0.8 m, 0.22 on the truck; at 0.48 (until 2026-12-23) no camera has it in the picture
HERE = {"near-20": ((-0.51, 0.60, -20.0), (0.0, 0.0, 15.0), BEND, None, "beside"), "far-0": ((0.05, 0.08, 4.0), (0.1, 0.1, 0.0), -BEND, None, "beside")}


@pytest.mark.slow
@pytest.mark.parametrize("name", HERE)
def test_a_pallet_it_stands_before_already_is_not_driven_to(run, tmp_path, name):  # noqa: F811
    """2026-12-23: turned by 23 deg, 0.4 m before the tips, no way over the map to 1.5 m before it."""
    a, cam, ev = round_(run, tmp_path, HERE[name], seed=61)
    out = a["page"]["out"]
    assert "지도로 가지 않고 바로 맞춥니다" in out and out.count("3 ...") == 1, out[:3000]
    assert out.split("=== carry")[0].count("이동: driving") == 0, out[:3000]
    judge(a, cam, ev)


# the assignment's cases C and D (its slides 10 and 11): the pallet's face this near before the tips (m), the truck 0.45 m aside of
# its line; D: something high behind the body too, this far off, and beside the pallet's line, 0.55 m off the body standing on it
CLOSE_ASIDE_M, SIDE_M = 0.45, 0.55
CLOSE = {"c-10": (0.10, None), "c-20": (0.20, None), "c-40": (0.40, None), "d-075": (0.20, 0.75), "d-100": (0.20, 1.00),
         "d-130": (0.20, 1.30)}


def behind_and_beside(gap_m, back_m):
    """The two of slide 11, about the truck where it begins, (0, 0, 0)."""
    x, y, face = -0.17 - back_m, CLOSE_ASIDE_M + 0.36 + SIDE_M, 1.29 + gap_m
    return [(x - 0.4, x, -1.2, y), (x, face - 0.25, y, y + 0.4)]


# not run: the operating mode does these since #1270 and #1271, the round tool does not yet (left for last on 2026-12-26). Its drive
# to the pallet finds no way from so near and ends ``no_path`` after 300 s
@pytest.mark.slow
@pytest.mark.xfail(reason="the round tool has no way in from too close yet", run=False)
@pytest.mark.parametrize("name", CLOSE)
def test_a_pallet_too_close_to_go_in(run, tmp_path, name):  # noqa: F811
    gap, back = CLOSE[name]
    goal = (1.29 + gap - BACK_M, CLOSE_ASIDE_M, 0.0)
    judge(*round_(run, tmp_path, (goal, (0.0, 0.0, 0.0), BEND, None, "beside"), seed=71,
                  kept_blocks=() if back is None else behind_and_beside(gap, back)))


# what is to be driven first on the truck, from other places and with other noise: (round, its goal moved by m, m, deg, seed).
# The tips stand 2.0 to 4.2 m before the face at the start. ("0-4m" stood 0.3 m farther on until 2026-12-23: the loaded truck's
# front 11 cm from the zone's edge, where 10 are asked, and believed 2 cm on it had no way from where it stood; "stall-c" too, seen
# on 2026-12-24 when its raise no longer ended the round)
AGAIN = {"0-2m": ("0-near", (0.0, -0.4, 3.0), 11), "0-3m": ("0", (-1.0, 0.3, -4.0), 12), "0-4m": ("0", (-0.2, 0.2, 2.0), 13),
         "30-a": ("30-right", (-0.3, 0.2, 3.0), 21), "30-b": ("30-right", (0.1, 0.1, -3.0), 22), "30-c": ("30-left", (-0.2, 0.2, -2.0), 23),
         "stall-a": ("0-stall", (-0.9, 0.2, 3.0), 31), "stall-b": ("0-stall", (-0.4, -0.2, -3.0), 32), "stall-c": ("0-stall", (-0.2, 0.3, 2.0), 33)}


@pytest.mark.slow
@pytest.mark.parametrize("name", AGAIN)
def test_round_again(run, tmp_path, name):  # noqa: F811
    of, by, seed = AGAIN[name]
    goal, *rest = ROUNDS[of]
    judge(*round_(run, tmp_path, (tuple(g + d for g, d in zip(goal, by, strict=True)), *rest), seed=seed))


# the truck's own depth of 2026-12-22 with the lens 1.78 m before the pallet, the cloud turned 5 to 25 deg about the face: read
# 6 cm too far, 2.4 cm aside and up to 8 deg off to the side the other rounds' 3 deg are not on (at 1.1 and 1.5 m: 4 deg at most)
ASKEW = {"-8": {"far": (-0.06, 0.024, -8.0)}, "+8": {"far": (-0.06, -0.024, 8.0)}}  # the other side: its mirror


@pytest.mark.slow
@pytest.mark.parametrize("off", ASKEW)
@pytest.mark.parametrize("name", ("30-left", "30-right"))
def test_a_turned_pallet_read_askew_from_afar(run, tmp_path, name, off):  # noqa: F811
    judge(*round_(run, tmp_path, ROUNDS[name], seed=41, eye=ASKEW[off]))


# the pallet turned by 40 deg on the map, its mark right, 12 deg short of it and 20; and by 40 deg before the truck as it stands,
# the lens 1.1 m off, which the reader searches for since #1326 (45 deg; on pictures turned by hand, not on the truck yet)
TURNED_40 = {
    "left": ((2.7, -0.6, 40.0), (0.0, 0.0, 0.0), BEND, None, "turned"), "right": ((2.7, 0.4, -40.0), (0.0, 0.0, 0.0), -BEND, None, "beside"),
    "left-12": ((2.7, -0.6, 40.0), (0.0, 0.0, -12.0), -BEND, None, "beside"), "right-12": ((2.7, 0.4, -40.0), (0.0, 0.0, 12.0), BEND, None, "turned"),
    "left-20": ((2.7, -0.6, 40.0), (0.05, 0.05, -20.0), BEND, None, "turned"), "right-20": ((2.7, 0.4, -40.0), (-0.05, 0.05, 20.0), -BEND, None, "beside"),
    "here-left": ((0.216, -1.581, 40.0), (0.0, 0.0, 0.0), BEND, None, "beside"), "here-right": ((0.216, 1.581, -40.0), (0.0, 0.0, 0.0), -BEND, None, "beside"),
}


@pytest.mark.slow
@pytest.mark.parametrize("seed", [int(s) for s in os.environ.get("ROUND_SEEDS", "101").split(",")])
@pytest.mark.parametrize("name", TURNED_40)
def test_a_pallet_turned_by_40_deg(run, tmp_path, name, seed):  # noqa: F811
    judge(*round_(run, tmp_path, TURNED_40[name], seed=seed, eye={"askew": 45.0}))


@pytest.mark.slow
@pytest.mark.parametrize("unread, ends", [(6, True), (99, False)], ids=["then-read", "never-read"])
def test_a_pallet_not_read_is_gone_to_over_the_map_once_more(run, tmp_path, unread, ends):  # noqa: F811
    """Five looks on end, stepping back between them, and the one before it drives; then from the place on the map again. Unread there
    too, it is a person's, the truck let go of off the pallet."""
    a, cam, ev = round_(run, tmp_path, ROUNDS["20-right"], eye={"refuse": range(unread)}, seed=6)
    out = a["page"]["out"]
    assert out.count("--- 못 읽어서 앞자리로 다시 가서 봅니다") == 1 and [n for n, _, code in ev["tries"] if code == 0].count("goto") == 2, ev
    if ends:
        return judge(a, cam, ev)
    assert ev["touched"] is None and ev["done"] == ["goto"] and a["page"]["code"] == 5 and "팔레트를 읽지 못함" in out, ev
    assert not a["r"].b.arbiter.armed and a["r"].b.arbiter.lease is None


@pytest.mark.slow
def test_the_drive_client_gone_with_the_pallet_on_ends_no_round(run, tmp_path):  # noqa: F811
    """Lead 2027-01-01: the client that localizes the truck and drives it over the map ends twice, as with its connection closed: loaded
    and standing, before the carry, and 0.5 m on the way with it. The console starts it again (``GotoChild``; here as long after)."""
    made, gone = [], []

    def kept(*args, **kw):
        made.append(run(*args, **kw))
        return made[-1]

    def again(r, was):
        time.sleep(hil.tb.GotoChild.AGAIN_S)
        r.goto_client = subprocess.Popen(was.args, env=r.goto_env, stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT)

    way = {"m": 0.0}

    def trouble(now_ns, core):
        if len(gone) == 2 or "lift" not in stages(SimpleNamespace(looks=tmp_path / "looks")):
            return
        speed = core.reading.speed if core.reading is not None else None
        rolls = core.arbiter.lease_handoff == "goto" and core.arbiter.armed and speed is not None and speed.valid
        way["m"] += abs(speed.signed_mps) * 0.02 if rolls else 0.0
        if not gone or way["m"] >= 0.5:
            was = made[0].goto_client
            was.kill()
            gone.append("rolling" if rolls else "standing")
            threading.Thread(target=again, args=(made[0], was), daemon=True).start()

    a, cam, ev = round_(kept, tmp_path, ROUNDS["0"], trouble=trouble)
    print("GONE", json.dumps({"gone": gone, "tries": ev["tries"], "why": ev["why"]}, ensure_ascii=False), flush=True)
    judge(a, cam, ev)
    assert gone == ["standing", "rolling"], gone


@pytest.mark.slow
def test_one_wheel_that_turns_before_the_other(run, tmp_path):  # noqa: F811
    """The wheels' friction as different as on 2026-12-22 and nothing that holds them to each other (1.8 cm between them at a
    start, 0.4 on the truck): it goes in askew and comes out again more often (25 minutes and more), touches nothing, and ends the round."""
    judge(*round_(run, tmp_path, ROUNDS["20-left-stall"], together=False, time_s=2700.0))


@pytest.mark.slow
def test_a_round_a_stage_at_a_time(run, tmp_path):  # noqa: F811
    a, cam, ev = round_(run, tmp_path, ROUNDS["20-right"], calls=(("start", "--pause"), *[("next",)] * 8), seed=3)
    judge(a, cam, ev)
    assert ev["done"] == ["goto", "far", "near", "in", "lift", "carry", "down", "out", "home"], ev


@pytest.mark.slow
def test_a_round_broken_off_with_the_forks_half_in_goes_on(run, tmp_path):  # noqa: F811
    """Ctrl+C in the pocket: ``next`` comes out of it, looks again and ends the round."""
    def then(k):
        while k.p.poll() is None and k.cam.shape.tip(k.cam.pose or (-9.0, 0.0, 0.0)) > -0.08:
            time.sleep(0.02)
        for pid in programs_of(k.looks):
            os.kill(pid, signal.SIGINT)
    a, cam, ev = round_(run, tmp_path, ROUNDS["0"], calls=(("start",), ("next",)), then=then, seed=4)
    judge(a, cam, ev)
    assert any(code not in (0, 3) for _, _, code in ev["tries"]), ev  # it was broken off


@pytest.mark.slow
@pytest.mark.parametrize("deg", [JUMP, -JUMP], ids=["left", "right"])
def test_a_steering_that_jumps_with_the_blades_in_the_pallet(run, tmp_path, deg):  # noqa: F811
    """Once 5 cm in on the way in, once 5 cm back on the way out: it stands or comes back before a blade touches, and goes on."""
    def jump(k):
        subprocess.run(["pkill", "-USR1", "-f", f"mcu_model.*{k.base}"], check=False)
        k.at = [*(k.at or ()), (time.monotonic(), k.cam.pose)]

    def then(k):
        tip = lambda: k.cam.shape.tip(k.cam.pose or (-9.0, 0.0, 0.0))  # noqa: E731
        while k.p.poll() is None and tip() > -0.05:
            time.sleep(0.01)
        jump(k)
        while k.p.poll() is None and ("carry" not in stages(k) or k.cam.faces[-1][1] is None):
            time.sleep(0.05)
        time.sleep(0.5)  # the pallet stands where it is put
        deep = tip()
        while k.p.poll() is None and tip() < deep + 0.05:
            time.sleep(0.01)
        jump(k)
    a, cam, ev = round_(run, tmp_path, ROUNDS["0"], then=then, seed=5, jump_deg=deg)
    assert ev["kit"].at is not None and len(ev["kit"].at) == 2, ev
    judge(a, cam, ev)


WALL = ("--wheel-wall", "0.06")  # duty more than the friction the block takes: over what a start took, under what 4 A gives
ROLLS = "0.044:0.0204:0:0:0:0"  # STALL's friction without its heavier stretch


def meets(k):
    subprocess.run(["pkill", "-USR2", "-f", f"mcu_model.*{k.base}"], check=False)
    k.at = (time.monotonic(), k.truth.now())


def pushed_m(a, k, s=20.0):
    """m the true pose went on from where the block was met, the way it went then, in the ``s`` after."""
    (x, y, w), path = k.at[1], [q for t, q in a["truth_path"] if k.at[0] <= t <= k.at[0] + s]
    on_ = [(q[0] - x) * math.cos(w) + (q[1] - y) * math.sin(w) for q in path]
    out = next((n for n, m in enumerate(on_) if m < -0.05), len(on_))  # backed out: from there it may be going in again
    return max(on_[:out + 1]), min(on_)


def pushes(k, a):
    """Of the legs after the block was met: [pushes made, the most asked (m/s) while the wheels stood, what its start took]. The
    record's clock is this machine's monotonic one, as ``at``."""
    legs = []
    for f in sorted(k.logs.glob("*_pallet_*.jsonl")):
        for x in map(json.loads, f.read_text().splitlines()):
            if x["mono_ns"] / 1e9 < k.at[0]:
                continue
            if not legs:
                legs.append([0, 0.0, None])
            if x["e"] == "rolled":
                legs[-1][2] = x["broke"]
                legs.append([0, 0.0, None])
            if x["e"] == "push":
                legs[-1][0] += 1
            elif x["e"] == "tick" and abs(x["speed"]) < 0.01:
                legs[-1][1] = max(legs[-1][1], x["cmd"])
    return legs


@pytest.mark.slow
def test_a_block_met_on_the_way_in_is_not_pushed(run, tmp_path):  # noqa: F811
    """8 cm in the wheels stand against something: no more than the start's duty, out, a new look, and in again."""
    def then(k):
        while k.p.poll() is None and k.cam.shape.tip(k.cam.pose or (-9.0, 0.0, 0.0)) > -0.08:
            time.sleep(0.01)
        meets(k)
    a, cam, ev = round_(run, tmp_path, (*ROUNDS["0"][:3], ROLLS, "turned"), then=then, seed=8, more=WALL)
    on_, back = pushed_m(a, ev["kit"])
    did = pushes(ev["kit"], a)
    print("PUSHED", json.dumps({"on_m": on_, "back_m": back, "legs": did}), flush=True)
    assert on_ < 0.015 and back < -0.05, (on_, back)
    assert did[0][0] == 1 and did[0][1] <= max(did[0][2], 0.10) + 1e-6, did  # once, by no more than the start took
    assert "물러나 다시 봅니다" in a["page"]["out"]
    judge(a, cam, ev)


CRAWL_MPS = 0.06  # the speed wanted over a stroke's last centimetres; a start into something is on its way to 0.18


def pushed_how(a, k):
    """From the block on: s and m (as asked) the drive was on with the wheels standing, longest at a stretch; the most a wheel drew then, A, and
    for how long at a stretch it drew over 4 A. Not the last centimetres of a stroke, asked for at a crawl from a stand short of its end: the
    wheels stand there with nothing before them too, until the asked speed has grown to what starts them (1.34 s, 3.2 A: HIL 2027-01-01)."""
    longest = asked = 0.0
    since, was, fast = None, 0.0, False  # fast: more than a crawl was asked for in this stand
    for f in sorted(k.logs.glob("*_pallet_*.jsonl")):
        for x in map(json.loads, f.read_text().splitlines()):
            t = x["mono_ns"] / 1e9
            if t < k.at[0] or x["e"] != "tick":
                continue
            if x["cmd"] > 0.0 and abs(x["speed"]) < 0.005:
                since, m, fast = (t, 0.0, False) if since is None or t - was > 0.3 else (since, m + x["cmd"] * (t - was), fast)
                was, fast = t, fast or x["want"] > CRAWL_MPS
                if fast:
                    longest, asked = max(longest, t - since), max(asked, m)
            else:
                since = None
    top = over = 0.0
    began = [None, None]
    for raw in (a["base"] / "a" / "runs" / "one" / "teleop.jsonl").read_bytes().splitlines():
        if b'"current_ma"' not in raw:
            continue
        x = json.loads(raw)
        t = x["host_ns"] / 1e9
        if x.get("t") != "state" or t < k.at[0]:
            continue
        for w in (0, 1):
            amps = abs(x["current_ma"][w]) / 1e3
            top = max(top, amps)
            began[w] = None if amps <= 4.0 else began[w] or t
            over = max(over, 0.0 if began[w] is None else t - began[w])
    return {"longest_s": round(longest, 2), "asked_m": round(asked, 3), "top_a": round(top, 2), "over_4a_s": round(over, 2)}


@pytest.mark.slow
@pytest.mark.parametrize("duty", ["0.06", "0.3"], ids=["gives", "holds"])
def test_a_block_met_clear_of_the_pallet_is_not_leant_on(run, tmp_path, duty):  # noqa: F811
    """Both wheels against something 0.3 m or more before the pallet (the lidar sees none of it), where the console's "both_still" no longer
    ends the drive: the current's guard does, as before (sixteen runs with the change and eight without, 2026-12-30: ``holds`` 2.0 cm on, 0.30 s
    over 4 A, 6.8 A at most; ``gives``, a thing that is pushed along, stood 0.72 s at a stretch, 0.71 s before the change)."""
    def then(k):
        tip, was = lambda: k.cam.shape.tip(k.cam.pose or (-9.0, 0.0, 0.0)), 0.0  # noqa: E731
        while k.p.poll() is None and not ("goto" in stages(k) and 0.30 < tip() < 0.50 and was - tip() > 0.002):  # going on
            was = tip()
            time.sleep(0.05)
        meets(k)
    a, _, ev = round_(run, tmp_path, (*ROUNDS["0"][:3], ROLLS, "turned"), then=then, seed=8, more=("--wheel-wall", duty))
    a["base"] = tmp_path
    on_, back = pushed_m(a, ev["kit"])
    how = pushed_how(a, ev["kit"])
    print("LEANT", json.dumps({"duty": duty, "on_m": on_, "back_m": back, **how, "legs": pushes(ev["kit"], a), "tries": ev["tries"], "why": ev["why"],
                               "done": ev["done"]}), flush=True)
    assert ev["touched"] is None and how["over_4a_s"] < 0.40 and how["longest_s"] < 1.0, (how, ev)  # 4 A: its 0.15 s, the record's way to it and the stop
    if duty == "0.3":
        assert on_ < 0.03 and any("바퀴 전류" in x for x in ev["why"]), (on_, ev)


@pytest.mark.slow
def test_wheels_that_stand_twice_on_the_way_out_are_a_persons(run, tmp_path):  # noqa: F811
    """5 cm out of the pallet set down something holds: pushed once, then a person's -- by the wheels that stood again, or
    by the current's guard where the push draws 4 A before that; nothing begins it again."""
    def then(k):
        tip = lambda: k.cam.shape.tip(k.cam.pose or (-9.0, 0.0, 0.0))  # noqa: E731
        while k.p.poll() is None and ("carry" not in stages(k) or k.cam.faces[-1][1] is None):
            time.sleep(0.05)
        time.sleep(0.5)
        deep = tip()
        while k.p.poll() is None and tip() < deep + 0.05:
            time.sleep(0.01)
        meets(k)
    a, _, ev = round_(run, tmp_path, (*ROUNDS["0"][:3], ROLLS, "turned"), then=then, seed=9, more=("--wheel-wall", "0.3"))
    assert ev["kit"].at is not None, "no block was met"
    on_, back = pushed_m(a, ev["kit"])
    did = pushes(ev["kit"], a)
    print("PUSHED", json.dumps({"on_m": on_, "back_m": back, "legs": did}), flush=True)
    assert sum(n for n, *_ in did) == 1, did
    assert a["page"]["code"] == 1 and ev["done"][-1] == "carry" and ev["tries"][-1][2] == 1, ev
    assert ev["tries"][-2][0] == "carry" and back > -0.02, (ev, back)  # one try only
    ended = [x for x in ev["why"] if re.search(r"다시 밀어도 바퀴가 섬|바퀴 전류 [\d.]+ A 가 [\d.]+ s 넘게 이어짐", x)]
    assert len(ev["why"]) == len(ended) == 1 and ev["touched"] is None, ev
    assert not a["r"].b.arbiter.armed and a["r"].b.arbiter.lease is None


def one_bad_reading(place):
    """The next reading of a wheel's encoder is bad: the wheels' place begins anew and no longer says where the truck is."""
    taken = place.update

    def update(**state):
        place.update = taken
        taken(**{**state, "both_ok": False})
    place.update = update


@pytest.mark.slow
@pytest.mark.parametrize("when", ["lifted", "searching"])  # the second: the place opens between the goal and the handover
def test_in_a_room_alike_turned_round_a_person_picks_the_place_and_the_round_goes_on(run, tmp_path, when):  # noqa: F811
    """The map alone cannot say which way round the truck stands. With the wheels' place known the round says so itself
    (``goto_drive.keep_place``); here one reading of a wheel's encoder is bad once the pallet is up, so the wheels' place begins
    anew and no longer says where the truck is: nothing drives until a person has picked it."""
    picked, rigs = [], []

    def kept_run(*args, **kw):
        rigs.append(run(*args, **kw))
        return rigs[-1]

    def then(k):
        async def go():
            p = await page(k.port, "person")
            up = None  # since when, and where, the truck stands with the pallet up
            while k.p.poll() is None and not picked:
                await asyncio.sleep(0.1)
                g = p.state or {}
                at = ((g.get("goto") or {}).get("localize") or {}).get("candidates") or ()
                if "lift" not in stages(k):
                    continue
                if up is None and when == "searching" and (g.get("goto") or {}).get("goal") is None:
                    continue
                if up is None:
                    one_bad_reading(rigs[-1].b.scan_permit.wheel_pose)
                    up = (time.monotonic(), k.truth.now())
                if not at or (g.get("lease") or {}).get("holder") is not None:
                    continue
                await asyncio.sleep(3.0)  # a person looks first
                r = await p.request("lease_request")
                if r.get("t") != "ack":
                    continue
                p.lease_id, (x, y, w) = r["lease_id"], k.truth.now()
                best = min(at, key=lambda c: math.hypot(c[0] - x, c[1] - y) + abs(math.remainder(c[2] - w, 2 * math.pi)))
                said = await p.request("goto_place", place_id="person-1", pose=list(best), choose=True)
                picked.append({"of": len(at), "off_m": math.hypot(best[0] - x, best[1] - y), "said": said.get("t"), "why": said.get("reason"),
                               "up": up, "at": time.monotonic(), "done": list(stages(k))})
                await p.request("lease_release")
            await p.ws.close()
        asyncio.run(go())
    a, cam, ev = round_(kept_run, tmp_path, ROUNDS["0"], then=then, room=hil.BLOCKS)
    refused = sum(f.read_text().count('"reason": "goto_not_ready", "detail": "place"') for f in (tmp_path / "logs").glob("*_pallet_put_*.jsonl"))
    print("PICKED", when, "refused at the handover", refused, json.dumps(picked), flush=True)
    assert len(picked) == 1 and picked[0]["said"] == "ack" and picked[0]["of"] >= 2 and picked[0]["off_m"] < 0.15, picked
    (since, (x, y, _)), until = picked[0]["up"], picked[0]["at"]
    way = [math.hypot(q[0] - x, q[1] - y) for t, q in a["truth_path"] if since <= t <= until]
    assert picked[0]["done"][-1] == "lift" and way and max(way) < 0.02, (picked, max(way, default=None))  # nothing drove before the pick
    judge(a, cam, ev)


# set down along the walls since the map was made, outside the zone: 0.54 of a look from where the pallet is raised lies on the
# map's walls and 0.55 on the way from there (0.6 is asked of a place), 0.62 before the drop place and 0.66 where the round began
SET_DOWN = [(1.2, 2.4, 4.3, 5.0), (2.7, 3.9, 4.55, 5.0), (4.2, 6.6, 4.2, 5.0), (6.15, 6.6, 1.0, 3.6), (6.3, 6.6, -2.2, -0.9),
            (1.6, 3.4, -5.0, -4.3), (-2.6, -0.6, -5.0, -4.45)]


@pytest.mark.slow
@pytest.mark.parametrize("when", ["lifted", "driving"])
def test_a_loaded_truck_that_no_place_holds_for_goes_on_once_a_person_says_it_is_there(run, tmp_path, when):  # noqa: F811
    """Lead 2027-01-01, after the truck of 2026-12-30 22:19: the pallet up, half of the walls hidden since the map was made, and the
    wheels' place gone, before the drive or 0.5 m into it. The console draws the likeliest place; [여기가 맞습니다] is pressed (what
    page.js sends for it: the lease, the place, the lease back) each time it is drawn; the round goes on to the same drop place and home."""
    pressed_, refused_, rigs = [], [], []

    def kept_run(*args, **kw):
        rigs.append(run(*args, **kw))
        return rigs[-1]

    def then(k):
        async def go():
            p = await page(k.port, "person")
            lifted = lost = None
            while k.p.poll() is None:
                await asyncio.sleep(0.1)
                g = (p.state or {}).get("goto") or {}
                loc, at = g.get("localize") or {}, k.truth.now()
                if "lift" not in stages(k):
                    continue
                lifted = lifted or at
                if lost is None:
                    if when == "driving" and math.dist(at[:2], lifted[:2]) < 0.5:
                        continue
                    hil.BLOCKS.extend(SET_DOWN)
                    one_bad_reading(rigs[-1].b.scan_permit.wheel_pose)
                    lost = k.lost = (time.monotonic(), at)
                look = loc.get("look") or {}
                drawn = look.get("asks") or look.get("best")
                if loc.get("status") == "accepted" or g.get("place") or not drawn:
                    continue
                state, first = p.state, time.monotonic()
                await asyncio.sleep(3.0)  # a person looks first
                at = k.truth.now()
                lease = await p.request("lease_request")
                if lease.get("t") != "ack":
                    refused_.append(lease.get("reason"))
                    continue
                p.lease_id = lease["lease_id"]
                said = await p.request("goto_place", place_id=f"person-{len(pressed_)}", pose=list(drawn["pose"]), sure=True)
                await p.request("lease_release")
                pressed_.append({"s": round(first - lost[0], 1), "share": drawn["share"], "said": said.get("t"), "why": said.get("reason"),
                                 "off_m": round(math.dist(drawn["pose"][:2], at[:2]), 3), "off_deg": round(math.degrees(abs(math.remainder(drawn["pose"][2] - at[2], 2 * math.pi))), 2),
                                 "stage": list(stages(k))[-1], "moved_m": round(math.dist(at[:2], lost[1][:2]), 3)})
                (tmp_path / f"drawn_{len(pressed_)}.json").write_text(json.dumps(state, default=str))
                end = time.monotonic() + 60.0  # until it is answered
                while time.monotonic() < end and k.p.poll() is None and (((p.state or {}).get("goto") or {}).get("localize") or {}).get("status") != "accepted":
                    await asyncio.sleep(0.1)
                pressed_[-1]["answered_s"] = round(time.monotonic() - first - 3.0, 1)
                pressed_[-1]["told"] = ((((p.state or {}).get("goto") or {}).get("localize") or {}).get("look") or {}).get("told")
            await p.ws.close()
        asyncio.run(go())
    a, cam, ev = round_(kept_run, tmp_path, ROUNDS["0"], then=then)
    goals = [g for f in (tmp_path / "a").rglob("goto_drive.json") for g in json.loads(f.read_text())["goto"]["goals"]]
    loaded = [g for g in goals if g["outline"] is not None]
    looks = [q for f in (tmp_path / "a").rglob("goto_drive.json") for q in json.loads(f.read_text())["goto"]["looks"]]
    told = json.dumps({"pressed": pressed_, "lease_refused": refused_, "loaded": [{x: v for x, v in g.items() if isinstance(v, (str, int, float)) or x == "goal"} for g in loaded],
                       "looks": [[q["where"], q["status"], q.get("reason"), q.get("seed"), q.get("inlier_fraction"), q.get("kept")] for q in looks]}, default=str)
    rt_evidence._line({"told": when}, {"told": told, "why": ev["why"], "tries": ev["tries"]})
    assert pressed_ and all(q["said"] == "ack" and q["off_m"] < 0.15 and q["off_deg"] < 3.0 for q in pressed_), told
    assert pressed_[0]["s"] < 30.0, told  # the round held the lease for 127 s, waiting for a way from a place nobody knew
    assert pressed_[0]["stage"] == "lift" and len({tuple(g["goal"][:2]) for g in loaded}) == 1, told  # the same goal again
    judge(a, cam, ev)


def back_a_little(k, by_m=0.30):
    """The person's part once the loaded truck found no way to begin with: the lease taken, straight back by ``by_m`` on the
    console page, the lease given back; the stage, which waits, goes on."""
    def refused():
        return k.p.poll() is not None or any('"goto_again"' in f.read_text() for f in k.logs.glob("*_pallet_put_*.jsonl"))

    async def go():
        p = await page(k.port, "person")
        await asyncio.to_thread(lambda: [time.sleep(0.02) for _ in iter(refused, True)])
        k.from_, k.at = k.truth.now(), time.monotonic()
        p.lease_id = (await p.request("lease_request"))["lease_id"]
        for _ in range(40):
            if ((await p.request("mode_request", to="TELEOP")) or {}).get("t") == "ack":
                break
            await asyncio.sleep(0.25)
        p.arm_gen = ((await p.request("arm")) or {}).get("arm_gen", 0)
        end = time.monotonic() + 20.0
        while math.dist(k.from_[:2], k.truth.now()[:2]) < by_m - 0.03 and time.monotonic() < end:
            await p.teleop(-0.2, 0.0, True)
            await asyncio.sleep(0.05)
        for _ in range(20):
            await p.teleop(0.0, 0.0, True)
            await asyncio.sleep(0.05)
        await p.request("mode_request", to="PAUSED")
        await asyncio.sleep(2.0)  # still the person's: given back, the stage sets out by itself within a second or two
        k.to, k.backed = k.truth.now(), time.monotonic()
        k.believed = (((p.state or {}).get("goto") or {}).get("localize") or {}).get("pose")
        await p.request("lease_release")
        await p.ws.close()
    asyncio.run(go())


@pytest.mark.slow
def test_a_loaded_truck_with_no_way_to_begin_with_is_backed_by_a_person_and_goes_on(run, tmp_path):  # noqa: F811
    """The pallet 20 cm from the zone's edge: raised, the truck's front stands nearer the edge than the planner asks. A person
    backs it 0.3 m and the stage carries on from there by itself: knowing where it stands, on the loaded outline, the forks not moved."""
    goal, *rest = ROUNDS["0"]
    case = (tuple(g + d for g, d in zip(goal, (0.14, 0.2, 2.0), strict=True)), *rest)
    a, cam, ev = round_(run, tmp_path, case, then=back_a_little, seed=13)
    k, out = ev["kit"], a["page"]["out"]
    assert "길이 없음: no_path" in out and [t[2] for t in ev["tries"] if t[0] == "carry"] == [0], (ev, out)
    back = math.dist(k.from_[:2], k.to[:2])
    off = None if k.believed is None else (math.dist(k.believed[:2], k.to[:2]), math.degrees(abs(math.remainder(k.believed[2] - k.to[2], 2 * math.pi))))
    goals = json.loads(next((tmp_path / "a").rglob("goto_drive.json")).read_text())["goto"]["goals"]
    rows = [json.loads(x) for f in (tmp_path / "a" / "runs").rglob("teleop.jsonl") for x in f.read_text().splitlines() if '"t": "state"' in x]
    loaded = [g for g in goals if g["outline"] is not None]  # the drives with the pallet up; the last of all is the way home
    carried = cam.faces[2][0]
    held = [q["duty_e4"][3] for q in rows if k.at <= q["host_ns"] / 1e9 < carried]
    lowered = [json.loads(x) for f in (tmp_path / "logs").glob("*.jsonl") for x in f.read_text().splitlines() if '"e": "lower"' in x]
    print("BACKED", json.dumps({"back_m": back, "believed_off_m_deg": off, "loaded": [(g["outline"], g["avoid"]) for g in loaded],
                                "rows": len(held), "lift_driven": sum(map(bool, held)), "lower_from_m": [x["height_m"] for x in lowered]}), flush=True)
    assert 0.2 < back < 0.45 and off is not None and off[0] < 0.10 and off[1] < 5.0, (back, off)
    assert loaded and all(g["outline"] == pytest.approx([1.42, 0.17, 0.36], abs=0.005) and g["avoid"] == [] for g in loaded), goals
    assert len(held) > 100 and not any(held) and [x["height_m"] for x in lowered] == [pytest.approx(0.10)], (len(held), lowered)
    judge(a, cam, ev)


def press_stop(k, when, *, clear_s=None):
    """STOP by another page's key once ``when()``; ``clear_s`` later that person clears it and gives the lease back."""
    async def go():
        p = await page(k.port, "person")
        await asyncio.to_thread(lambda: [time.sleep(0.02) for _ in iter(when, True) if k.p.poll() is None])
        k.said = await p.request("stop", source="key")
        k.at = time.monotonic()
        if clear_s is not None:
            await asyncio.sleep(clear_s)
            k.cleared = time.monotonic()
            p.lease_id = (await p.request("lease_request"))["lease_id"]
            k.said = await p.request("rearm")
            await p.request("lease_release")
        await p.ws.close()
    asyncio.run(go())


def on_the_way(k, before_, far=0.10):
    """Whether the stage after ``before_`` has driven ``far`` m."""
    at = []

    def driving():
        try:
            done = json.loads((k.looks / "round.json").read_text())["done"]
        except (OSError, ValueError):
            return False
        if not done or done[-1] != before_ or k.p.poll() is not None:
            return k.p.poll() is not None
        at.append(k.truth.now())
        return math.dist(at[0][:2], at[-1][:2]) > far
    return driving


@pytest.mark.slow
def test_stop_comes_first_and_next_moves_nothing_until_a_person_clears_it(run, tmp_path):  # noqa: F811
    """STOP on another page while a stage drives: the truck stands, that call ends, and ``next`` is refused as it is."""
    a, _, ev = round_(run, tmp_path, ROUNDS["0-near"], calls=(("start",), ("next",), ("next",)), then=lambda k: press_stop(k, on_the_way(k, "goto")),
                      seed=6)
    k, out = ev["kit"], a["page"]["out"]
    assert (k.said or {}).get("t") == "ack" and a["page"]["code"] == 1 and out.count("STOP 상태") >= 2, (k.said, out)
    assert ev["done"][-1] == "goto" and ev["touched"] is None, ev
    moved, watched = hil._moved_from(a["truth_path"], k.at + 1.5)
    assert moved < 0.01 and watched > 2.5, (moved, watched)  # two refused calls take 3 to 9 s
    assert a["r"].b.arbiter.lease is None and not a["r"].b.arbiter.armed


@pytest.mark.slow
def test_a_stop_on_the_loaded_drive_is_gone_on_from_once_a_person_has_cleared_it(run, tmp_path):  # noqa: F811
    """The pallet up: it stands for as long as the STOP is on, then goes to the same place by itself."""
    a, cam, ev = round_(run, tmp_path, ROUNDS["0-near"], then=lambda k: press_stop(k, on_the_way(k, "lift", 0.3), clear_s=12.0), seed=7)
    k = ev["kit"]
    moved, watched = hil._moved_from([x for x in a["truth_path"] if x[0] < k.cleared], k.at + 1.5)
    assert (k.said or {}).get("t") == "ack" and moved < 0.01 and watched > 8.0, (k.said, moved, watched)
    judge(a, cam, ev)


@pytest.mark.slow
@pytest.mark.parametrize("where", ["half_in", "loaded"])
def test_a_stop_cleared_and_next_once_ends_the_round(run, tmp_path, where):  # noqa: F811
    """The page's one press after a STOP: the lock let go and ``next``. The forks half in the pallet, or the pallet on them."""
    def then(k):
        way = on_the_way(k, "lift", 0.3) if where == "loaded" else \
            lambda: k.p.poll() is not None or k.cam.shape.tip(k.cam.pose or (-9.0, 0.0, 0.0)) > 0.10
        press_stop(k, way, clear_s=3.0)
    a, cam, ev = round_(run, tmp_path, ROUNDS["0-near"], calls=(("start",), ("next",)), then=then, seed=8)
    k = ev["kit"]
    moved, watched = hil._moved_from([x for x in a["truth_path"] if x[0] < k.cleared], k.at + 1.5)
    print("STOPPED", where, moved, watched, ev["tries"])
    assert (k.said or {}).get("t") == "ack" and moved < 0.01, (k.said, moved, watched)
    judge(a, cam, ev)


def driven(k, before_, motor=3):
    """Whether the board drives the lift (or the wheel ``motor``) in the stage after ``before_``, by the console's own record."""
    def drives():
        if k.p.poll() is not None:
            return True
        if list(stages(k))[-1:] != [before_]:
            return False
        rec = max((k.base / "a" / "runs").glob("*/teleop.jsonl"), key=lambda x: x.stat().st_mtime)
        with open(rec, "rb") as f:
            f.seek(max(0, rec.stat().st_size - 20_000))
            rows = [x for x in f.read().split(b"\n")[1:-1] if b'"t": "state"' in x and b'"duty_e4"' in x]
        return bool(rows) and json.loads(rows[-1])["duty_e4"][motor] != 0
    return drives


def silent(k, when, for_s):
    """The stage's program stands still for ``for_s`` once ``when()``: to the bridge the page is silent, to the program the state old."""
    while not when():
        time.sleep(0.02)
    pids = programs_of(k.looks)
    began = time.monotonic()
    for pid in pids:
        os.kill(pid, signal.SIGSTOP)
    time.sleep(for_s)
    for pid in pids:
        os.kill(pid, signal.SIGCONT)
    k.stood.append((len(pids), began, time.monotonic()))


def programs_of(looks) -> list:
    """The programs driving the truck for the round that keeps its looks there, started for their stage or before it."""
    return [int(x.name) for x in Path("/proc").iterdir() if x.name.isdigit() and _runs(x, str(looks).encode())]


def _runs(proc, looks):
    """By its command line, or, started before its stage (ahead.py), by its name and the round that started it."""
    names = (b"pallet_go.py", b"pallet_put.py")
    try:
        argv = (proc / "cmdline").read_bytes().split(b"\0")
        if (proc / "comm").read_bytes().strip() in names:
            argv = (Path("/proc") / (proc / "stat").read_text().rsplit(")", 1)[1].split()[1] / "cmdline").read_bytes().split(b"\0")
            return any(x.endswith(looks) for x in argv)
    except OSError:
        return False
    return any(x.endswith(names) for x in argv[:3]) and any(x.endswith(looks) for x in argv)


@pytest.mark.slow
def test_a_link_silent_for_a_while_in_each_stage_is_nobodys_to_clear(run, tmp_path):  # noqa: F811
    """On the way in for long (the truck stands all that time), in the raise, the lowering and the way out for short: each stage is
    begun again by itself and the round ends as ever. The drives over the map have their own rule for a page gone silent."""
    def then(k):
        k.stood = []
        for when, for_s in ((on_the_way(k, "goto"), 20.0), (driven(k, "in"), 2.0), (driven(k, "carry"), 2.0), (driven(k, "carry", motor=0), 2.0)):
            silent(k, when, for_s)

    a, cam, ev = round_(run, tmp_path, ROUNDS["0-near"], then=then, seed=8)
    k, codes = ev["kit"], [(t[0], t[2]) for t in ev["tries"]]
    judge(a, cam, ev)
    assert [n for n, *_ in k.stood] == [1] * 4 and {code for _, code in codes} <= {0, 3, 4} and ("in", 4) in codes, (k.stood, codes)
    _, began, end = k.stood[0]
    moved, watched = hil._moved_from([x for x in a["truth_path"] if x[0] < end], began + 1.5)
    assert moved < 0.01 and watched > 15.0, (moved, watched)
    print("SILENT", codes, flush=True)


class Cuts:
    """The link to the board gone both ways for ``for_s``, once at each of ``at``: (the stage done last, what is driven then: "arm", the moment
    it is armed, "lift" or "wheels"; for how many s of it). The board stops for want of commands; the record has none of its states meanwhile."""

    def __init__(self, looks, at, for_s):
        self.looks, self.left, self.for_s, self.done, self.was = looks, list(at), for_s, [], {}
        self.last, self.asked, self.drove, self.armed = None, 0.0, 0.0, True

    def __call__(self, now_ns, core):
        now, h = now_ns / 1e9, core.host
        if self.was:
            if now >= self.was["until"]:
                h.next_frame, h.on_bytes = self.was["next"], self.was["read"]
                self.was, self.drove = {}, 0.0
            return
        if not self.left:
            return
        if now - self.asked > 0.1:
            self.asked = now
            # none before the round: a bit of driving of the test's own may come first
            last = (list(stages(SimpleNamespace(looks=self.looks))) or [""])[-1] if (self.looks / "round.json").exists() else None
            if last != self.last:
                self.last, self.drove = last, 0.0
        (stage, what, s), armed = self.left[0], core.arbiter.armed
        begun, self.armed = armed and not self.armed, armed
        if self.last != stage or h.state is None:
            return
        on = h.state.duty_e4[3] if what == "lift" else any(h.state.duty_e4[:2])
        self.drove += 0.02 if armed and on else 0.0
        if begun if what == "arm" else self.drove >= s:
            self.done.append((*self.left.pop(0), round(now, 2)))
            self.was = {"until": now + self.for_s, "next": h.next_frame, "read": h.on_bytes}
            h.next_frame, h.on_bytes = (lambda _now: None), (lambda _data, _now: [])


CUT_AT = {
    "floor": [("", "arm", 0.0), ("", "wheels", 0.3), ("ready", "wheels", 3.0), ("goto", "arm", 0.0), ("goto", "wheels", 2.0), ("goto", "wheels", 6.0),
              ("in", "arm", 0.0), ("in", "lift", 1.0), ("lift", "wheels", 3.0), ("carry", "arm", 0.0), ("carry", "lift", 1.0), ("carry", "lift", 0.4),
              ("carry", "wheels", 1.5), ("down", "wheels", 3.0)],
    "platform": [("goto", "arm", 0.0), ("goto", "lift", 1.0), ("raise", "wheels", 3.0), ("in", "arm", 0.0), ("in", "lift", 0.5), ("lift", "wheels", 1.0),
                 ("lift", "lift", 0.8), ("clear", "wheels", 3.0), ("carry", "lift", 1.0)],
}


@pytest.mark.slow
@pytest.mark.parametrize("for_s", [0.3, 1.0, 12.0])
@pytest.mark.parametrize("where", CUT_AT)
def test_the_boards_link_gone_in_each_stage_ends_no_round(run, tmp_path, where, for_s):  # noqa: F811
    """Lead 2026-12-30: 132 ms without the bridge right after an arming ended a round (``mcu_stopping``). Each stage is begun again by itself
    from where the truck and the forks are; the pallet is carried as high as ever and put down as ever."""
    kept, more = [], {}
    if where == "platform":
        x, y, w = on(before(ROUNDS["0"][0]), (0.5 / 2 - 0.05, 0.0, 0.0))
        more = {"platforms": [{"id": "p1", "pose": [x, y, w], "depth_m": 0.5, "width_m": 0.7, "surface_m": 0.12}]}
    cuts = Cuts(tmp_path / "looks", CUT_AT[where], for_s)

    def forks(record):
        kept.append(Forks(record))
        return kept[0]

    a, cam, ev = round_(run, tmp_path, ROUNDS["0"], calls=(("start", *(("--ready",) if where == "floor" else ())),), forks=forks, trouble=cuts, **more,
                        lift=("--lift-wired-reverse", "1", "--lift-open", f"{UP:.6f}:{DOWN:.6f}:0:{HELD_A}:320"))
    kept[0]()
    heights = np.array(kept[0].at)
    t_up, t_down = (cam.faces[1][0], cam.faces[2][0]) if len(cam.faces) > 2 else (0.0, 0.0)
    carried = [round(float(h), 3) for h in np.percentile(heights[(heights[:, 0] > t_up) & (heights[:, 0] < t_down), 1], [0, 50, 100])] if t_down else None
    print("CUTS", json.dumps({"where": where, "for_s": for_s, "done": cuts.done, "left": cuts.left, "tries": ev["tries"], "carried_m": carried, "why": ev["why"],
                              "at_the_end_m": round(kept[0].high, 3)}, ensure_ascii=False), flush=True)
    judge(a, cam, ev)
    assert not cuts.left and carried[0] > 0.05 and kept[0].high < 0.01, (cuts.left, carried, kept[0].high)


@pytest.mark.slow
@pytest.mark.parametrize("sees", [False, True])
@pytest.mark.parametrize("for_s", [0.3, 12.0])
def test_the_boards_link_gone_while_a_pallet_is_put_on_a_platform(run, tmp_path, for_s, sees):  # noqa: F811
    """On the way up to it, over it, on the way down onto it (twice) and out: judged as with no link gone."""
    cuts = Cuts(tmp_path / "looks", [("carry", "lift", 1.0), ("carry", "wheels", 1.0), ("carry", "lift", 0.6), ("carry", "lift", 0.3), ("carry", "wheels", 1.5)], for_s)
    try:
        test_a_pallet_is_put_down_on_a_platform(run, tmp_path, 0.12, 0.12, 1.0, None, sees, cuts=cuts)
    finally:
        print("CUTS", json.dumps({"for_s": for_s, "sees": sees, "done": cuts.done, "left": cuts.left}), flush=True)
    assert not cuts.left


def test_next_goes_on_after_the_console_was_started_again(mcu_model, tmp_path):  # noqa: F811
    """Off and on between the forks in and the raise: the wheels count anew, the raise is done, and the next stage says what
    is to be done for a drive over the map (this console has none)."""
    async def first(hub, counts, looks):
        (looks / "round.json").write_text(json.dumps({"at": time.time(), "pallet": [1.0, 0.0, 0.0], "drop": [2.0, 0.0, 0.0], "lift_cm": 10.0,
                                                      "pause": False, "done": ["goto", "in"], "tries": []}))
        (looks / "on_forks.json").write_text(json.dumps({"at": time.time(), "pose": [0.27 - 1.29, 0.0, 0.0], "counts": [c + 1000 for c in counts], "boot": 1,
                                                         "left_s": None}))
        assert (await hub.switch("off"))[0]
        (tmp_path / "runs" / "one" / "teleop.jsonl").rename(tmp_path / "before.jsonl")  # each run of the console has its own
        ok, why = await hub.switch("teleop")
        assert ok, why

    code, text, gone, lift = on_the_hub(mcu_model, tmp_path, HELD_A, "next", tool="pallet_round.py", first=first)
    assert code == 1 and "lift: 들기" in text and "=== carry" in text and "콘솔이 지도 이동 모드가 아님" in text and "next" in text, text
    assert abs(gone) < 0.02 and lift, text
    assert json.loads((tmp_path / "looks" / "round.json").read_text())["done"][-1] == "lift"
