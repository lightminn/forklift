"""tools/hwday/pallet_round.py on the mock truck, the whole round: test_pallet_go_map_hil.py's room, camera and true pose, the
lift as fast as the truck's with a floor that holds its motor, and what the truck did on 2026-12-22 put in: a turn its wheels
do not tell (0.55 m and 9.3 deg off after 8 m), a steering motor that stands short, wheels that stand at a small duty.

Not on it: the pallet's weight and its rubbing on the blades and the floor, the steering's 3 deg jump by itself, the camera's
own trouble with a turned pallet (no recording of one yet). The pallet follows the true pose from raised to set down."""

import asyncio
import json
import math
import os
import subprocess
import sys
import threading
import time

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
    Eye,
    before,
    cleared,
    off,
    on,
    rolled_a_little,
    seen_from,
    struck,
)
from test_pallet_put_hil import DOWN, HELD_A, UP

BEND = 0.0203  # 1/m: 9.3 deg in 8 m
DROPS = {"beside": (2.0, -1.0, 0.0), "turned": (1.5, -2.0, -90.0)}  # the face (m, m, deg): mostly backwards; a quarter turn on the way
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


def round_(run, base, case, *, calls=(("start",),), then=None, seed=0):  # noqa: F811
    """One round; ``calls``: pallet_round.py's, one after the other whatever each gave (the last one's code counts)."""
    goal, wrong, bend, load, drop = case
    face, drop = before(goal), DROPS[drop]
    mark = off(face, *wrong)
    looks, kept = base / "looks", {}
    looks.mkdir(parents=True)
    goes = (drop[0], drop[1], math.radians(drop[2]))

    def drive(port, truth):
        cam = kept["cam"] = Eye(looks, truth, face, noise=1.0, seed=seed, near=(0.0, 0.0, 0.0))
        threading.Thread(target=cam.loop, daemon=True).start()
        asyncio.run(rolled_a_little(port))
        where = ["--port", str(port), "--repo", str(REPO), "--looks", str(looks), "--runs-dir", str(base / "a" / "runs"), "--log-dir",
                 str(base / "logs")]
        first = ["--pallet", str(mark[0]), str(mark[1]), str(math.degrees(mark[2])), "--drop", *map(str, drop)]
        argvs = [[sys.executable, str(REPO / "tools/hwday/pallet_round.py"), c[0], *(first if c[0] == "start" else ()), *c[1:], *where] for c in calls]
        script = f"import subprocess, sys\nfor a in {argvs!r}:\n    code = subprocess.run(a).returncode\nsys.exit(code)"
        p = subprocess.Popen([sys.executable, "-u", "-c", script], stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)

        def pallet():  # with the truck from raised to about to be lowered
            rel = None
            while p.poll() is None:
                try:
                    done = json.loads((looks / "round.json").read_text())["done"]
                except (OSError, ValueError):
                    done = []
                if "lift" in done and rel is None:
                    rel = seen_from(truth.now(), cam.faces[-1][1])
                    cam.place(None)
                if "carry" in done and cam.faces[-1][1] is None:
                    cam.place(on(truth.now(), rel))
                time.sleep(0.02)
        threading.Thread(target=pallet, daemon=True).start()
        if then is not None:
            threading.Thread(target=then, args=(p, looks, base / "logs"), daemon=True).start()
        return p

    with pytest.MonkeyPatch.context() as mp:
        mp.setattr(hil, "BLOCKS", cleared(face, mark, goes))
        mp.setattr(hil.tb, "open_press_board", lambda product: True)
        try:
            a = _attempt(run, base / "a", drive=drive, friction=STIFF, view="measured", real=True, load=load, bend=bend, lift=LIFT, time_s=1500.0)
        finally:
            if "cam" in kept:
                kept["cam"].ends.set()
        touched = _touched(a["truth_path"])
    cam, state = kept["cam"], json.loads((looks / "round.json").read_text())
    hit, last = struck(a["truth_path"], cam.faces, cam.shape), cam.faces[-1][1]
    put = None if len(cam.faces) < 3 else seen_from(goes, last)
    away = None if last is None else cam.shape.tip(seen_from(last, a["truth"]))
    evidence = {"done": state["done"], "tries": [(t["stage"], t["s"], t["code"]) for t in state["tries"]], "put_off": put, "tips_away_m": away,
                "touched": touched or hit, "looks": cam.asked, "why": [x for x in a["page"]["out"].splitlines() if "중단" in x]}
    rt_evidence._line({"pallet_round": a["page"]["code"]}, evidence)
    print(a["page"]["out"])
    print("ROUND", json.dumps(evidence, ensure_ascii=False, default=str), flush=True)
    return a, cam, evidence


def judge(a, cam, ev):
    assert ev["touched"] is None and a["page"]["code"] == 0, ev
    assert ev["done"][-1] == "down" and ev["tips_away_m"] > 0.35, ev
    x, y, w = ev["put_off"]
    assert math.hypot(x, y) < 0.35 and abs(math.degrees(w)) < 12.0, ev
    assert not a["r"].b.arbiter.armed and a["r"].b.arbiter.lease is None


@pytest.mark.slow
@pytest.mark.parametrize("name", ROUNDS)
def test_round(run, tmp_path, name):  # noqa: F811
    judge(*round_(run, tmp_path, ROUNDS[name], seed=int(os.environ.get("ROUND_SEED", "0"))))


@pytest.mark.slow
def test_a_round_a_stage_at_a_time(run, tmp_path):  # noqa: F811
    a, cam, ev = round_(run, tmp_path, ROUNDS["20-right"], calls=(("start", "--pause"), *[("next",)] * 6), seed=3)
    judge(a, cam, ev)
    assert ev["done"] == ["goto", "far", "near", "in", "lift", "carry", "down"], ev


@pytest.mark.slow
def test_a_round_broken_off_with_the_forks_half_in_goes_on(run, tmp_path):  # noqa: F811
    """Ctrl+C in the pocket: ``next`` comes out of it, looks again and ends the round."""
    def then(p, looks, logs):
        while p.poll() is None:
            for f in logs.glob("*_pallet_go_*.jsonl"):
                for line in f.read_text().splitlines():
                    if '"e": "do"' in line and (m := json.loads(line))["what"][0] == "in" and m["what"][1] < 0.0:
                        time.sleep(9.0)  # the steering is set first
                        subprocess.run(["pkill", "-INT", "-f", f"pallet_go.py.*{looks}"], check=False)
                        return
            time.sleep(0.1)
    a, cam, ev = round_(run, tmp_path, ROUNDS["0"], calls=(("start",), ("next",)), then=then, seed=4)
    judge(a, cam, ev)
    assert any(code not in (0, 3) for _, _, code in ev["tries"]), ev  # it was broken off
