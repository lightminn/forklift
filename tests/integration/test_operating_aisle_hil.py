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

import pytest
import yaml
from forklift_core.plant import steer_link
from test_narrow_aisle_hil import CASES, DEPTH, place
from test_real_run_hil import HIL_YAML, Runner, events, explained, mcu_model  # noqa: F401
from test_real_run_hil_transport import answer_until_ended, args_for, closed_record, last_end, session, transport_story

WIDTH = 0.455  # the bundled pallet's
TIME_S = float(os.environ.get("OP_AISLE_TIME_S", "1500"))


def scene(name: str) -> dict:
    scale, opposite, _, _, wide = CASES[name.removesuffix("-seen")]
    walls, blocks, zone, face, drop, _ = place(scale, opposite, wide)
    middle = lambda f: [f[0], f[1] + DEPTH / 2, math.pi / 2]  # noqa: E731
    d = yaml.safe_load(HIL_YAML.read_text())
    d.update(bounds=[zone[0], zone[1], zone[2], zone[3]], check_pallet_pose=middle(face), start_rear=[0.0, 0.0, 0.0], wait_pose=[0.0, 0.0, 0.0])
    d["pallet"].update(depth_m=DEPTH, width_m=WIDTH)
    d["destination"]["pose"] = middle(drop)
    d["hil"] = {"obstacles": [[(a + b) / 2, (c + e) / 2, (b - a) / 2, (e - c) / 2] for a, b, c, e in [*walls, *blocks]],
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
@pytest.mark.parametrize("name", ["block-3.50", "block-2.12", "block-1.98", "block-1.98-seen"])
def test_the_aisle_in_the_operating_mode(mcu_model, tmp_path, name):  # noqa: F811
    out, state, cfg = tmp_path / "run", tmp_path / "state", tmp_path / "aisle.yaml"
    out.mkdir()
    closed_record(state)
    d = scene(name)
    cfg.write_text(yaml.safe_dump(d))
    t0 = time.monotonic()
    run = Runner(mcu_model, out, duration_s=TIME_S, mode="default",
                 extra_args=[*args_for(state), "--config", str(cfg), "--narrow-aisle", "on", "--steer-link", str(steer_link.DEFAULT_PATH)],
                 model_args=("--steer-link", steer_link.load(steer_link.DEFAULT_PATH, use="loose").model_arg()))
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
    print("OPERATING", json.dumps({"case": name, "whole_s": round(time.monotonic() - t0), "stages": [(p, round((b - a) / 1e9)) for p, a, b in spans],
                                   "ticks_s": round((ticks[-1]["ns"] - first) / 1e9), "answered": answered, "end": end.get("reason"),
                                   "results": end.get("results")}, ensure_ascii=False, default=str), flush=True)
    print("STORY", transport_story(rows), flush=True)
    assert end["reason"] == "mission_done" and [(e["outcome"], e["reason"]) for e in end["results"]][-1:] == [("done", "complete")], transport_story(rows)
