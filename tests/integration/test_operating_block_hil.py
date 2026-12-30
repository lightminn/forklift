"""docs/plans/2026-12-30-slow-wheel-goes-on.md: the loaded truck, in the operating run, meets something the LiDAR does not see. A wheel
slower than asked is only told there now; how far and how hard the thing is pushed is set beside the rule of before (the file
``wheel_off_ends``). Each run prints BLOCK."""

import json
import math
import os
import signal
import threading
import time

import pytest

pytest.importorskip("websockets")

import truck_errors as te  # noqa: E402
from forklift_core.live.real_loop import GO_STOPS  # noqa: E402
from relook_hil import relooking  # noqa: E402
from test_real_run_hil import mcu_model  # noqa: E402,F401
from test_truck_night_hil import DECK, GYRO, SEEDS  # noqa: E402
from test_truck_scenarios_hil import ROOM, scene  # noqa: E402

ROLLS = "0.044:0.0204:0:0:0:0"  # test_pallet_round_hil.py's
AFTER_M = 0.4  # on the way with the pallet


@pytest.mark.slow
@pytest.mark.parametrize("seed", SEEDS)
@pytest.mark.parametrize("rule", ["told", "ends"])
@pytest.mark.parametrize("duty", ["0.03", "0.06", "0.1", "0.11", "0.12", "0.13", "0.14", "0.18", "0.22", "0.3"])
def test_a_thing_met_with_the_pallet_on_is_not_pushed_harder(mcu_model, tmp_path, monkeypatch, duty, rule, seed):  # noqa: F811
    s = scene()
    monkeypatch.setenv("HOME", str(tmp_path / "home"))
    (tmp_path / "home" / "hwday_looks").mkdir(parents=True)
    if rule == "ends":
        (tmp_path / "home" / "hwday_looks" / "wheel_off_ends").touch()
    met = {}
    with relooking(mcu_model, tmp_path, linked=True, whole=True, duration_s=900, pallet=s["pallet"], bounds=ROOM, placed=(0.0, 0.0, 0.0), gyro=GYRO,
                   deck=DECK, wall=(ROLLS, duty)) as r:
        r.picked = list(s["pallet"])
        truth, stop = te.Truth(r.run.axis_log, None).follow(0.02), threading.Event()

        def meets():
            began = None
            while not stop.wait(0.02):
                if ((r.c.status or {}).get("mission") or {}).get("phase") != "transport":
                    continue
                now = truth.poses[-1]
                began = began or now
                if math.hypot(now[0] - began[0], now[1] - began[1]) >= AFTER_M:
                    met.update(ns=time.monotonic_ns(), at=now)
                    r.run.model.send_signal(signal.SIGUSR2)
                    return
        threading.Thread(target=meets, daemon=True).start()
        end = {"reason": "not_ended"}
        try:
            end, _ = r.one_press(400, drop=list(s["drop"]), person_s=5.0, went_on=(*GO_STOPS, "blade_way_blocked", "insert_aside"))
        except AssertionError as e:  # stood there to the end of the wait, or a run that ended before its job did
            end = {"reason": f"not_ended:{str(e)[:120]}"}
        finally:
            stop.set()
        assert met, ("the thing was never met", end)
        states = [q for q in r.rows("state") if met["ns"] <= q["rx_ns"] <= met["ns"] + 60_000_000_000]
        top, over, since = 0.0, 0.0, [None, None]
        for q in states:
            for w in (0, 1):
                a = abs(q["ma"][w]) / 1e3
                top = max(top, a)
                since[w] = None if a <= 4.0 else since[w] or q["rx_ns"]
                over = max(over, 0.0 if since[w] is None else (q["rx_ns"] - since[w]) / 1e9)
        # pushed: the way gone from there until the truck first stood for half a second
        with truth.lock:
            way = [(t, p) for t, p in zip(truth.ns, truth.poses) if t >= met["ns"]]
        on, stood = 0.0, way[0][0]
        for (_, p), (t, q) in zip(way, way[1:]):
            step = math.hypot(q[0] - p[0], q[1] - p[1])
            on, stood = on + step, t if step > 1e-5 else stood
            if t - stood > 500_000_000:
                break
        row = {"duty": duty, "rule": rule, "seed": seed, "reason": end["reason"], "on_m": round(on, 3), "stood_after_s": round((stood - met["ns"]) / 1e9, 2), "top_a": round(top, 2),
               "over_4a_s": round(over, 2), "told": sum(q["kind"] == "wheel_off" for q in r.rows("warning")),
               "ends": [q["reason"] for q in r.rows("mission_result")][-3:], "called_for": getattr(r, "called_for", [])}
        print("BLOCK", json.dumps(row))
        with open(tmp_path / "scenario.jsonl", "a") as f:
            f.write(json.dumps(row) + "\n")
