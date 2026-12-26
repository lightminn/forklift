"""The two-pallet mock day's judge (tests/integration/mock_day/judge_two.py) tells a run that did not do it."""

import json
import math
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "integration" / "mock_day"))
import judge_two  # noqa: E402

DOWN, REL = -math.pi / 2, (1.282, 0.003, 0.0)  # the truck's yaw at a drop; a carried pallet from the rear axle
S = 10 ** 9


def day(tmp_path, monkeypatch, home=((0.0, 0.0, 0.0),) * 2, way_home=None, steps_off=0, returned=True, stop=None, rel=REL):
    """A run by its poses, 1 s each (the ones of ws1 29797): pick, carry, put down, out, home -- twice."""
    w = tmp_path / "w1"
    w.mkdir(parents=True)
    rows, events, said, t = [(0, 0.0, 0.0, 0.0)], [{"event": "world_up", "mono_ns": 0, "pallets": [[3.6, 0, 0]]}], [], 0

    def at(pose):
        nonlocal t
        rows.extend((t + k * S // 5, *pose) for k in range(5, 10))
        t += 2 * S

    for n, x in enumerate((3.5, 4.6), 1):
        if n == 2:
            events.append({"event": "put", "mono_ns": t, "pallet": [3.6, 0, 0], "before": [3.5, -1.516, DOWN], "id": 1})
        said.append({"what": "the job begins", "n": n, "mono": t / S, "mark": [3.6, 0, 0], "pallet": [3.6, 0.05, 0]})
        at((2.318, 0.0, 0.0))
        events.append({"event": "lifted", "mono_ns": t, "pallet_in_rear": list(rel), "taken": True, "least_gap_m": 0.05, "id": n - 1})
        at((1.69, 0.0, 0.0))
        at((x, -0.234, DOWN))
        events.append({"event": "lowered", "mono_ns": t, "pallet": [x, -1.516, DOWN], "carried": True, "id": n - 1})
        at((x, 0.3, DOWN))
        events.append({"event": "forks_out", "mono_ns": t, "least_gap_m": 0.05})
        at((x, 0.3, DOWN))
        at((x, 0.3, DOWN))
        if way_home and n == 2:
            at(way_home)
        at(home[n - 1])
        if returned:
            said.append({"what": "phase", "n": n, "phase": "return_home"})
        said.append({"what": "the mission ended", "n": n, "end_reason": "complete", "took_s": 1.0, "truth": list(home[n - 1])})
    events.append({"event": "world_down", "mono_ns": t, "whole": True})
    (w / "events.jsonl").write_text("\n".join(map(json.dumps, events)))
    (w / "truth.csv").write_text("mono_ns,x,y,yaw\n" + "\n".join(",".join(map(str, r)) for r in rows) + "\n")
    (w / "person_two.json").write_text(json.dumps({"stopped": None, "events": said, "spots": [
        [[3.6, 0, 0], [3.5, -1.5, -90]], [[3.6, 0, 0], [4.6, -1.5, -90]]]}))
    (w / "person_mode_off_1.json").write_text(json.dumps({"stop_not_confirmed": stop} if stop else {}))
    (tmp_path / "steps.tsv").write_text(f"hub_operating\t0\t3\noperate\t0\t9\nhub_off2\t{steps_off}\t1\n")
    monkeypatch.setattr(sys, "argv", ["judge_two.py", str(w)])
    code = judge_two.main()
    return code, json.loads((w / "judge_two.json").read_text())


def test_both_carried_and_home_is_complete(tmp_path, monkeypatch):
    code, out = day(tmp_path, monkeypatch)
    assert code == 0 and out["complete"] and not out["collision"], out
    with open(tmp_path / "steps.tsv", "a") as f:
        f.write("config_s10\t0\t2\n")  # MOCK_PLAY_ENTRY's own step
    assert judge_two.main() == 0


@pytest.mark.parametrize("off", [dict(home=((0.0, 0.0, 0.0), (4.6, 0.3, DOWN))), dict(returned=False), dict(steps_off=1),
                                 dict(home=((0.0, 0.0, 0.0), (0.1004, 0.0, 0.0))),
                                 dict(stop={"mode": "operating", "confirmed": False})])
def test_not_home_or_not_ended_is_not_complete(tmp_path, monkeypatch, off):
    code, out = day(tmp_path, monkeypatch, **off)
    assert code == 1 and not out["complete"]


def test_the_way_home_through_its_own_pallet_is_a_collision(tmp_path, monkeypatch):
    code, out = day(tmp_path, monkeypatch, way_home=(4.6, -1.5, 0.0))
    assert code == 1 and out["collision"] and out["pallets"][1]["truck_to_it_after_m"] == 0.0


def test_a_pallet_taken_from_where_it_was_put_and_one_that_stood_by(tmp_path, monkeypatch):
    """The second job takes the first one's pallet again: it is none of the others, wherever the truck passes; another that
    stands where the truck drives is met."""
    code, out = day(tmp_path, monkeypatch)
    assert [r["pallet"] for r in out["pallets"]] == [0, 1] and out["pallets"][1]["loaded_to_others_m"] > 0
    assert out["pallets"][0]["mark_off"] == {"cm": 5.0, "deg": 0.0} and out["pallets"][0]["others_m"] is None
    w = tmp_path / "w1"
    ev = [json.loads(x) for x in (w / "events.jsonl").read_text().splitlines()]
    said = json.loads((w / "person_two.json").read_text())
    said["spots"][1] = {"pallet": "put", "turn": 8.0, "drop": [4.6, -1.5, -90]}
    (w / "person_two.json").write_text(json.dumps(said))
    again = [{**e, "id": 0, **({"event": "turned"} if e["event"] == "put" else {})} if "id" in e else e for e in ev]
    (w / "events.jsonl").write_text("\n".join(map(json.dumps, again)))
    assert judge_two.main() == 0
    out = json.loads((w / "judge_two.json").read_text())
    assert [r["pallet"] for r in out["pallets"]] == [0, 0] and out["pallets"][1]["others_m"] is None
    again[0]["pallets"].append([2.3, 0.0, 0.0])
    (w / "events.jsonl").write_text("\n".join(map(json.dumps, again)))
    assert judge_two.main() == 1 and json.loads((w / "judge_two.json").read_text())["collision"]


def test_a_carried_pallet_counts_as_it_lies_on_the_forks():
    """Codex #999 round 1: turned by 3 deg on the forks its corner is at x 5.61 m, past the block's face at 5.60."""
    rows, block = np.array([[0.0, 4.02, 0.0, 0.0]] * 5), [(5.8, 0.0, 0.0, 0.2, 1.0)]
    assert judge_two.gap(rows, [(1.27, 0.0, 0.0, 0.3, 0.4)], block) == pytest.approx(0.01, abs=1e-3)
    assert judge_two.gap(rows, [(1.27, 0.0, math.radians(3), 0.3, 0.4)], block) == 0.0


def test_a_stand_is_met_by_what_is_low_enough(monkeypatch):
    """A 10 cm stand before the truck: the body never, the forks while they are down, the load while it rides low."""
    monkeypatch.setattr(judge_two.world, "STANDS", [(1.5, 0.0, 0.0, 0.1, 0.25, 0.25)])
    rows = lambda *x_lift: np.array([[k * S, x, 0, 0, 0, 0, 0, z] for k, (x, z) in enumerate(x_lift)], float)  # noqa: E731
    up = {"event": "lifted", "mono_ns": 0, "taken": True, "pallet_in_rear": REL}
    down = {"event": "lowered", "mono_ns": 2 * S, "surface_m": 0.1, "pallet": [1.5, 0.0, 0.0]}
    (r,) = judge_two.stands(rows((-1, .24), (0, .24), (0, .15), (0, .1), (0, .1), (0, .1), (0, .1), (0, .1), (0, .1), (-1, .1), (-1, 0)),
                            [up, down, {"event": "forks_out", "mono_ns": 9 * S}])
    assert r["body_m"] == pytest.approx(0.32) and r["forks_m"] == pytest.approx(0.96) and r["load_m"] is None
    assert r["forks_over_it_m"] == [0.0, 0.0]
    (r,) = judge_two.stands(rows((-1, .12), (0, .12), (0, .0), (0, 0)), [up, down])
    assert r["forks_m"] == 0.0 and r["load_m"] == 0.0 and "forks_over_it_m" not in r
    half = judge_two.world.FORK_Y[0] - judge_two.world.FORK_Y[1] - 0.01  # between the blades
    monkeypatch.setattr(judge_two.world, "STANDS", [(1.2, 0.0, 0.0, 0.1, 0.1, half), (4.0, 0.0, 0.0, 0.1, 0.25, 0.25)])
    between, other = judge_two.stands(rows(*[(0, 0.1)] * 9), [up, down, {"event": "forks_out", "mono_ns": 8 * S}])
    assert between["forks_m"] is None and "forks_over_it_m" not in other  # put on neither
    (between, _other) = judge_two.stands(rows((0, 0), (0, 0)), [])
    assert between["forks_m"] == pytest.approx(0.01, abs=1e-3)


def test_a_touch_between_two_tenths_of_a_second_counts():
    """Codex #999 round 2: the truth comes at 50 Hz, and every row is asked."""
    rows = np.array([[k, 4.0 + (0.02 if k == 3 else 0.0), 0.0, 0.0] for k in range(6)])
    assert judge_two.gap(rows, judge_two.TRUCK, [(5.5, 0.0, 0.0, 0.2, 0.2)]) == 0.0


def test_the_stops_on_the_way_are_in_a_table_with_what_came_of_them(tmp_path):
    """The rows of ws1 29839: one replanned, one that ended the mission with its replans spent."""
    run = tmp_path / "home/hwday/operating/run_1"
    run.mkdir(parents=True)
    stall = {"t": "cusp_stall", "reason": "cusp_pending", "phase": "transport", "leg": 2, "position_error_m": 0.0284,
             "yaw_error_rad": -0.0778, "time_s": 1191.85}
    warn = {"t": "warning", "kind": "cusp_off_tolerance", "mission_id": "m2", "phase": "transport", "leg": 2}
    rows = [{"t": "state"}, stall, {**warn, "replan_asked": True},
            {**stall, "phase": "return_home", "leg": 3, "reason": "no_progress", "position_error_m": 0.0538, "yaw_error_rad": 0.057},
            {**warn, "phase": "return_home", "leg": 3}, {"t": "mission_result", "mission_id": "m2", "stop_replans": [{"phase": "transport"}] * 2}]
    (run / "run.jsonl").write_text("\n".join(map(json.dumps, rows)) + '\n{"t": "cusp_stall", "cut')
    (run / "slam/bridge").mkdir(parents=True)
    (run / "slam/bridge/events.json").write_text('{"counts": {"resent": 1}}')
    got = judge_two.cusps(tmp_path)
    assert [(r["mission"], r["phase"], r["off_cm"], r["off_deg"], r["then"]) for r in got["stops"]] == [
        ("m2", "transport", 2.8, -4.5, "replanned"), ("m2", "return_home", 5.4, 3.3, "ended")]
    assert got["replans"] == {"m2": {"transport": 2}} and got["resent"] == 1
    assert judge_two.cusps(tmp_path / "none") == {"stops": [], "replans": {}, "resent": None}
