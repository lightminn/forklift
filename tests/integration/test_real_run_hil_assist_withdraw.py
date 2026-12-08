"""Hardware-day item 7 (docs/plans/2026-12-08-real-assist-withdraw.md 2, HIL): the operating console's [포크 빼기]
through the HIL command line on the MCU model.

1. The put-down pallet reflects (the S10-A copy's ``hil.placed_pallet_returns``): the withdraw check after the
   ``settled`` answer is blocked by the pallet's own returns over the forks, the button is offered, one press backs
   the forks out with the outline exempt (``exempt_cells`` recorded), the ``withdrawn`` answer closes the insert
   record and the return goes on.
2. Someone steps behind the truck after the put-down (``hil.after_placed_obstacles``): the press is taken, but the
   permission still stops the reverse short of the obstacle (outside the exempt outline), and the button comes back.

The synthetic LiDAR and SLAM prove nothing of position or contact (as test_real_run_hil_transport.py).
CPU: 4 CPUs or more, as test_real_run_hil.py."""

from __future__ import annotations

import signal
import subprocess
import sys
import time
from pathlib import Path

import pytest
import yaml

pytest.importorskip("websockets")

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "tests" / "integration"))
from test_real_run_hil import Runner, events, explained, mcu_model, start_s10  # noqa: E402,F401
from test_real_run_hil_transport import (  # noqa: E402
    FULL_DURATION_S, args_for, closed_record, record_status, session, transport_story)

from forklift_core.live import recovery_record as rec  # noqa: E402

# the truck puts the pallet down facing -y with its rear axle near (4.0, -0.23); the box's marks spread up to 0.20 m
# toward the truck (HIL 2026-12-08, ws1 wd_hil_51db79fd: a box at y 0.20-0.40 marked y 0.00-0.05, already inside the
# start's stop arc), so it stands 0.40 m back -- the reverse backs about 0.2 m before it stops
BEHIND = [4.0, 0.50, 0.40, 0.10]


def scene(tmp: Path, **hil) -> Path:
    data = yaml.safe_load((REPO / "config/real/s10a_hil.yaml").read_text())
    data["hil"].update(hil)
    out = tmp / "s10a_assist_hil.yaml"
    out.write_text(yaml.safe_dump(data, sort_keys=False))
    return out


def drive(c, run, state, until, timeout_s, press_limit=1):
    """Every operator request confirmed, the [포크 빼기] round pressed (up to ``press_limit`` times) until ``until(s,
    pressed)`` holds; (asked kinds, pressed rounds, the statuses seen with the button)."""
    asked, seen, pressed, offered = [], set(), [], []
    views = []  # the button's view each time it changed (the story's last reason the button was not offered)
    end = time.monotonic() + timeout_s
    while time.monotonic() < end:
        if run.proc.poll() is not None:
            break
        s = c.status
        a = None if s is None else s.get("assist_withdraw")
        v_ = None if a is None else (a.get("available"), a.get("offer"), a.get("cleared_occupied"))
        if not views or views[-1] != v_:
            views.append(v_)
        if a is not None and a.get("available") and a["offer"] not in offered:
            offered.append(a["offer"])  # before the stop condition: the round that ends the drive is one seen
        if s is not None and until(s, pressed):
            break
        if s is not None and s["permit"]["state"] == "LATCHED":
            break
        op = None if s is None else s.get("operator_request")
        if op is not None and op["serial"] not in seen:
            seen.add(op["serial"])
            r = c.ask("operator_answer", kind=op["kind"], serial=op["serial"], verdict="confirm")
            if not (r["t"] == "reject" and r.get("reason") in ("stale_operator_request", "no_operator_request")):
                assert r["t"] == "ack", r
                asked.append(op["kind"])
            continue
        if a is not None and a.get("available"):
            if len(pressed) < press_limit and a["offer"] not in pressed:
                r = c.ask("assist_withdraw", mission_id=s["mission"]["mission_id"], offer=a["offer"])
                if r["t"] == "ack":
                    pressed.append(a["offer"])
        time.sleep(0.05)
    run.views = views[-8:]
    return asked, pressed, offered


def stop(run):
    try:
        return run.finish(signal.SIGTERM, timeout=60), False
    except subprocess.TimeoutExpired:
        run.kill()
        return None, True


def test_the_put_down_pallets_own_returns_block_the_withdraw_and_one_press_takes_the_forks_out(mcu_model, tmp_path):
    out, state = tmp_path / "run", tmp_path / "state"
    out.mkdir()
    closed_record(state)
    run = Runner(mcu_model, out, duration_s=FULL_DURATION_S,
                 extra_args=[*args_for(state), "--s10a", str(scene(tmp_path, placed_pallet_returns=True))],
                 mode="default")
    opened = {"v": False}

    def closed_again(_s, _pressed):
        status_ = record_status(state)
        opened["v"] = opened["v"] or status_ == "open"
        return opened["v"] and status_ == "closed"
    with session(run) as c, explained(run):
        start_s10(c, answer=False)
        asked, pressed, offered = drive(c, run, state, closed_again, FULL_DURATION_S + 60)
        code, forced = stop(run)  # the delivery is closed: the return is the floor job's (plan 8.1 stays its own)
    rows = run.rows()
    story = f"{transport_story(rows)}; runner exit {code}; asked {asked}; pressed {pressed}; views {run.views}"
    assert not forced, story
    blocked = [w for w in events(rows, "warning") if w.get("kind") == "withdraw_blocked"]
    assert blocked and blocked[0].get("stage") == "after_settled", story
    assert pressed == offered[:1] and len(pressed) == 1, story
    exempted = events(rows, "exempt_cells")
    assert exempted and max(int(e["cells"]) for e in exempted) > 0, story
    final = rec.read_record(rec.RecordPaths(state / rec.RECORD_NAME, state / rec.LOCK_NAME))
    assert final.status == "closed" and final.closed["how"] == "withdrawn", (final, story)
    assert asked.count("withdrawn") == 1, story


def test_an_obstacle_behind_the_truck_still_stops_the_assisted_reverse_and_the_button_comes_back(mcu_model, tmp_path):
    out, state = tmp_path / "run", tmp_path / "state"
    out.mkdir()
    closed_record(state)
    run = Runner(mcu_model, out, duration_s=FULL_DURATION_S,
                 extra_args=[*args_for(state), "--s10a",
                             str(scene(tmp_path, placed_pallet_returns=True, after_placed_obstacles=[BEHIND]))],
                 mode="default")
    box = {}

    def came_back(s, pressed):
        a = s.get("assist_withdraw")
        return bool(pressed) and a is not None and a.get("available") and a["offer"] > pressed[0]
    with session(run) as c, explained(run):
        start_s10(c, answer=False)
        asked, pressed, offered = drive(c, run, state, came_back, FULL_DURATION_S + 60)
        box["status"] = c.status
        code, forced = stop(run)
    rows = run.rows()
    story = f"{transport_story(rows)}; runner exit {code}; asked {asked}; pressed {pressed}; offered {offered}; views {run.views}"
    assert not forced, story
    assert len(pressed) == 1 and len(offered) >= 2 and offered[-1] > pressed[0], story
    ticks = [r for r in rows if r.get("t") == "tick" and r.get("phase") == "withdraw"]
    assert ticks, story
    # the rear axle never backs the truck's rear (0.17 m behind it) into the box's near face (y = 0.40)
    assert max(float(r["rear"][1]) for r in ticks) < BEHIND[1] - BEHIND[3] - 0.17, story
    assert "withdrawn" not in asked, story
    # the stop is the obstacle's: an occupied / unknown hold in the withdraw after the press (Codex item 7 impl r1 P3)
    holds = [r for r in rows if r.get("t") == "motion_hold" and r.get("phase") == "withdraw"
             and r.get("why") in ("occupied", "unknown")]
    assert holds, story
    # Codex item 7 impl r4 P2-3: the box decided it, not the pallet's side -- the truck backed off the press and the
    # last hold's deciding cells are all the box's (HIL grid: origin (-2.0, -3.5) m, 0.05 m cells)
    assert max(float(r["rear"][1]) for r in ticks) - float(ticks[0]["rear"][1]) > 0.10, story
    qs, k = holds[-1].get("questions") or [], holds[-1].get("decided_by")
    decided = (qs[k].get("answer") or {}) if k is not None and 0 <= k < len(qs) else {}
    # the deciding question's own cells (r5 P2: a hold also comes from a positive limit under the possible motion)
    cells = [tuple(c) for c in decided.get("arc_cells" if decided.get("limited_by") == "arc" else "path_cells") or ()]
    # each cell's centre inside the box (x 4.0 +- 0.40, y 0.50 +- 0.10) grown by the marks' spread seen in this HIL
    # (0.20 m toward the truck; Codex r6)
    centres = [(-2.0 + (i + 0.5) * 0.05, -3.5 + (j + 0.5) * 0.05) for i, j in cells]
    grow = 0.20
    assert cells and all(abs(x - BEHIND[0]) <= BEHIND[2] + grow and abs(y - BEHIND[1]) <= BEHIND[3] + grow
                         for x, y in centres), (centres[:20], story)
