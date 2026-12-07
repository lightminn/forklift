"""8.1 follow-up 2 (docs/plans/2026-12-08-motion-hold-diagnostics.md): the real core records what holds a transport or
return -- one ``motion_hold`` row on entry to a hold of the permission's own possible-motion checks and at most one a
second while holds continue, with every limit question of the tick, its answer's branch and the one that decided, the
possible motion, the tracker's own leg-end judgement and the cusp monitor; and each closed blocked replan's cells as
the planner was given them. Records only: nothing it adds changes a hold, a limit or a plan."""

import math
from types import SimpleNamespace

import numpy as np
from test_real_loop_blocked_replan import blocked_return, first_hold, now, rows
from test_real_loop_stop_replan import run_until

from forklift_core.planning.grid_collision import OccupancyGrid


def motion_rows(r):
    return [e for e in r.events if e.get("t") == "motion_hold"]


def slow_return(answer, *, where=lambda x: x < 0.9, branch="path", extra=None):
    """The full transport; in return_home where ``where(x)`` the layer allows ``answer`` m/s with "ok" (below any
    motion: the possible-motion checks hold) and leaves a ``last_answer`` naming ``branch`` (a callable of the tick
    count gives one per tick, every question of a tick the same)."""
    r, block = blocked_return(where=where)
    perm = r.core.obstacle["layer"].permission
    calls = {"n": 0, "t": None}

    def limit(*a, **k):
        if r.core.ms.phase == "return_home" and block["where"](float(k["current_pose"][0])):
            if a[0] != calls["t"]:
                calls["n"], calls["t"] = calls["n"] + 1, a[0]
            b_ = branch(calls["n"]) if callable(branch) else branch
            perm.last_answer = {"branch": b_, "value": answer, "path_left": 0.01, "arc_verified_m": 1.0,
                                **(extra(calls["n"]) if extra else {})}
            return answer, "ok"
        perm.last_answer = {"branch": "clear_end", "value": math.inf}
        return math.inf, "ok"
    r.core.obstacle["layer"].limit = limit
    return r


def held(r):
    return run_until(r, lambda rec: str(rec.reason).startswith("hold:") and "over_allowed" in str(rec.reason))


def test_a_possible_motion_hold_writes_a_row_naming_its_deciding_question():
    r = slow_return(0.004)
    held(r)
    run_until(r, lambda rec: motion_rows(r))
    row = motion_rows(r)[0]
    assert row["phase"] == "return_home" and row["why"] in ("residual_over_allowed", "measured_over_allowed")
    assert row["basis"][0] in ("residual", "measured") and row["direction"] in (1, -1)
    qs = row["questions"]
    assert qs and all({"role", "direction", "asked_mps", "kw", "allowed", "why", "answer"} <= set(q) for q in qs)
    decided = qs[row["decided_by"]]
    if row["basis"][0] == "measured":
        assert decided["role"].startswith("measured")
    else:
        assert decided["role"] == "driving"
    assert decided["answer"]["branch"] == "path" and decided["allowed"] == 0.004
    assert {"signed", "bound", "directions", "valid"} <= set(row["speed"])
    assert "motion" in row and "residual" in row and "commanded" in row and "outstanding" in row
    assert "tracker" in row and "cusp" in row and "sent" in row and "written" in row
    assert row["tracker"] is None or {"leg", "remaining_m", "window_m", "at_endpoint", "status", "cusp_pending"} <= set(
        row["tracker"])


def test_holds_go_on_at_most_one_row_a_second_with_their_counts():
    r = slow_return(0.004)
    held(r)
    t0 = now(r)
    run_until(r, lambda rec: now(r) - t0 > 4.5)
    out = motion_rows(r)
    assert 2 <= len(out) <= 7, len(out)
    gaps = np.diff([e["time"] for e in out])
    assert np.all(gaps >= 1.0 - 1e-9), gaps
    later = out[1]
    assert later["ticks"]["held"] > 0 and sum(v["ticks"] for v in later["by_limit"].values()) == later["ticks"]["held"]


def test_a_changed_bottleneck_under_the_same_hold_is_counted():
    """Codex plan r2 P2-3: the same why, basis and direction with the limiting branch changing every question."""
    r = slow_return(0.004, branch=lambda n: "path" if n % 2 else "stop_arc")
    held(r)
    t0 = now(r)
    run_until(r, lambda rec: now(r) - t0 > 2.5)
    keys = set()
    for e in motion_rows(r)[1:]:
        keys |= set(e["by_limit"])
    assert any("path" in k for k in keys) and any("stop_arc" in k for k in keys), keys


def test_the_same_branch_with_another_limiting_term_or_input_is_counted_apart():
    """Codex impl r1 P2-2: the same why, basis and branch, the limiting term changing every tick -- two keys, each
    with its own asked speed and the input it came from."""
    r = slow_return(0.004, branch="slack_end",
                    extra=lambda n: {"limited_by": "end_ahead" if n % 2 else "path_left"})
    held(r)
    t0 = now(r)
    run_until(r, lambda rec: now(r) - t0 > 2.5)
    slots = {}
    for e in motion_rows(r)[1:]:
        slots.update(e["by_limit"])
    assert any(":end_ahead:" in k for k in slots) and any(":path_left:" in k for k in slots), slots
    for k, v in slots.items():
        if k == "other":
            continue
        assert {"asked_mps", "allowed", "source", "bound", "commanded", "outstanding"} <= set(v), v
        assert k.endswith(f":{v['source']}:over={v['over']}") and v["source"] in ("bound", "command", "output", "bound+command",
                                                                  "bound+output", "command+output",
                                                                  "bound+command+output", "none")


def test_without_a_hold_no_row_and_the_state_key_is_cleared():
    r, block = blocked_return(where=lambda x: False)
    run_until(r, lambda rec: r.core.ms.phase == "return_home")
    t0 = now(r)
    run_until(r, lambda rec: now(r) - t0 > 2.0)
    assert motion_rows(r) == [] and "motion_hold_diag" not in r.core.state


def test_the_watch_and_the_simulation_do_not_record():
    """Only ``permission()`` on the real core records: ``_direction_limits`` without ``diag`` neither traces nor reads
    the layer's ``last_answer``."""
    r = slow_return(0.004)
    held(r)

    class Guard:
        def __getattr__(self, name):
            raise AssertionError(f"read {name}")
    layer = r.core.obstacle["layer"]
    keep = layer.permission
    layer.permission = Guard()
    try:
        speed = r.core.safety_speed()
        r.core._direction_limits(lambda d, c, **k: (0.004, "ok"), speed, 1, 0.06, {}, measured_kw={})  # noqa: SLF001
    finally:
        layer.permission = keep


def test_a_closed_blocked_replan_records_its_cells_as_the_planner_was_given_them():
    r, _ = blocked_return()
    perm = r.core.obstacle["layer"].permission
    perm.snapshot = SimpleNamespace(origin_x_m=-1.0, origin_y_m=-3.0, resolution_m=0.05)
    occ = np.zeros((200, 120), dtype=bool)
    occ[30, 60] = True  # the centre of cell (30, 60): x 0.525, y 0.025
    grid = OccupancyGrid(origin_x_m=-1.0, origin_y_m=-3.0, resolution_m=0.05, occupied=occ)
    keep = r.core.obstacle["layer"].limit

    def limit(*a, **k):
        out = keep(*a, **k)
        perm.last_answer = {"branch": "path", "value": out[0], "path_cells": ((30, 60), (31, 60))}
        return out
    r.core.obstacle["layer"].limit = limit
    real_payload = r.core._leg_payload  # noqa: SLF001

    def with_grid(*a, **k):
        p = real_payload(*a, **k)
        p["kwargs"]["occupancy"] = grid
        return p
    r.core._leg_payload = with_grid  # noqa: SLF001
    first_hold(r)
    run_until(r, lambda rec: rows(r) and rows(r)[0]["status"] != "asked")
    run_until(r, lambda rec: [e for e in r.events if e.get("t") == "blocked_replan"])
    out = [e for e in r.events if e.get("t") == "blocked_replan"][0]
    assert out["status"] == "same_path" and out["count"] == 1
    cells = out["cells"]
    assert cells["source"] == "path" and len(cells["cells_xy"]) == 2 and math.isclose(cells["cells_xy"][0][0], 0.525)
    sub = out["submits"]
    assert sub and sub[0]["states"] == ["occupied", "free"] and sub[0]["job"] is not None
    assert sub[0]["correction_changed"] is False


def cells_of(answer_fn, payload_fn=None):
    r, _ = blocked_return()
    perm = r.core.obstacle["layer"].permission
    perm.snapshot = SimpleNamespace(origin_x_m=-1.0, origin_y_m=-3.0, resolution_m=0.05)
    occ = np.zeros((200, 120), dtype=bool)
    occ[30, 60] = True
    grid = OccupancyGrid(origin_x_m=-1.0, origin_y_m=-3.0, resolution_m=0.05, occupied=occ)
    keep = r.core.obstacle["layer"].limit

    def limit(*a, **k):
        out = keep(*a, **k)
        perm.last_answer = answer_fn(out)
        return out
    r.core.obstacle["layer"].limit = limit
    real_payload = r.core._leg_payload  # noqa: SLF001

    def with_grid(*a, **k):
        p = real_payload(*a, **k)
        p["kwargs"]["occupancy"] = grid
        if payload_fn:
            payload_fn(r)
        return p
    r.core._leg_payload = with_grid  # noqa: SLF001
    first_hold(r)
    run_until(r, lambda rec: [e for e in r.events if e.get("t") == "blocked_replan"])
    return [e for e in r.events if e.get("t") == "blocked_replan"][0]


def test_an_arc_against_the_path_keeps_its_cells():
    """Codex impl r1 P2-1: ``against_path_arc`` and ``stop_arc_only`` decide by the arc -- its cells, not the path's
    (empty at a clear end)."""
    for b_ in ("against_path_arc", "stop_arc_only"):
        out = cells_of(lambda o, b_=b_: {"branch": b_, "value": o[0], "arc_cells": ((30, 60),), "path_cells": ()})
        assert out["cells"]["source"] == b_ and len(out["cells"]["cells_xy"]) == 1, out["cells"]


def test_a_correction_changed_before_the_submit_is_not_compared():
    """Codex impl r1 P2-3: the cells were seen on another correction -- the job's grid at those centres says nothing."""
    def moved(r):
        r.core.obstacle["applied"] = {"moved": True}
    out = cells_of(lambda o: {"branch": "path", "value": o[0], "path_cells": ((30, 60),)}, moved)
    sub = out["submits"][0]
    assert sub["correction_changed"] is True and sub["states"] == "not_comparable"


def test_a_need_closed_before_its_submit_records_not_submitted():
    r, _ = blocked_return()
    first_hold(r)
    run_until(r, lambda rec: rows(r))
    r.core._blocked_close(now(r), "timeout")  # noqa: SLF001 -- before the worker was asked
    run_until(r, lambda rec: [e for e in r.events if e.get("t") == "blocked_replan"])
    out = [e for e in r.events if e.get("t") == "blocked_replan"][0]
    assert out["status"] == "timeout" and out["submits"] == [] and out["not_submitted"] is True


def test_a_submit_without_occupancy_is_told_apart():
    r, _ = blocked_return()
    perm = r.core.obstacle["layer"].permission
    perm.snapshot = SimpleNamespace(origin_x_m=-1.0, origin_y_m=-3.0, resolution_m=0.05)
    keep = r.core.obstacle["layer"].limit

    def limit(*a, **k):
        out = keep(*a, **k)
        perm.last_answer = {"branch": "path", "value": out[0], "path_cells": ((30, 60),)}
        return out
    r.core.obstacle["layer"].limit = limit
    first_hold(r)
    run_until(r, lambda rec: [e for e in r.events if e.get("t") == "blocked_replan"])
    out = [e for e in r.events if e.get("t") == "blocked_replan"][0]
    assert out["submits"][0]["states"] == "no_occupancy"


def test_inputs_over_the_allowed_speed_split_one_source():
    """Codex impl r2 P2: the same deciding question, branch, term and source -- the residual output setting the asked
    speed -- with the bound once below and once above the allowed speed: once the output is gone, the first releases
    and the second holds, so they are two slots."""
    from forklift_core.live.real_loop import RealLoop

    q_ = {"role": "measured_reading", "direction": 1, "asked_mps": 0.018, "allowed": 0.010,
          "answer": {"branch": "slack_end", "limited_by": "end_ahead"}}

    def diag(bound):
        return {"speed": {"bound": bound, "directions": [1]}, "commanded": 0.0, "outstanding": {"1": 0.018}}
    low, low_in = RealLoop._motion_hold_key(diag(0.008), q_)  # noqa: SLF001
    high, high_in = RealLoop._motion_hold_key(diag(0.011), q_)  # noqa: SLF001
    assert low_in["source"] == high_in["source"] == "output"
    assert low != high and low_in["over"] == "output" and high_in["over"] == "bound+output"
