"""The day's stop check of the attended first tries (lead 2026-12-22): before a person lets the truck drive itself with
``--attended``, three stops are made while it drives by hand (~0.13 m/s) and read off the teleop record -- the console's
STOP, the MCU's USB cable pulled, the main power switched off. Distance and time are the wheels' own counts and the
record's own clock (C13's evidence of that day); nobody measures anything. A person's word is taken for one thing
only: that the wheels stood when the power, and with it the record, was gone.

``judge`` writes what ``tools/attended_stop_check.py`` saves; ``refusal`` is what the operating judgement
(``real_preconditions.attended_split``) reads of it: that every stop was made and passed, on this board and image,
within half a day."""

from __future__ import annotations

import json
import math
from pathlib import Path

from forklift_core.mcu_link.messages import wheel_count_delta

SCHEMA = "attended_stop_check/1"
KINDS = ("console_stop", "link_cut", "power_cut")
DRIVING_MPS = 0.05  # slower than this a stop shows nothing
REST_MPS = 0.005
LIMIT_M = 0.10  # the floor stops' own limit (order sheet 1.5: within 0.5 s and 10 cm)
MOVED_AGAIN_M = 0.01  # a disarmed truck that rolls this far did not stay stopped
GAP_NS = 500_000_000  # STATEs come every 10 ms: a silence this long is a link gone
BATTERY_LOST = 0.5  # of the reading before
MAX_AGE_S = 12 * 3600.0


class _State:
    __slots__ = ("ns", "mode", "faults", "counts", "v", "boot", "arm", "battery")

    def __init__(self, row: dict, radius_m):
        self.ns, self.mode, self.faults = int(row["host_ns"]), str(row["mode"]), tuple(row.get("fault_flags") or ())
        self.counts = (int(row["wheel_count_left"]), int(row["wheel_count_right"]))
        rates = (row.get("wheel_rate_left_rad_s"), row.get("wheel_rate_right_rad_s"))
        self.v = max((abs(float(w)) * r for w, r in zip(rates, radius_m, strict=True)
                      if w is not None and math.isfinite(float(w))), default=0.0)
        self.boot, self.arm, self.battery = row.get("boot_id"), row.get("arm_gen"), row.get("battery_adc")


def _distance(a: _State, b: _State, radius_m, counts_per_rev) -> float:
    """The farther wheel's way between two STATEs of one boot."""
    return max(abs(wheel_count_delta(q, p)) / c * 2 * math.pi * r
               for p, q, r, c in zip(a.counts, b.counts, radius_m, counts_per_rev, strict=True))


def _event(kind, before: _State, stop_model, **kw) -> dict:
    v = before.v
    model = v * float(stop_model["latency_s"]) + v * v / (2 * float(stop_model["decel_mps2"]))
    d = kw.get("distance_m")
    return {"kind": kind, "host_ns": before.ns, "speed_mps": round(v, 4), "distance_m": None, "time_s": None,
            "model_m": round(model, 4), "over_model": None if d is None else bool(d > model), "pass": True,
            "why": None, **kw}


def _after(kind, states, i, before: _State, radius_m, counts_per_rev, stop_model, **kw) -> dict:
    """The stop that began at ``before``, followed from ``states[i]`` until the truck stands and then until it is armed
    again (or the record ends)."""
    rest = next((s for s in states[i:] if s.v < REST_MPS or s.mode == "ARMED" and s.arm != before.arm), None)
    if rest is None or rest.v >= REST_MPS:
        far = _distance(before, (rest or states[-1]), radius_m, counts_per_rev) if states[i:] else None
        return _event(kind, before, stop_model, **{**kw, "distance_m": far, "pass": False, "why": "not_stopped"})
    d = _distance(before, rest, radius_m, counts_per_rev)
    out = _event(kind, before, stop_model, **{"time_s": round((rest.ns - before.ns) / 1e9, 3), **kw,
                                              "distance_m": round(d, 4)})
    k = states.index(rest, i)
    for s in states[k:]:
        if s.mode == "ARMED" and s.arm != before.arm or s.boot != rest.boot:
            break
        if _distance(rest, s, radius_m, counts_per_rev) > MOVED_AGAIN_M:
            return {**out, "pass": False, "why": "moved_again"}
    return {**out, "pass": False, "why": "too_far"} if d > LIMIT_M else out


def _driving(s: _State | None) -> bool:
    return s is not None and s.mode == "ARMED" and s.v >= DRIVING_MPS


def _record_events(rows, radius_m, counts_per_rev, stop_model, seen: bool) -> tuple:
    """``(events, last STATE)`` of one record's STOP, silences and lost battery."""
    states, stops = [], []
    for r in rows:
        if r.get("t") == "state":
            states.append(_State(r, radius_m))
        elif r.get("t") == "stopped" and str(r.get("reason")).startswith("stop:"):
            stops.append(len(states))
    args = (radius_m, counts_per_rev, stop_model)
    out = [_after("console_stop", states, i, states[i - 1], *args) for i in stops
           if i > 0 and _driving(states[i - 1])]
    best = None
    for i in range(1, len(states)):
        a, b = states[i - 1], states[i]
        if b.ns - a.ns > GAP_NS and _driving(a):
            if b.boot == a.boot and b.arm == a.arm:
                by = "command_timeout" if "COMMAND_TIMEOUT" in b.faults else "link_boundary"
                e = _after("link_cut", states, i, a, *args, by=by, time_s=None)  # when it stood inside the gap: unknown
                out.append(e if b.mode != "ARMED" else {**e, "pass": False, "why": "still_armed"})
            elif b.boot != a.boot:
                out.append(_power_gone(a, stop_model, seen))
        if b.battery is not None and a.boot == b.boot:
            if best and b.battery < BATTERY_LOST * best and _driving(a):
                out.append(_after("power_cut", states, i, a, *args))
                best = None
            elif best is not None or b.battery:
                best = max(best or 0, b.battery)
    return out, (states[-1] if states else None), (states[0] if states else None)


def _power_gone(before: _State, stop_model, seen: bool) -> dict:
    """The board lost its power while driving: its counts went with it, so a person says that it stood."""
    return _event("power_cut", before, stop_model, seen_stopped=bool(seen),
                  **({} if seen else {"pass": False, "why": "not_seen_stopped"}))


def judge(records, *, radius_m, counts_per_rev, stop_model, power_cut_seen_stopped: bool = False) -> dict:
    """The day's check from its teleop records (each a list of rows): every stop found, and whether all three kinds
    were made and all passed -- a failed one is not covered by a later good one."""
    records = sorted((list(r) for r in records), key=lambda r: float(r[0].get("start_wall") or 0.0))
    boards = {(r.get("serial"), r.get("product")) for rows in records for r in rows if r.get("t") == "usb_product"}
    if len(boards) != 1:
        raise ValueError(f"one board and image a check, not {len(boards)}: {sorted(map(str, boards))}")
    (serial, product), = boards
    items = {k: [] for k in KINDS}
    last_wall, prev = None, None
    for rows in records:
        head = rows[0]
        events, last, first = _record_events(rows, radius_m, counts_per_rev, stop_model, power_cut_seen_stopped)
        if first is not None and _driving(prev) and first.boot != prev.boot:
            events.insert(0, {**_power_gone(prev, stop_model, power_cut_seen_stopped), "host_ns": first.ns})
        prev = last if last is not None else prev
        for e in events:
            items[e["kind"]].append(e)
            wall = float(head["start_wall"]) + (e["host_ns"] - int(head["start_mono_ns"])) / 1e9
            last_wall = wall if last_wall is None else max(last_wall, wall)
    missing = [k for k in KINDS if not items[k]]
    return {"schema": SCHEMA, "board_serial": serial, "product": product, "last_event_wall": last_wall,
            "limit_m": LIMIT_M, "stop_model": dict(stop_model), "items": items, "missing": missing,
            "pass": not missing and all(e["pass"] for k in KINDS for e in items[k])}


def refusal(path, board: dict, now: float) -> tuple:
    """``(why, check)`` of a saved check for this board now: ``why`` None when it stands."""
    if path is None or not Path(path).is_file():
        return "missing", None
    try:
        d = json.loads(Path(path).read_text(encoding="utf-8"))
        if not isinstance(d, dict) or d.get("schema") != SCHEMA:
            return "schema", None
        if d.get("pass") is not True or d.get("missing") or \
                not all(d["items"][k] and all(e["pass"] is True for e in d["items"][k]) for k in KINDS):
            return "failed", d
        if not d.get("board_serial") or d["board_serial"] != board.get("usb_serial"):
            return "board_serial", d
        if not d.get("product") or d["product"] != board.get("usb_product"):
            return "product", d
        age = now - float(d["last_event_wall"])
        return (None if 0.0 <= age <= MAX_AGE_S else "old"), d
    except (OSError, ValueError, KeyError, TypeError):
        return "unreadable", None


__all__ = ["KINDS", "LIMIT_M", "MAX_AGE_S", "SCHEMA", "judge", "refusal"]
