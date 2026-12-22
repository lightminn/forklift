"""The day's stop check of the attended first tries (lead 2026-12-22): before a person lets the truck drive itself with
``--attended``, three stops are made while it drives by hand (~0.13 m/s) and read off the teleop records -- the
console's STOP, the command lost (the MCU's USB cable pulled, or the page gone quiet), the main power switched off.
Distance and time are the wheels' own counts and the record's own clock (C13's evidence of that day); nobody measures
anything.

What a record shows, read off the truck's own (2026-12-21 and -22, ``tests/fixtures/attended_stop``):

- a console STOP: the first cycle row whose ``mode`` is STOPPED, without ``stop`` (that field is a stop the bridge took
  itself: ``mcu_stopping``, ``speed_invalid``, ...), its reason in ``stopped_by`` a pressed one. The row before it still
  commands a speed (``target_mps``): one pressed after the drive was let go shows nothing. Nor does one the board did
  not stop for: it left ARMED under COMMAND_TIMEOUT or unseen in a silence, which is a lost command.
- a lost command: the board leaves ARMED under COMMAND_TIMEOUT, its STATEs going on or missing meanwhile. A silence it
  came back from without that flag is one only with the link's own ``disconnected``, or the person's word
  (``usb_pulled``): a gap in the record looks the same. One the link lost and the board stayed ARMED through failed.
  With a STOP pressed in that arming before the link was seen lost, only the flag tells (the board keeps it until the
  next ARM, ``drive.c`` ARM_CLEARS): without it the STOP's DISARM ended the arming.
- a power cut: the record ends without its footer while the truck rolls (it is on disk to its last fraction of a second,
  ``RecordWriter`` ``sync_every_s``) and the board starts anew after it. Its counts went with the power, so a person says
  that the wheels stood (``power_cut_stopped``). The new start's ``reset_cause`` is shown, not judged: POWER after a real
  cut (2026-12-21), SOFTWARE on four starts of those days, each of another image (so probably started by its flash).

The Jetson has no clock of its own across a power cut: it starts at 1970 and jumps once the network tells the time, and
the console starts before that. So a record's ``start_wall`` is taken only when it can be true; else the time comes from
this host's clock now, the same host boot's other records, or the file's last write (``_date``).

``judge`` writes what ``tools/attended_stop_check.py`` saves; ``refusal`` is what the operating judgement
(``real_preconditions.attended_split``) reads of it: that every stop was made and passed, on this board and image,
each within half a day."""

from __future__ import annotations

import json
import math
from pathlib import Path

from forklift_core.mcu_link.messages import wheel_count_delta

SCHEMA = "attended_stop_check/5"  # a change of the judgement is a new one: an earlier pass is not taken over
KINDS = ("console_stop", "command_loss", "power_cut")
DRIVING_MPS = 0.05  # slower than this a stop shows nothing
LIMIT_M = 0.10  # the floor stops' own limit (order sheet 1.5), at the check's speed; above 0.2 m/s the stop model's
STAND_NS, STAND_M = 200_000_000, 0.001  # it stands: no wheel goes farther than this for so long (5 mm/s)
MOVED_AGAIN_M = 0.01  # a stopped truck that rolls this far did not stay stopped ...
WATCH_NS = 5_000_000_000  # ... in the seconds after it stood (later a person may push it)
GAP_NS = 500_000_000  # STATEs come every 10 ms: a silence this long is a link gone, or a hole in the record
BATTERY_LOST = 0.5  # of the reading before
ROLLED_NS = 3_000_000_000  # a power cut while rolling: it rolled at most so long before the record's last STATE
MAX_AGE_S = 12 * 3600.0
CLOCK_SET_S = 1_796_083_200.0  # 2026-12-01: a wall time before it is a Jetson's clock not set yet


class Unreadable(ValueError):
    """Records this check cannot be made of; ``args[0]`` says why."""


class _State:
    __slots__ = ("ns", "mode", "faults", "counts", "v", "boot", "arm", "battery")

    def __init__(self, row: dict, radius_m):
        self.ns, self.mode, self.faults = int(row["host_ns"]), str(row["mode"]), tuple(row.get("fault_flags") or ())
        self.counts = (int(row["wheel_count_left"]), int(row["wheel_count_right"]))
        rates = (row.get("wheel_rate_left_rad_s"), row.get("wheel_rate_right_rad_s"))
        self.v = max((abs(float(w)) * r for w, r in zip(rates, radius_m, strict=True)
                      if w is not None and math.isfinite(float(w))), default=0.0)
        self.boot, self.arm, self.battery = row.get("boot_id"), row.get("arm_gen"), row.get("battery_adc")


class _Record:
    """One teleop record: its STATEs, and what its other rows say, each with the number of STATEs before it."""

    def __init__(self, rows, radius_m, counts_per_rev, mtime=None):
        rows = iter(rows)
        head = next(rows, {})
        if head.get("t") != "header":
            raise Unreadable("no_header")
        self.start_wall, self.ns0 = float(head["start_wall"]), int(head["start_mono_ns"])
        self.host_boot = head.get("host_boot_id") or id(self)  # its monotonic times belong to this boot
        self.offset_s = None  # wall time less monotonic, once ``_date`` knows it
        last = self.ns0
        self.radius_m, self.counts_per_rev = radius_m, counts_per_rev
        self.states, self.stops, self.lost, self.commands, self.boards = [], [], [], [], set()
        self.resets = {}  # each boot's reset_cause
        self.ended = False  # its footer was written: the console was closed, its power did not go
        mode, target = None, None
        for r in rows:
            kind = r.get("t")
            last = max(last, int(r.get("host_ns") or r.get("now_ns") or 0))
            if kind == "state":
                self.states.append(_State(r, radius_m))
                self.resets.setdefault(r.get("boot_id"), r.get("reset_cause"))
            elif kind == "usb_product":
                self.boards.add((r.get("serial"), r.get("product")))
            elif kind == "footer":
                self.ended = True
            elif kind is None and "now_ns" in r:  # one cycle of the bridge
                if r.get("mode") == "STOPPED" and mode != "STOPPED" and r.get("stop") is None \
                        and str(r.get("stopped_by")).startswith("stop:"):
                    self.stops.append((len(self.states), abs(target or 0.0) > 0.0, len(self.states) not in self.lost))
                mode, target = r.get("mode"), r.get("target_mps")
                if "disconnected" in (r.get("link_events") or ()):
                    self.lost.append(len(self.states))
                if r.get("teleop_age_ms") is not None:
                    self.commands.append((len(self.states), int(r["now_ns"] - float(r["teleop_age_ms"]) * 1e6)))
        self.written = None if mtime is None else float(mtime()) - last / 1e9  # asked once the rows are read

    def go_on(self, other: _Record) -> None:
        """``other`` goes on where this one ended: the console turned its record over, or was started again."""
        n = len(self.states)
        self.states += other.states
        self.stops += [(n + i, held, linked) for i, held, linked in other.stops]
        self.lost += [n + i for i in other.lost]
        self.commands += [(n + i, ns) for i, ns in other.commands]
        self.ended = other.ended

    def wall(self, ns: int) -> float:
        return self.offset_s + ns / 1e9

    def distance(self, a: _State, b: _State) -> float:
        """The farther wheel's way between two STATEs of one boot, by its counts."""
        return max(abs(wheel_count_delta(q, p)) / c * 2 * math.pi * r
                   for p, q, r, c in zip(a.counts, b.counts, self.radius_m, self.counts_per_rev, strict=True))

    def stand(self, i: int, before: _State) -> int | None:
        """The first STATE from ``i`` on where the wheels' counts stood still, before another arming or boot."""
        s = self.states
        end = next((k for k in range(i, len(s)) if s[k].boot != before.boot or s[k].mode == "ARMED"
                    and s[k].arm != before.arm), len(s))
        for k in range(i, end):
            for j in range(k + 1, end):
                if self.distance(s[k], s[j]) > STAND_M or s[j].ns - s[j - 1].ns > GAP_NS:  # nobody saw it stand in a gap
                    break
                if s[j].ns - s[k].ns >= STAND_NS:
                    return k
        return None


def _date(records, here) -> None:
    """Each record's wall clock, one offset a host boot: this host's own now (``here``: boot id, wall s, monotonic ns),
    else a ``start_wall`` taken with the clock set, else the time of the file's last write."""
    offsets = {}
    if here is not None and here[1] >= CLOCK_SET_S:
        offsets[here[0]] = here[1] - here[2] / 1e9
    for r in records:
        if r.start_wall >= CLOCK_SET_S:
            offsets.setdefault(r.host_boot, r.start_wall - r.ns0 / 1e9)
    for r in records:
        if r.written is not None and r.written + r.ns0 / 1e9 >= CLOCK_SET_S:
            offsets.setdefault(r.host_boot, r.written)
    for r in records:
        if r.host_boot not in offsets:
            raise Unreadable("undated")
        r.offset_s = offsets[r.host_boot]


def _driving(s: _State | None) -> bool:
    return s is not None and s.mode == "ARMED" and s.v >= DRIVING_MPS


def _rolled(states) -> _State | None:
    """The last STATE the truck was driven at, when that is within ``ROLLED_NS`` of the last one."""
    for s in reversed(states):
        if states[-1].ns - s.ns > ROLLED_NS:
            return None
        if _driving(s):
            return s
    return None


def _model(v: float, stop_model) -> float:
    return v * float(stop_model["latency_s"]) + v * v / (2 * float(stop_model["decel_mps2"]))


def _event(kind, rec: _Record, before: _State, stop_model, **kw) -> dict:
    v = before.v
    model = _model(v, stop_model)
    d = kw.get("distance_m")
    return {"kind": kind, "host_ns": before.ns, "wall": rec.wall(before.ns), "speed_mps": round(v, 4),
            "distance_m": None, "time_s": None, "model_m": round(model, 4),
            "over_model": None if d is None else bool(d > model), "pass": True, "why": None, **kw}


def _after(kind, rec: _Record, i: int, stop_model, **kw) -> dict:
    """The stop that began at the STATE before ``i``: how far and how long until the counts stood, and that they did
    for the seconds after."""
    s, before = rec.states, rec.states[i - 1]
    k = rec.stand(i, before)
    # driven faster than the check asks (a real one: 0.44 m/s), the distance grows with it: held to the stop model,
    # which passes 10 cm at 0.2 m/s
    limit = max(LIMIT_M, _model(before.v, stop_model))
    if k is None:
        far = max((rec.distance(before, x) for x in s[i:] if x.boot == before.boot), default=None)
        return _event(kind, rec, before, stop_model, **{**kw, "distance_m": None if far is None else round(far, 4),
                                                        "pass": False, "why": "too_far" if (far or 0.0) > limit else "not_stopped"})
    d = max(rec.distance(before, x) for x in s[i:k + 1])  # the farthest it went, not where it rolled back to
    seen = "time_s" if s[k].ns - s[k - 1].ns <= GAP_NS else "time_at_most_s"  # it stood somewhere in the gap
    out = _event(kind, rec, before, stop_model, **{seen: round((s[k].ns - before.ns) / 1e9, 3), **kw,
                                                   "distance_m": round(d, 4)})
    for x in s[k:]:
        if x.boot != before.boot or x.mode == "ARMED" and x.arm != before.arm or x.ns - s[k].ns > WATCH_NS:
            break
        if rec.distance(s[k], x) > MOVED_AGAIN_M:
            return {**out, "pass": False, "why": "moved_again"}
    return {**out, "pass": False, "why": "too_far"} if d > limit else out


def _since_command(rec: _Record, i: int) -> dict:
    """How long and how far the truck had gone on since the last command the bridge took: up to the page's own command
    age (0.84 s) before the board gives up. Recorded, not judged."""
    ns = next((t for n, t in reversed(rec.commands) if n <= i), None)
    before = rec.states[i - 1]
    a = None if ns is None else next((s for s in rec.states[:i] if s.ns >= ns and s.boot == before.boot), None)
    if a is None:
        return {}
    return {"since_command_s": round((before.ns - ns) / 1e9, 3), "since_command_m": round(rec.distance(a, before), 4)}


def _board_gave_up(s, i: int) -> bool:
    """Whether the board, driven at the STATE before ``i``, left ARMED for want of commands or unseen in a silence."""
    k = next((k for k in range(i, len(s)) if s[k].mode != "ARMED" or s[k].boot != s[i - 1].boot), None)
    return k is not None and ("COMMAND_TIMEOUT" in s[k].faults and "COMMAND_TIMEOUT" not in s[i - 1].faults
                              or s[k].ns - s[k - 1].ns > GAP_NS)


def _stop_sent(rec: _Record, i: int) -> bool:
    """Whether a STOP was pressed in the arming the silence before ``i`` began in, with the link not yet seen lost: its
    DISARM may have reached the board, which then says so only in the first STATE after."""
    s, a = rec.states, rec.states[i - 1]
    return any(linked and 0 < k <= i and (s[k - 1].boot, s[k - 1].arm) == (a.boot, a.arm)
               for k, _held, linked in rec.stops)


def _record_events(rec: _Record, stop_model, usb_pulled: bool, power_cut_stopped: bool) -> tuple:
    """``(events, silences nothing explains, stops that show nothing and why)`` of one record."""
    s = rec.states
    out, idle = [], []
    for i, held, _linked in rec.stops:
        if 0 < i < len(s) and _driving(s[i - 1]):
            why = "released" if not held else "board_gave_up" if _board_gave_up(s, i) else None
            if why is None:
                out.append(_after("console_stop", rec, i, stop_model))
            else:
                idle.append({"kind": "console_stop", "why": why, "wall": rec.wall(s[i - 1].ns)})
    unexplained, best = [], None
    for i in range(1, len(s)):
        a, b = s[i - 1], s[i]
        if a.boot != b.boot:
            best = None
            _power_gone(rec, s[:i], stop_model, power_cut_stopped, rec.resets.get(b.boot), out, idle)
            continue
        silent = b.ns - a.ns > GAP_NS
        if _driving(a) and b.arm == a.arm:
            by = "command_timeout" if "COMMAND_TIMEOUT" in b.faults and "COMMAND_TIMEOUT" not in a.faults else (
                None if not silent or b.mode == "ARMED" else
                "usb_lost" if i in rec.lost else "said" if usb_pulled else None)
            if by in ("usb_lost", "said") and _stop_sent(rec, i):
                idle.append({"kind": "command_loss", "why": "stop_pressed", "wall": rec.wall(a.ns)})
            elif by is not None:
                out.append(_after("command_loss", rec, i, stop_model, by=by, **_since_command(rec, i)))
            elif silent and i in rec.lost and b.mode == "ARMED":
                out.append(_event("command_loss", rec, a, stop_model, by="usb_lost", distance_m=round(rec.distance(a, b), 4),
                                  **{"pass": False, "why": "still_armed"}))
            elif silent:
                unexplained.append({"host_ns": a.ns, "wall": rec.wall(a.ns), "silent_s": round((b.ns - a.ns) / 1e9, 3),
                                    "still_armed": b.mode == "ARMED"})
        if b.battery is not None:
            # the main power gone under a board the USB keeps alive: the counts go on, so the way is measured
            low = best and b.battery < BATTERY_LOST * best
            if low and _driving(a) and all(x.battery is not None and x.battery < BATTERY_LOST * best
                                           for x in s[i:] if x.boot == b.boot and x.ns - b.ns <= GAP_NS):
                e = _after("power_cut", rec, i, stop_model, said_stopped=bool(power_cut_stopped))
                if e["why"] == "not_stopped" and not any(x.boot == b.boot and x.ns - b.ns > ROLLED_NS for x in s[i:]):
                    e["counts_end_at_boot"] = b.boot  # its own power going too would tell why: _power_gone then judges it
                out.append(e if power_cut_stopped or not e["pass"] else {**e, "pass": False, "why": "not_said"})
                best = None
            elif not low:
                best = max(best or 0, b.battery)
    return out, unexplained, idle


def _power_gone(rec: _Record, states, stop_model, said: bool, reset, out: list, idle: list) -> None:
    """The board started anew after ``states``: a power cut while it rolled when they end so (into ``out``; its counts
    went with the power, so a person says that the wheels stood), else a truck switched off standing (``idle``)."""
    before = _rolled(states)
    if before is None:
        idle.append({"kind": "power_cut", "why": "stood", "wall": rec.wall(states[-1].ns)})
    else:
        # the same cut by the battery's reading, its counts gone with the board before it was seen to stand
        out[:] = [e for e in out if e.get("counts_end_at_boot", before) != before.boot]
        out.append(_event("power_cut", rec, before, stop_model, said_stopped=bool(said), reset_cause=reset,
                          **({} if said else {"pass": False, "why": "not_said"})))


def judge(records, *, radius_m, counts_per_rev, stop_model, usb_pulled: bool = False,
          power_cut_stopped: bool = False, mtimes=None, here=None) -> dict:
    """The day's check from its teleop records (each its rows, read once): every stop found, and whether all three kinds
    were made and all passed -- a failed one is not covered by a later good one. ``usb_pulled``, ``power_cut_stopped``:
    what the person says happened, where the records cannot. ``mtimes``: per record a call for its file's last write;
    ``here``: this host's ``(boot id, wall s, monotonic ns)`` now (``_date``)."""
    records = list(records)
    records = [_Record(r, radius_m, counts_per_rev, m)
               for r, m in zip(records, mtimes or [None] * len(records), strict=True)]
    records = [r for r in records if r.states]
    if not records:
        raise Unreadable("no_states")
    if any(not r.boards or any(not serial or not product for serial, product in r.boards) for r in records):
        raise Unreadable("board_unnamed")  # each record names its board: a serial from one says nothing of another
    boards = set().union(*(r.boards for r in records))
    if len(boards) != 1:
        raise Unreadable("two_boards")
    (serial, product), = boards
    _date(records, here)
    records.sort(key=lambda r: r.wall(r.ns0))
    whole = records[:1]
    for r in records[1:]:
        if (r.host_boot, r.states[0].boot) == (whole[-1].host_boot, whole[-1].states[-1].boot):
            whole[-1].go_on(r)  # a stop begun in one record may be seen to stand only in the next
        else:
            whole.append(r)
    items, unexplained, uncounted, prev = {k: [] for k in KINDS}, [], [], None
    for rec in whole:
        events, silent, idle = _record_events(rec, stop_model, usb_pulled, power_cut_stopped)
        boot = rec.states[0].boot
        if prev is not None and not prev.ended and boot != prev.states[-1].boot:
            _power_gone(prev, prev.states, stop_model, power_cut_stopped, rec.resets.get(boot), items["power_cut"], idle)
        prev = rec
        unexplained += silent
        uncounted += idle
        for e in events:
            items[e["kind"]].append(e)
    missing = [k for k in KINDS if not items[k]]
    return {"schema": SCHEMA, "board_serial": serial, "product": product, "limit_m": LIMIT_M,
            "stop_model": dict(stop_model), "said": {"usb_pulled": bool(usb_pulled),
                                                     "power_cut_stopped": bool(power_cut_stopped)},
            "items": items, "unexplained_silences": unexplained, "not_counted": uncounted, "missing": missing,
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
        if now < CLOCK_SET_S:
            return "clock", d  # this host's clock is not set yet: no age can be told
        # each stop made today by its own time: a stop of yesterday beside one of today is yesterday's
        ages = [now - max(float(e["wall"]) for e in d["items"][k]) for k in KINDS]
        return (None if all(0.0 <= a <= MAX_AGE_S for a in ages) else "old"), d
    except (OSError, ValueError, KeyError, TypeError):
        return "unreadable", None


__all__ = ["CLOCK_SET_S", "KINDS", "LIMIT_M", "MAX_AGE_S", "SCHEMA", "Unreadable", "judge", "refusal"]
