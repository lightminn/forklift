#!/usr/bin/env python3
"""The lift's gear ratio and signs from one record (docs/plans/2026-12-08-real-hwday-operating-lines.md 1.0, lift L2a
pre-measurement; docs/plans/2026-12-08-lift-l2a-multiturn-control.md).

The lift KTH turns with the motor shaft, so ``STATE.lift_count`` (the L1a multi-turn count, every image since v4) is
the lift's travel in counts (4096 a sensor turn). Move the forks to a few tape heights and let them rest about a
second at each, with a record running -- the teleop console records every session (``~/teleop_runs/teleop_<date>_<pid>
/teleop.jsonl``), ``tools/bringup.py record`` does the same with the console stopped. Then:

  python tools/hwday/lift_ratio.py <record>                                   # the rests, numbered
  python tools/hwday/lift_ratio.py <record> --pick 0,2,3,5 --tape-cm 0,10,15,24.5

prints ``turns_per_m`` (|counts a metre| / 4096) and ``count_sign`` (+1 when the count rises as the forks rise),
fitted over at least three different rests, and ``duty_sign`` (the sign of the board's applied H duty that raises the
forks; STATE ``duty_e4`` is the applied duty, after the board's sign). ``duty_sign`` comes only from powered rises: a
run of rows driven one way (|H duty| above ``IDLE_DUTY_E4``, one sign), judged once, that starts from forks still and
unpowered for ``STILL_BEFORE_S`` and adds at least ``RISE_MIN_M`` of rise while it drives. It cross-checks the eye
(lines 1.0: the forks' first move on R1 from rest); it never stands alone. A single row's sign says nothing (the PI brakes
while the forks still coast up, Codex lift-ratio r1-r2 P1). At least two such rises in the picks' epoch must agree
and none may disagree, otherwise ``null``; moved by hand, none.
Only the record's last boot is read, line by line. A rest is at least ``--rest-s`` of STATEs joined by the MCU clock
(at most ``JOIN_MAX_US`` apart, a dropped row or two allowed), one ``lift_epoch``, a trusted count and no tentative
0x0000, whose count spans at most ``--rest-span`` counts. The picks must share one ``lift_epoch``: an epoch change is a
count loss, after which the turns lost are unknown. Exit 0 with a result, 2 refused (``why``)."""

from __future__ import annotations

import argparse
import json
import math
import sys
from dataclasses import dataclass
from pathlib import Path

COUNT_VALID = 0x02
COUNT_TENTATIVE = 0x04
H = 3
COUNTS_PER_TURN = 4096
REST_S = 0.8
REST_SPAN = 24  # counts: a resting KTH wobbles a few counts (Codex lift-ratio r1 P2-2)
JOIN_MAX_US = 60_000  # rows further apart on the MCU clock never join (a 16-bit slot wraps in 655 s)
PICKS_MIN = 3  # two points always fit: no check of the tape against the counts (Codex lift-ratio r1 P2-3)
RISE_MIN_M = 0.003  # a powered rise ends at least this far above its rest
RISES_MIN = 2
STILL_BEFORE_S = 0.3  # a powered rise starts from forks this long still and unpowered
IDLE_DUTY_E4 = 100  # |applied H duty| at most this is unpowered (a holding PI's trickle); a run drives above it


@dataclass(frozen=True)
class St:
    boot: int
    t_us: int
    slot: int
    count: int  # unwrapped over the boot (the wire's i32 is modular)
    epoch: int
    usable: bool
    duty_h: int


@dataclass(frozen=True)
class Rest:
    index: int
    boot: int
    t_s: float  # from the boot's first STATE in the record
    dur_s: float
    count: int
    epoch: int
    first: int  # row positions in the boot's list
    last: int


def _wrap32(d: int) -> int:
    return (d + 2**31) % 2**32 - 2**31


def load_states(path) -> list[St]:
    """The last boot's STATE rows, read line by line; only the fields used are kept (a long service record stays
    small, Codex lift-ratio r1 P2-4)."""
    out: list[St] = []
    boot = None
    acc = prev = None
    paths = [path] if isinstance(path, (str, Path)) else list(path)
    for path in paths:  # several records in order: the bench console writes a run.jsonl per run (lead 2026-12-08)
        with Path(path).open() as f:
            lines = f.read().splitlines()
        for line in lines:
            line = line.strip()
            if not line or '"state"' not in line:
                continue
            try:
                r = json.loads(line)
            except json.JSONDecodeError:
                continue  # a torn last line
            if not isinstance(r, dict) or r.get("t") != "state" or "lift_count" not in r:
                continue
            if r["boot_id"] != boot:  # a new boot: only the last one is read
                boot, out, acc, prev = r["boot_id"], [], None, None
            c = int(r["lift_count"])
            acc = c if prev is None else acc + _wrap32(c - prev)
            prev = c
            st = int(r["lift_status"])
            duty = r.get("duty_e4") or [0, 0, 0, 0]
            out.append(St(boot=int(boot), t_us=int(r["mcu_time_us"]), slot=int(r.get("state_slot", 0)), count=acc,
                          epoch=int(r["lift_epoch"]), usable=bool(st & COUNT_VALID) and not (st & COUNT_TENTATIVE),
                          duty_h=int(duty[H])))
    return out


def _joined(a: St, b: St) -> bool:
    dt = b.t_us - a.t_us
    return b.usable and a.usable and 0 < dt <= JOIN_MAX_US and 1 <= (b.slot - a.slot) & 0xFFFF <= 3 \
        and b.epoch == a.epoch


def find_rests(states: list[St], rest_s: float = REST_S, span: int = REST_SPAN) -> list[Rest]:
    rests, i, n = [], 0, len(states)
    t0 = states[0].t_us if states else 0
    while i < n:
        if not states[i].usable:
            i += 1
            continue
        lo = hi = states[i].count
        j = i
        while j + 1 < n and _joined(states[j], states[j + 1]):
            c = states[j + 1].count
            if max(hi, c) - min(lo, c) > span:
                break
            lo, hi = min(lo, c), max(hi, c)
            j += 1
        dur = (states[j].t_us - states[i].t_us) * 1e-6
        if dur >= rest_s:
            cs = sorted(s.count for s in states[i:j + 1])
            rests.append(Rest(index=len(rests), boot=states[i].boot, t_s=(states[i].t_us - t0) * 1e-6, dur_s=dur,
                              count=cs[len(cs) // 2], epoch=states[i].epoch, first=i, last=j))
            i = j + 1
        else:
            i += 1
    return rests


def _still_before(states: list[St], k: int) -> bool:
    """Row k ends at least STILL_BEFORE_S of joined rows whose count spans at most REST_SPAN and whose H duty stays at
    most IDLE_DUTY_E4: the forks were still with the output off (a slow powered creep before a reversal is not a
    rest, Codex lift-ratio r3 P1)."""
    if abs(states[k].duty_h) > IDLE_DUTY_E4:
        return False
    lo = hi = states[k].count
    j = k
    while j > 0 and _joined(states[j - 1], states[j]):
        j -= 1
        lo, hi = min(lo, states[j].count), max(hi, states[j].count)
        if hi - lo > REST_SPAN or abs(states[j].duty_h) > IDLE_DUTY_E4:
            return False
        if states[k].t_us - states[j].t_us >= STILL_BEFORE_S * 1e6:
            return True
    return False


def _driving(duty_h: int, sgn: int) -> bool:
    return duty_h * sgn > IDLE_DUTY_E4


def _duty_sign(states: list[St], epoch: int, counts_per_m: float, count_sign: int):
    """Powered rises: each run of joined rows driven one way (|H duty| above IDLE_DUTY_E4, one sign) is judged once.
    It counts only when the forks were still and unpowered just before it (a braking run while they coast says
    nothing, Codex lift-ratio r2-r3 P1) and only by the rise added while it drove, from the row before the run to its
    last row. A holding trickle between two presses keeps them two runs (r3 P2)."""
    signs = []
    i, n = 1, len(states)
    while i < n:
        s = states[i]
        sgn = 1 if s.duty_h > 0 else -1
        if not _driving(s.duty_h, sgn) or s.epoch != epoch or not _joined(states[i - 1], s) \
                or _driving(states[i - 1].duty_h, sgn):
            i += 1
            continue
        j = i
        while j + 1 < n and _joined(states[j], states[j + 1]) and _driving(states[j + 1].duty_h, sgn):
            j += 1
        rise_m = count_sign * (states[j].count - states[i - 1].count) / counts_per_m
        if rise_m >= RISE_MIN_M and _still_before(states, i - 1):
            signs.append(sgn)
        i = j + 1
    if len(signs) >= RISES_MIN and len(set(signs)) == 1:
        return signs[0], len(signs)
    return None, len(signs)


def judge(states, rests, picks, tapes_cm) -> dict:
    if len(picks) != len(tapes_cm):
        return {"ok": False, "why": "pick_tape_mismatch"}
    if len(picks) < PICKS_MIN or len(set(picks)) != len(picks) or len(set(tapes_cm)) != len(tapes_cm):
        return {"ok": False, "why": "need_three_different_rests"}
    if any(p < 0 or p >= len(rests) for p in picks):
        return {"ok": False, "why": "no_such_rest"}
    chosen = [rests[p] for p in picks]
    if len({r.epoch for r in chosen}) != 1:
        return {"ok": False, "why": "lift_epoch_changed"}
    lo, hi = min(r.first for r in chosen), max(r.last for r in chosen)
    if any(s.epoch != chosen[0].epoch for s in states[lo:hi + 1]):
        return {"ok": False, "why": "lift_epoch_changed"}
    xs = [t / 100.0 for t in tapes_cm]
    if max(xs) - min(xs) < 0.02:
        return {"ok": False, "why": "heights_too_close"}
    ys = [float(r.count) for r in chosen]
    mx, my = sum(xs) / len(xs), sum(ys) / len(ys)
    sxx = sum((x - mx) ** 2 for x in xs)
    slope = sum((x - mx) * (y - my) for x, y in zip(xs, ys)) / sxx  # counts a metre
    if slope == 0:
        return {"ok": False, "why": "count_did_not_move"}
    icpt = my - slope * mx
    resid_cm = [(y - (icpt + slope * x)) / abs(slope) * 100.0 for x, y in zip(xs, ys)]
    count_sign = 1 if slope > 0 else -1
    duty_sign, rises = _duty_sign(states, chosen[0].epoch, abs(slope), count_sign)
    warnings = []
    return {"ok": True, "turns_per_m": abs(slope) / COUNTS_PER_TURN, "count_sign": count_sign,
            "duty_sign": duty_sign, "powered_rises": rises, "counts_per_m": abs(slope),
            "residual_cm": [round(r, 3) for r in resid_cm], "max_residual_cm": max(abs(r) for r in resid_cm),
            "boot_id": chosen[0].boot, "lift_epoch": chosen[0].epoch,
            "picks": [{"rest": r.index, "tape_cm": t, "count": r.count, "t_s": round(r.t_s, 2)}
                      for r, t in zip(chosen, tapes_cm)], "warnings": warnings}


def _ints(text):
    return [int(x) for x in text.split(",") if x.strip() != ""]


def _floats(text):
    return [float(x) for x in text.split(",") if x.strip() != ""]


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("record", nargs="+", help="one record, or several read in order (bench run.jsonl files)")
    ap.add_argument("--pick", type=_ints)
    ap.add_argument("--tape-cm", type=_floats)
    ap.add_argument("--rest-s", type=float, default=REST_S)
    ap.add_argument("--rest-span", type=int, default=REST_SPAN)
    ap.add_argument("--json", action="store_true", help="return the result (tests) instead of exiting")
    a = ap.parse_args(argv)
    states = load_states(a.record)
    rests = find_rests(states, a.rest_s, a.rest_span)
    if a.pick is None:
        if not rests:
            print("no rest found (the record's last boot has no trusted, still lift count for --rest-s)")
        for r in rests:
            print(f"rest {r.index}: t {r.t_s:8.2f} s  for {r.dur_s:5.2f} s  count {r.count}  epoch {r.epoch}")
        return None if a.json else 0
    out = judge(states, rests, a.pick, a.tape_cm or [])
    if a.json:
        return out
    print(json.dumps(out, ensure_ascii=False))
    if out["ok"]:
        ds = out["duty_sign"]
        print(f"turns_per_m {out['turns_per_m']:.4f}  count_sign {out['count_sign']:+d}  "
              f"duty_sign {'undetermined (no powered rise)' if ds is None else f'{ds:+d}'}  "
              f"max residual {out['max_residual_cm']:.2f} cm", file=sys.stderr)
    return 0 if out["ok"] else 2


if __name__ == "__main__":
    rc = main()
    sys.exit(rc if isinstance(rc, int) else 0)
