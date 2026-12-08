#!/usr/bin/env python3
"""The lift's gear ratio and signs from one record (docs/plans/2026-12-08-real-hwday-operating-lines.md 1.0, lift L2a
pre-measurement; docs/plans/2026-12-08-lift-l2a-multiturn-control.md).

The lift KTH turns with the motor shaft, so ``STATE.lift_count`` (the L1a multi-turn count, every image since v4) is
the lift's travel in counts (4096 a sensor turn). Move the forks to a few tape heights and let them rest about a
second at each, with a record running -- the teleop console records every session (``~/teleop_runs/teleop_<date>_<pid>
/teleop.jsonl``), ``tools/bringup.py record`` does the same with the console stopped. Then:

  python tools/hwday/lift_ratio.py <record>                                   # the rests, numbered
  python tools/hwday/lift_ratio.py <record> --pick 0,2,3,5 --tape-cm 0,10,15,24.5

prints ``turns_per_m`` (|counts a metre| / 4096), ``count_sign`` (+1 when the count rises as the forks rise) and, from
the rows between the first and the last pick that rose with an H duty, ``duty_sign`` (the sign of the board's applied
H duty that raises the forks: STATE ``duty_e4`` is the applied duty, after the board's sign; moved by hand: none).
Only the record's last boot is read. A rest is at least ``--rest-s`` of consecutive STATEs (slot + 1, same epoch, a
trusted count and no tentative 0x0000) whose count spans at most ``--rest-span`` counts. The picks must share one
``lift_epoch``: an epoch change is a count loss, after which the turns lost are unknown. Exit 0 with a result, 2
refused (``why``)."""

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
REST_SPAN = 8
RISE_DUTY_E4 = 300  # |applied H duty| at least this for a rising row to say the duty's sign
RISE_ROWS_MIN = 20
RISE_AGREE = 0.9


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
    rows = []
    for line in Path(path).read_text().splitlines():
        line = line.strip()
        if not line:
            continue
        try:
            r = json.loads(line)
        except json.JSONDecodeError:
            continue  # a torn last line
        if isinstance(r, dict) and r.get("t") == "state" and "lift_count" in r:
            rows.append(r)
    if not rows:
        return []
    boot = rows[-1]["boot_id"]
    rows = [r for r in rows if r["boot_id"] == boot]
    out, acc, prev = [], 0, None
    for r in rows:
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
    return b.usable and a.usable and (b.slot - a.slot) & 0xFFFF == 1 and b.epoch == a.epoch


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


def _duty_sign(states: list[St], lo: int, hi: int, count_sign: int):
    ups = []
    for a, b in zip(states[lo:hi], states[lo + 1:hi + 1]):
        if _joined(a, b) and count_sign * (b.count - a.count) > 0 and abs(b.duty_h) >= RISE_DUTY_E4:
            ups.append(1 if b.duty_h > 0 else -1)
    if len(ups) < RISE_ROWS_MIN:
        return None, len(ups)
    pos = sum(1 for u in ups if u > 0) / len(ups)
    if pos >= RISE_AGREE:
        return 1, len(ups)
    if 1 - pos >= RISE_AGREE:
        return -1, len(ups)
    return None, len(ups)


def judge(states, rests, picks, tapes_cm) -> dict:
    if len(picks) != len(tapes_cm):
        return {"ok": False, "why": "pick_tape_mismatch"}
    if len(picks) < 2:
        return {"ok": False, "why": "need_two_picks"}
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
    duty_sign, rise_rows = _duty_sign(states, lo, hi, count_sign)
    warnings = ["two_points_no_check"] if len(picks) == 2 else []
    return {"ok": True, "turns_per_m": abs(slope) / COUNTS_PER_TURN, "count_sign": count_sign,
            "duty_sign": duty_sign, "rise_rows": rise_rows, "counts_per_m": abs(slope),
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
    ap.add_argument("record")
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
