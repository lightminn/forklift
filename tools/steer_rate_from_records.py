#!/usr/bin/env python3
"""The largest steering rate in teleop records -- the check of premise S1 (lead 2026-12-09, #869: the wheel angle moves
no faster than vehicle.yaml steering_control.steering_rate_rad_s, 1.0 rad/s provisional).

    python tools/steer_rate_from_records.py ~/teleop_runs/teleop_20261208_* ~/teleop_runs/teleop_19700101_* [--json]

Each argument is a record file (teleop.jsonl, .gz too) or a directory holding them (searched below). From the state
rows (steering_rad, mcu_time_us, boot_id; a row with STEER_SENSOR_INVALID or a non-finite angle is skipped) it takes
each pair of consecutive STATEs of one boot no more than --max-gap-s apart and reports

* step: |dq| / dt over one STATE interval -- the KTH's own quantisation (1.5 mrad a count) is in it;
* window: |q(t + w) - q(t)| / w over --window-s (0.1 s), the rate the premise speaks of, robust to a single count;

each split into "play" -- the first --backlash-rad of travel after a reversal, where the KTH (motor side) turns
through the play with the wheels standing (the 2026-12-08 record: 0.117 rad) -- and "drive", the rest. The premise
is read on window/drive: above the vehicle file's rate it does not hold, and a follow-up raises the rate. The clock
of a record is the MCU's (mcu_time_us), so a host clock at 1970 does not matter. The verdict takes the larger of the
window and a single drive step less one count; exit 2 (no verdict) without a drive window.
"""

from __future__ import annotations

import argparse
import gzip
import json
import math
import sys
from dataclasses import dataclass, field
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "src"))

from forklift_core.plant.real_vehicle import STEERING_BACKLASH_RAD, load_real_vehicle  # noqa: E402

COUNT_RAD = 2 * math.pi / 4096  # one KTH7801 count: a reversal is a move past it the other way


@dataclass
class Peak:
    rate: float = 0.0
    where: dict = field(default_factory=dict)

    def offer(self, rate: float, where: dict) -> None:
        if rate > self.rate:
            self.rate, self.where = rate, where


@dataclass
class Tally:
    pairs: int = 0
    step_drive: Peak = field(default_factory=Peak)
    step_play: Peak = field(default_factory=Peak)
    window_drive: Peak = field(default_factory=Peak)
    window_play: Peak = field(default_factory=Peak)
    over: int = 0  # windows on drive above the premise
    windows_drive: int = 0
    step_net: Peak = field(default_factory=Peak)  # a drive step less one count of quantisation


def record_files(paths) -> list[Path]:
    out = []
    for p in map(Path, paths):
        if p.is_dir():
            out += sorted(x for x in p.rglob("*") if x.is_file() and (x.name.endswith(".jsonl")
                                                                        or x.name.endswith(".jsonl.gz")))
        elif p.is_file():
            out.append(p)
    return out


def state_rows(path: Path):
    """(boot, mcu s, q) per usable state row, in file order."""
    opener = gzip.open if path.name.endswith(".gz") else open
    with opener(path, "rt", encoding="utf-8", errors="replace") as f:
        for line in f:
            if '"state"' not in line:
                continue
            try:
                row = json.loads(line)
            except ValueError:
                continue
            if row.get("t") != "state":
                continue
            q = row.get("steering_rad")
            if not isinstance(q, (int, float)) or not math.isfinite(q) \
                    or "STEER_SENSOR_INVALID" in (row.get("fault_flags") or ()):
                yield None  # a break: no pair across it
                continue
            yield int(row["boot_id"]), int(row["mcu_time_us"]) / 1e6, float(q)


def segments(rows, max_gap_s: float):
    """Runs of consecutive usable STATEs of one boot, no gap over max_gap_s."""
    run: list = []
    for r in rows:
        if r is None or (run and (r[0] != run[-1][0] or not 0.0 < r[1] - run[-1][1] <= max_gap_s)):
            if len(run) > 1:
                yield run
            run = [] if r is None else [r]
            continue
        run.append(r)
    if len(run) > 1:
        yield run


def play_flags(run, backlash: float) -> list[bool]:
    """Per STATE of a run: inside the play -- less than ``backlash`` travelled since the last reversal (a move past one
    count the other way). The run's start is taken as a reversal (the side the play sits on is unknown)."""
    flags = [True]
    direction, travelled, anchor = 0, 0.0, run[0][2]
    for _b, _t, q in run[1:]:
        d = q - anchor
        if abs(d) >= COUNT_RAD:
            sign = 1 if d > 0 else -1
            if direction and sign != direction:
                travelled = 0.0
            direction = sign
            travelled += abs(d)
            anchor = q
        flags.append(travelled < backlash)
    return flags


def tally_file(path: Path, t: Tally, *, max_gap_s: float, window_s: float, backlash: float, premise: float) -> None:
    for run in segments(state_rows(path), max_gap_s):
        play = play_flags(run, backlash)
        for i in range(1, len(run)):
            (_b0, t0, q0), (_b1, t1, q1) = run[i - 1], run[i]
            t.pairs += 1
            where = {"file": str(path), "mcu_s": round(t1, 3), "q_rad": round(q1, 4)}
            (t.step_play if play[i] else t.step_drive).offer(abs(q1 - q0) / (t1 - t0), where)
            # a single interval's move: a short burst the 0.1 s window would average away; both ends past the play,
            # or the KTH's travel through it would count (Codex #869 r7 P2)
            if not play[i - 1] and not play[i]:
                t.step_net.offer(max(0.0, abs(q1 - q0) - COUNT_RAD) / (t1 - t0), where)
        j = 0
        for i in range(len(run)):
            while j < len(run) and run[j][1] - run[i][1] < window_s:
                j += 1
            if j >= len(run):
                break
            w = run[j][1] - run[i][1]
            rate = abs(run[j][2] - run[i][2]) / w
            where = {"file": str(path), "mcu_s": round(run[i][1], 3), "q_rad": round(run[i][2], 4),
                     "window_s": round(w, 3)}
            if any(play[i:j + 1]):
                t.window_play.offer(rate, where)
            else:
                t.window_drive.offer(rate, where)
                t.windows_drive += 1
                t.over += rate > premise


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("paths", nargs="+")
    ap.add_argument("--vehicle", default=str(REPO / "config" / "real" / "vehicle.yaml"))
    ap.add_argument("--max-gap-s", type=float, default=0.1)
    ap.add_argument("--window-s", type=float, default=0.1)
    ap.add_argument("--backlash-rad", type=float, default=STEERING_BACKLASH_RAD)
    ap.add_argument("--json", action="store_true")
    a = ap.parse_args(argv)
    premise = float(load_real_vehicle(a.vehicle).steering_control["steering_rate_rad_s"])
    files = record_files(a.paths)
    t = Tally()
    for f in files:
        tally_file(f, t, max_gap_s=a.max_gap_s, window_s=a.window_s, backlash=a.backlash_rad, premise=premise)
    out = {"files": len(files), "pairs": t.pairs, "premise_rad_s": premise, "backlash_rad": a.backlash_rad,
           "window_s": a.window_s,
           "window_drive": {"max_rad_s": round(t.window_drive.rate, 4), "at": t.window_drive.where,
                            "over_premise": t.over},
           "window_play": {"max_rad_s": round(t.window_play.rate, 4), "at": t.window_play.where},
           "step_drive": {"max_rad_s": round(t.step_drive.rate, 4), "at": t.step_drive.where},
           "step_play": {"max_rad_s": round(t.step_play.rate, 4), "at": t.step_play.where}}
    out["windows_drive"] = t.windows_drive
    out["step_drive_net"] = {"max_rad_s": round(t.step_net.rate, 4), "at": t.step_net.where}
    # judged only on drive windows (Codex #869 r6 P2-4): none -- no verdict; a single STATE step past the premise
    # (less one count) breaks it as well as a window does
    seen = max(t.window_drive.rate, t.step_net.rate)
    out["premise_holds"] = None if t.windows_drive == 0 else seen <= premise
    out["largest_rad_s"] = round(seen, 4)
    if a.json:
        print(json.dumps(out, ensure_ascii=False))
    else:
        print(f"{out['files']} files, {t.pairs} STATE pairs; premise S1 {premise} rad/s, play {a.backlash_rad} rad")
        for k in ("window_drive", "window_play", "step_drive", "step_play"):
            print(f"  {k:13s} max {out[k]['max_rad_s']:.4f} rad/s at {out[k]['at']}")
        print(f"  windows on drive over the premise: {t.over}")
        print(f"  step_drive_net max {out['step_drive_net']['max_rad_s']:.4f} rad/s; drive windows {t.windows_drive}")
        print("NO VERDICT: no drive window (more turning past the play needed)" if out["premise_holds"] is None else
              "PREMISE S1 HOLDS" if out["premise_holds"] else
              f"PREMISE S1 DOES NOT HOLD: raise steering_rate_rad_s to >= {seen:.3f}")
    return 0 if t.windows_drive else 2


if __name__ == "__main__":
    sys.exit(main())
