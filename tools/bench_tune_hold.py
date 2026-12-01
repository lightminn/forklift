#!/usr/bin/env python3
"""M hold auto-tune on the bench image (user / lead 2026-11-30, bench14 2026-12-01).

Each setting is tried as a pair of steps, rel:+STEP and rel:-STEP counts, SECONDS each, through
``bringup.py commission --axis M --hold`` with the bench image's defaults (bench14: slew 6.7 V/us, TSD retry). The
sweep is one factor at a time from BASE, in PLAN's order, each stage starting from the best so far. Nobody touches
the shaft.

- **Settled:** inside the deadband + MARGIN counts from some sample to the end, for at least 1 s (an edge flicker
  does not fail it).
- **Overheat:** a driver fault bit or a status other than 0xC0 marks that pair "overheat"; it is ranked last and the
  sweep goes on (bench11+ recovers the chip).
- **Stops:** a latched FAULT stop, a run without a result, or all four current channels past 1.5 A together.

Writes ``tune.jsonl`` (one row a run), ``scores.jsonl`` (one a pair) and ``summary.json`` (the stop reason, the best
and the top five) under the output folder. Run it on the Jetson with the console service stopped (the board's lock).
"""

from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
import time
from pathlib import Path

MARGIN = 5  # settle: inside the deadband + 5 counts (lead 2026-11-30)
BASE = {"kp": 0.5, "kd": 0.0, "min": 0.05, "db": 30}  # #690's gains, the minimum scaled to bench14's faster slew
PLAN = [("min", [0.03, 0.05, 0.07, 0.09]), ("db", [20, 30, 50]), ("kd", [0.0, 0.01, 0.02, 0.03]),
        ("kp", [0.35, 0.5, 0.7])]
ALL_CHANNELS_MA = 1500  # every channel past this at once: a sensor or supply problem, stop


def analyse(rows: list[dict], db: int, sign: int) -> dict:
    """One step run's figures from its record rows (bench_pair and STATE rows of axis M, index 2)."""
    pairs = [r for r in rows if r.get("t") == "bench_pair" and r.get("mode") == "ARMED" and r.get("target")]
    states = [r for r in rows if "current_ma" in r and "duty_e4" in r and r.get("mode") == "ARMED"]
    out: dict = {"pairs": len(pairs)}
    if not pairs:
        return out
    target = pairs[-1]["target"]
    pairs = [p for p in pairs if p["target"] == target]
    t0 = pairs[0]["mcu_time_us"]
    err = [(p["mcu_time_us"] - t0, p["cumulative"] - target) for p in pairs]
    band = db + MARGIN
    settle = None
    for k, (t, e) in enumerate(err):
        if abs(e) <= band and all(abs(e2) <= band for _, e2 in err[k:]) and err[-1][0] - t >= 1e6:
            settle = t / 1e6
            break
    out["settle_s"] = settle
    out["overshoot"] = max(0, max(sign * e for _, e in err))  # past the target in the step's direction
    out["end_err"] = err[-1][1]
    entries, inside = 0, abs(err[0][1]) <= db
    for _, e in err[1:]:
        now_in = abs(e) <= db
        entries += now_in and not inside
        inside = now_in
    out["entries"] = entries
    duties = [s["duty_e4"][2] for s in states if s["duty_e4"][2] != 0]
    out["dir_changes"] = sum(1 for a, b in zip(duties, duties[1:]) if (a > 0) != (b > 0))
    out["peak_ma"] = max((s["current_ma"][2] for s in states), default=0)
    out["driver"] = sorted({s["driver_status"][2] for s in states})
    out["all_ch_jump"] = any(all(c > ALL_CHANNELS_MA for c in s["current_ma"]) for s in states)
    out["faults"] = sorted({f for s in states for f in s.get("fault_flags", []) if "DRIVER" in f})
    return out


def overheat(a: dict) -> bool:
    return bool(a.get("faults")) or bool(a.get("driver") and a["driver"] != [0xC0])


def score(pair: list[dict], cfg: dict) -> dict:
    settled = all(r.get("settle_s") is not None for r in pair)
    return {**cfg, "settled_both": settled,
            "worst_settle_s": max(r["settle_s"] for r in pair) if settled else None,
            "overheat": any(r.get("overheat") for r in pair),
            "dir_changes": sum(r.get("dir_changes", 0) for r in pair),
            "entries": sum(r.get("entries", 0) for r in pair),
            "overshoot": max(r.get("overshoot", 0) for r in pair),
            "end_err": max(abs(r.get("end_err", 0)) for r in pair),
            "peak_ma": max(r.get("peak_ma", 0) for r in pair)}


def rank(s: dict) -> tuple:
    """No overheat first, settled both ways, no chatter, fewer re-entries, the faster worst settle, less overshoot."""
    return (s.get("overheat", False), not s["settled_both"], s["dir_changes"] > 4, s["entries"],
            s["worst_settle_s"] if s["worst_settle_s"] is not None else 99, s["overshoot"])


class Tuner:
    def __init__(self, out: Path, tools: Path, py: str, cap: float, step: int, seconds: float, max_runs: int):
        self.out, self.tools, self.py = out, tools, py
        self.cap, self.step, self.seconds, self.max_runs = cap, step, seconds, max_runs
        self.runs: list[dict] = []
        self.stop_reason: str | None = None

    def run_one(self, cfg: dict, sign: int) -> tuple[str, Path, int, dict | None]:
        name = f"kp{cfg['kp']}_kd{cfg['kd']}_mn{cfg['min']}_db{cfg['db']}_{'p' if sign > 0 else 'n'}{len(self.runs):02d}"
        d = self.out / name
        d.mkdir()
        args = [self.py, str(self.tools / "tools" / "bringup.py"), "commission", "--device", "/dev/forklift-mcu",
                "--out", str(d / "run.jsonl"), "--yes", "--axis", "M", "--hold", f"rel:{sign * self.step}",
                "--duty", str(self.cap), "--seconds", str(self.seconds), "--hold-kp", str(cfg["kp"]),
                "--hold-kd", str(cfg["kd"]), "--hold-min-duty", str(cfg["min"]), "--hold-deadband", str(cfg["db"])]
        env = dict(os.environ, PYTHONPATH=str(self.tools / "src"), PYTHONUNBUFFERED="1")
        with open(d / "stdout.json", "w") as so, open(d / "stderr.txt", "w") as se:
            rc = subprocess.run(args, stdout=so, stderr=se, stdin=subprocess.DEVNULL, env=env,
                                timeout=self.seconds + 60).returncode
        try:
            res = json.loads((d / "stdout.json").read_text().strip().splitlines()[-1])
        except (ValueError, IndexError):
            res = None
        return name, d, rc, res

    def trial(self, cfg: dict) -> dict | None:
        pair = []
        for sign in (+1, -1):
            if len(self.runs) >= self.max_runs:
                self.stop_reason = self.stop_reason or "max_runs"
                return None
            name, d, rc, res = self.run_one(cfg, sign)
            rows = []
            if (d / "run.jsonl").exists():
                for line in (d / "run.jsonl").read_text().splitlines():
                    try:
                        rows.append(json.loads(line))
                    except ValueError:
                        pass
            a = analyse(rows, cfg["db"], sign)
            row = {"name": name, **cfg, "sign": sign, "rc": rc, "result": None if res is None else res.get("result"),
                   "stop": None if res is None else res.get("stop"), **a, "overheat": overheat(a)}
            self.runs.append(row)
            with open(self.out / "tune.jsonl", "a") as f:
                f.write(json.dumps(row) + "\n")
            print(json.dumps(row), flush=True)
            stop = str(row["stop"]).lower()
            if res is None:
                self.stop_reason = f"no_result:{name}"
            elif "fault" in stop and "latched" not in stop:
                self.stop_reason = f"fault:{name}"
            elif a.get("all_ch_jump"):
                self.stop_reason = f"all_channels_jump:{name}"
            if self.stop_reason:
                return None
            pair.append(row)
            time.sleep(3.0 if row["overheat"] else 1.0)  # an overheated chip cools a little longer
        s = score(pair, cfg)
        with open(self.out / "scores.jsonl", "a") as f:
            f.write(json.dumps(s) + "\n")
        return s

    def sweep(self) -> dict:
        scores, tried, base = [], {}, dict(BASE)
        for factor, values in PLAN:
            for v in values:
                cfg = dict(base, **{factor: v})
                key = (cfg["kp"], cfg["kd"], cfg["min"], cfg["db"])
                if key in tried:
                    continue
                s = self.trial(cfg)
                if s is None:
                    break
                tried[key] = s
                scores.append(s)
            if self.stop_reason:
                break
            if scores:
                best = min(scores, key=rank)
                base = {k: best[k] for k in ("kp", "kd", "min", "db")}
        summary = {"cap": self.cap, "margin": MARGIN, "stop_reason": self.stop_reason, "runs": len(self.runs),
                   "best": min(scores, key=rank) if scores else None, "top": sorted(scores, key=rank)[:5]}
        (self.out / "summary.json").write_text(json.dumps(summary, indent=1))
        print("SUMMARY", json.dumps(summary), flush=True)
        return summary


def main(argv=None) -> int:
    home = Path.home()
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--out", type=Path, default=home / "bench_runs" / f"tune_{time.strftime('%m%d_%H%M%S')}")
    ap.add_argument("--tools", type=Path, default=home / "forklift-bench-console")
    ap.add_argument("--python", default=str(home / "forklift" / ".venv" / "bin" / "python"))
    ap.add_argument("--cap", type=float, default=0.1, help="the hold's output cap (bench14 6.7 V/us: 0.1)")
    ap.add_argument("--step", type=int, default=300, help="counts of each step")
    ap.add_argument("--seconds", type=float, default=6.0)
    ap.add_argument("--max-runs", type=int, default=30)
    a = ap.parse_args(argv)
    a.out.mkdir(parents=True, exist_ok=True)
    Tuner(a.out, a.tools, a.python, a.cap, a.step, a.seconds, a.max_runs).sweep()
    return 0


if __name__ == "__main__":
    sys.exit(main())
