#!/usr/bin/env python3
"""The teleop console's record against ``jetson_bench.py`` phases: the 50 Hz loop's cycle-to-cycle gaps, split by
phase, and the tegrastats load over the same times. Standard library only (runs on the Jetson's system python).

  python3 teleop_gaps.py RECORD.jsonl --phase old=OUT/old --phase pool=OUT/pool [--tegra OUT.tegra.log]
  python3 teleop_gaps.py RECORD.jsonl --phase old=2026-12-07T22:27:52,2026-12-07T22:34:07 ...

Run it on the Jetson: ISO times without an offset and tegrastats times are read in this machine's local time zone
(bench.json's ``wall_start`` / ``wall_end`` are epoch seconds and need no zone).

A phase is a bench output folder (its bench.json ``wall_start`` / ``wall_end``) or two ISO times. ``before`` and
``after`` (``--margin-s`` each side of all phases) are added. The gaps come from the record's cycle rows (no ``t``
key): ``start`` is the difference of consecutive ``cycle_start_ns``, ``gap`` the row's own ``cycle_gap_ms`` (what
the loop's slow-cycle check sees). A gap belongs to a phase only when both of its ends are in it; one that spans a
phase boundary or a space between phases is counted under ``spans``. Per phase: gaps over ``--limit-ms`` (default
40), the largest, the most over the limit in any 1 s window (sliding, as the teleop check), and the autonomy loop's
stop shapes: runs of 3 gaps over 30 ms and single gaps over 60 ms.
"""
import argparse
import json
import sys
from datetime import datetime
from pathlib import Path


def _phase(text):
    name, _, spec = text.partition("=")
    p = Path(spec)
    if (p / "bench.json").exists():
        b = json.loads((p / "bench.json").read_text())
        if "wall_start" not in b:
            raise SystemExit(f"{p}/bench.json has no wall_start (an older bench): give the times instead")
        return name, float(b["wall_start"]), float(b["wall_end"])
    a, _, z = spec.partition(",")
    return name, datetime.fromisoformat(a).timestamp(), datetime.fromisoformat(z).timestamp()


def _most_in_window(times, window=1.0):
    best, lo = 0, 0
    for hi, t in enumerate(times):
        while t - times[lo] > window:
            lo += 1
        best = max(best, hi - lo + 1)
    return best


def _summary(gaps, limit):
    """gaps: [(end wall time, gap ms)] in order."""
    over = [t for t, g in gaps if g > limit]
    runs3 = run = 0
    for _, g in gaps:
        run = run + 1 if g > 30.0 else 0
        runs3 += run == 3
    return {"n": len(gaps), "over": len(over), "max": max((g for _, g in gaps), default=0.0),
            "per_s": _most_in_window(over), "runs3_30": runs3, "over60": sum(g > 60.0 for _, g in gaps),
            "first": [(datetime.fromtimestamp(t).strftime("%H:%M:%S.%f")[:-3], round(g, 1))
                      for t, g in gaps if g > limit][:5]}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("record", type=Path)
    ap.add_argument("--phase", action="append", required=True)
    ap.add_argument("--tegra", type=Path)
    ap.add_argument("--limit-ms", type=float, default=40.0)
    ap.add_argument("--margin-s", type=float, default=300.0)
    a = ap.parse_args(argv)
    phases = sorted((_phase(t) for t in a.phase), key=lambda p: p[1])
    lo, hi = phases[0][1], max(p[2] for p in phases)
    phases = [("before", lo - a.margin_s, lo)] + phases + [("after", hi, hi + a.margin_s)]
    names = [n for n, _, _ in phases] + ["spans"]

    def which(t):
        for n, s, e in phases:
            if s <= t < e:
                return n
        return None

    start_gaps = {n: [] for n in names}
    row_gaps = {n: [] for n in names}
    start_wall = start_mono = prev = None
    with open(a.record) as f:
        for line in f:
            r = json.loads(line)
            if start_wall is None:
                start_wall, start_mono = r["start_wall"], r["start_mono_ns"]
                continue
            if "t" in r or "cycle_start_ns" not in r:
                continue
            ns = int(r["cycle_start_ns"])
            t = start_wall + (ns - start_mono) / 1e9
            if prev is not None:
                t0 = start_wall + (prev - start_mono) / 1e9
                n0, n1 = which(t0), which(t)
                n = n1 if n0 == n1 else "spans"
                if n is not None and (n0 is not None or n1 is not None):
                    start_gaps[n].append((t, (ns - prev) / 1e6))
                    if r.get("cycle_gap_ms") is not None:
                        row_gaps[n].append((t, float(r["cycle_gap_ms"])))
            prev = ns
    for label, table in (("start", start_gaps), ("gap", row_gaps)):
        for n in names:
            s = _summary(table[n], a.limit_ms)
            print(f"{label:<5} {n:<8} cycles {s['n']:>6}  over {a.limit_ms:.0f} ms {s['over']:>3}  max {s['max']:6.1f} ms"
                  f"  most in 1 s {s['per_s']}  3x>30 ms {s['runs3_30']}  >60 ms {s['over60']}  first {s['first']}")
    if a.tegra:
        load = {n: [] for n, _, _ in phases}
        total = {n: 0 for n, _, _ in phases}
        for line in open(a.tegra):
            head, _, rest = line.partition(" CPU [")
            if not rest:
                continue
            parts = head.split()
            try:
                m, d, y = parts[0].split("-")
                t = datetime.fromisoformat(f"{y}-{m}-{d} {parts[1]}").timestamp()
            except (IndexError, ValueError):
                continue
            n = which(t)
            if n is None:
                continue
            total[n] += 1
            # one entry per core, its position kept: an "off" core is None
            load[n].append([int(x.split("%")[0]) if "%" in x else None for x in rest.split("]")[0].split(",")])
        for n, rows in load.items():
            if not rows:
                continue
            k = max(len(r) for r in rows)
            mean = []
            for i in range(k):
                vals = [r[i] for r in rows if i < len(r) and r[i] is not None]
                mean.append(round(sum(vals) / len(vals)) if vals else None)
            busy = sum(1 for r in rows if sum(v is not None and v >= 95 for v in r) >= 4)
            print(f"tegra {n:<8} {total[n]:>4} samples  mean per core {mean}  with 4+ cores >= 95 %: {busy}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
