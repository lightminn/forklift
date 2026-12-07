#!/usr/bin/env python3
"""The teleop console's record against ``jetson_bench.py`` phases: host-side gaps between consecutive board STATE
rows (the board sends them at 100 Hz; a gap is the console's reader held up), split by phase, and the tegrastats load
over the same times. Standard library only (runs on the Jetson's system python).

  python3 teleop_gaps.py RECORD.jsonl --phase old=OUT/old --phase pool=OUT/pool [--tegra OUT.tegra.log]
  python3 teleop_gaps.py RECORD.jsonl --phase old=2026-12-07T22:27:52,2026-12-07T22:34:07 ...

A phase is a bench output folder (its bench.json ``wall_start`` / ``wall_end``) or two local ISO times. ``before``
and ``after`` (``--margin-s`` each side of all phases) are added. A gap counts over ``--limit-ms`` (default 40).
"""
import argparse
import json
import re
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

    def which(t):
        for n, s, e in phases:
            if s <= t < e:
                return n
        return None

    stats = {n: {"rows": 0, "over": [], "max_ms": 0.0} for n, _, _ in phases}
    start_wall = start_mono = prev = None
    with open(a.record) as f:
        for line in f:
            if start_wall is None:
                h = json.loads(line)
                start_wall, start_mono = h["start_wall"], h["start_mono_ns"]
                continue
            if '"t": "state"' not in line:
                continue
            m = re.search(r'"host_ns": (\d+)', line)
            if not m:
                continue
            ns = int(m.group(1))
            if prev is not None:
                t = start_wall + (ns - start_mono) / 1e9
                n = which(t)
                if n is not None:
                    gap = (ns - prev) / 1e6
                    s = stats[n]
                    s["rows"] += 1
                    s["max_ms"] = max(s["max_ms"], gap)
                    if gap > a.limit_ms:
                        s["over"].append((t, gap))
            prev = ns
    for n, _, _ in phases:
        s = stats[n]
        per_s = {}
        for t, _ in s["over"]:
            per_s[int(t)] = per_s.get(int(t), 0) + 1
        first = [(datetime.fromtimestamp(t).strftime("%H:%M:%S.%f")[:-3], round(g, 1)) for t, g in s["over"][:5]]
        print(f"{n:<10} gaps {s['rows']:>6}  over {a.limit_ms:.0f} ms {len(s['over']):>3}  max {s['max_ms']:6.1f} ms  "
              f"most in 1 s {max(per_s.values(), default=0)}  first {first}")
    if a.tegra:
        load = {n: [] for n, _, _ in phases}
        for line in open(a.tegra):
            m = re.match(r"(\d\d)-(\d\d)-(\d{4}) (\d\d:\d\d:\d\d) .*CPU \[([^\]]*)\]", line)
            if not m:
                continue
            t = datetime.fromisoformat(f"{m.group(3)}-{m.group(1)}-{m.group(2)} {m.group(4)}").timestamp()
            n = which(t)
            if n is not None:
                load[n].append([int(x.split("%")[0]) for x in m.group(5).split(",") if "%" in x])
        for n, rows in load.items():
            if rows:
                mean = [round(sum(r[i] for r in rows) / len(rows)) for i in range(len(rows[0]))]
                busy = sum(1 for r in rows if sum(v >= 95 for v in r) >= 4)
                print(f"{n:<10} tegra {len(rows):>4} samples  mean per core {mean}  samples with 4+ cores >= 95 %: {busy}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
