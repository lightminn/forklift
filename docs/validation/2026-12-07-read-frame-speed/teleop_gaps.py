#!/usr/bin/env python3
"""The teleop console's record against ``jetson_bench.py`` phases: the 50 Hz loop's cycle-to-cycle gaps, split by
phase, and the tegrastats load over the same times. Standard library only (runs on the Jetson's system python).

  python3 teleop_gaps.py RECORD.jsonl --phase old=OUT/old --phase pool=OUT/pool [--tegra OUT.tegra.log]
  python3 teleop_gaps.py RECORD.jsonl --phase old=2026-12-07T22:27:52,2026-12-07T22:34:07 ...

Run it on the Jetson: ISO times without an offset and tegrastats times are read in this machine's local time zone
(bench.json's ``wall_start`` / ``wall_end`` are epoch seconds and need no zone).

A phase is a bench output folder (its bench.json ``wall_start`` / ``wall_end``) or two ISO times. ``before`` and
``after`` (``--margin-s`` each side of all phases) are added. The gaps come from the record's cycle rows (no ``t``
key), in integer nanoseconds: ``start`` between consecutive ``cycle_start_ns``, ``now`` between consecutive
``now_ns`` (taken after the board's bytes are read: what the loop's slow-cycle check sees), each series placed by its
own clock. A gap belongs to a phase only when both of its ends are in it; one that spans a phase boundary or a space
between phases is counted under ``spans``. Per phase: gaps over ``--limit-ms`` (default 40) and the largest. The
event counts are found on the whole series first and then given the phase of the gap that completes them: the most
over the limit in any sliding 1 s (the teleop check), runs of 3 gaps over 30 ms and single gaps over 60 ms (the
autonomy loop's stop shapes); gaps outside every phase still carry the run and the window. The footer's ``dropped``
/ ``write_errors`` / ``paused`` are printed; with no footer (the console not closed) the record's completeness is
unknown and a missing row would show as a long gap or hide one. A phase whose cycle rows do not reach both of its
ends (within 1 s), or that holds a ``record_paused`` row, is marked ``partial``: judge it on another record.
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


def _tables(series, names, limit):
    """series: [(end wall time, gap ms, phase)] in order, phase a name or "spans". Per phase: counts of its own gaps,
    and the event counts found on the whole series, each given the phase of the gap that completes it."""
    out = {n: {"n": 0, "over": 0, "max": 0.0, "per_s": 0, "runs3_30": 0, "over60": 0, "first": []}
           for n in list(names) + ["outside"]}
    over_t = []
    lo = run = 0
    for t, g, n in series:
        s = out[n]
        s["n"] += 1
        s["max"] = max(s["max"], g)
        run = run + 1 if g > 30.0 else 0
        s["runs3_30"] += run == 3
        s["over60"] += g > 60.0
        if g > limit:
            s["over"] += 1
            if len(s["first"]) < 5:
                s["first"].append((datetime.fromtimestamp(t).strftime("%H:%M:%S.%f")[:-3], round(g, 1)))
            over_t.append(t)
            while t - over_t[lo] > 1.0:
                lo += 1
            s["per_s"] = max(s["per_s"], len(over_t) - lo)
    return out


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

    series = {"start": [], "now": []}
    prev = {"start": None, "now": None}
    start_wall = start_mono = footer = None
    paused_at = []
    seen = {}  # phase -> [first, last] cycle start time inside it
    with open(a.record) as f:
        for line in f:
            r = json.loads(line)
            if start_wall is None:
                start_wall, start_mono = r["start_wall"], r["start_mono_ns"]
                continue
            if r.get("t") == "footer":
                footer = r
            if r.get("t") == "record_paused" and r.get("host_ns") is not None:
                paused_at.append(start_wall + (int(r["host_ns"]) - start_mono) / 1e9)
            if "t" in r or "cycle_start_ns" not in r:
                continue
            for key, field in (("start", "cycle_start_ns"), ("now", "now_ns")):
                if r.get(field) is None:
                    continue
                ns = int(r[field])
                t = start_wall + (ns - start_mono) / 1e9
                if key == "start" and which(t) is not None:
                    se = seen.setdefault(which(t), [t, t])
                    se[1] = t
                if prev[key] is not None:
                    n0, n1 = which(start_wall + (prev[key] - start_mono) / 1e9), which(t)
                    label = "spans" if n0 != n1 else (n1 or "outside")
                    series[key].append((t, (ns - prev[key]) / 1e6, label))
                prev[key] = ns
    if footer is None:
        print("record: no footer (console not closed): completeness unknown")
    else:
        print(f"record: footer dropped {footer.get('dropped')} write_errors {footer.get('write_errors')} "
              f"paused {footer.get('paused')}")
    for n, st, en in phases:
        se = seen.get(n)
        paused = [t for t in paused_at if st <= t < en]  # one before the phase leaves it without rows (caught above)
        if se is None or se[0] - st > 1.0 or en - se[1] > 1.0 or paused:
            have = "no rows" if se is None else f"rows {se[0] - st:+.1f} s .. {se[1] - en:+.1f} s of its ends"
            print(f"record: phase {n} partial ({have}{', record paused' if paused else ''})")
    for label in ("start", "now"):
        table = _tables(series[label], names, a.limit_ms)
        for n in names:
            s = table[n]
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
