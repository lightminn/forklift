#!/usr/bin/env python3
"""Is the steering's play a repeatable loop? One console record + one IMU record of slow rolls with the steering swept
(0 -> +15 -> -15 -> 0, small round trips) -> the loop's picture, how far repeated passes differ, and the play model.

    PYTHONPATH=src python tools/hwday/steer_loop.py data/jetson_check/2026-12-22/steer_yaw-loop [--from S] [--to S]

The wheel angle is the gyro's turn over the left wheel's way, every STEP_M, the first SKIP_M after a stand left out. The
motor angle is the KTH reading, its whole history (standing moves too). Printed, all in wheel degrees:
  first    per side the motor came from and per motor angle: the wheel now, how far its passes differ, the wheel of the
           2026-12-21 table (config/real/steer_link.yaml) at the same angle, now minus then
  then, when the record has enough of the loop (the sweep):
  model    a play operator with an up and a down branch (points at KNOTS) and a rolling lag; rms = what it leaves
  simple   the same with one ratio, one width and one offset: when it is as good, the loop is even left and right
A pass is one way of the motor without a turn back over SETTLED_DEG. Forward and backward rolls stand side by side: where
they agree the wheel stays on the side it was pushed to, whichever way the truck rolls."""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "src"))
from forklift_core.plant import steer_link  # noqa: E402
from forklift_core.plant import steer_yaw as sy  # noqa: E402
from forklift_core.plant.real_vehicle import load_real_vehicle  # noqa: E402
from forklift_core.sensors import gyro_yaw  # noqa: E402

WHEELBASE_M, AXLE_TIP_M = 0.66, 1.29  # the rear axle to the front wheels' and to the fork tips (pallet_look.setup)
STEP_M, SKIP_M = 0.12, 0.30  # a sample's way; left out after a stand (the tyre and the drive come round first)
KNOTS = (-15.0, -9.0, 0.0, 9.0, 15.0)  # deg of the motor
SETTLED_DEG = 6.0  # deg the motor has gone one way: past the play, the wheel is on that side
LOOSE_DEG = 1.5  # deg back from there it still is
BIN_DEG = 3.0
ON_DEG = 0.15  # deg from a branch the model's wheel still counts as on it


def samples(st, imu, m_per_count, track_m, t0=-math.inf, t1=math.inf):
    """[{t, s (rolled so far, m), q (deg), wheel (deg), way (+1 / -1), v}] over every roll, oldest first."""
    v = sy.left_speed(st, m_per_count)
    windows = []
    for w in sy.still_windows(st, v):  # someone at the truck while its wheels stood: no bias from that window
        try:
            sy.bias_and_up(imu, [w])
        except ValueError:
            continue
        windows.append(w)
    bias, up = sy.bias_and_up(imu, windows)
    out, rolled = [], 0.0
    for i0, i1 in sy._runs(np.abs(v) > 0.0):
        a, b = max(i0 - 1, 0), min(i1, len(v) - 1)
        s = np.abs(st.count_l[a:b + 1] - st.count_l[a]) * m_per_count
        if s[-1] < SKIP_M + STEP_M:
            continue
        edges = np.arange(SKIP_M, s[-1], STEP_M)
        ix = [a + int(np.searchsorted(s, e)) for e in edges]
        for i, j in zip(ix, ix[1:], strict=False):
            if not t0 <= st.t_ns[i] / 1e9 <= t1 or j <= i or st.enc_bad is not None and np.any(st.enc_bad[i:j + 1]):
                continue
            y = gyro_yaw.yaw_change(imu.gyro_t_ns, imu.gyro, bias, up, st.t_ns[i], st.t_ns[j], gap_s=0.1)
            ds = (st.count_l[j] - st.count_l[i]) * m_per_count
            if y is None or abs(ds) < 0.5 * STEP_M:
                continue
            out.append({"i": (i + j) // 2, "t": float(st.t_ns[(i + j) // 2] / 1e9), "s": rolled + float(s[i - a] + s[j - a]) / 2,
                        "q": float(np.degrees(np.mean(st.q[i:j + 1]))), "way": 1 if ds > 0 else -1,
                        "wheel": math.degrees(math.atan(WHEELBASE_M * y / (ds + track_m / 2 * y))),
                        "v": abs(ds) / ((st.t_ns[j] - st.t_ns[i]) / 1e9)})
        rolled += float(s[-1])
    return out


def history(st, v, m_per_count, at):
    """The motor's track the model runs on: its rows where q moved 0.1 deg or the truck rolled 2 cm, and the samples'."""
    q = np.degrees(st.q)
    roll = np.concatenate(([0.0], np.cumsum(np.abs(np.diff(st.count_l)) * m_per_count)))
    keep, q0, s0, want = [0], q[0], roll[0], set(at)
    for i in range(1, len(q)):
        if abs(q[i] - q0) >= 0.1 or roll[i] - s0 >= 0.02 or i in want:
            keep.append(i)
            q0, s0 = q[i], roll[i]
    where = {i: n for n, i in enumerate(keep)}
    return q[keep], roll[keep], np.array([where[i] for i in at])


def branches(p):
    """(q points, up, down) of a parameter vector: the down branch at KNOTS, the width there (squared: never negative)."""
    n = len(KNOTS)
    down, width = np.asarray(p[:n]), np.asarray(p[n:2 * n]) ** 2
    return np.asarray(KNOTS), down - width, down


def _at(x, y, q):
    """Linear, the end slopes beyond."""
    lo, hi = (y[1] - y[0]) / (x[1] - x[0]), (y[-1] - y[-2]) / (x[-1] - x[-2])
    return np.where(q < x[0], y[0] + lo * (q - x[0]), np.where(q > x[-1], y[-1] + hi * (q - x[-1]), np.interp(q, x, y)))


def run_model(x, up, down, lag_m, q, roll):
    """The wheel the model gives at every row: the play operator, then a first-order lag over the way rolled."""
    u, d = _at(x, up, q), _at(x, down, q)
    w = np.empty(len(q))
    now = 0.5 * (u[0] + d[0])
    seen, tyre = np.empty(len(q)), now
    ds = np.diff(roll, prepend=roll[0])
    for i in range(len(q)):
        now = min(max(now, u[i]), d[i])
        tyre += (now - tyre) * (1.0 - math.exp(-ds[i] / max(lag_m, 1e-3)))
        w[i], seen[i] = now, tyre
    return w, seen


def fit(rows, q, roll, at, simple=False):
    """Least squares on the samples: (branches, lag, residuals, play side per row)."""
    from scipy.optimize import least_squares

    wheel = np.array([r["wheel"] for r in rows])
    x = np.asarray(KNOTS)

    def unpack(p):
        if simple:  # ratio, offset, width
            down = p[0] * x + p[1]
            return x, down - p[2] ** 2, down, abs(p[3])
        return (*branches(p[:-1]), abs(p[-1]))

    def miss(p):
        got = run_model(*unpack(p), q, roll)[1][at] - wheel
        # points no pass reached stay near a straight line through their neighbours
        soft = [] if simple else [0.05 * v for y in branches(p[:-1])[1:] for v in np.diff(np.diff(y) / np.diff(x)) * 5.0]
        return np.concatenate((got, soft))

    start = [0.5, 0.5, 1.2, 0.1] if simple else [0.5 * k + 0.5 for k in KNOTS] + [1.2] * len(KNOTS) + [0.1]
    best = least_squares(miss, start, loss="soft_l1", f_scale=1.0, diff_step=1e-3)
    x, up, down, lag = unpack(best.x)
    held, seen = run_model(x, up, down, lag, q, roll)
    return x, up, down, lag, seen[at] - wheel, held


def reach(x, up, down, held, rows, q, at):
    """{'up': [from, to], 'down': ...}: the motor angles whose samples have the model's wheel on that branch. Between them
    the branch was measured; the rest of it is only the fit's smoothing."""
    out = {}
    for name, y in (("up", up), ("down", down)):
        on = sorted(q[i] for i in at if abs(held[i] - _at(x, y, q[i])) < ON_DEG)
        while len(on) >= 3 and on[2] - on[0] > BIN_DEG:  # an end is measured by three samples near each other
            on.pop(0)
        while len(on) >= 3 and on[-1] - on[-3] > BIN_DEG:
            on.pop()
        out[name] = [float(on[0]), float(on[-1])] if len(on) >= 3 else None
    return out


def table_points(x, y, span):
    """The branch over its measured reach: its two ends and the knots between, [[motor, wheel] deg]."""
    qs = [span[0], *(k for k in x if span[0] + 2.0 < k < span[1] - 2.0), span[1]]
    return [[float(v), float(_at(x, y, v))] for v in qs]


def say_rolls(rows):
    print("time s    rolled m  motor deg  wheel deg (gyro)  turned deg (gyro)  by the counts  fork tips aside mm (+ left)")
    for r in rows:
        if "why" in r:
            print(f"{r['t']:9.1f}  {r['gone_m']:+7.3f}  {r['motor']:+8.2f}  left out: {r['why']}")
            continue
        print(f"{r['t']:9.1f}  {r['gone_m']:+7.3f}  {r['motor']:+8.2f}  {r['wheel']:+12.2f}  {r['turned_deg']:+16.2f}  {r['counts_deg']:+13.2f}  "
              f"{1000 * r['tips_aside_m']:+14.0f}")


def rolls(st, right, right_lost, imu, m, track_m, least_m=0.2):
    """Every roll one way of ``least_m`` and more, from both wheels' stand to both wheels' stand, by the gyro: [{t, gone_m,
    motor, wheel, turned_deg, tips_aside_m (the fork tips' way to the left), counts_deg (the turn the two wheels' counts
    give)}]; one with counts lost, a restart or a gyro gap in it is left out, with ``why``. ``right`` / ``right_lost``: the
    right wheel's count and lost-count flag at ``st``'s rows."""
    v = sy.left_speed(st, m)
    windows = []
    for w in sy.still_windows(st, v):
        try:
            sy.bias_and_up(imu, [w])
        except ValueError:
            continue
        windows.append(w)
    bias, up = sy.bias_and_up(imu, windows)
    lost = np.asarray(right_lost, bool) | (False if st.enc_bad is None else st.enc_bad)
    # rolling: either wheel's count changes within 0.3 s about the row
    step = np.concatenate([[False], (np.diff(st.count_l) != 0) | (np.diff(right) != 0)])
    ts, at = st.t_ns / 1e9, np.flatnonzero(step)
    turning = np.zeros(len(ts), bool)
    if len(at):
        k = np.searchsorted(ts[at], ts)
        turning = np.minimum(np.abs(ts - ts[at[np.clip(k, 0, len(at) - 1)]]), np.abs(ts - ts[at[np.clip(k - 1, 0, len(at) - 1)]])) < 0.3
    out = []
    for i0, i1 in sy._runs(turning):
        a, b = max(i0 - 1, 0), min(i1, len(v) - 1)
        left, r = (st.count_l[a:b + 1] - st.count_l[a]) * m, (right[a:b + 1] - right[a]) * m
        gone = (left + r) / 2.0
        if np.ptp(gone) < least_m:
            continue
        row = {"t": float(ts[a]), "gone_m": float(gone[-1]), "motor": float(np.degrees(np.mean(st.q[a:b + 1])))}
        out.append(row)
        if lost[a:b + 1].any() or st.boot[a] != st.boot[b]:
            row["why"] = "counts lost or the board restarted"
            continue
        on = gone * math.copysign(1.0, gone[-1])
        if i0 == 0 or i1 >= len(v):
            row["why"] = "the record begins or ends in it"
            continue
        if np.max(np.maximum.accumulate(on) - on) > 0.01:
            row["why"] = "went both ways without 0.6 s of standing between"
            continue
        at_ = np.unique(np.linspace(0, b - a, 25).astype(int))
        yaw = [0.0] + [gyro_yaw.yaw_change(imu.gyro_t_ns, imu.gyro, bias, up, st.t_ns[a], st.t_ns[a + int(k)], gap_s=0.1) for k in at_[1:]]
        if any(x is None for x in yaw):
            row["why"] = "a gap in the gyro"
            continue
        yaw, gone = np.array(yaw), gone[at_]
        y = float(np.sum(np.diff(gone) * np.sin((yaw[1:] + yaw[:-1]) / 2.0)))
        row.update(wheel=math.degrees(math.atan(yaw[-1] / gone[-1] * WHEELBASE_M)), turned_deg=math.degrees(yaw[-1]),
                   tips_aside_m=y + AXLE_TIP_M * math.sin(yaw[-1]), counts_deg=math.degrees((r[-1] - left[-1]) / track_m))
    return out


def right_counts(record, st):
    """The right wheel's count and lost-count flag at ``st``'s rows, from the same record."""
    t, c, bad = [], [], []
    with open(record, encoding="utf-8") as f:
        for line in f:
            if '"wheel_count_right"' in line:
                try:
                    r = json.loads(line)
                except ValueError:
                    continue
                if r.get("host_ns") is not None:
                    t.append(int(r["host_ns"]))
                    c.append(int(r["wheel_count_right"]))
                    bad.append(bool({"ENCODER_JUMP_R", "ENCODER_GAP"} & set(r.get("fault_flags") or ())))
    o = np.argsort(np.asarray(t), kind="stable")
    t = np.asarray(t)[o]
    k = np.clip(np.searchsorted(t, st.t_ns, side="right") - 1, 0, len(t) - 1)
    return np.asarray(c)[o][k], np.asarray(bad)[o][k]


STRAIGHT_OFF_DEG, STRAIGHT_APART_DEG = 0.5, 1.0  # plan B route 4-3: the forward rolls' mean wheel angle off 0, and their spread


def verdict(rows, wanted=3) -> str:
    """Whether the steering set standing goes straight often enough for the forks (drive_run.py stand 1..3): over the last
    ``wanted`` forward rolls of 0.4-0.7 m, all of them read."""
    rows = [r for r in rows if 0.4 <= r["gone_m"] <= 0.7][-wanted:]
    if len(rows) < wanted or any("why" in r for r in rows):
        return f"no verdict: {sum('why' not in r for r in rows)} of {wanted} forward rolls of 0.4-0.7 m read"
    w = [r["wheel"] for r in rows]
    mean, apart = float(np.mean(w)), max(w) - min(w)
    say = ("not repeatable: no insertion" if apart > STRAIGHT_APART_DEG
           else "straight: go on to the insertion" if abs(mean) <= STRAIGHT_OFF_DEG
           else "repeatable, not straight: correct the straight angle once, three more rolls")
    return f"wheel {', '.join(f'{x:+.2f}' for x in w)} deg: mean {mean:+.2f}, apart {apart:.2f} -> {say}"


def joined(tracks):
    """Records one after another as one track: the wheel comes into the next as if the motor had turned straight there."""
    rows, qs, rolls, ats, n, way = [], [], [], [], 0, 0.0
    for one, q, roll, at in tracks:
        rows += [{**r, "s": r["s"] + way} for r in one]
        qs.append(q)
        rolls.append(np.asarray(roll) - roll[0] + way)
        ats.append(np.asarray(at) + n)
        n, way = n + len(q), float(rolls[-1][-1])
    return rows, np.concatenate(qs), np.concatenate(rolls), np.concatenate(ats)


def passes(q):
    """Per row of the motor's track: the number of its pass and the side the wheel was last pushed to (+1 the motor came
    from the right, turning up; -1 from the left; 0 not known). A turn back of SETTLED_DEG begins a new pass; one of
    LOOSE_DEG and more, until then, leaves the wheel somewhere between."""
    n, way, lo, hi = 0, 0, q[0], q[0]
    num, side = np.zeros(len(q), int), np.zeros(len(q), int)
    for i, x in enumerate(q):
        lo, hi = min(lo, x), max(hi, x)
        if way >= 0 and hi - x >= SETTLED_DEG or way <= 0 and x - lo >= SETTLED_DEG:
            way = -1 if hi - x >= SETTLED_DEG and way >= 0 else 1
            n, lo, hi = n + 1, x, x
        back = (hi - x) if way > 0 else (x - lo)
        num[i], side[i] = n, way if way and back < LOOSE_DEG else 0
    return num, side


def by_side(rows, q, at, table):
    """{(side the motor came from, motor angle to BIN_DEG): [(way rolled, wheel - table, wheel)]}, a mean per pass and way."""
    num, sides = passes(q)
    cells: dict = {}
    for r, i in zip(rows, at, strict=True):
        if sides[i]:
            then = math.degrees(table.branch(0 if sides[i] > 0 else 1, math.radians(r["q"])))
            cells.setdefault(("right" if sides[i] > 0 else "left", int(round(r["q"] / BIN_DEG) * BIN_DEG)), {}).setdefault(
                (int(num[i]), r["way"]), []).append((r["wheel"] - then, r["wheel"]))
    return {k: [(way, *np.mean(v, axis=0)) for (_, way), v in by.items() if len(v) >= 2] for k, by in sorted(cells.items())}


def say_sides(cells):
    """The first table; returns the passes' pooled standard deviation (forward and backward apart), deg."""
    print("came from  motor |  12-21 |    now: forward (passes, apart)    backward (passes, apart) | forward - 12-21   [wheel deg]")
    diffs, spread = [], []
    for (side, k), v in cells.items():
        text, first = "", None
        for way in (1, -1):
            d = np.array([x[1] for x in v if x[0] == way])
            w = np.array([x[2] for x in v if x[0] == way])
            if not len(d):
                text += f"{'-':>27}  "
                continue
            text += f"{w.mean():+12.2f} ({len(d)}, {f'{np.ptp(d):.2f}' if len(d) > 1 else '  - '})     "
            if len(d) > 1:
                spread.append((len(d) - 1, float(np.var(d, ddof=1))))
            if way > 0:
                first = float(d.mean())
        if v:
            then = v[0][2] - v[0][1]
            print(f"  {side:6} {k:+6.0f}  | {then:+6.2f} | {text}| " + ("" if first is None else f"{first:+.2f}"))
        if first is not None:
            diffs.append(first)
    if diffs:
        print(f"forward now - 12-21 over {len(diffs)} lines: mean {np.mean(diffs):+.2f}, rms {np.sqrt(np.mean(np.square(diffs))):.2f} deg")
    pooled = math.sqrt(sum(n * v for n, v in spread) / sum(n for n, _ in spread)) if spread else None
    print("REPEAT " + ("no angle was passed twice from one side" if pooled is None else
                       f"{pooled:.2f} deg of the wheel, one sigma (drive-to-spot asks 1, the insertion 0.5)"))
    return pooled


def picture(path, rows, x, up, down, title):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, ax = plt.subplots(figsize=(9, 6.5))
    g = np.linspace(min(r["q"] for r in rows) - 1, max(r["q"] for r in rows) + 1, 200)
    ax.plot(g, _at(x, up, g), color="#c0392b", lw=2, label="motor turning left (+)")
    ax.plot(g, _at(x, down, g), color="#1f618d", lw=2, label="motor turning right (-)")
    for way, mark, name in ((1, "o", "forward"), (-1, "x", "backward")):
        mine = [r for r in rows if r["way"] == way]
        if mine:
            sc = ax.scatter([r["q"] for r in mine], [r["wheel"] for r in mine], c=[r["s"] for r in mine], marker=mark, s=22,
                            cmap="viridis", vmin=0, vmax=rows[-1]["s"], label=f"measured, {name}")
    fig.colorbar(sc, label="rolled so far [m]")
    ax.set(xlabel="motor angle (KTH) [deg]", ylabel="wheel angle from the gyro [deg]", title=title)
    ax.axhline(0, color="0.8", lw=0.8)
    ax.axvline(0, color="0.8", lw=0.8)
    ax.legend()
    fig.tight_layout()
    fig.savefig(path, dpi=110)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("folder", type=Path)
    ap.add_argument("more", nargs="*", type=Path, help="further records of the same steering, taken into one fit; the pictures and "
                    "loop.json go to the first")
    ap.add_argument("--rolls", action="store_true", help="only each roll as a whole (drive_run.py stand, back)")
    ap.add_argument("--from", dest="t0", type=float, default=-math.inf, help="s of the Jetson's clock")
    ap.add_argument("--to", dest="t1", type=float, default=math.inf)
    a = ap.parse_args(argv)
    car = load_real_vehicle(REPO / "config/real/vehicle.yaml")
    m = 2 * math.pi * car.wheel_radius_m[0] / car.counts_per_wheel_rev[0]
    tracks, whole = [], []
    for folder in (a.folder, *a.more):
        src = next((p for p in (folder / "teleop_cut.jsonl", folder / "teleop.jsonl") if p.exists()), None)
        if src is None or not (folder / "imu.jsonl").exists():
            print(f"{folder}: needs teleop.jsonl and imu.jsonl")
            return 2
        st, imu = sy.load_state(src), sy.load_imu(folder / "imu.jsonl")
        sy.check_together(st, imu)
        if a.rolls:
            whole += [r for r in rolls(st, *right_counts(src, st), imu, m, car.track_m) if a.t0 <= r["t"] <= a.t1]
            continue
        one = samples(st, imu, m, car.track_m, a.t0, a.t1)
        if len(one) < 20:
            print(f"{folder}: only {len(one)} samples of {STEP_M} m: roll more")
            return 1
        tracks.append((one, *history(st, None, m, [r["i"] for r in one])))
    if a.rolls:
        say_rolls(whole)
        print(verdict(whole))
        return 0 if any('why' not in r for r in whole) else 1
    rows, q, roll, at = joined(tracks)
    print(f"{len(rows)} samples over {rows[-1]['s']:.1f} m, motor {min(r['q'] for r in rows):+.1f} .. {max(r['q'] for r in rows):+.1f} deg, "
          f"{np.median([r['v'] for r in rows]):.2f} m/s")
    table = steer_link.load(use="loose")
    pooled = say_sides(by_side(rows, q, at, table))
    sides = passes(q)[1]
    seen = [{int(np.argmin(np.abs(np.asarray(KNOTS) - r["q"]))) for r, i in zip(rows, at, strict=True) if sides[i] == w} for w in (1, -1)]
    if min(len(k) for k in seen) < 4:
        print("not enough of the loop for the play model (the sweep runs give it)")
        x = np.asarray(KNOTS)
        up, down = (np.array([math.degrees(table.branch(b, math.radians(k))) for k in KNOTS]) for b in (0, 1))
        picture(a.folder / "loop.png", rows, x, up, down, f"{a.folder.name}: lines are the 12-21 table")
        print(f"picture {a.folder / 'loop.png'}")
        return 0
    print()
    x, up, down, lag, miss, held = fit(rows, q, roll, at)
    *_, lag1, miss1, _ = fit(rows, q, roll, at, simple=True)
    rms = lambda e: float(np.sqrt(np.mean(np.square(e))))  # noqa: E731
    spans = reach(x, up, down, held, rows, q, at)
    got = [[sp is not None and sp[0] - 1.0 <= k <= sp[1] + 1.0 for k in KNOTS] for sp in (spans["up"], spans["down"])]
    say = lambda y, ok: "".join(f"{v:+8.2f}" if o else "       -" for v, o in zip(y, ok, strict=True))  # noqa: E731
    print("motor angle      " + "".join(f"{k:+8.0f}" for k in KNOTS) + "   (- = not rolled on that side)")
    print("wheel, going up  " + say(up, got[0]))
    print("wheel, going down" + say(down, got[1]))
    print("width            " + say(down - up, [a and b for a, b in zip(*got, strict=True)]))
    print(f"model rms {rms(miss):.2f} deg (rolling lag {lag:.2f} m); one ratio and one width: {rms(miss1):.2f} deg")
    # backward against forward on one side: only where both sides were rolled both ways (sweep with and without --down)
    on = {(w, sd): [-e for r, e, i in zip(rows, miss, at, strict=True) if r["way"] == w and sides[i] == sd] for w in (1, -1) for sd in (1, -1)}
    if min(len(v) for v in on.values()) >= 5:
        for sd, name in ((1, "right"), (-1, "left")):
            print(f"backward - forward, motor from the {name}: {np.mean(on[-1, sd]) - np.mean(on[1, sd]):+.2f} deg")
    else:
        print("backward against forward: not separable (each side was rolled one way only: add sweep --down)")
    picture(a.folder / "loop.png", rows, x, up, down, f"{a.folder.name}: model rms {rms(miss):.2f} deg, repeat "
            + ("-" if pooled is None else f"{pooled:.2f} deg"))
    (a.folder / "loop.json").write_text(json.dumps({
        "source": [f.name for f in (a.folder, *a.more)], "branches_deg": {n: table_points(x, y, spans[n]) if spans[n] else [] for n, y in (("up", up), ("down", down))},
        "lag_m": lag, "rms_deg": rms(miss), "simple_rms_deg": rms(miss1), "repeat_deg": pooled,
        "samples": [{k: r[k] for k in ("t", "s", "q", "wheel", "way", "v")} for r in rows]}))
    print(f"picture {a.folder / 'loop.png'}; table: tools/steer_link_table.py {a.folder / 'loop.json'} --label ...")
    return 0


if __name__ == "__main__":
    sys.exit(main())
