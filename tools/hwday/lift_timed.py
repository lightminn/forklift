#!/usr/bin/env python3
"""The lift's speed by drive time, for a truck without the lift encoder (order sheet ⑧a, "엔코더가 없으면";
docs/plans/2026-12-17-lift-by-drive-time.md 3, 5).

Raise and lower the forks with R1 / L1 in separate presses of about 1, 2 and 3 s, and read the tape once before the
first and after every press. The teleop console records every session (``~/teleop_runs/<run>/teleop.jsonl``). Then:

  python tools/hwday/lift_timed.py <record>                        # the presses, numbered: time, duty, current, battery
  python tools/hwday/lift_timed.py <record> --pick 0-5 --height-cm 0,1.8,5.6,11.4,9.1,4.6,0 --load empty --write
  python tools/hwday/lift_timed.py <record> --pick 0-6 --skip 3 --height-cm 0,...   # press 3 met an end: height written, not used
  python tools/hwday/lift_timed.py <record> --pick 0-5 --from-floor 0 --height-cm ...   # press 0 began on the floor
  python tools/hwday/lift_timed.py <record> --pick 6-11 --height-cm 0,... --load loaded --write
  python tools/hwday/lift_timed.py --top-cm 27.5 --sink-cm-per-min 0.2 --write
  python tools/hwday/lift_timed.py --up-duty 0.20 --write          # what the next arming's R1 uses
  python tools/hwday/lift_timed.py --reverse yes --write           # R1 lowered the forks: turned round without a reflash

Each direction is fitted as ``height change = speed x (time - start delay)``. A press up from the floor also takes up the slack wound off there: named with
``--from-floor`` it stays out of the speeds and gives ``floor_delay_s``. ``--write`` puts the result into
``config/real/lift_timed.yaml``; it counts as measured once the bare forks' speeds and the top are there. Exit 0 with
a result, 2 refused (the reason is printed)."""

from __future__ import annotations

import argparse
import json
import os
import statistics
import sys
from dataclasses import dataclass
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "src"))

from forklift_core.mcu_link.battery import battery_volts, load_battery_scale  # noqa: E402
from forklift_core.plant.lift_timed import (  # noqa: E402
    DUTY_TOL_E4, LIFT_TIMED_YAML, REPORT_GAP_US, VOLTS_RATIO, parse_lift_timed,
)

H = 3
MIN_PRESS_S = 0.1
SETTLED_S = 0.3  # the current of a press is read after this much of it (the motor's start)
SPREAD_MIN_S = 0.5  # the presses of one direction differ at least this much, or speed and delay cannot be told apart


@dataclass(frozen=True)
class Press:
    index: int
    t_s: float
    way: int  # +1 up, -1 down (after the board's sign)
    driven_s: float
    duty: float
    current_ma: float | None
    battery_v: float | None


def load_presses(paths, *, duty_sign: int = 1, scale=None) -> list[Press]:
    """Every press of the record's last boot: joined STATE rows whose H duty goes one way."""
    rows, boot = [], None
    for path in paths:
        for line in Path(path).read_text(encoding="utf-8").splitlines():
            if '"state"' not in line:
                continue
            try:
                r = json.loads(line)
            except json.JSONDecodeError:
                continue  # a torn last line
            if not isinstance(r, dict) or r.get("t") != "state" or not r.get("duty_e4"):
                continue
            if r["boot_id"] != boot:
                boot, rows = r["boot_id"], []
            rows.append(r)
    out, run = [], []
    t0 = int(rows[0]["mcu_time_us"]) if rows else 0

    def close():
        if len(run) < 2:
            return
        driven = (int(run[-1]["mcu_time_us"]) - int(run[0]["mcu_time_us"])) * 1e-6
        if driven < MIN_PRESS_S:
            return
        late = [r for r in run if int(r["mcu_time_us"]) - int(run[0]["mcu_time_us"]) >= SETTLED_S * 1e6] or run
        amps = [abs(r["current_ma"][H]) for r in late if r.get("current_ma")]
        volts = [v for r in run if scale is not None and (v := battery_volts(r.get("battery_adc"), scale)) is not None]
        out.append(Press(index=len(out), t_s=(int(run[0]["mcu_time_us"]) - t0) * 1e-6,
                         way=1 if run[0]["duty_e4"][H] * duty_sign > 0 else -1, driven_s=driven,
                         duty=max(abs(r["duty_e4"][H]) for r in run) / 1e4,  # reached after the soft start
                         current_ma=statistics.median(amps) if amps else None,
                         battery_v=statistics.median(volts) if volts else None))

    for r in rows:
        d = int(r["duty_e4"][H])
        if run and (d * run[-1]["duty_e4"][H] <= 0 or r.get("arm_gen") != run[-1].get("arm_gen")
                    or not 0 < int(r["mcu_time_us"]) - int(run[-1]["mcu_time_us"]) <= REPORT_GAP_US):
            close()
            run = []
        if d:
            run.append(r)
    close()
    return out


def fit(presses: list[Press], heights_cm: list[float], *, skip=(), delay_s: float | None = None,
        ref_v: float | None = None, from_floor: int | None = None) -> dict:
    """The two speeds and the start delay from presses in order and the heights around them; ValueError when they
    do not settle it. ``skip``: indexes (of the record) whose own travel is not used. ``delay_s`` / ``ref_v``: the start
    delay and the battery the other load was measured with -- one of each is stored, so the speeds are fitted to them.
    ``from_floor``: the press up that began with the forks on the floor; out of the speeds, it gives the floor delay."""
    if len(heights_cm) != len(presses) + 1:
        raise ValueError(f"누름 {len(presses)}번에는 높이가 {len(presses) + 1}개 필요합니다(처음 높이 포함): {len(heights_cm)}개")
    first = next((k for k, p in enumerate(presses) if p.index == from_floor), None)
    if from_floor is not None and (first is None or presses[first].way < 0 or from_floor in skip):
        raise ValueError("--from-floor 는 고른 번호 가운데 올림 하나여야 합니다")
    skip = {*skip, from_floor}
    used = [p for p in presses if p.index not in skip]
    volts = [p.battery_v for p in used if p.battery_v is not None]
    ref = ref_v if ref_v is not None else statistics.median(volts) if volts else None

    def rate(p):  # the battery's share of a press's speed, as the estimator takes it
        return 1.0 if ref is None or p.battery_v is None else min(max(p.battery_v / ref, VOLTS_RATIO[0]), VOLTS_RATIO[1])

    speeds, delays, ways = {}, [], []
    for way, name in ((1, "up"), (-1, "down")):
        pts = [(p.driven_s, way * (b - a) / 100.0, rate(p)) for p, a, b in zip(presses, heights_cm, heights_cm[1:])
               if p.way == way and p.index not in skip]
        ko = "올림" if way > 0 else "내림"
        if len(pts) < 2 or max(x[0] for x in pts) - min(x[0] for x in pts) < SPREAD_MIN_S:
            raise ValueError(f"{ko}: 길이가 {SPREAD_MIN_S} 초 넘게 다른 누름이 둘 이상 필요합니다")
        duties = [p.duty for p in presses if p.way == way and (p in used or p.index == from_floor)]
        if max(duties) - min(duties) > DUTY_TOL_E4 / 1e4:
            raise ValueError(f"{ko}: 고른 누름의 duty 가 서로 다릅니다 {sorted(set(duties))}")
        even = [(t, h / r) for t, h, r in pts]  # what it would have moved at the reference battery
        mt, mh = (sum(x) / len(even) for x in zip(*even))
        v = sum((t - mt) * (h - mh) for t, h in even) / sum((t - mt) ** 2 for t, _ in even)
        if not v > 0:
            raise ValueError(f"{ko}: 오래 누를수록 더 움직이지 않았습니다. 줄자 값과 누름 번호를 확인하세요")
        speeds[f"{name}_duty"] = statistics.median(duties)
        delays.append(max(0.0, mt - mh / v))
        ways.append((name, pts))
    delay = sum(delays) / 2 if delay_s is None else delay_s
    residual = []
    for name, pts in ways:  # each way again with the one delay that is stored; the misfit shown is that model's
        on = [(max(0.0, t - delay) * r, h) for t, h, r in pts]
        speeds[name] = sum(t * h for t, h in on) / sum(t * t for t, _ in on)
        residual += [abs(h - speeds[name] * t) for t, h in on]
    floor = None
    if first is not None:
        p = presses[first]
        rise = (heights_cm[first + 1] - heights_cm[first]) / 100.0
        floor = max(0.0, p.driven_s - delay - rise / (speeds["up"] * rate(p)))
    return {"floor_delay_s": floor, "up_mps": speeds["up"], "down_mps": speeds["down"], "up_duty": speeds["up_duty"],
            "down_duty": speeds["down_duty"], "start_delay_s": delay,
            "battery_v": ref, "residual_cm": max(residual) * 100.0}


def _num(v, nd: int) -> str:
    return "null" if v is None else f"{round(float(v), nd)}"


def _pair(p) -> str:
    return "null" if p is None else f"{{up_mps: {_num(p['up_mps'], 5)}, down_mps: {_num(p['down_mps'], 5)}}}"


def render(data: dict, text: str) -> str:
    """``text`` (the file) with the values of ``data``, its comments kept."""
    lines, skip = [], False
    if not any(line.startswith("floor_delay_s:") for line in text.splitlines()):  # a file from before 2026-12-21
        text = "\n".join(line + ("\nfloor_delay_s: 0.0" if line.startswith("start_delay_s:") else "")
                         for line in text.splitlines())
    values = {"measured": str(data["measured"]).lower(), "up_duty": _num(data["up_duty"], 3),
              "down_duty": _num(data["down_duty"], 3), "reverse": str(data["reverse"]).lower(), "empty": _pair(data["empty"]), "loaded": _pair(data["loaded"]),
              "start_delay_s": _num(data["start_delay_s"], 3),
              "floor_delay_s": _num(data.get("floor_delay_s") or 0.0, 2), "top_m": _num(data["top_m"], 4),
              "battery_v": _num(data["battery_v"], 2), "sink_m_per_min": _num(data["sink_m_per_min"], 4)}
    for line in text.splitlines():
        if skip and line.startswith(" "):
            continue
        skip = False
        key = line.split(":", 1)[0]
        if key in values:
            note = "  #" + line.split("#", 1)[1] if "#" in line else ""
            lines.append(f"{key}: {values[key]}{note}")
            skip = key in ("empty", "loaded")
        else:
            lines.append(line)
    return "\n".join(lines) + "\n"


def _picks(text: str) -> list[int]:
    out = []
    for part in text.split(","):
        a, _, b = part.partition("-")
        out += range(int(a), int(b or a) + 1)
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("record", nargs="*")
    ap.add_argument("--pick", type=_picks, help="the presses measured, e.g. 0-5 or 1,2,4")
    ap.add_argument("--skip", type=_picks, default=[], help="of those, the presses that met the floor or the top")
    ap.add_argument("--from-floor", type=int, help="of those, the press up that began with the forks on the floor")
    ap.add_argument("--height-cm", type=lambda s: [float(x) for x in s.split(",")],
                    help="the tape before the first of them and after each")
    ap.add_argument("--load", choices=("empty", "loaded"))
    ap.add_argument("--top-cm", type=float)
    ap.add_argument("--sink-cm-per-min", type=float)
    ap.add_argument("--up-duty", type=float)
    ap.add_argument("--down-duty", type=float)
    ap.add_argument("--reverse", choices=("yes", "no"), help="yes when R1 lowers the forks")
    ap.add_argument("--duty-sign", type=int, choices=(1, -1), default=1, help="vehicle.yaml lift.duty_sign")
    ap.add_argument("--yaml", type=Path, default=LIFT_TIMED_YAML)
    ap.add_argument("--write", action="store_true")
    a = ap.parse_args(argv)
    text = a.yaml.read_text(encoding="utf-8")
    data = yaml.safe_load(text)
    if not isinstance((data.get("empty") or {}).get("up_mps"), (int, float)):
        data["empty"] = None
    try:
        if a.record:
            try:
                scale = load_battery_scale()
            except (OSError, ValueError):
                scale = None
            presses = load_presses(a.record, duty_sign=-a.duty_sign if data["reverse"] else a.duty_sign, scale=scale)
            if a.pick is None:
                for p in presses:
                    ma = "-" if p.current_ma is None else f"{p.current_ma:.0f} mA"
                    bat = "-" if p.battery_v is None else f"{p.battery_v:.1f} V"
                    print(f"{p.index:3d}  {p.t_s:7.1f} s  {'올림' if p.way > 0 else '내림'}  {p.driven_s:5.2f} s  "
                          f"duty {p.duty:.2f}  {ma}  {bat}")
                return 0 if presses else 2
            if a.load is None or a.height_cm is None:
                raise ValueError("--pick 에는 --height-cm 과 --load empty|loaded 가 같이 필요합니다")
            if any(i >= len(presses) for i in a.pick):
                raise ValueError(f"그런 누름이 없습니다(0–{len(presses) - 1})")
            if a.pick != list(range(a.pick[0], a.pick[0] + len(a.pick))):
                raise ValueError("--pick 은 이어진 번호여야 합니다(빠진 누름이 움직인 만큼이 다음 누름에 섞입니다). "
                                 "끝에 닿은 누름도 높이를 적고 --skip 번호로 빼세요")
            if set(a.skip) - set(a.pick):
                raise ValueError(f"--skip 번호가 --pick 안에 없습니다: {sorted(set(a.skip) - set(a.pick))}")
            other = data["loaded" if a.load == "empty" else "empty"]
            got = fit([presses[i] for i in a.pick], a.height_cm, skip=a.skip,
                      delay_s=data["start_delay_s"] if other else None, ref_v=data["battery_v"] if other else None,
                      from_floor=a.from_floor)
            if other and (abs(got["up_duty"] - data["up_duty"]) > DUTY_TOL_E4 / 1e4
                          or abs(got["down_duty"] - data["down_duty"]) > DUTY_TOL_E4 / 1e4):
                raise ValueError(f"빈 포크와 짐의 duty 가 다릅니다: 이번 {got['up_duty']:.2f}/{got['down_duty']:.2f}, "
                                 f"앞서 {data['up_duty']:.2f}/{data['down_duty']:.2f}. 같은 duty 로 재야 합니다")
            if any(abs(got[k] - data[k]) > DUTY_TOL_E4 / 1e4 for k in ("up_duty", "down_duty")):
                data["floor_delay_s"] = 0.0  # another duty's; --from-floor below gives this one's
            data[a.load] = {k: got[k] for k in ("up_mps", "down_mps")}
            data.update({k: got[k] for k in ("up_duty", "down_duty")}, start_delay_s=got["start_delay_s"])
            if got["floor_delay_s"] is not None:
                data["floor_delay_s"] = got["floor_delay_s"]
            data["battery_v"] = got["battery_v"] if got["battery_v"] is not None else data["battery_v"]
            print(f"올림 {got['up_mps'] * 100:.2f} cm/s, 내림 {got['down_mps'] * 100:.2f} cm/s, "
                  f"출발 지연 {got['start_delay_s']:.2f} 초, 가장 큰 어긋남 {got['residual_cm']:.1f} cm"
                  + ("" if got["floor_delay_s"] is None else f", 바닥에서 뜰 때 더 {got['floor_delay_s']:.2f} 초"))
        for key, value, factor in (("top_m", a.top_cm, 0.01), ("sink_m_per_min", a.sink_cm_per_min, 0.01),
                                   ("up_duty", a.up_duty, 1.0), ("down_duty", a.down_duty, 1.0)):
            if value is None:
                continue
            if key in ("up_duty", "down_duty") and data[key] != value and (data["empty"] or data["loaded"]):
                data["empty"] = data["loaded"] = None
                data["floor_delay_s"] = 0.0
                print("duty 가 바뀌어 앞서 잰 속도를 지웠습니다. 다시 재야 합니다")
            data[key] = value * factor
        if a.reverse is not None:
            data["reverse"] = a.reverse == "yes"
        data["measured"] = data["empty"] is not None and data["top_m"] is not None
        if data["empty"] is None:
            data["empty"] = {"up_mps": None, "down_mps": None}
        new = render(data, text)
        parse_lift_timed(new)
    except ValueError as why:
        print(f"못 썼습니다: {why}", file=sys.stderr)
        return 2
    if a.write:
        tmp = a.yaml.with_name(a.yaml.name + ".tmp")
        tmp.write_text(new, encoding="utf-8")
        os.replace(tmp, a.yaml)  # the console reads it at every arming: never half of it
        print(f"{a.yaml} 에 썼습니다" + ("" if data["measured"] else " (아직 '잰 값'이 아닙니다: 빈 포크 속도와 맨 위 높이가 필요)"))
    return 0


if __name__ == "__main__":
    sys.exit(main())
