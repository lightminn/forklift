"""The day's stop check for ``real_autonomy --attended`` (lead 2026-12-22), read off the teleop console's records: a STOP
on the console, the MCU's USB cable pulled and the main power switched off, each while driving by hand. The distances
and times are the wheels' own counts (C13's evidence of the day); nobody measures anything by hand.

    python tools/attended_stop_check.py RECORD.jsonl [RECORD.jsonl ...] --out stop_check.json --power-cut-stopped

Give every record of the check: the one the power cut ended and the one after it, which shows the board started anew.
``--power-cut-stopped``: the person saw the wheels stand when the power went (no record can show it). Exit 0 when all
three stops were made and passed, 2 otherwise; the file is written either way."""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "src"))

from forklift_core.live import attended_stop  # noqa: E402

NAMES = {"console_stop": "콘솔 정지", "link_cut": "USB 뽑기", "power_cut": "주 전원 끄기"}
WHY = {"too_far": "10 cm 를 넘김", "moved_again": "선 뒤 다시 움직임", "not_stopped": "멈추지 않음",
       "not_seen_stopped": "바퀴가 섰는지 본 사람의 확인이 없음(--power-cut-stopped)"}


def read_rows(path: Path) -> list:
    """The record's rows; the last line may be cut short (the power went while it was written)."""
    lines = path.read_text(encoding="utf-8", errors="replace").splitlines()
    out = []
    for i, line in enumerate(lines):
        try:
            out.append(json.loads(line))
        except ValueError:
            if i != len(lines) - 1:
                raise ValueError(f"{path}: line {i + 1} is not JSON") from None
    if not out or out[0].get("t") != "header":
        raise ValueError(f"{path}: not a teleop record (no header row)")
    return out


def lines_of(check: dict) -> list:
    out = []
    for kind in attended_stop.KINDS:
        if not check["items"][kind]:
            out.append(f"{NAMES[kind]}: 기록에 없음 — 0.05 m/s 넘게 달리는 중에 다시 합니다")
        for e in check["items"][kind]:
            d = "거리는 기록되지 않음" if e["distance_m"] is None else f"{e['distance_m'] * 100:.1f} cm"
            s = "" if e["time_s"] is None else f" · {e['time_s']:.2f} s"
            over = " · 설정한 정지 거리보다 김" if e["over_model"] else ""
            out.append(f"{NAMES[kind]}: {'통과' if e['pass'] else '실패 — ' + WHY.get(e['why'], str(e['why']))}"
                       f" ({e['speed_mps']:.2f} m/s 에서 {d}{s}{over})")
    return out


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("records", nargs="+", type=Path)
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--vehicle", type=Path, default=REPO / "config/real/vehicle.yaml")
    p.add_argument("--layer", type=Path, default=REPO / "config/real/obstacle_layer_real.yaml")
    p.add_argument("--power-cut-stopped", action="store_true", help="a person saw the wheels stand at the power cut")
    a = p.parse_args(argv)
    import yaml

    from forklift_core.plant.real_vehicle import load_real_vehicle

    v = load_real_vehicle(a.vehicle)
    model = yaml.safe_load(a.layer.read_text(encoding="utf-8"))["permission"]
    model = {k: float(model[k]) for k in ("latency_s", "decel_mps2")}
    try:
        check = attended_stop.judge([read_rows(r) for r in a.records], radius_m=v.wheel_radius_m,
                                    counts_per_rev=v.counts_per_wheel_rev, stop_model=model,
                                    power_cut_seen_stopped=a.power_cut_stopped)
    except ValueError as err:
        print(f"확인할 수 없음: {err}")
        return 2
    check["records"] = [{"path": str(r), "sha256": hashlib.sha256(r.read_bytes()).hexdigest()} for r in a.records]
    tmp = a.out.with_name(a.out.name + ".tmp")
    tmp.write_text(json.dumps(check, indent=1, ensure_ascii=False) + "\n", encoding="utf-8")
    os.replace(tmp, a.out)
    print("\n".join(lines_of(check)))
    print(f"오늘의 정지 확인: {'통과' if check['pass'] else '통과 못 함'} → {a.out}")
    return 0 if check["pass"] else 2


if __name__ == "__main__":
    sys.exit(main())
