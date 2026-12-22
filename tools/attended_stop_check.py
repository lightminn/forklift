"""The day's stop check for ``real_autonomy --attended`` (lead 2026-12-22), read off the teleop console's records: a STOP
on the console, the commands lost (the MCU's USB cable pulled) and the main power switched off, each while driving by
hand. The distances and times are the wheels' own counts (C13's evidence of the day); nobody measures anything by hand.

    python tools/attended_stop_check.py RECORD.jsonl [RECORD.jsonl ...] --out stop_check.json --power-cut-stopped

Give every record of the check: the one the power cut ended and the one after it, which shows the board started anew.
What no record can show the person says here, in this one line:
``--power-cut-stopped``: I switched the main power off while the truck rolled, and saw the wheels stand.
``--usb-pulled``: I pulled the USB cable while it rolled -- asked for only when the output says the record cannot tell.
Exit 0 when all three stops were made and passed, 2 otherwise; the file is written either way."""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import sys
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "src"))

from forklift_core.live import attended_stop  # noqa: E402

NAMES = {"console_stop": "콘솔 정지", "command_loss": "명령 끊김(USB 뽑기)", "power_cut": "주 전원 끄기"}
WHY = {"too_far": "너무 멀리 감(10 cm)", "moved_again": "선 뒤 다시 움직임", "not_stopped": "선 모습이 기록에 없음",
       "not_said": "기록만으로는 알 수 없음. 굴러가는 중에 주 전원을 껐고 바퀴가 서는 것을 봤으면 --power-cut-stopped 를 붙여 다시"}
UNREADABLE = {"no_header": "원격조종 기록이 아님(첫 줄이 header 가 아님)", "no_states": "보드 상태가 한 줄도 없음",
              "board_unnamed": "보드 일련번호가 없는 기록이 있음(고치기 전 콘솔로 찍은 기록, 또는 USB 정보를 못 읽음)",
              "two_boards": "보드나 이미지가 둘 이상 섞여 있음"}


def read_rows(path: Path):
    """The record's rows one by one; the last line may be cut short (the power went while it was written)."""
    bad = None
    with path.open(encoding="utf-8", errors="replace") as f:
        for i, line in enumerate(f):
            if bad is not None:
                raise ValueError(f"{path}: line {bad} is not JSON")
            try:
                yield json.loads(line)
            except ValueError:
                bad = i + 1


def lines_of(check: dict) -> list:
    out = []
    for kind in attended_stop.KINDS:
        if not check["items"][kind]:
            out.append(f"{NAMES[kind]}: 기록에 없음 — 0.05 m/s 넘게 달리는 중에 다시 합니다")
        for e in check["items"][kind]:
            how = [] if e["speed_mps"] is None else [f"{e['speed_mps']:.2f} m/s 에서"]
            how.append("거리는 기록되지 않음" if e["distance_m"] is None else f"{e['distance_m'] * 100:.1f} cm")
            if e["time_s"] is not None:
                how.append(f"{e['time_s']:.2f} s")
            elif e.get("time_at_most_s") is not None:
                how.append(f"{e['time_at_most_s']:.1f} s 안")
            if e["over_model"]:
                how.append("설정한 정지 거리보다 김")
            if e.get("since_command_s") is not None:
                how.append(f"마지막 명령 뒤 {e['since_command_s']:.2f} s·{e['since_command_m'] * 100:.0f} cm 더 간 다음")
            if e.get("rolling_in_record") is False:
                how.append("굴러가던 마지막 몇 초는 기록에 남지 않아 사람의 말로 인정")
            at = time.strftime("%H:%M:%S", time.localtime(e["wall"]))
            out.append(f"{NAMES[kind]} {at}: {'통과' if e['pass'] else '실패 — ' + WHY.get(e['why'], str(e['why']))}"
                       f" ({' · '.join(how)})")
    if "power_cut" in check["missing"]:
        out.append("  주 전원: 전원을 다시 켠 뒤의 기록까지 주고, 굴러가는 중에 껐고 서는 것을 봤으면 --power-cut-stopped 를 붙입니다")
    if "command_loss" in check["missing"]:
        for g in check["unexplained_silences"]:
            at = time.strftime("%H:%M:%S", time.localtime(g["wall"]))
            out.append(f"  {at} 부터 {g['silent_s']:.1f} s 동안 보드 상태가 비었지만 USB 를 뽑은 것인지 기록이 빈 것인지 "
                       + ("알 수 없고, 보드는 계속 무장이었습니다" if g["still_armed"] else
                          "알 수 없습니다. 이때 뽑았으면 --usb-pulled 를 붙여 다시"))
    return out


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("records", nargs="+", type=Path)
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--vehicle", type=Path, default=REPO / "config/real/vehicle.yaml")
    p.add_argument("--layer", type=Path, default=REPO / "config/real/obstacle_layer_real.yaml")
    p.add_argument("--power-cut-stopped", action="store_true",
                   help="the person: the main power was switched off while the truck rolled, and the wheels stood")
    p.add_argument("--usb-pulled", action="store_true",
                   help="the person: the USB cable was pulled while it rolled (where the record cannot tell)")
    a = p.parse_args(argv)
    import yaml

    from forklift_core.plant.real_vehicle import load_real_vehicle

    v = load_real_vehicle(a.vehicle)
    model = yaml.safe_load(a.layer.read_text(encoding="utf-8"))["permission"]
    model = {k: float(model[k]) for k in ("latency_s", "decel_mps2")}
    try:
        check = attended_stop.judge([read_rows(r) for r in a.records], radius_m=v.wheel_radius_m,
                                    counts_per_rev=v.counts_per_wheel_rev, stop_model=model,
                                    usb_pulled=a.usb_pulled, power_cut_stopped=a.power_cut_stopped)
    except (OSError, ValueError, KeyError) as err:
        print(f"확인할 수 없음: {UNREADABLE.get(str(err.args[0]) if err.args else '', err)}")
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
