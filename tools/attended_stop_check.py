"""The day's stop check for ``real_autonomy --attended`` (lead 2026-12-22), read off the teleop console's records: a STOP
on the console, the commands lost (the MCU's USB cable pulled) and the main power switched off, each while driving by
hand. The distances and times are the wheels' own counts (C13's evidence of the day); nobody measures anything by hand.

    python tools/attended_stop_check.py ~/teleop_runs --out stop_check.json --power-cut-stopped

A folder gives its records of the last 12 hours from the newest back to the last one a power cut ended (no footer,
another boot of this host), and those that boot ended in the quarter hour before it, none from before the newest one's
board or image; records given by name are read too.
Run it on the truck's computer, whose clock dates its own records.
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
NOT_COUNTED = {"released": "R2 를 놓은 뒤에 눌러 세지 않음 — R2 를 누른 채 STOP 을 다시",
               "board_gave_up": "보드가 STOP 이 아니라 명령이 끊겨 스스로 선 것이라 세지 않음 — 명령이 이어질 때 STOP 을 다시",
               "stop_pressed": "선을 뽑기 바로 전에 STOP 을 눌러 무엇이 세웠는지 알 수 없어 세지 않음 — STOP 을 누르지 말고 다시 뽑기",
               "stood": "꺼지기 전에 차가 이미 서 있어 세지 않음 — 굴러가는 중에 다시"}
OLD = {"old": f"셋 가운데 하나가 {attended_stop.MAX_AGE_S / 3600:.0f} 시간보다 오래됐거나 시각이 앞섬 — 그것을 다시 합니다"}
WHY = {"too_far": "너무 멀리 감(10 cm)", "moved_again": "선 뒤 다시 움직임", "not_stopped": "선 모습이 기록에 없음",
       "still_armed": "선이 빠졌는데 보드가 스스로 서지 않고 계속 무장이었음",
       "not_said": "기록만으로는 알 수 없음. 굴러가는 중에 주 전원을 껐고 바퀴가 서는 것을 봤으면 --power-cut-stopped 를 붙여 다시"}
UNREADABLE = {"no_header": "원격조종 기록이 아님(첫 줄이 header 가 아님)", "no_states": "보드 상태가 한 줄도 없음",
              "board_unnamed": "보드 일련번호가 없는 기록이 있음(고치기 전 콘솔로 찍은 기록, 또는 USB 정보를 못 읽음)",
              "two_boards": "보드나 이미지가 둘 이상 섞여 있음",
              "undated": "기록의 시각을 알 수 없음(시계가 맞기 전에 끝난 기록) — 그 기록을 빼거나, 셋을 다시 합니다",
              "no_records": "지난 12 시간의 기록이 이 폴더에 없음"}
BEFORE_CUT_NS = 900 * 10**9  # the check takes 8 minutes: the console closed or turned its record over during it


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


def _ends(path: Path) -> tuple:
    """``(host boot, whether it has a footer, its last monotonic ns)`` of a record, by its first and last lines."""
    with path.open("rb") as f:
        head = json.loads(f.readline())
        f.seek(max(0, path.stat().st_size - 16384))
        tail = f.read().splitlines()
    last, ended = head.get("start_mono_ns") or 0, False
    for line in tail:
        try:
            r = json.loads(line)
            last = max(last, int(r.get("host_ns") or r.get("now_ns") or r.get("end_mono_ns") or 0))
        except (ValueError, TypeError, AttributeError):
            continue  # the piece the tail began in, or the line the power cut short
        ended = ended or r.get("t") == "footer"
    return head.get("host_boot_id"), ended, last


def _board(path: Path) -> tuple | None:
    """The first board a record names: its serial and product; None when it never saw one."""
    with path.open(encoding="utf-8", errors="replace") as f:
        for line in f:
            if '"usb_product"' in line:
                try:
                    r = json.loads(line)
                except ValueError:
                    continue
                if r.get("t") == "usb_product":
                    return r.get("serial"), r.get("product")
    return None


def records_in(folder: Path, boot) -> list:
    """The folder's records of the check (module docstring)."""
    out, cut, board = [], None, None
    since = time.time() - attended_stop.MAX_AGE_S
    for p in sorted(folder.glob("*/teleop.jsonl"), key=lambda q: q.stat().st_mtime, reverse=True):
        if p.stat().st_mtime < since:
            break
        try:
            of, ended, last = _ends(p)
        except (ValueError, TypeError, AttributeError):
            continue  # cut in its first line: nothing in it
        if cut is not None and (of != cut[0] or cut[1] - last > BEFORE_CUT_NS):
            break
        named = _board(p)
        if board is not None and named is not None and named != board:
            break  # flashed since, or another board: its stops say nothing of this one
        board = board or named
        out.append(p)
        if cut is None and not ended and of != boot:
            cut = of, last
    if not out:
        raise attended_stop.Unreadable("no_records")
    return out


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
            if kind == "power_cut":
                how.append("선 것은 사람이 봄" if e["said_stopped"] else "선 것을 사람이 말해야 함")
                if e.get("reset_cause") not in (None, "POWER"):
                    how.append(f"보드가 적은 다시 켜진 까닭은 전원이 아니라 {e['reset_cause']}")
            at = time.strftime("%H:%M:%S", time.localtime(e["wall"]))
            out.append(f"{NAMES[kind]} {at}: {'통과' if e['pass'] else '실패 — ' + WHY.get(e['why'], str(e['why']))}"
                       f" ({' · '.join(how)})")
    for g in check["not_counted"]:
        if g["kind"] in check["missing"]:
            out.append(f"  {NAMES[g['kind']]} {time.strftime('%H:%M:%S', time.localtime(g['wall']))}: {NOT_COUNTED[g['why']]}")
    if "power_cut" in check["missing"]:
        out.append("  주 전원: 전원을 다시 켠 뒤의 기록까지 주고, 굴러가는 중에 껐고 서는 것을 봤으면 --power-cut-stopped 를 붙입니다")
    if "command_loss" in check["missing"]:
        for g in check["unexplained_silences"]:
            at = time.strftime("%H:%M:%S", time.localtime(g["wall"]))
            out.append(f"  {at} 부터 {g['silent_s']:.1f} s 동안 보드 상태가 비었지만 USB 를 뽑은 것인지 기록이 빈 것인지 "
                       + ("알 수 없고, 보드는 계속 무장이었습니다" if g["still_armed"] else
                          "알 수 없습니다. 이때 뽑았으면 --usb-pulled 를 붙여 다시"))
    return out


def write(out: Path, check: dict) -> None:
    tmp = out.with_name(out.name + ".tmp")
    tmp.write_text(json.dumps(check, indent=1, ensure_ascii=False) + "\n", encoding="utf-8")
    os.replace(tmp, out)


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("records", nargs="+", type=Path, help="the console's record folder (~/teleop_runs), or records")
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
    from forklift_core.plant.record_writer import host_boot_id

    # nothing of an earlier check stands from here on: one that cannot be made is written as not made
    write(a.out, {"schema": attended_stop.SCHEMA, "pass": False, "why": "not_judged"})
    if time.time() < attended_stop.CLOCK_SET_S:
        print("확인할 수 없음: 이 컴퓨터의 시계가 아직 맞지 않음 — 망에 붙어 시계가 맞은 뒤(date 로 확인) 다시")
        return 2
    here = (host_boot_id(), time.time(), time.monotonic_ns())
    v = load_real_vehicle(a.vehicle)
    model = yaml.safe_load(a.layer.read_text(encoding="utf-8"))["permission"]
    model = {k: float(model[k]) for k in ("latency_s", "decel_mps2")}
    try:
        records = list(dict.fromkeys(q.resolve() for r in a.records for q in
                                     (records_in(r, here[0]) if r.is_dir() else [r])))
        print("읽는 기록:", *records, sep="\n  ")
        check = attended_stop.judge([read_rows(r) for r in records], mtimes=[lambda r=r: r.stat().st_mtime for r in records],
                                    here=here, radius_m=v.wheel_radius_m,
                                    counts_per_rev=v.counts_per_wheel_rev, stop_model=model,
                                    usb_pulled=a.usb_pulled, power_cut_stopped=a.power_cut_stopped)
    except (OSError, ValueError, KeyError) as err:
        print(f"확인할 수 없음: {UNREADABLE.get(str(err.args[0]) if err.args else '', err)}")
        return 2
    check["records"] = [{"path": str(r), "sha256": hashlib.sha256(r.read_bytes()).hexdigest()} for r in records]
    write(a.out, check)
    print("\n".join(lines_of(check)))
    # what the operating run will say of this file on this board: never a pass here and a refusal there
    why, _ = attended_stop.refusal(a.out, {"usb_serial": check["board_serial"], "usb_product": check["product"]}, time.time())
    if why in OLD:
        print(OLD[why])
    print(f"오늘의 정지 확인: {'통과' if why is None else '통과 못 함'} → {a.out}")
    return 0 if why is None else 2


if __name__ == "__main__":
    sys.exit(main())
