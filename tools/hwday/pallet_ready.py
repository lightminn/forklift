#!/usr/bin/env python3
"""Hardware day: what a round needs before its first drive, done by itself: the forks on the floor and the wheels seen to count.

  pallet_ready.py all       the forks down if the camera sees them up (or sees no floor), then the wheels
  pallet_ready.py wheels    the wheels alone: straight back once, some 5 to 12 cm (then ahead and back again, farther, while they do not count), unless they have rolled since the console began

pallet_round.py runs it (start --ready). Nothing that is right already is done again. Forks that carry a pallet by
on_forks.json are not lowered: that is told, and gone on with once they are down. Exit codes as pallet_go.py's."""
import argparse
import asyncio
import os
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import drive_run as d  # noqa: E402

OWN = {k: getattr(d, k) for k in ("plan", "run", "V", "CMD_MAX", "OVERSPEED", "ACC", "BLIND_ROLL_M")}  # drive_run.py's, before insert_run.py sets a leg's

import own_cores  # noqa: E402
import pallet_go as pg  # noqa: E402
import pallet_look as pl  # noqa: E402
import pallet_put as pp  # noqa: E402
import steer_lift_run as s  # noqa: E402
from drive_run import End, say  # noqa: E402

# A count of each wheel is enough; told 0.2 the truck went 0.27 m (2026-12-24 17:45), and it may stand loaded before a wall. The way
# is by the wheels' own counts. Where they did not count it is rolled the other way and farther: what holds it, or stands in its way,
# is on one side, and it ends near where it began.
ROLLS = (("back", 0.05), ("ahead", 0.10), ("back", 0.20))
# No harder than this (duty 0.126, 4.5 A where the wheels stand against it): the bridge's stop at 6 A for 0.5 s, which a person
# lifts, came at drive_run.py's 0.27 before the roll had ended by itself. In the truck's records of 2026-12-22 and 23 no wheel
# took more than duty 0.109 and 3.4 A to break loose from a stand (946 times).
ROLL_CMD_MAX = 0.16  # m/s
BLINDS = 5  # the lift's current not told in the middle of the way down: so often gone on with
RECORD_S = 5.0  # the lift's record late: waited for so long, nothing pressed; then the rest of the way by the time alone
EXTRA_S = 1.0  # pressed longer than the way down takes: ended by the floor (the held motor's current), not by the time


def measured(c):
    return bool(((c.state.get("parts") or {}).get("mt") or {}).get("measured"))


def carrying(a):
    """The last note says the forks went into a pallet and neither put it down nor came out."""
    m = pg.noted(a)
    return bool(m.get("pose")) and not m.get("down") and not m.get("out")


class Gentle(d.Drive):
    async def tick(self, want, deg, cmd_max=ROLL_CMD_MAX):
        return await super().tick(want, deg, min(cmd_max, ROLL_CMD_MAX))


async def height(c, a, wait):
    """(m off the floor, the lens's height) by a look; None where no floor is seen or the look failed."""
    try:
        m = (await pg.ask(c, a, None, wait)).get("lens_m")
    except pg.NoLook as why:
        say(f"  {why}")
        return None
    c.put("forks", lens_m=m)
    return None if m is None else (m - pl.LENS_DOWN_M, m)


async def before(c, a):
    """Before the lease: what there is to do (``a.up``: True, False or None for no floor seen; ``a.rolled``)."""
    async def nothing():
        pass

    left = (c.state.get("goto") or {}).get("goal") or {}
    if a.what == "wheels" and left.get("handed") and s.ME in (left.get("watcher"), left.get("setter")):
        say("  앞서 가던 이동이 그대로 있음 — 이어서 지켜봅니다")  # it stands for its watch, holding the lease; its console is the same
        a.up, a.rolled = False, True
        return "done"
    while True:
        await pg.person(c, lambda: c.state["mode"] != "STOPPED", lambda: "STOP 상태 — 화면에서 정지를 풀면 바로 이어 갑니다", pg.CLEAR_S)
        await pg.free(c)
        await judge(c, a, nothing)
        if pg.holder(c) is None and c.state["mode"] != "STOPPED":
            break  # else somebody came between: judged anew once they are done


async def judge(c, a, nothing):
    a.rolled, a.up, a.high = measured(c), False, None
    if a.what == "all" and pg.noted(a).get("up"):  # before a platform (pallet_go.off_platform): the camera may take its top for the floor
        a.up = None
        say("  플랫폼 앞에서 든 포크를 바닥까지 내립니다")
    elif a.what == "all":
        got = await height(c, a, nothing)
        a.up, a.high = (None, None) if got is None else (got[0] > pl.FORKS_UP_M, got[0])
        if a.up is not False and carrying(a):
            raise End("포크에 팔레트가 실려 있는 것으로 기록돼 있음 — 화면의 포크 내림으로 바닥까지 내려놓고 포크를 뺀 뒤 이어 가세요")
        say("  포크가 바닥에 있음" if a.up is False else "  바닥이 안 보여 포크를 내려 확인합니다" if a.up is None else f"  포크가 약 {a.high * 100:.0f} cm 떠 있음")
    say(f"  바퀴 카운트 {'확인됨' if a.rolled else '아직 확인 안 됨: 뒤로 조금 굴립니다'}")


async def press_down(c, a, t, sign, high, volts):
    """One way down: True once the floor holds the motor, False when the whole time was pressed without that. The current not
    told for a while ends the press (``held``), and what is left of it is pressed once it is told again. Told only now and then, or not
    again for RECORD_S: the rest by the time, as where no floor is felt (the camera looks after it), not given up (lead 2026-12-31)."""
    left, blinds, late = t.lower_s(high, loaded=False, volts=volts) + EXTRA_S, 0, 0
    c.put("lower_empty", height_m=high, press_s=left, volts=volts)
    floor = pp.Floor(Path(a.runs_dir), t, sign, high, volts)  # one for all the presses: what comes late of one says yet that the floor was felt
    try:
        while left > 0.02:
            one, c.press, cut = round(min(pg.PRESS_S, left), 2), None, False
            try:
                with pp.held(c, floor):
                    since = time.monotonic()
                    while blinds <= BLINDS and time.monotonic() - floor.at > pp.LATE_S:
                        c.check()
                        if time.monotonic() - since > RECORD_S:
                            blinds = BLINDS + 1
                            say("  승강 전류 기록이 안 들어옴 — 남은 만큼은 시간으로 내리고 카메라로 봅니다")
                            break
                        await c.teleop(c.hold, live=True)
                        await asyncio.sleep(d.SEND_S)
                    floor.pressing = blinds <= BLINDS
                    await s.run_lift(c, None, "down", one)
            except pp.Enough:
                cut = not floor.landed
            except s.NotBegun as why:
                late += 1
                if late > 5:
                    raise s.Passing(f"포크를 내리지 못함: {why}") from None
            finally:
                floor.pressing = False
            c.put("lowered_empty", landed=floor.landed, blind=floor.blind, top_ma=floor.top_ma, rows=floor.rows, press=c.press)
            if floor.landed:
                return True
            left -= 0.0 if c.press is None else max(0.05, c.press[2])
            if cut:
                blinds += 1
                say("  승강 전류 기록이 잠깐 끊김 — 남은 만큼 이어 내립니다" if blinds <= BLINDS else
                    "  승강 전류 기록이 자꾸 끊김 — 남은 만큼은 시간으로 내리고 카메라로 봅니다")
            await c.neutral(0.5)
        floor.read()
        return floor.landed
    finally:
        floor.close()


async def lower(c, a):
    """The empty forks down until the floor holds the motor, or for as long as the whole way takes; the camera's look after it
    is what counts, and one that still sees them up is not the last word: down and looked at once more."""
    from forklift_core.plant.lift_timed import load_lift_timed
    from forklift_core.plant.real_vehicle import load_real_vehicle

    t, lift = load_lift_timed(Path(a.repo) / "config" / "real" / "lift_timed.yaml"), load_real_vehicle(Path(a.repo) / "config/real/vehicle.yaml").lift
    if t is None:
        raise End("승강 속도를 아직 안 쟀음 — 화면의 포크 내림으로 바닥까지 내린 뒤 이어 가세요")
    volts, sign = (c.state.get("battery") or {}).get("v"), 1 if lift is None else int(lift.value("duty_sign"))

    async def hold():
        await c.teleop(c.hold, live=True)

    high = t.raise_limit_m if a.high is None else a.high
    for last in (False, True):
        landed = await press_down(c, a, t, sign, high, volts)
        await c.neutral(0.5)
        got = await height(c, a, hold)
        if got is None or got[0] <= pl.FORKS_UP_M:
            break
        high = got[0]
        if last:
            raise End(f"포크가 바닥까지 안 내려감(아직 약 {high * 100:.0f} cm) — 포크 밑에 무엇이 있는지 보고 이어 가세요")
    say("포크가 바닥에 있음" if got is not None or landed else "포크를 끝까지 내렸음(바닥은 못 봄)", big=True)


async def roll(c, st, a):
    n = 0
    for last, (a.kind, a.number) in zip((False, False, True), ROLLS, strict=True):
        if a.kind == "back" and pg.free_behind(c, a) < a.number - 1e-6 and not (last and await pg.room_comes(c, a, a.number - 1e-6)):
            continue  # no room behind for it
        n += 1
        why = "굴렸는데 바퀴 카운트가 아직 확인 안 됨"
        try:
            await OWN["run"](c, st, a)
        except d.Again as exc:
            why = str(exc)
        if measured(c):
            return
        await c.neutral(1.0)
        c.put("not_counted", n=n, way=a.kind, metres=a.number, why=why)
        say(f"  바퀴가 아직 안 세어짐({why})" + ("" if last else " — 반대쪽으로 조금 더 굴려 봅니다"))
    raise End(f"앞뒤로 {n}번 굴려 봤는데 바퀴가 안 세어짐({why}) — 바퀴가 도는지와 엔코더 선을 보고 이어 가세요")


async def run(c, st, a):
    if a.up is not False:
        await lower(c, a)
    if a.what == "all":  # whatever it said was of the round before
        (a.looks / "on_forks.json").unlink(missing_ok=True)
    if not a.rolled:
        await roll(c, st, a)
    c.put("result", end="ready")


async def brief(c):
    """``d.countdown_hold`` where the round has counted already: the steering held a moment."""
    await c.teleop(c.hold, live=True)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("what", choices=("all", "wheels"))
    ap.add_argument("--counted", action="store_true", help="somebody has been counted down to already: not again")
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--repo", default=str(pl.REPO))
    ap.add_argument("--looks", type=Path, default=pl.LOOKS)
    ap.add_argument("--runs-dir", default=os.environ.get("TELEOP_RUNS", str(Path.home() / "teleop_runs")))
    ap.add_argument("--log-dir", default=str(Path.home() / "hwday_logs"))
    a = ap.parse_args()
    (a.kind, a.number), a.rearm, a.dry_run = ROLLS[0], False, False  # drive_run.py's own words for the way it rolls
    for k, v in OWN.items():
        setattr(d, k, v)
    d.run, d.before, d.Drive = run, before, Gentle
    d.arrived = lambda a: a.up is False and a.rolled
    if a.counted:
        s.countdown, d.countdown_hold = pg.warned, brief
    own_cores.keep_off()
    a.looks.mkdir(parents=True, exist_ok=True)
    Path(a.log_dir).mkdir(parents=True, exist_ok=True)
    path = Path(a.log_dir) / f"{time.strftime('%Y%m%d_%H%M%S')}_pallet_ready_{os.getpid()}.jsonl"

    async def go():
        task = asyncio.current_task()
        for sig in (d.signal.SIGINT, d.signal.SIGTERM, d.signal.SIGHUP):
            asyncio.get_running_loop().add_signal_handler(sig, task.cancel)
        with open(path, "x", encoding="utf-8", buffering=1) as log:
            return await d.main_async(a, log)

    try:
        code = asyncio.run(go())
    except asyncio.CancelledError:
        say("중단: Ctrl+C 또는 종료 신호", big=True)
        code = 130
    except Exception as exc:  # noqa: BLE001
        say(f"중단: {type(exc).__name__}: {exc}", big=True)
        code = 1
    say(f"기록 {path}")
    return code


if __name__ == "__main__":
    sys.exit(main())
