#!/usr/bin/env python3
"""Hardware day: the straight legs before and into the bundled pallet on drive_run.py's client (its limits, watch, STOP,
release). Moved in from the 2026-12-21 truck day (plan docs/plans/2026-12-21-recognition-start-over-refusal.md 4.1).
A manual tool for supervised hardware days: it does not stand in for the autonomous insert. One call drives one leg;
the distance comes from the last pallet_cam.py --ask, taken after the truck last moved.

  insert_run.py near         to 13 cm before the pallet's face (nearer, the camera loses the floor before it)
  insert_run.py deep         the forks in behind the face, the deck's depth less 2 cm (from the look at about 13 cm)
  insert_run.py forward [M]  straight on 0.10 m unless told (0.05-0.20), never past 10 cm before the face: to look
                             again from nearer (plan 3.2); needs a look that read the face, as pallet_look's
  insert_run.py out [M]      straight back, 0.45 m unless told (0.1-0.6)

It stops for the wheels not counting, a wheel current that stays high, the steering leaving 0 and the distance caps.
A light pallet pushed along shows in none of these: somebody watches the fork tips, with STOP (Esc)."""
import argparse
import asyncio
import json
import math
import os
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import drive_run as d  # noqa: E402
import pallet_look as pl  # noqa: E402
from drive_run import End, say  # noqa: E402

d.V, d.CMD_MAX, d.OVERSPEED = 0.10, 0.22, 0.25
d.ACC = 0.30  # the drive over the map's. The wheels break loose at 0.09 m/s asked for: 0.6 s at drive_run.py's 0.10, with no less current (139 starts, 2026-12-29)
d.BLIND_ROLL_M = 0.05
SHORT = 0.13                    # m: near ends this far before the face (nearer, the camera loses the floor)
COAST = 0.028                   # m asked of roll() on top: it brakes 7 cm early, the truck stood 3.5-5.5 cm on (7 legs 12-21)
FORWARD = (0.05, 0.20)          # m, forward's range
FACE_KEEP = 0.10                # m: forward never brings the tips nearer the face than this
FORWARD_CAP = 0.02              # m past forward's goal its mean travel ends the leg
OVERRUN = FORWARD_CAP + 0.015   # m forward keeps for its stop: the cap and the brake past it (1.3 cm on a mock wheel that
                                # follows the command, Codex stage 4 r1 P1-1)
STEER_OK, STEER_TRIES = 1.0, 4  # deg off 0 the leg starts with; standing moves to get there
STEER_ROLL = 2.5                # deg off 0 on the way
AMPS, AMPS_S = 4.0, 0.15        # a wheel's current over this for so long: against something (today's runs: median 1, 3.7 at most)
LOOK_OLD_S = 240.0
STOOD = 0.004                  # m a wheel may have turned since the look
BLIND_START = 0.15             # m commanded without a count (today's runs broke loose within 0.10)
ROLL_OUT_M = 0.02              # past the cap while it stops, nothing driven any more (pallet_go.py's: 4 mm did, 2026-12-22)
LATE_S = 1.0                   # the currents' newest row may be this old


class Drive(d.Drive):
    """The push that broke the wheels loose is let go at their first counts; the steering and the currents are watched."""
    loose, amps = False, None
    steer_at = 0.0  # deg: the angle the leg goes at, STEER_ROLL off it ends the leg; None: a leg that steers

    def again(self):
        super().again()
        self.loose = False

    async def tick(self, want, deg, cmd_max=None):
        c = self.c
        if self.t0 is not None and not self.loose and min(abs(x - o) for x, o in zip(c.travel(), self.stood, strict=True)) > 0.003:
            self.loose, self.trim = True, min(self.trim, 0.0)
        if self.way and self.steer_at is not None and abs(math.degrees(c.q()) - self.steer_at) > STEER_ROLL:
            raise d.Off(f"조향이 {math.degrees(c.q()):+.1f}° 로 {self.steer_at:+.1f}° 에서 벗어남")
        if self.amps is not None:
            self.amps.check()
        return await super().tick(want, deg, d.CMD_MAX if cmd_max is None else cmd_max)


class Amps:
    """The wheels' currents out of the console's own record as it grows (they are not in the state it sends)."""

    def __init__(self, runs):
        found = sorted(runs.glob("*/teleop.jsonl"), key=lambda p: -p.stat().st_mtime)
        self.f = open(found[0], "rb") if found else None
        if self.f:
            self.f.seek(0, os.SEEK_END)
        self.rest, self.high, self.top, self.rows, self.at = b"", [None, None], 0.0, 0, time.monotonic()

    def check(self):
        *whole, self.rest = (self.rest + (self.f.read() if self.f else b"")).split(b"\n")
        for raw in whole:
            if b'"t": "state"' not in raw:
                continue
            try:
                m = json.loads(raw)
            except ValueError:
                continue
            self.rows, self.at = self.rows + 1, m["host_ns"] / 1e9  # the board state's own time, on this machine's clock
            for w in (0, 1):
                a, at = abs(m["current_ma"][w]) / 1e3, m["host_ns"] / 1e9
                self.top = max(self.top, a)
                self.high[w] = (self.high[w] or at) if a > AMPS else None
                if self.high[w] is not None and at - self.high[w] >= AMPS_S:
                    raise End(f"바퀴 전류 {a:.1f} A 가 {AMPS_S} s 넘게 이어짐 — 무언가에 닿은 것 같습니다")
        if time.monotonic() - self.at > LATE_S:
            raise End("바퀴 전류 기록이 안 들어옴(콘솔 기록이 꺼졌는지, --runs-dir 이 맞는지)")


def fresh(a):
    """The last look, if the truck has not moved since and it came from the camera (and, given ``look_id``, it is the
    look asked for: relook.py's, Codex stage 5 r1 P2-4): every leg's, out's included."""
    try:
        g = json.loads((a.looks / "latest.json").read_text())
    except (OSError, ValueError):
        raise End("본 기록이 없음 — pallet_cam.py --ask 를 먼저") from None
    last = a.looks / "moved.json"
    if last.exists() and json.loads(last.read_text())["at"] >= g["from"]:
        raise End("본 뒤에 차가 움직였음 — 다시 보세요")
    if time.time() - g["at"] > LOOK_OLD_S:
        say(f"  주의: 본 지 {time.time() - g['at']:.0f} s 지남 — 그 뒤 팔레트를 옮겼으면 다시 보세요")
    if not g.get("live"):
        raise End("저장된 캡처로 본 것임 — 카메라로 다시 보세요")
    if getattr(a, "look_id", None) is not None and g.get("id") != a.look_id:
        raise End("요청한 보기가 아닌 보기가 마지막에 있음 — 다시 보세요")
    return g


def looked(a):
    """The last look, if it may still be driven on."""
    g = fresh(a)
    if a.kind == "forward":
        if "face" not in g:
            raise End("앞면을 못 읽음 — 앞면을 모르면 앞으로 가지 않습니다(뒤로: out 0.1)")
        if (g.get("way") or {}).get("why") is not None:
            raise End("포크가 지나갈 자리에 물건이 보임 — 치우고 다시 보세요")  # forward drives that way too
        if g.get("counts") is None:
            raise End("본 때의 바퀴 카운트를 몰라 앞으로 가지 않습니다 — 콘솔을 켠 채 다시 보세요")
        return g  # a look that read the face but refused the insert (a narrow gap, a doubt) is why forward is asked
    if not g["ok"]:
        raise End("조건 밖: " + " / ".join(g["say"]))
    return g


def plan(a):
    if a.kind == "out":
        if getattr(a, "look_id", None) is not None:
            a.seen = a.seen or fresh(a)  # relook.py's back move: on the look it asked for, the truck unmoved since
        return f"곧게 후진 {a.number:.2f} m", a.number
    g = a.seen = a.seen or looked(a)  # one look for the whole leg
    tip = g["tip_to_face_m"]
    if a.kind == "forward":
        if "near_tip_to_face_m" not in g:
            raise End("이 보기에는 가까운 날 끝 거리가 없음(옛 기록) — 다시 보세요")  # Codex r2 P1-1
        far = min(a.number, g["near_tip_to_face_m"] - FACE_KEEP - OVERRUN)
        if far < FORWARD[0]:
            raise End(f"앞면까지 {tip * 100:.0f} cm — 앞면 {FACE_KEEP * 100:.0f} cm 앞을 넘게 되어 앞으로 가지 않습니다")
        return f"다시 보려고 곧게 전진 {far:.2f} m (앞면까지 {tip * 100:.0f} cm)", far
    if a.kind == "near" and tip < SHORT + 0.05:
        raise End(f"앞면까지 {tip * 100:.0f} cm — 이미 가까움, deep 으로")
    if a.kind == "deep" and tip > SHORT + 0.05:
        raise End(f"앞면까지 {tip * 100:.0f} cm — near 를 먼저")
    far = tip - SHORT if a.kind == "near" else tip + a.insert
    return f"{'앞면 13 cm 전까지' if a.kind == 'near' else '포켓 안으로'} 전진 {far:.2f} m (좌우 {g['across_m'] * 100:+.1f} cm, 각 {g['yaw_deg']:+.1f}°)", far


async def standing_zero(c, st):
    """The steering to 0 with the wheels standing: it stops short of its command, so that goes past by what is missing."""
    cmd = 0.0
    for _ in range(STEER_TRIES):
        await st.go(cmd, 1.5, f"선 채로 조향 명령 {cmd:+.1f}°", hold_s=0.6)
        q = math.degrees(c.q())
        if abs(q) <= STEER_OK:
            return cmd
        cmd = max(-d.BIAS_MAX_DEG, min(d.BIAS_MAX_DEG, cmd - q))
    raise End(f"선 채로 조향이 {q:+.1f}° 에서 더 안 감 — 팔레트를 치우고 drive_run.py zero 1")


async def run(c, st, a):
    name, far = plan(a)
    if a.seen is not None:  # every leg on a look, relook.py's out too
        seen = a.seen["counts"]
        if seen is None and getattr(a, "look_id", None) is not None:
            raise End("본 때의 바퀴 카운트를 몰라 움직이지 않습니다 — 콘솔을 켠 채 다시 보세요")  # Codex stage 5 r2 P2-1
        if seen is None:
            say("  본 때의 바퀴 카운트를 몰라, 그 뒤 차가 움직였는지 확인하지 못합니다")
        elif max(abs(n - o) * k for n, o, k in zip(c.counts(), seen, c.m_per_count, strict=True)) > STOOD:
            raise End("본 뒤에 바퀴가 돌았음 — 다시 보세요")
    way = -1 if a.kind == "out" else 1
    over = {"deep": a.deepest - a.insert, "forward": FORWARD_CAP}.get(a.kind, 0.05)
    r = Drive(c, st, name, mean_cap=far + over, side_cap=far + 0.08,
              time_cap=far / d.V * 1.5 + 15.0)
    r.roll_out = ROLL_OUT_M
    c.put("run", name=name, far=far, mean_cap=r.mean_cap, time_cap=r.time_cap)
    say(f"{name}, {d.V} m/s")
    stood = (a.seen or {}).get("counts") or c.counts()  # since the look, when it knows
    cmd = await standing_zero(c, st)
    r.amps = Amps(Path(a.runs_dir))
    d.BLIND_START_M = BLIND_START
    await d.countdown_hold(c)
    if max(abs(n - o) * k for n, o, k in zip(c.counts(), stood, c.m_per_count, strict=True)) > STOOD:
        raise End("조향을 맞추는 동안 바퀴가 돌았음 — 다시 보세요")
    r.begin()
    r.amps.check()
    try:
        (a.looks / "moved.json").write_text(json.dumps({"at": time.time(), "kind": a.kind}))
        (a.looks / "on_forks.json").unlink(missing_ok=True)  # pallet_go.on_forks: no longer how it stands
        await r.roll(0.0, cmd, way, metres=far + COAST)
    finally:
        gone = sum(c.travel()) / 2.0
        c.put("leg", leg=a.kind, asked_m=far, gone_m=gone, amps_top=r.amps.top, amps_rows=r.amps.rows, q_rad=c.angle())
        (a.looks / "moved.json").write_text(json.dumps({"at": time.time(), "kind": a.kind, "gone_m": gone}))
        say(f"간 거리 {gone * 100:+.1f} cm (목표 {far * 100:.1f}) · 전류 최대 "
            f"{f'{r.amps.top:.1f} A' if r.amps.rows else '기록 못 읽음'}", big=True)
    await c.neutral(1.0)
    if way * gone < far - 0.04:
        raise End(f"목표보다 {(far - way * gone) * 100:.0f} cm 덜 갔음 — 눈으로 보고 다시 보기부터")


d.plan, d.run = plan, run


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("kind", choices=("near", "deep", "forward", "out"))
    ap.add_argument("number", type=float, nargs="?")
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--rearm", action="store_true")
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--repo", default=str(pl.REPO))
    ap.add_argument("--looks", type=Path, default=pl.LOOKS)
    ap.add_argument("--runs-dir", default=os.environ.get("TELEOP_RUNS", str(Path.home() / "teleop_runs")))
    ap.add_argument("--log-dir", default=str(Path.home() / "hwday_logs"))
    ap.add_argument("--look-id", help="relook.py: drive only on this look")
    a = ap.parse_args()
    if a.kind == "out":
        a.number = 0.45 if a.number is None else a.number
        if not 0.1 <= a.number <= 0.6:
            ap.error("out takes 0.1 to 0.6 m")
    elif a.kind == "forward":
        a.number = 0.10 if a.number is None else a.number
        if not FORWARD[0] <= a.number <= FORWARD[1]:
            ap.error(f"forward takes {FORWARD[0]} to {FORWARD[1]} m")
    elif a.number is not None:
        ap.error(f"{a.kind} takes no distance: it comes from the look")
    lp = pl.setup(Path(a.repo))  # the spec's: the insert and the deepest the deck allows
    a.insert, a.deepest = lp["insert_m"], lp["deepest_m"]
    a.seen = None
    try:
        say(plan(a)[0])
    except End as exc:
        say(f"중단: {exc}", big=True)
        return 1
    a.looks.mkdir(parents=True, exist_ok=True)
    Path(a.log_dir).mkdir(parents=True, exist_ok=True)
    path = Path(a.log_dir) / f"{time.strftime('%Y%m%d_%H%M%S')}_insert_{a.kind}_{os.getpid()}.jsonl"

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
