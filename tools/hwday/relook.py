#!/usr/bin/env python3
"""Hardware day: look at the bundled pallet and, when it is not read, look again and move straight by itself (plan
docs/plans/2026-12-21-recognition-start-over-refusal.md 3.2; lead 2026-12-22: the program moves while a person watches,
nobody types the moves). Straight legs only, so it works while the steering link is loose.

  relook.py             look; not read (or its openings blocked in most frames): look again without moving; then 10 cm
                        straight (back when the lens is under 0.7 m from the face or the face is unknown, else on), look;
                        then 20 cm the other way, look; then it tells the person what it saw. Two moves at most.
  relook.py --dry-run   the same with the legs only checked, never driven

A look that read the face and stops for the forks themselves (a gap under 1 cm, a thing on the blades' way, a fork wider
than the pockets) is not looked at again: moving straight does not change it, the person does. Each leg is
insert_run.py's (its caps, wheel current watch, STOP and release); forward keeps 10 cm before the nearer tip and needs a
face read. Behind the truck there is no LiDAR check here: the person watches behind it when it backs, with STOP (Esc).
Needs pallet_cam.py running and the teleop console."""
import argparse
import json
import os
import signal
import subprocess
import sys
import time
from pathlib import Path
from types import SimpleNamespace

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import insert_run as ir  # noqa: E402
import pallet_look as pl  # noqa: E402

AGAIN = {"not_read", "opening_blocked"}  # a look these stop is looked at again; anything else goes to the person
LOOK_N = 15                              # frames of each look here (plan 3.2; pallet_cam.py's own is 8)
ANSWER_S = 60.0
NEAR_LENS_M = 0.70                       # m, lens to face: nearer than this the first move is back
STEP_M, SWING_M = 0.10, 0.20             # the first move and the second, the other way
MOVES = 2


def say(text, big=False):
    print(("=" * 8 + " " if big else "") + text, flush=True)


class Truck:
    """The camera's look (asked as pallet_cam.py --ask does, under this program's own id) and one straight leg in
    insert_run.py's own process, driven only on that look: what a person would type, typed by the program."""

    def __init__(self, a):
        self.a, self.look_id = a, None

    def look(self) -> dict | None:
        """A look of LOOK_N frames; None: the camera did not answer this request."""
        out, me = self.a.looks, f"relook-{os.getpid()}-{time.time()}"
        beat = out / "live.jpg"
        if not beat.exists() or time.time() - beat.stat().st_mtime > 3.0:
            return None
        was = pl.wheel_counts()  # standing, as pallet_cam.py --ask asks (Codex stage 5 r2 P2-2)
        time.sleep(0.5)
        if was is None or pl.wheel_counts() != was:
            return None
        tmp = out / "ask.json.tmp"
        tmp.write_text(json.dumps({"id": me, "teach": None, "n": LOOK_N}))
        os.replace(tmp, out / "ask.json")
        end = time.monotonic() + ANSWER_S
        while time.monotonic() < end:
            time.sleep(0.2)
            try:
                if json.loads((out / "answer.json").read_text()).get("id") != me:
                    continue
                g = json.loads((out / "latest.json").read_text())
            except (OSError, ValueError):
                continue
            if g.get("id") != me or g.get("counts") != was or pl.wheel_counts() != was:
                # its look not on disk (a failed judgement), or the wheels turned before or while its frames came
                # (Codex stage 5 r3 P2)
                return None
            self.look_id = me
            return g
        return None

    def check(self, kind, metres) -> str | None:
        """insert_run.py's own plan of the leg on this program's last look: None, or why it will not go."""
        lp = self.a.setup
        args = SimpleNamespace(kind=kind, number=metres, looks=self.a.looks, seen=None, insert=lp["insert_m"],
                               deepest=lp["deepest_m"], look_id=self.look_id)
        try:
            ir.plan(args)
        except ir.End as exc:
            return str(exc)
        return None

    def leg(self, kind, metres) -> int:
        if self.a.dry_run:
            say(f"dry-run: insert_run.py {kind} {metres:.2f} 은 몰지 않음")
            return 0
        child = subprocess.Popen([sys.executable, str(HERE / "insert_run.py"), kind, f"{metres:.2f}", "--repo",
                                  str(self.a.repo), "--looks", str(self.a.looks), "--look-id", str(self.look_id)])
        try:
            return child.wait()
        except KeyboardInterrupt:
            # Ctrl+C or a stop signal on this program: the leg gets it too and is waited for, so that its slowing
            # down and its release finish (Codex stage 5 r1 P2-3)
            child.send_signal(signal.SIGINT)
            child.wait()
            raise


def first_way(g) -> str:
    """Back when the lens is near the face or the face unknown, or when on would not get FORWARD's least before the
    nearer tip's 10 cm (insert_run's own limit, here so that only a distance turns it back: Codex stage 5 r1 P1-2)."""
    lens, near = g.get("lens_to_face_m"), g.get("near_tip_to_face_m")
    if lens is None or lens < NEAR_LENS_M or near is None:
        return "out"
    return "forward" if near - ir.FACE_KEEP - ir.OVERRUN >= ir.FORWARD[0] else "out"


def relook(truck, log=lambda **kw: None) -> dict:
    """The 3.2 order. {"end": "ready" | "person" | "no_look" | "leg_stopped", "moves": [...], "looks": n, "why"}."""
    moves, looks = [], 0

    def seen():
        nonlocal looks
        g = truck.look()
        looks += 1
        if g is None:
            return None
        say("\n".join(pl.lines(g)))
        log(t="look", n=looks, ok=g["ok"], stops=g.get("stops", []), reads=g.get("reads"),
            lens_to_face_m=g.get("lens_to_face_m"), near_tip_to_face_m=g.get("near_tip_to_face_m"))
        return g

    def end(kind, why, g=None):
        out = {"end": kind, "moves": moves, "looks": looks, "why": why}
        log(t="end", **out)
        return out

    g = seen()
    for step in range(1 + 1 + MOVES):  # the first look's verdict, one look again, then the moves
        if g is None:
            return end("no_look", "보기를 못 얻음 — pallet_cam.py 가 떠 있는지, 콘솔이 바퀴 카운트를 기록하는지, 차가 서 있는지 보세요")
        if g["ok"]:
            return end("ready", "들어가도 됩니다")
        stops = set(g.get("stops") or [])
        if not stops or not stops <= AGAIN:  # none named (an older camera process): never read as "not read"
            return end("person", "움직여 다시 봐도 바뀌지 않는 이유: " + " / ".join(g["say"]))
        if step == 0:
            say("못 읽음 — 움직이지 않고 한 번 더 봅니다", big=True)
            g = seen()
            continue
        if len(moves) >= MOVES:
            break
        if not moves:
            kind, metres = first_way(g), STEP_M
        else:
            kind, metres = ("forward" if moves[0]["kind"] == "out" else "out"), SWING_M
        why = truck.check(kind, metres)
        if why is not None:
            return end("person", f"{'앞으로' if kind == 'forward' else '뒤로'} {metres * 100:.0f} cm 못 감: {why}")
        say(f"{'앞으로' if kind == 'forward' else '뒤로'} {metres * 100:.0f} cm 곧게 움직여 다시 봅니다"
            + (" — 차 뒤를 봐 주세요" if kind == "out" else ""), big=True)
        rc = truck.leg(kind, metres)
        moves.append({"kind": kind, "m": metres, "rc": rc})
        log(t="leg", kind=kind, m=metres, rc=rc)
        if rc != 0:
            return end("leg_stopped", f"insert_run.py {kind} 가 멈춤(종료 코드 {rc}) — 눈으로 보고 다시 시작")
        g = seen()
    return end("person", f"{len(moves)} 번 움직여도 못 읽음 — 그림 {truck.a.looks / 'latest.png'} 을 보고 사람이 정하세요")


def stopped(*_):
    raise KeyboardInterrupt


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--repo", type=Path, default=pl.REPO)
    ap.add_argument("--looks", type=Path, default=pl.LOOKS)
    ap.add_argument("--log-dir", type=Path, default=Path.home() / "hwday_logs")
    a = ap.parse_args()
    a.setup = pl.setup(a.repo)
    a.log_dir.mkdir(parents=True, exist_ok=True)
    signal.signal(signal.SIGTERM, stopped)
    path = a.log_dir / f"{time.strftime('%Y%m%d_%H%M%S')}_relook.jsonl"
    with open(path, "x", encoding="utf-8", buffering=1) as f:
        try:
            out = relook(Truck(a), log=lambda **kw: f.write(json.dumps({"at": time.time(), **kw}, ensure_ascii=False)
                                                             + "\n"))
        except KeyboardInterrupt:
            say("중단: Ctrl+C 또는 종료 신호", big=True)
            return 130
    say(out["why"], big=True)
    say(f"기록 {path}")
    return 0 if out["end"] == "ready" else 1


if __name__ == "__main__":
    sys.exit(main())
