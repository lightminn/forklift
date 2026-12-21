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
NEAR_LENS_M = 0.70                       # m, lens to face: nearer than this the first move is back
STEP_M, SWING_M = 0.10, 0.20             # the first move and the second, the other way
MOVES = 2


def say(text, big=False):
    print(("=" * 8 + " " if big else "") + text, flush=True)


class Truck:
    """The camera's look and one straight leg, each its own process: what a person would type, typed by the program."""

    def __init__(self, a):
        self.a = a

    def look(self) -> dict | None:
        """pallet_cam.py --ask, then the look it wrote (None: no fresh look came)."""
        t0 = time.time()
        subprocess.run([sys.executable, str(HERE / "pallet_cam.py"), "--ask", "--repo", str(self.a.repo),
                        "--out", str(self.a.looks)], check=False)
        try:
            g = json.loads((self.a.looks / "latest.json").read_text())
        except (OSError, ValueError):
            return None
        return g if float(g.get("at", 0.0)) >= t0 else None

    def check(self, kind, metres) -> str | None:
        """insert_run.py's own plan of the leg on the last look: None, or why it will not go."""
        lp = self.a.setup
        args = SimpleNamespace(kind=kind, number=metres, looks=self.a.looks, seen=None, insert=lp["insert_m"],
                               deepest=lp["deepest_m"])
        try:
            ir.plan(args)
        except ir.End as exc:
            return str(exc)
        return None

    def leg(self, kind, metres) -> int:
        if self.a.dry_run:
            say(f"dry-run: insert_run.py {kind} {metres:.2f} 은 몰지 않음")
            return 0
        return subprocess.run([sys.executable, str(HERE / "insert_run.py"), kind, f"{metres:.2f}", "--repo",
                               str(self.a.repo), "--looks", str(self.a.looks)], check=False).returncode


def first_way(g) -> str:
    lens = g.get("lens_to_face_m")
    return "out" if lens is None or lens < NEAR_LENS_M else "forward"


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
            return end("no_look", "카메라 보기가 오지 않음 — pallet_cam.py 가 떠 있는지 보세요")
        if g["ok"]:
            return end("ready", "들어가도 됩니다")
        stops = set(g.get("stops") or ["not_read"])
        if not stops <= AGAIN:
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
        if why is not None and not moves and kind == "forward":
            say(f"앞으로 못 감({why}) — 대신 뒤로")
            kind, why = "out", truck.check("out", metres)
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


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--repo", type=Path, default=pl.REPO)
    ap.add_argument("--looks", type=Path, default=pl.LOOKS)
    ap.add_argument("--log-dir", type=Path, default=Path.home() / "hwday_logs")
    a = ap.parse_args()
    a.setup = pl.setup(a.repo)
    a.log_dir.mkdir(parents=True, exist_ok=True)
    path = a.log_dir / f"{time.strftime('%Y%m%d_%H%M%S')}_relook.jsonl"
    with open(path, "x", encoding="utf-8", buffering=1) as f:
        out = relook(Truck(a), log=lambda **kw: f.write(json.dumps({"at": time.time(), **kw}, ensure_ascii=False) + "\n"))
    say(out["why"], big=True)
    say(f"기록 {path}")
    return 0 if out["end"] == "ready" else 1


if __name__ == "__main__":
    sys.exit(main())
