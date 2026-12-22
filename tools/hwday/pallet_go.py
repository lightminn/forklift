#!/usr/bin/env python3
"""Hardware day: from about 1.5 m before the bundled pallet to the forks in it on the camera alone (plan
docs/plans/2026-12-22-pallet-align-insert.md PR 2), on drive_run.py's client (its limits, watch, STOP, release) and
insert_run.py's wheel-current watch. What to do next and every gate are ``survey/pallet_align.py``'s, which the sim runs too.

  pallet_go.py align                   look, align, go in to 28 cm behind the face
  pallet_go.py align --until stand     end where the way in would start; near: 13 cm before the face, that look passed
  pallet_go.py align --dry-run         the console's state only

pallet_cam.py must be running (it answers the looks), the console with --camera off, the forks down on the floor. The floor
to 4.2 m before the face and 1.5 m each side of it is driven on, backwards too, and nothing low there is seen: somebody
watches with STOP (Esc). Every look and leg is told and kept in the log. Exit 0: it ended where --until says."""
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
import insert_run as ir  # noqa: E402 -- sets the leg's speeds on drive_run
import pallet_look as pl  # noqa: E402
import steer_lift_run as s  # noqa: E402
from drive_run import SEND_S, End, say  # noqa: E402

Q_MAX_DEG = 30.0  # the motor's most, as goto_drive.py's
K_MOST = 0.5  # 1/m, the plan's curvature at most
EARLY_IN_M = 0.01  # the way in stops this much before its depth: the truck rolled on 3.5-5.5 cm from 0.10 m/s, 5 are reckoned
SURE_LENS_M = 0.70  # a sure read farther off than this is not gone in on
ASK_S = 45.0  # a look's answer (pallet_cam.py --ask's)
FLOOR = (4.2, 1.5)  # m before the face and to each side of its centre line that may be driven on
LEG_S = 120.0


class Leg(ir.Drive):
    """One leg on the align's own pose: the watch runs at every command, the stop's included; the way rolled, forward and
    back added up, is held to the cap; the wheels' difference is judged by the loose link's estimate."""

    def __init__(self, go, name, far, *, over=0.05, steer_at=0.0, side=0.08):
        super().__init__(go.c, go.st, name, mean_cap=far + over, side_cap=far + side, time_cap=LEG_S)
        self.go, self.steer_at, self.amps, self.apart = go, steer_at, go.amps, 0.20
        self.watch, self.closing, self.was, self.went = None, False, None, 0.0

    def begin(self):
        super().begin()
        self.was, self.went = self.c.travel(), 0.0

    def see(self, q):
        self.go.see(q)
        if self.was is None:
            return
        now = self.c.travel()
        self.went += sum(abs(a - b) for a, b in zip(now, self.was, strict=True)) / 2.0
        self.was = now
        if self.went > self.mean_cap:
            raise End(f"거리 상한: 앞뒤로 모두 {self.went:.2f} m (상한 {self.mean_cap:.2f})")
        if self.watch is not None:
            self.closing = self.watch.step(self.go.pose, abs(sum(now)) / 2.0) or self.closing

    async def tick(self, want, deg, cmd_max=None):
        self.c.check()
        self.see(self.c.q())  # before the command: nothing more is driven on what the watch refuses
        return await super().tick(0.0 if self.closing else want, deg, cmd_max)

    def bend(self):
        return self.go.steer.curvature()


class Go:
    def __init__(self, c, st, a):
        sys.path.insert(0, str(Path(a.repo) / "src"))
        from forklift_core.planning.geometry import Bounds, Footprint
        from forklift_core.plant import steer_link as sl
        from forklift_core.survey import pallet_align as pa

        self.c, self.st, self.a, self.pa, self.sl, look = c, st, a, pa, sl, a.setup
        self.rear_x = -look["rear_x"]
        self.shape = pa.Shape(axle_tip=look["axle_to_tip"], axle_lens=look["lens_x"] + look["rear_x"], depth=float(look["spec"].deck_depth_m),
                              width=float(look["spec"].deck_width_m), insert=look["insert_m"], side_room=float(look["fit"].m_eff_m),
                              blades_at=tuple(b[0] for b in look["blades"]))
        self.link = sl.load()
        self.steer = sl.ClientSteer(self.link, wheelbase_m=a.wheelbase_m, q_max_rad=math.radians(Q_MAX_DEG))
        self.k = min(K_MOST, sl.reach_curvature(self.link, math.radians(Q_MAX_DEG), a.wheelbase_m))
        self.bounds = Bounds(-FLOOR[0], self.shape.depth + 0.5, -FLOOR[1], FLOOR[1])
        self.footprint = Footprint(1.29, 0.17, 0.36)
        self.loop = pa.Loop(self.shape)
        self.pose, self.sure = (-(1.5 + self.shape.axle_lens), 0.0, 0.0), False  # until a look: where it is to stand
        self.last, self.watch = c.counts(), pa.WayIn(self.shape)
        self.looked_at = c.counts()  # where the last look was taken
        self.amps = ir.Amps(Path(a.runs_dir))
        self.hold_cmd = None  # deg: the command the steering stands on

    # ---------------------------------------------------------------- what is measured
    def see(self, q):
        now = self.c.counts()
        dl, dr = (((n - o + 2**31) % 2**32 - 2**31) * k for n, o, k in zip(now, self.last, self.c.m_per_count, strict=True))
        if dl or dr:
            self.pose, self.last = self.pa.carried(self.pose, dl, dr, self.c.track), now
        self.steer.observe(q)

    async def look(self):
        """(read, sure) with the pose set from the camera, the truck standing and its steering held meanwhile."""
        c, a, me, before = self.c, self.a, f"{os.getpid()}-{time.time()}", self.c.counts()
        beat = a.looks / "live.jpg"
        if not beat.exists() or time.time() - beat.stat().st_mtime > 5.0:
            raise End("카메라 프로세스가 안 떠 있음 — pallet_cam.py 를 먼저 켜세요")
        tmp = a.looks / "ask.json.tmp"
        tmp.write_text(json.dumps({"id": me, "teach": None, "far": True}))
        os.replace(tmp, a.looks / "ask.json")
        end, said = time.monotonic() + ASK_S, None
        while said is None:
            if time.monotonic() > end:
                raise End(f"보기의 답이 {ASK_S:.0f} s 안에 없음")
            c.check()
            self.see(c.q())
            await c.teleop(c.hold, live=True)
            await asyncio.sleep(SEND_S)
            try:
                said = json.loads((a.looks / "answer.json").read_text())
            except (OSError, ValueError):
                continue
            said = said if said.get("id") == me else None
        g = {}
        try:
            g = json.loads((a.looks / "latest.json").read_text())
        except (OSError, ValueError):
            pass
        if g.get("id") != me:  # not a pallet unread: the reading itself failed, nothing is moved for it
            raise End("보기가 실패함: " + " / ".join(said.get("lines") or ["결과 파일이 이 보기의 것이 아님"]))
        self.looked_at = before
        if self.moved():
            raise End("보는 동안 바퀴가 돌았음")
        face = g.get("face")
        lens = None if face is None else self.shape.lens(self.pa.from_face(face, self.rear_x))
        self.sure = lens is not None and lens <= SURE_LENS_M
        face = face or (g.get("rough") or {}).get("face")
        if face is not None:
            self.pose = self.pa.from_face(face, self.rear_x)
        self.seen = g
        c.put("look", read=face is not None, sure=self.sure, pose=self.pose, stops=g.get("stops"), say=g.get("say"), spread=g.get("spread_m_m_deg"))
        return face is not None

    def moved(self):
        c = self.c
        return max(abs(n - o) * k for n, o, k in zip(c.counts(), self.looked_at, c.m_per_count, strict=True)) > ir.STOOD

    # ---------------------------------------------------------------- the legs
    async def roll(self, leg, cmd, way, arrived, watch=None):
        """Straight on with the command left as it is until ``arrived(pose, the stop's own way)``; the way it ended."""
        c, how = self.c, "arrived"
        leg.begin()
        leg.way, leg.watch = way, watch
        # what it still rolls: since the state the pose is from (0.1 s apart), then the stop's own way
        while True:
            leg.see(c.q())  # the pose of the very state whose age is reckoned with
            if arrived(self.pose, abs(c.speed()) * (time.monotonic() - c.made_at()) + c.speed() ** 2 / (2 * d.ACC)):
                break
            await leg.tick(d.V, cmd)
            if leg.closing:
                how = "closing"
                break
        await leg.halt(cmd, 0.8)
        if leg.closing and way < 0 or watch is not None and way > 0 and watch.closed():
            how = "closing"  # on the stop's own way
        c.put("rolled", name=leg.name, how=how, pose=self.pose, gone_m=sum(c.travel()) / 2.0, q_rad=c.q(), amps_top=self.amps.top,
              least_mm=None if self.watch.least is None else self.watch.least * 1000)
        return how

    async def straight(self):
        """The motor to the table's straight angle, from the left with the play pushed out; None: it never was."""
        pa, at = self.pa, math.degrees(self.sl.inverse(self.link.down, 0.0))
        past, leg = pa.PAST_DEG, Leg(self, "조향", 0.0)
        for _ in range(pa.PAST_TRIES):
            _, left = await leg.aimed(at + past)
            cmd, q = await leg.aimed(at)
            down = abs(self.steer.wheel - self.link.branch(1, math.radians(q))) < math.radians(0.1)
            self.c.put("straight", at_deg=at, left_deg=left, cmd_deg=cmd, held_deg=q, down=down)
            if down and left - q >= pa.CAME_BACK_DEG and abs(q - at) <= ir.STEER_ROLL:
                return cmd
            past += pa.PAST_MORE_DEG
        return None

    async def go_in(self, goal):
        cmd = await self.straight()
        if cmd is None:
            return "play"
        if self.moved() or not self.loop.still_go(self.pose, goal):
            return "moved"
        far = max(0.0, self.shape.tip(self.pose) - goal)
        over = self.a.setup["deepest_m"] - self.shape.insert if goal < 0.0 else 0.05
        leg, x1 = Leg(self, "포켓 안으로" if goal < 0.0 else "앞면 앞까지", far, over=over, steer_at=cmd), -(goal + self.shape.axle_tip)
        self.watch, self.hold_cmd = self.pa.WayIn(self.shape), cmd
        return await self.roll(leg, cmd, 1, lambda p, on: p[0] + on >= x1 - (EARLY_IN_M if goal < 0.0 else 0.0), self.watch)

    async def back_out(self):
        x1 = -(self.pa.STAND_TIP_M + self.shape.axle_tip)
        leg = Leg(self, "물러나기", max(0.0, self.pose[0] - x1), steer_at=self.hold_cmd)
        return await self.roll(leg, self.hold_cmd, -1, lambda p, on: p[0] - on <= x1, self.pa.WayOut(self.shape, self.watch.least)) == "arrived"

    async def shift(self, m):
        x0, leg = self.pose[0], None
        if m < 0.0 and x0 + m < self.bounds.x_min_m + 0.25:
            raise End("뒤에 물러날 자리가 없음")
        leg = Leg(self, f"다시 보려고 {m:+.2f} m", abs(m))
        cmd, q = await leg.aimed(0.0)
        leg.steer_at = q
        await self.roll(leg, cmd, 1 if m > 0.0 else -1, lambda p, on: abs(p[0] - x0) + on >= abs(m))

    async def follow(self, plan):
        from forklift_core.plant.steer_push import SteerPush

        c, pa = self.c, self.pa
        poses, dirs, ks = plan
        far = sum(math.dist(p[:2], q[:2]) for p, q in zip(poses[:-1], poses[1:], strict=True))
        leg = Leg(self, f"맞추러 가기 {far:.1f} m", far, over=0.20, steer_at=None, side=0.35 + 0.15 * far)
        leg.time_cap = far / d.V * 2.0 + 60.0
        go, push = pa.Follow(poses, dirs, ks, self.k, self.steer.motor_for, accel=d.ACC), SteerPush()
        self.see(c.q())
        await leg.aimed(math.degrees(self.steer.motor_for(go.first)), tol=1.0, wait_s=14.0)
        leg.begin()
        leg.way, last = int(dirs[0]), time.monotonic()
        while True:
            now, q, v = time.monotonic(), c.q(), c.speed()
            how, want, motor = go.step(self.pose, v, q, push.as_is, min(0.2, max(1e-3, now - last)))
            last = now
            if how is not None:
                break
            way = leg.way if want == 0.0 else 1 if want > 0.0 else -1
            if way != leg.way:
                if leg.v > 1e-6 or abs(v) > pa.STILL_MPS:
                    want = 0.0
                else:
                    leg.way, leg.loose = way, False
                    leg.again()
            cmd = math.degrees(push.step(now, motor, q, want != 0.0 or abs(v) > 0.02))
            await leg.tick(abs(want), max(-Q_MAX_DEG, min(Q_MAX_DEG, cmd)))
        await leg.halt(math.degrees(q), 0.5)
        c.put("followed", how=how, pose=self.pose, q_rad=c.q(), push_top_deg=math.degrees(push.top))
        return how

    async def align(self):
        p, sure = self.pose, self.sure
        run = asyncio.create_task(asyncio.to_thread(self.pa.plan_to_stand, p, sure, self.bounds, self.footprint, self.k, self.shape))
        while not run.done():  # up to 20 s a try: the steering stays held
            self.c.check()
            self.see(self.c.q())
            await self.c.teleop(self.c.hold, live=True)
            await asyncio.sleep(SEND_S)
        plan = run.result()
        return plan if isinstance(plan, str) else await self.follow(plan)

    # ---------------------------------------------------------------- the whole
    async def run(self):
        c, loop, do, goal = self.c, self.loop, ("look",), 0.0
        while do[0] != "end":
            c.put("do", what=list(do), pose=self.pose, said=loop.said, drives=loop.drives, outs=loop.outs)
            if do[0] == "look":
                say("서서 봅니다", big=True)
                do = loop.looked(await self.look(), self.pose, self.sure)
                say(f"  {loop.said} → {' '.join(str(x) for x in do)}")
                hard = [x for x in self.seen.get("stops") or () if x not in ("gap", "not_read")]
                if do[0] == "in" and hard:  # the operating C's own refusals: a blocked opening, a thing on the blades' way
                    do = ("end", "/".join(hard))
                elif do[0] == "in" and (self.a.until == "stand" or self.a.until == "near" and do[1] < 0.0):
                    do = ("end", self.a.until)
            elif do[0] == "shift":
                await self.shift(do[1])
                do = ("look",)
            elif do[0] == "drive":
                say(f"맞추러 갑니다 ({loop.drives}/{loop.rounds})", big=True)
                how = await self.align()
                say(f"  {how}")
                do = loop.drove(how)
            elif do[0] == "in":
                goal = do[1]
                how = await self.go_in(goal)
                say(f"  {how}: 포크 끝이 앞면 {'앞' if self.shape.tip(self.pose) > 0 else '뒤'} {abs(self.shape.tip(self.pose)) * 100:.1f} cm")
                do = loop.went_in(how, self.pose, goal)
            else:
                say("틈이 좁아져 물러납니다", big=True)
                do = loop.backed(await self.back_out())
        return do[1]


def plan(a):
    return f"팔레트에 맞춰 {dict(stand='앞 28 cm 자리까지', near='앞 13 cm 까지', **{'in': '넣기까지'})[a.until]}", 0.0


async def run(c, st, a):
    a.wheelbase_m = float(st.map.wheelbase_m)
    d.BLIND_START_M = ir.BLIND_START
    go = Go(c, st, a)
    c.put("run", name=plan(a)[0], k_max=go.k, link=go.link.label if hasattr(go.link, "label") else None)
    say(f"{plan(a)[0]}. 앞면에서 앞으로 {FLOOR[0]} m · 좌우 {FLOOR[1]} m 를 비우고, 포크가 바닥까지 내려가 있어야 합니다. 라이다는 낮은 물건을 못 봅니다")
    try:
        (a.looks / "moved.json").write_text(json.dumps({"at": time.time(), "kind": "align"}))
        end = await go.run()
    finally:
        (a.looks / "moved.json").write_text(json.dumps({"at": time.time(), "kind": "align"}))
    c.put("result", end=end, pose=go.pose, said=go.loop.said, drives=go.loop.drives, outs=go.loop.outs)
    if end != a.until:
        raise End({"not_read": "팔레트를 읽지 못함", "rounds": "정한 횟수 안에 못 맞춤", "person": "조향 유격을 못 밀었거나 물러날 틈이 좁음 — 사람이 봅니다"}
                  .get(end, f"끝: {end}") + f" ({go.loop.said})")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("kind", choices=("align",))
    ap.add_argument("--until", choices=("stand", "near", "in"), default="in")
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--rearm", action="store_true")
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--repo", default=str(pl.REPO))
    ap.add_argument("--looks", type=Path, default=pl.LOOKS)
    ap.add_argument("--runs-dir", default=os.environ.get("TELEOP_RUNS", str(Path.home() / "teleop_runs")))
    ap.add_argument("--log-dir", default=str(Path.home() / "hwday_logs"))
    a = ap.parse_args()
    d.plan, d.run, s.MAX_DEG = plan, run, Q_MAX_DEG
    a.setup = pl.setup(Path(a.repo))
    a.looks.mkdir(parents=True, exist_ok=True)
    Path(a.log_dir).mkdir(parents=True, exist_ok=True)
    path = Path(a.log_dir) / f"{time.strftime('%Y%m%d_%H%M%S')}_pallet_go_{os.getpid()}.jsonl"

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
