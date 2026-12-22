#!/usr/bin/env python3
"""Hardware day: to a pallet marked on the survey map, aligned with it on the camera alone, the forks into it and up (plan
docs/plans/2026-12-22-pallet-align-insert.md PR 2-3), on drive_run.py's client (its limits, watch, STOP, release) and
insert_run.py's wheel-current watch. What to do next and every gate are ``survey/pallet_align.py``'s, which the sim runs too.

  pallet_go.py go --pallet X Y YAW     drive to 1.5 m before it (goto_drive.py, planned round it), look, align, go in, lift.
                                       X Y: the middle of its front face on the map (m); YAW: the way the forks go in (deg)
  pallet_go.py go --ahead M            the same, the pallet M m straight ahead of the fork tips, square, as the truck stands now
  pallet_go.py align                   the same from where the truck stands, about 1.5 m before it, without the lift
  ... --until far|stand|near|in|lift   far: the first look; stand: where the way in would start; near: 13 cm before the
                                       face, that look passed; lift: --lift-cm (6) up by drive time
  ... --dry-run                        the console's state and the plan's numbers only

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
AHEAD_M = (1.5, 6.0)  # go --ahead: nearer, there is nothing to drive over the map
BEFORE_M = 1.5  # the lens before the face where the drive over the map ends
SPOT = ((0.9, 1.9), 0.5, 20.0)  # a spot the map moved the goal to is aligned from: the lens before the face, m aside, deg
GOTO_S = 900.0
ROLL_OUT_M = 0.02  # past a leg's cap while it stops, nothing driven: ending there would not stop it sooner. At the deepest 29 cm
# the truck's own front is still 5.6 cm off the face
ON_FORKS_S = 7200.0  # how long the pose a pallet was picked at is taken for the one on the forks
PRESS_S, IN_M = 2.5, 0.04  # one press of the lift at most; the forks this near their depth before they go up


class Leg(ir.Drive):
    """One leg on the align's own pose: the watch runs at every command, the stop's included; the way rolled, forward and
    back added up, is held to the cap; the wheels' difference is judged by the loose link's estimate."""

    def __init__(self, go, name, far, *, over=0.05, steer_at=0.0, side=0.08):
        super().__init__(go.c, go.st, name, mean_cap=far + over, side_cap=far + side, time_cap=LEG_S)
        self.go, self.steer_at, self.amps, self.apart = go, steer_at, go.amps, 0.20
        self.watch, self.closing, self.was, self.went = None, False, None, 0.0
        self.roll_out, self.stopping = ROLL_OUT_M, False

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
        if self.went > self.mean_cap + (self.roll_out if self.stopping else 0.0):
            raise End(f"거리 상한: 앞뒤로 모두 {self.went:.2f} m (상한 {self.mean_cap:.2f})")
        if self.watch is not None:
            self.closing = self.watch.step(self.go.pose, abs(sum(now)) / 2.0) or self.closing

    async def tick(self, want, deg, cmd_max=None):
        self.c.check()
        self.stopping = want <= 0.0
        self.see(self.c.q())  # before the command: nothing more is driven on what the watch refuses
        return await super().tick(0.0 if self.closing else want, deg, cmd_max)

    def bend(self):
        return self.go.steer.curvature()

    def ahead(self):
        """Metres it still rolls if told to stop now: since the counts were read, then the stop's own way. The wanted
        speed comes down at ACC and the real one with it, in the same time also where it is not the wanted one."""
        v = abs(self.c.speed())
        return v * (time.monotonic() - self.c.made_at()) + v * self.v / (2 * d.ACC)


def shape_of(look, pa):
    return pa.Shape(axle_tip=look["axle_to_tip"], axle_lens=look["lens_x"] + look["rear_x"], depth=float(look["spec"].deck_depth_m),
                    width=float(look["spec"].deck_width_m), insert=look["insert_m"], side_room=float(look["fit"].m_eff_m),
                    blades_at=tuple(b[0] for b in look["blades"]))


def camera_on(a):
    beat = a.looks / "live.jpg"
    if not beat.exists() or time.time() - beat.stat().st_mtime > 5.0:
        raise End("카메라 프로세스가 안 떠 있음 — pallet_cam.py 를 먼저 켜세요")


def lift_table(a):
    from forklift_core.plant.lift_timed import load_lift_timed

    t = load_lift_timed(Path(a.repo) / "config" / "real" / "lift_timed.yaml")
    if t is None or a.lift_cm / 100.0 > t.raise_limit_m:
        raise End("승강 속도를 아직 안 쟀음(lift_timed.yaml)" if t is None else f"{a.lift_cm:.0f} cm 는 승강 끝({t.raise_limit_m * 100:.0f} cm)을 넘음")
    return t


def marked(a, shape):
    """(the goal's rear-axle pose, the pallet's box) in the map frame, of ``--pallet``."""
    x, y, w = a.pallet[0], a.pallet[1], math.radians(a.pallet[2])
    back, mid = BEFORE_M + shape.axle_lens, shape.depth / 2.0
    return ((x - back * math.cos(w), y - back * math.sin(w), w),
            [x + mid * math.cos(w), y + mid * math.sin(w), w, shape.depth, shape.width])


async def ready(c, a):
    """What a run is sure to need, before the lease: nothing has moved yet."""
    camera_on(a)
    if a.until == "lift":
        lift_table(a)


async def goto(c, a):
    """The console page's own order (tests/integration/goto_page.py): the lease, the goal with the pallet to go round, the
    truck handed to goto_drive.py and watched until that goal ends. Only an arrival goes on, and the lease is then taken
    on the generation the bridge ended it with (main_async): whoever came between, or a STOP, ends it there."""
    from forklift_core.survey import pallet_align as pa

    def view():
        return c.state.get("goto") or {}

    async def until(ok, wait_s, why):
        end = time.monotonic() + wait_s
        while not ok(view()):
            c.check()
            if time.monotonic() > end:
                raise End(why())
            await asyncio.sleep(0.05)

    await ready(c, a)
    if c.state["mode"] == "STOPPED":
        raise End("STOP 상태 — 콘솔에서 정지를 풀고 다시 실행")
    if not view().get("map_id"):
        raise End("콘솔이 지도 이동 모드가 아님")
    await until(lambda g: g.get("ready"), 20.0, lambda: "이동 준비가 안 됨: " + (
        "바퀴가 아직 안 굴렀음 — 화면에서 앞뒤로 조금 굴린 뒤 다시" if view().get("wheels_ok") is False else f"위치 {view().get('localize')}"))
    shape = shape_of(a.setup, pa)
    if getattr(a, "ahead", None) is not None:
        x, y, w = view()["localize"]["pose"]
        far = shape.axle_tip + a.ahead
        a.pallet = [x + far * math.cos(w), y + far * math.sin(w), math.degrees(w)]
        say(f"차는 지도 ({x:.2f}, {y:.2f}) {a.pallet[2]:.0f}°, 팔레트 앞면은 그 앞 --pallet {a.pallet[0]:.2f} {a.pallet[1]:.2f} {a.pallet[2]:.0f}")
    goal, box = marked(a, shape)
    gid = f"{s.ME}-{time.time():.0f}"
    r = await c.must("lease_request")
    c.lease = r["lease_id"]
    if r.get("control_gen") != c.first_gen:
        raise End("조종권을 받는 사이 STOP 이나 모드 변경이 있었음 — 다시 확인하고 실행")
    await c.must("goto_set", goal=list(goal[:2]), yaw=goal[2], goal_id=gid, avoid=[box])
    say(f"갈 곳: 렌즈가 앞면 앞 {BEFORE_M} m, 뒷바퀴 축이 지도 ({goal[0]:.2f}, {goal[1]:.2f}) {a.pallet[2]:.0f}°. 길을 찾습니다", big=True)
    await until(lambda g: (g.get("snap") or {}).get("goal_id") == gid, 120.0, lambda: "길 찾기의 답이 안 옴")
    snap = view()["snap"]
    c.put("snap", goal=goal, box=box, snap={k: v for k, v in snap.items() if k != "path"})
    if snap.get("pose") is None:
        raise End(f"갈 길이 없음: {snap.get('reason')}")
    dx, dy = (snap["pose"][i] - a.pallet[i] for i in (0, 1))
    cw, sw = math.cos(goal[2]), math.sin(goal[2])
    p = (dx * cw + dy * sw, dy * cw - dx * sw, math.remainder(snap["pose"][2] - goal[2], 2 * math.pi))
    lens, ((near, far), side, deg) = shape.lens(p), SPOT
    if not near <= lens <= far or abs(p[1]) > side or abs(math.degrees(p[2])) > deg:
        raise End(f"팔레트 앞에 설 자리가 없어 옮겨진 자리에서는 못 맞춤: 앞면까지 {lens:.2f} m, 옆 {p[1]:+.2f} m, {math.degrees(p[2]):+.0f}°")
    if snap.get("confirm"):
        await c.must("goto_set", goal=list(goal[:2]), yaw=goal[2], goal_id=gid, confirm=True, snap_pose=snap["pose"])

    async def watch():
        while True:
            await c.send({"t": "goto_watch", "session_epoch": c.epoch, "goal_id": gid})
            await asyncio.sleep(0.25)

    watcher = asyncio.create_task(watch())
    try:
        await c.must("lease_release", handoff="goto")
        c.lease = c.gen = None
        said, end = None, time.monotonic() + GOTO_S
        while (view().get("ended") or {}).get("goal_id") != gid:  # a way out of here closes the socket: the bridge stops the truck
            c.check()
            if watcher.done():
                raise End("지켜보는 신호를 못 보냄")
            if time.monotonic() > end:
                raise End(f"{GOTO_S:.0f} s 안에 도착하지 못함")
            st = view().get("status") or {}
            if st.get("phase") != said:
                said = st.get("phase")
                say(f"  이동: {said} (남은 거리 {st.get('remaining_m')})")
            await asyncio.sleep(0.05)
        ended = view()["ended"]
        c.first_gen = ended["control_gen"]
    finally:
        watcher.cancel()
    c.put("goto_ended", ended=ended, control_gen=c.first_gen)
    if ended.get("end") != "arrived":
        raise End(f"이동이 도착으로 끝나지 않음: {ended.get('end')} {ended.get('reason') or ''}")
    say(f"도착 (지도로 {ended.get('error_m')} m 어긋남). 이제 카메라로 맞춥니다", big=True)
    a.start = p


class Go:
    def __init__(self, c, st, a):
        sys.path.insert(0, str(Path(a.repo) / "src"))
        from forklift_core.planning.geometry import Bounds, Footprint
        from forklift_core.plant import steer_link as sl
        from forklift_core.survey import pallet_align as pa

        self.c, self.st, self.a, self.pa, self.sl, look = c, st, a, pa, sl, a.setup
        self.rear_x = -look["rear_x"]
        self.shape = shape_of(look, pa)
        self.link = sl.load()
        self.steer = sl.ClientSteer(self.link, wheelbase_m=a.wheelbase_m, q_max_rad=math.radians(Q_MAX_DEG))
        self.k = min(K_MOST, sl.reach_curvature(self.link, math.radians(Q_MAX_DEG), a.wheelbase_m))
        self.bounds = Bounds(-FLOOR[0], self.shape.depth + 0.5, -FLOOR[1], FLOOR[1])
        self.footprint = Footprint(1.29, 0.17, 0.36)
        self.loop = pa.Loop(self.shape)
        # until a look: where it is to stand
        self.pose, self.sure = getattr(a, "start", None) or (-(BEFORE_M + self.shape.axle_lens), 0.0, 0.0), False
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
        camera_on(a)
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
            if arrived(self.pose, leg.ahead()):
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
                read = await self.look()
                do = loop.looked(read, self.pose, self.sure)
                say(f"  {loop.said} → {' '.join(str(x) for x in do)}")
                hard = [x for x in self.seen.get("stops") or () if x not in ("gap", "not_read")]
                if self.a.until == "far":
                    do = ("end", "far" if read else "not_read")
                elif do[0] == "in" and hard:  # the operating C's own refusals: a blocked opening, a thing on the blades' way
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


def lift_driven(a, since_ns, until_ns):
    """Whether the board drove the lift between the two, by the console's own record; None: the record does not say --
    none, or not every one of the board's numbered states (one per 10 ms) from before the first to after the second."""
    found = sorted(Path(a.runs_dir).glob("*/teleop.jsonl"), key=lambda p: -p.stat().st_mtime)
    rows = s.press_rows(found[0], since_ns - 100_000_000, time.monotonic_ns()) if found else []
    if any(m["duty_e4"][3] for m in rows if m["host_ns"] >= since_ns):
        return True
    whole = rows and rows[0]["host_ns"] <= since_ns and rows[-1]["host_ns"] >= until_ns and all(
        m["boot_id"] == o["boot_id"] and (m["state_slot"] - o["state_slot"]) % 65536 == 1 for o, m in zip(rows, rows[1:], strict=False))
    return False if whole else None


def on_forks(a, pose=None, *, clear=False):
    """Where the pallet's face stands to the truck that has its forks in it (the last pose in its frame), kept for the way out
    of it: written with ``pose``, taken away with ``clear``, read otherwise -- None: nothing says, or not of the last hours."""
    kept = a.looks / "on_forks.json"
    if clear:
        kept.unlink(missing_ok=True)
    elif pose is not None:
        kept.write_text(json.dumps({"at": time.time(), "pose": list(pose)}))
    else:
        try:
            m = json.loads(kept.read_text())
            return tuple(map(float, m["pose"])) if time.time() - m["at"] < ON_FORKS_S else None
        except (OSError, ValueError, KeyError, TypeError):
            return None


async def raise_forks(c, st, a, go):
    """D9: by drive time, off the floor, only with the forks as deep as they were to go."""
    deep = -go.shape.tip(go.pose)
    if deep < go.shape.insert - IN_M:
        raise End(f"포크가 {deep * 100:.1f} cm 만 들어가 있어 들지 않음")
    out = deep + max(map(abs, go.shape.blades_at)) * abs(math.sin(go.pose[2])) - go.shape.depth  # of the deeper tip
    if out > 0.0:
        raise End(f"포크 끝이 팔레트 뒤로 {out * 100:.1f} cm 나와 있어 들지 않음 — 뒤에 무엇이 있는지 보세요")
    t, rise = lift_table(a), a.lift_cm / 100.0
    left = t.floor_delay_s + t.raise_s(rise, loaded=True, volts=(c.state.get("battery") or {}).get("v"))
    c.put("lift", rise_m=rise, press_s=left, deep_m=deep)
    cuts = 0
    while left > 0.02:
        one = round(min(PRESS_S, left), 2)
        for n in range(3):
            since = time.monotonic_ns()
            try:
                await s.run_lift(c, st, "up", one)
                break
            except s.NotBegun as why:  # a stop of the bridge's own right at the press
                let_go = time.monotonic_ns() + 100_000_000  # and time for the release to reach the board
                await c.neutral(0.5)
                if n == 2 or lift_driven(a, since, let_go) is not False:
                    raise
                say(f"  {why} — 놓았다가 다시 누릅니다")
        if c.press[2] < one - 0.1:
            cuts += 1
            found = sorted(Path(a.runs_dir).glob("*/teleop.jsonl"), key=lambda p: -p.stat().st_mtime)
            why, drove = (found and s.press_cut(found[0], since)) or (None, None)
            c.put("press_cut", why=why, drove_s=drove, shown=c.cut)
            if why != "state_delay_over_budget" or cuts > 3:
                raise End(f"승강이 먼저 끊김: {c.press[2]:.2f} s / {one:.2f} s ({why or c.cut})")
            say(f"  상태가 늦어 브리지가 잠깐 끊음(보드 기록으로 {drove:.2f} s 올림) — 남은 시간을 이어 누릅니다")
            one = drove
        left -= one


def plan(a):
    from forklift_core.survey import pallet_align as pa

    what = {"far": "먼 보기까지", "stand": "앞 28 cm 자리까지", "near": "앞 13 cm 까지", "in": "넣기까지", "lift": f"넣고 {a.lift_cm:.0f} cm 들기까지"}[a.until]
    if a.kind == "align":
        return f"팔레트에 맞춰 {what}", 0.0
    if a.pallet is None:
        return f"포크 끝 앞 {a.ahead:.1f} m 의 팔레트로 가서 맞춰 {what}", 0.0
    (x, y, _), _ = marked(a, shape_of(a.setup, pa))
    return f"지도 ({x:.2f}, {y:.2f}) 로 가서 팔레트에 맞춰 {what}", 0.0


async def run(c, st, a):
    a.wheelbase_m = float(st.map.wheelbase_m)
    d.BLIND_START_M = ir.BLIND_START
    go = Go(c, st, a)
    c.put("run", name=plan(a)[0], k_max=go.k, link=go.link.label if hasattr(go.link, "label") else None)
    say(f"{plan(a)[0]}. 앞면에서 앞으로 {FLOOR[0]} m · 좌우 {FLOOR[1]} m 를 비우고, 포크가 바닥까지 내려가 있어야 합니다. 라이다는 낮은 물건을 못 봅니다")
    try:
        (a.looks / "moved.json").write_text(json.dumps({"at": time.time(), "kind": "align"}))
        on_forks(a, clear=True)
        end = await go.run()
        if end == "in":
            on_forks(a, go.pose)
    finally:
        (a.looks / "moved.json").write_text(json.dumps({"at": time.time(), "kind": "align"}))
    c.put("result", end=end, pose=go.pose, said=go.loop.said, drives=go.loop.drives, outs=go.loop.outs)
    if end != {"lift": "in"}.get(a.until, a.until):
        raise End({"not_read": "팔레트를 읽지 못함", "rounds": "정한 횟수 안에 못 맞춤", "person": "조향 유격을 못 밀었거나 물러날 틈이 좁음 — 사람이 봅니다"}
                  .get(end, f"끝: {end}") + f" ({go.loop.said})")
    if a.until == "lift":
        await raise_forks(c, st, a, go)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("kind", choices=("align", "go"))
    ap.add_argument("--pallet", nargs=3, type=float, metavar=("X", "Y", "YAW"), help="go: the face's middle on the map (m), the way in (deg)")
    ap.add_argument("--ahead", type=float, metavar="M", help="go: instead, the face this far straight ahead of the fork tips (m)")
    ap.add_argument("--until", choices=("far", "stand", "near", "in", "lift"), help="align: in; go: lift")
    ap.add_argument("--lift-cm", type=float, default=6.0, help="how high the forks go up, from the floor")
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--rearm", action="store_true")
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--repo", default=str(pl.REPO))
    ap.add_argument("--looks", type=Path, default=pl.LOOKS)
    ap.add_argument("--runs-dir", default=os.environ.get("TELEOP_RUNS", str(Path.home() / "teleop_runs")))
    ap.add_argument("--log-dir", default=str(Path.home() / "hwday_logs"))
    a = ap.parse_args()
    if (a.pallet is not None) + (a.ahead is not None) != (a.kind == "go") or a.pallet and not all(map(math.isfinite, a.pallet)):
        ap.error("go takes --pallet X Y YAW or --ahead M, align neither")
    if a.ahead is not None and not AHEAD_M[0] <= a.ahead <= AHEAD_M[1]:
        ap.error(f"--ahead takes {AHEAD_M[0]} to {AHEAD_M[1]} m")
    if a.kind == "go" and a.rearm:
        ap.error("go never clears a STOP: clear it on the console first")
    if not 2.0 <= a.lift_cm <= 22.0:
        ap.error("--lift-cm takes 2 to 22")
    a.until = a.until or {"align": "in", "go": "lift"}[a.kind]
    d.plan, d.run, d.before, s.MAX_DEG = plan, run, goto if a.kind == "go" else ready, Q_MAX_DEG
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
