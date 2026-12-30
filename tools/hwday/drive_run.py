#!/usr/bin/env python3
"""Truck day 2026-12-21: one slow rolling run (order sheet 4a and 6, field sheet B 4-6) through the teleop console, on
steer_lift_run.py's client (its generation chain, watch, STOP and release rules). One call drives one run.

  drive_run.py play 1..6       right 17 deg (1, 3, 5) or left 17 deg (2, 4, 6), back to 0 standing, crawl, 2 m
  drive_run.py straight 1..4   from the left (1, 3) or the right (2, 4), 20 s, crawl to 0, 3 m in all
  drive_run.py curve 1..4      +9, -9 from 0; +9, -9 from 23 deg outward; --seconds 5..15 (15)
  drive_run.py curveback 1..4  after curve 1..4: the same measured angle, backward 1.6 m once it stands
  drive_run.py back METRES     steering 0, backward, at most 3.5 m
  drive_run.py s8 1..3         0-S8: crawl to 0 deg, stand, mark, 3 m, stand, mark (tools/real_calibrate.py wheel-radius);
                               --mark FIFO RECORD writes the two Enters into the bridge's terminal and reads them back
  drive_run.py zero 1          only the crawl that brings the steering to 0 (before k)
  drive_run.py sweep DEG       the steering swept while rolling, one way per leg: standing to -DEG, forward while it turns
                               to +DEG, backward while it turns back; --legs (4), --per-m deg a metre (10), --down: from
                               +DEG first; 5..18 deg. A leg is 2 x DEG / per-m long and a little more, 3.8 m at most
  drive_run.py stand 0..3      the way the forks go in: the steering set standing, from the left, to --aim (0.9 deg, straight
                               on), then held where it stands. 0: nothing rolls, 0 -> +7 -> aim; 1 (after the motor stood
                               at +12), 2 (at -12), 3 (as the last run left it): 0.5 m forward
  drive_run.py k 1..4          0-K: steering off, 3 s straight at the duty cap 0.11, 0.10, 0.08, 0.06

Limits: the wheels' counts (the mean of the two and the larger one) and the time; over either: speed 0, then disarmed.
DEGRADE teleop only shows obstacles ("장애물 있음"): it does NOT stop for them, and neither does this script."""
import argparse
import asyncio
import json
import math
import os
import signal
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import steer_lift_run as s
from steer_lift_run import SEND_S, End, say

# its own client: another script's connection under one name would take its lease away. The stages of a round (pallet_round.py) come
# one after another under the round's name: one begun again is still the page its goal over the map waits for
s.ME = os.environ.get("HWDAY_ME") or f"hwday-drive-{os.getpid()}"

V, ACC = 0.15, 0.10  # m/s, m/s^2 (up and down)
# 0.04 m/s stuck and slipped on the truck (2026-12-21), so 0.09
CRAWL, CRAWL_CMD_MAX, CRAWL_M, CRAWL_S = 0.09, 0.20, 0.60, 25.0
# A DEGRADE arming drives the wheels open loop (duty = kff x the target), so the speed command is trimmed here, slowly,
# by the counts' speed: command = wanted + trim
TRIM_KI, TRIM_LO, TRIM_HI, CMD_MAX = 0.8, -0.10, 0.12, 0.27
# The truck's steering stops 2-5 deg short of its command (friction against a proportional loop), so in the crawl the
# command is moved past the target by what is missing, only while the steering stands, at most this much.
BIAS_MAX_DEG, BIAS_STEP_DEG = 6.0, 2.0
# A curve keeps its measured angle: beyond HELD_DEG the command moves at HELD_RATE deg/s.
HELD_DEG, HELD_RATE = 0.3, 1.0
CURVE_CRAWL_M, CURVEBACK_M = 1.0, 1.6
# In the run: this far off its target for half a second, once STEER_FREE_M were rolled, the steering is not following.
STEER_OFF_DEG, STEER_FREE_M = 4.0, 0.40
OVERSPEED = 0.30
K_CAPS, K_CMD, K_S, K_ACC, K_M = (0.11, 0.10, 0.08, 0.06), 0.28, 3.0, 0.5, 1.0  # 0-K; K_CMD asks more than any cap gives
K_STEER_DEG = 3.0
# A sweep: the command runs ahead of the measured angle's place by SWEEP_LEAD_DEG, at the end of a leg up to BIAS_MAX_DEG
# past it. The wheels then turn much less than the motor says (the loose link), so they may disagree with it more.
SWEEP_LEAD_DEG, SWEEP_MOST_M, SWEEP_APART_M, SWEEP_STUCK_M = 2.0, 3.8, 0.45, 1.2
STAND_PAST_DEG, STAND_M = 6.0, 0.5  # past the aim first; then the way rolled
STAND_BACK_DEG = 4.0  # the way back to the aim at least: the play about 0 takes 2.0 to 2.6 deg of the motor (12-21, 12-22)
S8_BAND_DEG = 1.0  # wheel-radius refuses a run whose steering left +-1 deg
# How far the wheels may be driven (command x time) while no count moves: to break a stand loose and in the crawl, and
# once the run is at its speed. Judged before each command; then the run ends.
BLIND_START_M, BLIND_CRAWL_M, BLIND_ROLL_M, BLIND_STOP_M = 0.35, 0.20, 0.10, 0.05  # each wheel's
ROLL_STATE_OLD_S = 0.30  # a rolling run without a new state this long ends (20 a second come)
# The bridge itself sends 0 to a rolling run (its permit closed: a late clock bound, 0.5 s in the mock): the run asks for 0
# this long too, then starts as from a stand, asking no more than KEPT_ASK until the bridge sends it; so often without getting on.
KEPT_S, KEPT_MAX, KEPT_ASK = 0.6, 3, 0.02
# What the console doubts a wheel for that is over once its counts move or both duties were 0 for 1 s (teleop_parts.PartsConfig.t_coast_s):
# the run stands so long and goes on, so often without KEPT_ON_M of way between (the other wheel is 3 cm on each time).
CLEARS, DOUBT_S, DOUBTS_MAX = {"both_still", "other_moved", "still_under_duty"}, 1.2, 2
LAG_M = 0.03  # driven on a wheel that stands since the other one let go of a stand they shared, before it is one in doubt
NO_COUNT_M = 0.01  # m driven without a count of either wheel: in the crawl they stand, and the push grows as for the crawl's speed
STANDS_MPS = 0.005  # and no faster than this by the counts
PUSH_ON_M = 0.10  # m rolled since the last start for wheels that stood under the drive: counted anew
KEPT_ON_M = 0.10  # m rolled since the last such stop, back and forth alike: counted anew
HELD_STATE_S = 0.05  # the counts' age in a state just made, at most: the bound's budget (0.03) and a cycle


class Again(End):
    """An end that nothing but the leg's own going caused: no STOP, no current, no lost place. The same stage may be begun
    again from where the truck stands (pallet_round.py does)."""
    code = 3


class Over(Again):
    """The leg's way is used up."""


class Off(Again):
    """The steering left the angle the leg goes at."""


class Client(s.Client):
    def __init__(self, ws, log):
        super().__init__(ws, log)
        self.base = self.m_per_count = self.track = None
        self.speed_ratio = 0.0
        self.warned = False
        self.track_s = []
        self.k_cap = self.undo = None  # 0-K: the duty cap to arm with, and what to put back

    def check(self):
        # a standing or creeping wheel stops 2-5 deg short on this floor: the stuck warning is shown, the settling rule
        # below decides (the console itself only warns too, as of a duty over its cap)
        warned = [e for e in self.events if e.get("kind") in ("steering_stuck", "duty_over_cap")]
        if warned:
            self.events = [e for e in self.events if e not in warned]
            say(f"  (콘솔 알림: {warned[0].get('reason')})")
        super().check()
        if self.watching and self.base is not None:
            mt = self.state["parts"]["mt"]
            if any(w["state"] == "missing" for w in mt["wheels"]):
                why = [w["reason"] for w in mt["wheels"] if w["state"] == "missing"]
                # in doubt, not gone: what it was held for is over with the next arming, or shows again
                raise s.Passing(f"바퀴 엔코더를 믿을 수 없음: {why}")
            v = self.speed()
            if abs(v) > OVERSPEED:
                raise Again(f"속도 {v:+.2f} m/s 가 한도 {OVERSPEED} 를 넘음")  # it stops there all the same
        why = (self.state.get("why") or {}).get("text") or ""
        if self.watching and "장애물" in why and not self.warned:
            self.warned = True
            say(f"  콘솔 장애물 알림(차는 스스로 서지 않음, 사람이 봅니다): {why}")

    def counts(self):
        return [w["count"] for w in self.state["parts"]["mt"]["wheels"]]

    def made_at(self):
        """No later than when the newest state was made: its odometry's stamp (the console and this script share the
        Jetson's monotonic clock); without an odometry pose, when the state came. The bridge keeps the odometry from
        advancing while its delay bound is over the budget (and stops the truck), the counts still new: then by the
        pose's age in the state, which gives when the state was made."""
        pose = self.state.get("pose") or {}
        stamp = (pose.get("odom") or {}).get("stamp_s")
        if stamp is None:
            return self.state_at
        return min(self.state_at, max(stamp, stamp + (pose.get("age_s") or 0.0) - HELD_STATE_S))

    def speed(self):
        """The mean wheel speed over the newest 0.3 s of states (m/s, forward positive), from the counts."""
        if not self.track_s or self.track_s[-1][0] != self.state_at:
            self.track_s.append((self.state_at, sum(self.travel()) / 2.0))
            while len(self.track_s) > 2 and self.track_s[1][0] <= self.state_at - 0.3:
                self.track_s.pop(0)
        (t0, a), (t1, b) = self.track_s[0], self.track_s[-1]
        return (b - a) / (t1 - t0) if t1 - t0 > 0.05 else 0.0

    def travel(self):
        """(left, right) metres since ``base``, forward positive."""
        return [((n - o + 2**31) % 2**32 - 2**31) * k for n, o, k in zip(self.counts(), self.base, self.m_per_count, strict=True)]

    async def before_arm(self):
        """0-K: the steering off and the duty cap, both the console's own switches. The steering's goes with the next
        ARM and it stays where it is, so its angle is judged here, the last time it is read."""
        if self.k_cap is None:
            return
        k_ready(self)
        self.steer = False
        self.undo = (self.state["parts"]["duty_cap"], bool(self.state["parts"]["off"]["steering"]))
        await self.must("parts_set", part="steering", off=True)
        got = await self.must("duty_cap_set", value=self.k_cap)
        if abs(got["parts"]["duty_cap"] - self.k_cap) > 1e-6:
            raise End(f"duty 상한이 {got['parts']['duty_cap']} 로만 들어감")

    async def teleop(self, curvature_ratio, *, live, lift=0, speed=0.0):
        self.seq += 1
        ratio = 0.0
        if live and speed:
            lim = self.state["limits"]
            ratio = speed / float(lim["forward_mps"] if speed > 0 else lim["reverse_mps"])
        await self.send({"t": "teleop", "session_epoch": self.epoch, "lease_id": self.lease, "control_gen": self.gen,
                         "arm_gen": self.arm_gen, "seq": self.seq, "echo": self.echo(), "mode": "direct",
                         "deadman": bool(live), "speed_ratio": ratio, "curvature_ratio": float(curvature_ratio),
                         "lift_dir": int(lift), "drive_input_released": ratio == 0.0, "lift_input_released": lift == 0})


class Drive:
    # a standing turn (``aimed``): how fast the command goes to the angle, how long the motor has to stand there, and how long it is
    # watched afterwards with the command where it stands
    turn_deg_s, there_s, kept_s = 7.0, 0.5, 1.0
    push_on = 0  # so often, without PUSH_ON_M between them, such a start is made; the script's that watches the currents

    def may_push(self):
        """Whether wheels that stand under the drive are started again as from a stand."""
        if self.rolled - self.pushed_at > PUSH_ON_M:
            self.pushes = 0
        return self.pushes < self.push_on

    def blind_most(self, rolling):
        """How far the wheels may be driven without a count now."""
        most = BLIND_ROLL_M if rolling else BLIND_CRAWL_M
        # after a bridge's stop too, which is counted (KEPT_MAX) only once the wheels turned again; a start in the crawl is no
        # shorter than the crawl
        return most if self.started else max(BLIND_START_M, most)

    def clear(self):
        """Whether a wheel in doubt may be gone on with here."""
        return self.push_on > 0

    def goes_on(self, bad, now):
        """Whether the run goes on with wheels in doubt for ``bad``. Both standing: a slow-down for the steering's new aim let them stick (the mock,
        2026-12-30; 0.35 s of the 0.5 s allowed on the truck, 2026-12-29), and how far they are driven so is the blind rule's; one may let go
        a little after the other. One alone: it stands first, until it is trusted again."""
        if not self.clear() or not set(bad) <= CLEARS:
            return False
        if "other_moved" not in bad and (len(bad) == 2 or min(self.blind) > LAG_M / 2 or self.shared and max(self.blind) <= LAG_M):
            return True
        if self.rolled - self.doubts_at > KEPT_ON_M:
            self.doubts = 0
        if self.doubts >= DOUBTS_MAX:
            return False
        self.doubts, self.doubts_at, self.kept_until = self.doubts + 1, self.rolled, now + DOUBT_S
        self.doubted = self.again_from = True
        self.c.put("doubt", n=self.doubts, why=bad)
        say(f"  바퀴 카운트가 의심됨({', '.join(bad)}) — 잠깐 섰다가 이어 갑니다")
        return True

    def stands(self, why):
        """The end for wheels that stand and are not pushed any more."""
        return Again(why)

    def __init__(self, c, st, name, *, mean_cap, side_cap, time_cap):
        self.c, self.st, self.name = c, st, name
        self.mean_cap, self.side_cap, self.time_cap = mean_cap, side_cap, time_cap
        self.v = self.trim = 0.0  # the wanted speed (ramped) and the open-loop correction, along ``way``
        self.way = 1
        self.expect = 0.0  # the right wheel's lead over the left the measured steering explains
        self.last_s = 0.0
        self.t0 = None
        self.cmd = 0.0
        # the bridge's own stops, when the run goes on after the newest, and whether it is starting again after one
        self.kept, self.kept_at, self.kept_until, self.again_from = 0, 0.0, 0.0, False
        self.doubts, self.doubts_at = 0, 0.0  # stands for one wheel in doubt
        self.doubted = False  # the start after such a stand is not over: doubts are judged in it too
        self.shared = False  # the wheel that stands stood together with the other one, which has let go
        self.zero = None  # state_at of the first state that shows the speed sent as 0 while one is asked
        self.roll_out = 0.0  # m past the caps a stop under way may still roll without the run failing for it
        self.rolled = 0.0  # m rolled either way, both wheels' mean
        self.pushes, self.pushed_at = 0, 0.0  # starts as from a stand for wheels that came to stand under the drive
        self.moved, self.blind = [0.0, 0.0], [0.0, 0.0]  # per wheel: its distance when it last moved, metres commanded since
        self.started, self.stood = False, [0.0, 0.0]  # both wheels have turned since they stood at ``stood``
        self.aim, self.aim_ok = None, 0.0  # deg: the run's steering target, and when the steering was last near it
        self.stand = None  # the wheels' travel where the truck came to stand; None once it is asked to roll
        self.band = None  # deg: the steering's allowed distance from 0 now (s8, between its marks)
        self.off_max = 0.0
        self.apart = 0.15  # m the wheels' difference may be off what the steering explains, before 0.10 of the way

    def see(self, q):
        """For another script: the measured motor angle (rad) at each command, standing or rolling."""

    def bend(self):
        """1/m the truck turns by at the measured steering, or None: what the wheels' difference is judged against."""
        return self.st.map.curvature(self.c.q())

    def begin(self):
        self.c.base, self.c.track_s = self.c.counts(), []
        self.t0 = self.sent_at = time.monotonic()

    def limits(self, stopping=False):
        """The travelled distance (magnitude of the mean); ends the run over a cap or on wheels that disagree."""
        left, right = self.c.travel()
        mean, side = abs(left + right) / 2.0, max(abs(left), abs(right))
        step = (left + right) / 2.0 - self.last_s
        self.last_s += step
        k = self.bend()
        self.expect += (0.0 if k is None else k) * self.c.track * step
        age = time.monotonic() - self.c.made_at()
        if self.cmd > 0.0 and age > ROLL_STATE_OLD_S:
            raise Again(f"구르는 중 상태가 {age:.2f} s 안 옴")
        # driven since that state, or since a wheel stopped counting
        ahead = max(self.cmd, abs(self.c.speed())) * age
        more = [max(ahead, b if self.started else 0.0) for b in self.blind]
        gone = mean
        mean, side = mean + sum(more) / 2.0, max(abs(left) + more[0], abs(right) + more[1])
        if stopping and (mean > self.mean_cap or side > self.side_cap):
            self.v = self.trim = 0.0  # nothing more is driven; whether it went too far is the counts'
            mean, side = gone - self.roll_out, max(abs(left), abs(right)) - self.roll_out
        if mean > self.mean_cap or side > self.side_cap:
            raise Over(f"거리 상한: 평균 {mean:.2f} m(상한 {self.mean_cap:.2f}), 한쪽 {side:.2f} m(상한 {self.side_cap:.2f})")
        if time.monotonic() - self.t0 > self.time_cap:
            raise Again(f"시간 상한 {self.time_cap:.0f} s")
        if abs((right - left) - self.expect) > self.apart + 0.10 * mean:
            raise End(f"좌우 바퀴 차이가 큼: 왼 {left:+.2f} 오 {right:+.2f} m (조향으로 설명되는 차 {self.expect:+.2f})")
        return gone

    async def tick(self, want, deg, cmd_max=CMD_MAX):
        """One command: ``want`` m/s along ``way`` (>= 0), the steering at ``deg``."""
        c = self.c
        c.check()
        self.see(c.q())
        s_m = self.limits(stopping=want <= 0.0)
        if self.band is not None:
            self.off_max = max(self.off_max, abs(math.degrees(c.q())))
            if self.off_max > self.band:
                raise End(f"조향이 ±{self.band:.0f}° 를 벗어남({math.degrees(c.q()):+.1f}°) — 이 회의 표시는 쓰지 않습니다")
        now = time.monotonic()
        if self.aim is not None:
            off = math.degrees(c.q()) - self.aim
            if s_m <= STEER_FREE_M or abs(off) <= STEER_OFF_DEG:
                self.aim_ok = now
            elif now - self.aim_ok > 0.5:
                raise Off(f"조향이 목표에서 벗어난 채 있음: 목표 {self.aim:+.0f}° 측정 {self.aim + off:+.1f}°")
        bad = [w["reason"] for w in c.state["parts"]["mt"]["wheels"] if w["state"] != "ok"]
        for w, x in enumerate(c.travel()):
            self.blind[w] += self.cmd * (now - self.sent_at)
            if abs(x - self.moved[w]) > 0.004:
                self.rolled += abs(x - self.moved[w]) / 2.0
                if bad and self.clear() and "other_moved" not in bad and self.blind[w] > LAG_M / 2 and self.blind[1 - w] > LAG_M / 2:
                    self.shared, self.blind[1 - w] = True, 0.0  # they stood together: what the other one is behind counts from here
                self.moved[w], self.blind[w] = x, 0.0
        self.shared = self.shared and bool(bad)
        sends = (c.state.get("applied") or {}).get("speed_mps") != 0.0
        cut = want > 0.0 and self.started and self.cmd > 0.0 and not sends
        zero, self.zero = self.zero, (c.state_at if self.zero is None else self.zero) if cut else None
        if cut and zero not in (None, c.state_at):  # two states on end: one alone is over by the time it is read
            self.zero = None
            why = (c.state.get("why") or {}).get("text")
            if self.rolled - self.kept_at > KEPT_ON_M:
                self.kept = 0
            self.kept, self.kept_at, self.kept_until, self.again_from = self.kept + 1, self.rolled, now + KEPT_S, True
            c.put("kept", n=self.kept, why=why)
            if self.kept > KEPT_MAX:
                raise Again(f"나아가지 못하고 브리지가 {self.kept}번째 세움: {why}")
            say(f"  브리지가 차를 세움({why}) — 잠깐 섰다가 이어 갑니다")
        if now < self.kept_until:
            want, self.v = 0.0, 0.0
            self.again()
        self.sent_at = now
        started, self.started = self.started, self.started or min(abs(x - o) for x, o in zip(c.travel(), self.stood, strict=True)) > 0.02
        if self.started and not started:
            self.again_from = self.doubted = False
        blind = max(self.blind)
        rolling = want >= V  # else the crawl
        if want > 0.0 and self.started and rolling and blind > BLIND_ROLL_M and min(self.blind) > 0.02:
            # both wheels stand under the drive: more friction than this little duty turns (the truck, 2026-12-22). One alone
            # that does not count is an encoder's: on the floor they start within 4 mm of each other
            if self.may_push():
                self.pushes, self.pushed_at = self.pushes + 1, self.rolled
                self.again()
                blind = 0.0
                c.put("push", n=self.pushes, rolled_m=self.rolled)
        if want > 0.0:
            if self.started and rolling and bad and blind > BLIND_ROLL_M and min(self.blind) <= 0.02:
                raise End(f"한쪽 바퀴만 카운트가 안 늘음 — 엔코더를 봅니다: {bad}")  # not begun again by itself
            if blind > self.blind_most(rolling):
                raise self.stands(f"바퀴 카운트가 안 늘음 (명령 {self.cmd:.2f} m/s, 카운트 없이 {blind:.2f} m 만큼 구동)")
            if (self.started or self.doubted) and rolling and bad and not self.goes_on(bad, now):
                raise s.Passing(f"주행 중 바퀴 엔코더가 의심됨: {bad}")
            if now < self.kept_until:
                want, self.v = 0.0, 0.0
                self.again()
        elif bad or blind > BLIND_STOP_M:
            self.v = 0.0  # slowing down on a wheel that no longer counts, or already standing: nothing more is driven
        dv = ACC * SEND_S
        self.v += max(-dv, min(dv, want - self.v))
        cmd = 0.0
        if self.v > 1e-6:
            if want > 0.0:
                step = TRIM_KI * (self.v - self.way * c.speed()) * SEND_S
                if not rolling and min(self.blind) > NO_COUNT_M and abs(c.speed()) < STANDS_MPS:
                    step = max(step, TRIM_KI * CRAWL * SEND_S)  # both stand: a small speed asked for is no reason to push slowly
                if not (self.started and rolling and blind > 0.02 and step > 0.0):  # no more push while the counts stand
                    self.trim += step
                self.trim = max(TRIM_LO, min(TRIM_HI, self.trim))
            else:
                self.trim *= max(0.0, 1.0 - dv / (self.v + dv))  # it goes with the wanted speed
            if self.again_from and not sends:  # not taken up yet, or stopped again on the way up
                self.v, self.trim = min(self.v, KEPT_ASK), min(self.trim, 0.0)
            cmd = max(0.0, min(cmd_max, self.v + self.trim))
        self.cmd = cmd
        c.hold = self.st.ratio(deg)
        await c.teleop(c.hold, live=True, speed=self.way * cmd)
        c.put("tick", want=self.v, cmd=cmd, speed=c.speed(), travel=c.travel(), q_rad=c.q())
        await asyncio.sleep(SEND_S)
        return s_m

    async def settle(self, deg, way, *, tol=1.0, loose=2.5, least_m=0.05, most_m=CRAWL_M):
        """Roll as slowly as the truck will until the steering stands still near ``deg``; returns the distance and the
        steering command that holds it there (kept for the run)."""
        c, hist, cmd, bumped = self.c, [], deg, 0.0
        self.way, self.stand, t0 = way, None, time.monotonic()
        c.put("crawl_begin", target_deg=deg, q_rad=c.q())
        say(f"아주 천천히 굴리며 조향 {deg:+.0f}° 맞춤 (지금 {math.degrees(c.q()):+.1f}°)", big=True)
        while True:
            s_m = await self.tick(CRAWL, cmd, CRAWL_CMD_MAX)
            s_m = max(s_m, abs(sum(c.travel())) / 2.0)  # as new as the angle below
            now, q = time.monotonic(), math.degrees(c.q())
            hist = [(t, x, d) for t, x, d in hist if now - t < 0.8] + [(now, q, s_m)]
            steady = now - hist[0][0] > 0.6 and max(x for _, x, _ in hist) - min(x for _, x, _ in hist) < 0.4
            rolled = s_m - hist[0][2] > 0.01 and s_m > 0.05
            over = s_m > most_m or now - t0 > CRAWL_S + (least_m - 0.05) / CRAWL
            if not over and steady and rolled and self.started and s_m >= least_m and abs(q - deg) <= tol:
                break
            if over:
                if loose is not None and steady and self.started and s_m >= least_m and abs(q - deg) <= loose:
                    say(f"  ±{tol:.1f}° 안은 아니지만 멈춰 있어 이어 갑니다: {q:+.1f}°")
                    break
                raise End(f"{s_m:.2f} m 굴렸는데 조향이 {deg:+.0f}° 에 안 섬(또는 한쪽 바퀴 카운트가 없음): {q:+.1f}°")
            if steady and rolled and self.started and s_m - bumped > 0.03 and abs(q - deg) > tol:
                want = cmd + max(-BIAS_STEP_DEG, min(BIAS_STEP_DEG, deg - q))
                want = max(deg - BIAS_MAX_DEG, min(deg + BIAS_MAX_DEG, want))
                if want != cmd:
                    cmd, bumped, hist = want, s_m, []
                    c.put("bias", cmd_deg=cmd, q_rad=c.q(), s_m=s_m)
                    continue
        c.put("crawl_end", target_deg=deg, steer_cmd_deg=cmd, q_rad=c.q(), s_m=s_m, cmd_mps=self.cmd)
        say(f"  조향이 섬: {q:+.1f}° (조향 명령 {cmd:+.1f}°, {s_m:.2f} m 굴림, 명령 {self.cmd:.2f} m/s, 실제 {c.speed():+.2f} m/s)")
        return s_m, cmd

    async def roll(self, deg, cmd, way, *, metres=None, seconds=None, held=False, turned=False):
        """The run itself: the target ``deg``, held there with the command ``cmd`` the crawl ended with;
        returns the last command. ``held`` (a curve): the measured angle is kept within half a degree of the target,
        whatever command that takes (on the truck the angle followed the bias back: -9.1 became -8.4 deg). ``turned``: over only
        once both wheels have turned (a few cm are less than the room taken for braking: over before they moved)."""
        c = self.c
        self.way, self.stand, t0 = way, None, time.monotonic()
        way_of_bias, most = math.copysign(1.0, cmd - deg), abs(cmd - deg)
        bias, self.aim, self.aim_ok = most, deg, t0
        c.put("roll_begin", target_deg=deg, q_rad=c.q(), travel=c.travel())
        say(f"{self.name} 주행 시작", big=True)
        while True:
            s_m = await self.tick(V, cmd)
            # the bias also splits the two wheels' speeds, so it is let go, never past the target, as long as the
            # steering stays; part of it comes back when the steering follows it away from the target
            off = (math.degrees(c.q()) - deg) * way_of_bias
            if held:
                miss = deg - math.degrees(c.q())
                if abs(miss) > HELD_DEG:
                    want = cmd + math.copysign(HELD_RATE * SEND_S, miss)
                    cmd = max(deg - BIAS_MAX_DEG, min(deg + BIAS_MAX_DEG, want))
            elif off > -0.5:
                bias = max(0.0, bias - 2.0 * SEND_S)
            elif off < -0.7:
                bias = min(most, bias + 2.0 * SEND_S)
            if not held:
                cmd = deg + way_of_bias * bias
            brake = self.v * self.v / (2.0 * ACC)
            if metres is not None and s_m >= metres - brake - 0.02 and (self.started or not turned):
                break
            if seconds is not None and time.monotonic() - t0 >= seconds:
                break
        await self.halt(cmd, 0.8)
        self.aim = None
        left, right = c.travel()
        c.put("roll_end", target_deg=deg, steer_cmd_deg=cmd, q_rad=c.q(), left_m=left, right_m=right)
        say(f"{self.name} 멈춤: 간 거리 평균 {(left + right) / 2:+.3f} m (왼 {left:+.3f} 오 {right:+.3f}), 조향 "
            f"{math.degrees(c.q()):+.1f}°", big=True)
        return cmd

    async def aimed(self, deg, *, tol=0.7, wait_s=10.0):
        """The standing steering to ``deg``, pushed past it by what the motor stops short (steer_push, as goto does);
        returns the angle (deg) it stood at, which stays the command from here on, and the one it stands at ``kept_s`` later."""
        from forklift_core.plant.steer_push import SteerPush

        c, push, q0, t0 = self.c, SteerPush(), math.degrees(self.c.q()), time.monotonic()
        there, low, high = None, q0, q0
        while True:
            c.check()
            self.see(c.q())
            now, q = time.monotonic(), math.degrees(c.q())
            low, high = min(low, q), max(high, q)
            on = self.turn_deg_s * (now - t0) >= abs(deg - q0)
            want = deg if on else q0 + math.copysign(self.turn_deg_s * (now - t0), deg - q0)
            cmd = math.degrees(push.step(now, math.radians(want), math.radians(q), False))
            there = (there or now) if on and abs(q - deg) <= tol else None
            if there is not None and now - there > self.there_s or on and push.as_is or now - t0 > wait_s:
                break
            c.hold = self.st.ratio(cmd)
            await c.teleop(c.hold, live=True)
            await asyncio.sleep(SEND_S)
        c.hold = self.st.ratio(q)
        end = time.monotonic() + self.kept_s
        while time.monotonic() < end:
            c.check()
            self.see(c.q())
            await c.teleop(c.hold, live=True)
            await asyncio.sleep(SEND_S)
        self.see(c.q())
        held = math.degrees(c.q())
        c.put("aimed", target_deg=deg, from_deg=q0, stood_deg=q, held_deg=held, low_deg=low, high_deg=high, cmd_deg=cmd,
              push_deg=math.degrees(push.top), took_s=now - t0)
        say(f"  선 채로 {q0:+.1f}° → {deg:+.1f}°: 섬 {held:+.1f}° (지나친 끝 {low:+.1f}…{high:+.1f}°, 더 준 최대 "
            f"{math.degrees(push.top):.1f}°, {now - t0:.1f} s)")
        return q, held

    async def sweep(self, to, way, per_m):
        """One leg: rolls along ``way`` while the steering turns to ``to`` deg, ``per_m`` deg a metre; ends once the measured
        angle is there (or stands short of it at the command's end); returns (its way in m, the last command)."""
        c = self.c
        mean = lambda: sum(c.travel()) / 2.0  # noqa: E731
        self.way, self.stand, at, q0 = way, None, mean(), math.degrees(c.q())
        left, right = c.travel()
        self.expect, self.apart = right - left, SWEEP_APART_M
        turn = math.copysign(1.0, to - q0)
        most = min(SWEEP_MOST_M, abs(to - q0) / per_m + 0.8)
        last_q, moved_at = q0, 0.0
        c.put("sweep_begin", to_deg=to, way=way, q_rad=c.q(), travel=c.travel())
        say(f"{'앞으로' if way > 0 else '뒤로'} 구르며 조향 {q0:+.0f}° → {to:+.0f}°", big=True)
        while True:
            gone = abs(mean() - at)
            cmd = min(SWEEP_LEAD_DEG + per_m * gone, abs(to - q0) + BIAS_MAX_DEG) * turn + q0
            await self.tick(V, cmd)
            q = math.degrees(c.q())
            if (q - to) * turn >= -0.5 or gone >= most - self.v * self.v / (2.0 * ACC):
                break
            if abs(q - last_q) > 0.5:
                last_q, moved_at = q, gone
            elif gone - moved_at > SWEEP_STUCK_M:
                raise End(f"{SWEEP_STUCK_M:.1f} m 구르는 동안 조향이 {q:+.1f}° 에서 안 움직임 (명령 {cmd:+.1f}°)")
        await self.halt(cmd, 1.0)
        gone, short = abs(mean() - at), (to - math.degrees(c.q())) * turn
        c.put("sweep_end", to_deg=to, way=way, q_rad=c.q(), cmd_deg=cmd, gone_m=gone, travel=c.travel())
        say(f"  {gone:.2f} m 굴림, 조향 {math.degrees(c.q()):+.1f}° · 출발점에서 {mean():+.2f} m")
        if short >= max(4.0, 0.5 * abs(to - q0)):  # the next leg would only roll on with a steering that does not turn
            raise End(f"조향이 {to:+.0f}° 까지 안 감: {math.degrees(c.q()):+.1f}° (명령 {cmd:+.1f}°)")
        return gone, cmd

    async def halt(self, cmd, seconds):
        """Down to 0 and ``seconds`` of standing, the steering command kept (let go, it springs back 4-7 deg)."""
        while self.v > 1e-6:
            await self.tick(0.0, cmd)
        if self.stand is None:
            at, since, t0 = self.c.travel(), time.monotonic(), time.monotonic()
            while time.monotonic() - since < 0.4 or self.c.state_at < since + 0.2:  # both wheels' counts stand, in states come since
                await self.tick(0.0, cmd)
                now = self.c.travel()
                if max(abs(x - o) for x, o in zip(now, at, strict=True)) > 0.001:
                    at, since = now, time.monotonic()
                if time.monotonic() - t0 > 2.5:
                    raise End("속도 0 을 명령했는데 바퀴가 계속 구름")
            self.stand = at
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            await self.tick(0.0, cmd)
            if max(abs(x - o) for x, o in zip(self.c.travel(), self.stand, strict=True)) > 0.01:
                raise End("서 있어야 하는데 바퀴가 구름")

    def again(self):
        """The next start is one from a stand: the wheels get the start's allowance to break loose."""
        self.started, self.stood, self.trim = False, self.c.travel(), 0.0
        self.moved, self.blind = list(self.stood), [0.0, 0.0]


def last_marker(record, after_ns):
    with open(record, "rb") as f:
        f.seek(max(0, os.path.getsize(record) - 1_000_000))
        rows = [x for x in f.read().split(b"\n") if b'"t": "marker"' in x]
    for raw in reversed(rows):
        try:
            m = json.loads(raw)
        except ValueError:
            continue
        if m["host_ns"] >= after_ns:
            return m["index"]
    return None


async def mark(d, cmd, a, what):
    """One Enter for the bridge's --markers, 1.5 s of standing on each side of it."""
    c = d.c
    await d.halt(cmd, 1.5)
    if a.mark is None:
        say(f"지금 표시(Enter) 하세요: {what}", big=True)
        await d.halt(cmd, 5.0)
        return "?"
    fifo, record = a.mark
    t0 = time.monotonic_ns()
    try:
        fd = os.open(fifo, os.O_WRONLY | os.O_NONBLOCK)
        try:
            os.write(fd, b"\n")
        finally:
            os.close(fd)
    except OSError as exc:
        raise End(f"표시를 못 씀 {fifo}: {exc}") from None
    await d.halt(cmd, 1.5)
    try:
        index = last_marker(record, t0)
    except OSError as exc:
        raise End(f"기록을 못 읽음: {exc}") from None
    if index is None:
        raise End(f"표시가 기록에 안 들어감: {record}")
    c.put("marker", index=index, what=what, travel=c.travel(), q_rad=c.q())
    say(f"표시 {index}: {what}")
    return index


async def run_s8(c, d, a):
    d.begin()
    await countdown_hold(c)
    s0, cmd = await d.settle(0.0, 1, tol=0.5, loose=S8_BAND_DEG - 0.2, least_m=0.50, most_m=1.0)
    await d.halt(cmd, 1.5)
    if abs(math.degrees(c.q())) > S8_BAND_DEG - 0.2:
        raise End(f"멈춘 뒤 조향이 {math.degrees(c.q()):+.1f}° — 다시 실행하세요")
    say(f"멈췄습니다. 출발 눈금을 읽으세요 ({a.read_s:.0f} s). 바퀴에 손을 넣지 마세요", big=True)
    await d.halt(cmd, a.read_s)
    d.band, d.off_max = S8_BAND_DEG, 0.0
    first = await mark(d, cmd, a, "출발 정지")
    for n in (3, 2, 1):
        say(f"구르기까지 {n} ...")
        await d.halt(cmd, 0.6)
    d.again()
    start = c.travel()
    cmd = await d.roll(0.0, cmd, 1, metres=abs(sum(start)) / 2.0 + 3.0)
    second = await mark(d, cmd, a, "도착 정지")
    d.band = None
    left, right = (b - o for b, o in zip(c.travel(), start, strict=True))
    c.put("s8", first=first, second=second, left_m=left, right_m=right, steer_off_max_deg=d.off_max)
    say(f"S8 {a.number}회: 표시 {first} → {second} · 카운트로는 왼 {left:.3f} 오 {right:.3f} m · 조향 최대 {d.off_max:.1f}°")
    say("줄자로 재세요: 도착 눈금 − 출발 눈금 (뒷바퀴 접지 중심)", big=True)


async def run_sweep(c, st, d, a):
    end = a.number if a.down else -a.number
    c.put("sweep", amplitude_deg=a.number, legs=a.legs, per_m=a.per_m, down=a.down)
    await still(c, a.still)
    await st.go(end, max(2.0, abs(end - math.degrees(c.q())) / 7.0), f"선 채로 {end:+.0f}°", hold_s=0.7)
    d.begin()
    await countdown_hold(c)
    for leg in range(a.legs):
        if leg:
            d.again()
        end = -end
        _, cmd = await d.sweep(end, 1 if leg % 2 == 0 else -1, a.per_m)
    await still(c, a.still)


async def run_stand(c, d, a):
    await still(c, a.still)
    if a.number in (1, 2):
        await d.aimed(12.0 if a.number == 1 else -12.0)
    elif a.number == 0:
        await d.aimed(0.0)
    _, past = await d.aimed(a.aim + STAND_PAST_DEG)
    if past < a.aim + STAND_PAST_DEG - 2.5:
        raise End(f"조향이 왼쪽으로 덜 감({past:+.1f}°) — 왼쪽에서 다가온 것이 아니므로 굴리지 않습니다")
    cmd, q = await d.aimed(a.aim)

    def stands(q):
        if abs(q - a.aim) > 2.5:
            raise End(f"조향이 {a.aim:+.1f}° 근처에 안 섬: {q:+.1f}°")
        if past - q < STAND_BACK_DEG:
            raise End(f"왼쪽 {past:+.1f}° 에서 {q:+.1f}° 까지 {past - q:.1f}° 만 돌아옴 — 유격을 다 밀지 못했으므로 굴리지 않습니다")
    stands(q)
    if a.number == 0:
        return
    c.put("stand", number=a.number, aim_deg=a.aim, cmd_deg=cmd, held_deg=q)
    d.begin()
    await countdown_hold(c)
    stands(math.degrees(c.q()))  # sprung back while it stood
    at = c.travel()
    await d.roll(cmd, cmd, 1, metres=STAND_M)  # the very command it stands on
    left, right = (b - o for b, o in zip(c.travel(), at, strict=True))
    turned, gone = (right - left) / c.track, (left + right) / 2.0
    c.put("stand_end", left_m=left, right_m=right, turned_deg=math.degrees(turned))
    say(f"stand {a.number}: {gone:.3f} m, 바퀴 카운트로 본 방향 변화 {math.degrees(turned):+.2f}° (판정은 자이로로 합니다)", big=True)


def k_ready(c):
    """The steering is switched off by the next ARM and stays where it is: only with a read angle near 0."""
    what, q = c.state["parts"].get("steering"), c.q()
    if what != "ok" or q is None:  # the angle then reads 0, whatever the wheel does
        raise End(f"조향 부품 {what} — 각을 모르는 채로 끌 수 없음")
    if abs(math.degrees(q)) > K_STEER_DEG:
        raise End(f"조향이 {math.degrees(q):+.1f}° — 조향을 끄면 그대로 굽니다. drive_run.py zero 1 을 먼저 실행하세요")


async def run_k(c, d, a):
    cap = K_CAPS[a.number - 1]
    d.begin()
    say(f"duty 상한 {c.state['parts']['duty_cap']:.2f}, 조향 끔", big=True)
    t0, v, before = time.monotonic(), 0.0, c.travel()
    c.put("k_begin", cap=cap)
    while time.monotonic() - t0 < K_S:
        c.check()
        d.limits()
        v = min(K_CMD, v + K_ACC * SEND_S)
        d.cmd = min(v, 2.0 * abs(c.speed()) + 0.02)  # for limits(): the distance since the newest state
        await c.teleop(0.0, live=True, speed=v)
        c.put("tick", want=v, speed=c.speed(), travel=c.travel(), q_rad=c.q())
        await asyncio.sleep(SEND_S)
    top = c.speed()
    c.put("k_end", cap=cap, speed=top, travel=c.travel())
    d.cmd = 0.0
    await c.neutral(1.5)
    left, right = (b - o for b, o in zip(c.travel(), before, strict=True))
    went = ["출발" if abs(x) > 0.01 else "안 움직임" for x in (left, right)]
    say(f"K {a.number}/4 duty 상한 {cap:.2f}: 왼 {went[0]} {left:.3f} m · 오 {went[1]} {right:.3f} m · 끝 속도 {top:.3f} m/s", big=True)


async def still(c, seconds):
    c.put("still_begin", seconds=seconds, q_rad=c.q())
    say(f"{seconds:.0f} s 가만히 (자이로 편향)")
    await c.neutral(seconds)
    c.put("still_end", q_rad=c.q())


def plan(a):
    """(name, limits) of the run asked for."""
    n = a.number
    if a.kind == "play":
        return f"play {n}/6 ({'오른쪽' if n % 2 else '왼쪽'}에서)", 2.0 + CRAWL_M
    if a.kind == "straight":
        return f"straight {n}/4 ({'왼쪽(위)' if n % 2 else '오른쪽(아래)'}에서)", 3.0
    if a.kind == "s8":
        return f"s8 {n}/3 (3 m, 정지에서 정지)", 4.0
    if a.kind == "zero":
        return "zero (조향만 0° 로)", CRAWL_M
    if a.kind == "k":
        return f"k {n}/4 (duty 상한 {K_CAPS[n - 1]:.2f}, {K_S:.0f} s)", K_M - 0.2
    if a.kind == "curveback":
        return f"curveback {n}/4 ({9 if n % 2 else -9:+d}° 그대로 후진)", CURVEBACK_M + CURVE_CRAWL_M
    if a.kind == "curve":
        return f"curve {n}/4 ({9 if n % 2 else -9:+d}°, {'0°' if n <= 2 else '23°'} 에서)", V * a.seconds + CURVE_CRAWL_M
    if a.kind == "sweep":
        far = min(SWEEP_MOST_M, 2.0 * n / a.per_m + 0.8)
        return f"sweep ±{n:g}° ({a.legs}번, {'오른쪽' if not a.down else '왼쪽'} 끝에서, 1 m 에 {a.per_m:g}°)", far
    if a.kind == "stand":
        return f"stand {n}/3 (선 채로 왼쪽에서 {a.aim:+.1f}° 에 맞춤{', 구르지 않음' if n == 0 else ''})", STAND_M if n else 0.0
    return f"{a.kind} {n} m", float(n)  # back, or ahead (pallet_ready.py's)


def at_the_curves_angle(c, target):
    if abs(math.degrees(c.q()) - target) > 5.0:
        raise End(f"조향이 {math.degrees(c.q()):+.1f}° — curveback 은 같은 번호의 curve 바로 뒤에 부릅니다")


async def run(c, st, a):
    name, far = plan(a)
    n, way = a.number, -1 if a.kind in ("back", "curveback") else 1
    # the pre-steer stands: 7 deg/s, held 0.7 s
    d = Drive(c, st, name, mean_cap=far + 0.20, side_cap=far * 1.10 + 0.35, time_cap=(a.legs * (far / V * 1.5 + 8.0) + 20.0 if a.kind == "sweep" else
                                                                             far / V * 1.5 + CRAWL_S + 10.0 + (30.0 + a.read_s if a.kind == "s8" else 0.0)))
    c.put("run", name=name, mean_cap=d.mean_cap, side_cap=d.side_cap, time_cap=d.time_cap)
    say(f"{name}: 최대 {d.mean_cap:.2f} m, {d.time_cap:.0f} s, {V} m/s {'후진' if way < 0 else '전진'}")
    if a.kind == "k":
        return await run_k(c, d, a)
    if a.kind == "sweep":
        return await run_sweep(c, st, d, a)
    if a.kind == "stand":
        return await run_stand(c, d, a)
    if a.kind == "zero":
        await st.go(0.0, 1.5, "선 채로 0° 로", hold_s=0.5)
        d.begin()
        await countdown_hold(c)
        _, cmd = await d.settle(0.0, 1)
        return await d.halt(cmd, 1.0)
    if a.kind == "s8":
        # always from the left: with the wheels' 6-8 deg of play a run that came from the other side has another
        # left/right ratio, and wheel-radius leaves it out as slip (1 %)
        await st.go(a.pre, a.pre / 7.0, f"선 채로 {a.pre:+.0f}°", hold_s=0.7)
        return await run_s8(c, d, a)
    if a.kind == "play":
        await still(c, a.still)
        side = -17.0 if n % 2 else 17.0
        await st.go(side, 2.5, f"선 채로 {side:+.0f}°", hold_s=0.7)
        await st.go(0.0, 2.5, "선 채로 0° 로", hold_s=0.3)
        target = 0.0
    elif a.kind == "straight":
        side = a.pre if n % 2 else -a.pre
        await st.go(side, max(1.5, a.pre / 7.0), f"선 채로 {side:+.0f}°", hold_s=0.7)
        await still(c, a.still)
        target = 0.0
    elif a.kind == "curveback":
        target = 9.0 if n % 2 else -9.0
        at_the_curves_angle(c, target)
        await st.go(target, 1.0, f"선 채로 {target:+.0f}° 유지", hold_s=0.5)
        await still(c, a.still)
        at_the_curves_angle(c, target)  # it may have come back while standing
    elif a.kind == "curve":
        target = 9.0 if n % 2 else -9.0
        await st.go(0.0, 1.5, "선 채로 0° 로", hold_s=0.5)
        await still(c, a.still)
        if n > 2:
            await st.go(math.copysign(23.0, target), 3.0, "선 채로 23° 까지", hold_s=0.7)
        await st.go(target, 2.0, f"선 채로 {target:+.0f}° 로", hold_s=0.7)
    else:
        await st.go(0.0, 1.5, "선 채로 0° 로", hold_s=0.5)
        target = 0.0
    d.begin()
    await countdown_hold(c)
    if a.kind in ("back", "ahead"):
        s0, cmd = 0.0, target
    elif a.kind in ("curve", "curveback"):
        s0, cmd = await d.settle(target, way, tol=0.5, loose=1.0, most_m=CURVE_CRAWL_M)
    else:
        s0, cmd = await d.settle(target, way)
    if a.kind == "play":
        await d.roll(target, cmd, way, metres=s0 + 2.0)
    elif a.kind == "curveback":
        await d.roll(target, cmd, way, metres=s0 + CURVEBACK_M, held=True)
    elif a.kind == "curve":
        await d.roll(target, cmd, way, seconds=a.seconds, held=True)
    else:
        await d.roll(target, cmd, way, metres=far, turned=a.kind in ("back", "ahead"))
    await c.neutral(1.0)


async def countdown_hold(c):
    """3 s of standing with the steering command kept (letting go would spring it back 4-7 deg)."""
    for n in (3, 2, 1):
        say(f"구르기까지 {n} ...")
        end = time.monotonic() + 1.0
        while time.monotonic() < end:
            c.check()
            await c.teleop(c.hold, live=True)
            await asyncio.sleep(SEND_S)


async def slow_down(c):
    """On the way out while still ours: nothing held, the console slows the wheels to 0, then the release disarms."""
    end = time.monotonic() + 1.5
    try:
        while not c.closed and time.monotonic() < end and c.state["mode"] == "TELEOP" and c.state["armed"]:
            await c.teleop(c.hold, live=False)
            v = c.state.get("rear_axle_speed_mps")
            if v is not None and abs(v) < 0.01 and time.monotonic() > end - 1.2:
                break
            await asyncio.sleep(SEND_S)
    except Exception as exc:  # noqa: BLE001 -- the release still disarms
        c.put("slow_down_failed", why=str(exc))


async def put_back(c, cap, off):
    """k's two switches back as they were, disarmed first (the raised cap must not reach this arming)."""
    left = [("duty_cap_set", {"value": cap}), ("parts_set", {"part": "steering", "off": off})]
    end = time.monotonic() + 3.0
    try:
        if c.arm_gen is not None and c.state["armed"]:
            await c.request("disarm", wait_s=1.5)
        while left and time.monotonic() < end:
            # after somebody's STOP too, with the newest state's generation: neither switch moves anything disarmed
            c.gen = c.state["control_gen"]
            if (await c.request(left[0][0], wait_s=1.5, **left[0][1]))["t"] == "ack":
                left.pop(0)
            else:
                await asyncio.sleep(0.15)
    except Exception as exc:  # noqa: BLE001 -- the release still follows
        c.put("put_back_failed", why=str(exc))
    if left:
        say(f"duty 상한({cap:.2f})과 조향({'끔' if off else '켬'})을 되돌리지 못함 — 콘솔 화면에서 되돌리세요", big=True)


async def way_out(c, undo):
    c.watching = False
    await slow_down(c)
    if undo is not None:
        await put_back(c, *undo)
    await s.release(c)


async def to_the_end(coro):
    """Another Ctrl+C does not cut the way out short (it stops the truck first and lasts some seconds at most)."""
    task, cut = asyncio.ensure_future(coro), False
    while not task.done():
        try:
            await asyncio.shield(task)
        except asyncio.CancelledError:
            cut = True
    if cut:
        raise asyncio.CancelledError


before = None  # another script's: what it does before this run takes the lease and arms (it leaves c.first_gen to go on from)
arrived = None  # another script's too: whether ``before`` already drove all there was; ``run`` then only writes it down
SETTLE_S, BACK_S, PLACE_S = 5.0, 1.0, 1.1


async def settled(c, least_s=0.0):
    """What a run begins from, waited for as long as it takes and no longer: a state after the first with the steering's angle and
    both wheels read (``SETTLE_S`` at most), and the lease the stage before gave back no longer shown (``BACK_S``; a person's own is
    then asked for). What is still missing is said by what needs it. The stand is ``arm``'s to wait for, the counts are read from
    the state each time, and a STOP or another's hand shows in the first state's generation. ``least_s``: for what the state
    carries on without its time -- the place on the map, told once a second."""
    began, first = time.monotonic(), c.state_at
    while not c.closed:
        wheels = ((c.state.get("parts") or {}).get("mt") or {}).get("wheels", [])
        read = c.state_at > first and c.q() is not None and len(wheels) == 2 and all(w["state"] != "missing" for w in wheels)
        free = (c.state.get("lease") or {}).get("holder") is None
        gone = time.monotonic() - began
        if (read or gone > SETTLE_S) and (free or gone > BACK_S) and gone >= least_s:
            return
        await asyncio.sleep(0.02)
    raise s.Passing("콘솔 연결이 끊김")


async def main_async(a, log):
    """``connected``; the connection to the console lost or not made is a trouble that passes too."""
    from websockets.exceptions import ConnectionClosed, InvalidHandshake

    try:
        return await connected(a, log)
    except (ConnectionClosed, InvalidHandshake, ConnectionError, TimeoutError, asyncio.TimeoutError) as exc:
        say(f"중단: 콘솔 연결이 끊김 ({type(exc).__name__}: {exc})", big=True)
        return s.Passing.code


async def connected(a, log):
    sys.path.insert(0, str(Path(a.repo) / "src"))
    from forklift_core.plant.real_vehicle import load_real_vehicle
    vehicle = load_real_vehicle(Path(a.repo) / "config/real/vehicle.yaml")
    url = f"ws://127.0.0.1:{a.port}"
    async with s.connect(url + "/api/v1/control", origin=f"http://127.0.0.1:{a.port}",
                         max_size=None, open_timeout=5, close_timeout=1, proxy=None) as ws:
        c = Client(ws, log)
        reader = asyncio.create_task(c.read())
        await c.send({"t": "hello", "api": "console/1", "client_id": s.ME})
        try:
            end = time.monotonic() + 8.0
            while c.welcome is None or c.state is None or c.tick is None:
                if c.closed or time.monotonic() > end:
                    raise s.Passing("콘솔이 상태를 보내지 않음(텔레옵 모드인지 확인)")
                await asyncio.sleep(0.05)
            await settled(c, PLACE_S if a.kind == "go" else 0.0)  # pallet_go.py go: marks where the truck and the pallet stand by it
            s.summary(c)
            mt = (c.state.get("parts") or {}).get("mt") or {}
            say(f"바퀴 엔코더 측정 {mt.get('measured')} · 카운트 {[w['count'] for w in mt.get('wheels', [])]}")
            if a.dry_run:
                say(f"dry-run: {plan(a)[0]} — 조종권도 무장도 요청하지 않고 끝냅니다")
                return 0
            if c.welcome.get("vehicle_id") != "real-forklift" or c.welcome["capabilities"].get("mission"):
                raise End("텔레옵 콘솔이 아님")
            states = [w["state"] for w in mt.get("wheels", [])]
            if len(states) != 2 or "missing" in states:
                raise s.Passing("바퀴 엔코더 둘 다 읽혀야 함(거리 상한)")
            if "unobserved" in states:
                say("  이 세션에서 바퀴가 아직 안 굴렀음: 카운트가 안 늘면 곧 끝냅니다")
            if before is not None and await before(c, a) == "done":  # nothing to drive, and the lease may well be another's
                return 0
            holder = (c.state.get("lease") or {}).get("holder")
            if holder is not None:
                raise (s.Passing if holder == s.ME else End)(f"조종권을 {holder} 가 쥐고 있음 — 콘솔 화면에서 조종권을 반납한 뒤 다시 실행")
            stopped = c.state["mode"] == "STOPPED"
            if stopped and not a.rearm:
                raise End("STOP 상태 — 콘솔에서 정지를 풀거나 --rearm 을 붙여 다시 실행")
            r = await c.must("lease_request")
            c.lease = r["lease_id"]
            if r.get("control_gen") != c.first_gen:
                raise End("조종권을 받는 사이 STOP 이나 모드 변경이 있었음 — 다시 확인하고 실행")
            if stopped:
                await c.must("rearm")
            there = arrived is not None and arrived(a)
            say("조종권 받음. " + ("서 있는지 확인하고 끝냅니다" if there else "무장합니다"))
            st = s.Steer(c, vehicle.steering, c.state["limits"]["curvature_inv_m"])
            c.hold_of = st.of_measured
            c.track = float(vehicle.track_m)
            c.m_per_count = [2.0 * math.pi * r_ / n_ for r_, n_ in zip(vehicle.wheel_radius_m, vehicle.counts_per_wheel_rev, strict=True)]
            if a.kind == "k":
                c.k_cap = K_CAPS[a.number - 1]
            if there:  # nothing is left to drive: that nobody came between and that it stands, and no arming
                await c.stands()
                await c.must("mode_request", to="PAUSED")
            else:
                await c.arm()
                await s.countdown(c)
            await run(c, st, a)
            say("끝: 주행 하나를 마쳤습니다", big=True)
            return 0
        except End as exc:
            c.put("end", why=str(exc))
            say(f"중단: {exc}", big=True)
            return getattr(exc, "code", 1)
        finally:
            await to_the_end(way_out(c, c.undo))
            reader.cancel()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("kind", choices=("play", "straight", "curve", "back", "curveback", "s8", "k", "zero", "sweep", "stand"))
    ap.add_argument("number", type=float, help="the run's number; for back the metres, for sweep the degrees")
    ap.add_argument("--seconds", type=float, default=15.0)
    ap.add_argument("--mark", nargs=2, metavar=("FIFO", "RECORD"), help="s8: where the bridge's terminal reads from, and "
                    "the record its markers go to")
    ap.add_argument("--read-s", type=float, default=12.0, help="s8: standing time to read the tape before the start")
    ap.add_argument("--pre", type=float, default=14.0, help="straight: the side to come from, deg commanded (the field "
                    "sheet's 6 comes back less than the wheels' 6-8 deg of play)")
    ap.add_argument("--still", type=float, default=20.0)
    ap.add_argument("--legs", type=int, default=4, help="sweep: legs, forward and backward by turns")
    ap.add_argument("--per-m", type=float, default=10.0, help="sweep: deg of the motor a metre")
    ap.add_argument("--down", action="store_true", help="sweep: from the left end first")
    ap.add_argument("--aim", type=float, default=0.9, help="stand: the motor angle that goes straight, come to from the left")
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--rearm", action="store_true")
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--repo", default=str(Path.home() / "forklift"))
    ap.add_argument("--log-dir", default=str(Path.home() / "hwday_scripts" / "logs"))
    a = ap.parse_args()
    if a.kind == "back":
        if not 0.2 <= a.number <= 3.5:
            ap.error("back takes 0.2 to 3.5 m")
    elif a.kind == "sweep":
        if not 5.0 <= a.number <= 18.0 or not 1 <= a.legs <= 8 or not 5.0 <= a.per_m <= 25.0:
            ap.error("sweep: 5..18 deg, --legs 1..8, --per-m 5..25")
        if 2.0 * a.number / a.per_m > SWEEP_MOST_M - 0.8:
            ap.error(f"sweep: a leg of {2.0 * a.number / a.per_m:.1f} m is over {SWEEP_MOST_M - 0.8:.1f}: a larger --per-m")
    else:
        if a.number not in range(0 if a.kind == "stand" else 1, {"play": 7, "s8": 4, "zero": 2, "stand": 4}.get(a.kind, 5)):
            ap.error("no such run number")
        a.number = int(a.number)
    if not 1.0 <= a.read_s <= 60.0:
        ap.error("--read-s 1..60")
    if not -3.0 <= a.aim <= 5.0:
        ap.error("--aim -3..5")
    if not 3.0 <= a.pre <= 23.0:
        ap.error("--pre 3..23")
    if not 5.0 <= a.seconds <= 15.0 or not 0.0 <= a.still <= 60.0:
        ap.error("--seconds 5..15, --still 0..60")
    os.makedirs(a.log_dir, exist_ok=True)
    path = Path(a.log_dir) / f"{time.strftime('%Y%m%d_%H%M%S')}_{a.kind}_{a.number}_{os.getpid()}.jsonl"

    async def go():
        task = asyncio.current_task()
        for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            asyncio.get_running_loop().add_signal_handler(sig, task.cancel)
        with open(path, "x", encoding="utf-8", buffering=1) as log:
            return await main_async(a, log)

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
