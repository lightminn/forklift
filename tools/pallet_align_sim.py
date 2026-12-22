"""Route B (docs/plans/2026-12-22-pallet-align-insert.md): from the drive-to-spot's arrival (0.15 m / 8 deg promised)
to the forks in the bundled pallet on the camera alone, with the loose steering link of 2026-12-21 and with a repaired
one -- a CPU kinematic measurement before the align code exists.

Everything is in the pallet's frame: the face's centre at (0, 0), the way in along +x. The truck is
``goto_link_sim.Truck`` (the play-operator steering link, its table known to the client, the truth's link another one in
the ``link+`` / ``link-`` cases); its belief is the last look carried by the rear encoders' difference (curvature bias
``--enc``). A look (standing, ``LOOK_S``) gives the pallet's pose with a scatter that grows with the lens-face distance
and one constant error per run (the mount left untaught); it reads only inside the distances and angles below.

The loop: look; when the straight way in from here keeps ``GAP_GO`` beside the blades and the tips stand near enough,
go in; else plan (``plan_hybrid_astar``, Reeds-Shepp goal connection, the pallet an obstacle) to the stand
``STAND_TIP_M`` before the face with a straight end, follow it (``RearAxlePathTracker``), look again. It backs out when
the plan does. At most ``--rounds`` drives. The way in is ``open`` (insert_run.py's: the motor brought to 0, straight on)
or ``closed`` (the tracker along the pallet's centre line on the belief, straight on from the last look); both stop
``NEAR_TIP_M`` before the face for a last look, which may send the truck back to align.

The truth judges: ``touch`` when a blade's side meets its opening's wall (the walls and blades of the C fit).

    python tools/pallet_align_sim.py --out OUT.jsonl [--runs 20] [--case NAME ...]
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time
from dataclasses import dataclass, replace
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(REPO / "src"), str(REPO)]

from forklift_core.control.path_tracking import (  # noqa: E402
    RearAxlePathTracker,
    TrackerConfig,
)
from forklift_core.planning.geometry import (  # noqa: E402
    Bounds,
    FootprintCollisionChecker,
    Pose2D,
    Rectangle,
)
from forklift_core.planning.hybrid_astar import (  # noqa: E402
    PlannerConfig,
    plan_hybrid_astar,
)
from forklift_core.plant import steer_link as sl  # noqa: E402
from forklift_core.plant.steer_push import SteerPush  # noqa: E402
from tools import goto_link_sim as gl  # noqa: E402

AXLE_TIP, AXLE_LENS = 1.29, 0.959  # m, the rear axle to the tips and to the lens (tools/hwday/pallet_look.setup)
DEPTH, WIDTH, INSERT = 0.295, 0.455, 0.275  # m, the bundled pallet's 42 face and the tips' way in
SIDE_ROOM = 0.045  # m each side of a centred blade (the C fit's m_eff, estimated walls and nominal forks)
BLADE_AT = (0.095, -0.095)
STAND_TIP_M = 0.28  # the tips before the face at the stand: the lens at 0.61 m, the 2026-12-21 first stand
NEAR_TIP_M = 0.13  # insert_run.py near's stop, the lens at 0.46 m
GAP_GO, GAP_STOP = 0.015, 0.010  # m beside the blades: to start in from the stand; the look at NEAR_TIP_M (pallet_look)
STAND_MAX_TIP_M = 0.36  # the way in starts no farther than this
READ_M = (0.45, 1.75)  # lens to face
NEAR_LENS_M, FAR_LENS_M = 0.70, 1.30  # the truck day's own looks are nearer; the 2026-10-16 captures' 1.5 m farther
READ_YAW = math.radians(30.0)
READ_VIEW = math.tan(math.radians(25.0))  # the whole 0.455 m face inside the depth view (69 deg wide at the least)
V, V_BACK = 0.10, 0.10  # m/s, insert_run.py's
BRAKE = 0.135  # m/s2 on the straight legs: the 2026-12-21 way in rolled 36-39 mm on after its stop from 0.10 m/s
TODAY = Path(__file__).resolve().parents[1] / "docs/validation/2026-12-22-pallet-align/steer_link_sweep.yaml"
AGAIN_DEG = 1.0  # deg over 0.5 m: the three rolls' bends lie within this, or three more are rolled (six: 1.5 times)
TAPE_M = 0.010  # m at the tips, the rolls' mean: the encoders against the tape
LEARN_M = 0.10  # m of still rolls the table's straight angle weighs as much as (its 1 deg against the walk below)
FAR_PAD_M = 0.15  # m the pallet is planned larger by on every side after a far look (its scatter: 4 cm, 4 deg and worse)
ALIGN_CAP_K = 0.5  # 1/m, the plan's curvature at most (a repaired link)


@dataclass(frozen=True)
class Case:
    name: str
    link: str = "loose"  # loose | fixed
    gain: float = 0.0  # the truth's wheel angles against the client's table
    offset_deg: float = 0.0
    enc: float = 0.0  # 1/m, the encoders' constant curvature bias
    enc_gain: float = 0.15  # and in proportion (the 12-21 rolls against the gyro: under 0.0013 1/m near straight)
    way_in: str = "closed"  # open: the motor at 0; closed: followed to the near look, then straight on; held: followed
    # all the way in on the encoders' pose since the last look; table: the motor still at the table's straight angle,
    # always come to from the left; learned: that angle moved by what the still rolls turned by the encoders, by length
    today: bool = False  # the truth is the 2026-12-22 sweep's own table, the client's stays the 12-21 one
    before: bool = True  # learned: the three 0.5 m rolls of the plan's 4-3 before the first drive, and their verdict
    again_deg: float = 0.36  # deg of the wheel, 1 sigma: how differently it settles each time the standing motor comes
    # to an angle (2026-12-22 and 12-21 rolls at +-9 deg, three each)
    enc_walk_deg: float = 0.35  # deg per sqrt(m), the counts' turn against the gyro's on short rolls (encoder_short.py)
    rev_flip: bool = False  # the wheel swings to the play's other side when the truck starts backing (no data)
    lens0: float = 1.50  # m, the lens to the face at the drive-to-spot's goal
    side0: float = 0.15  # m, +- uniform
    yaw0_deg: float = 8.0  # +- uniform
    back_room: float = 1.5  # m of floor behind the starting rear axle
    side_room: float = 1.5  # m of floor each side of the pallet's centre line
    bias_m: float = 0.005  # the look's constant sideways error, 1 sigma
    bias_deg: float = 0.3
    rounds: int = 5
    watch: float | None = None  # m: on the way in, the room the encoders' pose leaves beside the blades 5 cm on goes
    # under this -- stand, back out the way it came, look and align again
    near: bool = True  # False: from the stand to the end without the look at the near stand
    near_looks: int = 1  # looks at the near stand, their mean taken
    gap_stop: float = GAP_STOP  # m beside the blades at the near look to go on in
    straights: tuple = (0.80, 0.60, 0.40, 0.20)  # m, the last straight before the stand: the first with a plan
    stick_deg: tuple = (1.1, 5.4)  # the standing motor stops this far short of its command (truck day, 28 of 29 moves)
    roll_stick: float = 0.25  # of it on rolling wheels (no data; 1.0 in the _roll_stick cases)
    push: bool = True  # the client commands past the angle by what the motor is short (steer_push.py)
    settle: bool = True  # stand while the motor is far from its command (goto_drive.SteerSettle)
    far_m: float = 0.04  # a far look's scatter, 1 sigma (2026-10-16 captures at 1.5 m: yaw -11 .. 0 deg)
    far_deg: float = 4.0
    far_read: float = 0.83  # a look at 1.3-1.75 m reads (5 of 6 windows)
    mid_read: float = 0.3  # and between 0.7 and 1.3 m
    read_side: float = 0.60  # m across the truck's axis: the map pick's window; pallet_look.judge's today is 0.30


def _grid():
    truths = {"": {}, "_link+": dict(gain=0.15, offset_deg=1.0), "_link-": dict(gain=-0.15, offset_deg=-1.0)}
    out = []
    for link in ("loose", "fixed"):
        for way in ("open", "table", "learned", "closed", "held"):
            for t, kw in truths.items():
                out.append(Case(f"{link}_{way}{t}", link=link, way_in=way, **kw))
                one = out[-1]
                out += [replace(one, name=f"{one.name}_nonear", near=False),
                        replace(one, name=f"{one.name}_nonear_watch15", near=False, watch=0.015),
                        replace(one, name=f"{one.name}_stop20", gap_stop=0.020),
                        replace(one, name=f"{one.name}_watch10", watch=0.010),
                        replace(one, name=f"{one.name}_stop20_watch15", gap_stop=0.020, watch=0.015),
                        replace(one, name=f"{one.name}_stop25_watch15_looks3", gap_stop=0.025, watch=0.015, near_looks=3)]
        base = Case("", link=link, way_in="learned", gain=-0.15, offset_deg=-1.0, gap_stop=0.020, watch=0.015)
        out += [replace(base, name=f"{link}_wide", side0=0.30, yaw0_deg=15.0),
                *[replace(base, name=f"{link}_enc_bias{e:+.3f}", enc=e) for e in (0.005, -0.005, 0.010, -0.010, 0.028, -0.028)],
                replace(base, name=f"{link}_lens1.2", lens0=1.20),
                replace(base, name=f"{link}_lens1.7", lens0=1.70),
                replace(base, name=f"{link}_back0.6", back_room=0.6),
                replace(base, name=f"{link}_side0.8", side_room=0.8),
                replace(base, name=f"{link}_bias2x", bias_m=0.010, bias_deg=0.6),
                replace(base, name=f"{link}_side_window0.3", read_side=0.30),
                replace(base, name=f"{link}_far_poor", far_m=0.08, far_deg=8.0, far_read=0.5),
                replace(base, name=f"{link}_no_settle", settle=False),
                replace(base, name=f"{link}_no_push", push=False),
                replace(base, name=f"{link}_roll_stick", roll_stick=1.0),
                replace(base, name=f"{link}_no_stick", stick_deg=(0.0, 0.0)),
                replace(base, name=f"{link}_short_straight", straights=(0.40, 0.20)),
                replace(base, name=f"{link}_enc_walk0.7", enc_walk_deg=0.7),
                replace(base, name=f"{link}_enc_walk0", enc_walk_deg=0.0),
                *[replace(base, name=f"{link}_again{a:g}", again_deg=a) for a in (0.0, 0.7, 1.0)],
                *[replace(base, name=f"{link}_again{a:g}_not_before", again_deg=a, before=False) for a in (0.7, 1.0)],
                replace(base, name=f"{link}_not_before", before=False),
                replace(base, name=f"{link}_not_before_link+", before=False, gain=0.15, offset_deg=1.0),
                replace(base, name=f"{link}_rev_flip", rev_flip=True)]
    day = Case("", way_in="learned", today=True, again_deg=0.42, gap_stop=0.020, watch=0.015)  # that sweep's repeat
    out += [replace(day, name=f"today_{w}", way_in=w) for w in ("open", "table", "learned", "closed", "held")]
    out += [replace(day, name=f"today_{n}", **kw) for n, kw in (
        ("learned_not_before", dict(before=False)), ("learned_10mm_only", dict(gap_stop=0.010, watch=None)),
        ("table_10mm_only", dict(way_in="table", gap_stop=0.010, watch=None)), ("wide", dict(side0=0.30, yaw0_deg=15.0)),
        ("again0", dict(again_deg=0.0)), ("again0.7", dict(again_deg=0.7)), ("bias2x", dict(bias_m=0.010, bias_deg=0.6)),
        ("side_window0.3", dict(read_side=0.30)), ("lens1.2", dict(lens0=1.20)), ("side0.8", dict(side_room=0.8)),
        ("back0.6", dict(back_room=0.6)), ("far_poor", dict(far_m=0.08, far_deg=8.0, far_read=0.5)),
        ("rev_flip", dict(rev_flip=True)), ("enc_walk0.7", dict(enc_walk_deg=0.7)), ("no_push", dict(push=False)))]
    held = replace(day, way_in="table")  # the measured straight angle, nothing learned; off: its wheel is off by so much
    out += [replace(held, name=f"todayt_{n}", **kw) for n, kw in (
        *((f"off{o:+g}", dict(offset_deg=o)) for o in (-1.5, -1.0, -0.5, 0.5, 1.0, 1.5)),
        ("again0", dict(again_deg=0.0)), ("again0.7", dict(again_deg=0.7)), ("again1", dict(again_deg=1.0)),
        ("20mm_only", dict(watch=None)), ("watch_only", dict(near=False)),
        ("wide", dict(side0=0.30, yaw0_deg=15.0)), ("bias2x", dict(bias_m=0.010, bias_deg=0.6)), ("side_window0.3", dict(read_side=0.30)),
        ("lens1.2", dict(lens0=1.20)), ("lens1.7", dict(lens0=1.70)), ("side0.8", dict(side_room=0.8)), ("back0.6", dict(back_room=0.6)),
        ("far_poor", dict(far_m=0.08, far_deg=8.0, far_read=0.5)), ("rev_flip", dict(rev_flip=True)), ("enc_walk0.7", dict(enc_walk_deg=0.7)),
        ("enc+0.028", dict(enc=0.028)), ("enc-0.028", dict(enc=-0.028)), ("roll_stick", dict(roll_stick=1.0)), ("no_push", dict(push=False)))]
    return {c.name: c for c in out}


CASES = _grid()


def link_of(kind: str) -> sl.SteerLink:
    """The client's table: the measured loose one, or a repaired one (the wheel within +-0.5 deg of the motor)."""
    if kind == "loose":
        return sl.load()
    q = np.radians([-30.0, 30.0])
    play = math.radians(0.5)
    return sl.SteerLink(np.column_stack((q, q - play)), np.column_stack((q, q + play)),
                        {b: (float(q[0]), float(q[1])) for b in ("up", "down")})


def tip_gap(x: float, y: float, yaw: float) -> float | None:
    """The truth: the least room beside either blade over the part of it behind the face; None: not in yet."""
    c, s = math.cos(yaw), math.sin(yaw)
    room = None
    for at in BLADE_AT:
        tx, ty = x + AXLE_TIP * c - at * s, y + AXLE_TIP * s + at * c
        if tx <= 0.0:
            continue
        for px in (0.0, min(tx, DEPTH)):  # the blade's centre line at the face and at its tip
            py = ty - (tx - px) * math.tan(yaw)
            r = SIDE_ROOM - abs(py - at)
            room = r if room is None else min(room, r)
    return room


def way_in_gap(p) -> float:
    """The room a straight way in from ``p`` along its own heading would leave (fork_trial.insert_gap_m's rule)."""
    off = p[1] - p[0] * math.tan(p[2])  # where the centre line crosses the face
    return SIDE_ROOM - abs(off) - math.tan(abs(p[2])) * INSERT


class Run:
    def __init__(self, case: Case, seed: int):
        self.c, self.rng, self.noise = case, np.random.default_rng(seed), np.random.default_rng((seed, 1))
        link = link_of(case.link)
        g = gl.Case(case.name, q_max_deg=30.0, enc_bias=case.enc, enc_gain=case.enc_gain, link_gain_err=case.gain,
                    link_offset_deg=case.offset_deg)
        self.truth = sl.load(TODAY) if case.today else link
        lens = case.lens0 + self.rng.uniform(-case.side0, case.side0)
        self.truck = gl.Truck(link, g, -(lens + AXLE_LENS), self.rng.uniform(-case.side0, case.side0),
                              math.radians(self.rng.uniform(-case.yaw0_deg, case.yaw0_deg)))
        self.start = (self.truck.x, self.truck.y, self.truck.yaw)
        self.truck.believed = [-(case.lens0 + AXLE_LENS), 0.0, 0.0]  # before a look: where the drive was to end
        self.bias = (self.rng.normal(0, case.bias_m), math.radians(self.rng.normal(0, case.bias_deg)))
        x0 = -(case.lens0 + AXLE_LENS)
        self.bounds = Bounds(x0 - case.back_room - 0.17, DEPTH + 0.5, -case.side_room, case.side_room)
        self.pallet = [Rectangle(DEPTH / 2, 0.0, DEPTH, WIDTH, 0.0)]
        self.beside = FootprintCollisionChecker(self.pallet, gl.FOOTPRINT, Bounds(-20.0, 20.0, -20.0, 20.0))
        self.k = min(ALIGN_CAP_K, self.truck.achievable_k())
        self.push, self.stick, self.dir, self.v_cmd = SteerPush(), 0.0, 0, 0.0
        self.q0 = sl.inverse(self.truck.link.down, 0.0)  # the table's own straight from the left, until a roll says
        self.sure = False  # the last look that read was the sure reader's (near); a far one's is a rough place only
        self.least: float | None = None  # m, the least room the belief had on this way in
        self.down = False
        self.still_m = 0.0  # of still rolls learned from
        self.t = self.driven = self.back = 0.0
        self.worst: float | None = None
        self.log: list = []

    def motor(self, want: float) -> float:
        """The motor's own target this tick for the angle the client wants: the client's push (steer_push.py), and the
        friction that stops the motor short of its command, less of it on rolling wheels."""
        p, c = self.truck, self.c
        rolling = abs(p.v) > 0.02
        e = (self.push.step(self.t, want, p.q, rolling or self.v_cmd != 0.0) if c.push else want) - p.q
        way = (e > 0) - (e < 0)
        if way != self.dir:  # a new way round draws a new friction
            self.dir, self.stick = way, math.radians(self.rng.uniform(*c.stick_deg))
        return p.q + way * max(0.0, abs(e) - self.stick * (c.roll_stick if rolling else 1.0))

    def tick(self, v, q, brake=False):
        self.v_cmd, was = v, self.truck.v
        if brake:
            v = was + max(-BRAKE * gl.DT, min(BRAKE * gl.DT, v - was))
        if self.c.rev_flip and v < 0.0 <= was:
            self.truck.wheel = self.truck.truth_link.branch(0, self.truck.q)
        ds = self.truck.step(v, self.motor(q))
        self.truck.believed[2] += math.radians(self.c.enc_walk_deg) * math.sqrt(ds) * self.noise.standard_normal()
        self.t += gl.DT
        self.driven += abs(self.truck.v) * gl.DT
        self.back += max(0.0, -self.truck.v) * gl.DT
        room = tip_gap(self.truck.x, self.truck.y, self.truck.yaw)
        # past the face's line beside the pallet is no way in: only where the truck's outline is over the pallet
        if room is not None and not self.beside.free((self.truck.x, self.truck.y, self.truck.yaw)):
            self.worst = room if self.worst is None else min(self.worst, room)

    def touched(self):
        return self.worst is not None and self.worst < 0.0

    def stop(self, brake=False):
        while abs(self.truck.v) > 1e-3:
            self.tick(0.0, self.truck.q, brake)

    def straight(self):
        """The motor to the learned straight angle, from the left: from past the play, by the client's own table."""
        link = self.truck.link
        past = 4.0
        for _ in range(3):
            self.steer(self.q0 + math.radians(past))
            self.steer(self.q0, tol=0.7)
            self.down = abs(self.truck.wheel_est - link.branch(1, self.truck.q)) < math.radians(0.1)
            if self.down:
                break
            past += 3.0

    def before(self) -> str | None:
        """The truck day's straight 0.5 m rolls (plan 4-3), each come to otherwise, all at one motor angle: their bends
        near enough to each other and the tape at the tips (the truth) near the encoders give the learned angle's
        start; None then, else why the insertion is not tried."""
        p, turns, off = self.truck, [], []
        for q in (10.0, -10.0, 0.0, 10.0, -10.0, 0.0):
            keep = (p.x, p.y, p.yaw, list(p.believed))
            p.x, p.y, p.yaw, p.believed = -10.0, 0.0, 0.0, [-10.0, 0.0, 0.0]
            self.steer(math.radians(q))
            self.straight()
            hold, self.rolled = p.q, 0.0
            while self.rolled + p.v ** 2 / (2 * BRAKE) < 0.5:
                self.tick(V, hold, True)
                self.rolled += p.v * gl.DT
            self.stop(True)
            turns.append(p.believed[2] / (p.believed[0] + 10.0))
            off.append(p.believed[1] + AXLE_TIP * math.sin(p.believed[2]) - p.y - AXLE_TIP * math.sin(p.yaw))
            p.x, p.y, p.yaw, p.believed = keep
            if not self.down:
                return "play"
            if len(turns) == 3 and math.degrees(np.ptp(turns)) * 0.5 <= AGAIN_DEG:
                break
        self.t = self.driven = self.back = 0.0
        self.again = round(math.degrees(float(np.ptp(turns))) * 0.5, 2)
        if self.again > (AGAIN_DEG if len(turns) == 3 else 1.5 * AGAIN_DEG):
            return "not_again"
        if abs(np.mean(off)) > TAPE_M:
            return "tape"
        self.learn(0.5 * len(turns), 0.5 * len(turns) * float(np.mean(turns)))
        return None

    def learn(self, gone, turned):
        """After a roll of ``gone`` m with the motor still: the encoders' turn over it, taken back to a motor angle by the
        client's table's slope there (come to from the left), weighed by its length against the rolls before it."""
        if self.c.way_in == "learned" and gone >= 0.10 and self.down:
            link, q = self.truck.link, self.truck.q
            slope = (link.branch(1, q + 0.02) - link.branch(1, q - 0.02)) / 0.04
            straight = q - math.atan(turned / gone * gl.WHEELBASE_M) / slope
            self.still_m += gone
            self.q0 += (straight - self.q0) * gone / (self.still_m + LEARN_M)
            self.q0 = max(-math.radians(6.0), min(math.radians(6.0), self.q0))

    def steer(self, q, tol=1.0):
        self.push = SteerPush()  # a new leg's
        self.truck.truth_link = gl.perturbed(self.truth, self.c.gain, self.c.offset_deg + self.noise.normal(0, self.c.again_deg))
        for _ in range(int(20.0 / gl.DT)):
            self.tick(0.0, q)
            if abs(self.truck.q - q) < math.radians(tol) or self.push.as_is:
                break

    def look(self) -> bool:
        """The belief set from the camera; False: the pallet is not read from here."""
        c = self.c
        self.t += gl.LOOK_S + 5.0  # 12-21: about 5 s to judge a look on the Jetson
        p = self.truck
        lens = -(p.x + AXLE_LENS * math.cos(p.yaw))
        cy = p.y + AXLE_LENS * math.sin(p.yaw)
        side = (cy * math.cos(p.yaw) + lens * math.sin(p.yaw))  # the face's centre across the truck's axis
        p_read = 0.95 if lens <= NEAR_LENS_M else c.mid_read if lens < FAR_LENS_M else c.far_read
        ok = self.rng.random() < p_read and READ_M[0] <= lens <= READ_M[1] and abs(p.yaw) <= READ_YAW and abs(side) <= min(c.read_side, READ_VIEW * lens)
        if ok:
            near = self.sure = lens <= NEAR_LENS_M
            sy, sx, sw = (0.003, 0.003, 0.3) if near else (c.far_m, c.far_m, c.far_deg)
            # the look measures the pallet from the lens: its yaw error turns the truck about the face's centre
            w = self.bias[1] + math.radians(self.rng.normal(0, sw))
            r, a = math.hypot(p.x, p.y), math.atan2(p.y, p.x)
            p.believed = [r * math.cos(a + w) + self.rng.normal(0, sx),
                          r * math.sin(a + w) + self.bias[0] + self.rng.normal(0, sy), gl.wrap(p.yaw + w)]
        self.log.append({"lens": round(lens, 3), "read": ok, "true": [round(p.x, 3), round(p.y, 4), round(math.degrees(p.yaw), 2)],
                         "seen_gap_mm": round(way_in_gap(p.believed) * 1e3, 1), "true_gap_mm": round(way_in_gap((p.x, p.y, p.yaw)) * 1e3, 1)})
        return ok

    def follow(self, poses, dirs, kappas, speed, watch=False) -> str:
        p = self.truck
        tracker = RearAxlePathTracker(poses, dirs, kappas, TrackerConfig(
            cruise_speed_mps=speed, max_curvature_inv_m=self.k, max_acceleration_mps2=gl.ACCEL, lookahead_m=0.28,
            position_tolerance_m=0.03, yaw_tolerance_rad=0.10, cusp_position_tolerance_m=0.10, cusp_yaw_tolerance_rad=0.10,
            cusp_brake_window_m=0.008, cusp_heading_pending_rad=0.20, overshoot_tolerance_m=0.05, stop_speed_mps=0.012,
            max_cross_track_error_m=0.5, max_reverse_speed_mps=V_BACK))
        self.steer(p.motor_for(float(kappas[1] if len(kappas) > 1 else 0.0)))
        t0, still, holding = self.t, 0.0, False
        while self.t - t0 < 120.0 and not self.touched():
            if watch and self.closing():
                self.stop()
                return "closing"
            cmd = tracker.update(np.array(p.believed), p.v, gl.DT)
            if cmd.status in ("arrived", "failed"):
                self.stop()
                return cmd.status
            if cmd.cusp_pending and abs(p.v) < 0.012:
                if not tracker.release_cusp(True):
                    return "cusp"
                continue
            q = p.motor_for(cmd.curvature_inv_m)
            off = abs(q - p.q)
            holding = self.c.settle and off > math.radians(3.0 if holding else 6.0) and not self.push.as_is  # goto_drive.SteerSettle
            # the tracker standing short of its tolerance never moves again: the leg is over, look again
            still = still + gl.DT if abs(cmd.speed_mps) < 1e-3 and abs(p.v) < 1e-3 else 0.0
            if still > 1.0:
                return "short"
            self.tick(0.0 if holding else cmd.speed_mps, q)
        self.stop()
        return "time"

    def align(self) -> str:
        """One planned drive to the stand, the straight before it as long as a plan is found for."""
        cfg = PlannerConfig(curvature_limit_inv_m=0.84 * self.k, clearance_m=0.08, max_expansions=20000,
                            primitive_length_m=0.3, obstacle_heuristic_resolution_m=0.2, goal_connection="reeds_shepp",
                            yaw_resolution_rad=math.radians(5.0))
        stand = -(STAND_TIP_M + AXLE_TIP)
        why, pad = "no_path", 0.0 if self.sure else FAR_PAD_M
        pallet = [Rectangle(DEPTH / 2, 0.0, DEPTH + 2 * pad, WIDTH + 2 * pad, 0.0)]
        for straight in self.c.straights:
            plan = plan_hybrid_astar(Pose2D(*self.truck.believed), Pose2D(stand - straight, 0.0, 0.0), pallet,
                                     gl.FOOTPRINT, self.bounds, cfg, deadline=time.monotonic() + 20.0)
            if not plan.success:
                why = f"no_path:{plan.status}"
                continue
            n = max(2, int(round(straight / 0.05)) + 1)
            tail = [(x, 0.0, 0.0) for x in np.linspace(stand - straight, stand, n)[1:]]
            poses = np.vstack([np.asarray(plan.poses, float), tail])
            dirs = np.concatenate([np.asarray(plan.directions), np.ones(n - 1, int)])
            return self.follow(poses, dirs, np.concatenate([np.asarray(plan.curvatures_inv_m), np.zeros(n - 1)]), V)
        return why

    def go_in(self, tip_goal: float) -> str:
        """Straight on until the believed tips stand ``tip_goal`` before the face (negative: behind it)."""
        p = self.truck
        x1 = -(tip_goal + AXLE_TIP)
        if self.c.way_in == "held" or self.c.way_in == "closed" and tip_goal > 0.0:
            xs = np.linspace(min(p.believed[0], x1 - 0.05), x1, 20)
            return self.follow(np.column_stack((xs, np.zeros((20, 2)))), np.ones(20, int), np.zeros(20), V, watch=True)
        if self.c.way_in in ("learned", "table"):
            self.straight()
            if not self.down:
                return "play"
        else:
            self.steer(0.0 if self.c.way_in == "open" else p.motor_for(0.0))  # inside nothing steers any more
        q, yaw0, self.rolled, self.least = p.q, p.believed[2], 0.0, None  # held where the motor stands
        how = "arrived"
        while p.believed[0] + p.v ** 2 / (2 * BRAKE) < x1 and not self.touched():
            if self.closing(yaw0):
                how = "closing"
                break
            self.tick(V, q, True)
            self.rolled += p.v * gl.DT
            room = tip_gap(*p.believed)
            if room is not None:
                self.least = room if self.least is None else min(self.least, room)
        going = self.driven
        self.stop(True)
        self.rolled += self.driven - going
        self.learn(self.rolled, gl.wrap(p.believed[2] - yaw0))
        return how

    def closing(self, yaw0=None) -> bool:
        """The way in is to be left: the blades 5 cm on (the stop's own way is 3.7), turning on as they have since the
        roll began at ``yaw0``, have under ``watch`` beside them."""
        if self.c.watch is None:
            return False
        x, y, w = self.truck.believed
        k = gl.wrap(w - yaw0) / self.rolled if yaw0 is not None and self.rolled > 0.10 else 0.0
        room = tip_gap(x + 0.05 * math.cos(w), y + 0.05 * math.sin(w), w + 0.05 * k)
        return room is not None and room < self.c.watch

    def back_out(self) -> bool:
        """Back the way it came, the motor left where it stands, to the stand; False: the pose the encoders give 5 cm on
        leaves 5 mm less than the way in did, stopped there for a person."""
        p, q = self.truck, self.truck.q
        yaw0, gone = p.believed[2], 0.0
        while p.believed[0] - p.v ** 2 / (2 * BRAKE) > -(STAND_TIP_M + AXLE_TIP) and not self.touched():
            x, y, w = p.believed
            k = gl.wrap(w - yaw0) / gone if gone > 0.10 else 0.0
            on = [tip_gap(x - d * math.cos(w), y - d * math.sin(w), w + d * k) for d in (0.0, 0.025, 0.05)]
            room = min((r for r in on if r is not None), default=None)  # the tips leave the pocket on the way: up to there
            if self.least is not None and room is not None and room < self.least - 0.005:
                self.stop(True)
                return False
            self.tick(-V, q, True)
            gone += abs(p.v) * gl.DT
        self.stop(True)
        return True

    def shift(self, m: float):
        """Straight on (+) or back (-) to be read from elsewhere."""
        gone, v = self.driven, math.copysign(V, m)
        self.steer(0.0)
        while self.driven - gone + self.truck.v ** 2 / (2 * BRAKE) < abs(m) and self.truck.believed[0] > self.bounds.x_min_m + 0.25 and not self.touched():
            self.tick(v, 0.0, True)
        self.stop(True)

    def go(self) -> dict:
        self.again = None
        end = self.before() if self.c.way_in == "learned" and self.c.before else None
        if end:
            return {"end": end, "drives": 0, "looks": 0, "blind": 0, "outs": 0, "t_s": 0.0, "driven_m": 0.0, "back_m": 0.0, "tips_in_m": 0.0,
                    "worst_gap_mm": None, "plans": [], "start": [], "log": [], "again_deg": self.again}
        end, drives, blind, plans, outs, missed, read = None, 0, 0, [], 0, 0, False
        while end is None:
            if not self.look():
                blind, missed = blind + 1, missed + 1
                if missed > (6 if read else 3):
                    end = "not_read"
                elif missed % 2 == 0:  # twice in a row: 0.2 m nearer when far off (never read: once), else 0.3 m back
                    self.shift(0.20 if -self.truck.believed[0] - AXLE_LENS > 1.0 else -0.30)
                    end = "touch" if self.touched() else None
                continue
            read, missed = True, 0
            p = self.truck.believed
            tip = -(p[0] + AXLE_TIP * math.cos(p[2]))
            gap = way_in_gap(p)
            if tip <= NEAR_TIP_M + 0.05 and self.c.near_looks > 1:
                seen = [list(p)]
                for _ in range(self.c.near_looks - 1):
                    if self.look():
                        seen.append(list(self.truck.believed))
                p = self.truck.believed = list(np.mean(seen, 0))
                gap = way_in_gap(p)
            if self.sure and tip <= STAND_MAX_TIP_M and gap >= (self.c.gap_stop if tip <= NEAR_TIP_M + 0.05 else GAP_GO):
                deep = tip <= NEAR_TIP_M + 0.05 or not self.c.near
                how = self.go_in(-INSERT if deep else NEAR_TIP_M)
                if how == "closing":
                    outs += 1
                    if not self.touched() and not self.back_out():
                        end = "person"
                    if end is None and outs > self.c.rounds:
                        end = "rounds"
                if self.touched():
                    end = "touch"
                elif how == "play":
                    end = "person"
                elif how == "closing":
                    pass
                elif deep:
                    end = "in" if self.truck.believed[0] + AXLE_TIP >= INSERT - 0.03 else f"short:{how}"
                continue
            if drives >= self.c.rounds:
                end = "rounds"
                break
            drives += 1
            plans.append(self.align())
            if self.touched():
                end = "touch"
            elif plans[-1].startswith("no_path"):
                end = plans[-1]
        depth = self.truck.x + AXLE_TIP * math.cos(self.truck.yaw)
        return {"end": end, "drives": drives, "looks": len(self.log), "blind": blind, "outs": outs, "t_s": round(self.t, 1),
                "driven_m": round(self.driven, 2), "back_m": round(self.back, 2), "tips_in_m": round(depth, 3),
                "worst_gap_mm": None if self.worst is None else round(self.worst * 1e3, 1), "plans": plans,
                "start": [round(v, 3) for v in self.start], "log": self.log, "again_deg": self.again}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--runs", type=int, default=20)
    ap.add_argument("--jobs", type=int, default=1)
    ap.add_argument("--case", action="append", choices=sorted(CASES))
    a = ap.parse_args(argv)
    work = [(n, s) for n in (a.case or list(CASES)) for s in range(a.runs)]
    from concurrent.futures import ProcessPoolExecutor

    a.out.parent.mkdir(parents=True, exist_ok=True)
    rows = []
    with a.out.open("w") as f, ProcessPoolExecutor(a.jobs) as pool:
        for r in pool.map(_one, work):
            rows.append(r)
            f.write(json.dumps(r) + "\n")
            f.flush()
    for n in a.case or list(CASES):
        mine = [r for r in rows if r["case"] == n]
        ins = [r for r in mine if r["end"] == "in"]
        ends = {e: sum(r["end"] == e for r in mine) for e in sorted({r["end"] for r in mine})}
        med = lambda k: round(float(np.median([r[k] for r in ins])), 2) if ins else None  # noqa: E731, B023
        print(f"{n:24s} in {len(ins)}/{len(mine)} {ends} drives {med('drives')} (max {max(r['drives'] for r in mine)}) looks "
              f"{med('looks')} backed out {sum(r['outs'] for r in mine)} in {sum(r['outs'] > 0 for r in mine)} runs t {med('t_s')} s back {med('back_m')} m worst gap min "
              f"{min((r['worst_gap_mm'] for r in ins if r['worst_gap_mm'] is not None), default=None)} mm", flush=True)
    return 0


def _one(task):
    name, seed = task
    return {"case": name, "seed": seed, **Run(CASES[name], seed).go()}


if __name__ == "__main__":
    sys.exit(main())
