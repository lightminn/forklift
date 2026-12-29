"""Route B (docs/plans/2026-12-22-pallet-align-insert.md): from the drive-to-spot's arrival (0.15 m / 8 deg promised)
to the forks in the bundled pallet on the camera alone, with the loose steering link of 2026-12-21 and with a repaired
one -- a CPU kinematic measurement before the align code exists.

Everything is in the pallet's frame: the face's centre at (0, 0), the way in along +x. The truck is
``goto_link_sim.Truck`` (the play-operator steering link, its table known to the client, the truth's link another one in
the ``link+`` / ``link-`` cases); its belief is the last look carried by the rear encoders' difference (curvature bias
``--enc``). What to do next, the gates, the plan and the watches are the truck's own (``survey/pallet_align.py``). A look (standing, ``LOOK_S``) gives the pallet's pose with a scatter that grows with the lens-face distance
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
from dataclasses import dataclass, replace
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(REPO / "src"), str(REPO)]

from forklift_core.planning.geometry import (  # noqa: E402
    Bounds,
    FootprintCollisionChecker,
    Rectangle,
)
from forklift_core.plant import steer_link as sl  # noqa: E402
from forklift_core.plant.steer_push import SteerPush  # noqa: E402
from forklift_core.survey import pallet_align as pa  # noqa: E402
from forklift_core.survey import short_strokes as ss  # noqa: E402
from tools import goto_link_sim as gl  # noqa: E402

SHAPE = pa.Shape()
AXLE_TIP, AXLE_LENS, DEPTH, WIDTH = SHAPE.axle_tip, SHAPE.axle_lens, SHAPE.depth, SHAPE.width
tip_gap, way_in_gap = SHAPE.room, SHAPE.way_in_gap
READ_M = (0.45, 1.75)  # lens to face
NEAR_LENS_M, FAR_LENS_M = 0.70, 1.30  # the truck day's own looks are nearer; the 2026-10-16 captures' 1.5 m farther
READ_YAW = math.radians(30.0)
READ_VIEW = math.tan(math.radians(25.0))  # the whole 0.455 m face inside the depth view (69 deg wide at the least)
V, V_BACK = 0.10, 0.10  # m/s, insert_run.py's
BRAKE = 0.135  # m/s2 on the straight legs: the 2026-12-21 way in rolled 36-39 mm on after its stop from 0.10 m/s
TODAY = Path(__file__).resolve().parents[1] / "docs/validation/2026-12-22-pallet-align/steer_link_sweep.yaml"
AGAIN_DEG = 1.0  # deg over 0.5 m: the three rolls' bends lie within this, or three more are rolled (six: 1.5 times)
TAPE_M = 0.010  # m at the tips, the rolls' mean: the encoders against the tape
SHALLOW_M = 0.03  # tools/hwday/pallet_go.py's
FLOW_JUDGED_M = 0.10  # the tips before the face where a drive with no stand is judged: a read late by 3 cm and a stop of 3.7 cm before it
LEARN_M = 0.10  # m of still rolls the table's straight angle weighs as much as (its 1 deg against the walk below)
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
    gap_stop: float = 0.010  # m beside the blades at the near look to go on in
    straights: tuple = pa.STRAIGHTS_M  # m, the last straight before the stand: the first with a plan
    stick_deg: tuple = (1.1, 5.4)  # the standing motor stops this far short of its command (truck day, 28 of 29 moves)
    roll_stick: float = 0.25  # of it on rolling wheels (no data; 1.0 in the _roll_stick cases)
    push: bool = True  # the client commands past the angle by what the motor is short (steer_push.py)
    settle: bool = True  # stand while the motor is far from its command (goto_drive.SteerSettle)
    far_m: float = 0.04  # a far look's scatter, 1 sigma (2026-10-16 captures at 1.5 m: yaw -11 .. 0 deg)
    far_deg: float = 4.0
    far_read: float = 0.83  # a look at 1.3-1.75 m reads (5 of 6 windows)
    mid_read: float = 0.3  # and between 0.7 and 1.3 m
    fast: float = pa.FAST_MPS  # m/s of the drive to line up
    look_s: float = gl.LOOK_S + 5.0  # 12-21: about 5 s to judge a look on the Jetson; 2.1 to 3.0 s a look in all on 2026-12-29
    short: dict | None = None  # lined up by short strokes: short_strokes.line_up's room
    eye: str = ""  # the deck read on the way in (perception/deck_tracking.py): watch: the gap watch by it; steer: the way in into the
    # pockets steered by it; both; read: read only; "": as the truck does today
    eye_fps: float = 5.0
    eye_late_s: float = 0.3  # a read's age when it is there (15 ms a read on the laptop; the Jetson's not timed)
    eye_till_m: float = 0.16  # the lens to the face: nearer, too little of the sides is in the picture (0.157 m on the 2026-12-21 way in)
    eye_from_m: float = 0.61  # and from here on: farther out the deck's rear edge is not told from its top (2026-12-22 at 1.1 m)
    flow: str = ""  # where the truck still stands: "": the stand and the near stand, as today; once: the stand only, the near stand's look taken by the reads as it rolls (none: it stands there); none: neither --
    # from the drive to line up straight on into the pockets while the room by the camera is enough (else it stands and looks)
    eye_m: tuple = (0.002, 0.001)  # at the tips, 1 sigma: against the standing looks for a whole way in; frame to frame
    eye_deg: tuple = (0.5, 0.2)
    eye_fault: str = ""  # jump: one read in each way in 4 cm and 6 deg off; cut: none for 0.5 s; gone: none any more from 5 cm in; blind: never one
    # jump2, jump3, jump4: so many in a row, all off the same way; first2, first3: the way in's first ones
    eye_n: int = 7  # the reads the middle is taken of
    eye_x_m: float = 0.010  # the distance, 1 sigma: 24 to 27 mm short of the standing looks' at 0.61 m, taken as known
    near_m: float = 0.003  # a sure look's scatter, 1 sigma
    near_deg: float = 0.3
    free: float = V  # m/s of the ways on to look again
    aim: bool = False  # those ways bent so that the blades point into the pockets (pa.Loop.bend)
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
                *[replace(base, name=f"{link}_{n}", lens0=0.68, side0=0.07, yaw0_deg=5.0, back_room=back - 0.17 - 0.68 - AXLE_LENS, short=room)
                  for n, back, room in (("aisle1.98", 1.98, {"back_m": 1.98, **ss.AISLE}),
                                        ("trailer1.35", 4.2, {"back_m": 4.2, "sides": (0.43, 0.92), **ss.BESIDE}))],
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
    # the deck read on the way in; enc: the wheels' turn as counted on the truck day's own way in (1.5 to 2.6 times the far wall's)
    held = replace(held, gap_stop=pa.GAP_NEAR_M, watch=pa.GAP_WATCH_M)  # the round tool's own two
    eyes = [("", {}), *((f"_{e}", dict(eye=e)) for e in ("watch", "steer", "both"))]
    for n, kw in (("", {}), ("off+1", dict(offset_deg=1.0)), ("off+1.5", dict(offset_deg=1.5)), ("off-1.5", dict(offset_deg=-1.5)),
                  ("enc0.6", dict(enc_gain=0.6)), ("enc0.6_off+1", dict(enc_gain=0.6, offset_deg=1.0)), ("enc_walk0.7", dict(enc_walk_deg=0.7)),
                  ("bias2x", dict(bias_m=0.010, bias_deg=0.6))):
        out += [replace(held, name=f"eye_{n}{e}", **kw, **ekw) for e, ekw in eyes]
        out += [replace(held, name=f"eye_{n}_flow_{f}", eye="both", flow=f, **kw) for f in ("once", "none")]
    for n, kw in (("", {}), ("off+1.5", dict(offset_deg=1.5)), ("off-1.5", dict(offset_deg=-1.5)), ("enc0.6", dict(enc_gain=0.6))):
        out += [replace(held, name=f"eye_{n}_flow_once_held", eye="read", flow="once", **kw)]  # the near stand gone, the steering held as today
        for f in ("jump", "cut", "gone", "blind"):
            out += [replace(held, name=f"eye_{n}{e}_{f}", eye_fault=f, **kw, **ekw) for e, ekw in
                    (("_both", dict(eye="both")), ("_flow_once", dict(eye="both", flow="once")), ("_flow_once_held", dict(eye="read", flow="once")))]
    for n, kw in (("", {}), ("off+1.5", dict(offset_deg=1.5)), ("off-1.5", dict(offset_deg=-1.5)), ("enc0.6", dict(enc_gain=0.6))):
        for e, flow in (("both", ""), ("flow_once", "once")):
            out += [replace(held, name=f"wrong_{n}_{e}_of{m}{f and '_' + f}", eye="both", flow=flow, eye_n=m, eye_fault=f, **kw)
                    for m in (3, 5, 7) for f in ("", "jump", "jump2", "jump3", "jump4", "first2", "first3")]
    # the round made faster (2026-12-29): the near stand gone with the steering held, and the drive to line up at other speeds
    for n, kw in (("", {}), *((f"off{o:+g}", dict(offset_deg=o)) for o in (-1.5, -1.0, -0.5, 0.5, 1.0, 1.5)), ("enc0.6", dict(enc_gain=0.6)),
                  ("enc_walk0.7", dict(enc_walk_deg=0.7)), ("bias2x", dict(bias_m=0.010, bias_deg=0.6)), ("wide", dict(side0=0.30, yaw0_deg=15.0))):
        for way, ekw in (("stand", dict(eye="read")), ("held", dict(eye="read", flow="once"))):
            out += [replace(held, name=f"fast_{n}_{way}_{f:g}", fast=f, **kw, **ekw) for f in (0.18, 0.25, 0.30)]
    # the truck's own looks of 2026-12-28 and 29: from one to the next where its line meets the pallet moved by 5 mm (sure) and 16 mm (far), the
    # face's angle by 1 and 1.5 deg; the drive over the map ended 1.0 m off, up to 9 cm and 5 deg beside the pallet's line
    seen = dict(near_m=0.003, near_deg=0.7, far_m=0.016, far_deg=1.5, mid_read=0.95, look_s=2.5, free=0.20, eye="read", flow="once",
                lens0=1.0, side0=0.08, yaw0_deg=4.0, bias_deg=0.5, rounds=8)
    for n, kw in (("", {}), *((f"off{o:+g}", dict(offset_deg=o)) for o in (-1.5, -1.0, -0.5, 0.5, 1.0, 1.5)), ("enc0.6", dict(enc_gain=0.6)),
                  ("enc_walk0.7", dict(enc_walk_deg=0.7)), ("bias2x", dict(bias_m=0.010, bias_deg=1.0)), ("wide", dict(side0=0.20, yaw0_deg=10.0)),
                  ("straight", dict(side0=0.03, yaw0_deg=1.5)), ("deg2x", dict(near_deg=1.4, far_deg=3.0))):
        out += [replace(held, name=f"truck_{n}_{w}", aim=w == "aim", **{**seen, **kw}) for w in ("line", "aim")]
    poor = dict(enc_gain=0.6, eye_m=(0.004, 0.002), eye_deg=(1.0, 0.4), eye_late_s=0.8)
    out += [replace(held, name=f"wrong_poor_{e}_of{m}{f and '_' + f}", eye="both", flow=flow, eye_n=m, eye_fault=f, **poor)
            for e, flow in (("both", ""), ("flow_once", "once")) for m in (3, 7) for f in ("", "jump2", "jump3")]
    out += [replace(held, name=f"eye_poor{e}", **poor, **ekw) for e, ekw in (*eyes[1:], *((f"_flow_{f}", dict(eye="both", flow=f)) for f in ("once", "none")))]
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


class Run:
    def __init__(self, case: Case, seed: int):
        self.c, self.rng, self.noise = case, np.random.default_rng(seed), np.random.default_rng((seed, 1))
        self.lens_rng = np.random.default_rng((seed, 2))  # the camera's on the way in: the truck's own errors stay the same with it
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
        self.watch = pa.WayIn(SHAPE, None)
        self.down = False
        self.still_m = 0.0  # of still rolls learned from
        self.t = self.driven = self.back = 0.0
        self.worst: float | None = None
        self.eye, self.eye_job, self.eye_at = None, None, -math.inf  # the truck by the camera on the way in; a read under way
        self.bent = None  # 1/m: the bend a steered way in came in by
        self.wrong: list = []
        self.sight, self.looking = pa.Sight(AXLE_TIP, self.c.eye_n), False  # its reads; they are taken while the steering is set too
        self.eye_off = (self.lens_rng.normal(0, case.eye_m[0]), math.radians(self.lens_rng.normal(0, case.eye_deg[0])), self.lens_rng.normal(0, case.eye_x_m)) if case.eye else None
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
        room = tip_gap((self.truck.x, self.truck.y, self.truck.yaw))
        # past the face's line beside the pallet is no way in: only where the truck's outline is over the pallet
        if room is not None and not self.beside.free((self.truck.x, self.truck.y, self.truck.yaw)):
            self.worst = room if self.worst is None else min(self.worst, room)

    def see(self):
        """The camera on the way in, once a tick: its last read carried on by the wheels. The distance stays the wheels'."""
        p, c = self.truck, self.c
        if not c.eye:
            return
        now, was = tuple(p.believed), self.wheels
        self.wheels = now
        self.sight.rolled(was, now)
        if self.eye_job is not None and self.t >= self.eye_job[0]:
            _, pose, at, bad = self.eye_job
            self.wrong[-1] = (self.wrong[-1][0], self.wrong[-1][1] + 1) if bad else self.wrong[-1] if self.wrong[-1][1] else (self.wrong[-1][0] + 1, 0)
            self.sight.took(pa.since(pose, at, now))
            self.eye_job = None
        self.eye = self.sight.pose
        lens = -(p.x + AXLE_LENS * math.cos(p.yaw))
        hit = self.eye_hit is None and lens <= self.eye_cut  # the fault falls here, once each way in
        self.eye_hit = self.t if hit and c.eye_fault == "cut" else self.eye_hit
        none = c.eye_fault == "blind" or c.eye_fault == "gone" and SHAPE.tip((p.x, p.y, p.yaw)) < -0.05 or \
            c.eye_fault == "cut" and self.eye_hit is not None and self.t - self.eye_hit < 0.5
        if self.eye_job is None and self.t - self.eye_at >= 1.0 / c.eye_fps and c.eye_till_m <= lens <= c.eye_from_m and not none:
            # the deck's middle is read well, its turn less so: a turn's error swings the truck round that
            w = self.bias[1] + self.eye_off[1] + math.radians(self.lens_rng.normal(0, c.eye_deg[1]))
            side = self.bias[0] + self.eye_off[0] + self.lens_rng.normal(0, c.eye_m[1])
            n = int(c.eye_fault[-1]) if c.eye_fault[-1:].isdigit() else 1
            if c.eye_fault[:4] == "jump" and hit or c.eye_fault[:5] == "first" and self.eye_hit is None:
                self.eye_hit, self.eye_bad = self.t, n
            bad = self.eye_bad > 0
            if bad:
                self.eye_bad -= 1
                w, side = w + math.radians(6.0) * self.eye_way, side + 0.04 * self.eye_way
            self.eye_at = self.t
            on = p.x + self.eye_off[2] if c.flow == "none" else now[0]  # after a near look the wheels tell the distance better
            self.eye_job = self.t + c.eye_late_s, (on, (p.x - DEPTH / 2) * math.sin(w) + p.y * math.cos(w) + side, p.yaw + w), now, bad

    def watch_on(self):
        """A way in begins: nothing read on it yet; where a fault falls on it."""
        self.bent = None
        self.sight, self.eye, self.eye_job, self.eye_at, self.wheels, self.eye_hit = pa.Sight(AXLE_TIP, self.c.eye_n), None, None, -math.inf, tuple(self.truck.believed), None
        self.eye_bad = 0  # wrong reads still to come
        self.wrong.append((0, 0))  # of this way in: the good reads before them, the wrong ones that came
        n = int(self.c.eye_fault[-1]) if self.c.eye_fault[-1:].isdigit() else 1  # far enough out that they all still come
        first = max(0.24, self.c.eye_till_m + n * V * max(self.c.eye_late_s, 1.0 / self.c.eye_fps))
        self.eye_cut, self.eye_way = float(self.lens_rng.uniform(first, 0.44)), float(self.lens_rng.choice((-1.0, 1.0)))  # m, the lens to the face: a read still comes after

    def touched(self):
        return self.worst is not None and self.worst < 0.0

    def stop(self, brake=False):
        while abs(self.truck.v) > 1e-3:
            self.tick(0.0, self.truck.q, brake)

    def straight(self):
        """The motor to the learned straight angle, from the left: from past the play, by the client's own table."""
        link = self.truck.link
        past = pa.PAST_DEG
        for _ in range(pa.PAST_TRIES):
            self.steer(self.q0 + math.radians(past))
            left = self.truck.q
            self.steer(self.q0, tol=0.7)
            self.down = (abs(self.truck.wheel_est - link.branch(1, self.truck.q)) < math.radians(0.1)
                         and left - self.truck.q >= math.radians(pa.CAME_BACK_DEG))
            if self.down:
                break
            past += pa.PAST_MORE_DEG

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
            if self.looking:
                self.see()
            if abs(self.truck.q - q) < math.radians(tol) or self.push.as_is:
                break

    def look(self) -> bool:
        """The belief set from the camera; False: the pallet is not read from here."""
        c = self.c
        self.t += c.look_s
        p = self.truck
        lens = -(p.x + AXLE_LENS * math.cos(p.yaw))
        cy = p.y + AXLE_LENS * math.sin(p.yaw)
        side = (cy * math.cos(p.yaw) + lens * math.sin(p.yaw))  # the face's centre across the truck's axis
        p_read = 0.95 if lens <= NEAR_LENS_M else c.mid_read if lens < FAR_LENS_M else c.far_read
        ok = self.rng.random() < p_read and READ_M[0] <= lens <= READ_M[1] and abs(p.yaw) <= READ_YAW and abs(side) <= min(c.read_side, READ_VIEW * lens)
        if ok:
            near = self.sure = lens <= NEAR_LENS_M
            sy, sx, sw = (c.near_m, c.near_m, c.near_deg) if near else (c.far_m, c.far_m, c.far_deg)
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
        leg = pa.Follow(poses, dirs, kappas, self.k, p.motor_for, speed=speed, accel=BRAKE, settle=self.c.settle, tip=SHAPE.tip)
        self.steer(p.motor_for(leg.first))
        t0 = self.t
        while self.t - t0 < 120.0 and not self.touched():
            if watch and self.closing():
                self.stop()
                return "closing"
            how, v, q = leg.step(p.believed, p.v, p.q, self.push.as_is, gl.DT)
            if how in ("arrived", "failed"):
                self.stop()
            if how is not None:
                return how
            self.tick(v, q)
        self.stop()
        return "time"

    def align(self) -> str:
        """One planned drive to the stand, the straight before it as long as a plan is found for."""
        if self.c.short is not None:
            plan = ss.line_up(self.truck.believed, pa.PLAN_K * self.k, SHAPE, **self.c.short)
        else:
            plan = pa.plan_to_stand(self.truck.believed, self.sure, self.bounds, gl.FOOTPRINT, self.k, SHAPE, straights=self.c.straights)
        if isinstance(plan, str):
            return plan
        return self.flow(*plan) if self.c.flow == "none" and self.c.short is None and SHAPE.lens(self.truck.believed) > 0.9 else self.follow(*plan, self.c.fast)

    def flow(self, poses, dirs, kappas) -> str:
        """The drive to line up, its last straight drawn on to the face; the camera's reads taken in as it rolls. ``in``: the
        forks went on into the pockets with no stand; else it stands, and what comes is as after any drive."""
        p, more = self.truck, np.arange(poses[-1][0] + 0.05, -AXLE_TIP, 0.05)
        poses = np.vstack([poses, np.column_stack((more, np.zeros((len(more), 2))))])
        leg = pa.Follow(poses, np.concatenate([dirs, np.ones(len(more), int)]), np.concatenate([kappas, np.zeros(len(more))]),
                        self.k, p.motor_for, speed=self.c.fast, accel=BRAKE, settle=self.c.settle, tip=SHAPE.tip)
        self.steer(p.motor_for(leg.first))
        self.watch_on()
        t0 = self.t
        while self.t - t0 < 150.0 and not self.touched():
            self.see()
            at = self.eye or p.believed
            if self.eye is not None and SHAPE.tip(at) <= pa.STAND_TIP_M:
                p.believed = list(self.eye)
                self.wheels, self.eye_job = tuple(p.believed), None
                how = self.steered_in(SHAPE.insert - AXLE_TIP, rolling=True)
                return {"arrived": "in", "narrow": "arrived"}.get(how, how)
            if self.eye is None and SHAPE.tip(at) <= pa.STAND_TIP_M - 0.05:
                break  # it should have been read by now
            how, v, q = leg.step(at, p.v, p.q, self.push.as_is, gl.DT)
            if how is not None:
                self.stop()
                return how
            self.tick(v, q)
        self.stop()
        return "arrived"

    def go_in(self, tip_goal: float) -> str:
        """Straight on until the believed tips stand ``tip_goal`` before the face (negative: behind it)."""
        p = self.truck
        x1 = -(tip_goal + AXLE_TIP)
        self.watch_on()
        if tip_goal <= 0.0 and (self.c.eye in ("steer", "both") or self.c.flow == "once"):
            return self.steered_in(x1)
        if self.c.way_in == "held" or self.c.way_in == "closed" and tip_goal > 0.0:
            xs = np.linspace(min(p.believed[0], x1 - 0.05), x1, 20)
            return self.follow(np.column_stack((xs, np.zeros((20, 2)))), np.ones(20, int), np.zeros(20), V, watch=True)
        if self.c.way_in in ("learned", "table"):
            self.straight()
            if not self.down:
                return "play"
        else:
            self.steer(0.0 if self.c.way_in == "open" else p.motor_for(0.0))  # inside nothing steers any more
        q, self.rolled, self.watch = p.q, 0.0, pa.WayIn(SHAPE, self.c.watch)  # held where the motor stands
        yaw0 = p.believed[2]
        how = "arrived"
        while p.believed[0] + p.v ** 2 / (2 * BRAKE) < x1 and not self.touched():
            self.see()
            if self.watch.step(p.believed, self.rolled, self.eye if self.c.eye in ("watch", "both") else None):
                how = "closing"
                break
            self.tick(V, q, True)
            self.rolled += p.v * gl.DT
        going = self.driven
        while abs(p.v) > 1e-3:
            self.tick(0.0, p.q, True)
            self.see()
            self.watch.step(p.believed, self.rolled + self.driven - going, self.eye if self.c.eye in ("watch", "both") else None)
        self.rolled += self.driven - going
        how = "closing" if self.watch.closed() else how
        if self.eye is not None and self.c.eye in ("watch", "both"):
            p.believed = list(self.eye)  # what the way back is judged from
        self.learn(self.rolled, gl.wrap(p.believed[2] - yaw0))
        return how

    def steered_in(self, x1: float, rolling: bool = False) -> str:
        """Into the pockets from the table's straight angle, the motor then moved by what the camera says (pa.bend_in). ``rolling``:
        come to from the drive to line up, judged by the camera just before the face as the near stand's look is. With
        ``flow`` once that near look is the camera's too, where the near stand would be; ``near``: it stands there after all."""
        p, c = self.truck, self.c
        steers, near = c.eye in ("steer", "both"), c.flow == "once" and SHAPE.tip(p.believed) > pa.NEAR_TIP_M + pa.NEAR_BAND_M
        if not rolling:
            self.looking = True
            self.straight()
            self.looking = False
            if not self.down:
                return "play"
        q, self.rolled, self.watch, how, judged = p.q, 0.0, pa.WayIn(SHAPE, c.watch), "arrived", not rolling
        seen = lambda: self.eye if c.eye == "both" else None  # noqa: E731
        while p.believed[0] + p.v ** 2 / (2 * BRAKE) < x1 and not self.touched():
            self.see()
            if self.watch.step(p.believed, self.rolled, seen()):
                how = "closing"
                break
            if not judged and SHAPE.tip(self.eye) <= FLOW_JUDGED_M:
                judged = True
                if pa.room_in(SHAPE, self.eye, x1, pa.bend_in(SHAPE, self.eye, x1, self.k)) < c.gap_stop:
                    self.stop(True)
                    p.believed = list(self.eye)
                    return "narrow"
            if near and SHAPE.tip(p.believed) - p.v ** 2 / (2 * BRAKE) <= pa.NEAR_TIP_M:
                near = False
                if self.eye is None or pa.room_in(SHAPE, self.eye, x1, pa.bend_in(SHAPE, self.eye, x1, self.k) if steers else 0.0) < c.gap_stop:
                    self.stop(True)
                    return "near"
                if not steers:  # what the near look would have said; steered, all goes by the camera anyway
                    p.believed, self.watch, self.rolled = list(self.eye), pa.WayIn(SHAPE, c.watch), 0.0
                    self.wheels = tuple(p.believed)
                    self.eye_job = None  # it was brought on from the pose before
            if self.eye is not None and steers:
                q = p.motor_for(pa.bend_in(SHAPE, self.eye, x1, self.k))
            self.tick(V, q, True)
            self.rolled += p.v * gl.DT
        going = self.driven
        stood = 0
        while abs(p.v) > 1e-3 or stood < 0.8 / gl.DT:  # the stop's command is the last one, and reads still come
            stood += abs(p.v) <= 1e-3
            self.tick(0.0, q, True)
            self.see()
            self.watch.step(p.believed, self.rolled + self.driven - going, seen())
        self.rolled += self.driven - going
        if steers and self.eye is not None:
            self.bent = self.watch.bend()
        if self.eye is not None and (c.eye == "both" or rolling):
            p.believed = list(self.eye)  # what the way back is judged from, as the watch was
        return "closing" if self.watch.closed() else how

    def closing(self) -> bool:
        """The watch of a way in that is followed (``held``): no bend to go on by."""
        if self.c.watch is None:
            return False
        x, y, w = self.truck.believed
        room = tip_gap((x + 0.05 * math.cos(w), y + 0.05 * math.sin(w), w))
        return room is not None and room < self.c.watch

    def back_out(self) -> bool:
        """Back the way it came, the motor left where it stands, to the stand; False: the pose the encoders give 5 cm on
        leaves 5 mm less than the way in did, stopped there for a person."""
        p = self.truck
        if self.bent is not None:  # steered in: out on the bend it came in by
            self.steer(p.motor_for(self.bent))
        q, gone = p.q, 0.0
        watch = None if SHAPE.nearer_tip(tuple(p.believed)) > -SHALLOW_M else pa.WayOut(SHAPE, self.watch.least, self.bent or 0.0)
        while p.believed[0] - p.v ** 2 / (2 * BRAKE) > -(pa.STAND_TIP_M + AXLE_TIP) and not self.touched():
            if watch is not None and watch.step(p.believed, gone):
                self.stop(True)
                return False
            self.tick(-V, q, True)
            gone += abs(p.v) * gl.DT
        self.stop(True)
        return True

    def shift(self, m: float, k: float = 0.0):
        """Straight on (+) or back (-) to be read from elsewhere, or bent by ``k`` 1/m."""
        gone, v = self.driven, math.copysign(self.c.free, m)
        self.steer(self.truck.motor_for(k) if k else 0.0)
        q = self.truck.q  # held where it stands, as the tool holds it (drive_run.Leg.aimed)
        while self.driven - gone + self.truck.v ** 2 / (2 * BRAKE) < abs(m) and self.truck.believed[0] > self.bounds.x_min_m + 0.25 and not self.touched():
            self.tick(v, q, True)
        self.stop(True)

    def go(self) -> dict:
        self.again, self.aimed = None, 0
        end = self.before() if self.c.way_in == "learned" and self.c.before else None
        if end:
            return {"end": end, "drives": 0, "looks": 0, "blind": 0, "outs": 0, "t_s": 0.0, "driven_m": 0.0, "back_m": 0.0, "tips_in_m": 0.0,
                    "worst_gap_mm": None, "plans": [], "start": [], "log": [], "again_deg": self.again}
        loop = pa.Loop(SHAPE, gap_near=self.c.gap_stop, rounds=self.c.rounds, near=self.c.near and not self.c.flow,
                       bend=pa.PLAN_K * self.k if self.c.aim else 0.0)  # the stand's way in goes to the end
        do, blind, plans, goal = ("look",), 0, [], 0.0
        while do[0] != "end" and not self.touched():
            p = self.truck.believed
            if do[0] == "look":
                read = self.look()
                blind += not read
                p = self.truck.believed
                if read and SHAPE.tip(p) <= pa.NEAR_TIP_M + pa.NEAR_BAND_M and self.c.near_looks > 1:
                    seen = [list(p)]
                    for _ in range(self.c.near_looks - 1):
                        if self.look():
                            seen.append(list(self.truck.believed))
                    p = self.truck.believed = list(np.mean(seen, 0))
                do = loop.looked(read, p, self.sure)
                if self.c.flow == "none" and read and not self.sure and do[0] == "shift" and do[1] > 0.0 and SHAPE.lens(p) > 0.9 and loop.drives < loop.rounds:
                    loop.drives += 1
                    do = ("drive",)  # no stand to be sure: the camera tells it as it rolls
            elif do[0] == "shift":
                self.shift(*do[1:])
                do = ("look",)
            elif do[0] == "aim":
                self.aimed += 1
                if do[1]:
                    self.shift(-do[1])
                self.shift(*do[2:])
                do = ("look",)
            elif do[0] == "drive":
                plans.append(self.align())
                inside = plans[-1] in ("in", "closing")  # with no stand, on into the pockets
                do = loop.went_in("arrived" if plans[-1] == "in" else "closing", self.truck.believed, -SHAPE.insert) if inside else loop.drove(plans[-1])
            elif do[0] == "in":
                goal, how = do[1], self.go_in(do[1])
                goal, how = (pa.NEAR_TIP_M, "arrived") if how == "near" else (goal, how)
                do = loop.went_in(how, self.truck.believed, goal)
            else:
                do = loop.backed(self.back_out())
        end, drives, outs = "touch" if self.touched() else do[1], loop.drives, loop.outs
        depth = self.truck.x + AXLE_TIP * math.cos(self.truck.yaw)
        return {"end": end, "drives": drives, "looks": len(self.log), "aims": self.aimed, "blind": blind, "outs": outs, "t_s": round(self.t, 1),
                "driven_m": round(self.driven, 2), "back_m": round(self.back, 2), "tips_in_m": round(depth, 3),
                "worst_gap_mm": None if self.worst is None else round(self.worst * 1e3, 1), "plans": plans,
                "start": [round(v, 3) for v in self.start], "log": self.log, "again_deg": self.again, "wrong": self.wrong}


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
        came = [w for r in mine for _, w in r.get("wrong", ()) if w]
        if came:  # ways in by how many wrong reads came on them (none: over before the fault); the runs where each fault had them all
            most = int(CASES[n].eye_fault[-1]) if CASES[n].eye_fault[-1:].isdigit() else 1
            full = [r for r in mine if (ways := [w for _, w in r["wrong"] if w]) and min(ways) == most]
            print(f"{'':24s} wrong reads a way in {({k: came.count(k) for k in sorted(set(came))})}, all {most} in {len(full)} runs: in {sum(r['end'] == 'in' for r in full)}", flush=True)
    return 0


def _one(task):
    name, seed = task
    return {"case": name, "seed": seed, **Run(CASES[name], seed).go()}


if __name__ == "__main__":
    sys.exit(main())
