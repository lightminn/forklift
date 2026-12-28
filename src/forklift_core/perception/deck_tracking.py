"""The bundled pallet's deck followed while the forks go in: its place read from one depth frame by its own four sides.

Nearer than about 0.42 m before the lens the front face is under the picture; what stays is the deck's top seen from
above, its two sides and its rear edge. The deck is one flat plate of a known size, so its outline alone gives where the
pallet stands across the truck and how it is turned, and how far on its face is. Nothing is remembered here: the caller
says where the pallet should be (the last read carried on by the wheels) and gets this frame's own answer, or why not.

The outline is taken where the camera's rays through its pixels meet the deck's plane, not from the depth at the edge
itself, which the stereo matcher smears."""
from __future__ import annotations

import math
from dataclasses import dataclass, replace

import numpy as np

AROUND_M = 0.05        # the outline is looked for so far about where it is expected
PLANE_FIND_M, PLANE_M = 0.030, 0.006  # the deck's points about the expected height, then about their own plane
DROP_M = 0.012         # a side is where what lies outside is this much lower, or not measured
CORNER_M = 0.035       # so near a corner a pixel says nothing of one side alone
MIN_DECK, MIN_SIDE, MIN_REAR = 1500, 25, 60  # pixels
SIDE_SPAN_M, REAR_SPAN_M = 0.04, 0.12
TURN_MAX = math.radians(12.0)
REAR_WEIGHT = 3.0      # the rear edge's rows count so much more than the sides', each in its own pixels (the 2026-12-21 way in: the
# scatter of the turn 0.34 -> 0.16 deg standing, the same moving)


@dataclass(frozen=True)
class Deck:
    depth_m: float = 0.295
    width_m: float = 0.455
    top_m: float = 0.085

    @classmethod
    def of(cls, spec) -> Deck:
        """A ``BundledPalletSpec``'s."""
        return cls(float(spec.deck_depth_m), float(spec.deck_width_m), float(spec.overall_height_m))


@dataclass(frozen=True)
class DeckRead:
    """``face``: the front face's centre and the way in (x, y, yaw) in base_link; None with ``why`` where it is not read.
    ``sides``: which of left, right, rear, front it is read from; ``rms_m``: the outline's own scatter about the deck."""

    face: tuple[float, float, float] | None
    why: str = ""
    sides: tuple[str, ...] = ()
    points: int = 0
    rms_m: float = 0.0
    wide_m: float | None = None  # the deck's width as seen, both sides read
    # the face by the whole pallet's shape in the same frame (``whole_pallet``), where it was asked for and read. Which of the two
    # has the turn right is not measured; how far on the face is, the outline says 11-26 mm too near (2026-12-28, 7 ways in)
    whole: tuple[float, float, float] | None = None


def _plane(p):
    """z = a x + b y + c through the most of ``p``."""
    keep = np.ones(len(p), bool)
    w = np.zeros(3)
    for tol in (0.015, 0.008, PLANE_M, PLANE_M):
        a = np.column_stack((p[keep, 0], p[keep, 1], np.ones(int(keep.sum()))))
        w = np.linalg.lstsq(a, p[keep, 2], rcond=None)[0]
        keep = np.abs(p[:, 2] - (p[:, :2] @ w[:2] + w[2])) < tol
        if keep.sum() < 200:
            return None
    return w


def _window(k, rot, t, expected, deck, shape):
    """The rows and columns the deck, larger by AROUND_M all round, can be in."""
    fx, fy, yaw = expected
    c, s, out = math.cos(yaw), math.sin(yaw), []
    for a in np.linspace(-AROUND_M, deck.depth_m + AROUND_M, 8):
        for b in (-deck.width_m / 2 - AROUND_M, deck.width_m / 2 + AROUND_M):
            for up in (deck.top_m - PLANE_FIND_M, deck.top_m + PLANE_FIND_M):
                x, y, z = (np.array([fx + c * a - s * b, fy + s * a + c * b, up]) - t) @ rot
                if z > 0.05:
                    out.append((k.fy * y / z + k.cy, k.fx * x / z + k.cx))
    if not out:
        return None
    (v0, u0), (v1, u1) = np.min(out, axis=0), np.max(out, axis=0)
    v0, u0, v1, u1 = max(0, int(v0) - 3), max(0, int(u0) - 3), min(shape[0], int(v1) + 4), min(shape[1], int(u1) + 4)
    return (v0, v1, u0, u1) if v1 - v0 > 8 and u1 - u0 > 8 else None


def read_deck(depth_m, intrinsics, base_from_optical, expected, deck: Deck = Deck()) -> DeckRead:
    """``expected``: the face's centre and way in (x, y, yaw) in base_link as the caller reckons it now."""
    k, tf = intrinsics, base_from_optical
    rot, t = np.asarray(tf.rotation, float), np.asarray(tf.translation_m, float)
    fx, fy, yaw = expected
    box = _window(k, rot, t, expected, deck, np.shape(depth_m))
    if box is None:
        return DeckRead(None, "deck_out_of_picture")
    v0, v1, u0, u1 = box
    z = np.asarray(depth_m[v0:v1, u0:u1], np.float64)
    h, w = z.shape
    ray = np.stack(np.broadcast_arrays((np.arange(u0, u1) - k.cx)[None, :] / k.fx, (np.arange(v0, v1) - k.cy)[:, None] / k.fy,
                                       np.ones((1, 1))), axis=-1) @ rot.T
    good = np.isfinite(z) & (z > 0.05)
    p = ray * np.where(good, z, 0.0)[..., None] + t
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = p[..., 0] - fx, p[..., 1] - fy
    along, across = c * dx + s * dy, -s * dx + c * dy
    near = good & (along > -AROUND_M) & (along < deck.depth_m + AROUND_M) & (np.abs(across) < deck.width_m / 2 + AROUND_M)
    top = near & (np.abs(p[..., 2] - deck.top_m) < PLANE_FIND_M)
    if (n := int(top.sum())) < MIN_DECK:
        return DeckRead(None, "deck_out_of_picture", points=n)
    w3 = _plane(p[top][::max(1, n // 4000)])
    if w3 is None:
        return DeckRead(None, "no_plane", points=n)
    over = p[..., 2] - (p[..., 0] * w3[0] + p[..., 1] * w3[1] + w3[2])
    top = near & (np.abs(over) < PLANE_M)
    if (n := int(top.sum())) < MIN_DECK:
        return DeckRead(None, "deck_out_of_picture", points=n)
    off = ~good | (over < -DROP_M)  # what may lie beyond a side

    def on_plane(v, u):
        """Where the rays through these pixels meet the deck's plane, whatever their own depth."""
        r = ray[v, u]
        return r[:, :2] * ((w3[0] * t[0] + w3[1] * t[1] + w3[2] - t[2]) / (r[:, 2] - r[:, 0] * w3[0] - r[:, 1] * w3[1]))[:, None] + t[:2]

    rows, cols = np.nonzero(top.sum(axis=1) > 16)[0], np.nonzero(top.sum(axis=0) > 8)[0]
    kept = {}
    for name, v, u, dv, du in (("left", rows, top[rows].argmax(axis=1), 0, -1), ("right", rows, w - 1 - top[rows][:, ::-1].argmax(axis=1), 0, 1),
                               ("rear", top[:, cols].argmax(axis=0), cols, -1, 0), ("front", h - 1 - top[:, cols][::-1].argmax(axis=0), cols, 1, 0)):
        inside = (v + 3 * dv >= 0) & (v + 3 * dv < h) & (u + 3 * du >= 0) & (u + 3 * du < w)  # the picture's border is no side
        v, u = v[inside], u[inside]
        seen = off[v + 2 * dv, u + 2 * du] & off[v + 3 * dv, u + 3 * du]
        v, u = v[seen], u[seen]
        a, b = on_plane(v, u), on_plane(v + dv, u + du)
        cell = float(np.median(np.hypot(*(a - b).T))) if len(v) else 1.0  # m a pixel is there
        kept[name] = (a + b) / 2.0, cell
    half = deck.width_m / 2
    want = {"left": (0, 1, half), "right": (0, 1, -half), "rear": (1, 0, deck.depth_m), "front": (1, 0, 0.0)}
    state, used = np.array([fx, fy, yaw]), {}
    for gate in (AROUND_M, 0.02, 0.012, 0.012, 0.012):
        c, s = math.cos(state[2]), math.sin(state[2])
        jac, res, used = [], [], {}
        for name, (ax, ay, at) in want.items():
            pts, cell = kept[name]
            q = pts - state[:2]
            a, b = c * q[:, 0] + s * q[:, 1], -s * q[:, 0] + c * q[:, 1]
            r, on = a * ax + b * ay - at, a if ay else b  # off that side, along it
            lo, hi = (0.0, deck.depth_m) if ay else (-half, half)
            keep = (np.abs(r) < gate) & (on > lo + CORNER_M) & (on < hi - CORNER_M)
            m = int(keep.sum())
            if m < (MIN_SIDE if ay else MIN_REAR) or np.ptp(on[keep]) < (SIDE_SPAN_M if ay else REAR_SPAN_M):
                continue
            used[name] = r[keep], on[keep]
            cell = cell if ay else cell / REAR_WEIGHT
            jac.append(np.column_stack((np.full(m, s * ay - c * ax), np.full(m, -(s * ax + c * ay)), b[keep] * ax - a[keep] * ay)) / cell)
            res.append(r[keep] / cell)
        if not {"rear", "front"} & set(used) or not {"left", "right"} & set(used):
            return DeckRead(None, "no_side_edge" if {"rear", "front"} & set(used) else "no_rear_edge", tuple(used), n)
        state = state - np.linalg.lstsq(np.vstack(jac), np.concatenate(res), rcond=None)[0]
    if abs(math.remainder(state[2] - yaw, math.tau)) > TURN_MAX:
        return DeckRead(None, "turned", tuple(used), n)
    wide = deck.width_m + float(np.median(used["left"][0]) - np.median(used["right"][0])) if {"left", "right"} <= set(used) else None
    return DeckRead(tuple(float(v) for v in state), "", tuple(used), n, math.sqrt(float(np.mean(np.concatenate([r for r, _ in used.values()]) ** 2))), wide)


WHOLE_HALF_M, WHOLE_HALF_DEG = 0.08, 6.0  # the whole pallet is looked for so far about the deck, or about where it should be


def read_scene(scene, expected, deck: Deck = Deck(), *, refit: bool = True, whole=None):
    """(``read_deck`` on a ``SceneInput``, the camera's pose it was read by). ``refit``: height and tilt from the frame's own
    floor where it shows (``floor_refit``), ten times the read's own time: once at the stand before the way in, the pose
    given back put into the scenes after it. ``whole``: the ``BundledPalletSpec`` its whole shape is read by too (``DeckRead.whole``),
    the deck read or not; None: the deck alone."""
    if refit:
        from forklift_core.perception import floor_refit

        scene, _ = floor_refit.refit(scene)
    read = read_deck(scene.depth_m, scene.intrinsics, scene.base_from_optical, expected, deck)
    if whole is not None:
        from forklift_core.perception import whole_pallet

        try:
            got = whole_pallet.locate(scene, whole, (*(read.face or expected), WHOLE_HALF_M, WHOLE_HALF_DEG))
        except (ValueError, ArithmeticError, np.linalg.LinAlgError):
            got = []  # the deck's own read stands
        read = replace(read, whole=tuple(float(v) for v in got[0][0]) if len(got) == 1 else None)
    return read, scene.base_from_optical


class DeckFollow:
    """The reads of one way in put together: where to look next, and each read as what the way in is about. Records only:
    nothing is driven by it. ``tip_x``: base_link to the forks' tips; ``side_room``: beside a centred blade; ``move``: the
    correction taught by tape (x, y, yaw), as the standing looks'."""

    HELD_S = 0.4  # the last read says where to look for so long, then the caller's own reckoning
    FAST_MPS = 0.3

    def __init__(self, tip_x: float, side_room: float = 0.045, move=(0.0, 0.0, 0.0), deck: Deck = Deck()):
        self.tip_x, self.side_room, self.move, self.deck = tip_x, side_room, tuple(move), deck
        self.last = None  # (s, the camera's own face) of the last read
        self.v = 0.0
        self.reads = self.missed = 0
        self.ahead = None  # how much further on the whole pallet's read has the face than the deck's, by the last frame with both
        self.deepest = self.latest = None  # rows: the read with the tips the deepest; the last one, read or not

    def expected(self, at_s: float, face):
        """Where the camera is to look at ``at_s``; ``face``: the caller's reckoning, as the looks give it (moved)."""
        if self.last is not None and 0.0 <= at_s - self.last[0] <= self.HELD_S:
            x, y, w = self.last[1]
            return x - self.v * (at_s - self.last[0]), y, w
        mx, my, mw = self.move
        x, y, w = face
        c, s = math.cos(mw), math.sin(mw)
        return c * (x - mx) + s * (y - my), -s * (x - mx) + c * (y - my), w - mw

    def took(self, at_s: float, read: DeckRead) -> dict:
        """``read`` of the frame taken at ``at_s`` as a row: ``tip_m`` the tips to the face (negative: behind it), ``side_m`` how
        far left of the forks' middle the pallet's middle stands at the tips, ``gap_m`` the least room beside a blade
        over what of it is behind the face (straight on into it while still before), ``yaw_deg`` the pallet's turn. How far on
        the face is (``tip_m``) is the whole pallet's to say: the deck's own (``deck_tip_m``) and what the last frame with
        both reads had between them (``ahead_m``; None while there was none, and ``tip_m`` is the deck's)."""
        row = {"at": at_s, "why": read.why or None, "sides": list(read.sides), "points": read.points}
        self.latest = row
        if read.whole is not None:
            row["whole"] = list(read.whole)
        if read.face is None:
            self.missed += 1
            if read.whole is None:
                return row
            # deeper than about 19 cm the deck's edges are under the picture; its whole shape reads on to the end. Told as the
            # deck's would be, for the depth: ``last`` and what the insert is steered by stay the deck's
            row["by"] = "whole"
            self._told(row, read.whole, 0.0)
            return row
        if self.last is not None and 0.0 < at_s - self.last[0] <= self.HELD_S:
            self.v = min(self.FAST_MPS, max(-self.FAST_MPS, (self.last[1][0] - read.face[0]) / (at_s - self.last[0])))
        else:
            self.v = 0.0
        self.last, self.reads = (at_s, read.face), self.reads + 1
        if read.whole is not None:  # both of one frame, whenever it is taken in: along the way in
            x, y, w = read.face
            self.ahead = (read.whole[0] - x) * math.cos(w) + (read.whole[1] - y) * math.sin(w)
        row.update(rms_mm=read.rms_m * 1000.0, ahead_m=self.ahead)
        self._told(row, read.face, self.ahead or 0.0)
        row["deck_tip_m"] = row["tip_m"] - (self.ahead or 0.0)
        return row

    def _told(self, row: dict, face, ahead: float) -> None:
        mx, my, mw = self.move
        c, s = math.cos(mw), math.sin(mw)
        x, y, w = c * face[0] - s * face[1] + mx, s * face[0] + c * face[1] + my, face[2] + mw
        tip = (x - self.tip_x) * math.cos(w) + y * math.sin(w) + ahead
        at_tip, at_face = y + (self.tip_x - x) * math.tan(w), y
        row.update(face=[x, y, w], tip_m=tip, side_m=at_tip, yaw_deg=math.degrees(w),
                   gap_m=self.side_room - max(abs(at_tip), abs(at_face)) if tip < 0.0 else self.side_room - abs(at_face))
        if self.deepest is None or tip < self.deepest["tip_m"]:
            self.deepest = row

    def summary(self) -> dict:
        return {"reads": self.reads, "missed": self.missed, "deepest": self.deepest}


__all__ = ["Deck", "DeckFollow", "DeckRead", "read_deck", "read_scene"]
