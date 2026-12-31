"""Plan D8 S4a: the runner side of near-field pocket tracking -- pure (no Isaac), so the
depth contract, the control pose history, the wait for the next result, the travel
budget, the section entry and the contract check are testable on the CPU.

docs/plans/2026-10-04-lidar-obstacle-map.md, "D8 S4 실행기 연결 설계" ②–⑤. The tracker
itself is forklift_core.perception.near_field_tracking (D8c 3판, replayed in ⑥ by
tools/d8c_replay.py with the same adapter rules).
"""

from __future__ import annotations

import math
import re
from collections import deque
from dataclasses import dataclass, replace
from pathlib import Path

import numpy as np

TICK_S = 1.0 / 120.0
HISTORY_S = 1.0  # the control pose history the frames are placed with
MAX_ROW_GAP_S = 1.5 * TICK_S  # no interpolation across a gap (Codex D8b impl P2)
SECTION_M = 1.5  # fork tip to face: the near-field section (plan D8e)
STOP_LATENCY_S = 0.15 + TICK_S  # the drive's reaction plus the tick that notices
TERMINAL_HOLD_S = 0.5  # a terminal stop ends the run this long after the detector stands
DECEL_MPS2 = 1.5
BUDGET_M = 0.03
RECENT_S = 0.3  # the applied-command maximum the speed bound looks back over


def quantize_depth_mm(depth_m) -> np.ndarray:
    """The ③ depth contract: metres rounded to 1 mm, invalid pixels NaN, no noise."""
    depth = np.asarray(depth_m, dtype=float)
    finite = np.isfinite(depth)
    return np.where(
        finite, np.round(np.where(finite, depth, 0.0) * 1000.0) / 1000.0, np.nan
    )


def _wrap(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


class RearHistory:
    """Rows (rear_stamp, control rear axle pose, hold episode) of the last HISTORY_S.

    A frame's pose is the rear axle interpolated (yaw unwrapped) between two rows of the
    same hold episode at most MAX_ROW_GAP_S apart, moved forward by the rear axle offset
    to base_link -- the formula of ⑥'s control_base. A release empties it (the tracker is
    discarded with it)."""

    def __init__(self, rear_offset_m: float, keep_s: float = HISTORY_S):
        if not (math.isfinite(rear_offset_m) and math.isfinite(keep_s) and keep_s > 0):
            raise ValueError("rear offset and history length must be finite")
        self.offset = abs(float(rear_offset_m))
        self.keep_s = float(keep_s)
        self.rows: deque = deque()

    def add(self, stamp_s: float, rear, episode: int) -> None:
        rear = tuple(float(v) for v in rear)
        if not (
            math.isfinite(stamp_s)
            and len(rear) == 3
            and all(math.isfinite(v) for v in rear)
        ):
            raise ValueError("a history row must be a finite time and pose")
        if self.rows and stamp_s < self.rows[-1][0] - 1e-12:
            raise ValueError("history rows must come in time order")
        if self.rows and abs(stamp_s - self.rows[-1][0]) <= 1e-12:
            self.rows.pop()  # the same instant again (a capture's tick): the latest pose
        self.rows.append((float(stamp_s), rear, int(episode)))
        while self.rows and self.rows[0][0] < stamp_s - self.keep_s - 1e-9:
            self.rows.popleft()

    def clear(self) -> None:
        self.rows.clear()

    def _bracket(self, t: float, episode: int):
        times = [r[0] for r in self.rows]
        k = int(np.searchsorted(times, t))
        if k < len(times) and abs(times[k] - t) <= 1e-9:
            row = self.rows[k]
            return (row, row) if row[2] == episode else None
        if not 0 < k < len(times):
            return None
        a, b = self.rows[k - 1], self.rows[k]
        if a[2] != episode or b[2] != episode or b[0] - a[0] > MAX_ROW_GAP_S + 1e-9:
            return None
        return a, b

    def bracket_times(self, t: float, episode: int) -> list | None:
        """The stamps of the two rows a pose at t is interpolated between (for the record)."""
        pair = self._bracket(t, episode)
        return None if pair is None else [pair[0][0], pair[1][0]]

    def rear_at(self, t: float, episode: int) -> tuple | None:
        """The rear axle pose at t, or None when t is not covered (outside the history,
        across a gap or across a hold episode)."""
        pair = self._bracket(t, episode)
        if pair is None:
            return None
        (t0, p0, _), (t1, p1, _) = pair
        a = 0.0 if t1 <= t0 else (t - t0) / (t1 - t0)
        yaw1 = p0[2] + _wrap(p1[2] - p0[2])
        return (
            p0[0] + a * (p1[0] - p0[0]),
            p0[1] + a * (p1[1] - p0[1]),
            _wrap(p0[2] + a * (yaw1 - p0[2])),
        )

    def base_at(self, t: float, episode: int) -> tuple | None:
        """held_from_base_link at t (x, y, yaw), or None when not covered."""
        rear = self.rear_at(t, episode)
        if rear is None:
            return None
        x, y, yaw = rear
        return (x + self.offset * math.cos(yaw), y + self.offset * math.sin(yaw), yaw)

    def path_length_since(self, t: float, episode: int) -> float | None:
        """The control rear axle's path length from t to the latest row, or None when the
        span is not covered row to row in this episode."""
        if not self.rows or self.rows[-1][2] != episode:
            return None
        start = self.rear_at(t, episode)
        if start is None:
            return None
        points = [start[:2]]
        previous = t
        for stamp, rear, ep in self.rows:
            if stamp <= t + 1e-9:
                continue
            if ep != episode or stamp - previous > MAX_ROW_GAP_S + 1e-9:
                return None
            points.append(rear[:2])
            previous = stamp
        xy = np.asarray(points, dtype=float)
        return float(np.sum(np.hypot(*np.diff(xy, axis=0).T))) if len(xy) > 1 else 0.0


def result_wait_s(
    now_s: float, last_stamp_s: float, period_s: float, read_delay_s: float
) -> float:
    """τ: the time from now until the next result can arrive, (last stamp + k period +
    read delay) - now for the smallest k >= 1 that is still ahead. Every result due by now
    has been delivered when this is asked, so a due frame that did not come moves τ on to
    the next one (plan S4a ⑤, 1차 검토 P3)."""
    for value in (now_s, last_stamp_s, period_s, read_delay_s):
        if not math.isfinite(value):
            raise ValueError("times must be finite")
    if period_s <= 0 or read_delay_s < 0:
        raise ValueError("the period must be positive and the read delay non-negative")
    k = max(1, math.floor((now_s - last_stamp_s - read_delay_s) / period_s + 1e-9) + 1)
    return last_stamp_s + k * period_s + read_delay_s - now_s


@dataclass(frozen=True)
class DriveTerms:
    """The measured drive terms (tools/s4_drive_terms.py, confirmed matrix only)."""

    delta_len_m: tuple  # running maximum per window length, index = ticks
    delta_s_m: tuple
    delta_v_mps: float
    cruise_mps: float
    condition: dict  # the measurement runs' arguments, settings and input files
    tick_s: float = TICK_S

    @classmethod
    def from_dict(cls, data: dict, bounds_sha256: str, latency: dict) -> DriveTerms:
        """Only a confirmed matrix measured against this bounds file and its latency and
        render period (Codex S4a-1 review P2)."""
        if data.get("status") != "confirmed" or "cruise_mps" not in data:
            raise ValueError(
                "drive terms must come from the confirmed measurement matrix"
            )
        if (data.get("provenance") or {}).get("bounds", {}).get(
            "sha256"
        ) != bounds_sha256:
            raise ValueError(
                "the drive terms were measured against another bounds file"
            )
        for key, want in (
            ("align_age_s", latency["max_s"] + latency["read_delay_s"]),
            ("render_period_s", latency["render_period_s"]),
        ):
            have = data.get(key)
            if (
                isinstance(have, bool)
                or not isinstance(have, (int, float))
                or not math.isfinite(have)
                or abs(have - want) > 1e-12
            ):
                raise ValueError(
                    f"the drive terms' {key} is missing or differs from the bounds file"
                )
        cruise = data["cruise_mps"]
        if (
            isinstance(cruise, bool)
            or not isinstance(cruise, (int, float))
            or not (
                math.isfinite(cruise)
                and 0 < cruise <= float(data.get("cruise_cap_mps", math.nan))
            )
        ):
            raise ValueError(
                "the drive terms' cruise must be finite, positive and within the measured speeds"
            )
        if not isinstance(data.get("condition"), dict):
            raise ValueError("the drive terms carry no measurement condition")
        terms = cls(
            tuple(float(v) for v in data["delta_len_m"]),
            tuple(float(v) for v in data["delta_s_m"]),
            float(data["delta_v_mps"]),
            float(cruise),
            data["condition"],
            float(data["tick_s"]),
        )
        for table in (terms.delta_len_m, terms.delta_s_m):
            if (
                not table
                or not all(math.isfinite(v) and v >= 0 for v in table)
                or any(b < a for a, b in zip(table, table[1:], strict=False))
            ):
                raise ValueError(
                    "drive term tables must be finite, non-negative running maxima"
                )
        if not (
            math.isfinite(terms.delta_v_mps)
            and terms.delta_v_mps >= 0
            and abs(terms.tick_s - TICK_S) < 1e-12
        ):
            raise ValueError(
                "delta_v must be finite and non-negative, the tick 1/120 s"
            )
        return terms

    def at(self, table: tuple, window_s: float) -> float | None:
        """The running maximum at the first stored window at or above window_s; None past
        the measured windows (the caller stops)."""
        k = max(int(math.ceil(window_s / self.tick_s - 1e-9)), 0)
        return None if k >= len(table) else table[k]


@dataclass(frozen=True)
class Budget:
    d_m: float | None  # control path since the pixel time + delta_len(age)
    travel_m: (
        float | None
    )  # vbar (tau + latency) + Delta_s(tau + latency) + vbar^2 / (2 decel)
    total_m: float | None
    ok: bool
    reason: str | None  # None, "budget", "uncovered" or "unmeasured"
    len_term_m: float | None = None  # delta_len(age)
    s_term_m: float | None = None  # Delta_s(horizon)
    horizon_s: float | None = None  # tau + stop latency


def travel_budget(
    path_since_pixel_m: float | None,
    age_s: float,
    tau_s: float,
    vbar_mps: float,
    terms: DriveTerms,
) -> Budget:
    """Plan S4a ⑤: d̄ + the travel until a stop after the next result can arrive, as a bound
    on the real travel, against BUDGET_M."""
    if path_since_pixel_m is None:
        return Budget(None, None, None, False, "uncovered")
    horizon = tau_s + STOP_LATENCY_S
    len_term, s_term = (
        terms.at(terms.delta_len_m, age_s),
        terms.at(terms.delta_s_m, horizon),
    )
    if len_term is None or s_term is None:
        return Budget(None, None, None, False, "unmeasured", len_term, s_term, horizon)
    d = path_since_pixel_m + len_term
    travel = vbar_mps * horizon + s_term + vbar_mps * vbar_mps / (2 * DECEL_MPS2)
    total = d + travel
    ok = total <= BUDGET_M + 1e-12
    return Budget(
        d, travel, total, ok, None if ok else "budget", len_term, s_term, horizon
    )


class CommandWindow:
    """|applied speed command| per physics interval, keyed by the interval's end (as the
    recorder stamps it and tools/s4_drive_terms.py measures delta_v against), for
    vbar = the largest command of the intervals ending within RECENT_S before now, or
    the command about to be applied, + delta_v."""

    def __init__(self):
        self.rows: deque = deque()

    def add(self, end_s: float, speed_mps: float) -> None:
        self.rows.append((float(end_s), abs(float(speed_mps))))
        while self.rows and self.rows[0][0] <= end_s - RECENT_S - TICK_S + 1e-9:
            self.rows.popleft()

    def vbar(self, now_s: float, delta_v_mps: float, pending_mps: float = 0.0) -> float:
        recent = [v for end, v in self.rows if end > now_s - RECENT_S + 1e-9]
        return max([abs(pending_mps), *recent]) + delta_v_mps


def face_min_x_m(held: dict, widths: tuple, base_now) -> float:
    """The smallest base_link x of the four face wall points (each pocket's centre +- half
    its width across the insertion axis) of an accepted observation placed in the held
    frame (``Accepted.held``), seen from the control base now -- ⑥'s estimate_walls."""
    yaw = held["yaw"] - base_now[2]
    lateral = (-math.sin(yaw), math.cos(yaw))
    c, s = math.cos(base_now[2]), math.sin(base_now[2])
    xs = []
    for side, width in zip(("left", "right"), widths, strict=True):
        dx, dy = held[side][0] - base_now[0], held[side][1] - base_now[1]
        x = c * dx + s * dy
        xs += [x + width / 2 * lateral[0], x - width / 2 * lateral[0]]
    return min(xs)


def section_entered(front_min_x_m: float, fork_tip_x_m: float) -> bool:
    """The near-field section (plan S4a ⑤): the estimate's front wall, moved to the base
    now, at most SECTION_M ahead of the fork tips."""
    return front_min_x_m - fork_tip_x_m <= SECTION_M + 1e-12


# Plan D8 S4a-2: after the fork tips pass the estimated face ---------------------------
GAP_MARGIN_M = 0.006 + 0.005  # the follower bound plus the margin (plan D8d)
PROTECT_W_M = 0.15  # the protection starts this far before the estimated face (S4a-2 ①)
PALLET_TERM_M = 0.00005
INSERT_RESERVE_M = 0.016


def carried_face(held: dict, widths: tuple, base_now) -> dict:
    """An accepted observation placed in the held frame, seen from the control base now:
    the insertion axis and its lateral (+90 degrees), each pocket's face centre and its
    two face wall points (centre +- observed width / 2 across the axis; left = +y)."""
    yaw = _wrap(held["yaw"] - base_now[2])
    axis = np.array([math.cos(yaw), math.sin(yaw)])
    lateral = np.array([-axis[1], axis[0]])
    c, s = math.cos(base_now[2]), math.sin(base_now[2])
    out = {"yaw": yaw, "axis": axis, "lateral": lateral}
    for side, width, sign in zip(("left", "right"), widths, (1.0, -1.0), strict=True):
        dx, dy = held[side][0] - base_now[0], held[side][1] - base_now[1]
        centre = np.array([c * dx + s * dy, -s * dx + c * dy])
        out[side] = {
            "centre": centre,
            "outer": centre + sign * width / 2 * lateral,
            "inner": centre - sign * width / 2 * lateral,
        }
    out["mid"] = (out["left"]["centre"] + out["right"]["centre"]) / 2
    return out


def face_distance_m(face: dict, fork_tip_x_m: float) -> float:
    """The estimated fork tip to face: the smallest base x of the four wall points of a
    carried face less the fork tip x -- the correction trigger's distance (plan D8 S4b) and
    the S4c-3 correction-point check's."""
    return min(face[s][w][0] for s in ("left", "right") for w in ("outer", "inner")) - fork_tip_x_m


def rollout_face_distance(held: dict, widths: tuple, fork_tip_x_m: float, rear_axle_offset_m: float):
    """Plan D8 S4c-3: the correction trigger's distance at a rolled-out rear-axle pose -- the
    observation held at its capture (held_pockets), seen from that pose's control base (the
    rear axle plus |rear_axle_offset_m| along its heading)."""
    offset = abs(rear_axle_offset_m)

    def distance(pose) -> float:
        base = (pose[0] + offset * math.cos(pose[2]), pose[1] + offset * math.sin(pose[2]), pose[2])
        return face_distance_m(carried_face(held, widths, base), fork_tip_x_m)

    return distance


def correction_points_check(trajectories, line_start, face_distance) -> tuple[list, bool]:
    """Plan D8 S4c-3 stage 1: each dry run's crossings of CORRECTION_POINTS_M (the first pose
    within each by face_distance) and whether all of them lie inside the S4b correction box
    (lateral REDRAW_MAX_LATERAL_M, heading CORRECTION_MAX_YAW_RAD) of the line."""
    from forklift_core.planning.pallet_mission import correction_point_offsets

    points, inside = [], True
    for k, trajectory in enumerate(trajectories):
        for entry in correction_point_offsets(
            trajectory, line_start, face_distance=face_distance, points_m=CORRECTION_POINTS_M
        ):
            points.append({**entry, "dry_run": k})
            offsets = entry["offsets"]
            if (
                offsets is None
                or abs(offsets["lateral_m"]) > REDRAW_MAX_LATERAL_M
                or abs(offsets["yaw_rad"]) > CORRECTION_MAX_YAW_RAD
            ):
                inside = False
    return points, inside


def entered(face: dict, fork_tip_x_m: float) -> bool:
    """The fork tips have passed the estimated face (its four wall points)."""
    xs = [face[s][w][0] for s in ("left", "right") for w in ("outer", "inner")]
    return min(xs) <= fork_tip_x_m + 1e-12


def blade_gaps(face: dict, blades: tuple, depths: tuple, rear_x_m: float) -> dict:
    """The four signed blade-wall gaps (base y; negative = overlap) at each depth along
    the walls, and rho -- the rear axle to the farthest wall point checked. blades are
    the base-frame (x0, x1, y0, y1) boxes; the +y one is the left blade."""
    left = max(blades, key=lambda b: b[2])
    right = min(blades, key=lambda b: b[2])
    edges = {  # gap = sign * (wall y - blade edge y)
        ("left", "outer"): (left[3], 1.0),
        ("left", "inner"): (left[2], -1.0),
        ("right", "outer"): (right[2], -1.0),
        ("right", "inner"): (right[3], 1.0),
    }
    points = []
    for (side, wall), (edge_y, sign) in edges.items():
        for depth in depths:
            p = face[side][wall] + depth * face["axis"]
            points.append(
                {
                    "side": side,
                    "wall": wall,
                    "depth_m": float(depth),
                    "point": (float(p[0]), float(p[1])),
                    "gap_m": float(sign * (p[1] - edge_y)),
                }
            )
    rho = max(math.hypot(p["point"][0] - rear_x_m, p["point"][1]) for p in points)
    return {"points": points, "rho_m": rho}


def stop_distance_m(speed_mps: float) -> float:
    """The stopping model: v (0.15 + 1/120) + v^2 / (2 x 1.5)."""
    v = abs(speed_mps)
    return v * STOP_LATENCY_S + v * v / (2 * DECEL_MPS2)


def carriage_gaps(face: dict, corners: tuple) -> list:
    """The axial gap from each carriage front corner (base x, y) to the estimated face
    line through the face midpoint across the axis (positive: the face is ahead)."""
    return [
        float(np.dot(face["mid"] - np.asarray(c, dtype=float), face["axis"]))
        for c in corners
    ]


def carriage_uncertainty_m(
    bound: dict, odometry: tuple, corner, face: dict, rear_x_m: float, speed_mps: float
) -> float:
    """Plan D8d: the bound on a corner gap -- the observation's along and yaw errors (at the
    corner's lateral offset from the face midpoint), the carried odometry (e, and psi about
    the rear axle: the corner's lateral offset plus its rear-axle lever turned by the
    relative yaw, and the second-order term over the diagonal), the pallet term and one
    tick's travel past the threshold."""
    e, psi = odometry
    lever = corner[0] - rear_x_m
    diagonal = math.hypot(lever, corner[1])
    return (
        bound["along_m"]
        + abs(corner[1] - face["mid"][1]) * bound["yaw_rad"]
        + e
        + psi * (abs(corner[1]) + lever * math.sin(abs(face["yaw"]) + bound["yaw_rad"]))
        + diagonal * psi * psi / 2
        + PALLET_TERM_M
        + abs(speed_mps) * TICK_S
    )


def corner_sweep_factor(
    corner, face: dict, yaw_bound_rad: float, kappa_rad_m: float, rear_x_m: float
) -> float:
    """How far a carriage corner can travel along the insertion axis per metre of rear-axle
    travel with the steering held at curvature kappa: the axial part of the rigid-body point
    velocity v (1 - kappa y, kappa lx), 1 + kappa (|y| cos theta + lx sin(|theta| + eps))."""
    lever = corner[0] - rear_x_m
    theta = abs(face["yaw"])
    return 1.0 + abs(kappa_rad_m) * (
        abs(corner[1]) * math.cos(theta) + lever * math.sin(theta + yaw_bound_rad)
    )


def lateral_sweep_m(
    kappa_rad_m: float, rear_travel_m: float, lever_m: float, y_abs_m: float
) -> float:
    """How far a point (lever_m ahead of the rear axle, |y| = y_abs_m) moves sideways while
    the rear axle travels rear_travel_m on a constant-curvature arc, the worse turning
    direction: lever sin(phi) + (1/kappa + |y|)(1 - cos(phi)), phi = kappa s."""
    kappa = abs(kappa_rad_m)
    if kappa < 1e-12:
        return 0.0
    phi = kappa * rear_travel_m
    return (
        lever_m * math.sin(phi) + (1.0 / kappa + y_abs_m) * 2.0 * math.sin(phi / 2) ** 2
    )


def gap_threshold_m(
    point: dict, bound: dict, odometry: tuple, rho_m: float, face: dict, sweep_m: float
) -> float:
    """The smallest allowed blade-wall gap at one wall point: b_t (the pallet-lateral wall
    error, ``wall_erosion_m``), the point's along error mixing into base y, the blade's
    sideways sweep while it stops (``lateral_sweep_m``), the follower bound and margin."""
    from forklift_core.perception.near_field_tracking import wall_erosion_m

    e, psi = odometry
    along = bound["along_m"] + e + rho_m * psi
    return (
        wall_erosion_m(bound, odometry, point["depth_m"], rho_m, PALLET_TERM_M)
        + along * math.sin(abs(face["yaw"]) + bound["yaw_rad"])
        + sweep_m
        + GAP_MARGIN_M
    )


@dataclass(frozen=True)
class StopState:
    """The near-field stop between ticks: its leading reason, whether it is terminal, when
    it began and whether the insertion end is latched."""

    reason: str | None = None
    terminal: bool = False
    since_s: float | None = None
    insert_end: bool = False


def decide_stop(
    state: StopState,
    now_s: float,
    *,
    terminal: str | None,
    insert_end: bool,
    waits: tuple,
    standing: bool,
) -> tuple[StopState, dict]:
    """Plan D8 S4a-2 ④: this tick's stop from all its reasons, by priority -- terminal
    (latched; ends the run once standing) > the insertion end (latched; arrives once
    standing with no waiting reason this tick) > waiting reasons (lost, budget, corner
    uncertainty). A stop with no reason left releases only standing. Returns the new state
    and {"hold", "released", "arrive", "end", "changed"}."""
    latched = state.insert_end or insert_end
    if state.terminal or terminal is not None:
        reason = state.reason if state.terminal else terminal
        new = StopState(
            reason, True, state.since_s if state.terminal else now_s, latched
        )
        return new, {
            "hold": True,
            "released": False,
            "arrive": False,
            "end": standing,
            "changed": not state.terminal,
        }
    if latched:
        new = StopState(
            "insert_end",
            False,
            state.since_s if state.reason == "insert_end" else now_s,
            True,
        )
        return new, {
            "hold": True,
            "released": False,
            "arrive": standing and not waits,
            "end": False,
            "changed": state.reason != "insert_end",
        }
    if waits:
        reason = state.reason if state.reason in waits else waits[0]
        new = StopState(
            reason, False, state.since_s if state.reason is not None else now_s, False
        )
        return new, {
            "hold": True,
            "released": False,
            "arrive": False,
            "end": False,
            "changed": state.reason is None,
        }
    if state.reason is not None:
        if standing:
            return StopState(), {
                "hold": False,
                "released": True,
                "arrive": False,
                "end": False,
                "changed": True,
            }
        return state, {
            "hold": True,
            "released": False,
            "arrive": False,
            "end": False,
            "changed": False,
        }
    return state, {
        "hold": False,
        "released": False,
        "arrive": False,
        "end": False,
        "changed": False,
    }


# Plan D8 S4b: the correction points ------------------------------------------------------
CORRECTION_POINTS_M = (1.0, 0.6)  # estimated fork tip to face (plan D8d)
# The correction straight's heading box: the follower's transient after the 1.0 m correction
# reaches 110.3 mrad from a start inside the 0.05 m / 0.05 rad box (plan D8 S4b revision).
CORRECTION_MAX_YAW_RAD = 0.12
REDRAW_MAX_LATERAL_M = 0.05  # plan D8 S4b/S4c-3: redraw_docking's lateral box (its default)
REALIGN_MAX_LENGTH_M = 6.0  # plan D8 S4c-3 stage 2: every observe path of a realignment (D7c's cap)
REALIGN_MIN_LEFT_M = 1.5  # ... and the straight a re-capture keeps (the approach starts before arming)


@dataclass(frozen=True)
class CorrectionState:
    """The correction points between ticks: the next point, the one open (if any), when it
    triggered, since when the stop detector has seen the truck stand (t_s, cleared when it
    moves again) and when its re-drawn paths were installed (that tick still stands)."""

    next_index: int = 0
    point_m: float | None = None
    trigger_s: float | None = None
    standing_s: float | None = None
    installed_s: float | None = None


def correction_update(
    state: CorrectionState,
    now_s: float,
    *,
    phase: str,
    entered: bool,
    face_distance_m: float,
    standing: bool,
    pixel_s: float,
    source: str,
    frame_version,
    episode,
) -> tuple[CorrectionState, dict]:
    """Plan D8 S4b: one tick of the correction points, before the stop decision. A point
    opens on the first approach tick, before entry, whose estimated fork tip to face is
    within it (the next point only after the previous one is done); while open it is a
    waiting reason. It decides once the stop detector stands and the latest accepted
    observation's conservative pixel time (stamp - L_hi) is at or after t_s; t_s restarts
    when the detector sees motion again. That observation must come from the front
    detector and be placed in this hold (else the correction is refused). The tick after
    the paths were installed closes the point. Returns the new state and {"wait": reason
    or None, "decide": bool, "refuse": reason or None, "event": name or None}."""
    action = {"wait": None, "decide": False, "refuse": None, "event": None}
    if state.installed_s is not None:
        if now_s <= state.installed_s:
            action["wait"] = f"correction:{state.point_m}"
            return state, action
        return CorrectionState(next_index=state.next_index), {
            **action,
            "event": "closed",
        }
    if state.point_m is None:
        if (
            phase != "approach"
            or entered
            or state.next_index >= len(CORRECTION_POINTS_M)
            or not face_distance_m <= CORRECTION_POINTS_M[state.next_index]
        ):
            return state, action
        point = CORRECTION_POINTS_M[state.next_index]
        state = CorrectionState(
            state.next_index, point, now_s, now_s if standing else None
        )
        return state, {**action, "wait": f"correction:{point}", "event": "trigger"}
    action["wait"] = f"correction:{state.point_m}"
    if not standing:
        if state.standing_s is not None:
            state = CorrectionState(
                state.next_index, state.point_m, state.trigger_s, None
            )
        return state, action
    if state.standing_s is None:
        return CorrectionState(
            state.next_index, state.point_m, state.trigger_s, now_s
        ), action
    if not pixel_s >= state.standing_s:
        return state, action
    if source != "front":
        return state, {**action, "refuse": f"source:{source}"}
    if frame_version != episode:
        return state, {**action, "refuse": f"frame:{frame_version}!={episode}"}
    return state, {**action, "decide": True}


def correction_installed(state: CorrectionState, now_s: float) -> CorrectionState:
    """The open point's paths were installed this tick: it closes on the next one."""
    return CorrectionState(
        state.next_index + 1, state.point_m, state.trigger_s, state.standing_s, now_s
    )


def corrections_missed(state: CorrectionState) -> bool:
    """A point the approach arrived without opening (an open point holds the arrival)."""
    return state.point_m is None and state.next_index < len(CORRECTION_POINTS_M)


def path_digest(poses, directions, curvatures) -> str:
    """A path by content: its three arrays as float64, with their shapes."""
    import hashlib

    digest = hashlib.sha256()
    for array in (poses, directions, curvatures):
        a = np.ascontiguousarray(np.asarray(array, dtype=np.float64))
        digest.update(repr(a.shape).encode() + a.tobytes())
    return digest.hexdigest()


# Plan D8 S4 near field: the protection prediction at the last correction (design 3판) ------------
PREDICT_POINT_M = 0.6  # the correction point it screens (after it nothing re-draws)
PREDICT_RULES = "v1"
# The loss from the decision's prediction to the first fresh protection margin, bounded over the 46
# independent development runs (1.877 |R| + 5.27 mm) plus 1 mm (the seed-level leave-out exceeded it
# by 0.204 mm). An empirical screening, not a bound on the protection.
PREDICT_LOSS_PER_RAD = 1.877  # m per rad (mm per mrad)
PREDICT_LOSS_M = 0.00627
# near_tick's curvature is the largest wheel curvature of the measured and held steering: 0.009-0.0285
# per metre above the command over the same runs.
PREDICT_KAPPA_PAD = 0.03


def protection_prediction(
    path,
    config,
    rear,
    held: dict,
    widths: tuple,
    *,
    rear_axle_offset_m: float,
    fork_tip_x_m: float,
    camera_xy: tuple,
    blades: tuple,
    carriage_limit_m: float,
    blade_y_max_m: float,
    bounds,
    terms,
    dt_s: float = TICK_S,
    max_s: float = 120.0,
) -> dict:
    """The protection's first fresh margin as the decision predicts it: the approach path (poses,
    directions, curvatures) driven from rest at rear on an ideal bicycle by a tracker with config,
    to the first pose whose estimated fork tip-face (held, placed at that pose) is within
    PROTECT_W_M (or the path's end); there the protection's own gap check with the roof bound at
    that camera-face distance, the freshest age, near_tick's stop sweep at the cruise and the
    command curvature plus PREDICT_KAPPA_PAD. Returns the record ("margin_m" None: unpredictable --
    no bound there, or the dry run reached neither the protection nor the path's end)."""
    from forklift_core.control import RearAxlePathTracker

    off, rear_x = abs(rear_axle_offset_m), -abs(rear_axle_offset_m)
    poses, directions, curvatures = path
    tracker = RearAxlePathTracker(np.asarray(poses, dtype=float), np.asarray(directions),
                                  np.asarray(curvatures, dtype=float), config)
    pose, speed = np.array(rear, dtype=float), 0.0
    vbar = config.cruise_speed_mps + terms.delta_v_mps
    s_term = terms.at(terms.delta_s_m, STOP_LATENCY_S)
    sweep = stop_distance_m(vbar) + (s_term if s_term is not None else math.inf)
    age = bounds.max_latency_s + bounds.read_delay_s + TICK_S
    reached = False
    for _ in range(int(max_s / dt_s)):
        base = (pose[0] + off * math.cos(pose[2]), pose[1] + off * math.sin(pose[2]), pose[2])
        face = carried_face(held, widths, base)
        command = tracker.update(pose, speed, dt_s)
        reached = face_distance_m(face, fork_tip_x_m) <= PROTECT_W_M
        if reached or command.status in ("arrived", "failed"):
            break
        speed = command.speed_mps
        change = speed * command.curvature_inv_m * dt_s
        heading = pose[2] + change / 2
        pose[:2] += speed * dt_s * np.array([math.cos(heading), math.sin(heading)])
        pose[2] += change
    kappa = abs(float(command.curvature_inv_m)) + PREDICT_KAPPA_PAD
    distance = float(np.dot(face["mid"] - np.asarray(camera_xy, dtype=float), face["axis"]))
    bound = bounds.observation("roof", distance)
    record = {
        "rules": PREDICT_RULES, "rear": [float(v) for v in pose], "reached": bool(reached),
        "dry_status": str(command.status),
        "face_distance_m": face_distance_m(face, fork_tip_x_m), "camera_distance_m": distance,
        "bound": bound, "age_s": age, "sweep_m": sweep, "kappa_inv_m": kappa, "relative_yaw_rad": float(face["yaw"]),
        "margin_m": None, "loss_m": None, "margin_phys_m": None,
    }
    odometry = bounds.odometry(age)
    if bound is None or odometry is None or not math.isfinite(sweep) or not (reached or command.status == "arrived"):
        return record  # unpredictable: no bound, or the dry run reached neither the protection nor its end
    gaps = blade_gaps(face, blades, (0.0, carriage_limit_m), rear_x)
    lateral = lateral_sweep_m(kappa, sweep, fork_tip_x_m - rear_x, blade_y_max_m)
    margin = min(
        p["gap_m"] - gap_threshold_m(p, bound, odometry, gaps["rho_m"], face, lateral) for p in gaps["points"]
    )
    loss = PREDICT_LOSS_PER_RAD * abs(float(face["yaw"])) + PREDICT_LOSS_M
    record.update(margin_m=float(margin), loss_m=float(loss), margin_phys_m=float(margin - loss))
    return record


def prediction_disposition(margin_phys_m, *, lost_injection: bool, retry_allowed: bool) -> str:
    """The protection prediction's outcome, exclusive in this order: unpredictable (no margin),
    accepted (not short), accepted_lost_injection (a lost injection's run must end at its drop),
    accepted_short (no retry left: the protection decides), refused (a retry instead)."""
    if margin_phys_m is None:
        return "unpredictable"
    if margin_phys_m >= 0.0:
        return "accepted"
    if lost_injection:
        return "accepted_lost_injection"
    if not retry_allowed:
        return "accepted_short"
    return "refused"


# Plan D8 S4c-2: the pickup retry -----------------------------------------------------------
RETRY_REASONS = ("mismatch", "replan_rejected")
# The estimated fork tip to face at the episode's end must leave the camera beyond the
# re-observation detector's 0.8 m minimum: camera-face = fork tip-face + 0.331 m on the
# measured chassis, so 0.55 m gives 0.88 m, a few centimetres of estimate error to spare.
RETRY_MIN_FACE_M = 0.55
RETRY_STAND_M = 0.05  # the stand path's length behind the truck (two distinct poses)


def retry_allowed(reason, retries: int, protected: bool, face_distance_m: float) -> bool:
    """Plan D8 S4c-2: a terminal stop becomes a pickup retry when it is a mismatch or a
    refused correction, the episode never started its protection (every tick's estimate
    beyond 0.15 m and no insertion -- a conservative not-entered), the estimate at its end
    is at least RETRY_MIN_FACE_M, and the pickup has not retried yet."""
    return (
        reason in RETRY_REASONS
        and retries < 1
        and not protected
        and math.isfinite(face_distance_m)
        and face_distance_m >= RETRY_MIN_FACE_M
    )


# Plan D8 S4c-1: injections -----------------------------------------------------------------
def biased_site(site, lateral_m: float, yaw_rad: float):
    """A pallet site moved in its own frame: the centre lateral_m along the insertion axis's
    left normal (-sin yaw, cos yaw), the heading turned by yaw_rad about the centre."""
    c, s = math.cos(site.yaw_rad), math.sin(site.yaw_rad)
    yaw = _wrap(site.yaw_rad + yaw_rad)
    return replace(
        site,
        x_m=site.x_m - lateral_m * s,
        y_m=site.y_m + lateral_m * c,
        yaw_rad=math.pi if yaw == -math.pi else yaw,
    )


def biased_observation(
    observation, pallet_depth_m: float, lateral_m: float, yaw_rad: float
):
    """The same rigid move applied to a valid base_link pocket observation about its own
    estimated pallet centre (front midpoint + depth / 2 along the insertion axis): both
    pocket centres turned by yaw_rad about it and moved lateral_m along the axis's left
    normal, the insertion yaw turned; sizes, sigmas, stamp and source kept. The target made
    from it (estimate_pallet_center_m, estimate_world_pallet_site) is biased_site of the
    original's target."""
    from forklift_core.perception.pocket_observation import Pocket

    if observation.status != "valid":
        raise ValueError("only a valid observation can be biased")
    psi = observation.insertion_yaw_rad
    axis = np.array([math.cos(psi), math.sin(psi)])
    normal = np.array([-axis[1], axis[0]])
    left, right = (
        np.asarray(p.center_m, dtype=float)
        for p in (observation.left, observation.right)
    )
    centre = (left[:2] + right[:2]) / 2 + pallet_depth_m / 2 * axis
    c, s = math.cos(yaw_rad), math.sin(yaw_rad)
    turn = np.array([[c, -s], [s, c]])

    def move(pocket, point):
        xy = centre + turn @ (point[:2] - centre) + lateral_m * normal
        return Pocket(
            (float(xy[0]), float(xy[1]), float(point[2])),
            pocket.width_m,
            pocket.height_m,
        )

    yaw = _wrap(psi + yaw_rad)
    return replace(
        observation,
        left=move(observation.left, left),
        right=move(observation.right, right),
        insertion_yaw_rad=math.pi if yaw == -math.pi else yaw,
    )


# Input files and arguments, by content (shared with tools/s4_drive_terms.py).
def snapshot_relative(value):
    """An argument path inside a snapshot, from the snapshot root (runs from different
    snapshots name the same file differently)."""
    if isinstance(value, str) and "/snapshots/" in value:
        rest = value.split("/snapshots/", 1)[1]
        return rest.split("/", 1)[1] if "/" in rest else rest
    return value


def snapshot_root(arguments: dict) -> Path | None:
    """The snapshot a run ran from, read off its absolute snapshot paths."""
    for value in arguments.values():
        if isinstance(value, str) and "/snapshots/" in value:
            head, rest = value.split("/snapshots/", 1)
            return Path(head) / "snapshots" / rest.split("/", 1)[0]
    return None


# Arguments naming inputs the run must have read: both sides must resolve and match.
REQUIRED_FILE_ARGUMENTS = (
    "base_scene",
    "pallet_urdf",
    "pallet_geometry",
    "forklift_urdf",
    "settings",
    "factory_layout",
    "lidar",
    "obstacle_layer",
    "pallet_prior",
)
FILE_SUFFIXES = (".json", ".yaml", ".yml", ".usd", ".usda", ".urdf", ".npz")
TEXT_SUFFIXES = (".json", ".yaml", ".yml")
REFERENCE = re.compile(r"[A-Za-z0-9_./-]+\.(?:json|ya?ml|usda?|urdf|npz)\b")


def argument_path(value, root: Path | None) -> Path | None:
    """The path an argument names (relative ones from the snapshot root), or None when
    it is not a path (a URL, a name) or a relative one has no root."""
    if not isinstance(value, str) or "://" in value:
        return None
    if "/" not in value and not value.endswith(FILE_SUFFIXES):
        return None
    path = Path(value)
    if not path.is_absolute():
        if root is None:
            return None
        path = root / path
    return path


def file_sha256(path: Path) -> str:
    import hashlib

    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for block in iter(lambda: handle.read(1 << 20), b""):
            digest.update(block)
    return digest.hexdigest()


def label_of(path: Path, root: Path | None) -> str:
    if root is not None:
        try:
            return path.resolve().relative_to(root.resolve()).as_posix()
        except ValueError:
            pass
    return str(path)


def config_paths(data) -> list[str]:
    """Every string value of a parsed YAML/JSON document that names a file by a relative
    or absolute path -- what a loader can read (config/obstacle_layer_single.yaml's
    odometry_age). Comments are not values, so paths mentioned in them are not inputs."""
    if isinstance(data, dict):
        return [p for v in data.values() for p in config_paths(v)]
    if isinstance(data, list):
        return [p for v in data for p in config_paths(v)]
    return [data] if isinstance(data, str) and REFERENCE.fullmatch(data) else []


def input_files_skipping(
    arguments: dict, root: Path | None, skip
) -> dict[str, str | None]:
    """label -> sha256 (None: missing) of every file an argument names and, transitively,
    every file a YAML or JSON input names as a value (from the snapshot root, else the
    naming file's folder) -- config/obstacle_layer_single.yaml makes the runner read
    config/obstacle_odometry_age.json (Codex S4a-1 ⓪ 4th and 5th reviews). All of them
    are required: the caller refuses a file missing on either side."""
    import yaml

    out: dict[str, str | None] = {}
    queue: list[Path] = []
    for name, value in sorted(arguments.items()):
        if name in skip:
            continue
        path = argument_path(value, root)
        if path is None:
            if name in REQUIRED_FILE_ARGUMENTS:
                out[f"argument {name}"] = None
            continue
        exists = path.is_file()
        out[f"argument {name}"] = file_sha256(path) if exists else None
        if exists and path.suffix in TEXT_SUFFIXES:
            queue.append(path)
    seen: set = set()
    while queue:
        source = queue.pop()
        if source.resolve() in seen:
            continue
        seen.add(source.resolve())
        for ref in sorted(set(config_paths(yaml.safe_load(source.read_text())))):
            path = Path(ref)
            if not path.is_absolute():
                found = [
                    c
                    for c in (
                        (root / ref) if root is not None else None,
                        source.parent / ref,
                    )
                    if c is not None and c.is_file()
                ]
                path = (
                    found[0]
                    if found
                    else (root / ref if root is not None else source.parent / ref)
                )
            label = f"file {label_of(path, root)}"
            if not path.is_file():
                out[label] = None
                continue
            out[label] = file_sha256(path)
            if path.suffix in TEXT_SUFFIXES:
                queue.append(path)
    return out


# Arguments that differ between runs by design: output places, the seed and its noise
# seed (checked equal to each other), the speed under test, instrumentation, D5 (its own
# stops) and the near-tracking options themselves.
RUN_SPECIFIC_ARGUMENTS = (
    "output",
    # stage B2a (2026-12-10): observe-only instrumentation at the insert's end; the motion is unchanged
    "insert_depth_check",
    # plan 2026-11-30-slam-localization-accuracy 6.2: accepts a changed scene's map mismatch, recorded only when given;
    # the scene file itself is still compared by content
    "slam_map_scene_change",
    # path display follow-up 1 (2026-11-14): the overlay's pixel lag is display only, never a sensor input
    "path_display_pixel_lag_s",
    # scene requirements plan (2026-10-27): preflight metadata, not a condition of the run (the arguments the
    # requirements name are compared as before)
    "scene_requirements",
    "requirements_profile",
    "scene_requirements_override",
    # the video encoder's preset (2026-10-27): the videos' file size and encoder CPU, not the run
    "video_preset",
    # the top-down video camera's ceiling clip (2026-11-10, on by default): that camera's picture only, not the run
    "overview_clip",
    "frame_log",
    "slam_feedback",
    "slam_map_dir",
    "seed",
    "slam_noise_seed",
    "approach_straight_speed_mps",
    "measure_safety_stops_m",
    "record_dwell_gaps",
    "record_pocket_frames",
    "pocket_check",
    "near_tracking",
    "near_tracking_stop_at",
    # docs/plans/2026-11-02-near-leg-end-stand-c2.md 2: the near re-observation leg's end stand, before the near capture
    "near_end_stand",
    # docs/plans/2026-11-03-near-end-stand-c2-injection.md 2: its diagnostic detour
    "inject_near_end_detour",
    # docs/plans/2026-11-13-k1-near-loose-arrival.md 2.3: K1's near-leg bounds and its smoke's detour size
    "near_observe_arrival",
    "inject_near_end_detour_size",
    # docs/plans/2026-11-14-loaded-curvature-rule.md 3: the loaded transport curvature rule
    "loaded_curvature_rule",
    # docs/plans/2026-11-16-aisle-short-cusp-arc.md 1: the short curved leg before a cusp as a planner cost
    "short_cusp_arc",
    # docs/validation/2026-11-09-live-riib-v2-lifecycle4-confirmation.md 2: diagnostic dumps only
    "occupied_dumps",
    "near_bounds",
    "near_drive_terms",
    # Plan D8 S4c-1: the injections are checked on their own, not against the measurement.
    "near_inject",
    "near_inject_lateral_m",
    "near_inject_yaw_rad",
    "near_drop_frames_from_m",
    # docs/plans/2026-10-28-near-front-range.md 3.4: the roof-off injection (the missed-handoff stop)
    "near_inject_roof_off",
    # Plan D8 S4c-3: the test-only near-capture heading box and stage-1 switch.
    "near_capture_box_yaw_rad",
    "near_capture_redraw",
    # live-default plan 5d: the launcher's SLAM choice, a label (the mode itself is compared as slam_mode / map_id).
    "slam_choice",
    # survey plan B4a: a scan capture run ends before any mission; its pose list, output and bundle are its own.
    "scan_capture_poses",
    "scan_capture_out",
    "scan_capture_bundle",
    # docs/plans/2026-10-28-adoption-zone-check.md: the check only ends a mission (recorded), never moves the truck
    "adoption_zone_check",
    "adoption_zone_margin_m",
    # B-P2b: the start relocalization's epoch folder (the supervisor's); the condition is start_pose/start_relocalize
    "reloc_dir",
    # A2b-2 (lead approval 2026-12-04): the test-only raised-job injection, checked on its own as near_inject is;
    # recorded only when given, and its result names it (raised_inject)
    "raised_inject",
)
# Arguments added after the measurement runs, each at the value that reproduces them: a run
# holding that value matches measurement records that predate the argument, any other value
# is a difference (2026-10-13: --return-turnaround, off unless given; 2026-10-14: the
# --repeat-at-near-capture diagnostic, off unless given; the --steering-probe diagnostic likewise).
POST_MEASUREMENT_ARGUMENTS = {
                              # 2026-10-21 SLAM localization plan L7: the SLAM mode and the map, read from the run's
                              # verified record (run_condition), never from the bundle's path; every earlier record
                              # mapped online with no map
                              "slam_mode": "mapping", "map_id": None,
                              # 2026-10-21 gyro-heading plan G2 (A): every earlier record had the steering heading
                              "odometry_heading": "steering", "gyro_model": None, "gyro_fault_at": None,
                              "return_turnaround": False, "repeat_at_near_capture": False, "steering_probe": False,
                              "tyre_contact_log": False, "steering_probe_set": "standard",
                              # 2026-11-17 the model dump (plan 2026-11-17-model-symmetry-check): off before
                              "steering_probe_dump": False,
                              # 2026-11-04 steering left-asymmetry plan A10 (--steering-probe only): the drive
                              # geometry's URDF; unset = --forklift-urdf, as every earlier record
                              "probe_geometry_urdf": None,
                              # 2026-10-15: the odometry's encoders; a record without the argument read
                              # the engine-reported rates, so a team-spec run differs from those tables.
                              "encoder_model": "reported",
                              # 2026-10-15: the odometry's own wheel radius; unset = the geometric one
                              # every earlier record integrated with.
                              "odometry_wheel_radius_m": None,
                              # 2026-10-15: M-a0 boundary record (recording only).
                              "record_boundary": False,
                              # 2026-10-16: M-a3 mission commands; a run with a schedule is refused below.
                              "mission_commands": None,
                              # 2026-10-25: the deterministic-run switch (plan D0) -- compared, its absence off
                              "deterministic": False,
                              # 2026-10-17: M-c live runs -- off unless given; a live run is not a measurement run.
                              "live": False, "live_port_file": None, "live_host": "127.0.0.1", "live_factor": 1.0,
                              "live_lease_timeout_s": 5.0, "live_web_root": None, "live_test_step_delay_ms": 0.0,
                              "live_test_stop_in_capture": False, "live_test_camera_freeze": None,
                              "live_test_far_zone_offset_m": None,  # 2026-10-22: the live far rejection test
                              "session": False,  # 2026-10-22: a session scene file (live only, refused with near tracking)
                              "live_test_marker": False, "live_camera_latency_bound_s": None,
                              "live_camera_pixel_lag_s": 0.2, "live_test_permit_compare": False, "live_test_no_pallet_permit": False,
                              "live_test_recovery_blocked": None, "live_test_return_correction_drops": 0,
                              "live_test_push_pallet": None, "live_test_fail_at": None, "live_test_kill_worker": False,
                              "live_epoch": None,
                              "live_test_scan_silence": None,
                              "live_test_prep_renders": 0, "live_test_prep_wait_s": 0.0,  # 2026-11-09: plan 5.24
                              "live_capture_dump": "sync",  # 2026-11-09: real-time plan G2-1a (live only)
                              "lidar_cast": "loop",  # 2026-11-09: real-time plan G3-1d
                              # 2026-11-10: real-time plan 5.28 G3-1e (live only; refused with --near-tracking)
                              "layer_worker": "off", "layer_worker_k": 3, "layer_worker_timeout_s": 0.5,
                              "layer_worker_cpus": "off",
                              # 2026-11-11: the latency test (docs/plans/2026-11-11-latency-tolerance.md; A refused
                              # with --near-tracking, B live only)
                              "latency_slam": "off", "latency_layer": "off", "latency_seed": None,
                              "latency_plan_ms": 0.0,
                              "layer_latency_budget": None, "layer_latency_budget_s": None,  # 2026-11-11: the layer latency budget (None: off)
                              # 2026-10-18: the persistent console (a fixed port, a supervisor's restarts)
                              "live_port": 0, "live_supervised": False,
                              # 2026-10-18: the far recognition (docs/plans/2026-10-18-isaac-recognition-far-capture.md);
                              # only "off" reproduces the measurement runs before it -- a far run needs drive terms
                              # measured under far (docs/plans/2026-10-27-insertion-lateral-drift.md 5.3).
                              "recognition": "off", "recognition_frame_every": 24,
                              "recognition_pixel_lag_steps": 0, "recognition_no_drive_frames": False,
                              # 2026-10-19: stage 3's learned proposals (a far run only)
                              "recognition_proposals": "oracle", "recognition_onnx": None,
                              "recognition_tau": None, "recognition_conf": 0.05,
                              "recognition_learned_python": None,
                              "recognition_providers": "CPUExecutionProvider",
                              "recognition_timeout_s": 10.0, "recognition_threads": 4,
                              "recognition_device_id": 0,
                              # 2026-10-24: the far target's occupancy exclusion (a far run only, refused with near
                              # tracking; docs/plans/2026-10-24-far-target-occupancy.md)
                              "recognition_occupancy_margin_m": 0.05,
                              # 2026-10-20: the bottom-deck side evidence (docs/plans/2026-10-19-bottom-deck-side-
                              # evidence.md); off reproduces every earlier record, on is a condition of its own.
                              "bottom_deck_check": "off",
                              # 2026-10-20: the Isaac check's grounded article (evaluation only)
                              "pallet_article": "nominal",
                              # 2026-10-20: --layout scene's file (the Riibotics demo scenes); unset in every earlier run.
                              "scene_file": None,
                              # 2026-10-22: the near capture's expected site and the untracked re-draw's lateral box
                              # (docs/plans/2026-10-22-near-recapture-scenes.md); off / 0.05 in every earlier run.
                              "near_capture_expected": "off", "near_capture_redraw_lateral_m": 0.05,
                              # 2026-10-28 far-target-binding F1: changes what is adopted -- a condition
                              "far_capture_expected": "off",
                              # 2026-10-22 task C: the check-off near lower waiver; gate in every earlier run.
                              "near_capture_lower": "gate",
                              # 2026-11-06 near-capture plane refit arms: the frozen near detections in every earlier
                              # run; a set value changes what the near capture adopts -- a condition
                              "near_capture_refit": 0, "near_capture_ransac_iterations": 200,
                              # 2026-10-27 C3 (insertion lateral drift T2): the second near capture's gap; unset in
                              # every earlier run (and refused with near tracking).
                              "near_recapture_gap_m": None,
                              # 2026-10-22 trailer exit: the transport exit prefix; off in every earlier run.
                              "exit_clearance_m": None,
                              # 2026-10-23 P1c: the searches' LiDAR keepout; 0 in every earlier run.
                              "lidar_keepout_m": 0.0,
                              # 2026-10-22 open-zone docking D2: the sim-only weak-direction docking acceptance; off before.
                              "docking_acceptance": "information",
                              # 2026-11-04 line2 robustness: the degenerate-continue branch and its stress tools; off
                              # (absent) in every earlier run -- on is a different condition
                              "docking_degenerate_continue": "off", "inject_round1_degenerate": False,
                              "destination_prior_error_along_m": 0.0,
                              # 2026-10-23 scene replan plan 4: the diagnostic control-pose shift at a cusp; off before.
                              "inject_cusp_offset_m": None,
                              # 2026-10-24 leg-end plan 3: the diagnostic observe-end shift and return stall budget.
                              "inject_observe_end_offset_m": None, "diag_return_stall_budget": None,
                              # 2026-10-24 P6: the permission-stop replan; a scene layout's only, so on reproduces
                              # every earlier (bay layout) measurement run.
                              "permit_stop_replan": "on",
                              # 2026-10-24: the start-band release; off in every earlier run.
                              "start_band_release": "off",
                              # 2026-10-25: the P6 escape's own start-pad release; off in every earlier run.
                              "escape_start_release": "off",
                              # 2026-10-25 leg-failures B1/B2: the D7 re-approach's curvature and cruise caps; unset
                              # in every earlier run.
                              "d7_reapproach_curvature_inv_m": None, "d7_reapproach_cruise_mps": None,
                              # 2026-10-26: the first far observation's start backoff; off in every earlier run.
                              "observe_start_backoff": "off",
                              # 2026-11-17 the goal creep band and the cusp_pose replan retry (plan
                              # 2026-11-17-goal-band-and-cusp-retry): off in every earlier run
                              "goal_creep_band": "off", "cusp_replan_retry": "off",
                              # 2026-10-27: the return-start backoff; off in every earlier run.
                              "return_start_backoff": "off",
                              # 2026-10-25 re-approach hold plan H1: off in every earlier run.
                              "d7_reapproach_hold": "off",
                              # 2026-10-31 return cusp replan plan D1/D2: off / the earlier 2 in every earlier record
                              "return_cusp_replans": 0, "transport_cusp_replans": 2,
                              # 2026-11-01 standstill wheel hold plan S0/S1: off / no probe log in every earlier record
                              "stand_wheel_hold": "off", "stand_probe_log": None,
                              # 2026-10-25: the low-clearance guard; off in every earlier run.
                              "low_clearance_guard": "off", "low_clearance_margin_m": 0.05,
                              "low_clearance_deviation_m": 0.02,
                              # 2026-10-25: the restart confirmation after an occupied stop; off in every earlier run.
                              "restart_confirm_scans": 0,
                              # 2026-10-27 escape presteer plan D1, D2: the start band's width (unset: the
                              # envelope + half a step) and the presteer before an escape; unset / off before.
                              "start_band_m": None, "escape_presteer": "off",
                              # 2026-10-28 exit-prefix exemption: off in every earlier run.
                              "exit_prefix_exempt": "off",
                              # 2026-10-29 B-P2b (start relocalization plan 1.4): every earlier run started at the
                              # scene's start, known; a relocalizing run from elsewhere is another condition
                              "start_pose": None, "start_relocalize": False,
                              # 2026-11-09 the repro batch's H0: a known start at a placed pose; none before
                              "start_known": False,
                              # B-P2c: the operator's options of a relocalizing run; none before
                              "reloc_unattended": False, "reloc_operator_timeout_s": None,
                              # 2026-11-03 the unconfirmed position check (plan 2026-11-02-unconfirmed-runner): off
                              # in every earlier run
                              "pose_check": "off", "pose_check_bounds": None,
                              # 2026-11-06 the wrong-estimate injection (plan 2026-11-06-unconfirmed-validation 1.2)
                              "reloc_inject": None, "pose_check_contacts": False,
                              # 2026-11-16 the observation move (plan 2026-11-16-reloc-observe-move): off before
                              "reloc_observe_move": 0.0,
                              # 2026-11-18 the F2 tyre contact (user decision): the near contract was measured rigid
                              "tyre_contact": "off",
                              "pose_shadow_audit": False, "correction_inject": None,
                              # 2026-11-07 the lead's item 3b-c: records only, off in every earlier run
                              "pose_diag_capture": False,
                              # 2026-11-08 the vehicle-side F1 block (plan 2026-11-08-f1-vehicle-block 2.5): no earlier
                              # run had it (none placed a start and ran a mission)
                              "operator_placed_auto": "allow",
                              # 2026-12-10 the real-truck defects (plan 2026-12-10-sim-real-defects): none before
                              "steer_backlash_rad": None, "wheel_slip_seed": None, "wheel_radius_error": None,
                              "wheel_spin_seed": None, "steer_play_learn": "off",
                              # plan 2026-12-10-sim-real-defects 3.4: no earlier run scaled its curvature
                              "steer_half_play_rad": 0.0}
# Arguments that only add records to a run (M-a0 boundary record, docs/plans/2026-10-15-m-a05-boundary.md
# section 5): any value matches the measurement condition. The recorder only reads (values are copied before
# a call runs), so what it can change is wall-clock timing, to which runs are already sensitive (render
# readiness, map callbacks, planning deadlines); a run with it on applies the bounds but is never a bounds
# measurement run.
RECORDING_ONLY_ARGUMENTS = frozenset({"record_boundary", "record_boundary_format", "pose_diag_capture"})
CONDITION_FIELDS = (
    "settings_synthetic",
    "detector_params",
    "planner_config",
    "travel_planner_config",
    "lidar_synthetic",
    "chassis_model",
)


SPEED_DEPENDENT_TRACKER_FIELDS = (
    ("approach", "cruise_speed_mps"),
)  # the speed under test


# Follower fields added after runs were recorded, with the value every earlier run had: a
# record without one is read as that default (Codex fix A implementation review 1 P2: the
# measured contract and old records otherwise all differ). A run that sets the field (the
# observe tracker's hold, 0.08) still differs from a record without it.
TRACKER_FIELDS_ADDED = {"cusp_heading_pending_rad": None,  # EPAL 6 fork spacing plan, fix A
                        "short_end_m": None, "short_final": False,  # docs/plans/2026-12-29-leg-ends.md
                        "cusp_end_mps": None}  # docs/plans/2026-12-31-cusp-ends.md


def tracker_configs_shared(configs) -> dict | None:
    """The follower configs without the fields that follow the straight speed under test
    (between the 0.055 and 0.08 m/s measurement runs only approach.cruise_speed_mps
    differs)."""
    if not isinstance(configs, dict):
        return None
    out = {k: dict(v) if isinstance(v, dict) else v for k, v in configs.items()}
    for phase, field in SPEED_DEPENDENT_TRACKER_FIELDS:
        if isinstance(out.get(phase), dict):
            out[phase].pop(field, None)
    return out


def tracker_config_problems(expected, observed) -> list[str]:
    """The followers' configs (speed fields aside) against the measurement runs', a field
    added since read as its earlier value on either side (TRACKER_FIELDS_ADDED)."""
    want, have = tracker_configs_shared(expected), tracker_configs_shared(observed)
    if want is None or have is None:
        return ["tracker_configs missing"]
    want, have = (
        {k: {**TRACKER_FIELDS_ADDED, **v} if isinstance(v, dict) else v for k, v in c.items()}
        for c in (want, have)
    )
    return [
        f"tracker_configs {phase} differs from the measurement runs"
        for phase in sorted(set(want) | set(have))
        if want.get(phase) != have.get(phase)
    ]


def contract_arguments(arguments: dict) -> dict:
    """The arguments a run must share with the measurement runs (paths inside a snapshot
    from the snapshot root)."""
    return {
        k: snapshot_relative(v)
        for k, v in arguments.items()
        if k not in RUN_SPECIFIC_ARGUMENTS
    }


# the raw localization arguments: their meaning (slam_mode, map_id) is compared instead (SLAM localization plan L7)
SLAM_MAP_ARGUMENTS = ("slam_map_bundle", "expected_map_id")


def slam_semantics(result: dict) -> dict:
    """``slam_mode`` and ``map_id`` of a run: localization on the map its runner verified, else online mapping."""
    record = result.get("slam_map") or {}
    if record.get("mode") == "localization":
        return {"slam_mode": "localization", "map_id": record.get("map_id")}
    return {"slam_mode": "mapping", "map_id": None}


# Files the far recognition reads by a fixed path, not through an argument (sim/isaac/far_recognition_runtime.py:
# its track bounds, the site load defaults and every known shape's geometry, a test-article variant included): a far
# run's condition compares them by content, with the files they name (Codex near-remeasure tools review P2). A run
# without the far recognition records none of them, so every earlier condition reads as before.
FAR_RECOGNITION_FILES = (
    "config/recognition_track_bounds.yaml",
    "config/site_load_defaults.yaml",
    "config/pallet_geometry_epal6.yaml",
    "config/pallet_geometry_t11_06.yaml",
    "config/pallet_geometry_t11_06_d600.yaml",
)


def far_recognition_files(root: Path | None) -> dict[str, str | None]:
    """label -> sha256 (None: missing) of FAR_RECOGNITION_FILES and, transitively, the files they name; without a
    snapshot root none can be read, and a missing file is refused (condition_problems)."""
    if root is None:
        return {f"far-recognition {rel}": None for rel in FAR_RECOGNITION_FILES}
    named =input_files_skipping({f"far {rel}": rel for rel in FAR_RECOGNITION_FILES}, root, ())
    # every label in its own namespace, the files they name too: with the runner's checkout as root, a file of the
    # same relative path in the working directory is another input (Codex near-remeasure round 4 P2)
    return {
        "far-recognition " + (label.removeprefix("argument far ") if label.startswith("argument far ") else label): v
        for label, v in named.items()
    }


# The travel_planner_config of a run whose layout has no travel config of its own (bay, scene): its travel legs plan
# with planner_config (run_transport.py, travel_config None). Near tracking re-measure, riib line_1_m.
NO_TRAVEL_PLANNER_CONFIG = {"absent": "the layout's travel legs plan with planner_config"}


def run_condition(result: dict, root: Path | None, far_root: Path | None = None) -> dict:
    """What a run is measured under, as tools/s4_drive_terms.py exports it and the runner
    checks it: its shared arguments, recorded settings, follower configs (speed fields
    aside) and input files by content -- an argument naming a file is compared by that
    file's content, not by how its path is written (Codex S4a-1 2nd review P3). The far
    recognition's fixed files are read from ``far_root`` (default ``root``): the runner
    passes its own checkout, where far_recognition_runtime reads them, which need not be
    its working directory (Codex near-remeasure round 3 P2)."""
    arguments = {k: v for k, v in (result.get("arguments") or {}).items() if k not in SLAM_MAP_ARGUMENTS}
    arguments.update(slam_semantics(result))
    files = input_files_skipping(arguments, root, RUN_SPECIFIC_ARGUMENTS)
    if arguments.get("recognition") == "far":
        files.update(far_recognition_files(root if far_root is None else far_root))
    by_content = {
        label.removeprefix("argument ")
        for label in files
        if label.startswith("argument ")
    }
    return {
        "arguments": {
            k: v
            for k, v in contract_arguments(arguments).items()
            if k not in by_content
        },
        **{name: result.get(name) for name in CONDITION_FIELDS},
        # Only the factory layout records a travel config of its own; a bay or scene run's travel legs plan with
        # planner_config (compared above), so its absence is that run's condition, not an unrecorded field.
        **({"travel_planner_config": NO_TRAVEL_PLANNER_CONFIG}
           if result.get("travel_planner_config") is None and arguments.get("layout") in ("bay", "scene") else {}),
        # The URDF by content (input_files), not by its path string.
        "chassis_model": {
            k: v
            for k, v in (result.get("chassis_model") or {}).items()
            if k != "forklift_urdf"
        }
        or None,
        "tracker_configs": tracker_configs_shared(result.get("tracker_configs")),
        "input_files": files,
    }


# docs/plans/2026-11-14-path-display-perception-leak.md 2 (lead decision 2026-11-14): intended, not a fault
PATH_DISPLAY_REFUSAL = (
    " (intended: runs before the path display fix of 2026-11-14 rendered the planned-path line into the perception"
    " cameras, so a run on either side of it is not compared with the other; measure again on the new baseline --"
    " docs/plans/2026-11-14-path-display-perception-leak.md)"
)


def condition_problems(expected: dict, observed: dict, skip=()) -> list[str]:
    """Differences between the measurement runs' condition and this run's (both JSON);
    ``skip`` names fields checked elsewhere (the runner checks tracker_configs once the
    mission is planned)."""
    problems = []
    for name in sorted((set(expected) | set(observed)) - set(skip)):
        want, have = expected.get(name), observed.get(name)
        if (
            name in ("arguments", "input_files")
            and isinstance(want, dict)
            and isinstance(have, dict)
        ):
            for key in sorted(set(want) | set(have)):
                if (
                    name == "arguments"
                    and key not in want
                    and key in POST_MEASUREMENT_ARGUMENTS
                    and have.get(key) == POST_MEASUREMENT_ARGUMENTS[key]
                ):
                    continue
                if name == "arguments" and key in RECORDING_ONLY_ARGUMENTS:
                    continue
                if want.get(key) != have.get(key) or (
                    name == "input_files" and have.get(key) is None
                ):
                    problems.append(f"{name} {key} differs from the measurement runs"
                                    + (PATH_DISPLAY_REFUSAL if name == "arguments" and key == "path_display" else ""))
        elif want != have or want is None:
            problems.append(f"{name} differs from the measurement runs")
    return problems


# The bounds file's condition the run must match (plan S4a, 적용 계약).
# The pallet geometry and URDF are compared by content (ASSET_HASH_KEYS), not by how
# their paths are written (Codex S4a-1 3rd review P3).
CONDITION_KEYS = (
    "video",
    "fps",
    "mount",
    "camera",
    "rear_axle_offset_m",
)
ASSET_HASH_KEYS = (
    "pallet_geometry_sha256",
    "forklift_urdf_sha256",
    "pallet_urdf_sha256",
)


def contract_problems(condition: dict, observed: dict) -> list[str]:
    """Why this run may not use the measured bounds (empty: it may). ``observed`` holds the
    CONDITION_KEYS as the runner records them in the pocket-frame meta, the asset hashes,
    ``seed`` / ``slam_noise_seed`` and ``slam_feedback``."""
    problems = []
    for key in CONDITION_KEYS:
        if observed.get(key) != condition.get(key):
            problems.append(f"{key} differs from the bounds condition")
    hashes = condition.get("source_sha256") or {}
    for key in ASSET_HASH_KEYS:
        if observed.get(key) is None or observed.get(key) != hashes.get(key):
            problems.append(f"{key} differs from the bounds condition")
    if not observed.get("slam_feedback"):
        problems.append("tracking needs --slam-feedback")
    if observed.get("slam_noise_seed") is None or observed.get(
        "slam_noise_seed"
    ) != observed.get("seed"):
        problems.append("the SLAM odometry noise seed must be the scene seed")
    return problems


__all__ = [
    "BUDGET_M",
    "RETRY_MIN_FACE_M",
    "RETRY_REASONS",
    "RETRY_STAND_M",
    "retry_allowed",
    "CORRECTION_MAX_YAW_RAD",
    "CORRECTION_POINTS_M",
    "Budget",
    "CommandWindow",
    "CorrectionState",
    "biased_observation",
    "biased_site",
    "correction_installed",
    "correction_update",
    "corrections_missed",
    "path_digest",
    "PREDICT_KAPPA_PAD",
    "PREDICT_LOSS_M",
    "PREDICT_LOSS_PER_RAD",
    "PREDICT_POINT_M",
    "PREDICT_RULES",
    "prediction_disposition",
    "protection_prediction",
    "DriveTerms",
    "RearHistory",
    "blade_gaps",
    "carriage_gaps",
    "carriage_uncertainty_m",
    "carried_face",
    "StopState",
    "condition_problems",
    "contract_arguments",
    "corner_sweep_factor",
    "decide_stop",
    "gap_threshold_m",
    "lateral_sweep_m",
    "entered",
    "stop_distance_m",
    "tracker_config_problems",
    "contract_problems",
    "face_min_x_m",
    "run_condition",
    "quantize_depth_mm",
    "result_wait_s",
    "section_entered",
    "travel_budget",
]
