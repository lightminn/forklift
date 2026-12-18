"""The operating REAL run's case A and run time (docs/plans/2026-11-26-real-operating-assembly.md 2.4 and 2.2; unlock
U3b-1). Pure rules the loop and the assembly apply on the operating run only -- no new case classifier: case A is the
approved placement and path.

- ``placement_refusal``: the submitted pallet's registered pose within ``PLACE_TOL_M`` / ``PLACE_TOL_RAD`` of S10-A's
  ``check_pallet_pose``.
- ``corridor`` / ``path_refusal``: the adopted plan's ``approach`` and ``insert`` (the stages S10 drives; ``extract``
  is always planned in reverse and never driven) go forward only and stay within ``CORRIDOR_HALF_M`` of the approved
  corridor -- the segment from S10-A's taped start (rear axle) to the insert end fixed by the approved placement and
  the geometry's ``inserted_offset_m`` (never taken back from the adopted plan's own end).
- ``remaining_s``: the run's time left on its single deadline.
- ``full_transport_budget_s``: the submit's margin when the run carries the pallet on (transport plan PR-a 10).

The start check (the rear axle within the loop's start tolerance) is the loop's own ``_off_start``, which the operating
run applies whatever the ``start_pose`` bypass says."""

from __future__ import annotations

import math
from dataclasses import dataclass, field

PLACE_TOL_M = 0.10
PLACE_TOL_RAD = math.radians(5.0)
CORRIDOR_HALF_M = 0.10
# provisional run-time margins (plan 2.2; autonomy.yaml may set them): a submit needs this much time left, and the
# insert's entry and every resume inside it this much
MISSION_TIME_BUDGET_S = 300.0
INSERT_TIME_MIN_S = 120.0
DRIVEN_STAGES = ("approach", "insert")


def _gap(a, b) -> tuple:
    d = math.hypot(float(a[0]) - float(b[0]), float(a[1]) - float(b[1]))
    yaw = abs(math.remainder(float(a[2]) - float(b[2]), math.tau))
    return d, yaw


def placement_check(pallet_pose, check_pose) -> tuple:
    """(reason or None, figures): ``case_a:placement`` when the registered pallet is off the approved placement, with
    ``{d_m, yaw_deg, tol_m, tol_deg}``; ``case_a:placement_unset`` (no figures) when either pose is missing. Refusal
    bundle 2 (plan 1.3): the placement is warned, the unset one stays refused -- the caller decides."""
    if pallet_pose is None or check_pose is None:
        return "case_a:placement_unset", {}
    d, yaw = _gap(pallet_pose, check_pose)
    fig = {"d_m": float(d), "yaw_deg": float(math.degrees(yaw)), "tol_m": float(PLACE_TOL_M),
           "tol_deg": float(math.degrees(PLACE_TOL_RAD))}
    return ("case_a:placement" if d > PLACE_TOL_M or yaw > PLACE_TOL_RAD else None), fig


def placement_refusal(pallet_pose, check_pose) -> str | None:
    """``case_a:placement`` when the registered pallet is off the approved placement, ``case_a:placement_unset`` when
    either is missing -- placement_check's reason, spelled out so the console's reason scan reads its literals."""
    if pallet_pose is None or check_pose is None:
        return "case_a:placement_unset"
    d, yaw = _gap(pallet_pose, check_pose)
    return "case_a:placement" if d > PLACE_TOL_M or yaw > PLACE_TOL_RAD else None


def corridor(start_rear, check_pallet_pose, inserted_offset_m: float) -> tuple:
    """((x0, y0), (x1, y1)): the start's rear axle to the insert end's rear axle on the approved placement
    (``pallet_mission.site_poses``: the pallet centre less the offset along its yaw)."""
    px, py, pyaw = (float(v) for v in check_pallet_pose)
    end = (px - float(inserted_offset_m) * math.cos(pyaw), py - float(inserted_offset_m) * math.sin(pyaw))
    return (float(start_rear[0]), float(start_rear[1])), end


def _off_segment(p, a, b) -> float:
    ax, ay = a
    bx, by = b
    vx, vy = bx - ax, by - ay
    n2 = vx * vx + vy * vy
    s = 0.0 if n2 == 0.0 else max(0.0, min(1.0, ((p[0] - ax) * vx + (p[1] - ay) * vy) / n2))
    return math.hypot(p[0] - (ax + s * vx), p[1] - (ay + s * vy))


@dataclass
class PathCheck:
    """``path_check``'s answer: the structural refusals (kept), the warnings (refusal bundle 2) and the figures."""
    refusals: list = field(default_factory=list)
    warnings: list = field(default_factory=list)
    figures: dict = field(default_factory=dict)


def _piece_lengths(poses) -> list:
    """The planar length of each sample-to-sample piece: ``out[i]`` is ``i-1 -> i`` (``out[0]`` is 0)."""
    out = [0.0]
    for a, b in zip(poses[:-1], poses[1:]):
        out.append(math.hypot(float(b[0]) - float(a[0]), float(b[1]) - float(a[1])))
    return out


def path_check(plan, segment, *, d5_lead_m: float) -> PathCheck:
    """Every driven stage read to its end (refusal bundle 2, plan 1.3; Codex plan round 1 P2-2: a warning never hides
    a later refusal).

    Refusals (structural): ``case_a:<stage>_missing``; ``case_a:insert_reverse`` (the insert is planned forward and
    the cargo record and recovery assume it); ``case_a:approach_reverse_in_d5_lead`` -- a reverse piece whose end
    sample lies within ``d5_lead_m`` (equal included) of the approach's end, measured as the sum of the
    sample-to-sample planar lengths (the tracker's ``remaining_to_goal_m``), because the first-frame stand and the D5
    exemption open on that remaining length whether or not the last reverse is done (``core._known_first_frame``).

    Warnings: ``case_a:<stage>_outside_corridor`` and ``case_a:approach_reverse``. ``directions[i]`` is the
    direction of the piece ``i-1 -> i`` (``directions[0]`` a copy, never counted). Figures: ``max_off_m`` and its
    ``stage``, ``half_m``, ``reverse_m`` (the approach's reverse pieces summed), ``reverse_after_m`` (the way before
    the first of them; None without one), ``reverse_runs_m`` (each run of consecutive reverse pieces on its own, in
    the order driven: the sum does not say whether the approach backs up once or twice, ws1 30229)."""
    out = PathCheck(figures={"max_off_m": 0.0, "stage": None, "half_m": float(CORRIDOR_HALF_M), "reverse_m": 0.0,
                             "reverse_after_m": None, "reverse_runs_m": []})
    for name in DRIVEN_STAGES:
        stage = getattr(plan, name, None)
        poses = getattr(stage, "poses", None)
        if stage is None or poses is None or len(poses) == 0:
            out.refusals.append(f"case_a:{name}_missing")
            continue
        dirs = getattr(stage, "directions", None)
        pieces = _piece_lengths(poses)
        rev = [] if dirs is None else [i for i in range(1, min(len(dirs), len(poses))) if int(dirs[i]) < 0]
        worst = max(_off_segment((float(p[0]), float(p[1])), *segment) for p in poses)
        if worst > out.figures["max_off_m"]:
            out.figures["max_off_m"], out.figures["stage"] = float(worst), name
        if worst > CORRIDOR_HALF_M + 1e-9:
            out.warnings.append(f"case_a:{name}_outside_corridor")
        if rev and name == "insert":
            out.refusals.append("case_a:insert_reverse")
        elif rev:
            out.figures["reverse_m"] = float(sum(pieces[i] for i in rev))
            out.figures["reverse_after_m"] = float(sum(pieces[1:rev[0]]))
            runs = []
            for k, i in enumerate(rev):
                if k == 0 or i != rev[k - 1] + 1:
                    runs.append(0.0)
                runs[-1] += pieces[i]
            out.figures["reverse_runs_m"] = [float(r) for r in runs]
            out.warnings.append("case_a:approach_reverse")
            tail = [0.0] * len(poses)  # the sample-to-sample length from sample i to the stage's end
            for i in range(len(poses) - 2, -1, -1):
                tail[i] = tail[i + 1] + pieces[i + 1]
            if any(tail[i] <= float(d5_lead_m) + 1e-9 for i in rev):
                out.refusals.append("case_a:approach_reverse_in_d5_lead")
    return out


def path_refusal(plan, segment) -> str | None:
    """The first case-A breach of the adopted plan's driven stages, or None. A stage missing is a breach too."""
    for name in DRIVEN_STAGES:
        stage = getattr(plan, name, None)
        poses = getattr(stage, "poses", None)
        if stage is None or poses is None or len(poses) == 0:
            return f"case_a:{name}_missing"
        dirs = getattr(stage, "directions", None)
        if dirs is not None and any(int(d) < 0 for d in dirs):
            return f"case_a:{name}_reverse"
        for p in poses:
            if _off_segment((float(p[0]), float(p[1])), *segment) > CORRIDOR_HALF_M + 1e-9:
                return f"case_a:{name}_outside_corridor"
    return None


FULL_TRANSPORT_LEGS = ("extract", "transport", "withdraw", "return_home")
FULL_TRANSPORT_ANSWERS = 3  # lifted, settled, withdrawn
ANSWER_S = 60.0
LEG_TIME_FACTOR = 3.0


def full_transport_budget_s(base_s: float, lengths_m: dict, speeds_mps: dict, *, lift_target_m: float,
                            lift_rate_mps: float) -> float:
    """The submit's run-time margin with the full transport (transport plan PR-a 10): ``base_s`` (S10's: approach,
    insert, lift) plus ``LEG_TIME_FACTOR`` times the reference plan's carry and return legs at their stage speeds and
    the lowering at the lift rate, plus ``ANSWER_S`` for each operator answer. A leg the reference plan lacks is a
    ``ValueError`` naming it. A time limit stays a stop-side protection (the 2026-12-05 decision keeps it)."""
    missing = [name for name in FULL_TRANSPORT_LEGS if name not in lengths_m or name not in speeds_mps]
    if missing:
        raise ValueError(f"full_transport_budget:{','.join(missing)}")
    drive_s = sum(float(lengths_m[name]) / float(speeds_mps[name]) for name in FULL_TRANSPORT_LEGS)
    lower_s = float(lift_target_m) / float(lift_rate_mps)
    return float(base_s) + LEG_TIME_FACTOR * (drive_s + lower_s) + FULL_TRANSPORT_ANSWERS * ANSWER_S


def remaining_s(deadline_ns, now_ns: int) -> float:
    """Seconds left before the run's deadline (infinite with none)."""
    return math.inf if deadline_ns is None else (int(deadline_ns) - int(now_ns)) / 1e9


__all__ = ["ANSWER_S", "CORRIDOR_HALF_M", "DRIVEN_STAGES", "FULL_TRANSPORT_ANSWERS", "FULL_TRANSPORT_LEGS",
           "INSERT_TIME_MIN_S", "LEG_TIME_FACTOR", "MISSION_TIME_BUDGET_S", "PLACE_TOL_M", "PLACE_TOL_RAD", "PathCheck",
           "corridor", "full_transport_budget_s", "path_check", "path_refusal", "placement_check", "placement_refusal",
           "remaining_s"]
