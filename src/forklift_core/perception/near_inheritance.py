"""Whether a raised job's near capture inherits the far support evidence (docs/plans/2026-12-04-lift-height-a2b-
perception.md 2.5).

The near detector's expected-site gate returns one row per candidate pattern (``ExpectedCandidate``) but not which row
it selected. The adopted row is found again from the accepted observation's two pockets, by the same implied centre
and yaw the gate computed. Rows on one plane whose implied centres lie within ``LINK_M`` and whose axes lie within
``LINK_AXIS_RAD`` of each other are chained (single link) into one hypothesis. The far evidence carries over only when
exactly one hypothesis has a row within ``INHERIT_RADIUS_M`` / ``INHERIT_AXIS_RAD`` of the far reference (moved into
the capture's ``base_link``), that hypothesis holds the adopted row, and its centres span no more than ``SPAN_M``.
Anything else is ``support_unverified``: a rejection on the safe side (plan 2.8: the detector also counts rows that
could not have been adopted).
"""

from __future__ import annotations

import math

from .pocket_observation import yaw_difference_rad

LINK_M = 0.05
LINK_AXIS_RAD = math.radians(15.0)
SPAN_M = 0.10  # a wider component may mix two pallets
INHERIT_RADIUS_M = 0.20  # the gate's default radius; the launcher's waive filter is 0.15 and lies inside it
INHERIT_AXIS_RAD = math.radians(15.0)
ROW_MATCH_M = 0.001
ROW_MATCH_RAD = 0.01


def implied_site(observation, depth_m: float) -> tuple[float, float, float]:
    """The pallet centre (x, y) and insertion yaw a valid observation implies: its pockets' front midpoint moved half
    the prior's depth along its insertion yaw (``pocket_detector._pattern_site``)."""
    yaw = float(observation.insertion_yaw_rad)
    fx = (observation.left.center_m[0] + observation.right.center_m[0]) / 2
    fy = (observation.left.center_m[1] + observation.right.center_m[1]) / 2
    return fx + depth_m / 2 * math.cos(yaw), fy + depth_m / 2 * math.sin(yaw), yaw


def _off(row, x, y, yaw) -> tuple[float, float]:
    return (math.hypot(row.centre_m[0] - x, row.centre_m[1] - y), abs(yaw_difference_rad(row.yaw_rad, yaw)))


def adopted_row(rows, site) -> int | None:
    """The one row within 1 mm and 0.01 rad of the adopted observation's implied site, else None."""
    x, y, yaw = site
    hits = [i for i, r in enumerate(rows) if (lambda d: d[0] <= ROW_MATCH_M and d[1] <= ROW_MATCH_RAD)(_off(r, x, y, yaw))]
    return hits[0] if len(hits) == 1 else None


def components(rows) -> list[list[int]]:
    """Single-link components of the rows on each plane (row indices, ascending; components by their first row)."""
    parent = list(range(len(rows)))

    def root(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i

    for i, a in enumerate(rows):
        for j in range(i + 1, len(rows)):
            b = rows[j]
            if a.plane_index != b.plane_index:
                continue
            d, axis = _off(b, a.centre_m[0], a.centre_m[1], a.yaw_rad)
            if d <= LINK_M and axis <= LINK_AXIS_RAD:
                parent[root(j)] = root(i)
    groups: dict[int, list[int]] = {}
    for i in range(len(rows)):
        groups.setdefault(root(i), []).append(i)
    return sorted(groups.values(), key=lambda g: g[0])


def _span(rows, members) -> float:
    return max((math.hypot(rows[i].centre_m[0] - rows[j].centre_m[0], rows[i].centre_m[1] - rows[j].centre_m[1])
                for i in members for j in members), default=0.0)


def inherit(rows, observation, depth_m: float, reference) -> dict:
    """The inheritance record of one near capture. ``rows`` are the gate rows of the call whose result was adopted
    (the lower-deck waiver's rows when the waiver was adopted), ``reference`` the far reference ``(x, y, yaw)`` in
    the capture's ``base_link``. ``verdict`` is None (kept) or ``support_unverified`` with ``why``."""
    rows = tuple(rows)
    x, y, yaw = reference
    comps = components(rows)
    adopted = adopted_row(rows, implied_site(observation, depth_m))
    within = [k for k, members in enumerate(comps)
              if any((lambda d: d[0] <= INHERIT_RADIUS_M and d[1] <= INHERIT_AXIS_RAD)(_off(rows[i], x, y, yaw))
                     for i in members)]
    why = None
    if adopted is None:
        why = "adopted_row_unidentified"
    elif len(within) > 1:
        why = "several_hypotheses"
    elif len(within) == 0 or adopted not in comps[within[0]]:
        why = "adopted_outside"
    elif _span(rows, comps[within[0]]) > SPAN_M + 1e-12:
        why = "component_span"
    return {"rows": [{"plane_index": int(r.plane_index), "centre_m": [float(r.centre_m[0]), float(r.centre_m[1])],
                      "yaw_rad": float(r.yaw_rad), "inside": bool(r.inside)} for r in rows],
            "reference_base": [float(x), float(y), float(yaw)], "components": comps, "adopted_row": adopted,
            "within": within, "kept": why is None, "verdict": None if why is None else "support_unverified",
            "why": why}


__all__ = ["INHERIT_AXIS_RAD", "INHERIT_RADIUS_M", "LINK_AXIS_RAD", "LINK_M", "SPAN_M", "adopted_row", "components",
           "implied_site", "inherit"]
