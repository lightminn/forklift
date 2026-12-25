"""The mission baseline of a live session (persistent console plan D2; state ownership table D0,
docs/design/2026-10-18-live-mission-state.md).

A live session runs many missions on one core. What a mission owns (the table's M0 rows, and its records) is taken
once before the session's first mission; each adoption puts it back -- the same objects (closures and the core hold
them), their mission keys replaced in place by fresh copies, keys made since dropped -- so a second mission starts
as the first did (use case U21). The last mission's values come back from ``restore`` for its record. What the table
calls the session's is never touched; the table's API rows (the worker, the capture, the pocket check, the SLAM
hold, the wheel lock) are closed by their owners at the mission's end, and its N rows are set by the start itself.
"""

from __future__ import annotations

import copy
import dataclasses
import hashlib
import json

_ABSENT = object()

# D0 sections 3-7: the mission's keys by owner. A key absent at capture is absent after each restore.
MISSION_KEYS = {
    "state": (
        "paths", "paths_replaced", "planning_status", "planning_target_source", "planning_traces", "planning_wall_s",
        "observation_attempts", "observation_candidates", "observation_waypoint_selected", "observation_drops",
        "observe_replans", "observe_replan_leg", "observe_loose_arrival", "observe_loose_arrivals",
        "observe_start_backoffs",  # plan 2026-10-26-observe-start-backoff B6
        "return_start_backoffs",  # plan 2026-10-27-return-start-withdraw-extension R6
        "return_cusp_replans",  # plan 2026-10-31-return-cusp-replan D1: the return's own budget, per mission
        "return_cusp_waits",  # each qualifying return cusp failure the rule acted on (the batch's "touched" runs)
        "cusp_heading_holds",
        "cusp_releases",  # real cusp continue: each release decision on the real truck
        "stop_replans",  # transport plan PR-b 4+0: each stop replan asked on the real truck, per mission
        "blocked_replans",  # 8.1 follow-up: each blocked replan asked on the real truck, per mission
        "carry_ahead",  # docs/plans/2026-12-24-carry-ahead.md: the carry planned as the forks went in, per mission
        "return_ahead",  # docs/plans/2026-12-25-return-ahead.md: the way back planned on the way, per mission
        "live_leg_tries",  # mock day 30125: each live leg whose near try failed too, per mission
        "perception", "near_capture", "near_capture_history", "near_capture_refused",
        "adoption_zone",  # plan 2026-10-28-adoption-zone-check: each adoption's check, the refusal
        "cusp_replans", "stall_replans", "docking_retries", "cusp_heading_watch", "cusp_stalls", "cusp_heading_hold",
        "async_plans", "async_plan_drops",
        "prepare_searches",  # lead 2026-12-25: each time a start's plan was asked again for want of time, per mission
        "endpoint_off_tolerance", "withdraw_from_stop",  # transport plan PR-b 1 (Codex PR-b round 3 P3)
        "withdraw_checks", "placed_pallet",  # transport plan PR-b 1: the withdraw's two checks, the put-down pose
        "withdraw_guard",  # PR-b 1 (Codex PR-b round 7): the taken check's holds up to the first moving DRIVE
        "delivery_docking", "insertion_error", "insertion_measured", "insertion_truth_yaw_rad",
        "withdraw_certificate", "withdraw_tracking", "lift_tilt_peak", "slam_error_insert_end", "return_home_error",
        "tracking_failure", "handoff", "recoveries",
        "b_over_speed",  # lead 2026-12-25: the approach's holds for the speed of a moment
        "b_approach",  # 10b-2: B's straight, warnings and arrival (Codex impl round 1 P3: never into the next one)
        "c_mission",  # 10b-3b: C's region, warnings and times (Codex 3b-1 impl P3: never into the next one)
        "pocket_check", "forbidden_pocket_contacts", "pocket_geometry_checks", "repeat_capture", "phase",
        "lateral_clearance_min_m", "live_first_replans", "return_correction_drops",
        "loaded_lift_wait",  # plan D5 6c: a loaded start wait's record (Codex 6c impl round 1 P3)
        # plan 2026-10-22-live-far-recognition: the mission's far summary and its dropped far stops
        "recognition_mission", "recognition_discarded",
        "mission_scenario",  # CT-1 PR 4: a session mission's planning scene (its other pallets as props)
        "scene_replans", "scene_escape_candidates",  # the scene-mode replan device (plan 2026-10-23-scene-replan 2.1)
        "cusp_injections",  # its diagnostic --inject-cusp-offset-m (plan 4)
        "goal_creep_stalls",  # the final goal's creep stall latches (plan 2026-10-24-goal-creep-stall G2)
        # plan 2026-10-24-leg-end-budget-stands: O1's pending stand and its attempts, R1's checks and arrivals
        "observe_end_stand", "observe_end_stands", "return_loose_checks", "return_loose_arrivals",
        "near_end_stand",  # plan 2026-11-02-near-leg-end-stand-c2: C2's pending stand (its records join observe_end_stands)
        "near_end_shadow_open",  # its open shadow episode (C2 5.1)
        "near_end_injections",  # its diagnostic --inject-near-end-detour (plan 2026-11-03-near-end-stand-c2-injection)
        "near_end_step_shift_max_m",  # its pallet shift since the last tick, written by the physics steps
        # docs/plans/2026-11-13-k1-near-loose-arrival.md 2.2: K1's interventions (one per stand), the open stand's
        # index, its fallbacks to the common bounds, and the record-only safety watch the physics steps write
        "near_loose_refusals", "near_loose_open", "near_loose_pending", "near_loose_fallbacks",
        "near_loose_watch",
        "slip_watch",  # the carried load's slip watch record (plan 2026-10-25-slip-check-relative)
        "escape_presteer_drives",  # the presteered escapes' cuts and ends (plan 2026-10-27-escape-presteer D3)
        "exit_prefix_exempt",  # the exit-prefix latches' records (plan 2026-10-28-exit-prefix-extract-rules D5)
        "operator_checks",  # the real truck's operator confirmations (sim-to-real 4d-2b-1)
        "s10_end",  # S10 case A's end at the carry height (design 2026-11-19-known-pallet-start 3)
        "lift_target_residual", "lift_accepted",  # refusal bundle 4 item 3: the raise's residual warning and acceptance
        "a_mission",  # docs/plans/2026-12-07-a-endpoint-warn.md: A's insert end warning record
        # docs/plans/2026-12-03-lift-height-surfaces.md: the raised stages' latches and records (the stand windows
        # are rebuilt from these: a missing entry starts a new window)
        "raise_pick", "lift_surface", "raised_end", "raised_settle", "raised_pause", "withdraw_permit",
        "insert_clearance",
        # docs/plans/2026-12-17-insert-follow-slam.md: the insert's jumps, its side and what was taken off along the way
        "slam_jumps", "insert_side", "insert_side_max_m", "insert_along_max_m",
        "steady_off_max_m",  # docs/plans/2026-12-25-steady-follow.md: how far the followed pose was behind
        "drop_overhang", "lower_nudges",  # docs/plans/2026-12-17-raised-drop.md 4
        "surface_evidence", "lift_plan_spent",  # 17-a: the real raised pick's record-only evidence, the plan spent
    ),
    "obstacle": (
        "pickup_estimate", "pallet_rel", "delivered_pending", "withdraw_line",
        "live_replanned", "live_retry_after_s", "live_plans",
        "replans", "replan_wait", "escapes", "backoffs", "backoff", "tight_replans", "mission_replans", "progress",
        "blocked_ticks", "path_blocked_ticks", "force_replan", "deadline", "permission_cap",
        "dumps", "dumped_phases", "recovery_dumps", "backoff_records", "return_reprojected_at_s",
    ),
    "slam": ("docking", "transport_scenario", "return_scenario", "transport_config"),
    "near": (
        "tracker", "start", "stop_state", "correction", "path_revision", "first_target", "retries", "retry_stand",
        "mismatch", "unbounded", "handoff_missed", "protect", "arrival", "drop_latch", "stale_waits", "last_stamp", "last_fed_stamp",
        "injection_closed", "stand_record", "terminal_standing_since",
        # Plan D8 (Codex D8 design review P2-3): the near-field record is the mission's -- a tick per control tick
        # while tracking (~6 MB a minute) -- handed to its record at the end, so a long session does not keep them.
        "frames", "ticks", "events", "corrections", "path_revisions", "stop_events", "frames_overflow",
    ),
    "pocket": (
        "capture", "history", "planning_pickup", "await_still_frame", "mid_still_done", "zero_since", "zero_stage",
        "control_stamped", "still_frame_s", "still_frames", "last_reason",
        "frames_read", "frames_bad_time", "frames_without_time", "silenced_frames",
        "first_frame_since",  # a known start's first-frame stand (design 2026-11-19-known-pallet-start 2)
        "first_frame_still_since",  # its still span's start (design 2026-11-19-real-assembly 8)
    ),
}
# Inside a session dict, the mission's fields only (D0 7: near_tracking's run fields; its settings are the session's).
NESTED_KEYS = {
    ("state", "near_tracking"): ("realigns", "realign", "retry", "outcome", "start", "starts", "arrival",
                                 "insert_arrival", ("injection", "captures")),
}
# What a mission's record keeps (the records the table hands to the mission's record, D1 step 7).
RECORD_OWNERS = ("state", "obstacle", "pocket", "near")
# The table's session rows that share an owner with mission rows (checked by the tests: never in MISSION_KEYS).
SESSION_KEYS = {
    "state": ("samples", "tyre_contact_rows", "leg_switches", "tracker_versions", "transitions", "applied_command",
              "command_speed", "preempt_seen_s", "frames", "tracker_configs", "near_tracking"),
    "obstacle": ("layer", "version", "applied", "control_rear", "last_stamp", "last_raw", "ticks", "min_allowed",
                 "slowed", "reasons", "unpermitted", "events", "event_objects", "run_wall_start", "scans", "plans",
                 "unpermitted_dir", "events_dir", "event_objects_dir", "exempt_eval",
                 "reprojections", "silence_trace", "plan_cache", "memory_events"),
    "slam": ("link", "async_link", "tracker", "holds", "records", "control", "scan_id", "stop", "stop_now"),
    "near": ("bounds", "episode", "history", "commands"),
    "pocket": ("check",),
}
MS_FIELDS = ("observe_stall_ticks", "slam_stall_ticks", "dock_stop_ticks", "cusp_stop_ticks", "next_candidate_index",
             "last_tracking")
CORE_FIELDS = ("release_replan_needed", "observe_failed_needed", "far_leg_recaptures", "fresh_depth_wait",
               "last_permission",
               "return_correction_drops",  # plan D11: a mission's own count
               "loaded_wait",  # plan D5 6c: a loaded mission's start wait
               "goal_creep_watch",  # plan 2026-10-24-goal-creep-stall G2: the watch's window and latch
               # plan 2026-10-26-observe-start-backoff B8: the backoff in progress and the leg serials it was used on
               "observe_backoff", "observe_backoff_used",
               # transport plan PR-b 1: the endpoint stop tick, the planned withdraw length, the settled
               # confirmation's time and the pallet's put-down pose
               "endpoint_stop_t", "withdraw_length_m", "settled_at", "placed_pallet", "lower_nudge", "withdraw_guard",
               "_moving_carry",
               "mission_kind", "b_plan",  # 10b-2: the adopted mission's kind and B's plan values
               "b_replanned",  # 3b-1: a B stop replan taken (the transmit sweep's area)
               "c_plan",  # 10b-3b: C's frozen region and plan inputs
               "_end_miss")  # refusal bundle 4: the A / C final heading miss latch


def _plain(value, where: str):
    """A deep copy of plain data; anything else is refused (a mission value must not alias a live object)."""
    if value is None or isinstance(value, (bool, int, float, str)):
        return value
    if isinstance(value, (list, tuple)):
        return type(value)(_plain(v, where) for v in value)
    if isinstance(value, dict):
        return {k: _plain(v, where) for k, v in value.items()}
    raise TypeError(f"mission baseline: {where} holds {type(value).__name__}, not plain data")


def _get(d: dict, path):
    path = path if isinstance(path, tuple) else (path,)
    for key in path:
        if not isinstance(d, dict) or key not in d:
            return _ABSENT
        d = d[key]
    return d


def _put(d: dict, path, value) -> None:
    """Put ``value`` (a baseline copy) at ``path``. A list or dict already there is refilled in place: another object
    may hold it (CuspStallMonitor holds state["cusp_stalls"], Codex stage 2 impl P2-4)."""
    path = path if isinstance(path, tuple) else (path,)
    for key in path[:-1]:
        if value is _ABSENT and not isinstance(d.get(key), dict):
            return  # absent then, and its parent is absent now: nothing to drop, nothing to make
        d = d.setdefault(key, {})
    if value is _ABSENT:
        d.pop(path[-1], None)
        return
    old, new = d.get(path[-1], _ABSENT), copy.deepcopy(value)
    if isinstance(old, list) and isinstance(new, list):
        old[:] = new
    elif isinstance(old, dict) and isinstance(new, dict):
        old.clear()
        old.update(new)
    else:
        d[path[-1]] = new


class MissionBaseline:
    def __init__(self, values: dict) -> None:
        self._values = values

    @classmethod
    def capture(cls, core) -> "MissionBaseline":
        values = {}
        for owner, keys in MISSION_KEYS.items():
            d = getattr(core, owner)
            if d is None:
                continue
            for key in keys:
                v = d.get(key, _ABSENT)
                values[(owner, key)] = v if v is _ABSENT else _plain(v, f"{owner}[{key!r}]")
        for (owner, key), fields in NESTED_KEYS.items():
            d = getattr(core, owner)
            inner = None if d is None else d.get(key)
            if isinstance(inner, dict):
                for field in fields:
                    v = _get(inner, field)
                    values[(owner, key, field)] = v if v is _ABSENT else _plain(v, f"{owner}[{key!r}]{field!r}")
        for name in MS_FIELDS:
            values[("ms", name)] = _plain(getattr(core.ms, name), f"ms.{name}")
        for name in CORE_FIELDS:
            if hasattr(core, name):  # a stand-in core without a field restores nothing for it
                values[("core", name)] = _plain(getattr(core, name), name)
        return cls(values)

    def restore(self, core) -> dict:
        """Put the mission's keys back; returns the last mission's record keys (moved out, not copied)."""
        records: dict = {owner: {} for owner in RECORD_OWNERS if getattr(core, owner) is not None}
        for slot, value in self._values.items():
            owner = slot[0]
            if owner == "ms":
                setattr(core.ms, slot[1], copy.deepcopy(value))
            elif owner == "core":
                setattr(core, slot[1], copy.deepcopy(value))
            elif len(slot) == 2:
                d = getattr(core, owner)
                old = d.get(slot[1], _ABSENT)
                if owner in RECORD_OWNERS and old is not _ABSENT:
                    # handed over as it is now; a list or dict is refilled in place below, so a copy of its top level
                    records[owner][slot[1]] = copy.copy(old) if isinstance(old, (list, dict)) else old
                _put(d, slot[1], value)
            else:
                inner = getattr(core, owner).get(slot[1])
                if isinstance(inner, dict):
                    _put(inner, slot[2], value)
        return records


def _digest_default(value):
    """A value inside a digest: an object by its type (an address would differ between equal starts); a dataclass by
    its fields (a pose); an array by its numbers."""
    if dataclasses.is_dataclass(value) and not isinstance(value, type):
        return repr(value)
    tolist = getattr(value, "tolist", None)
    if callable(tolist):
        return tolist()
    return f"<{type(value).__name__}>"


def _digest_plain(value):
    """Dict keys as text (a tuple key is not JSON), lists and tuples alike."""
    if isinstance(value, dict):
        return {str(k): _digest_plain(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [_digest_plain(v) for v in value]
    return value


def start_digest(core) -> dict:
    """Use case U21 on Isaac: every mission-owned slot (the slots the baseline restores) at a mission's start as
    ``<sha1 12>:<length>`` of its JSON, or ``absent``, so the second mission's start can be compared with the first's."""
    slots = {}
    for owner, keys in MISSION_KEYS.items():
        d = getattr(core, owner)
        if d is not None:
            for key in keys:
                slots[f"{owner}.{key}"] = d.get(key, _ABSENT)
    for (owner, key), fields in NESTED_KEYS.items():
        d = getattr(core, owner)
        inner = None if d is None else d.get(key)
        if isinstance(inner, dict):
            for field in fields:
                name = ".".join(field) if isinstance(field, tuple) else field
                slots[f"{owner}.{key}.{name}"] = _get(inner, field)
    for name in MS_FIELDS:
        slots[f"ms.{name}"] = getattr(core.ms, name)
    for name in CORE_FIELDS:
        if hasattr(core, name):
            slots[f"core.{name}"] = getattr(core, name)
    out = {}
    for name, value in slots.items():
        if value is _ABSENT:
            out[name] = "absent"
            continue
        text = json.dumps(_digest_plain(value), sort_keys=True, default=_digest_default)
        out[name] = f"{hashlib.sha1(text.encode()).hexdigest()[:12]}:{len(text)}"
    return out
