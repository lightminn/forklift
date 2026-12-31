"""The real truck's run assembly (docs/design/2026-11-20-real-hil-6a.md 10): one module for the HIL run (6a-2b) and,
with its sources swapped, the real-input run (PR 7).

``prepare_run`` loads and checks the configuration with the dry assembly's own loaders (below, shared with
``tools/real_autonomy.py --dry-assemble``), plans the reference once, makes the console channels, the session epoch
and the common time origin, and starts the plan worker on a thread that a stop flag cancels. ``assemble_run`` builds
the host's port, the permit, the arbiter on the prepared channels, the real obstacle layer, the delay bound, the
production evidence, the watches and the loop on the given ``RunSources`` -- or refuses with ``AssemblyRefused``.
``RealRun`` runs the loop at 50 Hz on the wall clock, closes it (DISARM only, its confirmation within 1 s) and keeps
the record (JSONL by a writer thread; a tick never waits on it). No device is opened here: the runner owns the pty,
the model and the console server."""

from __future__ import annotations

import collections
import contextlib
import hashlib
import importlib.util
import io
import itertools
import json
import math
import queue
import secrets
import sys
import tempfile
import threading
import time
import types
from dataclasses import dataclass, field, replace
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from forklift_core.live import real_assembly as asm
from forklift_core.live import real_autonomy as ra
from forklift_core.live.real_assembly import AssemblyRefused
from forklift_core.live.real_channels import RealChannels, RealLink
from forklift_core.live.real_placement import make_placement
from forklift_core.live.real_loop import (BYPASSABLE, ENCODER_CUT, STEER_RESPONSE_NOMINAL_RAD, RealLoop, RealSession,
                                              lift_of, motion_allowed)
from forklift_core.mcu_link.build_policy import Client
from forklift_core.mcu_link.messages import FaultFlag
from forklift_core.plant.mcu_host import HostConfig

REPO = Path(__file__).resolve().parents[3]

# the executor's host link (the rig's, bring-up's and the MCU link tool's values): STATE fresh for 50 ms by receipt
# (the HIL rule, design 10.5), DRIVE cap 150 ms
# a scan's SLAM reply: past the loop's own wheels-zero wait for a fresh answer (real_loop.STALE_WAIT_S, 5 s from the pose's
# 1.0 s age, ra.SLAM_MAX_AGE_S), so that wait ends a mission, not the link's 1.0 s (lead 2026-12-17, ws1 job 29826)
RUN_REPLY_WAIT_S = 6.5
# host_gap_max_s: STATEs that waited for a late tick are no gap of the link's; the loop stands the truck for the tick itself
RUN_HOST_CFG = HostConfig(state_max_age_s=0.05, cap_ms=150, arm_timeout_s=0.3, zero_valid_ms=150, outbox_max=16,
                          host_gap_max_s=0.15)
TICK_NS = 20_000_000
# the STATE delay a measurement interval may have and still place scans (design 10.10): its own value, not the host's
# freshness (which ages a STATE from its receipt, not its measurement)
# a tick after one missed start (40 ms) reads its oldest STATE 48-51.5 ms after its measurement, 53.9 at most (the truck's op1,
# 2026-12-28): at 50 ms the scans around it were in no map
RUN_STATE_DELAY_S = 0.055
# the MCU clock-rate guard's bound (plan 2026-12-10-rate-guard-autonomy-observe D1): the teleop bridge's D5 3.11 value;
# the HIL CLI passes its own quicker one (``--hil-rate-rho``), the operating run always this
RUN_RATE_RHO = 1e-3
HALL_MARGIN_M = 1.0
CLOSING_CONFIRM_S = 1.0  # the closing DISARM's confirmation (design 10.3)
# each source's work per call (design 10.5): scans and SLAM replies beyond these are dropped oldest first (counted)
SCANS_PER_CALL = 4
SLAM_REPLIES_PER_CALL = 8
RECORD_QUEUE = 8192
PLAN_READY_TIMEOUT_S = 120.0  # it may compile its kernels anew where the disk keeps none
EXIT_OK, EXIT_REFUSED, EXIT_RECORD = 0, 2, 3
EXIT_NOT_DONE = 1  # the CLI's EXIT_FAILED


def exit_verdict(closing, reason, results, ok_reasons, *, full_transport: bool, insert_record=None,
                 closes_under_way=(), operating: bool = False) -> tuple:
    """The run's exit code and end reason (transport plan PR-a 8): a confirmed closing and a clean reason as before;
    the full transport also needs its session's last mission done (``mission_done``), else ``deadline_before_done``
    (``not_done`` on the operating client), and this claim's insert record closed (``insert_record``: the loop's,
    after the end's close wait), else ``insert_record_open`` -- the next claim would restore it as a field recovery
    (Codex PR-a independent round 1) -- or ``record_close_unresolved`` while its close is still under way
    (``closes_under_way``: the record ids, round 3). PR-c2 exit contract: on the operating client a complete without
    an insert record is no success (``insert_record_missing``; the HIL helper keeps its leniency)."""
    from forklift_core.live.real_loop import mission_done

    if closing != "confirmed" or reason not in ok_reasons:
        return EXIT_NOT_DONE, reason
    if full_transport and not mission_done(results):
        return EXIT_NOT_DONE, "not_done" if operating else "deadline_before_done"
    if full_transport and operating and insert_record is None:
        return EXIT_NOT_DONE, "insert_record_missing"
    if full_transport and insert_record is not None and insert_record.get("state") != "closed":
        if insert_record.get("recovery_id") in set(closes_under_way):
            return EXIT_NOT_DONE, "record_close_unresolved"
        return EXIT_NOT_DONE, "insert_record_open"
    return EXIT_OK, reason


def operating_verdict(end: dict, closing, reason, results, *, mode: str, insert_record, closes_under_way) -> int:
    """PR-c2 exit contract, the operating run's body verdict: ``end["verdict"]`` set (``done``, ``not_done`` or why a
    done run is no success), the end cause in ``end["reason"]`` never rewritten. Full transport: 0 only on
    ``mission_done`` with this claim's insert record closed. S10 as before: a confirmed closing at the deadline or a
    signal. The last carrying mission decides (``mission_done``). A record missing its own fields
    (``end_fields_error``) is no clean run either way."""
    if mode == "full":
        # the deadline and a signal too: a run that went on after its transport ends there (map placement D8)
        code, why = exit_verdict(closing, reason, results, ("mission_done", "deadline", "signal"), full_transport=True,
                                 insert_record=insert_record, closes_under_way=closes_under_way, operating=True)
        if code == EXIT_OK and (end.get("end_snapshot") or {}).get("status") in RealLoop.MISSION_ACTIVE:
            code, why = EXIT_NOT_DONE, reason  # turned off in the middle of the next one
        verdict = "done" if code == EXIT_OK else ("not_done" if why == reason else why)
    else:
        code = EXIT_OK if closing == "confirmed" and reason in ("deadline", "signal") else EXIT_NOT_DONE
        verdict = "done" if code == EXIT_OK else "not_done"
    if code == EXIT_OK and "end_fields_error" in end:
        code, verdict = EXIT_NOT_DONE, "end_fields_error"  # impl round 6 P3
    end["verdict"] = verdict
    return code


def final_verdict(body_code: int, record_ok: bool, end: dict) -> dict:
    """PR-c2 "two results, in order": the session's one final verdict, the same for the CLI's exit and the console --
    an incomplete run record is exit 3, a claim release that timed out or a camera that would not close is exit 1
    (its lock kept), else the body's verdict."""
    if not record_ok:
        code, verdict = EXIT_RECORD, "record_incomplete"
    elif end.get("release_timeout"):
        code, verdict = EXIT_NOT_DONE, "release_timeout"
    elif "camera_close_failed" in end:
        code, verdict = EXIT_NOT_DONE, "camera_close_failed"
    else:
        code = int(body_code)
        verdict = end.get("verdict") or ("done" if code == EXIT_OK else "not_done")
    # what the teleop handoff after a blocked return checks (Codex PR-c2 impl round 3 P1-3): the device released by
    # this run and the state of this claim's insert record (``closed`` once its withdrawn close landed)
    # and the last mission result, the end cause the console offers the return's teleop finish from (round 5 P2)
    results = end.get("results") or []
    last = results[-1] if results and isinstance(results[-1], dict) else None
    return {"exit": code, "verdict": verdict, "reason": end.get("reason"), "record_complete": bool(record_ok),
            "claim_released": end.get("claim_released"), "insert_record": end.get("insert_record"),
            "last_result": None if last is None else {"outcome": last.get("outcome"), "reason": last.get("reason")},
            "inside_free_unapproved": end.get("inside_free_unapproved"),
            # #23 C3: the closing's result (``confirmed`` / ``disarm_unconfirmed`` / ``link_lost``), the end snapshot
            # where a clean deadline was found, and the return's stall warnings -- the deadline handoff reads them
            "closing": end.get("closing"), "end_snapshot": end.get("end_snapshot"),
            "stall_warnings": end.get("stall_warnings"),
            "slam_end": _slam_end(end)}


def _slam_end(end: dict) -> dict | None:
    """Refusal bundle 1 (plan 2.6): a run that ended on SLAM -- its class, cause and the console line, the teleop line
    only with every item of the end's evidence (this run's device release added here)."""
    from forklift_core.live import real_slam_end

    got = end.get("slam_end")
    if not isinstance(got, dict):
        return None
    ev = {**(got.get("evidence") or {}), "claim_released": end.get("claim_released")}
    return {**got, "evidence": ev, "line": real_slam_end.end_line(got, ev)}


class SourceFatal(RuntimeError):
    """A source adapter's unrecoverable error (design 10.1): any source's ends the run; an IMU's other errors are a
    missing batch the IMU watch judges (5b)."""


class RunCancelled(RuntimeError):
    """The stop flag came while preparing."""


# --- the loaders the dry assembly uses too (design 10: one set) ------------------------------------------------------
def _sha(path) -> str:
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def _insertion_geometry():
    name = "insertion_geometry"
    if name in sys.modules:
        return sys.modules[name]
    spec = importlib.util.spec_from_file_location(name, REPO / "sim/isaac/insertion_geometry.py")
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


def _urdf_source(urdf):
    """A path as given, or the URDF's bytes read once (the operating run: hashed and parsed from the same bytes, Codex
    U2b round 1 P2-2) as a fresh stream for each parse."""
    return io.BytesIO(urdf) if isinstance(urdf, (bytes, bytearray)) else urdf


# --narrow-aisle (docs/plans/2026-12-27-scaled-aisle-trailer.md): straight before the pallet from where the camera reads it, straight
# away from it only until the pallet, or the forks, are this far out of its place, and this much kept off everything
NARROW_ALIGN_M, NARROW_PAST_M, NARROW_CLEAR_M = 0.25, 0.08, 0.06


def mission_geometry(urdf, depth_m: float, width_m: float, reserve_m: float = 0.016, *, narrow_aisle: bool = False,
                     insert_m: float | None = None):
    """``insert_m``: the pallet kind's own insertion depth (``kind_insert_m``); the way out grows by what it is deeper than
    the rule, so the tips stand as far off the pallet put down."""
    from forklift_core.planning.geometry import Footprint
    from forklift_core.planning.pallet_mission import SyntheticMissionGeometry

    ig = _insertion_geometry()
    axle_to_tip, _ = ig.read_chassis_reference_m(_urdf_source(urdf))
    got = SyntheticMissionGeometry(unloaded_footprint=Footprint(axle_to_tip, 0.17, 0.36), pallet_depth_m=depth_m,
                                   pallet_width_m=width_m, axle_to_fork_tip_m=axle_to_tip,
                                   carriage_limit_m=ig.read_carriage_limit_m(_urdf_source(urdf)),
                                   insertion_reserve_m=reserve_m)
    if insert_m is not None:
        rule = got.inserted_offset_m
        got = replace(got, kind_insert_m=insert_m)
        got = replace(got, withdrawal_m=got.withdrawal_m + max(0.0, rule - got.inserted_offset_m))
    if not narrow_aisle:
        return got
    inside = axle_to_tip + depth_m / 2 - got.inserted_offset_m
    return replace(got, alignment_straight_m=NARROW_ALIGN_M, extraction_m=depth_m + NARROW_PAST_M,
                   delivery_straight_m=depth_m + NARROW_PAST_M, withdrawal_m=inside + NARROW_PAST_M)


PALLET_KINDS = REPO / "config/real/pallet_kinds.yaml"


KIND_SIZE_M = 0.010  # a size this near a kind's is that kind's: the tape's reading; the next pallet's (EPAL 6) is 30 cm off


def _kind_row(kind: str, path=None, *, size=None) -> dict | None:
    """The row of pallet_kinds.yaml of this kind. One the file does not know (a map made from the template says ``s10_pallet``)
    is told by its ``size`` (depth, width)."""
    import yaml

    kinds = yaml.safe_load(Path(PALLET_KINDS if path is None else path).read_text())["kinds"]
    row = kinds.get(str(kind))
    if row is None and size is not None and None not in size:
        row = next((k for k in kinds.values() if abs(float(k["depth_m"]) - float(size[0])) <= KIND_SIZE_M
                    and abs(float(k["width_m"]) - float(size[1])) <= KIND_SIZE_M), None)
    return row


def kind_insert_m(kind: str, path=None, *, size=None) -> float | None:
    """How deep the forks go into this kind of pallet (``insert_m`` of pallet_kinds.yaml); None: the 0.6 rule, for a kind or
    a file that says nothing."""
    import yaml

    try:
        row = _kind_row(kind, path, size=size)
        v = None if row is None else row.get("insert_m")
        return float(v) if v is not None and math.isfinite(float(v)) and float(v) > 0.0 else None
    except (OSError, KeyError, TypeError, ValueError, AttributeError, yaml.YAMLError):
        return None


def kind_on_site(kind: str, path=None, *, size=None) -> int | None:
    """How many of this kind there are at all (``on_site`` of pallet_kinds.yaml); None where nothing usable is said."""
    import yaml

    try:
        row = _kind_row(kind, path, size=size)
        v = None if row is None else row.get("on_site")
        return v if isinstance(v, int) and not isinstance(v, bool) and v >= 1 else None
    except (OSError, KeyError, TypeError, ValueError, AttributeError, yaml.YAMLError):
        return None


def chassis_reference(urdf) -> tuple:
    """(axle to fork tip, rear axle offset behind base_link, carriage limit) in metres from the chassis model (a path,
    or its bytes)."""
    ig = _insertion_geometry()
    axle_to_tip, rear_x = ig.read_chassis_reference_m(_urdf_source(urdf))
    return float(axle_to_tip), abs(float(rear_x)), float(ig.read_carriage_limit_m(_urdf_source(urdf)))


def deliver_scans(got, layer, *, now_s, initial, slam_feed, counts, mark) -> None:
    """One call's scans into the layer, and only the layer's intake-accepted ones into SLAM (PR 7 design 6.1, 1: the
    scan the layer takes is the scan SLAM takes). The newest ``SCANS_PER_CALL`` go; older ones go to neither
    (``scans_dropped``). ``now_s()``: the core time of this call; ``initial()``: the applied correction and its version
    (the layer's initial request); ``slam_feed``: the source's SLAM branch or None. A layer refusal is counted by its
    reason (``layer_refused_<why>``). A scan the layer accepts and later drops unplaced was already offered -- a
    one-sided drop the layer counts (docs/plans/2026-12-03-real-survey-map.md 2.4)."""
    got = list(got)
    if len(got) > SCANS_PER_CALL:
        counts["scans_dropped"] += len(got) - SCANS_PER_CALL
        got = got[-SCANS_PER_CALL:]
    for scan in got:
        correction, version = initial()
        refused = layer.add_scan(scan, now_s(), initial_correction=correction, initial_version=version)
        if refused is not None:
            counts[f"layer_refused_{refused}"] = counts.get(f"layer_refused_{refused}", 0) + 1
            continue  # the scan the layer takes is the scan SLAM takes: a refused one goes to neither
        eligible = getattr(layer, "slam_eligible", None)
        if eligible is not None and not eligible(scan):
            # a sparse scan is the layer's obstacle evidence only (bundle 5a, Codex plan r2-r3): SLAM keeps its input
            # as before, so the start check and the localization take no scan of a few returns
            counts["slam_skipped_sparse"] = counts.get("slam_skipped_sparse", 0) + 1
            continue
        if slam_feed is not None:
            try:
                slam_feed(scan)  # the SLAM path's branch: the same scan (PR 7 design 6.1, 1)
            except Exception as exc:
                mark(f"slam:offer:{type(exc).__name__}:{exc}")
                raise


def map_occupancy(grid):
    """A surveyed map's grid (rows = y) as the planner's occupancy (cells x by y); a rotated origin is refused."""
    from forklift_core.planning.grid_collision import OccupancyGrid

    if abs(float(grid.origin[2])) > 1e-9:
        raise ValueError("map_origin_rotated")
    return OccupancyGrid(float(grid.origin[0]), float(grid.origin[1]), float(grid.resolution_m),
                         np.asarray(grid.occupied()).T)


def read_settings(path, raw: bytes | None = None) -> dict:
    """``raw``: the file's bytes already read (the operating run parses the bytes it hashes, U3e-2)."""
    import yaml

    try:
        data = yaml.safe_load(Path(path).read_text() if raw is None else raw.decode("utf-8"))
        for key in ("lift_target_m", "lift_rate_mps", "drive_acceleration_mps2", "withdraw_speed_mps", "speeds",
                    "mission_stages"):
            if key not in data:
                raise KeyError(f"setting_missing:{key}")
    except (OSError, ValueError, KeyError, TypeError, yaml.YAMLError) as err:
        raise AssemblyRefused([f"settings_unreadable:{err}"]) from err
    return data


STEER_LINK_FILE = REPO / "config/real/steer_link.yaml"


def default_steer_link() -> tuple:
    """(the truck's own table to steer the operating run through, None), or (None, why there is none): the file
    ``absent``, ``unreadable`` as a table, or saying ``rigid`` (lead 2026-12-23) -- the run goes on without it, warned."""
    import yaml

    from forklift_core.plant import steer_link

    try:
        doc = yaml.safe_load(STEER_LINK_FILE.read_bytes().decode("utf-8"))
        steer_link.from_doc(doc)
        use = doc.get("use")
    except FileNotFoundError:
        return None, "absent"
    except Exception:  # noqa: BLE001 -- any file that gives no table: warned, the run goes on
        return None, "unreadable"
    return (None, "rigid") if use == "rigid" else (STEER_LINK_FILE, None)


def steer_link_warning(paths) -> list:
    """The start's warning of an operating run that found no table to steer through (``default_steer_link``)."""
    why = getattr(paths, "steer_link_off", None)
    return [] if why is None else [{"precondition": "C12", "file": "steer_link", "key": why, "applied": None,
                                    "line": f"precondition:C12:steer_link:{why}"}]


def read_steer_link(path) -> tuple:
    """(the measured play table, the sha256 of the bytes it was parsed from; docs/plans/2026-12-22-operating-link-play.md
    2a) -- the preparation's end compares the file with them. A file
    named and not readable as a table is a structural refusal, never a run without it."""
    import yaml

    from forklift_core.plant import steer_link

    try:
        raw = Path(path).read_bytes()
        return steer_link.from_doc(yaml.safe_load(raw.decode("utf-8"))), hashlib.sha256(raw).hexdigest()
    except Exception as err:  # noqa: BLE001 -- any malformed table is a structural refusal
        raise AssemblyRefused([f"steer_link_unreadable:{type(err).__name__}:{err}"]) from err


def read_vehicle(path, raw: bytes | None = None, chassis_raw: bytes | None = None, link=None):
    """``raw``·``chassis_raw``: vehicle.yaml's and its chassis model's bytes already read (the operating run parses the
    bytes it hashes, U3e-2 Codex round 3 P2-2); None: read from ``path``. ``link``: the measured play table to steer
    through."""
    import yaml

    from forklift_core.plant.kinematics import RealKinematics
    from forklift_core.plant.real_vehicle import load_real_vehicle, real_vehicle_from_mapping

    try:
        if raw is None:
            vehicle = load_real_vehicle(path)
        else:
            vehicle = real_vehicle_from_mapping(yaml.safe_load(raw.decode("utf-8")),
                                                yaml.safe_load(chassis_raw.decode("utf-8")))
        return vehicle, RealKinematics(vehicle, link=link)
    except Exception as err:  # noqa: BLE001 -- any malformed vehicle file is a structural refusal
        raise AssemblyRefused([f"vehicle_unreadable:{type(err).__name__}:{err}"]) from err


def read_map(bundle, cfg) -> tuple:
    """(map id, occupancy) of a surveyed bundle verified by its manifest against the S10-A map id."""
    from forklift_core.localization.slam_map import MapBundleError, load_bundle

    try:
        b = load_bundle(bundle, expected_map_id=cfg.map_id)
        return b.map_id, map_occupancy(b.grid)
    except (MapBundleError, ValueError) as err:
        raise AssemblyRefused([f"map:{err}"]) from err


def play_outline_envelope(comp, steering, stopping, *, envelope_m: float, footprints, max_speed_mps: float) -> float:
    """The permit's outline envelope with the play compensation's entry: widened where the entry's error may move the
    outline by more, so the permit checks where the truck may really go (Codex 2026-12-17 P1) -- an entry measured or not
    (a measured one was refused past it; at 0.20 m/s that was from 0.006 rad on, under what the truck repeats to)."""
    from forklift_core.plant.real_play import play_outline_deviation_m

    return max(float(envelope_m), play_outline_deviation_m(comp, steering, stopping, footprints=footprints,
                                                           max_speed_mps=max_speed_mps))


# The planner first looks for a way this far inside the AUTO steering range, then at the whole of it
# (PlannerConfig.margin_ratio, docs/plans/2026-12-11-mission-curvature-ladder.md): planned on the range's end the follower
# has nothing left to correct with, and a cusp missed by 3 deg ended a return 20 cm off (lead 2026-12-17,
# docs/validation/2026-12-17-curvature-room).
PLAN_STEER_ROOM_RAD = 0.02


def planning_margin_ratio(steering, cap: float) -> float | None:
    """The curvature ``PLAN_STEER_ROOM_RAD`` inside the steering map's +-cap, the smaller side, as a share of the cap;
    None when a side has no such room before straight."""
    straight, high, low = steering.angle(0.0), steering.angle(cap), steering.angle(-cap)
    if min(high - straight, straight - low) <= PLAN_STEER_ROOM_RAD:
        return None
    room = min(float(steering.curvature(high - PLAN_STEER_ROOM_RAD)),
               -float(steering.curvature(low + PLAN_STEER_ROOM_RAD)))
    return room / cap if room > 0.0 else None


def linked_play(kin):
    """The kinematics' ``LinkPlay``, or None (no play, or the fixed compensation)."""
    play = getattr(kin, "play", None)
    return play if getattr(play, "everywhere", False) else None


# docs/plans/2026-12-29-shorter-ways.md: how a way's search joins its goal, as the simulator's runs do since D7, no piece of the join
# shorter than 0.25 m. With the default (one gear, of any length, the first free) an empty room's way home went once round it, 30 m.
WAY_CONNECTION = {"goal_connection": "reeds_shepp", "shot_cap_m": 4.0, "rs_min_segment_m": 0.25}


def planning_settings(data: dict, kin, *, narrow_aisle: bool = False, short_ways: bool = True) -> tuple:
    """(settings, planner config, the plan's curvature cap): every cap is the steering's command range (the map's ends
    drawn in by ``command_margin_rad``: a target on the joint limit latches the firmware, transport plan PR-a); with the
    measured play table the plan's is what the wheels surely reach. ``short_ways``: ``WAY_CONNECTION``, else as before it."""
    from forklift_core.planning import pallet_mission as pm

    low, high = kin.cfg.auto_command_curvature_range  # AUTO's: the teleop may reach the mechanism ends, AUTO does not
    cap = min(-float(low), float(high))
    plan, ratio = cap, None
    link = linked_play(kin)
    if link is None:
        ratio = planning_margin_ratio(kin.cfg.steering, cap)
    else:
        # docs/plans/2026-12-22-operating-link-play.md: planned on what the wheels surely reach through the table, the
        # goto's share of it tried first; the tracker keeps AUTO's range to work the path error off
        from forklift_core.plant.steer_link import reach_curvature
        from forklift_core.survey.link_drive import PLAN_SHARE

        plan = min(cap, reach_curvature(link.link, link.q_max, float(kin.cfg.steering.wheelbase_m)))
        ratio = PLAN_SHARE
        if not plan > 0.0:
            raise AssemblyRefused(["steer_link_reaches_no_curvature"])
    settings = {k: data[k] for k in ("lift_target_m", "lift_rate_mps", "drive_acceleration_mps2",
                                     "withdraw_speed_mps")}
    settings.update(steering_command_rate_rad_s=kin.steering_rate_rad_s, tracker_curvature_inv_m=cap)
    return settings, pm.make_transport_planner_config(
        curvature_limit_inv_m=plan, margin_ratio=ratio,
        **({"spot_turns": True, "clearance_m": NARROW_CLEAR_M} if narrow_aisle
           else WAY_CONNECTION if short_ways else {})), plan


REAL_REPLAN_PHASES = ("transport", "return_home")  # PR-b 4+0: the real cusp monitor's stop replan phases
REAL_END_PHASES = ("extract",)  # its end-hold watch alone (docs/plans/2026-12-27-insert-from-near.md)


def core_options(settings: dict, rear_offset_m: float, lift_plan=None, *, lead_retry: bool = False,
                 insert_follow: bool = True, swing_creep: bool = False, cusp_presteer: bool = False,
                 c_relook: bool = False, permit_clearance_m: float = 0.0, narrow_aisle: bool = False,
                 leg_ends: bool = False) -> dict:
    """The core's options beyond ``real_options`` that the control tick reads (the dry and the run assembly alike).
    S10-A has no cusp, observation or dwell (those stay at their off values); the command ramp and the mid-path
    stop's deceleration are autonomy.yaml's ``drive_acceleration_mps2`` (provisional, as that file); the observation
    arrival bounds are the Isaac runner's (unused while observation is off); the rear-axle offset is the chassis
    model's."""
    accel = float(settings["drive_acceleration_mps2"])
    # cusp_heading_hold_phases (): no phase holds a cusp heading miss for the Isaac watch, whose candidate checks the
    # real layer has not (transport plan PR-a 3 -- the real cusp monitor judges the stall instead). real_cusp_release_*
    # (real cusp continue, lead 2026-12-06, bound with Codex): a return_home cusp missed by up to 0.070 rad (4 deg;
    # the cusp's 3 cm / 8 mm acceptance unchanged) is held, judged again on a measured stand and released to the next
    # leg with a warning; approach and transport are left out (the delivery straight drops the permission's output cap).
    # Transport plan PR-b (real_transport_core): the real truck's transport core -- the final goal's miss warned and
    # taken where it stands, the withdraw checked by the worker, plans asked on the applied correction's grid, and a
    # held stop in transport / return_home (a cusp miss held up to cusp_heading_pending_rad 0.08, a cusp stall, off the
    # path, a stall elsewhere) replanned from the measured pose after its 5 s stand, real_stop_replans (2) at one place,
    # MissionCore.STOP_REPLANS_STAGE in one stage
    # (rules, Codex PR-b rounds 14-18). The synchronous cusp replan stays closed (max_cusp_replans 0). PR-c2: the
    # operating default is the full transport (--stop-at-lift for S10). 8.1 follow-up: a transport / return_home held
    # 1 s on an occupied cell is replanned from the measured pose, real_blocked_replans (5) per mission
    # (docs/plans/2026-12-07-real-blocked-replan.md); its return replan from an invalid start backs straight off up to
    # real_blocked_backoff_m (1.20), the straight checked for contact only (docs/plans/2026-12-11-real-blocked-escape.md).
    return {"cusp_heading_hold_rad": 0.05, "cusp_heading_hold_phases": (), "tracker_profile": None,
            "real_cusp_release_rad": 0.070, 
            # narrow_aisle: the approach changes gear ten times and more in one place there, each of them within 2 cm and 3.2 deg in the
            # mock (ws1 33646), where 0.05 rad had it planned again until its two tries were used up
            "real_cusp_release_phases": ("return_home", "approach") if narrow_aisle else ("return_home",),
            # a gear change (carry, way home, B's and C's approach) stood just outside the 8 mm window, within 3 cm and
            # 0.05 rad: the next leg starts there once it passes its steering and obstacle checks (lead 2026-12-23)
            "real_cusp_stand_release": True,
            "real_transport_core": True, "real_stop_replans": 6 if narrow_aisle else 2, "real_blocked_replans": 5,
            "real_blocked_backoff_m": 1.20,
            # docs/plans/2026-12-25-steady-follow.md: the steering takes the SLAM's small corrections over this time
            "real_steady_follow_s": 0.5,
            # docs/plans/2026-12-25-return-in-narrow.md 1: what the drive permission keeps off the marks
            "real_permit_clearance_m": float(permit_clearance_m),
            # docs/plans/2026-12-27-too-close-start.md: a start too close to the pallet goes straight back first
            "real_b_back_off_m": 1.20,
            # an A approach's held stop before the D5 lead is replanned as a transport's, to the same approach end
            # (docs/plans/2026-12-18-approach-stop-replan.md; ws1 30116 ended on a 2.5 m reverse's cusp)
            "real_approach_stop_replan": True,
            # and a B's: off its way, or over the 3 cm at a gear change, it stands and is planned again from there to the same stand
            # (docs/design/2026-12-22-b-stop-replan-late-hold.md; the mock's aisle of 2.45 m ended twice at 3.7-4.0 cm, 2026-12-31)
            "real_b_stop_replan": True,
            # lead 2026-12-25: something in the way there is gone round or waited out, as on the later stages
            "real_approach_blocked": True,
            # a registered A approach holds the SLAM correction from the pocket's stand, not from its start (the hold's
            # 1.5 m ended a pallet past about 2.7 m; mock day 2026-12-17)
            "known_approach_late_hold": True,
            # its plan reversing inside the D5 lead is planned once more with a longer straight: the truck backs up
            # first instead of ending there (lead 2026-12-17). The operating run alone, whose adoption refuses it
            "known_approach_lead_retry": bool(lead_retry),
            # and with D5 bypassed follows it to the insert's end (docs/plans/2026-12-17-insert-follow-slam.md)
            "known_insert_follow": bool(insert_follow),
            "cusp_heading_pending_phases": ("transport", "return_home"), "cusp_heading_pending_rad": 0.08,
            "command_accel_mps2": accel, "mid_still_decel_mps2": accel, "max_cusp_replans": 0,
            "cusp_stop_needed": False, "cusp_stop_yaw_rate_radps": 0.05, "cusp_heading_hold_position_m": 0.03,
            "observe_replans_per_leg": 0, "drive_geometry": None, "rear_axle_offset_m": float(rear_offset_m),
            "initial_time": 0.0, "dwell_d_end_m": 0.0, "observe_arrival_m": 0.10, "observe_arrival_yaw_rad": 0.10,
            # 17-a: a raised job's frozen plan only (a floor job's options carry no lift_plan key, as before)
            **({} if lift_plan is None else {"lift_plan": lift_plan}),
            # docs/plans/2026-12-18-swing-creep.md: the slower creep while the steering swings, on only when asked (off
            # carries no key, so the options are as before)
            **({"real_swing_creep": True} if swing_creep else {}),
            # docs/plans/2026-12-19-cusp-presteer.md: stand and steer at a new transport / return leg (off: no key)
            **({"real_cusp_presteer": True} if cusp_presteer else {}),
            # docs/design/2026-12-22-c-relook-mission-path.md: a C not read looked at again, then up to two straight moves
            # (off: no key)
            **({"real_c_relook": True} if c_relook else {}),
            # docs/plans/2026-12-29-leg-ends.md: a leg taken as driven 2 cm before its end, and a motion over the limit by
            # less than 1 cm of stopping way slowed to it instead of cut to zero (off: no key); docs/plans/2026-12-31-cusp-ends.md:
            # a gear change come to at 5 cm/s, not at what its wheels stand at
            **({"real_short_end_m": 0.02, "real_over_allowed_m": 0.01, "real_cusp_end_mps": 0.05} if leg_ends else {})}


def permit_clearance_m(permission) -> float:
    """What the drive permission keeps between the outline and a mark: its margin and its envelope."""
    return round(float(permission.stopping.margin_m) + float(permission.envelope_offset_m), 9)


BUNDLED_MEASUREMENTS = REPO / "config/real/bundled_pallet_measurements.yaml"


def pallet_side_margin(cfg, measurements=BUNDLED_MEASUREMENTS) -> float | None:
    """The forks' room to the pocket's walls on each side (m) of the S10-A pallet, with the recognition on or off: the
    nominal blades (19.0 cm apart) in the measured bundled pallet's 42 face. None -- no side limit in the insert, and a
    warning there -- for a pallet of another outline (within 3 cm, so never the 30 face) or a file that says nothing."""
    import yaml

    from forklift_core.live.real_recognition_feed import nominal_fork_fit

    try:
        m = yaml.safe_load(Path(measurements).read_text())
        (width, depth), face = (float(v) / 100 for v in m["deck_outline_cm"]["value"]), m["face_42"]
        if abs(float(cfg.pallet_depth_m) - depth) > 0.03 or abs(float(cfg.pallet_width_m) - width) > 0.03:
            return None
        fit, _ = nominal_fork_fit(types.SimpleNamespace(
            deck_width_m=width, deck_depth_m=depth, column_spacing_m=float(face["leg_spacing_cm"]["value"]) / 100,
            column_width_top_m=float(face["leg_width_top_cm"]["value"]) / 100,
            column_width_bottom_m=float(face["leg_width_bottom_cm"]["value"]) / 100))
    except (OSError, KeyError, TypeError, ValueError, AttributeError, yaml.YAMLError):
        return None
    return float(fit.m_eff_m) if fit is not None and fit.ready and fit.m_eff_m is not None else None


def fork_blade_heights_m(urdf) -> tuple:
    """(bottom, top) of the two level fork blades at lift 0 from the chassis URDF's ``*_fork_collision`` boxes (the
    simulator's ``raised_job.read_lift_geometry`` rule, base_link on the floor)."""
    import xml.etree.ElementTree as ET

    ig = _insertion_geometry()
    src = _urdf_source(urdf)
    truck = ET.parse(src).getroot()
    carriage = ig._base_position_m(truck, "fork_lift")
    link = truck.find("link[@name='fork_carriage']")
    if link is None:
        raise ValueError("the chassis URDF has no fork_carriage link")
    blades = {(round(float(carriage[2] + c[2] - h[2]), 9), round(float(carriage[2] + c[2] + h[2]), 9))
              for name, c, h in ig._boxes(link) if name.endswith("_fork_collision")}
    if len(blades) != 1:
        raise ValueError(f"expected two level fork blades, got {sorted(blades)}")
    return next(iter(blades))


def lift_inputs(urdf, vehicle_path, settings, load_kg=None, measurements=BUNDLED_MEASUREMENTS, vehicle_raw=None):
    """``real_lift_plan.LiftInputs`` from the judged URDF, the board's lift limit (vehicle.yaml ``lift.travel_m``) and
    the bundled pallet's entry height; the reader's own error when one is missing or malformed. ``vehicle_raw``: the
    vehicle file's bytes the run is bound to, instead of the path opened again (Codex PR-7 round 2 P2-6)."""
    import yaml

    from forklift_core.live import real_lift_plan as rlp

    veh = yaml.safe_load((Path(vehicle_path).read_bytes() if vehicle_raw is None else vehicle_raw).decode("utf-8"))
    meas_bytes = Path(measurements).read_bytes()
    return rlp.LiftInputs(
        blades=fork_blade_heights_m(urdf), travel_max_m=float(veh["lift"]["travel_m"]["value"][1]),
        entry_height_m=float(yaml.safe_load(meas_bytes.decode("utf-8"))["entry_height_cm"]["value"]) / 100.0,
        blades_xy=tuple(tuple(float(v) for v in b)
                        for b in _insertion_geometry().read_fork_blades_m(_urdf_source(urdf))),
        base_carry_m=float(settings["lift_target_m"]), lift_rate_mps=settings.get("lift_rate_mps"), load_kg=load_kg,
        measurements_sha256=hashlib.sha256(meas_bytes).hexdigest())


def raised_lift(cfg, urdf, vehicle_path, settings, load_kg=None, measurements=BUNDLED_MEASUREMENTS, vehicle_raw=None,
                inputs=None):
    """17-a (plan 1.2): the job's frozen lift plan from the S10-A surfaces. A floor job reads nothing new and has no
    plan; a raised one reads the blades, the board's lift limit (vehicle.yaml ``lift.travel_m``) and the bundled
    pallet's entry height (``inputs``: read already). ``AssemblyRefused`` on a target the lift cannot reach or a raised drop."""
    from forklift_core.live import real_lift_plan as rlp

    pick, drop = ra.surface_value(cfg.pallet_surface_m), ra.surface_value(cfg.destination_surface_m)
    if pick is None or drop is None:
        raise AssemblyRefused(["s10a:surface_invalid"])  # s10a_refusal names which one first
    if pick == 0.0 and drop == 0.0:
        return rlp.RealLift()
    try:
        inputs = inputs or lift_inputs(urdf, vehicle_path, settings, load_kg, measurements, vehicle_raw)
    except Exception as err:  # noqa: BLE001 -- a missing or malformed input is structural
        raise AssemblyRefused([f"lift_plan:inputs_unreadable:{type(err).__name__}:{err}"]) from err
    try:
        return inputs.lift_for(pick, drop)
    except rlp.RealLiftRefused as err:
        raise AssemblyRefused(err.reasons) from err


def to_the_top(inputs, table):
    """``LiftInputs`` of a lift that goes by drive time: a high drop is carried with the forks at the very top."""
    return inputs if inputs is None else replace(inputs, top_m=None if table is None else table.top_m,
                                                 sure_m=None if table is None else table.raise_limit_m)


def precheck_lift_refusal(s10a_path, settings_path, vehicle_path, c11_lift, *, by_time=False, timed_path=None) -> list:
    """17-a (Codex impl r1 P2-4): the real ``--precheck``'s view of a raised pick -- the plan from the S10-A surfaces
    and its C11 carry proof (``by_time``: none asked of a lift without its encoder), as the operating judgement makes
    them; [] for a floor job."""
    import yaml

    from forklift_core.live import real_lift_plan as rlp
    from forklift_core.plant.real_vehicle import chassis_model_path

    try:
        cfg = ra.s10a_from_mapping(yaml.safe_load(Path(s10a_path).read_bytes().decode("utf-8")))
        data = yaml.safe_load(Path(settings_path).read_bytes().decode("utf-8"))
        settings = {"lift_target_m": float(data["lift_target_m"]), "lift_rate_mps": data.get("lift_rate_mps")}
        urdf = chassis_model_path(vehicle_path).parent / "forklift.urdf"
        table = lift_timed_table(timed_path)[0] if by_time and timed_path is not None else None
        raised = (ra.surface_value(cfg.pallet_surface_m), ra.surface_value(cfg.destination_surface_m)) != (0.0, 0.0)
        lift = raised_lift(cfg, urdf, vehicle_path, settings,
                           inputs=to_the_top(lift_inputs(urdf, vehicle_path, settings), table) if raised and table else None)
    except AssemblyRefused as err:
        return list(err.reasons)
    except Exception as err:  # noqa: BLE001 -- what the operating run would refuse at its preparation
        return [f"lift_plan:inputs_unreadable:{type(err).__name__}:{err}"]
    return [] if by_time else rlp.carry_refusal(lift.plan, c11_lift)


NOT_PLACED = "not_placed"


def check_plan(cfg, planner, geometry, occupancy):
    """The reference plan to ``check_pallet_pose``; the pallet itself is the pickup obstacle, never occupancy (10.6).
    Without a pallet or a destination in the settings there is nothing to plan: ``NOT_PLACED`` (map placement D7)."""
    from forklift_core.planning import Pose2D
    from forklift_core.planning import pallet_mission as pm
    from forklift_core.planning.geometry import Rectangle

    if cfg.check_pallet_pose is None or cfg.destination is None:
        return pm.MissionPlan(False, NOT_PLACED)
    check = pm.PalletSite(*cfg.check_pallet_pose)
    return pm.plan_transport(replace(asm.scenario_of(cfg), props=()), planner, geometry=geometry,
                             target_pickup=check, start_rear=Pose2D(*cfg.start_rear),
                             return_to=Pose2D(*cfg.wait_pose), occupancy=occupancy,
                             pickup_obstacle=Rectangle(check.x_m, check.y_m, geometry.pallet_depth_m,
                                                       geometry.pallet_width_m, check.yaw_rad))


# --- the HIL scene (design 10.4-10.6) --------------------------------------------------------------------------------
def read_hil_scene(path) -> list:
    """The fixed obstacles of an S10-A file's ``hil:`` part: (x, y, half length, half width, yaw) in the map frame;
    a file without it is no HIL scene (refused for a HIL run)."""
    import yaml

    d = yaml.safe_load(Path(path).read_text()) or {}
    hil = d.get("hil")
    if not isinstance(hil, dict):
        raise AssemblyRefused(["hil_scene_missing"])
    out = []
    for box in hil.get("obstacles") or ():
        v = [float(x) for x in box]
        if len(v) == 4:
            v.append(0.0)
        if len(v) != 5 or not all(math.isfinite(x) for x in v) or v[2] <= 0 or v[3] <= 0:
            raise AssemblyRefused([f"hil_obstacle_invalid:{box}"])
        out.append(tuple(v))
    return out


def pallet_returns(path) -> bool:
    """``hil: {pallet_returns: true}`` of an S10-A file: the synthetic LiDAR sees the pallet, as one no higher than it would."""
    import yaml

    return ((yaml.safe_load(Path(path).read_text()) or {}).get("hil") or {}).get("pallet_returns", False) is True


def _box_corners(box) -> list:
    x, y, hl, hw, yaw = box
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + c * u - s * v, y + s * u + c * v) for u, v in ((hl, hw), (hl, -hw), (-hl, -hw), (-hl, hw))]


def scene_occupancy(cfg, obstacles, resolution_m: float = 0.1):
    """The HIL map's occupancy over the S10-A bounds: the fixed obstacles only (the target pallet is the planner's
    pickup obstacle -- in the occupancy it would block the insertion; 10.6)."""
    from forklift_core.planning.grid_collision import OccupancyGrid

    x0, x1, y0, y1 = (float(v) for v in cfg.bounds)
    nx, ny = int(math.ceil((x1 - x0) / resolution_m)), int(math.ceil((y1 - y0) / resolution_m))
    xs = x0 + (np.arange(nx) + 0.5) * resolution_m
    ys = y0 + (np.arange(ny) + 0.5) * resolution_m
    gx, gy = np.meshgrid(xs, ys, indexing="ij")
    occ = np.zeros((nx, ny), bool)
    pad = resolution_m * math.sqrt(2) / 2  # a cell the box touches is occupied
    for x, y, hl, hw, yaw in obstacles:
        c, s = math.cos(yaw), math.sin(yaw)
        u = (gx - x) * c + (gy - y) * s
        v = -(gx - x) * s + (gy - y) * c
        occ |= (np.abs(u) <= hl + pad) & (np.abs(v) <= hw + pad)
    return OccupancyGrid(x0, y0, resolution_m, occ)


def pallet_box(cfg) -> tuple:
    x, y, yaw = (float(v) for v in cfg.check_pallet_pose)
    return (x, y, float(cfg.pallet_depth_m) / 2, float(cfg.pallet_width_m) / 2, yaw)


def run_welcome(epoch: int) -> dict:
    return {"t": "welcome", "api": "console/1", "vehicle_id": "real-forklift", "session_epoch": int(epoch),
            "backend": "real", "capabilities": {
                "control": True, "mission": True, "teleop_direct": False, "teleop_video": False, "lift": False,
                "recovery_actions": [], "sim_reset": False,
                "feedback": {"rear_axle_speed": True, "steering": True, "lift_height": True, "load_state": False},
                "media": {}, "provisional_limits": True}}


# --- preparation (design 10.1, 10.5-10.7) ----------------------------------------------------------------------------
@dataclass
class RunPaths:
    s10a: Path
    settings: Path = REPO / "config/real/autonomy.yaml"
    vehicle: Path = REPO / "config/real/vehicle.yaml"
    watch: Path = REPO / "config/real/safety_watch.yaml"
    layer: Path = REPO / "config/real/obstacle_layer_real.yaml"
    budget: Path = REPO / "config/real/obstacle_layer.yaml"
    map_bundle: Path | None = None
    hil: bool = True
    # PR 7 7r (replay_assembly): an observe record replayed behind the HIL run, the LiDAR config the layer and SLAM
    # take, the IMU source config, and whether a synthetic record may be replayed (its output then not for judgement)
    replay: Path | None = None
    lidar_config: Path = REPO / "config/real/lidar.yaml"
    imu_config: Path = REPO / "config/real/imu.yaml"
    allow_synthetic: bool = False
    # the operating unlock (docs/plans/2026-11-26-real-operating-assembly.md 2.4): S10's human-confirmed record
    preconditions: Path = REPO / "config/real/s10_preconditions.yaml"
    # the operating run's site bundle (plan 2.8, unlock U2b): the site record it is found by, the registry and the
    # launcher's SLAM_BUNDLE_ROOT (the bundle is the row's folder under it; none is given by hand)
    site_record: Path | None = None
    registry: Path = REPO / "config/slam_map_bundles.yaml"
    bundle_root: Path | None = None
    # 5b-2b: the operating run's IMU through the D435i owner (``--imu-device d435i``): only then are the owner's files
    # read at prep (depth.yaml, camera_owner.yaml -- optional -- with the watch and IMU files), bytes kept and hashed
    depth: Path = REPO / "config/real/depth.yaml"
    camera_owner: Path = REPO / "config/real/camera_owner.yaml"
    imu_owner: bool = False
    # transport plan PR-a 1 / PR-c2 C6: the full transport mission (S10's stop at the carry height off); the CLI
    # resolves it (the default on the operating and synthetic HIL runs, never on a replay)
    full_transport: bool = False
    # map placement D8: an operating run goes on to the next pallet unless it is told to end after its first transport
    one_mission: bool = False
    # lead 2026-12-22 (``--attended``): the decision the attended first tries run under, and the day's stop check
    attended: str | None = None
    stop_check: Path | None = None
    # PR-c1 C5 (Cx2-P2-2): the synthetic HIL run keeps the layer file's inside-body value (HIL only)
    layer_file_inside_free: bool = False
    # B3 (docs/plans/2026-12-11-real-insert-depth-observe.md): the insert-depth check observed (off | observe), a run
    # argument so that switching it never changes a hashed file; its npz files go under ``insert_depth_dir``
    insert_depth_check: str = "off"
    insert_depth_dir: Path | None = None
    # docs/plans/2026-12-17-insert-follow-slam.md: with D5 bypassed the registered pallet's insert follows the SLAM to
    # its end (on), or holds one correction from before the pocket as earlier runs did (off)
    insert_follow_slam: str = "on"
    # docs/plans/2026-12-18-swing-creep.md: the slower creep while the steering swings in transport / return_home (on |
    # off; on by default since 2026-12-18, lead), a run argument like insert_follow_slam
    swing_creep: str = "on"
    # docs/plans/2026-12-19-cusp-presteer.md: a new transport / return leg stands and steers before it drives off when
    # the steering is more than the creep threshold away (on | off; off by default, lead 2026-12-19)
    cusp_presteer: str = "off"
    # docs/plans/2026-12-29-leg-ends.md: legs end 2 cm early, a motion a little over the limit is slowed, not cut (on | off)
    leg_ends: str = "on"
    short_ways: str = "on"  # docs/plans/2026-12-29-shorter-ways.md
    # docs/plans/2026-12-27-scaled-aisle-trailer.md: short straights and turning on the spot, for an aisle hardly longer
    # than the truck (on | off; off by default)
    narrow_aisle: str = "off"
    # docs/validation/2026-12-22-low-speed-start/README.md: the wheels' start on the real truck (on | off): its least
    # speed until both turn, the wheel watch and the stall windows from then
    wheel_start: str = "on"
    wheel_off: str = "told"  # docs/plans/2026-12-30-slow-wheel-goes-on.md, the operating run alone (told | ends)
    # the SLAM's answers weighed against the truck's own match to the map (slam_check.py); ``off``: taken as they are
    slam_own_match: str = "on"
    # docs/design/2026-12-22-c-relook-mission-path.md: a C observation not read is looked at again from the same stand,
    # then after up to two straight moves the loop makes itself, confirmed with the B start (on | off; off by default)
    c_relook: str = "off"
    # docs/plans/2026-12-22-operating-link-play.md: the measured steering play table to steer through (the operating
    # command gives the truck's own, ``default_steer_link``), and why there is none when it found none
    steer_link: Path | None = None
    steer_link_off: str | None = None
    # docs/plans/2026-12-17-lift-by-drive-time.md: the lift's speed by drive time, for a truck without its encoder
    lift_timed: Path = REPO / "config/real/lift_timed.yaml"


@dataclass
class RunPrep:
    paths: RunPaths
    cfg: ra.S10AConfig
    data: dict
    vehicle: object
    kin: object
    settings: dict
    planner: object
    cap: float
    geometry: object
    rear_offset_m: float
    body_front_m: float
    map_id: str
    occupancy: object
    obstacles: list  # the HIL scene's fixed obstacles (empty on a surveyed map)
    watches: object
    layer_cfg: dict
    budget_s: float
    overdue_end_s: float
    channels: RealChannels
    epoch: int
    welcome: dict
    start_ns: int
    hashes: dict
    check_plan: str
    kernels: dict = field(default_factory=dict)
    # transport plan PR-a 10: the reference plan's leg lengths (m) by stage, the full transport's run-time margin
    check_legs_m: dict = field(default_factory=dict)
    jobs: object = None
    jobs_factory: object = None  # makes the placement judge's own worker (map placement PR-4)
    replay: object = None  # replay_assembly.ReplayPlan (7r), None for every other run
    site: object = None  # real_site.SiteBundle of the operating run (U2b), None for every other run
    lidar: object = None  # the operating run's LidarConfig, loaded once with the layer file (U2a; None on HIL/replay)
    # U3c (plan 2.6): the pallet confirmation's lift target, test pallet and mass, from the record the assembly judged
    operator_load: dict | None = None
    # U3e-1 (plan 6.1): the operating preconditions' list as the assembly judged it (None: not judged -- HIL, replay)
    judgement: list | None = None
    # refusal bundle 2 (plan 2.2): what the operating run goes on with on nominal values, with the applied values
    precondition_warnings: list = field(default_factory=list)
    # 5b-2b: the owner's files as prep read them once (``read_owner_files``), None without ``paths.imu_owner``
    owner_files: dict | None = None
    # whether the reference plan (``check_plan``) succeeded; False only on an operating run, whose pallet is placed on
    # the console's map (map placement D7): the registration warns of it. None: nothing placed in the settings
    check_plan_ok: bool | None = True
    # map placement: the surveyed grid itself (slam_map.Grid, unknown cells kept) for the console's picture; None on a
    # run whose map is the HIL scene's or a bundle's occupancy alone
    map_grid: object = None
    # 17-a (plan 1.2): the frozen lift plan (real_lift_plan.RealLift; no plan for a floor job)
    lift: object = None
    # map placement D9: what another pick height's plan is made of (real_lift_plan.LiftInputs), or why there is none
    lift_inputs: object = None
    lift_inputs_error: str | None = None
    lift_timed: object = None  # plant.lift_timed.LiftTimedTable, None while not measured (or unreadable: the error)
    lift_timed_error: str | None = None
    lift_by_time: bool = False  # the operating judgement: the lift goes by drive time from the start (C11 waived)
    # the truck's place on the map is a person's to say (docs/plans/2026-12-25-operating-start-place.md): {"id", "candidates",
    # "why", "said"} until they have, None where its own scans found it (and on every run that does not look)
    start_choice: dict | None = None
    start_known: bool = False  # by more than its scans (``start_place.known``)
    # the floor -> base_link height from the URDF bytes prep judged (the recognition feed's scenes; 2026-12-05 feed
    # plan; Codex feed round 3 P2-4: not the path opened again), None when it could not be read
    base_z_m: float | None = None


class _Handover:
    """The plan worker's start on its own thread, handed over atomically (10.7): ``pending -> done | cancelled`` under
    one lock; the side that comes second closes the worker."""

    def __init__(self, factory) -> None:
        self._lock = threading.Lock()
        self.state, self.worker, self.error = "pending", None, None
        self.done = threading.Event()
        self._thread = threading.Thread(target=self._run, args=(factory,), name="plan-worker-start", daemon=True)
        self._thread.start()

    def _run(self, factory) -> None:
        try:
            worker = factory()
        except Exception as err:  # noqa: BLE001 -- told to the waiting side
            with self._lock:
                self.error = err
            self.done.set()
            return
        with self._lock:
            if self.state == "pending":
                self.state, self.worker = "done", worker
                worker = None
        if worker is not None:
            worker.close()  # cancelled before it was ready: this side came second
        self.done.set()

    def cancel(self) -> None:
        with self._lock:
            if self.state == "pending":
                self.state = "cancelled"
                return
            worker, self.worker, self.state = self.worker, None, "cancelled"
        if worker is not None:
            worker.close()


def _sha_or_none(path) -> str | None:
    try:
        return _sha(path)
    except OSError:
        return None


def _hashed_files(paths) -> tuple:
    return (("s10a", paths.s10a), ("settings", paths.settings), ("vehicle", paths.vehicle), ("watch", paths.watch),
            ("layer", paths.layer), ("budget", paths.budget), ("lidar", paths.lidar_config),
            ("imu", paths.imu_config),
            *((("steer_link", paths.steer_link),) if getattr(paths, "steer_link", None) is not None else ()))


OWNER_FILES = ("depth", "camera_owner", "watch", "imu")
IMU_DIAG_EVERY_NS = 10_000_000_000  # the operating run's imu_delay_diag rows (5b-2 plan step 6)
# the approval's watch budget (design 2.3): B + one accel period <= 50 ms -- B <= 45 ms at 200 Hz -- whatever a
# widened safety_watch.yaml imu.gap_max_s says (Codex 5b-2b round 1 P2-2)
IMU_APPROVAL_GAP_BUDGET_S = 0.05


class ImuDelayPace:
    """The operating run's ``imu_delay_diag`` rows: the IMU source's ``delay_diag()`` every 10 s of the run and once
    more at its end (``final``) -- the withdrawal input ``tools/imu_delay_check.py`` reads. A source without it (no
    owner IMU, a HIL source) records nothing."""

    def __init__(self) -> None:
        self._next: int | None = None

    def tick(self, src, record, now_ns: int, *, final: bool = False) -> None:
        diag = getattr(src, "delay_diag", None)
        if diag is None or record is None:
            return
        if not final and self._next is not None and now_ns < self._next:
            return
        self._next = int(now_ns) + IMU_DIAG_EVERY_NS
        record.put({"t": "imu_delay_diag", "ns": int(now_ns), "final": bool(final), **diag()})


def _owner_paths(paths) -> dict:
    return {"depth": paths.depth, "camera_owner": paths.camera_owner, "watch": paths.watch, "imu": paths.imu_config}


def read_owner_files(paths, hashes: dict) -> tuple:
    """5b-2b (5b-2 plan step 3): the owner's files read once -- ``(bytes by name, the new hashes)``. The watch and
    IMU files must be the bytes prep already hashed (``files_changed_while_preparing``); ``camera_owner.yaml`` absent
    stays absent (None: the owner runs without its ring, diagnostic only). Each is parsed here once, so a malformed
    file is a structural refusal before any device (``owner_config:<name>:<why>``)."""
    files, new = {}, {}
    for name, path in _owner_paths(paths).items():
        try:
            files[name] = Path(path).read_bytes()
        except FileNotFoundError:
            if name != "camera_owner":
                raise AssemblyRefused([f"owner_config:{name}:missing"]) from None
            files[name] = None
        except OSError as err:
            raise AssemblyRefused([f"owner_config:{name}:{type(err).__name__}"]) from err
    for name in ("watch", "imu"):
        if hashlib.sha256(files[name]).hexdigest() != hashes.get(name):
            raise AssemblyRefused([f"files_changed_while_preparing:{name}"])
    for name in ("depth", "camera_owner"):
        new[name] = None if files[name] is None else hashlib.sha256(files[name]).hexdigest()
    try:
        owner_configs(files)
    except (ValueError, KeyError, TypeError) as err:
        raise AssemblyRefused([f"owner_config:{_owner_part(err)}:{err}"]) from err
    return files, new


class _OwnerConfigError(ValueError):
    def __init__(self, name: str, err: Exception) -> None:
        super().__init__(f"{type(err).__name__}: {err}")
        self.name = name


def _owner_part(err) -> str:
    return getattr(err, "name", "unknown")


def owner_configs(files: dict) -> SimpleNamespace:
    """The owner's configs parsed from the bytes prep kept: ``depth``, ``camera`` (None without the file), ``imu``
    (``ImuSourceConfig``), ``approval`` (``imu_timing_approval``), ``watch_data`` and ``gap_max_s`` (the watch's IMU
    gap limit -- the owner's accel receive gap)."""
    import yaml

    from forklift_core.safety.real_watch import imu_config_from
    from forklift_core.sensors.camera_owner_cfg import camera_owner_from
    from forklift_core.sensors.depth_cfg import depth_config_from
    from forklift_core.sensors.imu_source import imu_source_config_from, imu_timing_approval

    def parsed(name, fn):
        try:
            return fn(yaml.safe_load(files[name].decode("utf-8")))
        except (ValueError, KeyError, TypeError, AttributeError, UnicodeDecodeError, yaml.YAMLError) as err:
            raise _OwnerConfigError(name, err) from err

    imu_raw = parsed("imu", lambda raw: raw)
    watch_data = parsed("watch", lambda raw: raw)
    try:
        imu, approval = imu_source_config_from(imu_raw), imu_timing_approval(imu_raw)
    except (ValueError, KeyError, TypeError) as err:
        raise _OwnerConfigError("imu", err) from err
    try:
        gap = float(imu_config_from(watch_data).gap_max_s)
    except (ValueError, KeyError, TypeError) as err:
        raise _OwnerConfigError("watch", err) from err
    return SimpleNamespace(depth=parsed("depth", depth_config_from),
                           camera=None if files["camera_owner"] is None else parsed("camera_owner", camera_owner_from),
                           imu=imu, approval=approval, watch_data=watch_data, gap_max_s=gap)


def owner_config_changed(paths, hashes: dict) -> list:
    """Under the camera lock (5b-2 plan step 4): the owner's four files read again and compared with the hashes prep
    kept -- ``config_changed_since_prep:<name>`` for each that differs (a camera_owner.yaml absent at prep must still
    be absent). ``invalidate-mount`` / ``camera-mount`` / ``imu-level`` write under the same lock, so a re-mount
    between prep and the open is seen here."""
    out = []
    for name, path in _owner_paths(paths).items():
        try:
            sha = hashlib.sha256(Path(path).read_bytes()).hexdigest()
        except FileNotFoundError:
            sha = None
        except OSError:
            sha = "unreadable"
        if sha != hashes.get(name):
            out.append(f"config_changed_since_prep:{name}")
    return out


def prepare_run(paths: RunPaths, *, clock=time.monotonic_ns, stop: threading.Event | None = None,
                jobs_factory=None, epoch: int | None = None) -> RunPrep:
    """Everything before the model starts (10.3 ②). ``AssemblyRefused`` with the structural reasons, ``RunCancelled``
    once ``stop`` is set (the plan worker closed by whichever side knows last). A failed
    reference plan refuses a HIL or a replay run; an operating one goes on with ``RunPrep.check_plan_ok`` False (or None:
    nothing placed), its pallet and destination placed on the console's map (map placement D7)."""
    import yaml

    from forklift_core.plant.real_vehicle import chassis_model_path
    from forklift_core.sensors.lidar_cfg import lidar_config_from, run_no_return_policy

    stop = stop or threading.Event()
    real_lidar = None
    # the files' hashes before anything is loaded; compared again at the end (a file changed while it was loaded is
    # refused: the run and the operating preconditions judge the same bytes -- Codex unlock U1 review P1-2)
    hashes_at_start = {name: _sha_or_none(p) for name, p in _hashed_files(paths)}
    try:
        _params = chassis_model_path(paths.vehicle)
        hashes_at_start.update(chassis_params=_sha_or_none(_params),
                               chassis_urdf=_sha_or_none(_params.parent / "forklift.urdf"))
    except (OSError, ValueError, TypeError, yaml.YAMLError):
        pass  # the vehicle loader below refuses it with its own reason (vehicle_unreadable)
    operating_ = paths.replay is None and not paths.hil
    if paths.insert_depth_check not in ("off", "observe"):
        raise AssemblyRefused([f"insert_depth_check_unknown:{paths.insert_depth_check}"])
    if paths.insert_depth_check == "observe" and paths.insert_depth_dir is None:
        raise AssemblyRefused(["insert_depth_dir_missing"])
    if paths.full_transport and paths.replay is not None:
        raise AssemblyRefused(["full_transport_not_in_replay"])  # PR-c2 C6: a replay carries no unloading or return
    if paths.layer_file_inside_free and not paths.hil:
        raise AssemblyRefused(["layer_file_inside_free_hil_only"])  # PR-c1 C5: a HIL test flag
    chassis_p = None  # the operating run: the chassis path its vehicle bytes named, kept for the URDF and the end
    vehicle_raw = None  # the operating run: the vehicle file's bytes it is bound to
    chassis_raw = None  # the operating run: those chassis bytes (the no-return policy's nominal body, bundle 5b)
    link = None
    if paths.steer_link is not None:
        link, hashes_at_start["steer_link"] = read_steer_link(paths.steer_link)
    if not operating_:
        try:
            cfg = ra.load_s10a(paths.s10a)
        except (OSError, ValueError, KeyError, TypeError, yaml.YAMLError) as err:
            raise AssemblyRefused([f"s10a_unreadable:{err}"]) from err
        data = read_settings(paths.settings)
        vehicle, kin = read_vehicle(paths.vehicle, link=link)
        watches = asm.build_watches(data, paths.watch, vehicle.wheel_radius_m)
    else:
        # the operating run: S10-A, settings, vehicle (with its chassis model) and watch parsed from the very bytes
        # hashed here -- a file replaced and put back while preparing cannot leave its middle version in the run
        # (Codex U3e-2 rounds 2-3); the end comparison then refuses any file that differs from these bytes
        def bound(path, name):
            try:
                data_ = Path(path).read_bytes()
            except OSError as err:
                raise AssemblyRefused([f"config_unreadable:{name}:{type(err).__name__}"]) from err
            hashes_at_start[name] = hashlib.sha256(data_).hexdigest()
            return data_

        try:
            cfg = ra.s10a_from_mapping(yaml.safe_load(bound(paths.s10a, "s10a").decode("utf-8")))
        except (ValueError, KeyError, TypeError, AttributeError, yaml.YAMLError) as err:
            raise AssemblyRefused([f"s10a_unreadable:{err}"]) from err
        data = read_settings(paths.settings, raw=bound(paths.settings, "settings"))
        try:  # the file a link points at, fixed once before it is read (Codex U3e-2 round 5 P2)
            vehicle_real = Path(paths.vehicle).resolve()
        except (OSError, RuntimeError) as err:
            raise AssemblyRefused([f"config_unreadable:vehicle:{type(err).__name__}"]) from err
        vehicle_raw = bound(vehicle_real, "vehicle")
        try:  # the chassis model the bytes just read name (relative to the file it really is, Codex U3e-2 r4 P2-2)
            from forklift_core.plant.real_vehicle import chassis_path_from

            chassis_p = chassis_path_from(vehicle_real, yaml.safe_load(vehicle_raw.decode("utf-8")))
        except (ValueError, KeyError, TypeError, yaml.YAMLError) as err:
            raise AssemblyRefused([f"vehicle_unreadable:{type(err).__name__}:{err}"]) from err
        chassis_raw = bound(chassis_p, "chassis_params")
        vehicle, kin = read_vehicle(vehicle_real, raw=vehicle_raw, chassis_raw=chassis_raw, link=link)
        watch_raw = bound(paths.watch, "watch")
        try:
            with tempfile.TemporaryDirectory(prefix="forklift-prep-") as snap_:
                watch_copy = Path(snap_) / "safety_watch.yaml"  # the watch loaders take a path: these bytes' copy
                watch_copy.write_bytes(watch_raw)
                watches = asm.build_watches(data, watch_copy, vehicle.wheel_radius_m)
        except OSError as err:
            raise AssemblyRefused([f"config_unreadable:watch_copy:{type(err).__name__}"]) from err
    narrow = getattr(paths, "narrow_aisle", "off") == "on"
    settings, planner, cap = planning_settings(data, kin, narrow_aisle=narrow,
                                               short_ways=getattr(paths, "short_ways", "on") == "on")
    obstacles: list = []
    replay = None
    site = None
    if paths.replay is None and not paths.hil:
        # the operating run (plan 2.8, unlock U2b): the bundle is the registry row's, found before the map is loaded
        from forklift_core.live import real_site as rs_

        if paths.map_bundle is not None:
            raise AssemblyRefused([f"{rs_.PREFIX}:map_bundle_by_hand"])
        try:
            site = rs_.resolve_site(site_record=paths.site_record, registry=paths.registry,
                                    bundle_root=paths.bundle_root, encoder_model=rs_.REAL_ENCODER_MODEL)
        except rs_.SiteRefused as err:
            raise AssemblyRefused([err.reason]) from err
    map_grid = None
    if paths.replay is not None:
        # 7r plan 4: the record and its bundle stand for the HIL scene (no hil: part, no zero start); the configs and
        # the record are checked before anything starts
        from forklift_core.live import replay_assembly as rpa

        if not paths.hil:
            raise AssemblyRefused(["replay_needs_hil"])
        replay = rpa.replay_inputs(paths, watches)
        map_id, occupancy = read_map(rpa.replay_bundle(replay, paths), cfg)
    elif paths.hil:
        obstacles = read_hil_scene(paths.s10a)  # the synthetic LiDAR casts them whatever map plans (round 1 P2)
    if replay is not None:
        pass  # the map read above, from the record's bundle (or --map-bundle)
    elif site is not None:
        try:
            map_id, grid = rs_.read_site_map(site, cfg.map_id)  # every file hashed and parsed from one read
        except rs_.SiteRefused as err:
            raise AssemblyRefused([err.reason]) from err
        try:
            occupancy, map_grid = map_occupancy(grid), grid
        except ValueError as err:  # e.g. a rotated origin: a structured refusal, never an escape (round 2 P3)
            raise AssemblyRefused([f"{rs_.PREFIX}:bundle_grid:{err}"]) from err
    elif paths.map_bundle is not None:
        map_id, occupancy = read_map(paths.map_bundle, cfg)
    elif paths.hil:
        if not cfg.map_id:
            raise AssemblyRefused(["map_id_unset"])
        map_id = cfg.map_id
        occupancy = scene_occupancy(cfg, obstacles, **({"resolution_m": 0.05} if narrow else {}))  # as a survey's map
    else:
        raise AssemblyRefused(["map_bundle_required"])
    refused = ra.s10a_refusal(cfg, map_id)
    if not operating_:  # an operating run's are placed on the console's map (map placement D7)
        refused += [f"{name}_unset" for name in ("check_pallet_pose", "destination") if getattr(cfg, name) is None]
    if paths.hil and replay is None and any(abs(float(v)) > 1e-12 for v in cfg.start_rear):
        refused.append("hil_start_not_zero")  # the odometry origin is the synthetic SLAM's identity (10.5)
    if refused:
        raise AssemblyRefused(refused)
    urdf = (chassis_p if chassis_p is not None else chassis_model_path(paths.vehicle)).parent / "forklift.urdf"
    urdf_src = urdf
    if site is not None:
        # the operating run: the chassis geometry parsed from the very bytes whose hash C6 compares (round 1 P2-2)
        try:
            urdf_src = Path(urdf).read_bytes()
        except OSError as err:
            raise AssemblyRefused([f"config_unreadable:{type(err).__name__}:{err}"]) from err
        if hashlib.sha256(urdf_src).hexdigest() != hashes_at_start.get("chassis_urdf"):
            raise AssemblyRefused(["files_changed_while_preparing:chassis_urdf"])
    try:
        geometry = mission_geometry(urdf_src, cfg.pallet_depth_m, cfg.pallet_width_m, narrow_aisle=narrow,
                                    insert_m=kind_insert_m(cfg.pallet_kind, size=(cfg.pallet_depth_m, cfg.pallet_width_m)))
        axle_to_tip, rear_offset, carriage = chassis_reference(urdf_src)
        def bound_yaml(path, name):
            # the operating run: parsed from the very bytes whose hash the assembly's judgement binds -- a file
            # replaced and put back while preparing cannot leave its middle version here (Codex U3e-2 P2-1)
            data = Path(path).read_bytes()
            if site is not None and hashlib.sha256(data).hexdigest() != hashes_at_start.get(name):
                raise AssemblyRefused([f"files_changed_while_preparing:{name}"])
            return yaml.safe_load(data.decode("utf-8"))

        layer_cfg = bound_yaml(paths.layer, "layer")
        if replay is not None:
            layer_cfg = rpa.replay_layer_cfg(layer_cfg, replay.lidar_cfg)  # one LiDAR source (7r plan 4)
        elif not paths.hil:
            # the operating run: one LiDAR calibration object for the layer and the scan source (U2a, Codex P2-5)
            # parsed from the very bytes hashed: those must be the bytes hashed at the start (Codex U2a round 2 P2-2)
            lidar_bytes = Path(paths.lidar_config).read_bytes()
            if hashlib.sha256(lidar_bytes).hexdigest() != hashes_at_start.get("lidar"):
                raise AssemblyRefused(["files_changed_while_preparing:lidar"])
            real_lidar = lidar_config_from(yaml.safe_load(lidar_bytes.decode("utf-8")))
            # bundle 5b: the no-return policy by the one rule, from the chassis bytes and the layer file judged here
            real_lidar = run_no_return_policy(real_lidar, chassis=yaml.safe_load(chassis_raw.decode("utf-8")),
                                              layer_cfg=layer_cfg)
            layer_cfg = real_layer_cfg(layer_cfg, real_lidar)
        budget = bound_yaml(paths.budget, "budget")
        if site is not None:
            from forklift_core.live.real_preconditions import budget_reasons

            bad_ = budget_reasons(budget)  # the judgement's own rule, on the bytes parsed (Codex U3e-2 rounds 1-2)
            if bad_:
                raise AssemblyRefused(bad_)
        budget_s = float(budget["latency_budget"]["seconds"])
        overdue_end_s = float(budget["overdue_end"]["seconds"])
    except AssemblyRefused:
        raise
    except Exception as err:  # noqa: BLE001 -- a malformed model or layer file is structural
        raise AssemblyRefused([f"config_unreadable:{type(err).__name__}:{err}"]) from err
    if replay is not None:
        cfg = rpa.replay_start(replay, cfg, map_id, rear_offset)  # the record's start for the loop, plan and hello
    if site is not None:
        # C6 (plan 2.8): the report against the files this run reads, before anything starts
        from forklift_core.live import real_site as rs_
        from forklift_core.live.real_loop import START_TOL_M, START_TOL_RAD

        refused = rs_.check_site(site, encoder_model=rs_.REAL_ENCODER_MODEL, lidar_sha256=hashes_at_start.get("lidar"),
                                 chassis_sha256=hashes_at_start.get("chassis_urdf"),
                                 calibration_id=getattr(vehicle, "calibration_id", None), map_id=map_id,
                                 start_rear=cfg.start_rear, rear_offset_m=rear_offset, tol_m=START_TOL_M,
                                 tol_rad=START_TOL_RAD, bounds=cfg.bounds, s10a_sha256=hashes_at_start.get("s10a"))
        if refused:
            raise AssemblyRefused(refused)
    # a wall-clock run (real-time plan D2-D3): the fastest obstacle and permission kernels, compiled before the loop
    from forklift_core import kernels
    from forklift_core.perception.obstacle_grid import prefer_cells

    lift_in, lift_why = None, None
    try:
        lift_in = lift_inputs(urdf_src, paths.vehicle, settings, vehicle_raw=vehicle_raw)
    except Exception as err:  # noqa: BLE001 -- another pick height cannot be chosen (D9); a floor job goes on as it is
        lift_why = f"{type(err).__name__}:{err}"
    lift_timed_, lift_timed_why, lift_timed_sha = lift_timed_table(paths.lift_timed)
    if operating_:  # taken as going by drive time until the board has told (``real_preconditions`` judges a high drop again)
        lift_in = to_the_top(lift_in, lift_timed_)
    lift = raised_lift(cfg, urdf_src, paths.vehicle, settings, vehicle_raw=vehicle_raw, inputs=lift_in)  # 17-a
    kernel_mode = kernels.recorded(kernels.prefer_fast())  # numba with the JIT off is not C14's load (item 19)
    kernel_warm_s = kernels.warm_up()
    map_cells = prefer_cells()
    load_loop_modules()
    plan = check_plan(cfg, planner, geometry, occupancy)
    if not plan.success and not operating_:
        raise AssemblyRefused([f"check_plan:{plan.status}"])
    hashes = {name: _sha_or_none(p) for name, p in _hashed_files(paths)}
    odo = layer_cfg.get("odometry_age") if isinstance(layer_cfg, dict) else None
    hashes["odometry_age"] = _sha_or_none(REPO / odo) if odo else None
    hashes["lift_timed"] = lift_timed_sha
    hashes["chassis_params"] = _sha_or_none(chassis_p if chassis_p is not None else chassis_model_path(paths.vehicle))
    hashes["chassis_urdf"] = _sha_or_none(urdf)
    moved = [name for name, sha in hashes.items() if name in hashes_at_start and hashes_at_start.get(name) != sha]
    if moved:
        raise AssemblyRefused([f"files_changed_while_preparing:{name}" for name in moved])
    if site is not None:
        hashes.update(site.hashes)  # the site record, the registry and the report as judged (U2b)
    if replay is not None:
        hashes.update(replay_record=replay.record.sha256,
                      **{f"{k}_config": v["sha256"] for k, v in replay.configs.items() if v is not None})
    owner_files = None
    if paths.imu_owner:
        owner_files, owner_hashes = read_owner_files(paths, hashes)
        hashes.update(owner_hashes)
    epoch = secrets.randbelow(0x7FFFFFFE) + 1 if epoch is None else int(epoch)
    prep = RunPrep(base_z_m=_base_z_or_none(urdf_src), paths=paths, cfg=cfg, data=data, vehicle=vehicle, kin=kin,
                   settings=settings, planner=planner,
                   cap=cap, geometry=geometry, rear_offset_m=rear_offset, body_front_m=axle_to_tip - carriage,
                   map_id=map_id, occupancy=occupancy, obstacles=obstacles, watches=watches, layer_cfg=layer_cfg,
                   budget_s=budget_s, overdue_end_s=overdue_end_s, channels=RealChannels(), epoch=epoch,
                   welcome=run_welcome(epoch), start_ns=int(clock()), hashes=hashes, check_plan=plan.status,
                   check_legs_m={name: float(getattr(plan, name).length_m) for name in _plan_stages(plan)},
                   kernels={"mode": kernel_mode, "warm_up_s": round(float(kernel_warm_s), 3), "map_cells": map_cells,
                            "route_search": kernels.route_search()}, replay=replay,
                   lidar=real_lidar, site=site, owner_files=owner_files, check_plan_ok=None if plan.status == NOT_PLACED else bool(plan.success),
                   lift=lift, lift_inputs=lift_in, lift_inputs_error=lift_why, map_grid=map_grid,
                   lift_timed=lift_timed_, lift_timed_error=lift_timed_why)
    if jobs_factory is None:
        from forklift_core.planning.plan_worker import PlanWorker, worker_env

        def jobs_factory():  # this run's kernels: a new interpreter would search with the slow reference ones
            return PlanWorker(ready_timeout_s=PLAN_READY_TIMEOUT_S, env=worker_env(kernels.mode()))

    prep.jobs_factory = jobs_factory
    hand = _Handover(jobs_factory)
    while not hand.done.wait(0.05):
        if stop.is_set():
            hand.cancel()
            raise RunCancelled("preparing")
    if stop.is_set():
        hand.cancel()
        raise RunCancelled("preparing")
    if hand.error is not None:
        raise AssemblyRefused([f"plan_worker:{hand.error}"])
    prep.jobs = hand.worker
    if getattr(hand.worker, "route_search", None):  # the process that searches says so itself
        prep.kernels["route_search"] = hand.worker.route_search
    return prep


# --- the sources (design 10.1) ---------------------------------------------------------------------------------------
@dataclass
class RunSources:
    """The run's sources, contract only: ``client`` (HIL here; REAL refused until PR 7's preconditions), the host made
    with that client and the transport it has read the first STATE through, ``scans`` (``scans(now_ns)``,
    ``scan_source_events(now_ns)``, ``sensor``), ``slam`` (the 5c-2 epoch contract + ``map_id``), ``imu``
    (``samples(upto_ns, limit)``) and ``depth`` (``frames(now_ns)`` with a pocket check builder -- None: D5 only by the
    ``d5_pocket`` bypass)."""

    client: Client
    host: object
    transport: object
    scans: object
    slam: object
    imu: object = None
    depth: object = None
    counts: dict = field(default_factory=lambda: {"scans_dropped": 0, "slam_dropped": 0})
    on_assembled: list = field(default_factory=list)  # callbacks given the loop once it exists (late-bound poses)
    # PR 7 design 6.1, 1 (7c-1b-2b): the SLAM path's branch -- called with every scan the feed handed the layer, after
    # the batch cut (the scan the layer takes is the scan SLAM takes); None: the source takes its scans itself
    slam_feed: object = None
    closers: list = field(default_factory=list)  # called once when the run's workers close (sockets the sources hold)
    # the operating run (unlock U2a): whether the IMU qualified (C7, plan 2.7 -- None: not judged, a HIL run)
    imu_qualified: bool | None = None
    # real play PR-2b: the HIL run's wheel-side truth (``--hil-steer-play``; None: the LiDAR on the loop's pose)
    hil_truth: object = None
    imu_reason: str | None = None  # 5b-2b: why C7 left the owner's IMU unqualified (a run event), None when it stands
    # the recognition feed (docs/plans/2026-12-05-recognition-feed.md): the loop's ``Setup`` or None, and why it is off
    recognition: object = None
    recognition_reason: str | None = None
    recognition_feed: object = None  # real_recognition_feed.Feed (its warnings' run events)
    replay: object = None  # replay_assembly.ReplayControl (7r): the run's EOF, drain and read-failure step


class HilPallet:
    """The synthetic HIL's moving pallet (transport plan PR-c1 C5): at its pose until the extract, carried with the
    forks (the pose it was picked at, relative to the rear axle) through the transport and the lowering, then left
    where the truck stood at the tick whose control took the ``settled`` answer (``note``; else where the lowering
    ended). ``returns`` False (default): no returns from it at all, the truck's LiDAR 1.05 m up looks over a pallet on the
    floor; True makes it reflect, standing and carried (the loaded self-reflection case, a stop expected)."""

    CARRIED = ("extract", "transport", "lower")

    def __init__(self, box: tuple, *, returns: bool = False) -> None:
        self.box, self.returns = tuple(box), bool(returns)
        self.state: tuple | None = None  # None: at its pose; ("carried", relative pose); ("placed", box)
        self._last = None  # the truck's last pose while carrying

    @staticmethod
    def _at(pose, rel):
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        return (x + c * rel[0] - s * rel[1], y + s * rel[0] + c * rel[1], yaw + rel[2])

    def note(self, phase: str, pose, settled: bool) -> None:
        """One control tick's pose, outside the revolutions (Codex PR-c1 impl rounds 2-4 P2): the core keeps the place
        the pallet was put down at the ``settled`` answer and may stay in the lower until check (2) answers, so the first
        tick whose control saw the answer puts the carried pallet down at the pose that control used -- not at the pose
        of the revolution before or after it."""
        if self.state is not None and self.state[0] == "carried" and phase == "lower" and settled:
            _bx, _by, hl, hw, _byaw = self.box
            px, py, pyaw = self._at(pose, self.state[1])
            self.state = ("placed", (px, py, hl, hw, pyaw))

    def boxes(self, phase: str, pose) -> list:
        bx, by, hl, hw, byaw = self.box
        if self.state is None and phase in self.CARRIED:
            x, y, yaw = pose
            c, s = math.cos(yaw), math.sin(yaw)
            self.state = ("carried", (c * (bx - x) + s * (by - y), -s * (bx - x) + c * (by - y), byaw - yaw))
        elif self.state is not None and self.state[0] == "carried" and phase not in self.CARRIED:
            px, py, pyaw = self._at(self._last, self.state[1])  # where the lowering ended, not where the truck is now
            self.state = ("placed", (px, py, hl, hw, pyaw))
        if self.state is not None and self.state[0] == "carried":
            self._last = tuple(pose)
        if not self.returns:
            return []
        if self.state is None:
            return [self.box]
        if self.state[0] == "placed":
            return [self.state[1]]
        px, py, pyaw = self._at(pose, self.state[1])
        return [(px, py, hl, hw, pyaw)]


def make_hil_sources(prep: RunPrep, host, transport, *, imu_seed: int = 0, slam_socket: str | None = None,
                     steer_play: str | None = None) -> RunSources:
    """The HIL run's synthetic sources (design 10.2) on a transport whose HIL check holds (else ``SyntheticRefused``):
    the LiDAR casts the scene's obstacles (the target pallet too with ``pallet_returns``) from the loop's odometry pose with the layer's mount,
    once the session check has started; the SLAM keeps the epoch contract on those acquisitions; a still IMU.

    ``slam_socket`` (PR 7 7c-1b-2b): the real SLAM source on a real-mode bridge listening at that Unix socket instead
    of the synthetic SLAM -- fed the scans the layer takes (``slam_feed``), the session's start at the registered
    start pose, the loop's odometry history, continuity generation and every history entry (``odom_listeners``).

    ``steer_play`` (real play PR-2b, the model's ``--steer-play`` given with it): the LiDAR and the carried pallet
    follow the wheel-side truth (``HilWheelTruth``: the plant's dead band mirrored on each STATE) instead of the loop's
    pose, so a pose the loop got wrong shows as the world moving; the SLAM stays on the loop's pose."""
    from forklift_core.live import synthetic_sources as ss
    from forklift_core.localization.start_reloc import base_from_rear

    box: dict = {}
    fixed, pallet = list(prep.obstacles), pallet_box(prep.cfg)
    returned = pallet_returns(prep.paths.s10a)
    truth = None
    if steer_play is not None:
        from forklift_core.live.hil_truth import HilWheelTruth

        truth = HilWheelTruth(prep.vehicle, steer_play)

    def pose():
        return truth.pose if truth is not None else box["loop"].odom_pose
    if getattr(prep.paths, "full_transport", False):
        # transport plan PR-a 11 / PR-c1 C5: the box is fixed; the pallet is picked when the mission enters the
        # extract (only after its ``lifted`` answer; ``loaded()`` is no cue: it holds while lifting and after a
        # recovery restore, Codex round 21 P2), carried until the lowering ends and left there (``HilPallet``)
        box["pallet"] = HilPallet(pallet, returns=returned)

        def boxes():
            loop = box.get("loop")
            if loop is None:
                return fixed + [pallet] * returned
            return fixed + box["pallet"].boxes(loop.core.ms.phase, pose())

        seen: dict = {}

        def note(_entry) -> None:
            # each STATE's odometry step: the pose before this step is the one the previous tick's control used, so
            # the first STATE after the settled answer hands the pallet the answering tick's pose
            loop = box["loop"]
            if "pose" in seen:
                box["pallet"].note(loop.core.ms.phase, seen["pose"], getattr(loop.core, "settled_at", None) is not None)
            seen["pose"] = tuple(pose())
    else:
        boxes = fixed + [pallet] * returned
    scan = ss.SyntheticScan(transport, Client.HIL, prep.start_ns, odom_pose=pose,
                            boxes=boxes, mount=lidar_mount(prep),
                            active=lambda: "loop" in box and bool(box["loop"].permit.session_started))
    # the IMU only where the watches take one (imu: none builds no IMU watch, and the loop refuses a source without it)
    imu = (ss.SyntheticImu(transport, Client.HIL, seed=imu_seed, up=prep.watches.imu.cfg.level_ref)
           if prep.watches.imu_policy == "required" else None)
    if slam_socket is None:
        slam = ss.SyntheticSlam(transport, Client.HIL, scan, map_id=prep.map_id,
                                odom_base=lambda: base_from_rear(box["loop"].odom_pose, prep.rear_offset_m))
        sources = RunSources(client=Client.HIL, host=host, transport=transport, scans=scan, slam=slam, imu=imu)
    else:
        sources = _real_slam_sources(prep, host, transport, scan, imu, box, slam_socket)
    sources.on_assembled.append(lambda loop: box.__setitem__("loop", loop))
    if truth is not None:
        sources.hil_truth = truth
        sources.on_assembled.append(lambda loop: loop.state_listeners.append(lambda st: truth.on_state(st,
                                                                                                      loop.odom_pose)))
    if "pallet" in box:
        sources.on_assembled.append(lambda loop: loop.odom_listeners.append(note))
    return sources


def make_run_sources(prep: RunPrep, host, transport, *, slam_socket: str | None = None,
                     steer_play: str | None = None) -> RunSources:
    """The HIL run's sources: the replay's (7r) when the run replays a record, else the synthetic ones."""
    if prep.replay is not None:
        from forklift_core.live.replay_assembly import make_replay_sources

        if slam_socket is None:
            raise AssemblyRefused(["replay_needs_slam_bridge"])
        if steer_play is not None:
            raise AssemblyRefused(["steer_play_on_replay"])  # the replayed record's poses are its own
        return make_replay_sources(prep, host, transport, slam_socket=slam_socket)
    return make_hil_sources(prep, host, transport, slam_socket=slam_socket, steer_play=steer_play)


def make_real_sources(prep: RunPrep, host, transport, *, scan_sock, slam_socket: str, imu_device=None,
                      clock=time.monotonic_ns, connect_timeout_s: float = 5.0, owner=None,
                      recognition_spec=None, record_recognition_dir=None, insert_deck_dir=None, insert_steer_file=None) -> RunSources:
    """The operating REAL run's sources (docs/plans/2026-11-26-real-operating-assembly.md 2.2, unlock U2a). This call
    owns ``scan_sock`` (the scan container's socket, bound by the caller): it is closed on any failure here and by the
    run's closers afterwards.

    - the real scan source on ``scan_sock`` with the run's one ``LidarConfig`` (``prep.lidar``, the one the layer was
      configured from);
    - the real SLAM source in operating mode on the bridge at ``slam_socket``; its scans reach it only through
      ``slam_feed`` -- the run's branch after the layer accepted the scan (the scan the layer takes is the scan SLAM
      takes, with its acquisition interval);
    - with ``imu_device``, the D435i motion module on an operating IMU source, qualified (C7, plan 2.7) only when its
      config is measured, the watch's level reference is measured, and the profile opened says a rate that fits the
      watch. An unqualified IMU leaves ``imu`` None and ``imu_qualified`` False (the runtime readiness judges it, U3);
      a device started and found unfit is stopped again (a failed stop stays on the closers to be tried again).

    - with ``owner`` (the held D435i owner) and its frame ring, the recognition feed (2026-12-05 feed plan): the loop's
      still-observation ``Setup`` on the ring, the measured mount and the S10-A placement; ``recognition_spec`` is
      ``(spec, spec_hash)`` of the bundled pallet. Recognition off (``recognition_reason``) never refuses the run.

    No D5 depth source (7e-2b on hold)."""
    from forklift_core.live.real_sources import RealScanSource, start_real_imu

    closers: list = [lambda: _close_quietly(scan_sock)]
    try:
        if prep.paths.hil or prep.replay is not None:
            raise AssemblyRefused(["real_sources_on_hil"])
        if prep.lidar is None:
            raise AssemblyRefused(["real_sources_without_lidar_config"])
        box: dict = {}
        sources = _real_slam_operating(prep, host, transport, box, slam_socket, connect_timeout_s)
        closers += sources.closers
        scan = RealScanSource(scan_sock, prep.lidar, prep.start_ns, slam=sources.slam, clock=clock)
        imu, qualified, imu_reason = None, False, None
        if imu_device is not None and getattr(prep, "owner_files", None) is not None:
            qualified, imu, imu_reason = _owner_imu(prep, imu_device, closers, start_real_imu)
        elif imu_device is not None:
            qualified, imu = _real_imu(prep, imu_device, closers, start_real_imu)
        # the feed inside the closers' scope: whatever it starts is closed with the rest on a failure (round 3 P2-3)
        feed_made, recognition_reason = _real_recognition(prep, owner, recognition_spec, closers, clock, box,
                                                          record_dir=record_recognition_dir, insert_dir=insert_deck_dir,
                                                          steer_file=insert_steer_file)
    except BaseException:
        _run_closers(closers)
        raise
    sources.scans, sources.imu, sources.imu_qualified, sources.imu_reason = scan, imu, qualified, imu_reason
    sources.wheels_heading_file = None if insert_steer_file is None else Path(insert_steer_file).with_name("wheels_heading")
    sources.slow_steps_file = None if insert_steer_file is None else Path(insert_steer_file).with_name("slow_near_steps")
    sources.near_the_new_file = None if insert_steer_file is None else Path(insert_steer_file).with_name("near_the_new")
    sources.recognition = None if feed_made is None else feed_made.setup
    sources.recognition_feed, sources.recognition_reason = feed_made, recognition_reason
    sources.slam_feed = scan.offer_for
    sources.closers = closers
    sources.on_assembled.append(lambda loop: box.__setitem__("loop", loop))
    return sources


RECOGNITION_CONFIG = REPO / "config/real/recognition_bundled.yaml"


def _base_z_or_none(urdf_src):
    """The floor -> base_link height of the URDF (path or the bytes prep judged), None when it cannot be read."""
    from forklift_core.live.real_depth import base_z_from_urdf

    try:
        return float(base_z_from_urdf(io.BytesIO(urdf_src) if isinstance(urdf_src, bytes) else urdf_src))
    except Exception:  # noqa: BLE001 -- the recognition feed's input only: off with a reason, never the run
        return None


def _lift_homed(box) -> bool | None:
    """Whether the loop's newest STATE lift is in the homed origin's coordinates (``STATE.lift_status`` HOMED)."""
    st = box["loop"].host.state if "loop" in box else None
    return None if st is None else bool(getattr(st, "lift_homed", False))


def _real_recognition(prep, owner, spec_pair, closers, clock, box, record_dir=None, insert_dir=None, steer_file=None) -> tuple:
    """(Feed or None, reason or None): the feed on the owner's ring (module text of ``make_real_sources``). Optional:
    every failure here is a reason, never a refusal of the run. ``record_dir``: ``--record-recognition``'s folder
    (``recognition_record``), None = nothing kept."""
    ring = getattr(owner, "ring", None)
    if owner is None or ring is None:
        return None, "no_ring"
    try:
        from forklift_core.live import real_recognition_feed as feed
    except Exception as err:  # noqa: BLE001 -- optional (Codex feed round 4 P2-2)
        return None, f"setup_failed:{type(err).__name__}"
    try:
        import yaml

        from forklift_core.perception.bundled_recognition import load_recognition_config

        if spec_pair is None:
            raise feed.FeedRefused("no_spec")
        files = getattr(prep, "owner_files", None) or {}
        if files.get("depth") is None:
            raise feed.FeedRefused("no_depth_config")
        if getattr(prep, "base_z_m", None) is None:
            raise feed.FeedRefused("no_base_z")
        depth_raw = yaml.safe_load(files["depth"].decode("utf-8"))
        lower_stop = feed.lower_stop_reading_m(getattr(getattr(prep, "vehicle", None), "lift", None))
        mount = feed.mount_from_depth(depth_raw, base_z_m=prep.base_z_m, opened_serial=getattr(owner, "serial", None),
                                      lower_stop_m=lower_stop, taped=True)
        cfg_bytes = RECOGNITION_CONFIG.read_bytes()  # one read: hashed and parsed (round 3 P2-4)
        recognition = load_recognition_config(RECOGNITION_CONFIG, data=cfg_bytes)
        spec, spec_hash = spec_pair
        made = feed.build_setup(ring=ring, mount=mount, spec=spec, spec_hash=str(spec_hash),
                                recognition=recognition, config_hash=hashlib.sha256(cfg_bytes).hexdigest(),
                                pallet_id=prep.cfg.pallet_id, check_pallet_pose=prep.cfg.check_pallet_pose,
                                map_id=prep.map_id, rear_offset_m=prep.rear_offset_m, clock=clock,
                                lift_now=lambda: box["loop"]._measured_lift() if "loop" in box else None,  # noqa: SLF001
                                lift_homed_now=lambda: _lift_homed(box),
                                closers=closers, record_dir=record_dir, insert_dir=insert_dir, steer_file=steer_file)
    except feed.FeedRefused as err:
        return None, err.reason
    except Exception as err:  # noqa: BLE001 -- a config that does not parse, a worker thread that did not start
        return None, f"setup_failed:{type(err).__name__}"
    return made, None


def _close_quietly(sock) -> None:
    try:
        sock.close()
    except (OSError, AttributeError):
        pass


def _run_closers(closers) -> None:
    for fn in reversed(closers):
        try:
            fn()
        except Exception:  # noqa: BLE001 -- every part is closed whatever one does
            pass


def _watch_imu_on_hashed_bytes(path, want_sha, watch_cfg):
    """The IMU watch's gap limit when C7's watch side holds on the bytes prep hashed (``want_sha``), else None: the
    level reference (``safety_watch.yaml`` ``imu`` provenance) measured, and the running watch's config (``watch_cfg``,
    built by ``build_watches`` from its own read) equal to the one these bytes give -- the watch that runs is the
    watch that was judged (Codex U2a round 3 P2)."""
    import yaml

    from forklift_core.live.real_preconditions import _provenances  # noqa: PLC2701 -- the one walker
    from forklift_core.safety.real_watch import imu_config_from

    try:
        raw = Path(path).read_bytes()
        if want_sha is None or hashlib.sha256(raw).hexdigest() != want_sha:
            return None
        data = yaml.safe_load(raw.decode("utf-8"))
        judged = imu_config_from(data)
    except (OSError, ValueError, KeyError, TypeError, yaml.YAMLError):
        return None
    level = [prov for key, prov in _provenances(data if isinstance(data, dict) else {}) if key == "imu"]
    if not (level and all(isinstance(prov, dict) and prov.get("measured") is True for prov in level)):
        return None
    if watch_cfg is None or judged != watch_cfg:
        return None
    return float(judged.gap_max_s)


def _real_imu(prep, device, closers, start_real_imu) -> tuple:
    """(qualified, source or None) -- module text of ``make_real_sources``."""
    import yaml

    from forklift_core.sensors.imu_source import imu_source_config_from

    hashes = getattr(prep, "hashes", None) or {}
    want = hashes.get("imu")
    try:
        raw = Path(prep.paths.imu_config).read_bytes()  # read once: hashed and parsed from the same bytes
    except OSError:
        return False, None
    if want is None or hashlib.sha256(raw).hexdigest() != want:
        return False, None  # the IMU config judged only on the bytes prep hashed (Codex U2a round 2 P2-2)
    cfg = imu_source_config_from(yaml.safe_load(raw.decode("utf-8")))
    if not cfg.measured or cfg.delay_bound_s is None or prep.watches.imu is None:
        return False, None
    gap = _watch_imu_on_hashed_bytes(prep.paths.watch, hashes.get("watch"), prep.watches.imu.cfg)
    if gap is None:
        return False, None
    stopped = {"done": False}

    def stop():
        if not stopped["done"]:
            device.stop()  # raises on a failed stop: the closer stays and a later close tries again
            stopped["done"] = True

    closers.append(stop)
    source, fits, _profile = start_real_imu(cfg, device, gap)
    if not fits:
        try:
            stop()
        except Exception:  # noqa: BLE001 -- left on the closers for the next try
            pass
        return False, None
    return True, source


def _owner_imu(prep, face, closers, start_real_imu) -> tuple:
    """C7 for the D435i owner's IMU face (design 2.3, 5b-2 plan step 5): ``(qualified, source or None, reason)``,
    judged on the bytes prep kept (``prep.owner_files``, compared with the disk under the camera lock). In order:
    (a) a verified approval with a basis -- a measured bound alone does not qualify the owner face
    (``imu_delay_bound_unapproved``); (b) the opened owner approvable and its fingerprint the approval's
    (``imu_delay_bound_not_for_profile``); (c) the opened serial = ``depth.yaml mount.record``'s serial =
    ``safety_watch.yaml imu.level_ref_for``'s serial, and the two mount records equal (``imu_level_ref_not_for_device``)
    -- or, with no camera mount measured, a level reference taken by ``imu-stand`` on that serial (the tilt needs the
    direction of gravity in the IMU, not where the camera sits); an ``imu-stand`` reference and a ``stand`` approval
    are one stand's (a later stand that got only its bound written leaves the older reference behind);
    (d) the watch side as for every IMU (measured level provenance, the running watch the judged one:
    ``imu_watch_unqualified``); (e) started, then ``fits_watch`` at the opened accel rate (``imu_profile_unfit``: stopped
    again). The source reads the owner's loss probe."""
    import yaml

    from forklift_core.safety.real_watch import LEVEL_WITHOUT_MOUNT, imu_level_ref_for
    from forklift_core.sensors.depth_cfg import mount_record

    files = prep.owner_files
    cfgs = owner_configs(files)
    approval = cfgs.approval
    if approval is None:
        return False, None, "imu_delay_bound_unapproved"
    owner = (face.profile_info() or {}).get("owner") or {}
    if owner.get("approvable") is not True or owner.get("profile_sha256") != approval.profile_sha256:
        return False, None, "imu_delay_bound_not_for_profile"
    try:
        depth_raw = yaml.safe_load(files["depth"].decode("utf-8"))
        mount = mount_record(depth_raw)
        level = imu_level_ref_for(cfgs.watch_data)
        if ((depth_raw or {}).get("mount") or {}).get("measured") is not True:
            # an old pair left behind an unmeasured mount is no mount (imu-level refuses it too: r1 P2-3); with no
            # pair at all, the stand's own reference for this serial is what there is to compare
            stood = mount is None and level is not None and level[1] == LEVEL_WITHOUT_MOUNT
            mount = level if stood else None
        source = str((cfgs.watch_data["imu"].get("provenance") or {}).get("source"))
        if approval.basis == "stand" and source.startswith("real_calibrate:imu-stand:") \
                and source != approval.decision_id:
            level = None
    except (ValueError, TypeError, AttributeError):
        mount = level = None
    serial = owner.get("serial")
    if mount is None or level is None or not (serial == mount[0] == level[0] and mount[1] == level[1]):
        return False, None, "imu_level_ref_not_for_device"
    hashes = getattr(prep, "hashes", None) or {}
    gap = _watch_imu_on_hashed_bytes(prep.paths.watch, hashes.get("watch"),
                                     getattr(getattr(prep.watches, "imu", None), "cfg", None))
    if gap is None:
        return False, None, "imu_watch_unqualified"
    stopped = {"done": False}

    def stop():
        if not stopped["done"]:
            face.stop()  # detaches the consumer; the owner itself is the holder's to close
            stopped["done"] = True

    closers.append(stop)
    source, fits, _profile = start_real_imu(cfgs.imu, face, min(gap, IMU_APPROVAL_GAP_BUDGET_S), approval=approval,
                                            loss_probe=getattr(face, "loss_probe", None))
    if not fits:
        try:
            stop()
        except Exception:  # noqa: BLE001 -- left on the closers for the next try
            pass
        return False, None, "imu_profile_unfit"
    return True, source, None


def bridge_laser_xyz_yaw(lidar, rear_offset_m: float) -> tuple:
    """base_link <- laser (x, y, z, yaw) from the run's ``LidarConfig`` mount (rear-axle frame) and the chassis's rear
    axle offset: the value the operating hello carries and the SLAM bridge's ``laser_xyz_yaw`` is launched with
    (plan 2.3, unlock U2b; ``tools/real_bridge_laser.py`` prints it for the launcher)."""
    from forklift_core.localization.slam_real_scan import base_from_laser

    return base_from_laser(lidar.mount, rear_offset_m)


def hil_laser_xyz_yaw(layer_cfg: dict, rear_offset_m: float, sensor: str = "lidar") -> tuple:
    """base_link <- laser (x, y, z, yaw) from the layer file's own mount (rear-axle frame, all four parts -- the
    synthetic cast takes only the planar ones): the synthetic HIL's hello carries it, so a bridge launched with another
    mount refuses the run as the operating one does (bundle 5a, Codex plan r3-r5)."""
    from forklift_core.localization.slam_real_scan import base_from_laser

    # the entry the cast and the layer take (_layer_sensors: the last of a repeated name -- Codex impl r1 P3)
    s = [s for s in layer_cfg.get("sensors") or () if str(s.get("name")) == sensor][-1]
    x, y, z = (float(v) for v in s["xyz"])
    return base_from_laser((x, y, z, math.radians(float(s.get("yaw_deg", 0.0)))), rear_offset_m)


def _real_slam_operating(prep: RunPrep, host, transport, box: dict, path: str,
                         connect_timeout_s: float = 5.0) -> RunSources:
    """The real SLAM source for the operating run: as the HIL's (``_real_slam_sources``) but the REAL client, no HIL
    check, and no layer branch (the scan source offers its own scans)."""
    import socket as socket_

    from forklift_core.live.real_site import map_laser
    from forklift_core.live.real_slam_source import RealSlamLink, RealSlamSource
    from forklift_core.localization.start_reloc import base_from_rear

    sock = socket_.socket(socket_.AF_UNIX, socket_.SOCK_STREAM)
    try:
        # the start's remaining time when the operating run gives it (U3e-1 plan 6.1 step 9), never more than 5 s
        sock.settimeout(max(0.001, min(5.0, float(connect_timeout_s))))
        sock.connect(str(path))
    except OSError as err:
        sock.close()
        raise AssemblyRefused([f"slam_bridge:{err}"]) from err

    def boot():
        st = host.state
        return None if st is None else int(st.boot_id)

    check = own_match_check(prep)
    try:
        slam = RealSlamSource(
            RealSlamLink(sock), mode="operating", map_id=prep.map_id, start_ns=prep.start_ns, check=check,
            start_pose=base_from_rear(tuple(float(v) for v in prep.cfg.start_rear), prep.rear_offset_m),
            odom_history=lambda: box["loop"].odom_history,
            odom_base=lambda: base_from_rear(box["loop"].odom_pose, prep.rear_offset_m),
            odom_gen=lambda: box["loop"].odom_gen, boot=boot, rear_offset_m=prep.rear_offset_m,
            session_epoch=lambda: prep.epoch, hil_gate=None, reply_wait_s=RUN_REPLY_WAIT_S, start_known=prep.start_known,
            base_from_laser=bridge_laser_xyz_yaw(prep.lidar, prep.rear_offset_m),
            map_laser=map_laser(getattr(getattr(prep, "site", None), "bundle", None)))
    except BaseException:
        sock.close()
        if check is not None:
            check.close()
        raise
    slam.client = Client.REAL
    sources = RunSources(client=Client.REAL, host=host, transport=transport, scans=None, slam=slam, imu=None)
    sources.on_assembled.append(lambda loop: loop.odom_listeners.append(slam.odom_step))
    sources.closers.append(sock.close)
    if check is not None:
        sources.closers.append(check.close)
        sources.on_assembled.append(lambda loop: setattr(slam, "own_rows", _WarnedRows(loop)))
    return sources


class _WarnedRows:
    """The SLAM source's rows of the own match, as the loop's warnings (the record and the status's last few)."""

    def __init__(self, loop) -> None:
        self._loop, self.n = loop, 0

    def append(self, row: dict) -> None:
        self.n += 1
        self._loop.warn(self._loop._t(int(self._loop.clock())), row["kind"],  # noqa: SLF001
                        {k: v for k, v in row.items() if k != "kind"}, key=self.n)


def own_match_check(prep: RunPrep):
    """The truck's own match beside the SLAM's answers (plan 2026-12-27-slam-own-match.md), or None: switched off, no
    map at hand, or a process that cannot start -- the run goes on with the SLAM's answers as they are."""
    from forklift_core.live.slam_check import CheckApart

    if getattr(prep.paths, "slam_own_match", "on") != "on" or getattr(prep, "map_grid", None) is None:
        return None
    out = getattr(prep.paths, "insert_depth_dir", None)  # the run's folder, when it has one
    try:
        return CheckApart(prep.map_grid, prep.geometry.unloaded_footprint, lidar_mount(prep), prep.rear_offset_m,
                          log=None if out is None else str(Path(out) / "slam_scans.bin"))
    except Exception:  # noqa: BLE001
        return None


def _real_slam_sources(prep: RunPrep, host, transport, scan, imu, box: dict, path: str) -> RunSources:
    """The real SLAM source on the bridge at ``path`` (7c-1b-2b): connected here (a refused connection refuses the
    assembly), its scans the layer's own (the synthetic cast is exact: its first beam is the interval)."""
    import socket as socket_

    sock = socket_.socket(socket_.AF_UNIX, socket_.SOCK_STREAM)
    try:
        sock.settimeout(5.0)
        sock.connect(str(path))
    except OSError as err:
        sock.close()
        raise AssemblyRefused([f"slam_bridge:{err}"]) from err

    def boot():
        st = host.state
        return None if st is None else int(st.boot_id)

    try:
        return _real_slam_on(sock, prep, host, transport, scan, imu, box, boot)
    except BaseException:
        sock.close()  # never left to the collector (Codex 7c-1b-2b round 1 P2-2)
        raise


def _real_slam_on(sock, prep, host, transport, scan, imu, box, boot) -> RunSources:
    from forklift_core.live.real_slam_source import RealSlamLink, RealSlamSource
    from forklift_core.localization.slam_real_scan import from_layer
    from forklift_core.localization.start_reloc import base_from_rear

    # operating, named here (7a-3 plan 3, Codex round 3 P2-1): the HIL's synthetic cast is exact -- its first beam
    # is its interval -- so its scans start the session and carry evidence as before
    slam = RealSlamSource(
        RealSlamLink(sock), mode="operating", map_id=prep.map_id, start_ns=prep.start_ns,
        start_pose=base_from_rear(tuple(float(v) for v in prep.cfg.start_rear), prep.rear_offset_m),
        odom_history=lambda: box["loop"].odom_history,
        odom_base=lambda: base_from_rear(box["loop"].odom_pose, prep.rear_offset_m),
        odom_gen=lambda: box["loop"].odom_gen, boot=boot, rear_offset_m=prep.rear_offset_m,
        session_epoch=lambda: prep.epoch, reply_wait_s=RUN_REPLY_WAIT_S, start_known=prep.start_known,
        # 7r plan 3: the HIL transport's own check, judged at every entry point (a HIL run's source only)
        hil_gate=lambda: (getattr(transport, "hil_plant", False) is True, getattr(transport, "hil_boot", None),
                          getattr(transport, "hil_losses", 0)),
        # bundle 5a: the mount the synthetic scan casts from, compared by the bridge (its digest on every ready); a
        # replay (scan None here, its record's mount judged by replay_start) keeps its own path (Codex impl r1 P2-2)
        base_from_laser=None if scan is None else hil_laser_xyz_yaw(prep.layer_cfg, prep.rear_offset_m))
    slam.client = Client.HIL
    sources = RunSources(client=Client.HIL, host=host, transport=transport, scans=scan, slam=slam, imu=imu,
                         slam_feed=lambda layer_scan: slam.offer(from_layer(layer_scan, prep.start_ns)))
    sources.on_assembled.append(lambda loop: loop.odom_listeners.append(slam.odom_step))
    sources.closers.append(sock.close)
    return sources


class _NullHolds:
    """S10-A's phases never hold at a cusp (the hold phases are return_home's; S10-A stops at the lift)."""

    def sync(self, *a, **k):
        pass

    def tick(self, *a, **k):
        pass

    def held(self, *a, **k):
        return {}

    def decide(self, *a, **k):
        pass

    def close_watch(self, *a, **k):
        pass


class _SlamGuard:
    """The SLAM source behind the loop: any exception marks the loop's ``fatal_source`` (and still raises, so that tick
    is an emergency), at most SLAM_REPLIES_PER_CALL replies a call (the oldest dropped, counted)."""

    def __init__(self, src, mark, counts) -> None:
        self._src, self._mark, self._counts = src, mark, counts
        self.map_id = getattr(src, "map_id", None)
        # PR 7 design 6.1, 2: the real source's acceptance checks and seed end states, behind the same guard (only
        # when the source has them: the loop asks for them by presence)
        for name in ("can_confirm", "can_seed", "seed_state"):
            if callable(getattr(src, name, None)):
                setattr(self, name, lambda *a, _n=name: self._call(_n, *a))

    # what the bridge said at the session's start, for the page
    start_reason = property(lambda self: getattr(self._src, "start_reason", None))
    start_walls_hidden = property(lambda self: getattr(self._src, "start_walls_hidden", False))

    def _call(self, name, *a):
        try:
            return getattr(self._src, name)(*a)
        except Exception as exc:
            self._mark(f"slam:{name}:{type(exc).__name__}:{exc}")
            raise

    def relocalize(self, epoch):
        return self._call("relocalize", epoch)

    def seed(self, epoch, base_pose, stamp_s):
        return self._call("seed", epoch, base_pose, stamp_s)

    def request_processed(self, epoch, attempt, not_before):
        return self._call("request_processed", epoch, attempt, not_before)

    def replies(self, now_ns):
        try:
            out = list(getattr(self._src, "replies")(now_ns))  # the iteration is the source's too (round 1 P3)
        except Exception as exc:
            self._mark(f"slam:replies:{type(exc).__name__}:{exc}")
            raise
        if len(out) > SLAM_REPLIES_PER_CALL:
            self._counts["slam_dropped"] += len(out) - SLAM_REPLIES_PER_CALL
            out = out[-SLAM_REPLIES_PER_CALL:]
        return out


class _ImuGuard:
    """The IMU behind the loop: a ``SourceFatal`` marks the run fatal; any other error is the 5b missing batch. A
    source with ``generation()`` (PR 7 design 5) keeps it behind the same guard."""

    def __init__(self, src, mark) -> None:
        self._src, self._mark = src, mark
        if callable(getattr(src, "generation", None)):
            self.generation = self._generation

    @property
    def last_read_capped(self) -> bool:
        try:
            return getattr(self._src, "last_read_capped", False) is True
        except SourceFatal as exc:  # marked as any other read's; the frame waits (round 2 P2)
            self._mark(f"imu:{exc}")
            return True

    @property
    def stopped(self) -> str | None:
        return getattr(self._src, "stopped", None)

    @property
    def gone(self) -> bool:
        return getattr(self._src, "gone", False) is True

    def _generation(self):
        try:
            return self._src.generation()
        except SourceFatal as exc:
            self._mark(f"imu:{exc}")
            raise

    def samples(self, upto_ns, limit):
        try:
            return list(self._src.samples(upto_ns, limit))  # its iteration too (round 2 P1-2)
        except SourceFatal as exc:
            self._mark(f"imu:{exc}")
            raise


class _DepthGuard:
    def __init__(self, src, mark) -> None:
        self._src, self._mark = src, mark

    def frames(self, now_ns):
        try:
            return list(self._src.frames(now_ns))  # its iteration too (round 2 P1-2)
        except Exception as exc:
            self._mark(f"depth:{type(exc).__name__}:{exc}")
            raise


def assembly_refusal(prep: RunPrep, sources: RunSources, events=None) -> list:
    """Every structural reason the run is not assembled (design 10.1); empty: it may."""
    out = []
    client = sources.client
    if client is Client.REAL:
        # the operating unlock (plan 2.4): S10's preconditions instead of PR 7's unconditional refusal (the lock that
        # refused whatever the record said was removed by U3e-2)
        judged = real_preconditions(prep, sources.host, sources.transport)
        prep.judgement = list(judged)  # the list the assembly judged on; the run's grant takes this one (U3e-1)
        out += judged
        if prep.precondition_warnings:
            # refusal bundle 2 (plan 2.2 path 1): the record's row right after the judgement
            _emit(events, {"t": "precondition_warnings", "warnings": [dict(w) for w in prep.precondition_warnings]})
    elif client is not Client.HIL:
        out.append(f"client_unsupported:{client}")
    host_client = getattr(sources.host, "client", None)
    if host_client is not client:
        out.append(f"host_client_mismatch:{host_client}")
    for name in ("scans", "slam", "imu"):
        src_client = getattr(getattr(sources, name), "client", client)
        if getattr(sources, name) is not None and src_client is not client:
            out.append(f"source_client_mismatch:{name}")
    tr = sources.transport
    if getattr(tr, "fake_mcu", False) is True:
        out.append("transport_fake_mcu")
    if client is Client.HIL and getattr(tr, "hil_plant", False) is not True:
        out.append("hil_check_not_held")
    if getattr(sources.slam, "map_id", None) != prep.map_id:
        out.append(f"slam_map_mismatch:{getattr(sources.slam, 'map_id', None)}")
    names = {str(s.get("name")) for s in prep.layer_cfg.get("sensors") or ()}
    sensor = getattr(sources.scans, "sensor", None)
    if sensor not in names:
        out.append(f"scan_sensor_unknown:{sensor}")
    if prep.watches.imu_policy == "required" and sources.imu is None and client is not Client.REAL:
        out.append("imu_required")  # the operating run's unqualified IMU is a readiness refusal instead (plan 2.7)
    if sources.depth is None and "d5_pocket" not in BYPASSABLE:
        out.append("no_depth_no_bypass")
    if prep.jobs is None:
        out.append("plan_worker_missing")
    elif not isinstance(getattr(type(prep.jobs), "alive", None), property) and not hasattr(prep.jobs, "alive"):
        out.append("plan_worker_no_liveness")
    if sources.depth is not None and (not callable(getattr(sources.depth, "pocket_frame", None))
                                      or not callable(getattr(sources.depth, "pocket_check", None))):
        out.append("depth_without_pocket_hooks")
    return out


def _plan_stages(plan) -> list:
    """The stages the reference plan has (a stage not planned is left out)."""
    from forklift_core.live import real_case_a as rca

    return [name for name in ("approach", "insert", *rca.FULL_TRANSPORT_LEGS) if getattr(plan, name, None) is not None]


def leg_lengths_m(prep, pallet=None, drop=None) -> dict:
    """The carry and return legs' lengths for the pallet and the drop as placed: the reference plan's when they are the
    settings' own and it succeeded, else the straight lines between the places (map placement D7: only a warning is
    made of them). Nothing placed yet: zeros."""
    from forklift_core.live import real_case_a as rca

    cfg, g = prep.cfg, prep.geometry
    pallet = cfg.check_pallet_pose if pallet is None else pallet
    drop = cfg.destination if drop is None else drop
    if pallet is None or drop is None:
        return dict.fromkeys(rca.FULL_TRANSPORT_LEGS, 0.0)

    def line(a, b):
        return math.hypot(float(a[0]) - float(b[0]), float(a[1]) - float(b[1]))

    def same(a, b):  # a restored yaw is within +-pi, the settings' as they were written
        return b is not None and line(a, b) < 1e-6 and abs(math.remainder(float(a[2]) - float(b[2]), math.tau)) < 1e-6

    if prep.check_plan_ok and same(pallet, cfg.check_pallet_pose) and same(drop, cfg.destination):
        return dict(prep.check_legs_m)

    return {"extract": float(g.extraction_m), "transport": line(pallet, drop), "withdraw": float(g.withdrawal_m),
            "return_home": line(drop, cfg.wait_pose)}


def run_time_budget_s(prep, pallet=None, drop=None, *, lift_plan=...) -> float:
    """The operating submit's run-time margin (U3b-1; transport plan PR-a 10): autonomy.yaml's
    ``mission_time_budget_s``, and with the full transport that plus the carry and return legs (``leg_lengths_m`` of
    the pallet and the drop as placed, the settings' own by default; ``real_case_a.full_transport_budget_s``) at the
    slower of each stage speed and the declared (bypass) speed."""
    from forklift_core.live import real_case_a as rca

    base = run_time_setting(prep.data, "mission_time_budget_s", rca.MISSION_TIME_BUDGET_S)
    if prep.lift_by_time:  # over the ramped lift's own time: the presses' (Codex PR 3 r1 P2)
        plan_ = (None if prep.lift is None else prep.lift.plan) if lift_plan is ... else lift_plan
        base += prep.lift_timed.drive_s(run_time_setting(prep.data, "lift_target_m", 0.2) if plan_ is None
                                        else float(plan_.carry_command_m), loaded=True,
                                        lower=prep.paths.full_transport)
    base += raised_extra_s(prep, lift_plan)  # 17-a (Codex plan r2 P2-3): S10 and the full transport alike
    if not prep.paths.full_transport:
        return base
    from forklift_core.live.real_loop import DECLARED_SPEED_MPS

    d = prep.data
    # a slam or f1 bypass caps every leg at the declared speed (``RealLoop._speed_cap``) and may be set at any time:
    # reckoned at the slower of the stage speed and that cap (Codex transport plan round 16 P2)
    speeds = {k: min(float(v), DECLARED_SPEED_MPS) for k, v in (d.get("speeds") or {}).items()}
    try:
        return rca.full_transport_budget_s(base, leg_lengths_m(prep, pallet, drop), speeds,
                                           lift_target_m=run_time_setting(d, "lift_target_m", 0.0),
                                           lift_rate_mps=run_time_setting(d, "lift_rate_mps", 0.0))
    except ValueError as err:
        raise AssemblyRefused([str(err)]) from err


def raised_extra_s(prep, plan=...) -> float:
    """17-a: a raised pick's lift time beyond the floor job's -- the stand-and-lift to the pick height and the carry
    above lift_target_m, up and down -- at the slower of the host rate and the board's. ``plan``: this pick's (D9), the
    run's own when not named."""
    from forklift_core.live import real_lift_plan as rlp

    if plan is ...:
        plan = None if getattr(prep, "lift", None) is None else prep.lift.plan
    if plan is None:
        return 0.0
    d = prep.data
    rate = min(run_time_setting(d, "lift_rate_mps", rlp.BOARD_LIFT_RATE_MPS), rlp.BOARD_LIFT_RATE_MPS)
    above = max(0.0, float(plan.carry_command_m) - run_time_setting(d, "lift_target_m", float(plan.carry_command_m)))
    return (float(plan.pick_command_m) + 2.0 * above) / rate


def run_time_setting(data: dict, key: str, default: float) -> float:
    """A run-time margin from autonomy.yaml (U3b-1): a finite positive number, else the run is refused -- a NaN would
    leave every comparison open (Codex U3b-1 round 1 P2-4)."""
    v = data.get(key, default) if isinstance(data, dict) else default
    try:
        ok = not isinstance(v, bool) and isinstance(v, (int, float)) and math.isfinite(float(v)) and v > 0
    except OverflowError:
        ok = False  # an integer too large for a float (round 2 P3)
    if not ok:
        raise AssemblyRefused([f"settings_unreadable:{key}"])
    return float(v)


SESSION_MAX_S = 3600.0


def session_duration(*, requested_s: float | None) -> dict:
    """PR-c2 C10, map placement D7: the session's duration. An explicit ``--duration-s`` is the operator's choice (its
    range is the CLI's refusal); omitted, an hour -- what it will carry is placed while it runs, so nothing is reckoned
    from the settings' plan, and each submit is compared with what is left (``run_time_short``)."""
    return {"requested_s": None if requested_s is None else float(requested_s),
            "applied_s": SESSION_MAX_S if requested_s is None else float(requested_s)}


def placement_judge(prep):
    """What is placed on the map, judged with the mission's own geometry, planner and survey map (map placement PR-4)."""
    from forklift_core.live.placement_judge import PlacementJudge
    from forklift_core.live.real_recognition import truck_parts
    from forklift_core.mission.core import MissionCore
    from forklift_core.planning.geometry import Bounds

    lead = MissionCore.known_lead_m(prep.geometry, prep.planner)
    return PlacementJudge(scene={"geometry": prep.geometry, "bounds": Bounds(*(float(v) for v in prep.cfg.bounds)),
                                 "occupancy": prep.occupancy, "planner": prep.planner,
                                 "parts": truck_parts(prep.geometry),
                                 "lead_m": lead, "retry_straight_m": lead + MissionCore.LEAD_RETRY_MARGIN_M},
                          make=prep.jobs_factory)


def _case_a_started(prep, box=None):
    """The operating run's adoption check (plan 2.4, U3b-1; refusal bundle 2 plan 1.3 #7): every driven stage is read
    to its end (``rca.path_check``). A structural refusal -- a stage missing, an insert reverse, an approach reverse
    within the D5 lead -- raises and the loop ends the mission before any ARM; a corridor breach or an approach
    reverse goes on with a ``case_a_path`` warning and the console's view of the adopted path (``box["loop"]``)."""
    from forklift_core.live import real_case_a as rca
    from forklift_core.mission.core import MissionCore

    def started(t, inputs, plan, ready):
        if (inputs or {}).get("kind") in ("B", "C"):
            # 10b-2: B's adoption is the core's own (range rectangle, fork clearance, confirmed area); 10b-3b-2: so is
            # C's (c_fork_clearance, the judge) -- the taped corridor is A's
            return
        cfg = prep.cfg
        loop_ = None if box is None else box.get("loop")
        # the loop's reference is where the pallet is placed now (map placement D6), fixed while a mission runs
        pose_ = cfg.check_pallet_pose if loop_ is None else loop_.check_pallet_pose
        if pose_ is None:
            raise asm.RealRequireFailed("case_a:placement_unset")
        seg = rca.corridor(cfg.start_rear, pose_, prep.geometry.inserted_offset_m)
        lead_ = MissionCore.known_lead_m(prep.geometry, getattr(prep, "planner", None))
        check = rca.path_check(plan, seg, d5_lead_m=lead_)
        core_ = getattr(loop_, "core", None)
        again = ((core_.state.get("async_plans") or [{}])[-1].get("lead_retry") if core_ is not None else None) or {}
        check.figures["planned_again"] = bool(again.get("taken"))
        if check.refusals:
            if loop_ is not None and check.refusals[0] == "case_a:approach_reverse_in_d5_lead":
                # the second plan did not go either: the way back it lacked (its straight is that much longer than the
                # refused first plan's), and how far back the first plan would have had the truck
                back = float(check.figures["reverse_m"])
                loop_.case_a_no_room = {"need_m": back + lead_ - prep.geometry.alignment_straight_m
                                        + MissionCore.LEAD_RETRY_MARGIN_M, "push_m": back,
                                        # put down earlier, in that way back: the truck is not to be pushed there
                                        "pallets": list(again.get("blocking_pallets", ()))}
            raise asm.RealRequireFailed(check.refusals[0])
        if loop_ is not None:
            loop_.case_a_adopted(t, plan, check, seg)

    return started


def board_facts(host, transport) -> dict:
    """The first STATE's facts for the operating preconditions: the opened fd's USB product string and serial, the
    first STATE read on that fd (the transport's own; else the host's latest), the host's build refusal for it, and
    whether any bad build was ever seen on the fd."""
    state = getattr(transport, "first_state", None) or getattr(host, "state", None)
    refusal = None
    if state is not None:
        try:
            refusal = host.build_refusal(state)
        except Exception as err:  # noqa: BLE001 -- recorded as the refusal
            refusal = f"build_refusal:{type(err).__name__}"
    return {"usb_product": getattr(transport, "usb_product", None), "usb_serial": getattr(transport, "usb_serial", None),
            "state_seen": state is not None, "drive_refusal": refusal,
            "boot_id": None if state is None else int(state.boot_id),
            "vehicle_calibration": None if state is None else int(state.vehicle_calibration),
            "lift_reads": None if state is None
            else not (FaultFlag(int(state.fault_flags)) & FaultFlag.LIFT_SENSOR_INVALID),
            "bad_build_seen": bool(getattr(transport, "bad_build_seen", False))}


def real_preconditions(prep, host, transport) -> list:
    """``real_preconditions.operating_preconditions`` on this run's paths and the board's facts (plan 2.4)."""
    import yaml

    from forklift_core.live import real_preconditions as rp

    p = prep.paths
    try:
        facts = rp.gather(record_path=p.preconditions, lidar_path=p.lidar_config, imu_path=p.imu_config,
                          settings_path=p.settings, s10a_path=p.s10a, layer_path=p.layer, budget_path=p.budget,
                          vehicle_path=p.vehicle, watch_path=p.watch, board=board_facts(host, transport),
                          lift_timed_path=p.lift_timed)
    except rp.GATHER_ERRORS as err:
        return [f"precondition:facts_unreadable:{type(err).__name__}:{err}"]
    # the corridor end the run will drive is the one prep built from the chassis it loaded, not a second reading
    # (Codex unlock U1 review round 3 P1)
    facts.inserted_offset_m = float(prep.geometry.inserted_offset_m)
    # C14's kernels: the ones this run took (prepare_run's prefer_fast), not a second reading (review item 19)
    kern = getattr(prep, "kernels", None)
    if isinstance(kern, dict) and kern.get("mode"):
        facts.kernel_mode = str(kern["mode"])
    # C12 compares the record with the calibration the run loaded, not a second reading (Codex U1 round 4 P1)
    if facts.vehicle_calibration_id != prep.vehicle.calibration_id:
        changed_calib = True
    else:
        changed_calib = False
    facts.vehicle_calibration_id = prep.vehicle.calibration_id
    prep.lift_by_time = facts.lift_by_time
    out, attended = rp.operating_preconditions(facts), []
    if getattr(p, "attended", None) is not None:
        out, attended = rp.attended_split(facts, out, p.attended, p.stop_check, now=time.time())
    c11_lift = ((facts.record or {}).get("items") or {}).get("lift")
    if prep.lift_inputs is not None:
        by_time = prep.lift_timed if facts.lift_by_time else None
        prep.lift_inputs = to_the_top(replace(prep.lift_inputs, c11_lift=c11_lift, check_c11=not facts.lift_by_time), by_time)
        plan = None if prep.lift is None else prep.lift.plan
        if by_time is None and plan is not None and prep.lift_timed is not None and plan.carry_command_m == prep.lift_timed.top_m:
            from forklift_core.live import real_lift_plan as rlp  # the encoder reads: carried as high as that lift may go

            try:
                prep.lift = prep.lift_inputs.lift_for(plan.pick_m, plan.drop_m)
            except rlp.RealLiftRefused as err:
                out += err.reasons
    if prep.lift is not None and prep.lift.plan is not None and not facts.lift_by_time:
        # 17-a (lead 2026-12-08): the raised carry height covered by a C11 row whose reading followed the tape
        from forklift_core.live import real_lift_plan as rlp

        out += rlp.carry_refusal(prep.lift.plan, c11_lift)
    prep.operator_load = rp.operator_load(facts)  # the same record bytes as the judgement (plan 2.9)
    if prep.operator_load is not None and prep.lift is not None and prep.lift.plan is not None:
        # 17-a (Codex plan r2 P1-3): the pallet confirmation's head-room line names this job's carry height
        prep.operator_load = {**prep.operator_load, "carry_m": float(prep.lift.plan.carry_command_m),
                              "pick_surface_m": float(prep.lift.plan.pick_m),
                              **({"drop_surface_m": float(prep.lift.plan.drop_m)} if prep.lift.plan.drop_m > 0.0 else {})}
    prep.precondition_warnings = [{**w, "applied": applied_value(prep, w["file"], w["key"])}
                                  for w in rp.operating_warnings(facts) + attended] + steer_link_warning(p)
    if changed_calib:
        out.append("precondition:files_changed:vehicle_calibration")
    # the judgement's bytes are the ones the run loaded (Codex unlock U1 review P1-2)
    out += [f"precondition:files_changed:{name}" for name, sha in facts.file_hashes.items()
            if name in prep.hashes and prep.hashes[name] != sha]
    out += [f"precondition:files_changed:{name}" for name in ("chassis_params", "chassis_urdf")
            if prep.hashes.get(name) is None or facts.file_hashes.get(name) != prep.hashes.get(name)]
    if facts.stop_files.get("odometry_age") != prep.hashes.get("odometry_age"):
        out.append("precondition:files_changed:odometry_age")
    return out


def applied_value(prep, file: str, key: str):
    """Refusal bundle 2 (plan 1.4): the value the run actually applies for a warned precondition -- read from the
    resolved vehicle (a nominal wheel radius is the chassis model's), the run's LidarConfig and its SafetyWatch config,
    not the raw YAML."""
    v = prep.vehicle
    try:
        if file == "watch":  # lead 2026-12-12: the thresholds the run's SafetyWatch judges on
            c = prep.watches.safety.cfg
            if key == "current":
                return {"limit_a": [None if math.isinf(x) else float(x) for x in c.current_limit_a],
                        "hold_s": float(c.current_hold_s)}
            if key == "wheel":
                return {"tol_mps": float(c.wheel_tol_mps), "floor_mps": float(c.wheel_floor_mps),
                        "hold_s": float(c.wheel_hold_s)}
        if file == "lidar" and key == "mount":
            m = prep.lidar.mount
            return {"xyz_m": [float(m[0]), float(m[1]), float(m[2])], "yaw_deg": float(math.degrees(m[3]))}
        if key in ("wheel_counts.left", "wheel_counts.right"):
            return float(v.counts_per_wheel_rev[0 if key.endswith("left") else 1])
        if key == "wheel_radius":
            return [float(r) for r in v.wheel_radius_m]
        if key == "steering_map":
            return {"kind": v.steering.kind, "angle_range_rad": [float(a) for a in v.steering.angle_range],
                    "curvature_range_inv_m": [float(c) for c in v.steering.curvature_range]}
        if key == "wheel_rate_limit":
            return float(v.wheel_rate_limit_rad_s)
        if key == "wheel_feedforward":
            return float(v.wheel_kff_duty_per_rad_s)
        if key == "steering_control.play_compensation" and linked_play(prep.kin) is not None:
            return None  # the measured table steers in its place
        if key == "steering_control.play_compensation":
            return {"half_rad": float(v.steering_control["play_compensation"]["half_up_rad"])}
        if key == "fork_spacing":
            return float(v.fork_spacing_m)
        if key == "steering_control":
            return {k: float(x) if isinstance(x, (int, float)) and not isinstance(x, bool) else x
                    for k, x in dict(v.steering_control).items()}
    except Exception as err:  # noqa: BLE001 -- a value not readable is told as such, never a refusal
        return {"error": type(err).__name__}
    return None


def real_layer_cfg(layer_cfg: dict, lidar) -> dict:
    """The operating run's layer file with the LiDAR mount, the scan period and whether the mount is measured from the
    run's one ``LidarConfig`` (docs/plans/2026-11-26-real-operating-assembly.md 2.3: the layer's projection, stop delay
    and odometry allowance and the SLAM's scans use one calibration -- the replay's rule, ``replay_layer_cfg``)."""
    from forklift_core.live.replay_assembly import replay_layer_cfg

    out = replay_layer_cfg(layer_cfg, lidar)
    out["sensors"][0]["measured"] = bool(lidar.mount_measured)
    return out


def layer_grid_for(grid_cfg, client, *, replay: bool, keep_file: bool = False):
    """The layer's grid for this run: the synthetic HIL run (no self mask to confirm) frees the cells under the body on
    the beams alone (GridConfig.inside_free_observed, HIL 2026-12-06 hold:unknown); the operating run and a replay of
    recorded real scans (a HIL client too) keep the layer file's value until the hardware day's real-scan check
    (Codex boundary round 5 P2). ``keep_file`` (``--layer-file-inside-free``, PR-c1 C5): the synthetic HIL run keeps
    the file's value too."""
    if client is Client.HIL and not replay and not keep_file and not grid_cfg.inside_free_observed:
        return replace(grid_cfg, inside_free_observed=True)
    return grid_cfg


def inside_free_for_run(layer_cfg: dict, client, *, counts_per_m, lidar_sha256, replay: bool = False,
                        keep_file: bool = False):
    """PR-c1 C5: the per-scan inside-body gate this run takes from the layer file's 4b mapping (None: none). A plain
    ``true`` is the synthetic HIL's run-wide form only: the operating client refuses it. The synthetic HIL run keeps its
    own run-wide rule (``layer_grid_for``) unless ``keep_file`` (``--layer-file-inside-free``) or a replay of recorded
    real scans asks for the file's (Codex PR-c1 impl round 1 P2-4: its synthetic STATEs never match a real 4b
    binding). A segment change counts one late tick later (a tick's commands go out within ``LATE_START_S``)."""
    from forklift_core.live.real_layer import inside_free_gate_from
    from forklift_core.live.real_loop import LATE_START_S

    if client is Client.REAL and (layer_cfg.get("grid") or {}).get("inside_free_observed") is True:
        raise AssemblyRefused(["inside_free_observed_true_operating"])
    if client is not Client.REAL and not replay and not keep_file:
        return None
    gate = inside_free_gate_from(layer_cfg, counts_per_m=counts_per_m, lidar_sha256=lidar_sha256)
    if gate is not None:
        gate.transition_margin_s = float(LATE_START_S)
    return gate


SCAN_AGE_ROOM_S = 0.25


def layer_max_age_s(lc) -> float:
    """The layer's map age limit: the configured one and ``SCAN_AGE_ROOM_S`` more, an older map's stop being that much
    longer; never past the readiness's own limit (it would latch first)."""
    return min(round(float(lc["permission"]["sensor_timeout_s"]) + SCAN_AGE_ROOM_S, 9), ra.SCAN_MAX_AGE_S)


def _layer_sensors(layer_cfg: dict) -> dict:
    out = {}
    for s in layer_cfg.get("sensors") or ():
        xyz = [float(v) for v in s["xyz"]]
        out[str(s["name"])] = ((xyz[0], xyz[1], math.radians(float(s.get("yaw_deg", 0.0)))), True,
                               {"measured": s.get("measured") is True})
    return out


def git_head(repo: Path) -> str | None:
    """The checkout's HEAD commit read from its files (a worktree's ``gitdir``, loose or packed refs); None when it
    cannot be read. A record field only."""
    try:
        git = Path(repo) / ".git"
        if git.is_file():
            git = (git.parent / git.read_text().split("gitdir:", 1)[1].strip()).resolve()
        common = git
        if (git / "commondir").is_file():
            common = (git / (git / "commondir").read_text().strip()).resolve()
        head = (git / "HEAD").read_text().strip()
        if not head.startswith("ref:"):
            return head or None
        ref = head[4:].strip()
        for base in (git, common):
            if (base / ref).is_file():
                return (base / ref).read_text().strip() or None
        packed = common / "packed-refs"
        if packed.is_file():
            for line in packed.read_text().splitlines():
                if line.endswith(" " + ref):
                    return line.split(" ", 1)[0]
    except Exception:  # noqa: BLE001
        return None
    return None


def insert_depth_observer(prep: RunPrep, layer, out_dir):
    """B3: the insert-depth observer of an ``observe`` run, its worker started now (warmed during the start-up; not
    ready at an insertion's start: observe off for the run with a warning)."""
    from forklift_core.live.insert_depth_real import InsertDepthObserver, MatchWorker

    rev = git_head(REPO)  # file reads only (Codex impl round 1 P2-5: no process inside the start-up budget)
    worker = MatchWorker()
    worker.start()
    settings = {"layer_sha256": prep.hashes.get("layer"), "lidar_sha256": prep.hashes.get("lidar"),
                "range_min_m": float(layer.grid_config.range_min_m)}
    return InsertDepthObserver(mount=lidar_mount(prep), run_id=f"{prep.epoch}", out_dir=Path(out_dir),
                               worker=worker, settings=settings, revision=rev)


def lidar_mount(prep: RunPrep, sensor: str = "lidar") -> tuple:
    """The scan's mount in the rear-axle frame as the layer places it (the synthetic scan casts from the same)."""
    return _layer_sensors(prep.layer_cfg)[sensor][0]


def lift_timed_table(path) -> tuple:
    """``(table, why, sha256)`` from one reading of the file: no table while it says it is not measured, or with
    ``why`` when it is unreadable."""
    from forklift_core.plant.lift_timed import parse_lift_timed

    sha = None
    try:
        data = Path(path).read_bytes()
        sha = hashlib.sha256(data).hexdigest()
        return parse_lift_timed(data.decode("utf-8")), None, sha
    except (OSError, ValueError) as err:
        return None, f"{type(err).__name__}:{err}", sha


def wire_timed_lift(loop, prep, sources) -> None:
    """The lift by drive time on the loop (docs/plans/2026-12-17-lift-by-drive-time.md 4): nothing without a measured
    table, and nothing on a board whose product string does not name the open-loop press (``ol=1``) -- it would refuse
    every one. A transport without a product string (the model's pty) is taken as having it. The battery's scale comes
    with it, for the console also without a table."""
    from forklift_core.live.teleop_lift import open_press_board
    from forklift_core.live.timed_lift import TimedLift
    from forklift_core.mcu_link.battery import battery_volts, load_battery_scale

    with contextlib.suppress(OSError, ValueError):  # no volts: the console shows the raw reading
        loop.battery_scale = load_battery_scale()
    if prep.lift_timed_error is not None:
        loop.warn(0.0, "lift_timed_unreadable", {"why": prep.lift_timed_error})
    product = getattr(sources.transport, "usb_product", None)
    if prep.lift_timed is None or (product is not None and not open_press_board(product)):
        return
    lift_ = getattr(prep.vehicle, "lift", None)
    loop.timed_lift = TimedLift(prep.lift_timed, duty_sign=1 if lift_ is None else int(lift_.value("duty_sign")))
    loop.timed_lift.waived = bool(prep.lift_by_time)
    loop.permit.lift_estimated = lambda: loop.timed_lift.active and loop.timed_lift.height_m is not None
    loop.port.lift_of = lambda state: lift_of(loop, state)  # the port's movable frames read the same height
    if (scale := loop.battery_scale) is not None:  # else the measured speeds as they are
        loop.battery_volts_of = lambda state: battery_volts(state.battery_adc, scale)


# plain integers: read some five times a control cycle, where the enum's own ``&`` was half of it
_GAP_BIT, _LIFT_BIT, _LIFT_RANGE_BIT = (int(b) for b in (FaultFlag.ENCODER_GAP, FaultFlag.LIFT_SENSOR_INVALID, FaultFlag.LIFT_OUT_OF_RANGE))
_STEER_BITS, _CUT_BITS = int(FaultFlag.STEER_SENSOR_INVALID | FaultFlag.STEER_OUT_OF_RANGE), int(ENCODER_CUT)


def measurement_view(host, timed_lift=None, gap_standing=False):
    """The production measurement evidence from the newest STATE (design 10.1): steering and lift valid and in range,
    the wheel counts' faults clear. ``timed_lift``: a lift without its encoder whose height is estimated counts too.
    ``gap_standing``: the gap the board reports was one the wheels stood over (``RealLoop.gap_standing``), no fault."""
    s = host.state
    if s is None:
        return ra.MeasurementView(False, False, False, False)
    f = int(s.fault_flags) & ~(_GAP_BIT if gap_standing else 0)
    steer = not f & _STEER_BITS and math.isfinite(float(s.steering_rad))
    lift = not f & _LIFT_BIT and math.isfinite(float(s.lift_m))
    origin = lift and not f & _LIFT_RANGE_BIT
    if timed_lift is not None and timed_lift.active and timed_lift.height_m is not None:
        lift = origin = True
    elif timed_lift is not None and timed_lift.unproven:
        origin = False  # the encoder came back in a run whose C11 went without it (Codex PR 3 r1 P1)
    return ra.MeasurementView(bool(steer), bool(lift), bool(origin), not f & _CUT_BITS)


def assemble_run(prep: RunPrep, sources: RunSources, *, events=None, clock=time.monotonic_ns,
                 layer_worker=None, rate_rho: float | None = None) -> "RealRun":
    """The loop on the given sources (design 10.1), or ``AssemblyRefused``. ``layer_worker``: the layer's worker
    (default a ``ProcessWorker``; the fake-clock tests pass a synchronous one -- the only thing they replace)."""
    from forklift_core.live.real_layer import V_SCAN_SHARE, V_SCAN_SHARE_PLAIN, RealLayer, real_layer_configs
    from forklift_core.planning import Pose2D
    from forklift_core.hostclock import mono_budget_s
    from forklift_core.live.real_teleop import DelayBound, EncoderSpeedParams, real_auto_refusal
    from forklift_core.localization.slam_pose import SlamPoseTracker
    from forklift_core.localization.start_reloc import base_from_rear
    from forklift_core.perception.obstacle_grid import AgeErrorTable
    from forklift_core.planning.geometry import Footprint
    from forklift_core.plant.port import RealPlantPort
    from forklift_core.plant.real_vehicle import RealOdometry
    from forklift_core.live.real_cusp import RealCuspMonitor, swing_hooks
    from forklift_core.safety.arbiter import Arbiter, ArbiterConfig

    refused = assembly_refusal(prep, sources, events)
    if refused:
        raise AssemblyRefused(refused)
    cfg, kin, vehicle, host = prep.cfg, prep.kin, prep.vehicle, sources.host
    box: dict = {}

    def mark(why: str) -> None:
        loop_ = box.get("loop")
        if loop_ is not None:
            # the guard calls this inside its except: the exception kept for the SLAM end's class (refusal bundle 1)
            loop_.mark_fatal(why, sys.exc_info()[1])

    port = RealPlantPort(host, kin, lift_motion_counts=True)
    # the odometry begins as the map where the start was found on it (2026-12-25 operating-start-place): the layer's grid,
    # laid along the odometry's axes, stays the field's own size whichever way the truck stands
    odo = RealOdometry(vehicle, max_gap_s=0.2, carry_gaps=True, initial_pose=_odom_start(prep))
    tracker = SlamPoseTracker(max_age_s=ra.SLAM_MAX_AGE_S, hold_limit_m=ra.HOLD_MAX_M, bootstrap_scan_id=0,
                              same_correction=ra.SLAM_SAME_CORRECTION, stand_correction=ra.SLAM_STAND_CORRECTION)
    # the real SLAM source starts by relocalizing (PR 7 design 6.1, 6, 7c-2c): no identity
    # correction -- the session opens a generation the operator confirms (or declares) on the bridge's first instance
    from forklift_core.live.real_slam_source import RealSlamSource

    # by kind, not by the epoch contract: the synthetic SLAM has ``relocalize`` too (Codex 7c-2c round 1 P2)
    real_slam = isinstance(sources.slam, RealSlamSource)
    if not real_slam:
        # the synthetic SLAM only (HIL, refused otherwise): the start is the odometry origin and its correction the
        # identity (10.5), so tracking starts on it
        tracker.receive(0, -1.0, "processed", (0.0, 0.0, 0.0))

    def odom_base():
        return base_from_rear(box["loop"].odom_pose, prep.rear_offset_m)

    def slam_rear(t):
        from forklift_core.localization.start_reloc import rear_from_base

        tracker.hold_limit_m = box["loop"].hold_limit_now()  # PR-a 5: the tracker reads the loop's one limit
        base = tracker.map_from_base(t, odom_base(), closed=box["loop"].slam_read_closed)
        return np.asarray(rear_from_base(base, prep.rear_offset_m), dtype=float)

    def steering():
        q = box["loop"]._measured_steering()  # noqa: SLF001
        return (0.0 if q is None else q,)

    tick = SimpleNamespace(slam_rear=slam_rear, speed=lambda: box["loop"].speed, steering=steering, kinematics=kin,
                           loaded=lambda: box["loop"].loaded(), cusp_holds=_NullHolds(),
                           # PR-b 4+0: the replan phases with the transport core (core_options turns it on)
                           cusp_monitor=RealCuspMonitor(
                               replan_phases=REAL_REPLAN_PHASES, window_phases=("approach",),
                               end_phases=REAL_END_PHASES,
                               window_open=lambda: box["loop"].core.approach_waits_known(),
                               # docs/plans/2026-12-18-swing-creep.md: a stall on a halved leg gives the leg its creep
                               # back first (none with it off: the monitor asks nothing, Codex impl round 3 P1-1)
                               **swing_hooks(lambda: box["loop"].core,
                                             getattr(prep.paths, "swing_creep", "on") == "on")),
                           standing=lambda: bool(box["loop"].core.slam.get("stop_now")),
                           play_standing=lambda: box["loop"].play_standing(),
                           now_s=lambda: (int(clock()) - prep.start_ns) / 1e9)
    # the real layer from the configuration files (10.9: the budget, the overdue end, the scan period, the state
    # delay and the sensor timeout read here, not the rig's constants)
    lc, b = prep.layer_cfg, prep.layer_cfg["bridge"]
    data = (REPO / lc["odometry_age"]).read_bytes()  # one read: parsed and hashed from the same bytes
    if prep.hashes.get("odometry_age") is not None and hashlib.sha256(data).hexdigest() != prep.hashes["odometry_age"]:
        raise AssemblyRefused(["files_changed:odometry_age"])  # the table judged is the table the layer takes
    age = json.loads(data.decode("utf-8"))
    table = AgeErrorTable(tuple(age["ages_s"]), tuple(age["cumulative_position_m"]), tuple(age["cumulative_yaw_rad"]))
    # how far the truck may curve between a scan and its placement: AUTO never commands past its own range (the
    # steering map reaches +-45 deg for the teleop since 2026-12-08; the layer keeps the range it had before, Codex
    # #869 r3). The encoder bound below stays on the whole map: a measurement, not a command.
    kappa = max(abs(k) for k in vehicle.auto_command_curvature_range)
    if linked_play(kin) is not None:
        kappa = kin.play.curvature_max(kappa)  # the strong truck's at those commands (operating-link-play 2b)
    v_scan = (V_SCAN_SHARE if linked_play(kin) is not None else V_SCAN_SHARE_PLAIN) * float(cfg.max_speed_mps)
    # the layer's grid over the S10-A field and a metre round it (the odometry frame is the map frame at the HIL start,
    # 10.5); the teleop bridge's +-hall_half_m square (800 x 800 cells) is far larger than the field it drives in
    x0, x1, y0, y1 = _odom_bounds(cfg, _odom_start(prep))
    hall = SimpleNamespace(x_min_m=x0 - HALL_MARGIN_M, x_max_m=x1 + HALL_MARGIN_M, y_min_m=y0 - HALL_MARGIN_M,
                           y_max_m=y1 + HALL_MARGIN_M)
    # the STATE delay a measurement interval may have and still place scans (design 10.10): the layer file's 0.03 s is
    # the teleop bridge's measured bound; the 50 Hz loop reads once per 20 ms over a 10 ms STATE period, so its
    # round-trip bound reaches 30-40 ms and 0.03 s would leave every other STATE out and no scan placed
    # the transport's PairClock (hostclock, v3): the delay bounds come converted from RAW, so the budget (stated for
    # the RAW bound) is compared and the timing width built on its MONOTONIC length
    raw_of = getattr(getattr(sources.transport, "clock", None), "raw_of", None)
    if raw_of is None and sources.client is Client.REAL:
        # plan D3: the rate guard reads RAW twins; every operating transport has them since #890 (LoopTtyTransport's
        # PairClock), so a link without them is a wiring error, never a run without the clock check
        raise AssemblyRefused(["link_clock_not_raw"])
    scan_period_s = float(b["scan_period_s"])
    state_delay_s = RUN_STATE_DELAY_S if raw_of is None else mono_budget_s(RUN_STATE_DELAY_S)
    grid_cfg, perm_cfg = real_layer_configs(lc, error_table=table, budget_s=prep.budget_s,
                                            scan_period_s=scan_period_s, state_delay_s=state_delay_s,
                                            v_scan_mps=v_scan, kappa_max_inv_m=kappa,
                                            hall=hall)
    play_ = getattr(kin, "play", None)
    if linked_play(kin) is not None:
        # how much wider the stop arc's outline ends than the layer file's at the speed cap and the worst motor angle,
        # the side the wheels rest on not known: worked out again for every ask (``RealLayer.wheel_band``), warned only
        from forklift_core.control.drive_permission import DrivePermission
        from forklift_core.live.real_layer import free_reach_m

        load_, reach_ = prep.geometry.loaded_footprint, free_reach_m(grid_cfg)
        # a loaded truck whose own corner and stop do not fit in it holds ``unknown`` wherever it stands: said at the start
        short_ = reach_ < math.hypot(load_.front_m, load_.half_width_m) + perm_cfg.stopping.distance_m(
            float(cfg.max_speed_mps))
        length_ = perm_cfg.stopping.distance_m(float(cfg.max_speed_mps)) + perm_cfg.step_m
        extra_ = {name: DrivePermission.arc_slack(length_, shape, play_.slack_max())[0]
                  for name, shape in (("empty", prep.geometry.unloaded_footprint),
                                      ("loaded", prep.geometry.loaded_footprint))}
        _emit(events, {"t": "steer_link", "table": play_.link.spec(), "motor_max_rad": play_.q_max,
                       "curvature_inv_m": {"plan": prep.cap, "tracker": prep.settings["tracker_curvature_inv_m"]},
                       "scan_curvature_inv_m": kappa, "permit_extra_m": extra_,
                       "free_reach_m": reach_,
                       "warnings": ["permit_wider"] + (["free_reach_short"] if short_ else []) + (["play_compensation_ignored"]
                                                       if "play_compensation" in vehicle.steering_control else [])})
    elif play_ is not None:
        # the fixed play compensation (plan 2026-12-12-real-play-compensation D1, Codex plan review 6 P1): each side's
        # error bound over the stop distance at the AUTO speed cap moves the outline (fork tips and load
        # included) no farther than the permit's envelope, widened to it; the entry itself was checked when read
        envelope_ = play_outline_envelope(
            play_.comp, vehicle.steering, perm_cfg.stopping, envelope_m=float(perm_cfg.envelope_offset_m),
            footprints=[prep.geometry.unloaded_footprint, prep.geometry.loaded_footprint],
            max_speed_mps=float(cfg.max_speed_mps))
        perm_cfg = replace(perm_cfg, envelope_offset_m=envelope_)
        for w in prep.precondition_warnings:  # the entry not measured: the warning says what it widened
            if w["key"] == "steering_control.play_compensation" and isinstance(w.get("applied"), dict):
                w["applied"]["envelope_m"] = envelope_
        _emit(events, {"t": "play_compensation", "measured": play_.comp.measured, "envelope_m": envelope_,
                       **play_.record()})
    grid_cfg = layer_grid_for(grid_cfg, sources.client, replay=prep.replay is not None,
                              keep_file=bool(getattr(prep.paths, "layer_file_inside_free", False)))
    # PR-c1 C5: the per-scan inside-body gate from the layer file's 4b mapping (counts per metre only from a measured
    # turns_per_m; the LiDAR settings hash this run reads)
    lift_ = getattr(vehicle, "lift", None)
    inside_gate = inside_free_for_run(
        lc, sources.client, lidar_sha256=prep.hashes.get("lidar"),
        counts_per_m=(lift_.height_counts_per_m() if lift_ is not None else None),
        replay=prep.replay is not None, keep_file=bool(getattr(prep.paths, "layer_file_inside_free", False)))
    _emit(events, {"t": "inside_free_config", "grid": bool(grid_cfg.inside_free_observed),
                   "per_scan_gate": inside_gate is not None,
                   "keep_file": bool(getattr(prep.paths, "layer_file_inside_free", False))})
    hull = prep.geometry.unloaded_footprint
    body = Footprint(prep.body_front_m, hull.rear_m, hull.half_width_m)
    if layer_worker is None:  # the maps in a process of their own: they held the control thread's Python lock (2026-12-28)
        from forklift_core.live.layer_process import ProcessWorker

        layer_worker = ProcessWorker(told=lambda row: _emit(events, row))
    worker = layer_worker
    try:
        layer = RealLayer(grid_cfg, perm_cfg, sensors=_layer_sensors(lc), unloaded=hull,
                          loaded=prep.geometry.loaded_footprint, body=body,
                          placer=lambda a, b_: box["loop"].place_scan(a, b_), budget_s=prep.budget_s,
                          overdue_end_s=prep.overdue_end_s, scan_period_s=scan_period_s,
                          scan_max_age_s=layer_max_age_s(lc),
                          late_maps=True, worker=worker,
                          odom_now=lambda: box["loop"].odom_travel)
        layer.on_points = getattr(prep.paths, "narrow_aisle", "off") == "on"  # the marks' usual growth closes the aisle: 21 cm of each side
        if prep.replay is None:  # a replayed scan was not taken by this run's wheels
            layer.scan_less = lambda a, b_: box["loop"].scan_less_error(a, b_)
        if inside_gate is not None:
            from forklift_core.live.inside_free_gate import CleanScanGate

            layer.inside_free_gate = inside_gate.verdict
            layer.inside_free_decided = inside_gate.decided
            layer.inside_free_clean_only = isinstance(inside_gate, CleanScanGate)
        layer.looked_past = True  # else it stands before a cell beside a mark the beams went past (ws1 33704, 33705)
        layer.no_return_static = no_return_static(scan_lidar(prep))  # bundle 5b: the status's policy view
        policy_ = getattr(scan_lidar(prep), "no_return", None)
        if policy_ is not None and prep.occupancy is not None:  # the registered map's word on beams without a value
            from forklift_core.live.map_view import MapView

            layer.map_view = MapView(prep.occupancy, policy_, float(lc["range_max_m"]))
        if prep.replay is None and prep.occupancy is not None:  # a person on the way: stood before from 45 cm (lead 2026-12-29)
            from forklift_core.live.new_things import NewThings

            layer.new_things = NewThings(prep.occupancy, off_file=getattr(sources, "near_the_new_file", None))
            layer.new_things.place = lambda: box["loop"].odom_pose
        if linked_play(kin) is not None:
            def wheel_band():
                # the axis' response too, as in B's and C's bounds: while armed the motor went up to 0.82 deg past the known
                # angles (0.02 rad is 1.15). A DISARM may let it turn up to 2.7 deg: that is not covered
                return kin.play.curvature_band(*box["loop"].steer_reach(), past=STEER_RESPONSE_NOMINAL_RAD)

            layer.wheel_band = wheel_band
        hooks = asm.RealHooks(lift_m=lambda: float("nan") if host.state is None
                              else float(host.state.lift_m if "loop" not in box else lift_of(box["loop"], host.state)),
                              lift_drive=lambda: box["loop"].lift_drive() if "loop" in box else None,
                              # refusal bundle 4 item 3: the raise's stand is judged on distinct, fresh STATEs
                              lift_sample=lambda: (box["loop"].lift_sample() if "loop" in box
                                                   else (float("nan"), None, None, False, float("nan"),
                                                         float("nan"))),
                              odom_base=odom_base, ready=lambda t, inputs: None,
                              started=_case_a_started(prep, box) if sources.client is Client.REAL
                              else (lambda *a: None),
                              # U3b-2: the operating run's bypass region must be the one its D5 confirmation named
                              confirmed_region=(lambda: box["loop"].confirmed_region())
                              if sources.client is Client.REAL and sources.depth is None else None,
                              record=lambda name, obj: _emit(events, record_row(name, obj)),  # bundle 2 1.5
                              geometry=prep.geometry,
                              # the depth source's frame and check builder (PR 7; HIL has none: D5 only by the bypass)
                              pocket_frame=None if sources.depth is None else (
                                  lambda: _frame_seen(box, sources.depth)),
                              pocket_check=None if sources.depth is None else (
                                  lambda *a: _register_check(box, sources.depth, a)),
                              operator=lambda r: box["loop"].operator_check(r), tick=tick, layer=layer,
                              occupancy=lambda: box["loop"].planning_occupancy(),
                              grid_ready=lambda newer_than_s=None: box["loop"].planning_ready(newer_than_s),  # PR-b 3
                              grid_newest=lambda: box["loop"].grid_newest_s(),  # PR-b 1
                              warn=lambda t, kind, values, key=None: box["loop"].warn(t, kind, values, key),  # PR-b 1
                              c_grids=lambda c: box["loop"].c_planning_grids(c),  # 10b-3b
                              c_transition=lambda t: box["loop"].c_transition_check(t),  # 10b-3b-2
                              c_insert_end=lambda t: box["loop"].c_insert_end_check(t),  # refusal bundle 4
                              raise_stand=lambda t: box["loop"].raise_stand(t),  # 17-a
                              raise_insert_wait=lambda t: box["loop"].raise_insert_wait(t),
                              raise_tips=lambda: box["loop"].raise_tips(),
                              drop_overhang=lambda pose: None if box["loop"].placement is None
                              else box["loop"].placement.drop_overhang_m(pose),  # raised drop 4
                              others=lambda: box["loop"].others_on_route(),
                              # 10b-3b (R9): a C mission's confirmed region on the operating client, any depth source
                              c_confirmed_region=(lambda: box["loop"].c_confirmed_region())
                              if sources.client is Client.REAL else None)
        core = asm.assemble(
            cfg=cfg, loaded_map_id=prep.map_id, geometry=prep.geometry, pallet_geometry=None, kinematics=kin,
            settings=prep.settings, planner_config=prep.planner, travel_config=prep.planner,
            # (a map registered under a lower cap keeps it: its stages go at that, not refused)
            speeds={k: min(float(v), float(cfg.max_speed_mps)) for k, v in prep.data["speeds"].items()}, mission_stages=prep.data["mission_stages"],
            curvatures={"preview": prep.cap}, layer=layer, applied=(0.0, 0.0, 0.0), slam_tracker=tracker,
            jobs=prep.jobs, hooks=hooks,
            extra_options=core_options(prep.settings, prep.rear_offset_m,
                                       None if prep.lift is None else prep.lift.plan,
                                       lead_retry=sources.client is Client.REAL,
                                       insert_follow=getattr(prep.paths, "insert_follow_slam", "on") != "off",
                                       swing_creep=getattr(prep.paths, "swing_creep", "on") == "on",
                                       cusp_presteer=getattr(prep.paths, "cusp_presteer", "off") == "on",
                                       c_relook=getattr(prep.paths, "c_relook", "off") == "on",
                                       permit_clearance_m=permit_clearance_m(layer.permission.config),
                                       narrow_aisle=getattr(prep.paths, "narrow_aisle", "off") == "on",
                                       leg_ends=getattr(prep.paths, "leg_ends", "on") == "on"),
            stop_at_lift=not prep.paths.full_transport, full_transport_allowed=True)  # PR-c2 C6: open on both clients
        if layer.new_things is not None:
            layer.new_things.asks = lambda: core.ms.phase != "insert"  # five seconds before a blocked way end an insert
        core.obstacle.update(ticks={}, min_allowed={}, slowed={}, reasons={})
        tokens = itertools.count(1)
        token_prefix = secrets.token_hex(4)
        arbiter = Arbiter(prep.epoch, ArbiterConfig(tick_s=0.02, auto_lease_loss="wait", external_stop=True,
                                                    disarm_ignores_control_gen=True, real_requests=True,
                                                    fault_clear_requests=True),
                          lambda: f"{token_prefix}-{next(tokens)}", mission=core.commands)
        link = RealLink(arbiter, prep.channels, tick_period_s=0.05, state_period_s=0.1)
        permit = ra.AutoPermit(host, port, outstanding=port.outstanding,
                               stop_since=lambda n: box["loop"].rearm_stand(n))
        arbiter.rearm_refusal, arbiter.on_rearmed = permit.arbiter_callbacks()  # seconds -> ns (10.1)
        params = EncoderSpeedParams(radius_m=vehicle.wheel_radius_m, counts_per_rev=vehicle.counts_per_wheel_rev,
                                    track_m=vehicle.track_m,  # the physical range: a measurement, not a command
                                    kappa_max=max(abs(k) for k in vehicle.steering.curvature_range),
                                    steering=vehicle.steering,  # each reading's own bound (2026-12-09, lead)
                                    steering_rate_rad_s=float(vehicle.steering_control["steering_rate_rad_s"]),
                                    axle_accel_mps2=0.5, max_age_s=0.1, dt_min_s=0.02, dt_max_s=0.2)

        def t_of(n):
            return (int(n) - prep.start_ns) / 1e9

        def snapshot_view(n):
            key, applied_v = layer.installed_key(), int(core.obstacle["version"])
            newest = layer.installed_newest_s()
            applied_c = tuple(float(v) for v in core.obstacle["applied"])
            wait_ = layer.watchdog(t_of(n))
            # the correction the installed result was made with, compared with the one applied now (round 1 P2)
            return ra.SnapshotView(None if key is None else layer.installed_correction(), applied_c,
                                   None if newest is None else int(prep.start_ns + newest * 1e9),
                                   layer.installing(), None if key is None else key.correction_gen, applied_v,
                                   carried=layer.carried(applied_c),
                                   layer_wait=wait_ if wait_ == "layer_overdue" else None)

        def worker_ok(n):
            return bool(prep.jobs.alive) and worker.alive

        def link_reason(n):
            if not host.health(n).fresh:
                return "stale"
            why = host.build_refusal()
            if why is not None:
                return f"build:{why}"
            rate = box["loop"].rate  # plan D3: clock_rate / clock_rate_unverified on a strict bound, else None
            return None if rate is None else rate.reason()

        operating = sources.client is Client.REAL  # the operating REAL run (make_real_sources), never HIL or replay
        # C7 (plan 2.7): qualified only with its source started on a measured config and a fitting profile, and the
        # watch required; autonomy.yaml's imu: none is unqualified there (a setting never removes the watch)
        imu_unqualified = operating and not (sources.imu is not None and sources.imu_qualified is True
                                             and prep.watches.imu_policy == "required")
        evidence = ra.Evidence(
            worker_ok=worker_ok, baseline_ok=lambda n: core.baseline is not None,
            layer_ok=lambda n: layer.ok(t_of(n)), link_reason=link_reason,
            measurement=lambda n: measurement_view(host, box["loop"].timed_lift, box["loop"].gap_standing),
            odometry_continuous=lambda n: box["loop"].odom_continuous,
            # the loop replaces pose_reply_ns with its own epoch's freshness (an epoch-contract source, 5c-2 design 6, 4)
            # the hold's owner is the mission it began in (core.hold_slam) against the running mission -- both mission
            # ids in the generation fields (4b: "a hold must be this mission's"; a pause or a wait moves the control
            # generation within one mission; round 1 P2)
            slam=lambda n: ra.SlamView(tracker.mode, None, float(getattr(tracker, "hold_travel_m", 0.0)),
                                       getattr(core, "hold_mission_id", None) if tracker.mode == "holding" else None,
                                       box["loop"].hold_limit_now()),
            snapshot=snapshot_view,
            operator_start_ok=lambda n: box["loop"].operator_start.ok(
                None if arbiter.lease is None else arbiter.lease.lease_id),
            core_refusal=lambda n: real_auto_refusal(core.safety_state(None)),
            mission_gen=lambda n: core.commands.mission_id,
            imu_unqualified=(lambda n: True) if imu_unqualified else None)
        scans = sources.scans
        counts = sources.counts

        def scan_events(now_ns):
            for kind, sensor in scans.scan_source_events(now_ns):
                if kind == "lost":
                    layer.source_lost(sensor)
                elif kind == "connected":
                    layer.source_connected(sensor)
                elif kind == "boundary" and operating:
                    box["loop"].scan_boundary(now_ns, sensor)  # U3a: the evidence boundary's latch
                else:
                    raise ValueError(f"scan source event {kind!r}")

        from forklift_core.live.scan_silence import ScanSilences

        silences = ScanSilences(getattr(scans, "sock", None), lambda row: box["loop"]._emit(row))  # noqa: SLF001

        def scan_feed(now_ns):
            scan_events(now_ns)
            loop_ = box["loop"]
            got = list(scans.scans(now_ns))
            silences.tick(now_ns, getattr(scans, "last_rx_ns", None))
            if loop_.standstill is not None:
                for sc in got:  # PR-c2 C-hw: the raw scans, before the layer (the standstill record's ring)
                    loop_.standstill.offer(sc)
            if loop_.insert_depth is not None:
                loop_.insert_depth_scans(got, getattr(scans, "told_generation", None))  # B3: before the layer
            deliver_scans(got, layer, now_s=lambda: loop_._t(now_ns),  # noqa: SLF001
                          initial=lambda: (tuple(core.obstacle["applied"]), int(core.obstacle["version"])),
                          slam_feed=sources.slam_feed, counts=counts, mark=mark)
            fatal = getattr(scans, "fatal", None)
            if fatal is not None:
                mark(f"scan:{fatal}")  # 7r: the replay's socket_error / replay_mismatch ends the run (plan 3)

        loop = RealLoop(core=core, session=RealSession(core, link), permit=permit, port=port, host=host, link=link,
                        channels=prep.channels, transport=sources.transport, params=params, odometry=odo,
                        kinematics=kin, max_speed_mps=float(cfg.max_speed_mps), start_ns=prep.start_ns,
                        slam_source=_SlamGuard(sources.slam, mark, counts), evidence=evidence,
                        # the plan's return leg ends at the S10-A wait pose (S10 stops at the lift; the planner plans the
                        # whole mission, as the dry assembly's reference plan)
                        base_scenario=core.options.scenario, wait_pose=Pose2D(*(float(v) for v in cfg.wait_pose)),
                        depth_source=None if sources.depth is None else _DepthGuard(sources.depth, mark),
                        clock=clock, real_layer=layer,
                        # the transport's PairClock (hostclock, v3): the delay bound's anchors on its stamps' RAW twins
                        delay_bound=DelayBound(raw_of=raw_of),
                        rate_rho=RUN_RATE_RHO if rate_rho is None else float(rate_rho),
                        state_delay_s=state_delay_s, v_scan_mps=v_scan,
                        pallet_size=(float(cfg.pallet_depth_m), float(cfg.pallet_width_m)), kappa_max_inv_m=kappa,
                        operator_start=asm.OperatorStart(prep.epoch), start_rear=tuple(cfg.start_rear),
                        rear_offset_m=prep.rear_offset_m, watches=prep.watches,
                        imu_source=None if sources.imu is None or imu_unqualified else _ImuGuard(sources.imu, mark),
                        scan_feed=scan_feed, events=events, operating=operating,
                        scan_events=scan_events if operating else None, imu_unqualified=imu_unqualified,
                        d5_region=hooks.bypass_region, recognition=getattr(sources, "recognition", None))
        made_feed = getattr(sources, "recognition_feed", None)
        if made_feed is not None:
            made_feed.events = events  # the feed's warnings, a run row whenever they change (Codex feed round 3 P2-6)
            loop.parent_read_gate = getattr(made_feed, "parent_gate", None)  # the pool's fallback vs the ARM
        loop.scan_refusal = lambda: getattr(scans, "last_refusal", None)
        # PR-c2 C-hw (Cx4-P2-2): one scan recorded at each lifted / settled confirmation, with the files in effect
        from forklift_core.live.standstill_scan import StandstillScans

        loop.standstill = StandstillScans({"layer_sha256": prep.hashes.get("layer"),
                                           "lidar_sha256": prep.hashes.get("lidar")})
        wire_timed_lift(loop, prep, sources)
        if getattr(prep.paths, "wheel_start", "on") == "on":
            from forklift_core.live.wheel_start import WheelStart

            loop.wheel_start = WheelStart(wheel_radius_m=params.radius_m, counts_per_rev=params.counts_per_rev)
        loop.wheel_off_goes_on = operating and getattr(prep.paths, "wheel_off", "told") == "told"
        loop.raised_lift = prep.lift  # 17-a: the frozen plan (tips geometry, warnings), HIL and operating alike
        core.insert_side_margin_m = pallet_side_margin(cfg)  # the followed insert's limit (None: warned, none)
        loop.gyro_source = sources.imu  # the record's raw gyro, from an unqualified IMU too
        if loop.imu_source is not None and getattr(sources.imu, "keep_gyro", None) is not None:
            # docs/plans/2026-12-29-gyro-held-heading.md: the up axis comes from the tilt watch's own samples
            from forklift_core.localization.held_heading import HeldHeading

            loop.held_heading = HeldHeading(odo, sample_delay_s=sources.imu.bound_ns / 2e9,
                                            off_file=getattr(sources, "wheels_heading_file", None))
        if prep.paths.insert_depth_check == "observe":
            loop.insert_depth = insert_depth_observer(prep, layer, prep.paths.insert_depth_dir)
        if operating:
            loop.slow_steps_file = getattr(sources, "slow_steps_file", None)
            loop.self_checks = True  # docs/plans/2026-12-25-fewer-presses.md: asked only what its sensors do not tell
            # U3b-1 (plan 2.2, 2.4): the approved placement and the run-time margins (the run sets its deadline)
            loop.check_pallet_pose = None if cfg.check_pallet_pose is None else tuple(cfg.check_pallet_pose)
            loop.mission_time_budget_s = run_time_budget_s(prep)
            loop.mission_budget_of = lambda pallet, drop: run_time_budget_s(
                prep, pallet, drop, lift_plan=loop.core._raised_plan())  # noqa: SLF001 -- this pick's (D9)
            loop.insert_time_min_s = run_time_setting(prep.data, "insert_time_min_s", loop.insert_time_min_s)
            # U3c (plan 2.9): an assembled operating run passed every assembly precondition; the confirmation's load
            from forklift_core.live.real_preconditions import ASSEMBLY_CHECKS

            loop.preconditions_passed = ASSEMBLY_CHECKS
            loop.precondition_warnings = [dict(w) for w in prep.precondition_warnings]  # refusal bundle 2 (2.2)
            loop.operator_load = prep.operator_load
        # map placement (docs/plans/2026-12-17-map-placement.md): the last step that can fail, its writer a thread
        loop.placement = make_placement(cfg, bundle_root=prep.paths.bundle_root if operating else None,
                                        map_id=prep.map_id, judge=placement_judge(prep) if operating else None,
                                        fork_spacing_m=getattr(vehicle, "fork_spacing_m", None),
                                        lift_inputs=prep.lift_inputs, lift_off=prep.lift_inputs_error,
                                        on_site=kind_on_site(cfg.pallet_kind, size=(cfg.pallet_depth_m, cfg.pallet_width_m)))
        if operating:
            loop.placement.restore(loop)
        # the newest ticks' records only (HIL pytest-62: every tick's record kept, the generation-2 collections grew
        # 27 -> 45 ms over 500 s); the run's record file holds every tick
        loop.records = collections.deque(loop.records, maxlen=RUN_RECORDS_KEPT)
        box["loop"] = loop
        loop.inside_free = inside_gate  # PR-c1 C5: the loop feeds it the STATEs and the travel segments
        # PR-c2 4b: the operating client's start warns what row 4b cannot free now (the synthetic HIL frees anyway)
        loop.inside_free_start_check = sources.client is Client.REAL
        arbiter.stop_evidence = lambda now: loop.physical_stop(now)
        arbiter.unpowered = loop.disarmed_now
        if real_slam:
            # 6.1, 6: the session's start generation, before the first tick -- nothing is submitted before the
            # operator's confirmation (or a declaration) closes it
            core.require_relocalization(0.0, "session_start")
        for fn in sources.on_assembled:
            fn(loop)
        return RealRun(prep, sources, loop, layer=layer, layer_worker=worker, clock=clock)
    except BaseException:
        getattr(worker, "close", lambda: None)()  # the layer thread never outlives a refused or failed assembly
        raise


def _odom_start(prep) -> tuple:
    """The odometry's first pose: the start on the map for the operating run, zero for a HIL run and a replay (whose
    record's odometry began at zero)."""
    operating = not prep.paths.hil and prep.replay is None
    return tuple(float(v) for v in prep.cfg.start_rear) if operating else (0.0, 0.0, 0.0)


def _odom_bounds(cfg, odom_start=(0.0, 0.0, 0.0)) -> tuple:
    """The S10-A field (map frame) in the odometry frame, which has the start's rear axle at ``odom_start``: the bounds
    themselves where the two frames are one, else the box round the field's corners carried by the start's inverse (a
    replay starts where its record did, 7r-2)."""
    from forklift_core.localization.slam_pose import compose, invert

    x0, x1, y0, y1 = (float(v) for v in cfg.bounds)
    start, odom_start = tuple(float(v) for v in cfg.start_rear), tuple(float(v) for v in odom_start)
    if start == odom_start:
        return x0, x1, y0, y1
    inv = compose(odom_start, invert(start))
    pts = [compose(inv, (x, y, 0.0))[:2] for x in (x0, x1) for y in (y0, y1)]
    xs, ys = [p[0] for p in pts], [p[1] for p in pts]
    return min(xs), max(xs), min(ys), max(ys)


def _frame_seen(box, depth):
    """The depth source's frame handed to the core (``known_pocket_frame``), kept: the check is built from this very
    frame -- the one the core has just judged fresh -- never a second read (round 3 P1)."""
    frame = depth.pocket_frame()
    box["frame"] = frame
    return frame


def _register_check(box, depth, args):
    """Design 10.5 P1-4: the depth source's check built from the frame the core judged (its acquisition in the still
    span, its mission generation, phase and correction), registered in the core before RealHooks installs its region
    as the layer's exemption; a frame not of this moment, or another frame than the judged one, registers nothing."""
    loop = box["loop"]
    core = loop.core
    frame = box.get("frame")
    stamp = args[3] if len(args) > 3 else None
    if frame is None or stamp is None or float(getattr(frame, "stamp_s", float("nan"))) != float(stamp) \
            or getattr(frame, "mission_gen", None) != core.commands.mission_gen \
            or getattr(frame, "phase", None) != core.ms.phase \
            or tuple(getattr(frame, "correction", ()) or ()) != tuple(float(v) for v in core.obstacle["applied"]):
        return None
    check = depth.pocket_check(*args, frame=frame)  # the judged frame itself (the depth contract's keyword)
    if check is not None and getattr(check, "valid", False):
        core.pocket["check"] = check  # registered before the exemption is set (round 2 P1-1)
    return check


RECORD_DEPTH, RECORD_LIST, RECORD_TEXT, RECORD_ROW_BYTES = 4, 64, 1024, 8192


def _record_obj(obj, depth: int = 0, seen=None):
    """Refusal bundle 2 (plan 1.5): a hook's record object as JSON -- numbers, text, bools and None kept, lists and
    dicts kept to depth 4 and 64 items, text to 1024 characters (``truncated`` marks a cut), anything else as its
    ``str``; a cycle raises (the row then names it)."""
    seen = set() if seen is None else seen
    if obj is None or isinstance(obj, (bool, int)):
        return obj
    if isinstance(obj, float):
        return obj if math.isfinite(obj) else str(obj)
    if isinstance(obj, str):
        return obj if len(obj) <= RECORD_TEXT else {"text": obj[:RECORD_TEXT], "truncated": True}
    if isinstance(obj, (list, tuple, dict)):
        if id(obj) in seen:
            raise ValueError("cycle")
        if depth >= RECORD_DEPTH:
            return {"truncated": True}
        seen = seen | {id(obj)}
        items = list(obj.items()) if isinstance(obj, dict) else list(obj)
        cut = len(items) > RECORD_LIST
        items = items[:RECORD_LIST]
        if isinstance(obj, dict):
            out = {str(k): _record_obj(v, depth + 1, seen) for k, v in items}
            if cut:
                out["truncated"] = True
            return out
        out = [_record_obj(v, depth + 1, seen) for v in items]
        return out + [{"truncated": True}] if cut else out
    return _record_obj(str(obj), depth, seen)


def record_row(name, obj) -> dict:
    """The hooks' ``record(name, obj)`` as one run row ``{"t": "record", "name", "obj"}`` (plan 1.5): a row over
    8 KiB keeps only ``{"truncated": true, "bytes": n}``, an object that cannot be made ``obj_error: <type>``."""
    row = {"t": "record", "name": str(name)}
    try:
        row["obj"] = _record_obj(obj)
        n = len(json.dumps(row, allow_nan=False))
        if n > RECORD_ROW_BYTES:
            row["obj"] = {"truncated": True, "bytes": n}
    except Exception as err:  # noqa: BLE001 -- the record never holds the tick
        row.pop("obj", None)
        row["obj_error"] = type(err).__name__
    return row


def _emit(events, event: dict) -> None:
    if events is not None:
        try:
            events(event)
        except Exception:  # noqa: BLE001 -- the record never holds the tick
            pass


# --- the record (design 10.3) ----------------------------------------------------------------------------------------
def exclusive_record_opener(path, mode: str = "w"):
    """The operating run's record file (plan 6.1, Codex U3e-1 P1-3): created anew (``O_EXCL``, an existing file or a
    link refused, ``O_NOFOLLOW``) and only kept when the opened fd is a regular file -- the record writer never writes
    to a device or an alias of one, and never cuts an earlier run's record."""
    import os
    import stat as stat_

    if mode != "w":
        raise ValueError("the record is written only")
    fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL | os.O_NOFOLLOW | os.O_CLOEXEC, 0o644)
    try:
        if not stat_.S_ISREG(os.fstat(fd).st_mode):
            raise OSError(f"{path}: not a regular file")
        return os.fdopen(fd, "w")
    except BaseException:
        os.close(fd)
        raise


class RunRecord:
    """JSONL by a writer thread from a bounded queue: ``put`` never waits (a full queue or a failed writer leaves
    ``incomplete``); ``close(end)`` drains up to the end event and says whether every row was written."""

    def __init__(self, path: Path | None, *, maxsize: int = RECORD_QUEUE, opener=open) -> None:
        """``path`` None keeps nothing (and is never complete); an unopenable file raises before the thread starts."""
        self.path = None if path is None else Path(path)
        self._q: queue.Queue = queue.Queue(maxsize=maxsize)
        self.incomplete: str | None = None
        self.failed: str | None = None
        self.rows = 0
        self.end_written = False  # the end row reached the file (the writer's own word, round 1 P2)
        self.closed = False  # the writer closed the file (round 2 P2-8)
        self._finish = threading.Event()  # close() was called: an empty queue ends the writer
        self._f = None if self.path is None else opener(self.path, "w")
        self._thread = threading.Thread(target=self._run, name="real-run-record", daemon=True)
        self._thread.start()

    def put(self, row: dict) -> None:
        if self.failed is not None:
            self.incomplete = self.incomplete or f"writer_failed:{self.failed}"
            return
        try:
            self._q.put_nowait(row)
        except queue.Full:
            self.incomplete = self.incomplete or "queue_full"

    def _run(self) -> None:
        while True:
            try:
                row = self._q.get(timeout=0.05)
            except queue.Empty:
                if self._finish.is_set():
                    break  # the end row never made it into the queue: stop anyway (round 3 P3)
                continue
            if self.failed is None:
                self._write_row(row)
            if row.get("t") == "end":
                break  # the end row is the last item (no queue slot for a separate marker)
        if self._f is not None:  # the writer owns the file to its close (round 2 P2-8)
            try:
                self._f.close()
            except Exception as err:  # noqa: BLE001
                self.failed = self.failed or f"close:{type(err).__name__}:{err}"
        self.closed = True

    def _write_row(self, row: dict) -> None:
        try:
            if self._f is not None:
                self._f.write(json.dumps(row, default=_json_default) + "\n")
                self._f.flush()
            self.rows += 1
            if row.get("t") == "end":
                self.end_written = True
        except Exception as err:  # noqa: BLE001 -- told by ``failed`` and the exit code
            self.failed = f"{type(err).__name__}:{err}"
            self.incomplete = self.incomplete or f"writer_failed:{self.failed}"

    def close(self, end: dict, timeout_s: float = 5.0) -> bool:
        """The end row (carrying ``record_incomplete`` when it is known), then the writer's end, within one deadline:
        True when every row reached the file and the writer closed it. A writer stuck in a write is not waited for
        past ``timeout_s`` (it owns the file; the record is then incomplete)."""
        deadline = time.monotonic() + timeout_s
        end = dict(end, record_incomplete=self.incomplete)
        try:
            self._q.put(end, timeout=max(0.0, deadline - time.monotonic()))  # read, it ends the writer itself
        except queue.Full:
            self.incomplete = self.incomplete or "queue_full_at_end"
            self._finish.set()  # no end row: the writer stops on an empty queue (round 4 P2-6)
        self._thread.join(max(0.0, deadline - time.monotonic()))
        return (not self._thread.is_alive() and self.closed and self.failed is None and self.incomplete is None
                and self.end_written and self._f is not None)  # no file: nothing kept, never complete


def _json_default(v):
    if isinstance(v, (np.integer,)):
        return int(v)
    if isinstance(v, (np.floating,)):
        return float(v)
    if isinstance(v, (set, frozenset, tuple)):
        return list(v)
    return repr(v)


def tick_row(rec, now_ns: int) -> dict:
    return {"t": "tick", "ns": int(now_ns), "core_t": rec.t, "interval_s": rec.start_interval_s, "branch": rec.branch,
            "reason": rec.reason, "seqs": list(rec.seqs), "phase": rec.phase, "permit": rec.permit,
            "elapsed_s": rec.elapsed_s, "notes": list(rec.notes), "stop_decided_ns": getattr(rec, "stop_decided_ns", None),
            **({} if getattr(rec, "steer", None) is None else {"steer": dict(rec.steer)}),
            **({} if getattr(rec, "parts_ms", None) is None else {"parts_ms": dict(rec.parts_ms)})}


# --- the run (design 10.3) -------------------------------------------------------------------------------------------
RUN_RECORDS_KEPT = 3000  # the loop's in-memory tick records in a run: the newest 60 s (the record file keeps them all)
RECORD_CLOSE_END_WAIT_S = 1.0  # P4b-2b-3b: the end path's wait for a close under way (design §2 item 10)
RECORD_CLOSE_SEND_S = 0.5  # and the console server's chance to send the answers that came


def _transport_ends_run(run, now_ns: int) -> bool:
    """Whether the last finished transport ends the run. Map placement D8: an operating run stays for the next pallet
    once that transport's insert record is closed (a close under way is waited for as at the end); one that did not
    close ends it as before, for the next run's field recovery -- whatever was asked for meanwhile."""
    loop, results = run.loop, run.loop.session.results
    from forklift_core.live.real_loop import mission_done

    if not getattr(loop, "operating", False) or run.prep.paths.one_mission:
        return mission_done(results)
    if len(results) != getattr(run, "_results_seen", 0):
        run._results_seen = len(results)
        if getattr(run, "_settling", None) is None and mission_done(results):
            run._settling = int(now_ns)
    since = getattr(run, "_settling", None)
    if since is None:
        return False
    settled = loop.insert_record_settled()
    if settled:
        run._settling = None
        return False
    return settled is False or now_ns - since >= RECORD_CLOSE_END_WAIT_S * 1e9


# imported inside functions the loop can reach: read before its first tick, so a busy disk never holds a drive command
# (one was seen read while driving, 2026-12-18); tests/unit/live/test_real_loop_modules.py walks the imports
LOOP_MODULES = (
    "concurrent.futures.process", "multiprocessing", "scipy.spatial",
    "forklift_core.control.escape", "forklift_core.control.exit_prefix_exempt", "forklift_core.control.low_clearance",
    "forklift_core.control.restart_confirm", "forklift_core.control.start_release", "forklift_core.control.stop_sweep",
    "forklift_core.live.c_region", "forklift_core.live.insert_depth_real", "forklift_core.live.inside_free_gate", "forklift_core.live.layer_process",
    "forklift_core.live.real_cusp", "forklift_core.live.real_layer", "forklift_core.live.real_recognition", "forklift_core.live.recognition_worker",
    "forklift_core.live.timed_lift", "forklift_core.localization.insert_depth", "forklift_core.localization.near_numba",
    "forklift_core.mission.next_pick", "forklift_core.mission.occupied_dumps",
    "forklift_core.perception.blade_way", "forklift_core.perception.bundled_decision",
    "forklift_core.perception.bundled_pallet", "forklift_core.perception.floor_refit",
    "forklift_core.perception.bundled_recognition", "forklift_core.perception.geometric_proposals",
    "forklift_core.perception.known_obstacles", "forklift_core.perception.near_field_tracking",
    "forklift_core.perception.ransac_gpu", "forklift_core.perception.whole_pallet",
    "forklift_core.planning.b_approach", "forklift_core.planning.path_compare", "forklift_core.planning.placement_check",
    "forklift_core.planning.plan_worker", "forklift_core.planning.short_move",
    "forklift_core.planning.spot_turn", "forklift_core.planning.step_bend",
    "forklift_core.plant.port",
)


def load_loop_modules() -> None:
    import importlib

    for name in LOOP_MODULES:
        try:
            importlib.import_module(name)
        except ImportError:  # an optional package that is not installed: its user says so where it is asked for
            pass


class RealRun:
    """The assembled loop with its wall-clock schedule and its end."""

    def __init__(self, prep: RunPrep, sources: RunSources, loop: RealLoop, *, layer, layer_worker,
                 clock=time.monotonic_ns) -> None:
        self.prep, self.sources, self.loop = prep, sources, loop
        self.layer, self.layer_worker = layer, layer_worker
        self.clock = clock
        self.end_reason: str | None = None
        self.ticks = 0
        # U3e-1: the operating judgement the assembly passed on (empty on an assembled operating run), for the grant
        self.judgement = None if prep.judgement is None else list(prep.judgement)

    def start_session(self, now_ns: int) -> None:
        """The permit's callbacks bound and its session check started (two DISARM exchanges; 10.3 ⑧)."""
        self.loop.start_session(now_ns)

    def stop_reason(self, now_ns: int, deadline_ns: int, stop, model_exit=None, record=None) -> str | None:
        """Why the run ends now, or None (10.3): the stop flag, the deadline, the device loss, the model's exit, a
        fatal source or the record's writer failing."""
        tr, loop = self.sources.transport, self.loop
        note = getattr(loop, "note_end", None)  # #23 C3: the end snapshot where a clean end is found
        if stop is not None and stop.is_set():
            if note is not None:
                note("signal", now_ns)
            return "signal"
        if getattr(tr, "lost", None) is not None:
            return str(tr.lost["reason"] if isinstance(tr.lost, dict) else tr.lost)
        if getattr(tr, "ownership", None) is not None and getattr(tr, "revoked", None) is not None:
            # a claimed link (P4b-1 1-6): a revocation (another boot, a bad build) ends the run through the one
            # release path; without a claim the run goes on refusing motion, as before
            return f"revoked:{tr.revoked}"
        if model_exit is not None:
            code = model_exit()
            if code is not None:
                peer = getattr(tr, "peer_exited", None)
                if peer is not None:
                    peer()
                return f"model_exit:{code}"
        replay = getattr(self.sources, "replay", None)
        why = None if replay is None or loop.fatal_source is not None else replay.step(now_ns)
        if loop.fatal_source is not None:
            return f"source_fatal:{loop.fatal_source}"
        if record is not None and record.failed is not None:
            return f"record_failed:{record.failed}"
        if why is not None:
            return why  # replay_eof: the normal closing (7r plan 2)
        paths = getattr(getattr(self, "prep", None), "paths", None)
        if getattr(paths, "full_transport", False):
            if _transport_ends_run(self, now_ns):
                return "mission_done"  # transport plan PR-a 8: the full transport's own end, through the closing
        if now_ns >= deadline_ns and not self.finishing():
            if note is not None:
                note("deadline", now_ns)
            return "deadline"
        return None

    def finishing(self) -> bool:
        """Whether the run's time waits for the mission under way (lead, 2026-12-17): an operating full transport ends
        between missions, never with the pallet on the forks; a signal still ends it at once."""
        loop = self.loop
        return bool(getattr(loop, "operating", False) and self.prep.paths.full_transport and loop.mission_to_finish())

    def run(self, duration_s: float, *, stop=None, model_exit=None, record=None, sleep=None, before_tick=None) -> str:
        """Ticks at 50 Hz until a stop reason: each sleep to the next boundary of ``first + k * 20 ms`` (missed
        boundaries skipped), ``cycle`` given the clock read just after waking (design 1)."""
        from forklift_core.plant import record_sync as rs_

        sleep = sleep or (lambda s: (stop.wait(s) if stop is not None else time.sleep(s)))
        if getattr(self, "freeze_gc", False):
            # the start-up's objects out of every later collection's traversal, once before the first tick (Codex
            # transport round 42; HIL pytest-62: each slow tick was a generation-2 collection, 24-45 ms); before the
            # run's time base, so the collection spends none of its budget (round 44)
            import gc

            gc.collect()
            gc.freeze()
        first = int(self.clock())
        kept, rss_mb = rs_.KeptFrozen(first) if getattr(self, "freeze_gc", False) else None, None
        deadline = first + int(float(duration_s) * 1e9)
        # U3b-1 (plan 2.2): the one deadline the submit, the insert and every write read, and the stop flag
        self.loop.run_deadline_ns = self.loop.run_ends_ns = deadline
        self.loop.run_stopping = (lambda: stop.is_set()) if stop is not None else None
        nxt = first
        self._permit_seen = getattr(self, "_permit_seen", 0)
        if getattr(self, "imu_delay", None) is None:
            self.imu_delay = ImuDelayPace()
        probe = rs_.PROBE if record is not None else None
        if probe is not None:
            # what stopped the process, in the record (HIL ws1 job 24841: a 44.7 ms transport tick among p99 1.7 ms,
            # the next start 60 ms on): garbage collections past SLOW_GC_MS and loop gaps past LOOP_GAP_MS
            probe.install_gc()
            probe.drain()  # nothing from before this run
            probe.loop_start(first)
        while True:
            now = int(self.clock())
            if probe is not None:
                probe.loop_tick(now)
            late = self.finishing()
            self.loop.run_deadline_ns = None if late else deadline  # what the submit, the insert and every write read
            why = self.stop_reason(now, deadline, stop, model_exit, record)
            if why is not None:
                self.end_reason = why
                self.end_due_ns = int(nxt)  # C14: the next boundary when the run ended (skips after the last tick)
                return why
            if before_tick is not None:
                before_tick(now)  # the tests' injections (tools/real_autonomy.py)
            rec = self.loop.cycle(now)
            self.ticks += 1
            replay = getattr(self.sources, "replay", None)
            if replay is not None:
                replay.after_tick(now)  # 7r: the IMU the loop did not read in this tick, drained after it
            if record is not None:
                row = tick_row(rec, now)
                loop = self.loop
                rear = getattr(loop, "_rear_now", None)
                row.update(odom=[round(float(v), 5) for v in loop.odom_pose],
                           rear=None if rear is None else [round(float(v), 5) for v in rear],
                           # the layer watchdog's stored first overdue evaluation (core s; the scan judge's 1 s start)
                           overdue_since=getattr(self.layer, "_overdue_since", None),
                           due_ns=int(nxt))  # C14: the 50 Hz boundary this tick ran for (skips are told by it)
                if rss_mb is not None:
                    row["rss_mb"] = rss_mb
                record.put(row)
                self.permit_events(record)
                self.imu_delay.tick(getattr(self.sources, "imu", None), record, now)
                if probe is not None and probe.pending():
                    for p_ in probe.drain():
                        record.put(p_)
            if kept is not None:
                rss_mb = kept.tick(now)
            nxt += TICK_NS
            after = int(self.clock())
            if after >= nxt:
                nxt += ((after - nxt) // TICK_NS + 1) * TICK_NS  # missed boundaries skipped
            until = nxt if late or self.finishing() else min(nxt, deadline)
            wait_s = (until - int(self.clock())) / 1e9  # the last sleep ends at the deadline (round 1 P3)
            if wait_s > 0:
                sleep(wait_s)

    def permit_events(self, record) -> None:
        """The permit's new events (a DISARM's reason, the S10 stop's confirmation with its seq) into the record."""
        events = getattr(self.loop.permit, "events", None)
        if events is None or record is None:
            return
        seen = getattr(self, "_permit_seen", 0)
        for ev in list(events)[seen:]:
            record.put({"t": "permit", "ns": int(ev.t_ns), "event": ev.event, "reason": ev.reason,
                        "detail": dict(ev.detail or {})})
        self._permit_seen = len(events)

    def close(self, *, record=None, sleep=None, confirm_s: float = CLOSING_CONFIRM_S) -> str:
        """The closing (10.3): DISARM only, ticks on until a closing DISARM is confirmed or ``confirm_s`` passed --
        ``confirmed`` or ``disarm_unconfirmed`` (``link_lost`` when the device is gone). The pauses left since the
        run's last drain (its last sleep's) go into the record once the closing is handled, on every way out of it
        (Codex transport round 42 P2)."""
        try:
            return self._close(record=record, sleep=sleep, confirm_s=confirm_s)
        finally:
            if record is not None:
                from forklift_core.plant import record_sync as rs_

                if rs_.PROBE.pending():
                    for p_ in rs_.PROBE.drain():
                        record.put(p_)

    def _close(self, *, record, sleep, confirm_s: float) -> str:
        loop, tr = self.loop, self.sources.transport
        try:  # bundle 5a: an open sparse episode is ended on every way out, the device's loss included
            loop.scan_sparse_warnings(loop._t(int(self.clock())), closing=True)  # noqa: SLF001
        except Exception:  # noqa: BLE001 -- a warning row never holds the closing
            pass
        if getattr(tr, "lost", None) is not None:
            return "link_lost"
        sleep = sleep or time.sleep
        now = int(self.clock())
        loop.begin_closing(now, self.end_reason or "run_end")
        end = now + int(confirm_s * 1e9)
        nxt = now
        while loop.closing_confirmed_ns is None:
            now = int(self.clock())
            if now >= end or getattr(tr, "lost", None) is not None:
                break
            rec = loop.cycle(now)
            if record is not None:
                record.put(tick_row(rec, now))
                self.permit_events(record)
            nxt += TICK_NS
            wait_s = (min(nxt, end) - int(self.clock())) / 1e9
            if wait_s > 0:
                sleep(wait_s)
        # confirmed only within the second from the closing's start (a tick begun before the end that confirms after
        # it is late; round 1 P2)
        started = loop.closing_started_ns if loop.closing_started_ns is not None else now
        if loop.closing_confirmed_ns is not None and loop.closing_confirmed_ns <= started + int(confirm_s * 1e9):
            return "confirmed"
        return "link_lost" if getattr(tr, "lost", None) is not None else "disarm_unconfirmed"

    def settle_record_closes(self, *, wait_s: float = RECORD_CLOSE_END_WAIT_S, send_s: float = RECORD_CLOSE_SEND_S,
                             sent=None, sleep=None, step_s: float = 0.005) -> dict | None:
        """P4b-2b-3b (design §2 item 10): after the closing, a record close still under way waited for at most
        ``wait_s``, the board's STATEs taken meanwhile (``poll_recovery``). The deadline is checked before each read:
        an answer first read past it counts as unresolved. The answers that came are settled (the waiting requests
        answered and put out) and given at most ``send_s`` until ``sent(timeout_s)`` -- called with the time left
        of ``send_s`` (the runner passes the server's own check; else the Channels queue taken) before the server is stopped; the closes still under way are named
        ``record_close_unresolved`` and left running (one may still land) -- the wait does not hold the release. An
        exception ends the wait with ``error`` beside what was settled. None when no close was under way; else the
        end row's ``record_close``."""
        loop = self.loop
        if not loop.closes_under_way():
            return None
        sleep = sleep or time.sleep
        first = len(loop.close_results)
        end = int(self.clock()) + int(wait_s * 1e9)
        out = {}
        try:
            while True:
                if end - int(self.clock()) <= 0:
                    break
                loop.poll_recovery(int(self.clock()), in_time=lambda: int(self.clock()) < end)
                left = end - int(self.clock())
                if not loop.closes_under_way() or left <= 0:
                    break
                sleep(min(step_s, left / 1e9))
        except Exception as err:  # noqa: BLE001 -- the release goes on; what was settled is kept
            out["error"] = f"{type(err).__name__}:{err}"
        settled = [dict(r) for r in loop.close_results[first:]]
        if settled:
            out["settled"] = settled
            if "error" not in out:
                ch = loop.link.ch
                check = sent if sent is not None else (lambda timeout_s: not ch.has_out())
                send_end = int(self.clock()) + int(send_s * 1e9)
                try:
                    while True:
                        left = send_end - int(self.clock())
                        if left <= 0 or check(left / 1e9):  # the check gets only the time left (3b round 3 P2)
                            break
                        left = send_end - int(self.clock())
                        if left <= 0:
                            break
                        sleep(min(step_s, left / 1e9))
                except Exception as err:  # noqa: BLE001
                    out["error"] = f"send:{type(err).__name__}:{err}"
        unresolved = loop.closes_under_way()
        if unresolved:
            out["record_close_unresolved"] = unresolved
        return out

    def close_workers(self, timeout_s: float = 2.0) -> list:
        """The layer worker and the plan worker closed (the plan worker last); what did not end in time. B3's
        insert-depth worker first: after the closing and the device's release, its last rows into the record."""
        late = []
        close_id = getattr(self.loop, "insert_depth_close", None)  # a loop without B3 (stand-ins) has none
        try:
            if close_id is not None:
                close_id()
        except Exception as err:  # noqa: BLE001
            late.append(f"insert_depth:{err}")
        placement = getattr(self.loop, "placement", None)
        if placement is not None and not placement.close():
            late.append("site_placements")
        for fn in self.sources.closers:
            try:
                fn()
            except Exception as err:  # noqa: BLE001
                late.append(f"source_closer:{err}")
        try:
            self.layer_worker.close()
            th = getattr(self.layer_worker, "_thread", None)
            if th is not None:
                th.join(timeout_s)
                if th.is_alive():
                    late.append("layer_worker")
        except Exception as err:  # noqa: BLE001
            late.append(f"layer_worker:{err}")
        jobs = self.prep.jobs
        if jobs is not None:
            try:
                jobs.close()
            except Exception as err:  # noqa: BLE001
                late.append(f"plan_worker:{err}")
        writer = getattr(getattr(self, "loop", None), "recovery_writer", None)  # P4b-2 (Codex round 1 P3-2)
        if writer is not None:
            try:
                writer.close(timeout_s)
                th = getattr(writer, "_thread", None)
                if th is not None and th.is_alive():
                    late.append("recovery_writer")
            except Exception as err:  # noqa: BLE001
                late.append(f"recovery_writer:{err}")
        return late


def scan_lidar(prep):
    """The ``LidarConfig`` the run's scan source promotes by: the operating run's ``prep.lidar``, a replay's own
    (``prep.replay.lidar_cfg``, Codex 5b impl r1 P2-4), else None (HIL)."""
    lidar = getattr(prep, "lidar", None)
    if lidar is None and getattr(prep, "replay", None) is not None:
        lidar = getattr(prep.replay, "lidar_cfg", None)
    return lidar


def no_return_static(lidar) -> dict | None:
    """Bundle 5b: the run's no-return policy as the status shows it -- the clear length, whether the mount is measured,
    the guard's sectors and how many whole-degree directions the mount ring turns off; None without a policy."""
    pol = None if lidar is None else getattr(lidar, "no_return", None)
    if pol is None:
        return None
    deg = np.radians(np.arange(-180.0, 180.0, 1.0)) - float(pol.mount_xy_yaw[2])  # vehicle bearings, sensor frame
    return {"clear_m": float(pol.clear_m), "mount_measured": bool(pol.mount_measured),
            "sector_deg": float(pol.sector_deg), "sector_base_deg": float(pol.sector_base_deg),
            "ring_off_deg": int(np.count_nonzero(~pol.ring_ok(deg)))}


def no_return_warnings(prep) -> list:
    """Bundle 5b plan 4: the start's warnings -- ``lidar_mount_unmeasured`` (the ring was judged on the nominal mount)
    and ``no_return_ring_off`` (directions whose ring leaves the body: no clearing there)."""
    view = no_return_static(scan_lidar(prep))
    if view is None:
        return []
    out = []
    if not view["mount_measured"]:
        out.append({"what": "lidar_mount_unmeasured", "source": "lidar.yaml mount.measured false"})
    if view["ring_off_deg"]:
        out.append({"what": "no_return_ring_off", "directions_deg": view["ring_off_deg"]})
    return out


def precondition_warning_lines(prep) -> list:
    """Refusal bundle 2 (plan 2.2): the nominal-value warnings as screen lines ``precondition_warning:<C>:<file>:<key>``
    -- read from this run's files before the board is opened (no stderr write while the device is held, Codex impl r1
    P2-3; ``operating_warnings`` reads no board fact), the assembly's ``precondition_warnings`` row keeping the
    applied values. An unreadable file gives none here (the assembly's judgement refuses it)."""
    from forklift_core.live import real_preconditions as rp

    p = getattr(prep, "paths", None)
    if p is None or getattr(p, "preconditions", None) is None:
        return []
    try:
        facts = rp.gather(record_path=p.preconditions, lidar_path=p.lidar_config, imu_path=p.imu_config,
                          settings_path=p.settings, s10a_path=p.s10a, layer_path=p.layer, budget_path=p.budget,
                          vehicle_path=p.vehicle, watch_path=p.watch, board=None)
        warns = rp.operating_warnings(facts)
    except Exception:  # noqa: BLE001 -- the assembly judges the same files and refuses what cannot be read
        return []
    # the record items' warnings are the assembly's (their binds read the board: Codex item-1 r1 P3-1)
    return [f"precondition_warning:{w['precondition']}:{w['file']}:{w['key']}" for w in warns if w["file"] != "record"]


def run_warning_lines(prep) -> list:
    """The start's screen lines: the site's (``site_warning_lines``), then the no-return policy's
    (``no_return_warning:<what>``); the head row keeps the figures."""
    return site_warning_lines(prep) + [f"no_return_warning:{w['what']}" for w in no_return_warnings(prep)]


def _site_warnings(prep) -> list:
    """The site bundle's warnings (lead 2026-12-05: a survey map short of a quality check is used with a warning; the
    map session's ``SiteBundle.warnings``, each ``{"what", "source", figures...}``); none without a site or the field."""
    return [dict(w) for w in (getattr(getattr(prep, "site", None), "warnings", None) or ())]


def site_warning_lines(prep) -> list:
    """One screen line per site warning: ``site_warning:<what>[:<which>]`` (the record keeps the figures)."""
    return [":".join(["site_warning", str(w.get("what"))] + ([str(w["which"])] if w.get("which") else []))
            for w in _site_warnings(prep)]


def header_row(prep: RunPrep, *, synthetic: bool, uninspected=(), model_args=(), extra=None) -> dict:
    from forklift_core.sensors.lidar_cfg import policy_head

    return {"t": "head", "synthetic": bool(synthetic), "uninspected": list(uninspected), "start_ns": prep.start_ns,
            "site_warnings": _site_warnings(prep),
            "hashes": dict(prep.hashes), "map_id": prep.map_id, "model_args": [str(a) for a in model_args],
            "session_epoch": prep.epoch, "check_plan": prep.check_plan, "kernels": dict(prep.kernels),
            # bundle 5b: the no-return policy this run's scan source cleared by (None: none -- HIL or clearing off)
            "no_return": None if scan_lidar(prep) is None else policy_head(scan_lidar(prep)),
            "no_return_warnings": no_return_warnings(prep),
            "state_rule": "host_receipt",
            "insert_depth_check": getattr(getattr(prep, "paths", None), "insert_depth_check", "off"),
            "insert_follow_slam": getattr(getattr(prep, "paths", None), "insert_follow_slam", "on"),
            "swing_creep": getattr(getattr(prep, "paths", None), "swing_creep", "on"),
            "cusp_presteer": getattr(getattr(prep, "paths", None), "cusp_presteer", "off"),
            "leg_ends": getattr(getattr(prep, "paths", None), "leg_ends", "on"),
            "short_ways": getattr(getattr(prep, "paths", None), "short_ways", "on"),
            **({"narrow_aisle": "on"} if getattr(getattr(prep, "paths", None), "narrow_aisle", "off") == "on" else {}),
            "wheel_start": getattr(getattr(prep, "paths", None), "wheel_start", "on"),
            "wheel_off": getattr(getattr(prep, "paths", None), "wheel_off", "told"),
            "c_relook": getattr(getattr(prep, "paths", None), "c_relook", "off"),
            "slam_own_match": getattr(getattr(prep, "paths", None), "slam_own_match", "on"),
            **({} if linked_play(getattr(prep, "kin", None)) is None else {"steer_link": prep.kin.play.link.spec()}),
            "state_max_age_s": RUN_HOST_CFG.state_max_age_s,
            "scope": "S10-A commands, STATEs, odometry and stop transitions (no position accuracy, pocket contact, "
                     "load, real sensor delay or USB timing)", **(extra or {})}


__all__ = ["EXIT_NOT_DONE", "EXIT_OK", "exit_verdict", "EXIT_RECORD", "EXIT_REFUSED", "RUN_HOST_CFG", "RealRun", "RunCancelled", "RunPaths", "RunPrep",
           "RunRecord", "RunSources", "SourceFatal", "assemble_run", "assembly_refusal", "chassis_reference",
           "check_plan", "core_options", "header_row", "lidar_mount", "make_hil_sources", "make_run_sources",
           "map_occupancy", "measurement_view", "mission_geometry",
           "motion_allowed", "pallet_box", "planning_settings", "prepare_run", "read_hil_scene", "read_map",
           "precondition_warning_lines", "read_settings", "read_vehicle", "run_welcome", "run_warning_lines", "scene_occupancy",
           "site_warning_lines", "tick_row", "no_return_static", "no_return_warnings", "scan_lidar"]
