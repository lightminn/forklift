"""TEST ONLY: a synthetic survey record (``teleop_bridge_record/1`` + ``survey``) for the survey build's tests (real
survey plan 3, PR-C2a) -- the rows the teleop bridge's survey recorder writes: STATEs made by ``state_row`` with the
wheel counts of a scripted straight drive (``conn``, ``delay_bound_s``, ``after_end``), the buttons, and the survey
socket's raw adapter frames (the adapter's own ``SdkStream`` v2 frames, 16 beams at 2 m). Never a measurement: its header
says ``synthetic``.

``drive(...)`` gives the scripted motion: ``(seconds, speed m/s)`` legs from the start pose (rear axle at x = 0); the
buttons are placed in seconds from the first STATE. ``write_survey(path, ...)`` writes the record and returns what
the tests check against."""

from __future__ import annotations

import base64
import hashlib
import json
import math
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "tests" / "fixtures" / "replay"))
import make_record as mr  # noqa: E402

MS = 1_000_000
STATE_MS = 20  # the bridge's STATE period
T0 = 50_000 * MS  # the first STATE's receipt (host monotonic)
VEHICLE = REPO / "config/real/vehicle.yaml"

# start still 3 s (the button at 0.5 s), out 1.5 m, mark 1, out 1.5 m, mark 2, back 1.0 m, mark 3, back 2.0 m, end
LEGS = [(3.0, 0.0), (5.0, 0.3), (3.0, 0.0), (5.0, 0.3), (3.0, 0.0), (4.0, -0.25), (3.0, 0.0), (8.0, -0.25),
        (5.0, 0.0)]
BUTTONS = {"survey_start": 0.5, "mark_1": 9.5, "mark_2": 17.5, "mark_3": 24.5, "survey_end": 37.0}


def vehicle():
    from forklift_core.plant.real_vehicle import load_real_vehicle

    return load_real_vehicle(VEHICLE)


def encoder_params(v=None):
    """TEST ONLY: ``EncoderSpeedParams`` as ``real_run`` builds them (the build ignores the speed bounds)."""
    from forklift_core.live.real_teleop import EncoderSpeedParams

    v = v or vehicle()
    return EncoderSpeedParams(radius_m=v.wheel_radius_m, counts_per_rev=v.counts_per_wheel_rev, track_m=v.track_m,
                              kappa_max=1.0, axle_accel_mps2=0.5, max_age_s=0.1, dt_min_s=0.02, dt_max_s=0.2)


def x_at(legs, t_s: float) -> float:
    """The rear axle's x (m) at ``t_s`` along ``legs``."""
    x, t = 0.0, 0.0
    for dur, v in legs:
        if t_s <= t + dur:
            return x + v * (t_s - t)
        x += v * dur
        t += dur
    return x


def _state(host_ns: int, k: int, counts: int, *, boot: int = 7, faults=0):
    from forklift_core.mcu_link.messages import (
        FaultFlag,
        McuState,
        Mode,
        RejectReason,
        StateFlag,
    )
    from forklift_core.plant.bringup import Sample
    from forklift_core.plant.record_rows import state_row

    st = McuState(mcu_time_us=k * STATE_MS * 1000, boot_id=boot, arm_gen=0, last_rx_seq=k & 0xFFFF,
                  mode=Mode.DISARMED, reject_reason=RejectReason.NONE, fault_flags=FaultFlag(faults),
                  wheel_count_left=counts, wheel_count_right=counts, wheel_rate_left_rad_s=0.0,
                  wheel_rate_right_rad_s=0.0, steering_rad=0.0, lift_m=0.0, current_ma=(0, 0, 0, 0),
                  duty_e4=(0, 0, 0, 0), driver_status=(0, 0, 0, 0), rx_errors=0, cycle_overruns=0, flags=StateFlag(0))
    return state_row(Sample(int(host_ns), st))


# TEST ONLY: a room for scans that a scan matcher can follow -- walls (x from -2 to 9 m, y from -3 to 3 m) and three
# pillars (x, y, radius) off the drive's line
# the pillars are synth_room_layout.yaml's fixed objects P1-P3 (size_m = 2 r): keep the two in step
ROOM = {"x": (-2.0, 9.0), "y": (-3.0, 3.0), "pillars": ((2.5, 1.6, 0.15), (5.0, -1.8, 0.2), (0.5, -2.2, 0.1))}
# the room survey's range noise (Gaussian, m): slam_toolbox (Karto) puts a hit in the cell round((x - min) / res) of a
# grid round((max - min) / res) cells wide, so the hits nearest the far extreme fall outside it; noise-free far walls
# lie wholly there and vanish from the map (L4 read 0.615 of the start scans on walls, ws1 jobs 24085 / 24089), while
# noisy ones keep the hits below that last bucket
ROOM_RANGE_NOISE_M = 0.02


def room_ranges(origin, n: int, room=ROOM, range_max: float = 12.0) -> np.ndarray:
    """The ranges from ``origin`` (x, y, yaw of the laser) over ``n`` beams from -pi, counter-clockwise, to the room's
    walls and pillars."""
    x0, y0, yaw = origin
    a = yaw - np.pi + np.arange(n) * (2 * np.pi / n)
    c, s = np.cos(a), np.sin(a)
    best = np.full(n, np.inf)
    with np.errstate(divide="ignore", invalid="ignore"):
        for wall, (p, d) in (("x", (x0, c)), ("y", (y0, s))):
            for edge in room[wall]:
                t = (edge - p) / d
                best = np.where((t > 0) & (t < best), t, best)
    for px, py, r in room["pillars"]:
        dx, dy = px - x0, py - y0
        b = dx * c + dy * s
        disc = b * b - (dx * dx + dy * dy - r * r)
        t = b - np.sqrt(np.where(disc >= 0, disc, np.nan))
        best = np.where((disc >= 0) & (t > 0) & (t < best), t, best)
    return np.where(best <= range_max, best, np.inf)


def _frames(firsts, *, span_s: float = 0.098, arrive_s: float = 0.010, ranges_of=None, n: int = 16):
    """The adapter's v2 frames for scans whose first beams are ``firsts`` (host monotonic ns): ``(receipt, b64)``.
    ``ranges_of(first)``: the scan's ``n`` ranges (16 at 2 m otherwise)."""
    ra = mr._adapter()
    stream = ra.SdkStream(mr.RUN, {k: v for k, v in mr.FACTS.items() if k in ("image_id", "usb", "host")})
    sid = "fedcba9876543210"
    stream.on_info(json.dumps({"format": "sdk_mono_v2", "run": mr.RUN, "start": sid,
                               **{k: mr.FACTS[k] for k in ("ans_type", "sample_period_us", "baudrate")}}))
    out = []
    for j, first in enumerate(firsts):
        last = first + int(span_s * 1e9)
        recv = last + int(arrive_s * 1e9)
        ranges = list(np.full(n, 2.0)) if ranges_of is None else [float(v) for v in ranges_of(first)]
        msg = SimpleNamespace(ranges=ranges, intensities=[], angle_min=-np.pi,
                              angle_increment=2 * np.pi / n, time_increment=float(np.float32(span_s / (n - 1))),
                              scan_time=float(np.float32(span_s)), range_min=0.1, range_max=12.0,
                              header=SimpleNamespace(stamp=SimpleNamespace(sec=first // 10**9, nanosec=first % 10**9),
                                                     frame_id=f"laser@sdk_mono_v2#{mr.RUN}.{sid}"))
        o, why = stream.on_scan(first, msg.scan_time, recv, mr.OFF, frame_id=msg.header.frame_id)
        assert why is None, why
        frame = ra.make_frame(msg, scan_id=j + 1, recv_mono_ns=recv, sys_minus_mono_ns=mr.OFF, gen=o["gen"],
                              stamp_kind=o["stamp_kind"], sdk=o["sdk"])
        out.append((recv + MS, base64.b64encode(frame).decode("ascii")))
    return out


def write_survey(path, *, legs=LEGS, buttons=None, t0_ns: int = T0, supplement: bool = False, scan_hz: float = 10.0,
                 delay_bound_s: float = 0.004, after_end: bool = True, state_edit=None, header=None,
                 scan_lead_s: float = -0.02, room=None, beams: int = 16, mount=(0.1, 0.0, 0.0),
                 footer=None, ok_marker: bool = False, mark_ids=("M1", "M2", "M3"), range_noise_m: float = 0.0,
                 people=()) -> dict:
    """``buttons``: over ``BUTTONS`` (seconds from the first STATE; ``None`` removes one); a supplement has no marks.
    ``state_edit(k, t_s, row)``: TEST ONLY, change a STATE row (an encoder cut, another boot). ``after_end``: the
    STATEs after the end button run until one is measured after it (``host - delay > button``). ``scan_lead_s``: the
    scans start this long before the start button (the bridge's receiver records from its own start). ``room``: the
    scans are ``beams`` ranges into it (``ROOM``) from the laser at ``mount`` (rear-axle frame, ``lidar_test.yaml``'s)
    on the drive's rear axle at the first beam -- the drive along x from the room's origin; 16 at 2 m otherwise.
    ``footer``: over the clean footer; ``ok_marker``: the record's ``.ok`` (its sha256), as a clean close writes it.
    ``mark_ids``: the site record's mark each press names, by press order (``None``: a press naming none).
    ``range_noise_m``: Gaussian noise on the room's ranges, seeded by each scan's first beam -- the same ranges each
    run (the file still differs: the adapter's generation does). ``people``: ``(x, y, radius, from_s, to_s)``
    cylinders in the room only while ``from_s <= t < to_s`` (seconds from the first STATE) -- a person who stood and
    left, or stood throughout (C3c-2's erase runs)."""
    v = vehicle()
    b = {**BUTTONS, **(buttons or {})}
    if supplement:
        b = {k: s for k, s in b.items() if not k.startswith("mark_")}
    b = {k: s for k, s in b.items() if s is not None}
    total = sum(d for d, _ in legs)
    per_m = v.counts_per_wheel_rev[0] / (2 * math.pi * v.wheel_radius_m[0])
    timed = []
    end_ns = t0_ns + int(b["survey_end"] * 1e9) if "survey_end" in b else None
    k = 0
    while True:
        t = k * STATE_MS / 1000
        if t > total:
            break
        host = t0_ns + k * STATE_MS * MS
        row = _state(host, k, int(round(x_at(legs, t) * per_m)))
        row["read_ns"] = host
        row["conn"] = 1
        row["delay_bound_s"] = delay_bound_s
        if end_ns is not None and host > end_ns:
            if not after_end:
                break
            row["after_end"] = True
        if state_edit is not None:
            row = state_edit(k, t, row)
        timed.append((host, 0, row))
        if row.get("after_end") and host - delay_bound_s * 1e9 > end_ns:
            break
        k += 1
    for key, s in b.items():
        ns = t0_ns + int(s * 1e9)
        if key.startswith("mark_"):
            k = int(key[5:])
            mark = mark_ids[k - 1] if k <= len(mark_ids) else None
            timed.append((ns, 1, {"t": "survey_mark", "index": k, **({} if mark is None else {"id": mark}),
                                  "host_ns": ns}))
        else:
            timed.append((ns, 1, {"t": key, "host_ns": ns}))
    lo = t0_ns + int((b.get("survey_start", 0.0) - scan_lead_s) * 1e9)
    hi = end_ns if end_ns is not None else t0_ns + int(total * 1e9)
    firsts = list(range(lo, hi - 150 * MS, int(1e9 / scan_hz)))
    ranges_of = None
    if room is not None:
        def ranges_of(first):
            t = (first - t0_ns) / 1e9
            x = x_at(legs, t)
            here = tuple((px, py, pr) for px, py, pr, a, b in people if a <= t < b)
            scene = {**room, "pillars": tuple(room["pillars"]) + here} if here else room
            r = room_ranges((x + mount[0], mount[1], mount[2]), beams, scene)
            if range_noise_m:
                r = r + np.random.default_rng(first).normal(0.0, range_noise_m, len(r))
            return r
    for recv, frame in _frames(firsts, ranges_of=ranges_of, n=beams):
        timed.append((recv, 2, {"t": "survey_scan", "host_recv_ns": recv, "frame": frame}))
    timed.sort(key=lambda r: (r[0], r[1]))
    survey = {"name": "hall-a", "drive": 1, "site_record_sha256": "0" * 64}
    if supplement:
        survey["supplement"] = 1
    head = {"t": "header", "schema": "teleop_bridge_record/1", "synthetic": {"test": "make_survey"},
            "host_boot_id": "boot-1", "survey": survey, **(header or {})}
    rows = [head] + [r for _, _, r in timed]
    rows.append({"t": "footer", "ended": True, "end_ns": end_ns, "scans": len(firsts), "marks": 0, "dropped": 0,
                 "write_errors": 0, "scan_rx_error": None, "after_end_states": 1, "measured_after_end": after_end,
                 **(footer or {})})
    Path(path).write_text("".join(json.dumps(r) + "\n" for r in rows))
    if ok_marker:
        import hashlib

        Path(str(path) + ".ok").write_text(hashlib.sha256(Path(path).read_bytes()).hexdigest() + "\n")
    return {"path": Path(path), "buttons": {k: t0_ns + int(s * 1e9) for k, s in b.items()}, "firsts": firsts,
            "x_at": lambda t_s: x_at(legs, t_s), "t0_ns": t0_ns}


# the room survey's drive: still at x = 1, 2 and 3 m (the marks, 1 m apart as the site record asks), back to the start
ROOM_LEGS = [(3.0, 0.0), (5.0, 0.2), (3.0, 0.0), (5.0, 0.2), (3.0, 0.0), (5.0, 0.2), (3.0, 0.0), (12.0, -0.25),
             (5.0, 0.0)]
ROOM_BUTTONS = {"survey_start": 0.5, "mark_1": 9.5, "mark_2": 17.5, "mark_3": 25.5, "survey_end": 42.5}
ROOM_SITE = """kind: site_record/1
site: synth-room
date: "2026-12-03"
start_rear: [0.0, 0.0, 0.0]
marks:
  - {id: M1, xy: [1.0, 0.0], yaw_deg: 0.0}
  - {id: M2, xy: [2.0, 0.0], yaw_deg: 0.0}
  - {id: M3, xy: [3.0, 0.0], yaw_deg: 0.0}
zone: [-1.5, 8.5, -2.5, 2.5]
tape_tolerance_cm: 2.0
"""


# the room widened to y in (-4, 4) (the zone unchanged): space outside the zone for a person apart from the walls
ROOM_WIDE = {**ROOM, "y": (-4.0, 4.0)}


# the supplement drive (plan 2.3-6): from the start mark out past the suspected spot and back to the start mark, no
# marks; recorded SUP_GAP_S after the main drive's last STATE, on the same boot
SUP_LEGS = [(3.0, 0.0), (25.0, 0.2), (2.0, 0.0), (20.0, -0.25), (5.0, 0.0)]
SUP_BUTTONS = {"survey_start": 0.5, "survey_end": 52.5}
SUP_GAP_S = 30.0


def write_room_survey(folder, *, beams: int = 400, room=None, people=(), supplement_people=None) -> Path:
    """TEST ONLY: a survey folder for the real mapping stack (deploy/slurm/real_survey_build.sbatch): the straight
    survey in ``ROOM`` stopping on three marks, its header naming ``config/real/vehicle.yaml``'s settings,
    ``lidar_test.yaml`` (the build is run with ``LIDAR=tests/fixtures/replay/lidar_test.yaml``) and ``ROOM_SITE``,
    copied beside it as the recorder does; the presses name M1-M3. ``room`` (``ROOM`` by default) and ``people``
    (``write_survey``'s) for the erase runs. ``supplement_people`` (``None``: no supplement): the supplement drive
    ``survey_sup1.jsonl`` (``SUP_LEGS``) with these people in the room (its own seconds), with its ``.ok``."""
    sys.path.insert(0, str(REPO / "tools"))
    import real_survey_build as rsb

    s = rsb.load_settings(VEHICLE, mr.LIDAR_YAML)
    mount = s.lidar_cfg.mount
    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=False)
    (folder / "site_record.yaml").write_text(ROOM_SITE)
    site_sha = hashlib.sha256(ROOM_SITE.encode()).hexdigest()
    common = dict(room=ROOM if room is None else room, beams=beams, ok_marker=True, range_noise_m=ROOM_RANGE_NOISE_M,
                  mount=(float(mount[0]), float(mount[1]), float(mount[-1])), scan_lead_s=1.5)
    head = {"lidar": {"sha256": s.lidar_sha256}, "chassis_urdf": {"sha256": s.chassis_sha256},
            "config": {"vehicle": {"calibration_id": s.calibration_id}}}
    survey = {"name": "synth-room", "drive": 1, "site_record_sha256": site_sha}
    main = write_survey(folder / "survey.jsonl", legs=ROOM_LEGS, buttons=ROOM_BUTTONS, people=tuple(people),
                        header={**head, "survey": survey}, **common)
    if supplement_people is not None:
        t0 = main["t0_ns"] + int((sum(d for d, _ in ROOM_LEGS) + SUP_GAP_S) * 1e9)
        write_survey(folder / "survey_sup1.jsonl", legs=SUP_LEGS, buttons=SUP_BUTTONS, t0_ns=t0, supplement=True,
                     people=tuple(supplement_people), header={**head, "survey": {**survey, "supplement": 1}}, **common)
    return folder


__all__ = ["BUTTONS", "LEGS", "ROOM", "ROOM_BUTTONS", "ROOM_WIDE", "ROOM_LEGS", "ROOM_SITE", "SUP_BUTTONS", "SUP_LEGS", "encoder_params", "room_ranges", "vehicle", "write_room_survey", "write_survey",
           "x_at"]

if __name__ == "__main__":
    import argparse

    ap = argparse.ArgumentParser(description="TEST ONLY: the synthetic room survey folder")
    ap.add_argument("folder")
    ap.add_argument("--wide", action="store_true", help="the room widened to y in (-4, 4)")
    ap.add_argument("--beams", type=int, default=400,
                    help="beams per scan (1600: the A2M12 catalogue's 16 K sample/s at 10 Hz, not a measured value)")
    ap.add_argument("--person", action="append", default=[], metavar="X,Y,R,FROM_S,TO_S",
                    help="a cylinder in the room from FROM_S to TO_S (seconds from the first STATE)")
    ap.add_argument("--supplement", action="store_true", help="also the supplement drive (survey_sup1.jsonl)")
    ap.add_argument("--sup-person", action="append", default=[], metavar="X,Y,R,FROM_S,TO_S",
                    help="a cylinder in the supplement drive's room (its own seconds)")
    a = ap.parse_args()
    print(write_room_survey(a.folder, room=ROOM_WIDE if a.wide else ROOM, beams=a.beams,
                            people=[tuple(float(v) for v in p.split(",")) for p in a.person],
                            supplement_people=[tuple(float(v) for v in p.split(",")) for p in a.sup_person]
                            if a.supplement else None))
