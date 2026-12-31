"""Drive to a spot replayed on the MCU model (docs/plans/2026-12-22-drive-to-spot.md, PR-C): the real teleop bridge
(the firmware core as the MCU model over a pty, with the loose steering link of config/real/steer_link.yaml; the
scan permit; the console media and the websocket server; its CLI's own loop) with a goto session on a survey map of
the room; the goto client (tools/goto_drive.py, its own process, the token in its environment) localizes on the map,
snaps the page's click and drives there; the page (goto_page.py, its own process) clicks, presses [이동] and keeps
its goto_watch going.

The world is the model's own plant: its axis log (wheel rates and the wheel's own angle at every 1 ms tick) integrated
on tan(wheel) / wheelbase, the scans cast from that true pose -- never from anything the bridge or the client
computes. What it proves: the handover, the strict permit while the client drives, the standing looks on the frozen
map, the steering through the link's table and the arrival within 0.15 m of the snapped goal by the truth. No run is
tried again: a loop_slow stop or an MCU fault stop is a failure (lead 2026-12-22); the cycles over 40 ms are recorded."""

from __future__ import annotations

import bisect
import hashlib
import io
import json
import math
import os
import signal
import subprocess
import sys
import threading
import time
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
import yaml

REPO = Path(__file__).resolve().parents[2]
CLIENT = REPO / "tools" / "goto_drive.py"
sys.path.insert(0, str(REPO / "tests" / "integration"))
sys.path.insert(0, str(REPO / "tools"))
from test_bringup_tool import (
    mcu_model,  # noqa: E402,F401 -- the module-scoped model build
)
from test_teleop_bridge import (  # noqa: E402,F401,F811 -- the end-to-end harness, its fixture
    bscan_t,
    cli_loop,
    run,
    tb,
)

sys.path.insert(0, str(REPO / "tests" / "unit" / "survey"))
import drive_map_fixture as fx  # noqa: E402

from forklift_core.survey.standing_match import compose  # noqa: E402

TOKEN = "hil-goto-token-0123456789abcdef"  # this test's own; the bridge makes a random one
RES = 0.05
# blocks beside the way and about the room (rear-axle frame of the start): the room alone is a box
BLOCKS = [(2.0, 2.6, 1.6, 2.4), (4.6, 5.0, -3.6, -2.8), (-2.5, -1.9, 2.5, 3.3), (0.8, 1.2, -4.0, -3.3)]
# plain clicks (the heading the easiest one). OPEN: straight ahead of the start. TURNED: a turned approach whose last
# 0.1-0.3 m the strict permit refused on cells beside and behind the body nothing had cleared (ws1 30919: 0.17 m off),
# which the strict permit's survey-map fallback (PR (a)) opens
GOAL_OPEN = (3.0, 0.0)
GOAL_TURNED = (3.6, -1.2)
GOAL_FAR = (5.0, 2.7)  # the longest way in the room
# BLOCKS without the two beside the way to GOAL_FAR, and two by the walls: the room is no longer the same turned round
FAR_BLOCKS = [*BLOCKS[2:], (-5.8, -4.6, -4.8, -3.4), (-1.2, 0.8, 3.9, 4.8)]
# the steering drive's dry friction as the MCU model's --steer-friction takes it (duty: up / down, x while rolling), from
# the 2026-12-21 truck's standing moves (docs/validation/2026-12-22-steer-short/standing_moves.csv: how far short of its
# command the motor stood, x kp 5): the median and the worst each way. Rolling, most of that day's steady stretches
# stood within 0.7-1.2 deg of the command (a quarter of the friction), the worst 2.4-2.8 deg after 8-17 s (half:
# STIFFEST_ROLLING). The motor starts where a 0 command left it, coming from the right.
STIFF, STIFFEST, STIFFEST_ROLLING = "0.36:0.22:0.25", "0.47:0.42:0.25", "0.47:0.42:0.5"
STEER_START_RAD = math.radians(-5.3)
# the real truck's LiDAR, its place by config/real/lidar.yaml. It looks all round (yaw_deg 180 there is how it is
# mounted, no limit of its view). "measured": the directions it returned little from in the 2026-12-21 practice survey
# (2462 scans, truck frame, 5 deg bins: straight behind 0-13 % of the beams in most, front left 22-65 %; the lead's
# limits joined with the bins' own) give nothing at all, so the cells there stay unknown. They are places with
# no return, not the truck hiding them: they move as the truck does; only -165..-160 deg stayed empty at every place
MOUNT = (*yaml.safe_load((REPO / "config" / "real" / "lidar.yaml").read_text())["mount"]["xyz"], 0.0)
UNSEEN_DEG = {"round": (), "measured": ((155.0, 180.0), (-180.0, -150.0), (30.0, 65.0))}
ZONE = [-4.0, 6.0, -4.0, 4.0]  # x0, x1, y0, y1


def boxes():
    return bscan_t.WALLS + BLOCKS


def write_bundle(folder: Path) -> str:
    """A slam_map_bundle/1 folder of the room as a built map has it: the walls' and blocks' faces occupied, the inside
    free, behind the faces and outside unknown."""
    from forklift_core.localization import slam_map

    (_, _, top, _), (_, _, _, low), (right, *_), (_, left, *_) = bscan_t.WALLS
    x0, y0, x1, y1 = left - 0.6, low - 0.6, right + 0.6, top + 0.6
    w, h = int(round((x1 - x0) / RES)), int(round((y1 - y0) / RES))
    data = np.full((h, w), -1, np.int8)
    cx = x0 + (np.arange(w) + 0.5) * RES
    cy = y0 + (np.arange(h) + 0.5) * RES
    X, Y = np.meshgrid(cx, cy)
    data[(X > left) & (X < right) & (Y > low) & (Y < top)] = 0
    solid = np.zeros_like(data, dtype=bool)
    for bx0, bx1, by0, by1 in boxes():
        solid |= (X >= bx0) & (X <= bx1) & (Y >= by0) & (Y <= by1)
    data[solid] = -1
    free = data == 0
    face = np.zeros_like(free)  # a solid cell beside a free one: the surface a scan sees, as a built map has it
    face[1:, :] |= free[:-1, :]
    face[:-1, :] |= free[1:, :]
    face[:, 1:] |= free[:, :-1]
    face[:, :-1] |= free[:, 1:]
    data[solid & face] = 100
    folder.mkdir(parents=True)
    buf = io.BytesIO()
    np.savez(buf, data=data, origin=np.asarray((x0, y0, 0.0)), resolution_m=np.float64(RES))
    (folder / "grid.npz").write_bytes(buf.getvalue())
    (folder / "map.posegraph").write_bytes(b"graph")
    (folder / "map.data").write_bytes(b"data")
    hashes = {n: hashlib.sha256((folder / n).read_bytes()).hexdigest() for n in slam_map.BUNDLE_FILES}
    map_id = slam_map.map_id_of(hashes)
    (folder / "manifest.json").write_text(json.dumps({"format": slam_map.FORMAT, "files": hashes, "map_id": map_id}))
    return map_id


class Truth:
    """The model's axis log (a plain file it appends to) integrated on the MCU clock, the wheel's own angle."""

    def __init__(self, path: Path, wheelbase_m: float, wheel_err: tuple = (1.0, 0.0)) -> None:
        """``wheel_err`` (scale, 1/m[, True]): what the wheels say of the way is out by this much of its length, and of
        its curvature: the truck really goes so much further, and turns so much more a metre, than they say -- with
        True the same way back too, so going back and forth does not take it back."""
        from forklift_core.plant.real_vehicle import load_real_vehicle

        self.err = wheel_err

        self.path, self.base = path, float(wheelbase_m)
        self.r = load_real_vehicle(tb.VEHICLE_YAML).wheel_radius_m
        self.pose, self.last, self.off = (0.0, 0.0, 0.0), None, 0
        self.lock, self.stop = threading.Lock(), threading.Event()
        self.rows, self.bend = 0, 0.0
        # (host monotonic s of the tick, pose), each tick: the looks and the moves are scored against it (plan (a) 3)
        self.times, self.poses = [], []

    def run(self) -> None:
        from forklift_core.plant.real_vehicle import advance_arc

        buf = b""
        while not self.stop.is_set():
            try:
                with open(self.path, "rb") as f:
                    f.seek(self.off)
                    data = f.read()
            except FileNotFoundError:
                data = b""
            self.off += len(data)
            *lines, buf = (buf + data).split(b"\n")
            with self.lock:
                for line in lines:
                    f_ = line.split()
                    if len(f_) < 10:
                        continue
                    t_us, wl, wr, wheel = int(f_[0]), float(f_[5]), float(f_[6]), float(f_[9])
                    v = (wl * self.r[0] + wr * self.r[1]) / 2
                    if self.last is not None:
                        more = self.err[1] * (-1.0 if len(self.err) > 2 and v < 0.0 else 1.0)
                        self.pose = advance_arc(*self.pose, self.err[0] * v * (t_us - self.last) * 1e-6,
                                                math.tan(wheel) / self.base + self.bend + more)
                    self.last = t_us
                    self.rows += 1
                    self.times.append(int(f_[7]) / 1e9)  # the tick's own CLOCK_MONOTONIC (Codex impl r2 P2-4)
                    self.poses.append(self.pose)
            time.sleep(0.005)

    def now(self):
        with self.lock:
            return self.pose

    def carry(self, by: tuple) -> None:
        """The truck lifted and put down ``by`` from where it stood: no wheel turned."""
        with self.lock:
            self.pose = compose(self.pose, by)

    def track(self) -> list:
        """(host monotonic s, true pose) of every tick."""
        with self.lock:
            return list(zip(self.times, self.poses, strict=True))

    def at(self, t_s: float):
        """The true pose at host monotonic ``t_s`` (the last tick at or before it)."""
        with self.lock:
            k = bisect.bisect_right(self.times, t_s)
            return self.poses[k - 1] if k else None


SWEPT_LAG_S = 0.085  # from the end of a turn to the scan's arrival, the truck's


class TruthFeed:
    """The scan permit's feed: a scan every 100 ms cast from the true pose against the room. ``swept``: as the truck's
    LiDAR gives it, each part of the turn from where the truck was by then, the whole of it 85 ms after its end.
    ``late()``: how late (s) the scan of this moment is taken; None: none is."""

    late = staticmethod(lambda: 0.0)

    def __init__(self, truth: Truth, view: str = "round", swept: bool = False) -> None:
        self.truth, self.permit, self.last, self.k, self.swept = truth, None, None, 0, swept
        self.unseen = [(math.radians(a), math.radians(b)) for a, b in UNSEEN_DEG[view]]

    def poll(self):
        now = time.monotonic_ns()
        if self.permit is None or not self.permit.hist or (self.last is not None and now - self.last < 100_000_000):
            return []
        late = self.late()
        if late is None:
            return []
        self.last = now
        lag = late + (SWEPT_LAG_S if self.swept else 0.0)
        angles, ranges = self.sweep(now / 1e9 - lag) if self.swept else bscan_t.cast(
            (self.truth.at(now / 1e9 - lag) if lag else None) or self.truth.now(), MOUNT, boxes())
        for lo, hi in self.unseen:
            ranges = np.where((angles >= lo) & (angles <= hi), np.nan, ranges)
        self.k += 1
        return [bscan_t.scan(self.k, now, ranges, angles, **({"lag_ms": round(1e3 * lag)} if lag else {}))]

    def sweep(self, end_s: float, parts: int = 10):
        """The turn of the 0.1 s before ``end_s``."""
        out = None
        for k in range(parts):
            pose = self.truth.at(end_s - 0.1 + 0.1 * (k + 0.5) / parts) or self.truth.now()
            angles, ranges = bscan_t.cast(pose, MOUNT, boxes())
            out = ranges.copy() if out is None else out
            cut = slice(k * len(ranges) // parts, (k + 1) * len(ranges) // parts)
            out[cut] = ranges[cut]
        return angles, out


def stood_for(recs) -> list:
    """What the bridge stood the truck for by itself: a person's STOP to lift, or one that lifts by itself."""
    return [w for rec in recs for w in (rec.get("stop"), rec.get("pause")) if w]


def _attempt(run, base: Path, goal=GOAL_OPEN, browser: Path | None = None, real: bool = False,  # noqa: F811
             view: str = "round", friction: str | None = None, swept: bool = False,
             yaw: float | None = None, drive=None, load: str | None = None, cruise_mps: float | None = None, assist: bool = True,
             bend: float = 0.0, lift: tuple = ("--lift-open", "0.02:0.02"), time_s: float = 600.0,
             wheel_err: tuple = (1.0, 0.0), carried: tuple | None = None, roll_m: float | None = None,
             zone=ZONE, erased=None, q_max_deg: float | None = None, trouble=None, platforms=(), late=None) -> dict:
    """One run. ``zone``: the site record's; ``erased``: the site cells the build's mask took out, a list for each chain
    (None: no mask is left, the zone is all there is to drive on). ``load``: the drive wheels' friction (the MCU model's --wheel-load), ``assist`` False: without the added
    duty of a wheel that falls behind. ``bend``: 1/m the truck turns more to the left than its wheels and its steering say (the
    real one was 0.55 m and 9.3 deg off after 8 m, 2026-12-22: 0.0203). ``lift``: ``drive``'s model's; ``time_s``: how long it may take.
    ``wheel_err``: ``Truth``'s. ``roll_m``: goto_page.py's GOTO_PAGE_ROLL_M. ``carried``: once the client knows where the truck is
    it is put down so far from there, before the page clicks. ``trouble(now_ns, core)``: called before every cycle, to spoil it. ``platforms``: drawn on the map
    (``site_platforms``), nothing of them in the scans. ``late(core)``: ``TruthFeed.late``.
    ``yaw``: the goal's heading, dragged on the page (None: a plain click). ``real``: the survey fallback on the real truck's look bounds. ``view``: UNSEEN_DEG's. ``browser``: the
    demo (PR-F) -- the console page itself is served (console/web) with the drive map shown, the port written to ``browser/port``, and a person (or a browser driven for the recording) clicks instead
    of goto_page.py; the true pose goes to ``browser/truth.json`` every 0.1 s and the run ends when the goto ends
    (or ``browser/stop`` appears). ``drive``: another program in goto_page.py's place, ``drive(port, truth)`` its Popen
    (tests/integration/test_pallet_go_map_hil.py), with the bridge's record in ``base/runs/one/teleop.jsonl``."""
    import goto_drive
    import teleop_media
    import teleop_site_map

    from console.live.server import LiveServer, MediaStore
    from forklift_core.live import real_teleop as rt
    from forklift_core.live import site_platforms
    from forklift_core.live.goto_session import GotoSession
    from forklift_core.localization.start_reloc import base_from_rear
    from forklift_core.mcu_link.messages import FaultFlag, Mode
    from forklift_core.plant import steer_link as sl

    base.mkdir(parents=True)
    map_id = write_bundle(base / "bundle")
    off = teleop_site_map.rear_offset_from(tb.VEHICLE_YAML)
    drive_map = base / "drive_map.json"
    drive_map.write_text(json.dumps(fx.bind({"format": "drive_map/1", "bundle": "bundle", "map_id": map_id,
                                             "zone": list(zone), "start_pose": list(base_from_rear((0.0, 0.0, 0.0), off))},
                                            base, erased)))
    for platform in platforms:
        site_platforms.put(base, map_id, platform)
    dmap = goto_drive.drive_map_of(goto_drive.read_drive_map(drive_map), drive_map)  # as the CLI reads it
    link = sl.load(use="loose")  # the truck before its repair, whichever table config/real/steer_link.yaml uses
    axis = base / "axis.log"
    truth = Truth(axis, 0.66, wheel_err)
    truth.bend = bend
    feed = TruthFeed(truth, view, swept)
    # the CLI's default session (Codex BC r1 P2-19): DEGRADE with the obstacle advisory -- the strict switch must
    # change a policy that is really there
    # the real truck's own layer file as it is (lead 2026-12-22), inside_free_observed off included
    permit = bscan_t.bs.ScanPermit(feed, mount=MOUNT, config_path=bscan_t.CONFIG, vehicle=bscan_t.VEH,
                                   v_max_mps=rt.vehicle_max_axle_mps(bscan_t.VEH), degrade=True, advisory_only=True)
    feed.permit = permit
    goto = GotoSession(map_id=map_id, zone=dmap.zone, child_token=TOKEN, area_id=dmap.area_id)
    stuck = [] if friction is None else ["--steer-friction", friction, "--steer-start-rad", f"{STEER_START_RAD:.6f}"]
    stuck += [] if load is None else ["--wheel-load", load]
    # the truck's board of 2026-12-21 for ``drive``: the lift's sensor invalid, the open-loop press allowed
    press = [] if drive is None else ["--kth-invalid-at-ms", "H:500", *lift]
    if late is not None:
        feed.late = lambda: late(r.b.core)
    r = run("--steer-link", link.model_arg(), *stuck, *press, "--axis-log", str(axis), scan_permit=permit, goto=goto, degrade=True,
            obstacle_advisory=True)
    assert tb.goto_permit_link({"map_id": map_id}, permit, r.b.vehicle, r.b.core)  # as the CLI's --drive-map
    if not assist:
        r.b.core.assist.cfg = replace(r.b.core.assist.cfg, max_duty=0.0, start=False)
    # plan (a): the strict permit's survey fallback as the CLI sets it, on the model's or the real truck's bounds
    assert tb.goto_permit_fallback({"map_id": map_id, "bundle": str(base / "bundle"), "zone": ZONE}, permit, real=real, dmap=dmap)
    if drive is not None:
        (base / "runs" / "one").mkdir(parents=True)
        r.b.core.lift_open_board = True
        record = r.b.record = open(base / "runs" / "one" / "teleop.jsonl", "w", buffering=1)
    permit.fb_asked = []
    let_go = []  # the questions the survey let go in the direction their cycle then drove
    store = MediaStore()
    media = teleop_media.ConsoleMedia(store, epoch=r.b.epoch, mount=permit.mount, range_max_m=tb.SCAN_RANGE_MAX_M)
    r.b.attach_media(media)
    media.start(period_s=0.02)
    if browser is not None:  # the bridge CLI's own map loading (--drive-map -> --map-bundle --map-start)
        import teleop_bridge

        loader = teleop_bridge.site_map_loader(
            SimpleNamespace(no_site_map=False, map_bundle=str(base / "bundle"), bundle_root=None, drive_map=str(drive_map),
                            drive_area=dmap.area_id),
            base_from_rear((0.0, 0.0, 0.0), off), False, store, media)
        loader.start()
    server = LiveServer(r.b.channels, store, tb.welcome(r.b.epoch, scan=True),
                        web_root=None if browser is None else REPO / "console" / "web")
    port = server.start()
    stop, mcu_stops, timing, strict_seen, permit_seen = threading.Event(), [], [], [], []
    slow = []  # the cycles over 20 ms and what took it
    said = []  # (phase, warning) of the goto's status as the console's pages get it, each change
    trail = []  # what the permit judged on and answered while the client drove, each change: read when a run fails
    # every STATE the host took, not only the one each cycle ends on (Codex impl r2 P2-5): a fault stop is a move into
    # STOPPING or FAULT with a fault set
    took, last_mode = r.b.host._on_state_cb, [None]

    def on_state(st, rx):
        if st.mode != last_mode[0] and st.mode in (Mode.STOPPING, Mode.FAULT) and int(st.fault_flags):
            mcu_stops.append({"mode": Mode(st.mode).name, "ns": rx,
                              "faults": [f.name for f in FaultFlag if int(st.fault_flags) & int(f)]})
        last_mode[0] = st.mode
        took(st, rx)

    r.b.host._on_state_cb = on_state
    client_path, page_path = base / "goto_drive.json", base / "page.json"
    cycle = r.b.cycle

    gc_runs = []  # the demo's whole collections and any over 5 ms: (generation, ms, thread) -- none inside a cycle
    import gc

    def gc_seen(phase, info, t0={}):
        if phase == "start":
            t0["t"] = time.monotonic_ns()
        elif "t" in t0:
            ms = (time.monotonic_ns() - t0.pop("t")) / 1e6
            if info["generation"] == 2 or ms > 5.0:
                gc_runs.append((info["generation"], round(ms, 1), threading.current_thread().name))

    if browser is not None:
        gc.callbacks.append(gc_seen)

    def recorded(now_ns):
        if trouble is not None:
            trouble(now_ns, r.b.core)
        now_said = ((goto.status or {}).get("phase"), (goto.status or {}).get("warning"))
        if goto.status and (not said or said[-1] != now_said):
            said.append(now_said)
        t0 = time.monotonic_ns()
        rec = cycle(now_ns)
        spent = time.monotonic_ns() - t0
        timing.append((now_ns, spent))
        if spent > 20e6 or (rec.get("cycle_gap_ms") or 0.0) > 40.0:
            slow.append({"ns": now_ns, "ms": round(spent / 1e6, 1), "gap_ms": rec.get("cycle_gap_ms"),
                         "stage_ms": rec.get("stage_ms"), "scan": rec.get("scan"),
                         "fb_ms": permit.fb_ms[-1] if permit.fb_ms else None})
        asked, permit.fb_asked = permit.fb_asked, []
        v = (rec.get("applied") or {}).get("speed_mps") or 0.0
        let_go.extend(q for q in asked if q[1] * v > 0.0)
        now = (r.b.core.strict, r.b.scan_permit.advisory_only)
        if not strict_seen or strict_seen[-1] != now:
            strict_seen.append(now)  # each policy change: before, while the client drives, after
        if strict_seen[-1][0] and (not permit_seen or now_ns - permit_seen[-1]["ns"] > 1_000_000_000):
            # the scans the strict permit placed and dropped, by reason, each second while the client drove
            permit_seen.append({"ns": now_ns, **r.b.scan_permit.status()})
        if strict_seen[-1][0]:
            p = r.b.scan_permit
            row = {"fb": p.fallback_view(), "hold": p.hold, "cmd": (rec.get("applied") or {}).get("speed_mps"),
                   "ask": {d: (round(lim, 3), why, None if b is None else {k: b.get(k) for k in (
                       "blocked", "check", "cells_xy_m", "map_cells")}) for d, (_, lim, b) in p.answers.items()
                       for why in [None if b is None else b.get("reason")]}}
            if not trail or {k: v for k, v in trail[-1].items() if k not in ("ns", "pose")} != row:
                trail.append({"ns": now_ns, "pose": [round(v, 4) for v in p.pose], **row})
        r.recs.append(rec)
        return rec

    def loop():
        r.b.core.loop_slow_count = rt.LOOP_SLOW_COUNT
        r.b.cycle = recorded
        cli_loop(r.b, stop.is_set)  # the CLI's loop with its collector setting, as main runs it

    tt = threading.Thread(target=truth.run, daemon=True)
    cycler, client, page, out, page_out = threading.Thread(target=loop, daemon=True), None, None, b"", b""
    try:
        tt.start()
        cycler.start()
        env = dict(os.environ, PYTHONPATH=os.pathsep.join([str(REPO / "src"), os.environ.get("PYTHONPATH", "")]),
                   FORKLIFT_GOTO_TOKEN=TOKEN)
        client = subprocess.Popen([sys.executable, str(CLIENT), "--port", str(port),
                                   "--drive-map", str(drive_map), "--report", str(client_path),
                                   "--here", str(client_path.with_name("goto_here.json")),
                                   # by hand, to compare: only standing looks
                                   *([] if cruise_mps is None else ["--cruise-mps", str(cruise_mps)]),
                                   *([] if q_max_deg is None else ["--q-max-deg", str(q_max_deg)]),
                                   "--no-live-fix" if os.environ.get("GOTO_HIL_LIVE") == "0" else "--live-fix", "--time-s",
                                   os.environ.get("GOTO_DEMO_TIME_S", "1200") if browser is not None else f"{time_s:.0f}"],
                                  env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        r.goto_client, r.goto_env = client, env  # for ``trouble``
        end = time.monotonic() + 120.0
        while r.b.core.rate.verdict != "verified" and time.monotonic() < end:
            time.sleep(0.2)  # the client's ARM needs the verified clock, as the explorer's
        if browser is not None:
            browser.mkdir(parents=True, exist_ok=True)
            (browser / "port").write_text(str(port))
            end = time.monotonic() + float(os.environ.get("GOTO_DEMO_TIME_S", "1200"))
            while time.monotonic() < end and not (browser / "stop").exists():
                x, y, yaw = truth.now()
                tmp = browser / "truth.json.tmp"
                tmp.write_text(json.dumps({"x": x, "y": y, "yaw": yaw}))
                os.replace(tmp, browser / "truth.json")
                if any(e.get("event") == "goal_end" for e in goto.events):
                    time.sleep(5.0)  # the ended card on the screen for the recording
                    break
                time.sleep(0.1)
            page_path.write_text(json.dumps({"browser": True}))
        else:
            if carried is not None:
                end = time.monotonic() + 240.0
                while (goto.localize or {}).get("status") != "accepted" and time.monotonic() < end:
                    time.sleep(0.1)
                time.sleep(1.0)
                truth.carry(carried)
            page = drive(port, truth) if drive is not None else subprocess.Popen([sys.executable, str(REPO / "tests" / "integration" / "goto_page.py"), str(port),
                                     str(page_path), str(goal[0]), str(goal[1]), "none" if yaw is None else str(yaw)],
                                    env={**{k: v for k, v in env.items() if k != "FORKLIFT_GOTO_TOKEN"},
                                         **({} if roll_m is None else {"GOTO_PAGE_ROLL_M": str(roll_m)})},
                                    stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
            try:
                page_out, _ = page.communicate(timeout=time_s)
            except subprocess.TimeoutExpired:
                page.kill()
                page_out, _ = page.communicate()
            if drive is not None:
                time.sleep(1.0)
                page_path.write_text(json.dumps({"code": page.returncode, "out": page_out.decode()}))
        final_truth = truth.now()
    finally:
        if gc_seen in gc.callbacks:
            gc.callbacks.remove(gc_seen)
        for proc in (getattr(r, "goto_client", client), page):  # the one ``trouble`` started last
            if proc is None:
                continue
            if proc.poll() is None:
                proc.terminate()
            try:
                out_, _ = proc.communicate(timeout=10.0)
            except subprocess.TimeoutExpired:
                proc.kill()
                out_, _ = proc.communicate()
            if proc is not page:
                out = out_ or b""
        stop.set()
        truth.stop.set()
        if cycler.is_alive():
            cycler.join(timeout=5.0)
        server.stop()
        media.stop()
        if drive is not None:
            r.b.record = None
            record.close()
    assert page_path.is_file(), page_out[-3000:]
    assert client_path.is_file(), out[-3000:]
    return {"r": r, "page": json.loads(page_path.read_text()), "client": json.loads(client_path.read_text()),
            "truth": final_truth, "truth_rows": truth.rows, "truth_at": truth.at, "truth_path": truth.track(),
            "mcu_stops": mcu_stops, "said": said,
            "strict": strict_seen,
            "permit": permit_seen,
            "trail": trail, "goto_events": list(goto.events), "client_out": out[-3000:],
            "releases": _releases(let_go, permit.layer.permission.config), "fallback_ms": sorted(permit.fb_ms),
            "timing": {"cycles": len(timing), "longest_cycle_ms": round(max((d for _, d in timing), default=0) / 1e6, 1),
                       **_gaps(r.recs)},
            "slow": slow,
            "gc": gc_runs}


def _gaps(recs) -> dict:
    """The cycle gaps over 40 ms, a number to read beside the run (never judged: lead 2026-12-22)."""
    g = [float(rec["cycle_gap_ms"]) for rec in recs if rec.get("cycle_gap_ms") is not None]
    return {"gaps_over_40ms": sum(v > 40.0 for v in g), "longest_gap_ms": round(max(g, default=0.0), 1)}


def _releases(let_go, config) -> list:
    """(cycle ns, +1 / -1) of each cycle that drove on the survey's FREE alone: the source snapshot, asked the same
    question anew, holds it on ``unknown`` (plan (a) 3)."""
    out = {}
    for ns, sign, src, last_s, args in let_go:
        b = bscan_t.bs.BundlePermit(config)
        limit, _ = b.limit(src, "source", ns / 1e9, last_s, **args)
        if limit <= 0.0 and b.last_block is not None and b.last_block.get("blocked") == "unknown":
            out[(ns, sign)] = True
    return sorted(out)


BODY = (-0.17, 1.29, -0.36, 0.36)  # tail to fork tips, the half width (rear-axle frame)


def _touched(path, walls=None) -> tuple | None:
    """The first (pose, box) where the body's rectangle meets one of the room's walls or blocks (separating axes)."""
    p = np.array([q for _, q in path])
    c, s = np.cos(p[:, 2]), np.sin(p[:, 2])
    bx, by = np.array([BODY[0], BODY[1], BODY[1], BODY[0]]), np.array([BODY[2], BODY[2], BODY[3], BODY[3]])
    px, py = p[:, :1] + np.outer(c, bx) - np.outer(s, by), p[:, 1:2] + np.outer(s, bx) + np.outer(c, by)
    for x0, x1, y0, y1 in boxes() if walls is None else walls:
        dx, dy = np.array([x0, x1, x1, x0]) - p[:, :1], np.array([y0, y0, y1, y1]) - p[:, 1:2]
        lon, lat = dx * c[:, None] + dy * s[:, None], -dx * s[:, None] + dy * c[:, None]
        hit = np.ones(len(p), dtype=bool)
        for q, lo, hi in ((px, x0, x1), (py, y0, y1), (lon, BODY[0], BODY[1]), (lat, BODY[2], BODY[3])):
            hit &= (q.max(axis=1) >= lo) & (q.min(axis=1) <= hi)  # an edge met is a touch
        if hit.any():
            return tuple(p[int(np.argmax(hit))]), (x0, x1, y0, y1)
    return None


def _moved_from(path, t_s: float) -> tuple:
    """(m the true pose went from where it was at ``t_s``, s it was watched for)."""
    after = [(t, q) for t, q in path if t >= t_s]
    x, y, _ = after[0][1]
    return max(math.hypot(q[0] - x, q[1] - y) for _, q in after), after[-1][0] - after[0][0]


def _moved_after_release(a: dict) -> float:
    """Metres the true pose moved the released way, over each run of released cycles (0.3 s after its last)."""
    runs = []
    for ns, sign in a["releases"]:
        t = ns / 1e9
        if runs and runs[-1][2] == sign and t - runs[-1][1] <= 0.3:
            runs[-1][1] = t
        else:
            runs.append([t, t, sign])
    out = 0.0
    for t0, t1, sign in runs:
        p, q = a["truth_at"](t0), a["truth_at"](t1 + 0.3)
        out += max(0.0, sign * ((q[0] - p[0]) * math.cos(p[2]) + (q[1] - p[1]) * math.sin(p[2])))
    return out


NOSE_M = 1.29  # the forks' tips ahead of the rear axle


@pytest.mark.parametrize("gap_m", [0.33, 0.36, 0.39, 0.42, 0.45])
def test_a_goal_behind_starts_with_a_corner_beside_the_nose(run, tmp_path, monkeypatch, gap_m):  # noqa: F811
    """The pipeline session's reproduction (2026-12-22): a corner ``gap_m`` beyond the nose, 4 cm outside the truck's
    side, the goal 0.9 m behind. Under 0.42 m the way ahead allowed less than the standing encoders' speed error and
    no reverse ever went out (stalled)."""
    x = NOSE_M + gap_m
    monkeypatch.setattr(sys.modules[__name__], "BLOCKS", [*BLOCKS, (x, x + 0.4, -1.0, -0.40)])
    from forklift_core.live import real_teleop as rt

    judge, let_go = rt.output_direction_check, []

    def judged(limit_fn, speed, requested_mps, output_mps, commanded_mps, *, from_stand=False):
        out, why = judge(limit_fn, speed, requested_mps, output_mps, commanded_mps, from_stand=from_stand)
        if from_stand and out < 0.0 and len(speed.directions) > 1:
            let_go.append((round(limit_fn(1, speed.bound_mps)[0], 4), round(speed.bound_mps, 4)))  # what the way ahead allows
        return out, why

    monkeypatch.setattr(rt, "output_direction_check", judged)
    a = _attempt(run, tmp_path / "attempt", (-0.9, 0.0), real=True, view="round")
    recs = a["r"].recs
    cuts = [rec["direction_cut"] for rec in recs if rec.get("direction_cut")]
    held = [q for q in let_go if q[0] < q[1]]  # reverse sent where the way ahead would have cut it
    told = {"gap_m": gap_m, "ended": (a["page"].get("view") or {}).get("ended"), "cuts": len(cuts),
            "let_go": len(let_go), "held_before": len(held), "examples": held[:3], "truth": a["truth"], "timing": a["timing"],
            "ahead_m": round(max(q[0] for _, q in a["truth_path"]), 4) if a["truth_path"] else None,
            "nudge": {k: (a["page"].get("nudge") or {}).get(k) for k in ("rests", "left_at")}}
    print(json.dumps(told, default=str))
    (tmp_path / "trail.json").write_text(json.dumps(a["trail"], default=str))
    assert not a["mcu_stops"] and not stood_for(recs), told
    assert not cuts and let_go, told
    # up to 0.36 m every run from the usual rest was one the old rule refused; at 0.39 and 0.42 m it depends on which grid
    # cell the corner falls in (the way ahead's answer steps 0 / 0.019 / 0.053 m/s): these only show the start and arrival
    assert held or gap_m > 0.37, told
    assert _touched(a["truth_path"]) is None, told
    assert told["ended"] and told["ended"]["end"] == "arrived", told
    target = a["page"]["snap"]["pose"]
    assert math.hypot(a["truth"][0] - target[0], a["truth"][1] - target[1]) <= 0.15, (told, target)


def test_a_goal_past_the_site_records_zone_and_beside_an_erased_place(run, tmp_path):  # noqa: F811
    """docs/plans/2026-12-22-drive-area-whole-map.md: the record's zone ends 1.6 m ahead, the click is 3 m ahead, and
    the build erased something where its fork tips would stand (nothing is there now: the LiDAR sees free floor)."""
    gone = [(i, j) for i in range(84, 89) for j in range(-2, 3)]  # 4.2-4.4 m ahead, 0.25 m wide
    place = (4.175, 4.425, -0.125, 0.125)
    a = _attempt(run, tmp_path / "attempt", GOAL_OPEN, real=True, zone=(-1.5, 1.6, -1.0, 1.0), erased=[gone])
    ended, snap = (a["page"].get("view") or {}).get("ended"), a["page"]["snap"]
    told = {"ended": ended, "snap": snap, "truth": a["truth"], "timing": a["timing"]}
    print(json.dumps(told, default=str))
    assert not a["mcu_stops"] and not stood_for(a["r"].recs), told
    assert snap["pose"][0] > 1.6 and _touched([(0.0, snap["pose"])], [place]) is None, told
    assert ended and ended["end"] == "arrived", told
    assert math.hypot(a["truth"][0] - snap["pose"][0], a["truth"][1] - snap["pose"][1]) <= 0.15, told
    assert _touched(a["truth_path"], [*boxes(), place]) is None, told  # nor on the way there


@pytest.mark.parametrize("view", ["round", "measured"])
@pytest.mark.parametrize("goal, real, friction, swept", [
    pytest.param(GOAL_OPEN, False, None, False, id="open"),
    pytest.param(GOAL_TURNED, False, None, False, id="turned"),
    pytest.param(GOAL_TURNED, True, None, False, id="turned-real-bounds"),
    pytest.param((1.0, 0.0), True, STIFF, False, id="stiff-1m"),
    pytest.param((2.0, 0.0), True, STIFF, False, id="stiff-2m"),
    pytest.param((1.0, 0.0), True, STIFFEST, False, id="stiffest-1m"),
    pytest.param((2.0, 0.0), True, STIFFEST, False, id="stiffest-2m"),
    pytest.param((2.0, 0.0), True, STIFFEST_ROLLING, False, id="stiffest-rolling-2m"),
    pytest.param(GOAL_TURNED, True, STIFF, False, id="stiff-turned"),
    pytest.param(GOAL_TURNED, True, STIFF, True, id="stiff-turned-swept")])
def test_a_click_on_the_map_drives_the_loose_steered_truck_there(run, tmp_path, goal, real, friction,  # noqa: F811
                                                                 swept, view):
    a = _attempt(run, tmp_path / "attempt", goal, real=real, view=view, friction=friction, swept=swept)
    print(json.dumps({"timing": a["timing"], "mcu_stops": a["mcu_stops"]}))
    page, client = a["page"], a["client"]
    goals = (client.get("goto") or {}).get("goals") or []
    looks = (client.get("goto") or {}).get("looks") or []
    why = {"page": {k: page.get(k) for k in ("ready", "set", "snap", "release", "handed", "statuses", "view")},
           "permit": a.get("permit", [])[-40:], "goals": goals, "looks": looks[-6:], "events": a["goto_events"],
           "mcu": a["mcu_stops"], "timing": a["timing"], "slow": a["slow"][-200:],
           "stops": [{k: rec[k] for k in ("now_ns", "stop", "disarm") if k in rec} for rec in a["r"].recs
                     if rec.get("stop") or rec.get("pause") or rec.get("disarm")][-20:],
           "client_out": a["client_out"], "truth_rows": a["truth_rows"]}
    (tmp_path / "why.json").write_text(json.dumps(why, indent=1, default=str))
    (tmp_path / "path.json").write_text(json.dumps(a["truth_path"], default=str))
    (tmp_path / "trail.json").write_text(json.dumps(a["trail"], default=str))
    assert "loop_slow" not in stood_for(a["r"].recs), (a["timing"], a["slow"][-12:])
    assert not a["mcu_stops"], (a["mcu_stops"], a["timing"])
    assert page.get("ready") and page["snap"].get("pose") is not None, why
    assert page["release"]["t"] == "ack" and page.get("handed"), why
    # the body (forks 1.29 m ahead, tail 0.17, half width 0.36) over the true path: nothing of the room touched
    assert _touched(a["truth_path"]) is None, (_touched(a["truth_path"]), a["truth"])
    assert page.get("ended_seen"), why
    ended = page["view"]["ended"]
    assert ended["end"] == "arrived", why  # in both views (lead 2026-12-22)
    # it stands from the end the screen saw on, and the screen took the truck back
    moved, watched = _moved_from(a["truth_path"], page["ended_mono"])
    assert moved < 0.002 and watched >= 1.0, (moved, watched)
    assert page["reclaim"].get("lease_id"), page["reclaim"]
    # the strict permit while the client drove (plan D6), the operator's own advisory before and after
    assert a["strict"][:3] == [(False, True), (True, False), (False, True)], a["strict"]
    assert a["r"].b.goto_strict is False and a["r"].b.arbiter.lease is None
    # the screen's truck again: the survey fallback is gone with the strict switch (plan (a) 3)
    assert a["r"].b.scan_permit.fallback_view() is None and a["r"].b.scan_permit.fb_snap is None
    # arrived by the truth: the snapped goal within the promise (0.15 m), the heading free (a plain click); a truck
    # held short inside the promise by its own pose ends "arrived" with the warning "short" and the distance it
    # reports (ws1 job 30905) -- that distance must then be the truth's within the localization's 0.05 m
    target = page["snap"]["pose"]
    x, y, _ = a["truth"]
    err = math.hypot(x - target[0], y - target[1])
    assert goals and goals[-1]["end"] == "arrived"
    assert err <= 0.15, (err, a["truth"], target, goals)  # arrived by the truth, either way (Codex E r4 P1-2)
    if goals[-1].get("warning") == "short":
        reported = goals[-1]["belief_error_m"]
        assert reported <= 0.15 and abs(err - reported) <= 0.05, (err, reported, a["truth"], target, goals)
        assert page["view"]["ended"].get("warning") == "short"
    assert a["r"].nonzero()
    # plan (a): every accepted look within the bounds the fallback's margin is built on (this run's), by the truth
    cfg = a["r"].b.scan_permit.fb_cfg
    for lk in looks:
        if lk.get("status") != "accepted":
            continue
        t = a["truth_at"](lk["wall"])
        assert t is not None, lk
        d, dyaw = math.hypot(lk["pose"][0] - t[0], lk["pose"][1] - t[1]), abs(math.remainder(lk["pose"][2] - t[2], math.tau))
        assert d <= cfg.m0_m and dyaw <= cfg.theta0_rad, (lk, t, d, math.degrees(dyaw))
    # the place corrected on the way (plan 2026-12-22-goto-live-fix.md): each match by the truth at its scan
    live, ends = (client.get("goto") or {}).get("live") or [], [leg["end"] for leg in goals[-1]["legs"]]
    off = [(math.hypot(q["rear"][0] - t[0], q["rear"][1] - t[1]), abs(math.remainder(q["rear"][2] - t[2], math.tau)))
           for q in live if q["taken"] == "yes" for t in [a["truth_at"](q["stamp_s"])]]
    print(json.dumps({"live": {k: sum(q["taken"] == k for q in live) for k in {q["taken"] for q in live}}, "ends": ends,
                      "live_off_m": round(max((d for d, _ in off), default=0.0), 3),
                      "live_off_deg": round(math.degrees(max((t for _, t in off), default=0.0)), 2),
                      "live_ms_max": max((q["ms"] for q in live), default=None)}))
    if os.environ.get("GOTO_HIL_LIVE") != "0":
        assert "look" not in ends and off, (ends, live[-10:])  # it stood only where it began and where it ended
        assert max(d for d, _ in off) <= 0.05 and max(t for _, t in off) <= math.radians(1.0), off
    fb = [rec["permit_fallback"] for rec in a["r"].recs if rec.get("permit_fallback")]
    released = len(a["releases"])
    if goal == GOAL_TURNED and cfg.unseen_blocks:
        # the final approach the never-seen band held (PR-D/E's xfail) goes through on the survey's FREE: cycles whose
        # applied speed the source snapshot would have held on "unknown", and the truck really moved that way
        assert released > 0, fb[-5:]
        assert _moved_after_release(a) > 0.02, a["releases"][-20:]
    # the page loaded the bridge as the browser does: its media read the whole run, a teleop stream refused
    # through the goto (stale lease) -- and the truck still got there
    load = {k: page.get(k) for k in ("during_s", "media_during", "media_max_gap_s", "stream_during", "stream_max_gap_s",
                                     "tasks_alive", "task_errors", "rejects")}
    # scan 10 Hz + grid 1 Hz without a gap over 2 s, the 33 ms stream without one over 1 s, through the whole goto
    # (no RGB source in this harness: the camera subscription is asked, its frames are not sent); by the second, not by a
    # count: a 1 m goto is over in 9 s, 265 of a flawless stream's messages (ws1 job 31234, 300 asked for)
    during = page.get("during_s", 0.0)
    assert during >= 3.0, load
    assert page.get("media_during", 0) >= 8.0 * during and page.get("media_max_gap_s", 99) <= 2.0, load
    assert page.get("stream_during", 0) >= 25.0 * during and page.get("stream_max_gap_s", 99) <= 1.0, load
    assert page.get("tasks_alive") == [True, True] and not page.get("task_errors"), load
    # no 'stale_lease' check: after the release the stream's lease_id is None, which the link drops as malformed
    # before the arbiter (validate.problem) -- the real page sends no teleop at all once its lease is gone
    # (protocol.js leaseId null), so this stream is more than the page's load, never less
    print(json.dumps({"truth_error_m": round(err, 3), "media_during": page.get("media_during"),
                      "stream_during": page.get("stream_during"), "warning": goals[-1].get("warning"), "looks": len(looks),
                      "legs": len(goals[-1]["legs"]), "belief_error_m": goals[-1].get("belief_error_m"),
                      "fallback": fb[-1] if fb else None, "released": released,
                      "moved_after_release_m": round(_moved_after_release(a), 3),
                      "fallback_ms_p50": a["fallback_ms"][len(a["fallback_ms"]) // 2] if a["fallback_ms"] else None,
                      "fallback_ms_max": a["fallback_ms"][-1] if a["fallback_ms"] else None, **a["timing"]}))


# the truck's wheels (2026-12-22): the friction each turns against, and from 8 rad (1 m) on, over 0.4 rad of the way,
# as much more as stood them after the steering jumped; at the duty of 0.1 m/s they stand there
STALL = "0.044:0.0204:0.040:0.066:8.0:0.4"


@pytest.mark.parametrize("assist", [False, True])
def test_wheels_that_stand_at_a_small_duty_get_a_little_more_and_roll_on(run, tmp_path, assist):  # noqa: F811
    """The stall of teleop_20261222_235505 (docs/plans/2026-12-23-wheel-stall-assist.md): without the assist the wheels stand
    there and another way is looked for; with it the truck rolls on to its goal, no faster than the permit let it."""
    a = _attempt(run, tmp_path / "attempt", GOAL_OPEN, load=STALL, cruise_mps=0.1, assist=assist)
    recs, ended = a["r"].recs, a["page"]["view"]["ended"]
    stops = stood_for(recs)
    helped = [rec["wheel_assist"] for rec in recs if rec.get("wheel_assist")]
    track = a["truth_path"]
    lims = [(rec["now_ns"] / 1e9, rec["wheel_assist"]["lim_mps"]) for rec in recs
            if "lim_mps" in (rec.get("wheel_assist") or {})]
    fast, over = 0.0, -1.0  # the fastest over 20 ms while helped or within 0.3 s of it; the most past that time's permit
    for q, b in zip(track[:-20:5], track[20::5], strict=False):
        near = [lim for t, lim in lims if 0.0 <= q[0] - t <= 0.3]  # the board drives by what was permitted before
        if near and b[0] > q[0]:
            v = math.hypot(b[1][0] - q[1][0], b[1][1] - q[1][1]) / (b[0] - q[0])
            fast, over = max(fast, v), max(over, v - max(near))
    why = {"stops": stops, "ended": ended, "helped": helped[-3:], "most_duty": max((max(h["duty"]) for h in helped), default=0.0),
           "fastest_mps": round(fast, 3), "over_permit_mps": round(over, 3), "lim_mps": lims[-1:], "truth": a["truth"], "timing": a["timing"], "mcu": a["mcu_stops"]}
    print(json.dumps(why, default=str))
    (tmp_path / "why.json").write_text(json.dumps(why, indent=1, default=str))
    assert "loop_slow" not in stops and not a["mcu_stops"], why
    if not assist:
        shut = [rec["wheel_shut"] for rec in recs if rec.get("wheel_shut")]
        assert shut[:1] == [1] and (ended["end"] == "arrived" or "바퀴가 안 돌아감" in ended["why"]), (shut, why)
        return
    assert not [rec for rec in recs if rec.get("wheel_shut")], why
    assert ended["end"] == "arrived" and "wheel_stalled" not in stops and "speed_invalid" not in stops, why
    assert why["most_duty"] > 0.0 and fast > 0.0 and over <= 0.005, why


def counts_per_m() -> float:
    v = bscan_t.VEH
    return v.counts_per_wheel_rev[0] / (2 * math.pi * v.wheel_radius_m[0])


@pytest.mark.parametrize("for_good", [False, True])
def test_wheels_that_will_not_turn_have_the_truck_look_for_another_way_before_a_person(run, tmp_path, for_good):  # noqa: F811
    """Lead 2026-12-27. Something holds the wheels 1 m on: 5 s, the way is shut and another looked for. Let go meanwhile, the goal
    is reached with nobody called; held whatever is tried, a person is, by the wheels' own words."""
    at, amps, per_m = {"held": None, "let_go": None}, [0.0], counts_per_m()

    def signal_model():
        threading.Thread(target=subprocess.run, args=(["pkill", "-USR2", "-f", f"mcu_model.*{tmp_path}"],), daemon=True).start()

    def trouble(now_ns, core):
        if core.host.state is not None:
            amps[0] = max(amps[0], *(abs(c) / 1e3 for c in core.host.state.current_ma[:2]))
        if at["held"] is None and core.strict and core.host.state is not None:
            at.setdefault("from", core.host.state.wheel_count_left)
            if abs(core.host.state.wheel_count_left - at["from"]) > per_m:
                at["held"] = now_ns
                signal_model()
        elif at["held"] is not None and at["let_go"] is None and core.wheel_shut and not for_good:
            at["let_go"] = now_ns
            signal_model()

    a = _attempt(run, tmp_path / "attempt", GOAL_OPEN, trouble=trouble, load="0.04:0.04:0:0:0:0")
    recs, ended = a["r"].recs, a["page"]["view"]["ended"]
    shut = [(round((rec["now_ns"] - at["held"]) / 1e9, 2), rec["wheel_shut"]) for rec in recs if rec.get("wheel_shut")]
    stopped = [(round((rec["now_ns"] - at["held"]) / 1e9, 2), rec["stop"]) for rec in recs if rec.get("stop")]
    tripped = [round((rec["now_ns"] - at["held"]) / 1e9, 2) for rec in recs if (rec.get("watch") or {}).get("trip") == "watch_current"]
    why = {"shut": shut, "tripped": tripped, "stopped": stopped, "ended": ended, "said": a.get("said"), "truth": a["truth"], "amps": amps[0], "timing": a["timing"]}
    print("HELD", json.dumps(why, default=str))
    assert "loop_slow" not in stood_for(recs) and not a["mcu_stops"], why
    # by the 5 s, or by the current's watch where the command alone draws 6 A (a turn at 0.2 m/s)
    assert shut and shut[0][0] < 7.5 and (shut[0][0] > 4.5 or tripped[:1] == [shut[0][0]]), why
    if for_good:
        assert [w for _, w in stopped][:1] in (["wheel_stalled"], ["watch_current"]) and ended["end"] == "stopped", why
        assert stopped[0][0] < 90.0, why
    else:
        assert ended["end"] == "arrived" and not [w for _, w in stopped if w == "wheel_stalled"], why


SLOW = 0.0193  # m/s: what the permit left beside a block on the way home (UBAI 1174825)


def held_drive(run, tmp_path, goal, way, answer, at_m=1.0, **k) -> dict:  # noqa: F811
    """A drive whose way (1 ahead, -1 behind) the permit answers for by ``answer(s since at_m were driven)`` -- (limit, reason,
    what else the block says) -- where it gives one and the layer's own is no stricter. What came of it, for a test's judgement:
    ``still``: the longest stand from there on (s, by the truth); ``held``: how long each leg stood held before it was ended."""
    began, counts = [], [None]

    def trouble(now_ns, core):
        permit = core.floor_permit
        if not hasattr(permit, "_was_answer"):
            permit._was_answer = permit._answer

            def answered(curvatures, direction, check_speed):
                out, block = permit._was_answer(curvatures, direction, check_speed)
                got = answer(time.monotonic() - began[0]) if began and core.strict and direction * way > 0 else None
                if got is None or out[0] <= got[0]:
                    return out, block
                limit, reason, more = got
                if more is None:
                    return (limit, reason), None
                at = [way * 2.0, 0.0]
                return (limit, reason), {"blocked": reason, "direction": way, "check": "test", "cells_xy_m": [at], "first_cell_xy_m": at, **more}
            permit._answer = answered
        st = core.host.state
        if st is not None and core.strict and not began:
            counts[0] = st.wheel_count_left if counts[0] is None else counts[0]
            if abs(st.wheel_count_left - counts[0]) * core.assist.rad[0] * 0.127 > at_m:
                began.append(time.monotonic())

    a = _attempt(run, tmp_path / "attempt", goal, trouble=trouble, time_s=300.0, **k)
    recs, ended = a["r"].recs, a["page"]["view"]["ended"]
    legs = json.loads((tmp_path / "attempt" / "goto_drive.json").read_text())["goto"]["goals"][-1]["legs"]
    still, since = 0.0, None
    for t, q in a["truth_path"] if began else ():
        if t < began[0]:
            continue
        if since is None or math.dist(q[:2], since[1][:2]) > 0.02:
            since = (t, q)
        still = max(still, t - since[0])
    small = [rec for rec in recs if rec.get("applied_mps") and abs(rec["applied_mps"]) < 0.02]
    held, last = [], began[0] if began else 0.0
    for x in legs:  # from its start, or from when the way was held, to its end for that
        at = {e["event"]: e["wall"] for e in x["events"]}  # the last of each
        since = max(last, at.get("departed", 0.0), at.get("permit_blocked", 0.0))
        held.append(round(at["stalled"] - since, 1) if "stalled" in at else None)
    why = {"held": held, "began": bool(began), "stops": stood_for(recs), "ended": ended, "still": round(still, 1), "small": len(small), "said": a["said"],
           "truth": a["truth"], "mcu": a["mcu_stops"], "timing": a["timing"],
           "legs": [(x["end"], x["gear"], round(x["progress_m"], 2), x["blocked_way"] is not None, x["short_move"]) for x in legs]}
    print(json.dumps(why, default=str))
    assert began and not {"speed_invalid", "wheel_stalled", "loop_slow"} & set(why["stops"]), why
    assert not a["mcu_stops"] and ended["end"] != "stopped", why
    return why


@pytest.mark.parametrize("for_s", [1.0, 4.0, 12.0, None])
def test_a_permit_too_slow_to_roll_is_waited_out_or_gone_round_and_never_a_fault(run, tmp_path, for_s):  # noqa: F811
    """After 1 m the way ahead is let go at 1.9 cm/s for ``for_s`` (None: from then on): the wheels stand under a duty that
    turns none. Both wheels standing 1.5 s was "encoders that do not read" and a STOP for a person to clear."""
    why = held_drive(run, tmp_path, GOAL_OPEN, 1, lambda t: (SLOW, "occupied", {}) if for_s is None or t < for_s else None, load=STALL)
    ended, legs, said = why["ended"], why["legs"], why["said"]
    if for_s is not None:
        assert ended["end"] == "arrived", why
    else:  # nothing opens ahead again: it looked for other ways, and if none is left it says that the way is
        assert len(legs) > 1 and (ended["end"] == "arrived" or ended["reason"] in ("way_blocked", "no_path")), why
    assert why["small"] >= 40 * min(for_s or 5.0, 5.0), why  # 20 ms each: it was held to that speed so long
    if for_s is None or for_s > 1.0:
        assert ("driving", "near_slow") in said, why  # what the page shows of it
    if for_s is None or for_s > 5.0:
        assert all(said[k + 1][0] != "looking" for k, x in enumerate(said[:-1]) if x[1] == "way_again"), why  # until it drives on
        assert ("looking", "way_again") in said and any(x[0] == "stalled" and x[3] for x in legs), why


GOAL_BACK = (-2.2, 0.0)  # straight behind the start


@pytest.mark.parametrize("what", ["wall behind", "wall behind 12 s", "unseen behind", "unseen ahead", "edge ahead"])
def test_what_no_waiting_opens_is_gone_round_after_five_seconds(run, tmp_path, what):  # noqa: F811
    """Lead 2026-12-25: a wall of the map behind, cells never seen and the grid's edge held a leg for 30 s before another way
    was looked for, a truck that looks broken."""
    way = -1 if "behind" in what else 1
    kind, more = {"wall": ("occupied", {"map_cells": 3}), "unse": ("unknown", {}), "edge": ("edge", {})}[what[:4]]
    for_s = 12.0 if "12 s" in what else math.inf
    why = held_drive(run, tmp_path, GOAL_BACK if way < 0 else GOAL_OPEN, way, lambda t: (0.0, kind, more) if t < for_s else None, at_m=0.6)
    ended = why["ended"]
    assert ended["end"] == "arrived" or for_s == math.inf and ended["reason"] in ("way_blocked", "no_path"), why
    assert len(why["legs"]) > 1 and why["legs"][0][0] == "stalled" and why["legs"][0][3], why
    assert all(x is None or x < (8.0 if leg[2] < 0.1 else 20.0) for x, leg in zip(why["held"], why["legs"])), why
    assert why["held"][0] < 8.0, why
    if ended["end"] == "arrived":
        assert why["still"] < 12.0, why  # 5 s, the look, the plan and the steering
    short = [x for x in why["legs"] if x[4]]
    print("short moves", [x[4] for x in short])


@pytest.mark.parametrize("reason, word, for_s", [("scan_stale", "wait_scans", 0.5), ("scan_stale", "wait_scans", 8.0), ("evidence_stale", "wait_scans", 20.0),
                                                 ("motion_uncovered", "wait_place", 8.0), ("state_delay_over_budget", "wait_state", 8.0)])
def test_what_ends_by_itself_is_waited_for_and_told(run, tmp_path, reason, word, for_s):  # noqa: F811
    why = held_drive(run, tmp_path, GOAL_OPEN, 1, lambda t: (0.0, reason, None) if t < for_s else None)
    assert why["ended"]["end"] == "arrived" and why["still"] < for_s + 6.0, why
    assert not any(x[3] for x in why["legs"]), why  # nothing was in its way
    assert (("driving", word) in why["said"]) == (for_s > 2.0), why


# how the scans are late while the goto client drives: (s they are away, s they come between or before the
# one long time), or how old they come (s), a little more and less
LATE = {"0.2s": (0.2, 1.5), "1s": (1.0, 4.0), "5s": (5.0, 8.0), "edge": 0.17, "edge-heavy": 0.17, "3 min": (180.0, 6.0)}


@pytest.mark.parametrize("how", list(LATE))
def test_scans_that_come_late_hold_the_truck_and_it_goes_on(run, tmp_path, how):  # noqa: F811
    """The round of teleop_20261224_224243: the permit's evidence a cycle or two too old over and over, the start begun anew
    each time, and at last the drive ended for a speed "not measured" of wheels that never got going."""
    began, was = [None], LATE[how]

    def late(core):
        if began[0] is None and core.strict and core.arbiter.armed:
            began[0] = time.monotonic()
        if began[0] is None:
            return 0.0
        if isinstance(was, float):
            return was + 0.06 * math.sin(7.0 * (time.monotonic() - began[0]))
        t = time.monotonic() - began[0]
        away = was[1] <= t < sum(was) if how == "3 min" else t % sum(was) >= was[1]
        return None if away else 0.0

    a = _attempt(run, tmp_path / "attempt", GOAL_OPEN, late=late, time_s=600.0 if how == "3 min" else 300.0,
                 **({"load": STALL, "cruise_mps": 0.1} if how == "edge-heavy" else {}))
    recs, ended = a["r"].recs, a["page"]["view"]["ended"]
    stops = stood_for(recs)
    reasons = [(rec.get("permit") or {}).get("reason") for rec in recs if rec.get("armed")]
    why = {"how": how, "stops": stops, "ended": ended, "reasons": {str(k): reasons.count(k) for k in set(reasons)}, "truth": a["truth"],
           "legs": [leg["end"] for g in a["client"]["goto"]["goals"] for leg in g["legs"]] if "client" in a else None,
           "timing": a["timing"], "mcu": a["mcu_stops"]}
    print(json.dumps(why, default=str))
    assert "loop_slow" not in stops and not a["mcu_stops"], why
    late_n = sum(str(x).split(":")[-1] in ("evidence_stale", "scan_stale") for x in reasons)
    assert how == "0.2s" or late_n > (6000 if how == "3 min" else 40), why  # the permit was shut for it
    assert "speed_invalid" not in stops and "wheel_stalled" not in stops, why
    assert ended["end"] == "arrived", why


@pytest.mark.parametrize("gap", [0.50])
def test_a_way_the_permit_held_is_left_out_of_the_next_plan(run, tmp_path, monkeypatch, gap):  # noqa: F811
    """docs/plans/2026-12-22-goto-blocked-way.md: a corner ``gap`` ahead of the nose and beside it, the goal 1 m behind facing
    back. The plan passes the corner, the permit does not let it; it was planned the same way three times (UBAI
    1165627: 0.50 m failed, 0.60 m took 285 s). Planned on 25 deg of steering, as then: on the 30 deg since #1118 the way
    backs off first and passes no corner, so nothing is held (UBAI 1170077, and 1170469 at 0.45, 0.50 and 0.55 m)."""
    corner = (1.29 + gap, 1.69 + gap, -1.0, -0.40)
    monkeypatch.setattr(sys.modules[__name__], "BLOCKS", [*BLOCKS, corner])
    a = _attempt(run, tmp_path / "attempt", (-0.9, 0.0), yaw=math.pi, q_max_deg=25.0)
    goals = a["client"]["goto"]["goals"]
    if not goals:
        (tmp_path / "why.json").write_text(json.dumps({"end": None, "client_out": str(a["client_out"]), "page": a["page"],
                                                       "client": a["client"], "events": a["goto_events"]}, default=str))
    assert goals, (a["client_out"], a["goto_events"])
    goal = goals[-1]
    legs = [{k: leg.get(k) for k in ("end", "gear", "blocked_way", "progress_m", "length_m")} for leg in goal["legs"]]
    why = {"end": goal["end"], "reason": goal["reason"], "legs": legs, "s": goal["ended_s"] - goal["began_s"], "truth": a["truth"],
           "start": a["trail"][0]["pose"] if a["trail"] else None}  # the truck may stand up to 0.14 m on when it is asked
    print(json.dumps(why))
    (tmp_path / "why.json").write_text(json.dumps({**why, "goal": goal, "timing": a["timing"]}, default=str))
    (tmp_path / "trail.json").write_text(json.dumps(a["trail"], default=str))
    assert goal["end"] == "arrived" and not a["mcu_stops"], why
    assert _touched(a["truth_path"]) is None
    x, y, yaw = a["truth"]
    assert math.hypot(x + 0.9, y) <= 0.15 and abs(math.remainder(yaw - math.pi, math.tau)) <= math.radians(8.0), why
    # it was held ahead, and the next leg began the other way: without either this run said nothing of the change
    assert legs[0]["blocked_way"] and legs[0]["blocked_way"][3] == 1 and legs[1]["gear"] == -1, why


def _inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2])


def _arrived_by_the_truth(a: dict, tmp_path) -> dict:
    """What every drive must have done, its place lost sight of or not; the client's own record of it."""
    got = a["client"].get("goto") or {}
    goals, looks, live = got.get("goals") or [], got.get("looks") or [], got.get("live") or []
    slim = [{k: v for k, v in q.items() if k != "scans_mm"} for q in looks]
    (tmp_path / "why.json").write_text(json.dumps({
        "page": a["page"], "goals": goals, "looks": slim, "live": live, "warnings": got.get("warnings"), "events": a["goto_events"],
        "mcu": a["mcu_stops"], "timing": a["timing"], "truth": a["truth"], "client_out": str(a["client_out"])}, default=str))
    said = [(q["where"], q["status"], q.get("reason"), q.get("seed"), q.get("pose")) for q in slim]
    print(json.dumps({"looks": said, "live": [q["taken"] for q in live], "truth": a["truth"], "timing": a["timing"],
                      "ends": [(g["end"], g["reason"], [leg["end"] for leg in g["legs"]]) for g in goals]}))
    assert "loop_slow" not in stood_for(a["r"].recs), a["timing"]
    assert not a["mcu_stops"], (a["mcu_stops"], a["timing"])
    assert goals and goals[-1]["end"] == "arrived", (said, a["page"].get("view"))
    assert _touched(a["truth_path"]) is None, _touched(a["truth_path"])
    x, y, _ = a["truth"]
    target = goals[-1]["target"]
    assert math.hypot(x - target[0], y - target[1]) <= 0.15, (a["truth"], target)
    snap = (a["page"].get("snap") or {}).get("pose")
    assert snap is not None and math.dist(snap[:2], target[:2]) <= 1e-3, (snap, target)  # the place the screen showed
    cfg = a["r"].b.scan_permit.fb_cfg
    for q in slim:  # no standing look said a place the truck was not at
        if q["status"] == "accepted":
            t = a["truth_at"](q["wall"])
            assert math.dist(q["pose"][:2], t[:2]) <= cfg.m0_m, (q, t)
            assert abs(math.remainder(q["pose"][2] - t[2], math.tau)) <= cfg.theta0_rad, (q, t)
    used = [(math.dist(q["used"][:2], t[:2]), abs(math.degrees(math.remainder(q["used"][2] - t[2], math.tau))))
            for q in live if q["taken"] == "yes" for t in [a["truth_at"](q["stamp_s"])]]
    print(json.dumps({"driven_by_off": [round(max(v), 3) for v in zip(*used, strict=True)], "taken": len(used)}))
    assert used and max(d for d, _ in used) <= 0.08 and max(t for _, t in used) <= 2.0, used  # what it drove by
    for q in live:
        if q["taken"] == "yes":
            t = a["truth_at"](q["stamp_s"])
            assert math.dist(q["rear"][:2], t[:2]) <= 0.05 and abs(math.remainder(q["rear"][2] - t[2], math.tau)) <= math.radians(1.0), (q, t)
    return got


@pytest.mark.parametrize("turned_more", [0.03, -0.03])
def test_wheels_that_say_another_way_do_not_lose_the_truck(run, tmp_path, monkeypatch, turned_more):  # noqa: F811
    """2026-12-22 on the truck: after 8.2 m the wheels' place was 0.55 m and 9.3 deg off, every match on the way within
    0.1 m of the walls was thrown away for being that far from it, and the goal ended lost. The boxes beside the way are
    left out: the permit holds the truck between them, whatever it knows of its place."""
    monkeypatch.setattr(sys.modules[__name__], "BLOCKS", FAR_BLOCKS)
    a = _attempt(run, tmp_path / "attempt", GOAL_FAR, wheel_err=(1.03, turned_more, True))
    got = _arrived_by_the_truth(a, tmp_path)
    ok = [q for q in got["looks"] if q["status"] == "accepted"]
    wheels = compose(compose(ok[0]["pose"], _inverse(ok[0]["wheel"][:3])), ok[-1]["wheel"][:3])
    off, turn = math.dist(wheels[:2], a["truth"][:2]), abs(math.remainder(wheels[2] - a["truth"][2], math.tau))
    print(json.dumps({"wheels_off_m": round(off, 3), "wheels_off_deg": round(math.degrees(turn), 2)}))
    assert off >= 0.55 and turn >= math.radians(9.3), (off, math.degrees(turn))  # the case was as bad as the truck's


def test_a_truck_put_down_elsewhere_finds_itself_and_drives(run, tmp_path):  # noqa: F811
    """2026-12-22: the truck moved by hand, its place was looked for only where it had been."""
    a = _attempt(run, tmp_path / "attempt", GOAL_OPEN, carried=(-1.6, -1.4, 0.9))
    _arrived_by_the_truth(a, tmp_path)


def test_a_truck_another_program_moved_back_and_forth_goes_on_from_where_it_is(run, tmp_path):  # noqa: F811
    """The pallet round (lead 2026-12-23): another program holds the lease and rolls 4-14 m to align and insert, on the
    wheels' count alone; the carry that follows began from a place 0.1 rad and more out, and could end lost."""
    a = _attempt(run, tmp_path / "attempt", GOAL_OPEN, wheel_err=(1.03, 0.035, True), roll_m=6.0)
    got = _arrived_by_the_truth(a, tmp_path)
    roll = a["page"]["roll"]
    assert roll["way_m"] >= 6.0, roll
    began = a["client"]["goto"]["goals"][-1]["began_s"]
    before = [q for q in got["looks"] if q["wall"] < began]
    ok = [q for q in before if q["status"] == "accepted"]
    print(json.dumps({"looks": [(q["where"], q["status"], q.get("reason"), q.get("corrected_m")) for q in got["looks"]]}))
    assert ok[-1]["where"] == "moved" and ok[-1]["wheel"][4] >= 6.0, ok[-1]  # seen before the goal was planned
    wheels = compose(compose(ok[0]["pose"], _inverse(ok[0]["wheel"][:3])), ok[-1]["wheel"][:3])
    assert abs(math.remainder(wheels[2] - ok[-1]["pose"][2], math.tau)) >= math.radians(8.0), wheels  # theirs was out


def test_a_disarm_while_it_stands_and_looks_is_armed_again_by_itself(run, tmp_path):  # noqa: F811
    """Keep-going audit A2: the authorization lost once while the truck stands before its leg, and nobody armed it again
    -- 20 s later the goal ended ``teleop_not_entered``."""
    lost = []

    def trouble(now_ns, core):
        a = core.arbiter
        if not lost and core.strict and a.armed:  # the client's own arm (the page armed before it): it looks now
            a._preempt(now_ns / 1e9, "stale_frame")
            lost.append(now_ns)

    a = _attempt(run, tmp_path / "attempt", GOAL_OPEN, trouble=trouble)
    _arrived_by_the_truth(a, tmp_path)
    armed = [(round(e["t"] - lost[0] / 1e9, 2), e["event"], e.get("reason")) for e in a["r"].b.core.arbiter.events
             if e["event"] in ("arm", "disarm", "latch_released")]
    print(json.dumps({"armed": armed}))
    after = [e for e in armed if e[0] >= 0.0]
    assert [e[1] for e in after[:3]] == ["disarm", "latch_released", "arm"] and after[2][0] < 20.0, armed
    moved = next(t for t, q in a["truth_path"] if t > lost[0] / 1e9 and math.dist(q[:2], a["truth_at"](lost[0] / 1e9)[:2]) > 0.02)
    assert moved - lost[0] / 1e9 > after[2][0], (moved, armed)  # it was lost, and armed again, before the leg began


def test_the_board_unheard_on_the_way_twice_and_the_truck_goes_on_to_the_goal(run, tmp_path):  # noqa: F811
    """User 2026-12-24: the board stops the truck for want of commands (the firmware's own timeout), the link comes
    back and the drive goes on; nobody presses. First only the commands are lost, 0.5 s; then both ways, 14 s -- over
    the 10 s after which a truck not seen standing was a stop that failed, and feedback missing the leg's end."""
    cuts, was = [{"at": 0.6, "s": 0.5, "both": False}, {"at": 1.4, "s": 14.0, "both": True}], {}

    def trouble(now_ns, core):
        h = core.host
        if not was:
            was.update(next=h.next_frame, read=h.on_bytes, x=None)
        cut = next((c for c in cuts if "end" not in c), None)
        if cut is None:
            return
        if "from" not in cut:
            if core.strict and core.arbiter.armed and core.reading is not None and core.reading.speed.valid:
                was["way"] = was.get("way", 0.0) + abs(core.reading.speed.signed_mps) * 0.02
                if was["way"] >= cut["at"]:
                    cut["from"] = now_ns / 1e9
                    h.next_frame = lambda _now: None
                    if cut["both"]:
                        h.on_bytes = lambda _data, _now: []
        elif now_ns / 1e9 - cut["from"] >= cut["s"]:
            cut["end"], h.next_frame, h.on_bytes = now_ns / 1e9, was["next"], was["read"]

    a = _attempt(run, tmp_path / "attempt", GOAL_OPEN, trouble=trouble)
    recs = a["r"].recs
    told = {"cuts": cuts, "ended": (a["page"].get("view") or {}).get("ended"), "truth": a["truth"],
            "pauses": [(round(x["now_ns"] / 1e9 - cuts[0]["from"], 2), x["pause"]) for x in recs if x.get("pause")],
            "resumed": [(round(x["now_ns"] / 1e9 - cuts[0]["from"], 2), x["resumed"]) for x in recs if x.get("resumed")],
            "stops": [x["stop"] for x in recs if x.get("stop")]}
    print(json.dumps(told, default=str))
    assert all("end" in c for c in cuts) and not told["stops"], told
    assert "mcu_stopping" in [p[1] for p in told["pauses"]], told
    for c, until in zip(cuts, (cuts[1]["from"], math.inf), strict=True):  # each: stood for, armed again, then on its way
        paused = next(x["now_ns"] / 1e9 for x in recs if x.get("pause") and x["now_ns"] / 1e9 >= c["from"])
        again = next(x["now_ns"] / 1e9 for x in recs if x.get("resumed") and x["now_ns"] / 1e9 > paused)
        assert c["from"] <= paused < c["end"] and c["end"] - 0.1 <= again < min(until, c["end"] + 15.0), (c, paused, again, told)
        # the board's own deadline (0.15 s) and the wheels' run-out, then nothing until it is armed again
        stood = [q[:2] for t, q in a["truth_path"] if paused + 0.4 <= t <= again]
        assert len(stood) > 3 and max(math.dist(stood[0], q) for q in stood) <= 0.01, (c, stood[0], len(stood))
        went = [t for t, q in a["truth_path"] if again < t < until and math.dist(stood[-1], q[:2]) > 0.02]
        assert went, (c, again)
    assert told["ended"] and told["ended"]["end"] == "arrived", told
    snap = a["page"]["snap"]["pose"]
    assert math.hypot(a["truth"][0] - snap[0], a["truth"][1] - snap[1]) <= 0.15, told
    assert _touched(a["truth_path"]) is None, told


@pytest.mark.parametrize("held_s", [0.06, 0.3, 1.5])
def test_the_board_held_up_on_the_way_and_the_truck_goes_on_to_the_goal(run, tmp_path, held_s):  # noqa: F811
    """The board itself late on the way: it stops for want of commands and tells a gap of its encoders for a second. The
    wheels stayed ``missing`` after that, so the truck never read as standing: the goal stood 315 s and failed without
    the page being told (UBAI 1173400, 2026-12-24)."""
    made, was = [], {"way": 0.0}

    def kept(*args, **kw):
        made.append(run(*args, **kw))
        return made[-1]

    def trouble(now_ns, core):
        if "from" not in was:
            if core.strict and core.arbiter.armed and core.reading is not None and core.reading.speed.valid:
                was["way"] += abs(core.reading.speed.signed_mps) * 0.02
                if was["way"] >= 0.6:
                    was["from"] = now_ns / 1e9
                    made[0].model.proc.send_signal(signal.SIGSTOP)
        elif "end" not in was and now_ns / 1e9 - was["from"] >= held_s:
            was["end"] = now_ns / 1e9
            made[0].model.proc.send_signal(signal.SIGCONT)

    try:
        a = _attempt(kept, tmp_path / "attempt", GOAL_OPEN, trouble=trouble)
    finally:
        made[0].model.proc.send_signal(signal.SIGCONT)
    recs, ended = a["r"].recs, (a["page"].get("view") or {}).get("ended")
    faults = sorted({f for x in recs if x["now_ns"] / 1e9 >= was["from"] for f in x.get("faults") or []}, key=str)
    path = [(t, q[:2]) for t, q in a["truth_path"] if t >= was["from"]]
    on = next((t for t, q in path if t > was["end"] + 0.5 and math.dist(q, a["truth_at"](was["end"] + 0.5)[:2]) > 0.02), None)
    told = {"held": was, "on_after_s": None if on is None else round(on - was["end"], 2), "ended": ended, "truth": a["truth"], "faults": faults,
            "stops": a["mcu_stops"], "legs": [g["end"] for g in a["client"]["goto"]["goals"][0]["legs"]]}
    print("HELD " + json.dumps(told, default=str))
    assert on is not None and on - was["end"] < 25.0, told
    assert ended and ended["end"] == "arrived", told
    assert _touched(a["truth_path"]) is None, told


@pytest.mark.parametrize("held_s", [0.6, 1.3, 4.0])
def test_the_goto_client_held_up_on_the_way_goes_on_to_the_same_goal(run, tmp_path, held_s):  # noqa: F811
    """Its process late: past 1 s its lease is gone, the truck stands, and the goal ended as "driving" -- a round ended with it. It takes
    the truck again by itself; the page presses nothing."""
    made, was = [], {"way": 0.0}

    def kept(*args, **kw):
        made.append(run(*args, **kw))
        return made[-1]

    def trouble(now_ns, core):
        if "from" not in was:
            if core.strict and core.arbiter.armed and core.reading is not None and core.reading.speed.valid:
                was["way"] += abs(core.reading.speed.signed_mps) * 0.02
                if was["way"] >= 0.6:
                    was["from"] = now_ns / 1e9
                    made[0].goto_client.send_signal(signal.SIGSTOP)
        elif "end" not in was and now_ns / 1e9 - was["from"] >= held_s:
            was["end"] = now_ns / 1e9
            made[0].goto_client.send_signal(signal.SIGCONT)

    a = _attempt(kept, tmp_path / "attempt", GOAL_OPEN, trouble=trouble)
    ended = (a["page"].get("view") or {}).get("ended")
    late = [e for e in a["goto_events"] if e.get("event") == "client_late"]
    path = [(t, q[:2]) for t, q in a["truth_path"] if t >= was["from"]]
    on = next((t for t, q in path if t > was["end"] and math.dist(q, a["truth_at"](was["end"])[:2]) > 0.02), None)
    told = {"held_s": held_s, "late": len(late), "on_after_s": None if on is None else round(on - was["end"], 2), "ended": ended, "truth": a["truth"],
            "goals": [(g["end"], g["reason"]) for g in a["client"]["goto"]["goals"]]}
    print("LATE " + json.dumps(told, default=str))
    assert len(late) == (1 if held_s > 1.0 else 0), told
    assert on is not None and ended and ended["end"] == "arrived", told
    assert _touched(a["truth_path"]) is None, told


def test_a_platform_drawn_beside_the_way_is_gone_round_though_no_scan_shows_it(run, tmp_path):  # noqa: F811
    """User 2026-12-24: lower than the LiDAR. The straight way to the goal goes 6 cm over its edge, forks and body alike."""
    x, y, depth, width = 2.6, 0.70, 0.5, 0.8  # y from 0.30 on; the body's side is at 0.36
    a = _attempt(run, tmp_path / "attempt", GOAL_OPEN,
                 platforms=[{"id": "p1", "pose": [x, y, 0.0], "depth_m": depth, "width_m": width, "surface_m": 0.12}])
    _arrived_by_the_truth(a, tmp_path)
    drawn = [(x - depth / 2, x + depth / 2, y - width / 2, y + width / 2)]
    assert _touched([(0.0, (v, 0.0, 0.0)) for v in np.linspace(0.0, GOAL_OPEN[0], 100)], drawn) is not None
    assert _touched(a["truth_path"], drawn) is None, _touched(a["truth_path"], drawn)
    assert (a["page"]["view"]["localize"] or {})["platforms"] == [[x, y, 0.0, depth, width, 0.12]]  # the pallet tools are told


def test_the_page_unheard_twice_on_the_way_and_the_truck_goes_on_to_the_same_goal(run, tmp_path):  # noqa: F811
    """Lead 2026-12-24: the pressing page's watch lost for 3 s -- it goes on by itself; for 14 s -- the page back does
    not start it, [이어 가기] does (pressed here 2 s after the page is back). The goal is never pressed again."""
    cuts, was = [{"at": 0.6, "s": 3.0}, {"at": 1.4, "s": 14.0, "press": 2.0}], {"way": 0.0}

    def trouble(now_ns, core):
        ab, now = core.arbiter, now_ns / 1e9
        if ab.goto_watch is None:
            return
        cut = next((c for c in cuts if "end" not in c or ("press" in c and "pressed" not in c)), None)
        if cut is None:
            return
        if "from" not in cut:
            if core.strict and ab.armed and core.reading is not None and core.reading.speed.valid:
                was["way"] += abs(core.reading.speed.signed_mps) * 0.02
                if was["way"] >= cut["at"]:
                    cut["from"], was["watch"], was["goal"] = now, ab.goto_watch, None

                    def unheard(client_id, msg, _now):
                        was["page"], was["goal"] = client_id, msg["goal_id"]

                    ab.goto_watch = unheard
        elif "end" not in cut:
            if now - cut["from"] >= cut["s"]:
                cut["end"], ab.goto_watch = now, was["watch"]
        elif now - cut["end"] >= cut["press"]:
            cut["pressed"] = now
            ab.goto_watch(was["page"], {"goal_id": was["goal"], "resume": True}, now)

    a = _attempt(run, tmp_path / "attempt", GOAL_OPEN, trouble=trouble)
    recs = a["r"].recs
    told = {"cuts": cuts, "ended": (a["page"].get("view") or {}).get("ended"), "truth": a["truth"], "stood_for": stood_for(recs),
            "resumed": [x["resumed"] for x in recs if x.get("resumed")], "mcu": a["mcu_stops"]}
    print(json.dumps(told, default=str))
    assert told["stood_for"] == ["goto_watch_lost"] * 2 and not a["mcu_stops"], told
    for c, free in zip(cuts, (cuts[0]["end"], cuts[1]["pressed"]), strict=True):
        again = next(x["now_ns"] / 1e9 for x in recs if x.get("resumed") and x["now_ns"] / 1e9 > c["from"])
        assert free <= again < free + 12.0, (c, again, told)
        stood = [q[:2] for t, q in a["truth_path"] if c["from"] + 1.0 + 1.5 <= t <= again]
        assert len(stood) > 3 and max(math.dist(stood[0], q) for q in stood) <= 0.01, (c, len(stood))
    assert told["ended"] and told["ended"]["end"] == "arrived", told
    snap = a["page"]["snap"]["pose"]
    assert math.hypot(a["truth"][0] - snap[0], a["truth"][1] - snap[1]) <= 0.15, told
    assert _touched(a["truth_path"]) is None, told


def test_demo_in_a_browser(run, tmp_path):  # noqa: F811
    """PR-F's recording: only with GOTO_DEMO_DIR set (a person or a driven browser clicks on the served page)."""
    import pytest

    out = os.environ.get("GOTO_DEMO_DIR")
    if not out:
        pytest.skip("the demo runs only with GOTO_DEMO_DIR")
    a = _attempt(run, tmp_path / "demo", browser=Path(out))
    goals = (a["client"].get("goto") or {}).get("goals") or []
    x, y, yaw = a["truth"]
    summary = {"truth_end": [x, y, yaw], "goals": goals, "events": a["goto_events"], "strict": a["strict"],
               "mcu_stops": a["mcu_stops"], "timing": a["timing"],
               "client_out": a["client_out"].decode("utf-8", "replace"), "gc": a["gc"]}
    recs = a["r"].recs
    first_stop = next((i for i, rec in enumerate(recs) if rec.get("mcu_mode") == "STOPPING" or rec.get("stop")), None)
    keep = ("cycle_gap_ms", "teleop_age_ms", "teleop_left_ms", "teleop_client", "stop", "disarm", "phase", "refused",
            "teleop_refused", "arm", "mcu_mode", "events")
    if first_stop is not None:  # the records before the first stop: why the commands ran out (the demo's own runs)
        summary["before_stop"] = [{k: rec.get(k) for k in keep if rec.get(k) is not None}
                                  for rec in recs[max(0, first_stop - 60):first_stop + 3]]
        summary["rec_keys"] = sorted(recs[first_stop].keys())
    if goals and goals[-1].get("target"):
        g = goals[-1]["target"]  # the snapped goal the client drove to
        summary["truth_error_m"] = math.hypot(x - g[0], y - g[1])
    (Path(out) / "summary.json").write_text(json.dumps(summary, indent=1, default=str))
    print(json.dumps({k: summary.get(k) for k in ("truth_end", "truth_error_m")}))
