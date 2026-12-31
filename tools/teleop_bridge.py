#!/usr/bin/env python3
"""S6 console teleop bridge (docs/design/2026-11-12-teleop-bridge.md): the operator console -> the arbiter -> the
encoder speed cap -> McuLinkHost, on a real MCU over a serial link, outside the Isaac live runtime.

The floor permission is the A2M12 scan permit (bring-up 7b, ``--scan-socket``;
docs/design/2026-11-16-bridge-scan-permit.md). Without a scan source it is 0 (``no_scan``): a ``--no-degrade`` session
does not turn the wheels and the console says why, while DEGRADE (below) gives the operator's duty cap instead
(``--synthetic-permit``: the rehearsal's model-only permission). The lease, STOP, re-arm, the MCU ARM/DISARM and the
zero DRIVEs hold either way. The operator states nothing at start (lead assignment 2026-12-07; design 7 as changed):
the bridge takes empty forks out of any pocket with the lift low, shows that on the console as what to look at before
driving and writes it into the record header as assumed; it reads the recovery record itself and warns, shows and
records an open or unreadable one without refusing. The old statement flags (``--empty-forks --forks-clear
--lift-low --no-open-recovery``) are still taken and change nothing.

usage: teleop_bridge.py --device D [--baud B] [--port 8765] [--host 127.0.0.1] [--web-root console/web]
                        [--record run.jsonl [--markers]] [--duration-s S] [--no-degrade] [--duty-cap C]

DEGRADE by default (docs/plans/2026-12-04-teleop-degraded-parts.md): a missing or invalid part (a KTH, an MT, the
lidar) takes away only what rests on it -- the wheels run open loop under the operator's duty cap (console-editable,
default 0.30), the steering without its KTH is held straight, an unjudgeable lidar gives the cap instead of 0.
``--no-degrade`` keeps the session as before (every part required); a survey and a ``--profile`` session always
drive that way.

The record (docs/design/2026-11-14-teleop-record-state-markers-clock.md): a header line, every STATE the host took
(``{"t": "state", "host_ns", "read_ns", ...}``, the bring-up record's row), every cycle's row as before (no ``t``),
``--markers`` lines (Enter on the terminal: ``{"t": "marker", "host_ns", "index", "label"}``) and a footer with the
dropped and failed writes. A new path only: an existing file is refused.
"""

from __future__ import annotations

import argparse
import dataclasses
import gc
import hashlib
import itertools
import math
import json
import os
import secrets
import sys
import threading
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO))  # console/
sys.path.insert(0, str(Path(__file__).resolve().parent))

from console.live.server import LiveServer, MediaStore  # noqa: E402
from forklift_core.hostclock import NAME as LINK_CLOCK, PairClock, mono_budget_s, mono_ns
from forklift_core.live import drive_profile as dprof  # noqa: E402
from forklift_core.live import model_peer  # noqa: E402
from forklift_core.live import real_teleop as rt  # noqa: E402
from forklift_core.live import recovery_record  # noqa: E402
from forklift_core.live import stop_why  # noqa: E402
from forklift_core.live.goto_session import GotoSession  # noqa: E402
from forklift_core.live.hand_back import HandBack  # noqa: E402
from forklift_core.live.handover_gate import HandoverGate, disarm_answered, write_close_verdict  # noqa: E402
from forklift_core.live.teleop_parts import load_parts  # noqa: E402
from forklift_core.live.teleop_lift import (  # noqa: E402
    multiturn_board, open_press_board, teleop_lift_ends, teleop_lift_lower_calibration,
)
from forklift_core.mcu_link.battery import battery_view, load_battery_scale  # noqa: E402
from forklift_core.live.executor_lock import DeviceBusy  # noqa: E402
from forklift_core.live.synthetic import SyntheticRefused, bench_opener, device_identity, writer_marker  # noqa: E402
from forklift_core.live.link import Channels, Link  # noqa: E402
from forklift_core.mcu_link.build_policy import Client  # noqa: E402
from forklift_core.mcu_link.messages import McuState, Mode, RejectReason  # noqa: E402
from forklift_core.plant.bringup import Sample  # noqa: E402
from forklift_core.plant.kinematics import RealKinematics, teleop_limit_overrides  # noqa: E402
from forklift_core.plant.mcu_host import HostConfig, McuLinkHost  # noqa: E402
from forklift_core.plant.lift_timed import LiftPress, parse_lift_press  # noqa: E402
from forklift_core.plant.markers import marker_input_state, marker_reader  # noqa: E402
from forklift_core.plant.port import RealPlantPort  # noqa: E402
from forklift_core.plant.record_rows import state_row  # noqa: E402
from forklift_core.plant.record_sync import FSYNC_EVERY_S, KeptFrozen  # noqa: E402
from forklift_core.plant.record_writer import InlineRecord, RecordWriter, host_boot_id  # noqa: E402
from forklift_core.plant.real_vehicle import (  # noqa: E402
    chassis_model_path,
    load_real_vehicle,
    real_vehicle_from_mapping,
)
from forklift_core.safety.real_watch import SafetyWatch, load_watch_config  # noqa: E402
from forklift_core.safety.arbiter import PARTS_LEASED, Arbiter, ArbiterConfig  # noqa: E402
from forklift_core.safety.state import state_message  # noqa: E402
from forklift_core.sensors import camera_owner_cfg as coc  # noqa: E402
from forklift_core.safety.teleop_drive import TeleopLimits  # noqa: E402
from real_mcu_link import run_all, _BAUDS, ReconnectingLink, open_raw  # noqa: E402

CYCLE_S = 0.02
# the teleop command's age bound on the real truck (user 2026-12-08: 0.30 s expired on Wi-Fi bunching, COMMAND_TIMEOUT
# every few seconds; record teleop_19700101_090110_3559): after the link stops, the truck may drive up to this long.
# The arbiter's own default (design 5.4) stays for the simulated consoles.
EXPLORED_STAND_S = 2.0  # --survey-finish: the stand before the record ends, as the page counts before [조사 끝]
COMMAND_MAX_AGE_S = 1.0

NO_STATE_HINT_S = 2.0  # no STATE this long: tell the operator (no automatic USB reset, lead 2026-11-12)
HAND_SURVEY_NOTE = "장애물 판정은 표시만 · 멈추지 않음(사람 판단)"
EXPLORE_UNSEEN_NOTE = "라이다가 못 본 곳은 막지 않습니다. 옆에서 지켜봐 주세요"
NO_STATE_HINT = "MCU STATE 없음 — USB 가 멈췄으면 주 전원을 재투입하세요(자동 리셋 없음)"
# the clock rate check out of range (RATE_OUT): on 2026-12-08 the cause was the Jetson's own CLOCK_MONOTONIC, slewed by
# systemd-timesyncd for minutes after its first sync, not the MCU's crystal. The verdict is unchanged; only the advice.
RATE_OUT_NOTE = ("시계 속도 확인이 범위 밖입니다 — Jetson 시계 보정(NTP) 중일 수 있습니다. 몇 분 뒤 콘솔을 재시작하세요"
                 "(이 세션에서는 무장할 수 없음, 그래도 반복되면 보고)")
# D5 (docs/design/2026-11-15-d5-link-gap-mcu-time.md): freshness by MCU-time gap, 150 ms host cap = the DRIVE cap
HOST_CFG = HostConfig(state_max_age_s=0.05, cap_ms=150, arm_timeout_s=0.5, zero_valid_ms=100, outbox_max=16,
                      gap_clock="mcu", host_gap_max_s=0.15)


class LateFreshness:
    """The host is made before the bridge core whose delay bound and rate guard it reads (D5 3.3a): the core is
    bound once it exists."""

    def __init__(self) -> None:
        self.target = None
        self.on_lost = None  # f-2: told at the host's disconnect, before the next connection's first STATE

    def delay_s(self, state, rx_ns):
        return None if self.target is None else self.target.delay_s(state, rx_ns)

    def delay_terms(self, state, rx_ns):
        return None if self.target is None else self.target.delay_terms(state, rx_ns)

    def rate_verified(self):
        return self.target is not None and self.target.rate_verified()

    def rate_bound(self):
        return rt.RATE_RHO_MAX if self.target is None else self.target.rate_bound()

    def on_disconnect(self):
        if self.target is not None:
            self.target.on_disconnect()
        if self.on_lost is not None:
            self.on_lost()


def no_scan(curvatures, direction, check_speed):
    """Bring-up 6's floor permission: no scan source, nothing allowed (design 8). Bring-up 7 replaces it."""
    return 0.0, "no_scan"


class SyntheticPermit:
    """The rehearsal's model-only floor permission (docs/design/2026-11-15-arrival-day-rehearsal.md 2.3): open while
    the model-peer check passes on the device -- the full check (with its scan of other processes) once at start, in
    ``main``; here, every call, the path's device, and every ``recheck_s`` the cheap ``model_alive_refusal`` (the
    full scan in the 20 ms loop stalled it past the STATE age gate) -- and closed for good once one fails. Never on a real device: a USB CDC or
    UART link fails the check's first condition before this is ever built."""

    def __init__(self, device: str, bench: dict, *, recheck_s: float = 1.0, clock=time.monotonic_ns,
                 check=model_peer.model_alive_refusal) -> None:
        self.device, self.bench, self.recheck_ns, self.clock, self.check = device, bench, int(recheck_s * 1e9), clock, check
        self.lost: str | None = None
        self.next_ns = 0

    def __call__(self, curvatures, direction, check_speed):
        if self.lost is None:
            # every call: the path still names the bench's pty -- a reopen onto another device (a link the
            # ReconnectingLink just re-established) closes the permit in the same cycle (Codex impl review P1)
            try:
                if os.stat(self.device).st_rdev != self.bench.get("pts_rdev"):
                    self.lost = "device_changed"
            except OSError:
                self.lost = "no_device"
        if self.lost is None:
            now = self.clock()
            if now >= self.next_ns:
                why = self.check(self.device, self.bench)
                if why is not None:
                    self.lost = why
                self.next_ns = now + self.recheck_ns
        if self.lost is not None:
            return 0.0, "synthetic_permit_lost"
        return 1.0, "synthetic_permit"


def json_finite(value):
    """``value`` with every non-finite float (NaN, +-inf, numpy's included) replaced by None, recursively through
    dicts, lists and tuples; anything else unchanged."""
    if isinstance(value, dict):
        return {k: json_finite(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [json_finite(v) for v in value]
    if isinstance(value, float) and not math.isfinite(value):
        return None
    if type(value).__module__ == "numpy" and hasattr(value, "item"):
        item = value.item()
        return None if isinstance(item, float) and not math.isfinite(item) else item
    return value


# teleop console (a): what the console may subscribe to when the session has a scan permit -- the scan as the
# A2M12 delivers it (~10 Hz), the local grid at most 1 Hz (tools/teleop_media.py)
SCAN_MEDIA = {"scan": {"max_hz": 10}, "grid": {"max_hz": 1}}
SCAN_RANGE_MAX_M = 12.0  # the A2M12's catalogue range: the console's scan frame field, display only
DISPLAY_LABEL = {"scan_grid": "스캔·격자", "camera_rgb": "카메라",  # the operator's note per display name
                 "site_map": "현장 지도",  # (c): off, the console stays on the local map
                 "camera_depth": "깊이"}  # (d)
CAMERA_MAX_HZ = 10  # teleop console (b): the picture about 10 a second (tools/teleop_camera.PERIOD_S)


# Teleop console (e) design 2a (docs/plans/2026-12-07-teleop-video-mode.md): what video_max_age_s must leave after
# the camera's delay bound -- one frame interval at the published rate, the publish wait, the display and the
# command's return trip. An engineering value (Codex plan r2 P2-2), not a measurement.
VIDEO_DRIVE_ROOM_S = 0.25
VIDEO_OFF_UNMEASURED = "영상 조종 꺼짐(카메라 지연 미측정) — 컬러 보기만"


def video_switch(display_attached: bool, owner, profile_sha: str | None,
                 video_max_age_s: float, approvable: bool = True) -> tuple[float | None, str | None]:
    """Teleop console (e) design 2: the one video switch, computed once at start. ``(bound_s, None)`` when video
    teleop is on -- a camera display is attached, config/real/camera_owner.yaml's colour delay bound is set with its
    basis (the file's own check pairs the two), applies to the opened profile's ``profile_sha256`` and leaves
    ``VIDEO_DRIVE_ROOM_S`` to drive; otherwise ``(None, the console's and the launch log's reason)``."""
    if not display_attached:
        return None, "영상 조종 꺼짐(카메라 화면 없음)"
    if not approvable:
        # the opened capture's fingerprint names an unknown SDK, host, image or device: no bound can apply to it
        # (the owner's ring is diagnostic then too; Codex impl r1 P2-2)
        return None, "영상 조종 꺼짐(카메라 지문 미확인) — 컬러 보기만"
    bound_ns = None if profile_sha is None else coc.color_bound_ns(owner, profile_sha)
    if bound_ns is None:
        return None, VIDEO_OFF_UNMEASURED
    bound_s = bound_ns / 1e9
    if bound_s > video_max_age_s - VIDEO_DRIVE_ROOM_S + 1e-9:
        return None, f"영상 조종 꺼짐(카메라 지연 {bound_s:.2f} s, 조종 여유 부족) — 컬러 보기만"
    return bound_s, None


def welcome(epoch: int, *, scan: bool = False, camera: dict | None = None,
            video_off: str | None = VIDEO_OFF_UNMEASURED, lift: bool = False) -> dict:
    """``scan``: the session has a scan permit, so the console gets the scan and the grid (and the chassis outline
    to draw the truck on them); without it the media stay empty as before. ``camera`` (teleop console (b)): the
    D435i opened for the picture -- ``{"width": <sent width>, "model": <camera_model or None>}``; only then is
    camera_rgb declared (and the camera_model, display only, when the mount was read). ``video_off`` (teleop console
    (e) design 2): why video teleop is off, None when it is on -- the page and the arbiter read the same switch."""
    media = dict(SCAN_MEDIA) if scan else {}
    if camera is not None and camera.get("rgb", True):  # #27: not when the colour stayed silent after a reset
        media["camera_rgb"] = {"max_hz": CAMERA_MAX_HZ, "max_width": int(camera["width"])}
    caps = {"control": True, "mission": False, "teleop_direct": True, "teleop_video": video_off is None,
            "lift": bool(lift),  # the real truck's R1/L1: DEGRADE sessions only (hardware-day review item 6)
            "recovery_actions": [], "sim_reset": False,
            "feedback": {"rear_axle_speed": True, "steering": True, "lift_height": True, "load_state": False},
            "media": media, "provisional_limits": True}
    if camera is not None and camera.get("depth"):
        import teleop_depth  # teleop console (d): declared only for a depth display that started

        media["camera_depth"] = {"max_hz": teleop_depth.MAX_HZ, "range_m": list(teleop_depth.RANGE_M),
                                 "colours": [list(c) for c in teleop_depth.STOPS]}
    if camera is not None and camera.get("model") is not None:
        caps["camera_model"] = dict(camera["model"])  # display only (contract 3)
    if video_off is not None:
        caps["teleop_video_off"] = video_off
    if scan:
        from console.vehicle_outline import DLS08_MEASURED_CHASSIS

        caps["chassis"] = dict(DLS08_MEASURED_CHASSIS)
    return {"t": "welcome", "api": "console/1", "vehicle_id": "real-forklift", "session_epoch": epoch,
            "backend": "real", "capabilities": caps}


class ProfileChannels(Channels):
    """The console's channels with a drive profile in them (G6 design 2): each ``teleop`` message the console sent
    gets the profile's two ratios on its way to the arbiter -- nothing else of it changes, and no message is made."""

    def __init__(self, runner, *args, **kwargs) -> None:
        super().__init__(*args, **kwargs)
        self.runner = runner

    def take_cycle(self, split=None):
        conns, stops, ordered, latest = super().take_cycle(split)  # a DEGRADE session's split (Link.begin first=)
        return conns, stops, ordered, [(c, cl, self.runner.rewrite(m)) for c, cl, m in latest]


def planner_curvature(vehicle) -> float | None:
    """The real autonomy planner's curvature cap (``real_run.planning_settings``: AUTO's command range, its smaller
    end); None for a vehicle without one (a test's stand-in)."""
    try:
        low, high = vehicle.auto_command_curvature_range
        return min(-float(low), float(high))
    except (AttributeError, TypeError, ValueError, KeyError):
        return None


class Bridge:
    """The bridge's parts on one device and one console (the CLI and the end-to-end test build it the same way)."""

    def __init__(self, device_link, *, floor_permit=no_scan, session_epoch=None, record=None,
                 profile=None, rate_rho=rt.RATE_RHO_MAX, clock=None, scan_permit=None, safety_watch=True,
                 survey=None, degrade=False, duty_cap=rt.DUTY_CAP_DEFAULT, lidar_note=None, parts=None,
                 loaded=None, record_min_free_b: int | None = None, record_dir=None, disk_free=None,
                 disk_period_s: float = 1.0, obstacle_advisory: bool = True, handover=None, hub_wait: bool = False,
                 survey_advisory: bool = False, goto=None):
        """``rate_rho``: the MCU clock rate bound the arm waits for (D5 3.11; tests widen it to verify quickly).
        ``clock``: the CLI's monotonic clock -- the decision time is taken after the receive (the D5 read time is
        later than the cycle start) and each cycle's stage times and GC pauses are recorded; None keeps the cycle
        start for everything (tests drive the time). ``safety_watch``: the real truck's safety watch
        (docs/design/2026-11-16-real-safety-watch.md, config/real/safety_watch.yaml) -- on unless turned off.
        ``survey``: a ``survey_record.SurveyRecorder`` (docs/plans/2026-12-03-real-survey-map.md 2.1): the console's
        survey requests (leased, through the ledger) go to it, and so does every STATE the host took.
        ``degrade`` (docs/plans/2026-12-04-teleop-degraded-parts.md): the session goes on with parts missing --
        config/real/teleop_parts.yaml read, the arm DEGRADE, the speed unmeasured where the MTs do not stand behind
        it, the open-loop duty under the operator's ``duty_cap``, the console's parts_set / duty_cap_set open.
        ``parts``: the parts file as the CLI read it once (None: read here). ``lidar_note``: why the session has no
        lidar (shown on the console). A ``profile`` session is never DEGRADE:
        its trials rest on the measured speed and steering (Codex impl review rounds 14-17; ``session_degrade``)."""
        if profile is not None and degrade:
            raise ValueError("a profile session runs without DEGRADE (its trials rest on the measured speed and "
                             "steering)")
        self.clock = clock
        # 7b (docs/design/2026-11-16-bridge-scan-permit.md): the scan permit is the floor permission, fed each STATE
        # and polled each cycle
        self.scan_permit = scan_permit
        if scan_permit is not None:
            floor_permit = scan_permit
        # teleop console (a): the scan and grid display (tools/teleop_media.ConsoleMedia), attached by the CLI when
        # the session has a scan permit; the cycle only hands it one offer. (b): every display the console has (the
        # scan's, the camera's) in ``displays``; the cycle empties their events, and ``display_off`` keeps, per
        # display name, why it was turned off
        self.media = None
        self.displays: list = []
        self.display_off: dict[str, str] = {}
        # teleop console (c): the survey map loader (tools/teleop_site_map.SiteMapLoader), started by the CLI after
        # the server; its outcome and the placement's end are notes, never a stop
        self.site_loader = None
        self.site_note: str | None = None
        # teleop console (f): the SLAM pose's status (tools/teleop_slam; state.slam_pose), set by the CLI in a session
        # with a scan permit; f-1 sends only why it is off
        self.slam_pose: dict | None = None
        # f-2: the live path -- the cycle's one append per STATE (teleop_slam.SlamInputs) and the SLAM thread
        # (teleop_slam.LiveSlam, whose ``status`` is then state.slam_pose); both None when the start says off
        self.slam_inputs = None
        self.live_slam = None
        self._slam_hold = False
        self._odo_mode: str | None = None  # the scan permit's last odometry mode recorded (DEGRADE, lead 2026-12-09)
        # ``loaded``: the CLI's one read of the vehicle, chassis and bridge parameter files (LoadedConfig) -- the
        # scan permit gets the same vehicle and the record the hashes of those bytes; None reads them here
        if loaded is not None:
            self.vehicle, self.params = loaded.vehicle, loaded.params
        else:
            self.vehicle = load_real_vehicle(REPO / "config" / "real" / "vehicle.yaml")
            self.params = rt.load_bridge_params(REPO / "config" / "real" / "teleop_bridge.yaml", self.vehicle)
        self.planner_curvature_inv_m = planner_curvature(self.vehicle)
        permit_cap = (float(scan_permit.command_cap_mps())
                      if scan_permit is not None and hasattr(scan_permit, "command_cap_mps") else None)
        # the command cap and the overspeed bound the core stops on (rt.teleop_speed_caps): judging teleop keeps the
        # bound at the vehicle limit and the cap under it; DEGRADE (user 2026-12-09) commands up to the limit and
        # raises the bound by the encoder error width (~0.86 m/s at 0.5) -- the truck may run up to it before the
        # stop. A judging scan permit (A', lead 2026-12-09) keeps the commands under its table's speed so its scans
        # stay placed; an advisory-only one gives the limit back
        # DEGRADE (user 2026-12-09, "no teleop speed cap"): the cap is the vehicle's own maximum (the full duty,
        # rt.vehicle_max_axle_mps) and the speed is the person's duty cap and stick; the overspeed bound rises
        # to what the wheels' physical top speed may read (user 2026-12-23: duty 0.8 by hand read over the bound the
        # commands gave and disarmed), so by hand no duty stops the truck for its speed; the goto client's strict
        # bound below stays the vehicle limit
        self.cap, self.overspeed_mps = rt.teleop_speed_caps(
            self.vehicle.teleop_speed_limit_mps, self.params, degrade=bool(degrade), permit_cap_mps=permit_cap,
            degrade_max_mps=rt.vehicle_max_axle_mps(self.vehicle),
            degrade_wheel_mps=rt.vehicle_max_wheel_mps(self.vehicle),
            degrade_phys_mps=rt.vehicle_physical_wheel_mps(self.vehicle))
        # drive to a spot (Codex BC r2 P1-3, r3): while the goto client drives, the speeds are judging teleop's -- the
        # command cap under the vehicle limit by the encoder error width (and the scan permit's table), the overspeed
        # stop at the limit -- not DEGRADE's uncapped ones: the obstacle checks run at the cap, and at DEGRADE's
        # 1.016 m/s their stop arc reached ~1.3 m past the forks into cells no scan had freed (HIL 2026-12-22)
        self.strict_cap, self.strict_overspeed_mps = rt.teleop_speed_caps(
            self.vehicle.teleop_speed_limit_mps, self.params, degrade=False, permit_cap_mps=permit_cap)
        # DEGRADE's wheels run open loop: a wheel may be asked for the full duty (user 2026-12-23), not only for the wheel
        # rate limit; everything else reads the vehicle as its file has it
        self.kin = RealKinematics(rt.open_loop_vehicle(self.vehicle) if degrade else self.vehicle)
        # battery plan 3: display only; a missing or bad scale file shows no volts (the raw reading still shows)
        try:
            self.battery_scale = load_battery_scale(BATTERY_YAML)
        except (OSError, ValueError) as error:  # the loader turns every content fault into ValueError
            self.battery_scale = None
            print(f"teleop_bridge: {BATTERY_YAML.name}: {error} -- the battery shows no volts", file=sys.stderr)
        limits = self.limits = self._hand_limits(duty_cap, bool(degrade))
        self.strict_limits = rt.real_teleop_limits(TeleopLimits(**teleop_limit_overrides(self.kin)), self.strict_cap)
        self.epoch = session_epoch if session_epoch is not None else secrets.randbits(48)
        self.survey = survey
        # the autonomous survey's handover (plan 2026-10-27 A-v6 PR-4b): the survey card offers [자동 탐사] after the
        # last mark -- the page gives up the lease and the explorer client takes it; the bridge only says so
        self.survey_explore = False
        self.explorer = None  # the explorer this bridge started (explorer_child.ExplorerChild, --start-explorer)
        self.survey_zone = None  # the site record's zone the explorer must keep to (the record the survey copied)
        # the hand-driven survey's rule holds until the explorer has the lease and after it (``_explore_step``)
        self.survey_by_hand = bool(survey_advisory) and not degrade
        self._explorer_had = False  # the explorer held the lease in the cycle before
        self.survey_finish = False  # --survey-finish: the record is ended here once the explorer gave the truck back
        self._explored_ns: int | None = None  # since when it has stood so, nobody at the controls
        self.explore_unseen_shown = False  # the explorer drives past what the LiDAR has not seen (lead 2026-12-22)
        self.degrade = bool(degrade)
        self.lidar_note = lidar_note
        self.start_notes: list[str] = []  # what the start went on past (a configuration changed while starting)
        if parts is not None and tuple(parts.config.duty_sign) != tuple(self.vehicle.wheel_duty_sign):
            # the duty sign is the vehicle's, as this bridge loaded it (one source, plan 2.2; Codex impl review round
            # 23 P1): the parse the CLI made earlier keeps its file hash, not a sign read from an older vehicle file
            parts = dataclasses.replace(parts, config=dataclasses.replace(
                parts.config, duty_sign=tuple(self.vehicle.wheel_duty_sign)))
        self.parts = ((parts if parts is not None else load_parts(TELEOP_PARTS_YAML,
                                                                  duty_sign=self.vehicle.wheel_duty_sign))
                      if self.degrade else None)
        # teleop console (e) design 2: video off until ``set_video`` turns it on at start (the real bridge always
        # passes the switch explicitly, Codex plan r3 P2-1); the welcome reads ``video_off``
        self.video_off: str | None = VIDEO_OFF_UNMEASURED
        # teleop console (e) design 7: the bridge's own index into arbiter.events (the real path only appends), the
        # video_off refusals already recorded and when, and the session's counts -- rows that only record
        self._video_ev = 0
        # the console's top line (stop_why): the last stop with the board's bits then, this cycle's arm wait, and the
        # bridge's own index into arbiter.events for the arbiter's own stops (lead 2026-12-08)
        self._why_stop: tuple[str, int] | None = None
        self._why_ev = 0
        self.hand_back = HandBack()  # hand driving goes on after a short silence (lead 2026-12-24)
        self._arm_wait: str | None = None
        # [결함 지우기] (lead 2026-12-08): accepted in the request, queued after the core's cycle (a DISARM the cycle
        # writes would drop it, Codex r1 P2); sent in this FAULT episode (the board's refusal is shown)
        self._clear_pending = False
        self._clear_sent_ns: int | None = None
        self._clear_seq: int | None = None
        self._clear_not_sent_told = False
        self._video_off_seen = 0
        self._video_off_row_s: float | None = None
        self.video_counts = {"video_disarms": 0, "mcu_expiries": 0, "video_off_refused": 0}
        self.arbiter = Arbiter(self.epoch, ArbiterConfig(tick_s=CYCLE_S, teleop_limits=limits, request_tokens=True,
                                                         command_max_age_s=COMMAND_MAX_AGE_S,
                                                         survey_requests=survey is not None,
                                                         speed_unmeasured_ok=self.degrade,
                                                         parts_requests=self.degrade, video_enabled=False,
                                                         fault_clear_requests=True,
                                                         goto_requests=goto is not None),
                               lambda: secrets.token_hex(16), mission=None)
        # drive to a spot (docs/plans/2026-12-22-drive-to-spot.md D5/D6): the goto session (``goto_session``) the
        # page and the goto client speak through; its strict permit while the client holds the lease
        self.goto = goto
        self.goto_strict = False
        self._goto_ev = 0
        if goto is not None:
            a_ = self.arbiter
            a_.goto_request = lambda kind, msg, now, cid: goto.request(kind, msg, now, cid, a_)
            a_.goto_handoff_ok = lambda cid: goto.handoff_ok(cid, a_)
            a_.goto_refused = lambda cid, now: goto.handover_refused(cid, a_, now)
            a_.goto_taker_ok = lambda cid: goto.taker_ok(cid, a_)
            a_.goto_watch = lambda cid, msg, now: goto.watch(cid, msg, now, a_.conns.get(cid))
            # read when asked: the core is made below (Codex BC r1 P1-5: no handover before both MTs are measured)
            goto.wheels_ok = lambda: not self.core.degrade or self.core.mt.measured()
            if scan_permit is not None and hasattr(scan_permit, "fb_lease_ok"):
                # plan (a) 2: the survey fallback judges only while the goto client holds the lease, read at each
                # permit call (not the last _goto_step's flag)
                scan_permit.fb_lease_ok = lambda: (a_.lease is not None and a_.lease_handoff == "goto"
                                                   and goto.taker_ok(a_.lease.client_id, a_))
        self._fb_fix_sent = None  # plan (a): the session's fix last handed to the permit
        self._fb_seen_view = None  # ... and the fallback's counts last written to the record
        if survey is not None:
            self.arbiter.survey_request = self._survey_request
        if self.degrade:
            self.arbiter.parts_request = self._parts_request
        self.arbiter.fault_clear_request = self._fault_clear_request
        # G6: a drive profile (its file's dict) replaces the joystick's two ratios; None for the hand alone
        self.profile = None if profile is None else dprof.ProfileRunner(
            dprof.parse_profile(profile, self.profile_limits()), self.profile_limits())
        self.channels = Channels() if self.profile is None else ProfileChannels(self.profile)
        self._still_since: int | None = None
        self._last_cycle_ns: int | None = None
        self.link = Link(self.arbiter, self.channels)
        # a random first seq per session: a STATE an earlier session left in flight is never taken for this one's
        # acknowledgement (the delay bound's causality, design 2)
        self._fresh = LateFreshness()
        self._fresh.on_lost = self._slam_link_lost
        self.host = McuLinkHost(HOST_CFG, client=Client.REAL, on_state=self._on_state, log=self._log,
                                initial_seq=secrets.randbelow(0x10000), freshness=self._fresh)
        self.port = RealPlantPort(self.host, self.kin)
        self.safety = rt.bench_safety()  # no operator statement (2026-12-07)
        self.core = rt.TeleopBridge(link=self.link, host=self.host, port=self.port, kinematics=self.kin,
                                    params=self.params, limit_mps=self.overspeed_mps,
                                    raw_of=getattr(self.clock, "raw_of", None),
                                    floor_permit=floor_permit, safety_provider=lambda now: self.safety,
                                    cycle_s=CYCLE_S, rate_rho=rate_rho, handover=handover,
                                    safety_watch=SafetyWatch(load_watch_config(SAFETY_WATCH_YAML),
                                                             wheel_radius_m=self.vehicle.wheel_radius_m)
                                    if safety_watch else None,
                                    survey_advisory=survey_advisory,
                                    **({"parts": self.parts, "kff": rt.open_loop_kff(self.vehicle),
                                        "duty_cap": duty_cap, "start_duty": rt.open_loop_start_duty(self.vehicle),
                                        "obstacle_advisory": obstacle_advisory,
                                        "lift_ends": teleop_lift_ends(self.vehicle.lift),
                                        "lift_lower_calibration": teleop_lift_lower_calibration(self.vehicle),
                                        "lift_press": self._lift_press}
                                       if self.degrade else {}))
        self._fresh.target = self.core
        # the console hub (plan 2026-12-10-console-hub 3): the close waits up to HUB_CLOSE_WAIT_S for the board to
        # answer its DISARM and keeps the verdict for the hub's --hub-fd line
        self.hub_wait = bool(hub_wait)
        self.close_stop: str | None = "no_close"
        self._gc_ms = 0.0  # GC pause time since the last cycle record (D5 (나) instrumentation)
        self._gc_t0: int | None = None
        if self.clock is not None:
            gc.callbacks.append(self._gc_cb)
        self.dev = device_link
        self.record = record
        # Codex teleop r4/r5 P2: the record pauses (one row, then no more rows) once the free space under
        # ``record_dir`` falls below ``record_min_free_b``. A thread of its own looks every ``disk_period_s`` (a disk
        # query or a journal write never holds the 50 Hz loop); the loop only reads what it found. The control session
        # goes on and the footer is still written at the end.
        self.record_min_free_b = record_min_free_b
        self.record_dir = record_dir
        self._disk_free = disk_free if disk_free is not None else (lambda d: __import__("shutil").disk_usage(d).free)
        self._disk_low: int | None = None  # the free bytes the watcher found under the floor (set once)
        self._disk_stop = threading.Event()
        self.record_paused = False
        if record is not None and record_min_free_b is not None and record_dir is not None:
            threading.Thread(target=self._disk_watch, args=(disk_period_s,), name="record-disk-watch",
                             daemon=True).start()
        self.marker_poll = None  # set by the CLI's --markers
        self._markers = 0
        self._profile_ended = None  # the last trial whose profile_end row was written
        self.overruns = 0
        self.looped = False  # a control cycle was entered: only then does main's exit leave a DISARM (design 8.1)
        self._started_ns: int | None = None
        self._last_rx_ns: int | None = None
        self.usb_product: str | None = None  # the board's USB product string, from the link's latest opening
        self.usb_serial: str | None = None  # and its serial number
        self.host_commit = host_commit() if self.degrade else None  # shown on the console with the board (plan 2.8)

    def profile_limits(self) -> dprof.ProfileLimits:
        """What a profile is checked against: the teleop limits this bridge drives under (design 2.1)."""
        lim, v = self.limits, self.vehicle
        return dprof.ProfileLimits(cap_mps=min(lim.direct_forward_mps, lim.direct_reverse_mps),
                                   ratio_caps_mps=(lim.direct_forward_mps, lim.direct_reverse_mps),
                                   kappa_max=lim.curvature_inv_m, kappa_rate=lim.curvature_rate_inv_m_s,
                                   q_rate=self.kin.steering_rate_rad_s, accel_mps2=lim.accel_mps2,
                                   q_of_kappa=v.steering.angle, kappa_of_q=lambda q: self.kin.held_curvature((q,)))

    def profile_start(self, now_ns: int) -> str | None:
        """The operator's start (Enter on the bridge's terminal): None when a trial began, else why not."""
        if self.profile is None:
            return "no_profile"
        a = self.arbiter
        still = 0.0 if self._still_since is None else (now_ns - self._still_since) / 1e9
        why = self.profile.start(now_ns, standstill_s=still, armed=a.armed and a.mode == "TELEOP")
        if self.record is not None:
            self.record.put_row({"t": "profile_start", "host_ns": now_ns, "trial": self.profile.trial,
                                 "profile": self.profile.profile.name, "refused": why})
        return why

    def _lift_press(self) -> LiftPress | None:
        """The R1/L1 duties and motor direction for a lift without its encoder, read at every arming: the operator's
        next try after ``tools/hwday/lift_timed.py --up-duty`` needs no restart. A file that cannot be read keeps what
        was read last; with nothing read yet, None: no press, since the direction is not known."""
        try:
            self._lift_press_read = parse_lift_press(LIFT_TIMED_YAML.read_text(encoding="utf-8"))
        except (OSError, ValueError) as error:
            kept = getattr(self, "_lift_press_read", None)
            print(f"teleop_bridge: {LIFT_TIMED_YAML.name}: {error} -- "
                  + ("R1/L1 off without a lift encoder" if kept is None else "R1/L1 as read before"), file=sys.stderr)
        return getattr(self, "_lift_press_read", None)

    def _profile_step(self, now_ns: int, rec: dict, out) -> None:
        reading = self.core.reading
        valid = reading is not None and reading.speed.valid
        speed = reading.speed.signed_mps if valid else 0.0
        if valid and abs(speed) < self.limits.stop_speed_mps:
            self._still_since = now_ns if self._still_since is None else self._still_since
        else:
            self._still_since = None
        dt = CYCLE_S if self._last_cycle_ns is None else (now_ns - self._last_cycle_ns) / 1e9
        self._last_cycle_ns = now_ns
        obs = dprof.Observation(
            dt_s=dt, speed_valid=valid, speed_mps=speed,
            meas_q=None if reading is None or reading.steering_rad is None else reading.steering_rad,
            armed=bool(rec.get("armed")), mode=str(rec.get("mode")), target_mps=float(rec.get("target_mps") or 0.0),
            applied_mps=float(rec.get("applied_mps") or 0.0), applied_q=self.core.q_cmd, permit=out.permit,
            port=rec.get("port"), direction_cut=rec.get("direction_cut"), stop=rec.get("stop") or rec.get("disarm") or self.arbiter.preempt_latch,
            # only the command the arbiter accepted (owner, lease, generation, age) carries the operator's deadman:
            # an observer's or a refused message never releases anything (Codex G6 code review P1-1)
            deadman=bool(self.arbiter.teleop and self.arbiter.teleop.get("deadman")), policy=rec.get("policy"))
        row = self.profile.step(now_ns, obs)
        if self.profile.zero_now:
            # the request dropped to zero (an end, or a drive finished): the accepted command's speed goes to zero
            # now, not when the console's next message comes (Codex G6 code review P1-2). Only ever a reduction.
            self.profile.zero_now = False
            if self.arbiter.teleop is not None:
                self.arbiter.teleop["speed_ratio"] = 0.0
        if row is not None and self.record is not None:
            self.record.put_row(row)
            if row.get("result") is not None and self._profile_ended != row["trial"]:
                # one row per trial at its end (G6 design 2; arrival-day rehearsal defect D1)
                self._profile_ended = row["trial"]
                self.record.put_row({"t": "profile_end", "host_ns": row["host_ns"], "trial": row["trial"],
                                     "result": row["result"]})
        for m in self.profile.take_marks():
            self.mark(m["label"], m["host_ns"])

    def _log(self, what, now_ns, data, info) -> None:
        """Every frame written (or abandoned part-way, counted as possibly delivered): a round-trip anchor's start. A
        frame the link refused before its first byte (the recovery guard, P4b-1 1-4) is kept in the record."""
        if what == "written" and info is not None and now_ns is not None:
            # an abandoned frame is not a round-trip start (Codex host-clock v2 P2): its stamp is the abandonment,
            # after the first byte, so it would shorten the bound of a STATE that acknowledged it
            self.core.frame_written(info["seq"], now_ns)
        if what == "refused" and info is not None and self.record is not None:
            self.record.put_row({"t": "tx_refused", "host_ns": now_ns, "kind": info.get("kind"), "seq": info.get("seq"),
                                 "why": info.get("why")})

    def _slam_link_lost(self) -> None:
        """f-2 (f.3): a disconnect is a break at its edge -- no SLAM place is adopted past it, even before the next
        connection's first STATE shows the new connection."""
        if self.slam_inputs is not None:
            self.slam_inputs.put_break("disconnect")
        gate = getattr(getattr(self, "core", None), "handover", None)
        if gate is not None:
            gate.lost("disconnect")  # the hand-over stand window starts again on the next connection

    fork_shown = None  # forklift_core.live.fork_shown.ForkShown, a lift without its encoder

    def _on_state(self, state: McuState, received_ns: int) -> None:
        """Only the STATEs the host accepted reach the safety speed (Codex impl P2-7)."""
        self._last_rx_ns = received_ns  # kept here: the host forgets its receipt time on a disconnect
        if self.fork_shown is not None:
            self.fork_shown.state(state, received_ns)
        sample = Sample(received_ns, state)
        self.core.note_state(state)  # the watch's view of every accepted STATE (plan 2026-12-11-fw-minimal-stops 2)
        # DEGRADE (plan 2.6's order): the MT reading and the steering's state settle first, and the scan permit's
        # odometry rests on them in the same cycle
        parts = self.core.observe_state(state) if self.degrade else None
        if self.scan_permit is not None:
            delay_b = self.core.delay_s(state, received_ns)
            if self.degrade:
                self.scan_permit.on_state(sample, delay_b, parts=parts)
                # lead 2026-12-09: the odometry running on one wheel (the other MT missing) is a record row when it
                # starts and ends, and a console line while it lasts (single_wheel_notes)
                mode = getattr(self.scan_permit, "odo_mode", None)
                if mode is not None and mode != self._odo_mode:
                    if self.record is not None and (self._odo_mode is not None or mode != "both"):
                        self.record.put_row({"t": "odometry_mode", "odometry": mode, "was": self._odo_mode,
                                             "host_ns": received_ns})
                    self._odo_mode = mode
            else:
                self.scan_permit.on_state(sample, delay_b)
            if self.slam_inputs is not None:
                # f-2 plan 4: the cycle's share is this append (and a hold's edge); the SLAM thread does the rest
                p = self.scan_permit
                if bool(p.hold) and not self._slam_hold:
                    self.slam_inputs.put_break("hold")
                self._slam_hold = bool(p.hold)
                self.slam_inputs.put_state(sample, delay_b=delay_b, conn=getattr(self.dev, "openings", None),
                                           permit_rear=p.pose, restarts=p.restarts)
        if self.record is not None:
            # every STATE the host took, before the core filters it (record design 3): queued, written by the writer
            self.record.put_state(sample, getattr(self.dev, "last_read_ns", None))
        if self.survey is not None:
            # the survey's odometry needs each STATE's connection and delay bound (odom_history.odom_entry leaves a
            # STATE without a bound out; survey plan 2.1)
            self.survey.put_state(sample, read_ns=getattr(self.dev, "last_read_ns", None),
                                  conn=getattr(self.dev, "openings", None),
                                  delay_bound_s=self.core.delay_s(state, received_ns))
        self.core.add_sample(sample)

    def _hand_limits(self, duty_cap: float, degrade: bool) -> TeleopLimits:
        """The session's own teleop limits (the goto client's are ``strict_limits``); DEGRADE's follow the duty cap over
        0.80 (rt.hand_speed_mps)."""
        base = TeleopLimits(**teleop_limit_overrides(self.kin))
        if not degrade:
            return rt.real_teleop_limits(base, self.cap)
        return rt.uncapped_teleop_limits(base, min(self.cap, rt.hand_speed_mps(self.vehicle, rt.clamp_duty_cap(duty_cap))))

    def _use_limits(self, lim: TeleopLimits) -> None:
        self.arbiter.config = dataclasses.replace(self.arbiter.config, teleop_limits=lim)
        self.arbiter.drive.limits = lim  # the drive and the state's limits follow (the client's ratios read them)

    def _goto_step(self, now_ns: int) -> None:
        """Plan D5/D6, before the core's cycle: the pressing page's watch (the truck stands while it is lost) and the
        permit's policy -- strict while the goto client holds the lease, the session's own otherwise."""
        now = now_ns / 1e9
        why = self.goto.step(now, self.arbiter)
        if why is not None:
            self.arbiter.stop(now, why)
        self.core.hold_for = self.goto.waits() if self.arbiter.lease_handoff == "goto" else None
        strict = self.goto.strict(self.arbiter)
        if self.goto.narrow() and hasattr(self.scan_permit, "want_points"):
            self.scan_permit.want_points()
        if strict != self.goto_strict:
            self.goto_strict = strict
            self.core.strict = strict
            if getattr(self.core, "mt", None) is not None:
                self.core.mt.goto = strict
            self.core.limit_mps = min(self.overspeed_mps, self.strict_overspeed_mps) if strict else self.overspeed_mps
            self._use_limits(self.strict_limits if strict else self.limits)
            outline = self.goto.outline() if strict else None
            if self.scan_permit is not None and hasattr(self.scan_permit, "set_strict"):
                if hasattr(self.scan_permit, "set_outline"):
                    self.scan_permit.set_outline(outline)  # a carried pallet is part of the truck while the client drives
                if hasattr(self.scan_permit, "set_narrow"):
                    self.scan_permit.set_narrow(self.goto.narrow() if strict else 0.0, self.goto.spot())
                self.scan_permit.set_strict(strict)
                self._fb_fix_sent = None  # a new goto: the current fix is handed over again below
            if self.record is not None:
                self.record.put_row({"t": "goto_policy", "host_ns": now_ns, "strict": strict, "outline": outline})
                fbs = getattr(self.scan_permit, "fallback_settings", None)
                if strict and fbs is not None and fbs() is not None:  # plan (a): the bounds and where they come from
                    self.record.put_row({"t": "goto_permit_fallback", "host_ns": now_ns, **fbs()})
        fx = self.goto.fix if self.goto_strict else None
        if fx is not self._fb_fix_sent and self.scan_permit is not None and hasattr(self.scan_permit, "put_fix"):
            self._fb_fix_sent = fx
            self.scan_permit.put_fix(fx)  # plan (a) 2.4: the goto client's newest look
            if self.record is not None and fx is not None:
                self.record.put_row({"t": "goto_fix", "host_ns": now_ns, **fx})
        for e in self.goto.events[self._goto_ev:]:
            if self.record is not None:
                self.record.put_row({"t": "goto", "host_ns": now_ns, **e})
        self._goto_ev = len(self.goto.events)

    def _explore_step(self, now_ns: int) -> None:
        """Before the core's cycle: whose rule the floor permit goes by in a ``--survey-explore`` session. A person
        drives the marks: the hand-driven survey's rule. The explorer holds the lease: the permit is obeyed, and only
        what the LiDAR saw is in it (``ScanPermit.set_explorer``). With ``--obstacle-stop`` neither."""
        a = self.arbiter
        on = self.survey_by_hand and a.lease is not None and a.lease_handoff == "explore"
        had, self._explorer_had = self._explorer_had, a.lease is not None and a.lease_handoff == "explore"
        self.core.unattended = self._explorer_had
        if had and a.lease is None and a.reserved is not None and a.mode == "PAUSED" and a.handoff is None:
            # its lease ran out or its connection went, nobody stopped it or took the truck: offered to it again, so that
            # a second's silence is not the survey's end (``live_console_probe.take_control``). Anyone's plain request
            # still takes the truck once the reserve is over, a STOP ends the offer
            a.handoff = "explore"
            if self.record is not None:
                self.record.put_row({"t": "explore_offered_again", "host_ns": now_ns})
        if on == self.explore_unseen_shown:
            return
        self.explore_unseen_shown = on
        self.core.survey_advisory = not on
        if self.scan_permit is not None and hasattr(self.scan_permit, "set_explorer"):
            self.scan_permit.set_explorer(on)
        if self.record is not None:
            self.record.put_row({"t": "explore_policy", "host_ns": now_ns, "unseen_shown": on})

    def _explored_step(self, now_ns: int) -> None:
        """``--survey-finish``: the survey the explorer drove to its own end and gave back is ended as [조사 끝] ends it,
        once nobody has taken the truck for ``EXPLORED_STAND_S`` (the page may be closed). One that was stopped, or whose
        explorer died, is a person's to go on with or to end."""
        a, x = self.arbiter, self.explorer
        if not (x is not None and x.state == "ended" and x.handed_back
                and str(x.end).removeprefix("drive:") not in ("left_teleop", "closed")
                and self.survey.state == "started" and a.lease is None and a.mode == "PAUSED"):
            self._explored_ns = None
            return
        self._explored_ns = self._explored_ns or now_ns
        if now_ns - self._explored_ns >= EXPLORED_STAND_S * 1e9:
            why, _ = self.survey.request("survey_end", now_ns)
            if self.record is not None:
                self.record.put_row({"t": "survey_ended_by_itself", "host_ns": now_ns, "end": x.end, "refused": why})

    def _survey_request(self, kind, msg, now_mono):
        """The arbiter's survey callback: the recorder answers (its view in the reply). The bridge's clock, else the
        arbiter's time."""
        now_ns = self.clock() if self.clock is not None else int(now_mono * 1e9)
        if (kind == "survey_start" and self.explorer is not None and self.explorer.holds_start
                and self.survey.state == "ready"):
            # an explorer attached after the start does nothing (it fixes the start T from the start on); it holds the
            # start for explorer_child.ATTACH_LIMIT_S at most, then the survey goes on by hand
            return "explorer_attaching", {"survey": self.survey.view()}
        return self.survey.request(kind, now_ns, mark=msg.get("mark"))  # the mark a press names (M1, ...)

    def _parts_request(self, kind, msg, now_mono):
        """The arbiter's parts callback (plan 2.4, 2.7): applied at once, no confirmation step; the reply carries the
        parts view, the record a row."""
        now_ns = self.clock() if self.clock is not None else int(now_mono * 1e9)
        if kind == "parts_set":
            self.core.set_part_off(msg["part"], msg["off"])
            row = {"t": "parts_set", "host_ns": now_ns, "part": msg["part"], "off": msg["off"]}
        else:
            applied = self.core.set_duty_cap(msg["value"])
            self.limits = self._hand_limits(applied, self.core.degrade)
            if not self.goto_strict:
                self._use_limits(self.limits)
            row = {"t": "duty_cap_set", "host_ns": now_ns, "value": msg["value"], "applied": applied}
        if self.record is not None:
            self.record.put_row(row)
        return None, {"parts": self.core.parts_view()}

    def _fault_clear_request(self, msg, now_mono):
        """The teleop screen's [결함 지우기] (lead 2026-12-08): the board's CLEAR_FAULTS while it is in FAULT or ESTOP
        and the core is not arming or armed. The board decides (contract 3.2: e-stop released, current sense valid,
        no axis out of its range); BOOT re-initialises the drivers, then DISARMED. Accepted here, it is sent after
        this cycle's decision (``_clear_now``) behind a stop boundary: driving again always needs a new ARM."""
        now_ns = self.clock() if self.clock is not None else int(now_mono * 1e9)
        st = self.host.state
        self._fault_clear_row(now_ns, st)
        if st is None:
            return "no_state", {}
        if st.mode not in (Mode.FAULT, Mode.ESTOP):
            return "not_latched", {}
        if self.core.phase in (rt.ARMING, rt.READY):
            return "armed", {}
        if not self.host.health(now_ns).fresh:
            return "no_state", {}  # what McuHost.request_clear_faults refuses, checked before the answer (r2 P2)
        if len(self.host._outbox) >= self.host.cfg.outbox_max:  # noqa: SLF001
            return "outbox_full", {}
        # the stop boundary now, inside the request -- before this cycle's arm machine, which could otherwise send
        # an ARM the arbiter took during the FAULT (a DEGRADE part fault arms from FAULT; Codex r2 P1)
        self.core._stop(now_ns, "fault_clear", {})  # noqa: SLF001
        self._why_stop = ("fault_clear", int(st.fault_flags))
        self._clear_pending = True
        return None, {}

    def _clear_now(self, now_ns: int, rec: dict) -> None:
        """After the core's cycle, before the transmit: a stop boundary first -- an ARM the arbiter accepted during the
        FAULT must not run once the board is DISARMED again (Codex r1 P1) -- then CLEAR_FAULTS, with the idle ping's
        DISARM (which drops a queued CLEAR_FAULTS) held off for half a second."""
        self._clear_pending = False
        st = self.host.state
        if st is None or st.mode not in (Mode.FAULT, Mode.ESTOP) or self.core.phase in (rt.ARMING, rt.READY):
            rec["fault_clear"] = "dropped"
            self._clear_failed(rec["fault_clear"])
            return
        blocked = self.host.request_clear_faults(now_ns)
        rec["fault_clear"] = "queued" if blocked is None else f"blocked:{blocked.reason}"
        if blocked is None:
            self._clear_sent_ns = now_ns
            self._clear_seq = getattr(self.host, "last_queued_seq", None)
            self._clear_not_sent_told = False
            self.core.last_ping_ns = now_ns
        else:
            self._clear_failed(rec["fault_clear"])

    def _clear_failed(self, why: str) -> None:
        """Answered before it could be sent: the console is told it did not go out (Codex r2 P2)."""
        self.channels.put(None, {"t": "event", "kind": "fault_clear_not_sent", "reason": why})

    def _fault_clear_row(self, now_ns: int, st) -> None:
        if self.record is not None:
            self.record.put_row({"t": "fault_clear", "host_ns": now_ns, "mode": None if st is None else st.mode.name,
                                 "faults": None if st is None else int(st.fault_flags)})

    def mark(self, label: str, host_ns: int) -> None:
        """An operator marker (record design 4): queued like any row."""
        if self.record is not None:
            self.record.put_row({"t": "marker", "host_ns": host_ns, "index": self._markers, "label": label})
        self._markers += 1

    @property
    def record(self):
        return self._record

    @record.setter
    def record(self, value) -> None:
        # a plain file (a test's StringIO) is written at once; the CLI passes a RecordWriter (bounded queue + thread)
        self._record = InlineRecord(value) if value is not None and not hasattr(value, "put_row") else value

    @property
    def record_errors(self) -> int:
        return 0 if self.record is None else self.record.write_errors + self.record.dropped

    def _gc_cb(self, phase, info) -> None:
        # never self.clock: a collection may begin while this very thread is inside PairClock with its lock held, and the
        # callback would wait for it for ever (2026-12-22, the truck's console froze in a drive; Python 3.12 every time)
        t = time.monotonic_ns()
        if phase == "start":
            self._gc_t0 = t
        elif self._gc_t0 is not None:
            self._gc_ms += (t - self._gc_t0) / 1e6
            self._gc_t0 = None

    def cycle(self, now_ns: int) -> dict:
        """Design 5: receive only, decide, transmit only. With a clock (the CLI) the decision time is taken after the
        receive (D5 3.3b) and the stage times go in the record."""
        self.looped = True
        t0 = now_ns
        self._disk_check(now_ns)
        if self.degrade:
            # the console's parts requests before the receive: the STATEs read below, and the scan permit's odometry
            # on them, see a part switched off in this cycle as off (Codex impl review round 3 P2-2)
            self.link.handle_first(now_ns / 1e9, lambda msg: msg.get("t") in PARTS_LEASED)
        events = self.dev.receive(self.host, now_ns)
        t_rx = now_ns
        if self.clock is not None:
            t_rx = self.clock()
            now_ns = max(now_ns, t_rx)
        if self.scan_permit is not None:
            self.scan_permit.poll(now_ns)  # the scans received since the last cycle, before the decision
        if self.displays:
            self._register_frames()  # teleop console (e) design 1: before the decision reads frame echoes
        if self.goto is not None:
            self._goto_step(now_ns)
        if self.survey_explore:
            if self.explorer is not None:
                self.explorer.poll(now_ns)
            self._explore_step(now_ns)
            if self.survey_finish:
                self._explored_step(now_ns)
        rec = self.core.cycle(now_ns)
        if self.explorer is not None and self.explorer.state == "ended" and rec.get("applied_mps") \
                and self.survey.state == "started" and not self._explorer_had:
            self.explorer.driven_on()
        if self.scan_permit is not None:
            rec["scan"] = self.scan_permit.record_view()
            fbv = self.scan_permit.fallback_view() if hasattr(self.scan_permit, "fallback_view") else None
            if fbv != self._fb_seen_view:
                self._fb_seen_view = fbv
                rec["permit_fallback"] = fbv  # plan (a) 2.7: once per change
            if self.goto_strict and hasattr(self.scan_permit, "note_held"):
                rd = self.core.reading
                self.scan_permit.note_held(now_ns, float((rec.get("applied") or {}).get("speed_mps") or 0.0),
                                           rd.speed.bound_mps if rd is not None and rd.speed.valid else 0.0,
                                           asked=bool((self.arbiter.teleop or {}).get("speed_ratio")))
            aged = getattr(self.scan_permit, "fb_aged", None)
            while aged:  # a remembered obstacle past the 5 m limit beside a freed cell: one row (lead 2026-12-22)
                row = aged.pop(0)
                if self.record is not None:
                    self.record.put_row({"t": "goto_memory_aged", "host_ns": now_ns, **row})
        if self._clear_pending:
            self._clear_now(now_ns, rec)
        self._note_why(rec)
        self._hand_back_step(now_ns)
        out = rec.pop("_out")
        block = None
        log_block = getattr(self.scan_permit, "log_permit_block", None)  # a stand-in permit may have none
        if log_block is not None:
            # what blocked the floor permit (autonomous survey v6 PR-4a, the #918 follow-up): in the state while it
            # holds, in the record once when a block starts or changes (its reason, check, nearest cell, direction).
            # A diagnostic: a later check in the same cycle (the final steering's, the escape's) asking the same
            # direction for the same reason names its own cells (Codex PR-4a r1 P3, accepted)
            block, new_block = log_block(*((None,) if out.permit is None else (out.permit[1], out.permit[0])))
            if new_block:
                rec["permit_block"] = block
        now = now_ns / 1e9
        if self.link.state_due(now):
            reading = self.core.reading
            st = self.host.state
            q = None if reading is None or reading.steering_rad is None else reading.steering_rad
            q = q if q is None or math.isfinite(q) else None  # an invalid KTH reads NaN: shown as no value
            lift = None if st is None or st.lift_m is None or not math.isfinite(st.lift_m) else st.lift_m
            # the final state and the command actually submitted (Codex impl P3): ``out`` was refreshed after every
            # stop the cycle took; ``applied`` is the port's speed and the steering command's own curvature
            msg = state_message(self.arbiter, out, self.core.safety_provider(now), now_mono=now,
                                rear_axle_speed_mps=None if reading is None or not reading.speed.valid
                                else reading.speed.signed_mps,
                                applied=rec["applied"], steering_rad=None if q is None else [q],
                                lift_m=lift, pose=None)
            if self.media is not None:
                # teleop console (c): the pose and the view it is drawn in from one read of the worker's view; the
                # survey map declared only while it is attached
                p = self.scan_permit
                msg["pose"], msg["view"] = self.media.placed_pose(p.shown_pose(now), p.restarts, bool(p.hold))
                # the LiDAR in the rear-axle frame the scans are placed with (PR-4b: a client that places the scans
                # itself -- the explorer -- uses the bridge's own, an override included)
                # and its measured own-hit angles in the scan frame (PR-4c: the media scan is the raw array; the
                # explorer leaves those beams out of its match and its map, as the permit does)
                # drive-to-spot plan D2: the rear encoders' pose (its own frame, restarted on any break), what the goto
                # client turns on between its standing looks
                msg["odom_wheel"] = p.wheel_pose.view()
                if (self.goto is not None or self.survey_explore) and hasattr(p, "turn_view"):
                    msg["scan_turn"] = p.turn_view()  # the goto client's and the explorer's turn speed (Codex BC r1 P2-11)
                msg["lidar_mount"] = {"x_m": p.mount[0], "y_m": p.mount[1], "yaw_rad": p.mount[3],
                                      "self_mask_rad": [[lo, hi] for lo, hi in p.mask]}
                site = self.media.site_declaration()
                if site is not None:
                    msg["site_map"] = site
            # the arm generation the board itself has armed for and drives by (None: not yet): what a script waits for
            msg["board_ready"] = self.core.bound_gen if self.core.phase == rt.READY else None
            if self.fork_shown is not None:  # the forks' height by the camera on them, and what it rests on
                msg["fork"] = self.fork_shown.view(now_ns, driving=reading is not None and reading.speed.valid and abs(reading.speed.signed_mps) > 0.01)
            # battery plan 3: the board's averaged PC5 reading, in volts by the unmeasured scale (display only)
            msg["battery"] = battery_view(None if st is None else st.battery_adc, getattr(self, "battery_scale", None))
            if self.live_slam is not None:
                msg["slam_pose"] = dict(self.live_slam.status)  # replaced whole by its thread: one read
            elif self.slam_pose is not None:
                msg["slam_pose"] = dict(self.slam_pose)
            # the wall escape (standing-direction-rule design 4.1/4.3): the offer the console's button answers, and
            # the escape running
            msg["escape_offer"] = self.core.offer_view()
            msg["escape"] = self.core.escape_view()
            if self.goto is not None:
                msg["goto"] = {**self.goto.view(self.arbiter), "strict": self.goto_strict}
                link = getattr(self.scan_permit, "steer_link", None)
                if link is not None:
                    msg["goto"]["steer_table"] = link.label  # the page says it: a repaired truck on the loose table
                if self.scan_permit is not None and hasattr(self.scan_permit, "fallback_view"):
                    msg["goto"]["permit_fallback"] = self.scan_permit.fallback_view()
                    if self.goto_strict and hasattr(self.scan_permit, "held_view"):
                        msg["goto"]["held"] = self.scan_permit.held_view()  # which side keeps it from starting
            if self.survey is not None:
                msg["survey"] = self.survey.view()  # the survey card (state, marks, scans, drops, write errors)
                if self.survey_explore:
                    msg["survey"]["explore"] = True
                    link = getattr(self.scan_permit, "steer_link", None)
                    if link is not None:
                        msg["survey"]["steer_table"] = link.label  # the explorer steers by the same table, told by its name
                    msg["survey"]["zone"] = self.survey_zone
                    msg["survey"]["explore_unseen_shown"] = self.explore_unseen_shown
                    msg["survey"]["explore_end"] = self.arbiter.explore_end  # the explorer's word on its position
                    msg["survey"]["explore_pose"] = self.arbiter.explore_pose  # odom: it does not match its looks
                    if self.explorer is not None:
                        msg["survey"]["explorer"] = self.explorer.view()  # how far it is, why it ended
            if self.degrade:
                # the parts table, the open-loop cap and the permit as the session reads it (plan 2.7)
                msg["parts"] = {**self.core.parts_view(), "lidar": self.lidar_view(), "imu": "unused",
                                "camera": "unused"}  # S6 reads neither the IMU nor the camera
                # beside the arbiter's own permit, which keeps its reason; its limit is the wheels' cap while the
                # floor permit cannot judge (Codex impl review P2-4, round 3 P2-3)
                msg["permit"] = self.core.shown_permit(msg.get("permit"))
                msg["degrade_permit"] = self.core.permit_view()
                # the real truck's lift (item 6): the buttons follow the bridge's own jog permit, not the arbiter's
                # stand-based one (no MT stand on today's truck)
                lv = self.core.lift_view()
                if lv is not None:
                    # L2a-2: a cut multi-turn lift still offers L1 (lowering open loop, by eye)
                    msg["lift_dirs"] = sorted(set(lv["dirs"]) | ({-1} if lv["lower"]["available"] else set())
                                              | ({1} if lv["raise"]["available"] else set()))
                    msg["parts"]["lift_jog"] = lv
                msg["speed_estimate"] = None if reading is None else reading.estimate
                duty = st.duty_e4 if st is not None else (0, 0)
                msg["parts"].update(
                    applied_duty=[duty[0] / 1e4, duty[1] / 1e4],  # what the board applied (open loop: kff x target)
                    identity={"usb_product": self.usb_product, "host_commit": self.host_commit,
                              "calibration_id": self.vehicle.calibration_id},
                    reverse_wait=bool(self.arbiter.drive.reverse_wait or self.core._board_hold))
            notes = self.notes(now_ns)
            # the fixed start guidance and the DEGRADE session's switched-off list go below, small (user 2026-12-08:
            # the top line is for why it stopped); notes() keeps every line for the rest
            guidance = self.guidance_lines()
            notes = [n for n in notes if n not in guidance]
            if notes:
                msg["notes"] = notes
            if guidance:
                msg["guidance"] = guidance
            msg["why"] = self.why_view()
            msg["hand_back"] = self.hand_back.view(now)  # the page that drove asks for the truck again by it
            if self.planner_curvature_inv_m is not None and isinstance(msg.get("limits"), dict):
                # the autonomy planner's curvature (real_run.planning_settings: AUTO's command range, its smaller
                # end), for a client that plans the legs a teleop tracker then drives (plan 2026-10-27 A-v6 PR-4a)
                msg["limits"]["planner_curvature_inv_m"] = self.planner_curvature_inv_m
            if block is not None and isinstance(msg.get("permit"), dict):
                msg["permit"] = {**msg["permit"], **block}
            if getattr(self.core, "wheel_shut", 0) and isinstance(msg.get("permit"), dict):  # what the goto looks for another way by
                msg["permit"] = {"limit_mps": 0.0, "reason": rt.WHEEL_HELD, "blocked": rt.WHEEL_HELD, "direction": self.core.wheel_shut}
            # the console's wire sends standard JSON only and drops a message with a NaN in it (console/wire.encode):
            # a sensor reading NaN anywhere would silence every state (Jetson 2026-12-07, KTH CRC errors) -- each
            # non-finite number goes as null instead
            self.channels.put(None, json_finite(msg))
        for e in rec.get("lift_events", ()):
            # the lift's hold never settled: the wheels are let go with a warning (item 6, Codex impl r1 P2-1)
            self.channels.put(None, {"t": "event", "kind": e["kind"], "reason": "승강 정지 확인 2 s 초과 — 바퀴 풀림",
                                     "hold_m": e.get("hold_m"), "lift_m": e.get("lift_m")})
        for e in rec.get("escape_events", ()):
            # the console logs vehicle events (standing-direction-rule design 4.3; Codex impl review P2-2)
            kind = "escape_stop" if e["event"] == "end" and e.get("stop") else f"escape_{e['event']}"
            self.channels.put(None, {"t": "event", "kind": kind, "reason": e.get("reason"),
                                     **{k: e[k] for k in ("offer_id", "travel_m", "elapsed_s", "after_end_s")
                                        if k in e}})
        for e in rec.get("permit_events", ()):
            # plan 2.8: an obstacle zero turned unjudgeable under the same input -- shown, the cap halved
            # (and the first nonzero duty the board applied after it: the slowdown in one line, Codex P2-4)
            duty = e.get("duty")
            why = f"{e['from']} -> {e['to']}" + ("" if duty is None else
                                                 f" · 첫 적용 duty L {duty[0]:.3f} R {duty[1]:.3f}")
            self.channels.put(None, {"t": "event", "kind": e["kind"], "reason": why, "direction": e["direction"]})
        trip = (rec.get("watch") or {}).get("trip")
        if trip is not None:
            # the safety watch's stop: one kind (the console paints a kind with "stop" red), the reason the check
            self.channels.put(None, {"t": "event", "kind": "watch_stop", "reason": trip})
        stuck = rec.get("steering_stuck")
        if stuck is not None:
            # lead 2026-12-07: warned, not stopped -- the drive goes on (crept only where the creep is on; the truck's
            # teleop creep is off since 2026-12-08, Codex #869 r3)
            self.channels.put(None, {"t": "event", "kind": "steering_stuck",
                                     "reason": f"조향이 목표로 안 감(오차 {stuck['error_rad']:.2f} rad, "
                                               f"{stuck['since_s']:.1f} s) — "
                                               + ("느린 속도로 계속" if stuck.get("creep") else
                                                  "속도 그대로 계속(조향 끝에 닿았으면 정상)")})
        over = rec.get("duty_over_cap")
        if over is not None:
            # Codex kff review P2-1: warned, not stopped -- the board's flashed kff is likely not this host's
            self.channels.put(None, {"t": "event", "kind": "duty_over_cap",
                                     "reason": f"보드 duty {over['applied']:.3f} 가 보낸 목표의 duty "
                                               f"{over['expected']:.3f} 를 넘음 — 보드 kff 가 호스트 값({over['kff']:.3f})과 "
                                               f"다를 수 있음(재빌드·플래시 확인)"})
        for why in ("mcu_stopping", "loop_slow", "clock_rate"):
            # D5 decisions 2-3: the grey zone's MCU stop, a slow loop and a clock out of range are shown, not hidden
            if (why == "mcu_stopping" and rec.get("mcu_stopping")) or rec.get("stop") == why:
                self.channels.put(None, {"t": "event", "kind": why, "reason": why})
        if self.clock is not None:
            t_dec = self.clock()
        gate = self.core.handover
        if gate is not None and not gate.opened and gate.disarm_hold(now_ns) is not None:
            # hub-started, never armed: a keep-alive DISARM queued before the board's STOPPING arrived (or handed back
            # by EAGAIN) is dropped, not written while the closed console's brake runs (Codex PR-1a r3 P1)
            self.host.drop_frames(("DISARM",), "handover_hold")
        events += self.dev.transmit(self.host, now_ns)
        for e in events:
            if e.kind == "connected" and (e.detail.get("product"), e.detail.get("serial")) != (self.usb_product,
                                                                                               self.usb_serial):
                # the board this session drives (plan 2.8's deployment pair): its USB product string and serial, once
                # per change -- another board with the same image is another board (Codex attended r1 P1-5)
                self.usb_product, self.usb_serial = e.detail.get("product"), e.detail.get("serial")
                if hasattr(self.core, "lift_lower_board"):
                    self.core.lift_lower_board = multiturn_board(self.usb_product)  # lift L2a-2: L1 lowering's board
                    self.core.lift_open_board = open_press_board(self.usb_product)  # lift by drive time: R1 and L1
                if self.record is not None:
                    # the serial binds a record to its board (tools/attended_stop_check.py)
                    self.record.put_row({"t": "usb_product", "host_ns": now_ns, "product": self.usb_product,
                                         "serial": self.usb_serial})
            # an arming whose zero was never seen: the host's own timeout, or the board's expiry first (STOPPING
            # before ZERO_SEEN, round 3 P2-5)
            armed_timeout = e.kind == "authorization_revoked" and (e.detail.get("reason") == "arm_timeout"
                                                                   or e.detail.get("zero_seen") is False)
            if self.degrade and (e.kind == "arm_failed" or armed_timeout):
                # plan 1.1-1.2 (Codex impl review P2-3): the ARM's outcome as the host saw it -- a timeout names the
                # board's last refusal, or says the cause is unknown (an old board drops the 13-byte ARM silently);
                # an ARMED board whose first zero DRIVE was never confirmed too (round 2 P2-5)
                d = e.detail
                after = "armed" if armed_timeout else "request"
                self.channels.put(None, {"t": "event", "kind": "arm_failed", "reason": arm_failed_text(d, after)})
                if self.record is not None:
                    self.record.put_row({"t": "arm_failed", "host_ns": now_ns, "after": after,
                                         "reason": d.get("reason"), "last_reject": d.get("last_reject")})
            if e.kind == "device_busy":
                # one executor per device (real safety wiring design 8): shown with its holder, the opening retried
                h = e.detail.get("holder") or {}
                why = f"{e.detail.get('path')} is held by pid {h.get('pid', '?')} ({h.get('tool', '?')})"
                self.channels.put(None, {"t": "event", "kind": "device_busy", "reason": why})
                print(f"teleop_bridge: {why}", file=sys.stderr, flush=True)
            if e.kind == "estop_waived":
                # V1.0 e-stop waiver (plan 3): shown, not hidden -- the console paints a kind with "stop" red
                why = f"no e-stop input; waived by the board image ({e.detail.get('product')})"
                self.channels.put(None, {"t": "event", "kind": "estop_waived", "reason": why})
                print(f"WARNING {why} -- the main power switch is the only stop outside the MCU", file=sys.stderr,
                      flush=True)
        if events:
            rec["link_events"] = [e.kind for e in events]
            stale = [e.detail for e in events if e.kind == "stale"]
            if stale:
                rec["stale_detail"] = stale
        if self.clock is not None:
            t_tx = self.clock()
            rec["cycle_start_ns"] = t0
            rec["stage_ms"] = {"rx": round((t_rx - t0) / 1e6, 3), "dec": round((t_dec - now_ns) / 1e6, 3),
                               "tx": round((t_tx - t_dec) / 1e6, 3)}
            rec["gc_ms"], self._gc_ms = round(self._gc_ms, 3), 0.0
            if getattr(self, "rss_mb", None) is not None:
                rec["rss_mb"] = self.rss_mb  # once a minute (``run``, KeptFrozen)
        if self.displays:
            self._media_step(now_ns)
        rows = self._video_rows(now_ns, rec)  # after the MCU transmit: recording never delays the frames
        if self.record is not None:
            self.record.put_row(rec)
            for row in rows:
                self.record.put_row(row)
        if self.profile is not None:
            self._profile_step(now_ns, rec, out)
        if self.marker_poll is not None:
            self.marker_poll()
        return rec

    VIDEO_OFF_ROW_S = 1.0  # video_off refusals: at most one row a second

    def _video_rows(self, now_ns: int, rec: dict) -> list[dict]:
        """Teleop console (e) design 7: one row per stale_video disarm and latch release, per MCU expiry taken as
        stale_video (design 4) and, at most once a second, the video_off refusals since the last such row."""
        now, rows = now_ns / 1e9, []
        ev = self.arbiter.events
        if len(ev) < self._video_ev:
            self._video_ev = 0  # never cleared on the real path; a cleared list is read from its start
        for e in ev[self._video_ev:]:
            if e.get("event") in ("disarm", "latch_released") and e.get("reason") == "stale_video":
                rows.append({"t": "video", "event": e["event"], "t_mono": e.get("t")})
                if e["event"] == "disarm":
                    self.video_counts["video_disarms"] += 1
        self._video_ev = len(ev)
        if rec.get("video_brake"):
            rows.append({"t": "video", "event": "mcu_expiry", "t_mono": now})
            self.video_counts["mcu_expiries"] += 1
        refused = self.arbiter.video_off_refused
        if refused > self._video_off_seen and (self._video_off_row_s is None
                                               or now - self._video_off_row_s >= self.VIDEO_OFF_ROW_S):
            rows.append({"t": "video", "event": "video_off", "count": refused - self._video_off_seen, "t_mono": now})
            self.video_counts["video_off_refused"] = refused
            self._video_off_seen, self._video_off_row_s = refused, now
        return rows

    def video_summary(self) -> dict:
        """The session's video counts (design 7): frames registered with the arbiter and the video stops."""
        registered = sum(int((getattr(d, "counts", None) or {}).get("registered", 0)) for d in self.displays)
        return {"t": "video_summary", "video_on": self.video_off is None, "frames_registered": registered,
                **self.video_counts, "video_off_refused": self.arbiter.video_off_refused}

    def _disk_watch(self, period_s: float) -> None:
        """The free-space watcher's thread: the query and the journal line happen here, never on the control loop."""
        while not self._disk_stop.wait(period_s):
            try:
                free = int(self._disk_free(self.record_dir))
            except OSError:
                continue
            if self._disk_stop.is_set():
                return  # a query that came back after the session ended says nothing (Codex teleop r6 P3)
            if free < self.record_min_free_b:
                self._disk_low = free
                print(f"teleop_bridge: WARNING only {free / 2**30:.1f} GB free under {self.record_dir}: the record "
                      "pauses (the session goes on)", file=sys.stderr, flush=True)
                return

    def _disk_check(self, now_ns: int) -> None:
        """On the loop: only reads what the watcher found; the pause itself is a queued row and two assignments."""
        free = self._disk_low
        if free is None or self.record is None:
            return
        self.record.put_row({"t": "record_paused", "why": "disk_low", "host_ns": now_ns, "free_b": free,
                             "floor_b": self.record_min_free_b})
        self.record = None
        self.record_paused = True
        self.start_notes.append(f"기록 일시 중지: 여유 공간 {free / 2**30:.1f} GB — 조작은 계속, 다음 세션에서 다시 판단")

    def set_video(self, bound_s: float | None, why: str | None) -> None:
        """Teleop console (e) design 2: ``video_switch``'s result, set once before the console and the cycle start --
        the arbiter and the welcome get the same switch, and with video on the arbiter's camera bound is that
        measured or decided bound."""
        if bound_s is None:
            self.video_off = why or VIDEO_OFF_UNMEASURED
            self.arbiter.config = dataclasses.replace(self.arbiter.config, video_enabled=False)
        else:
            self.video_off = None
            self.arbiter.config = dataclasses.replace(self.arbiter.config, video_enabled=True,
                                                      camera_latency_bound_s=float(bound_s))

    def attach_media(self, media) -> None:
        """Teleop console (a): ``media`` (tools/teleop_media.ConsoleMedia) gets the scan permit's last placed scan,
        its layer snapshot and generation each cycle. Only with a scan permit: the pose, the scan and the grid are all
        in its odometry frame."""
        if self.scan_permit is None:
            raise ValueError("the scan display needs the scan permit")
        self.media = media
        self.displays.append(media)

    def attach_display(self, display) -> None:
        """Teleop console (b): a display fed off the control thread by its own source (the camera's colour tap); the
        cycle only empties its events. A display with a ``tick`` (the camera, teleop console (e) design 1) is gated:
        the cycle registers each of its frames with the arbiter before the display may publish it."""
        if callable(getattr(display, "tick", None)):
            display.gated = True
        self.displays.append(display)

    def _register_frames(self) -> None:
        """Teleop console (e) design 1: each gated display's newest frame registered with the arbiter before the
        decision (a slot read, a ledger insert, an assignment; the display turns itself off on a failure)."""
        for d in self.displays:
            if getattr(d, "gated", False):
                d.tick(self.arbiter)

    def _media_step(self, now_ns: int) -> None:
        """The scan display's one slot replaced, then every display's own events: a display turned off is a console
        event, a note and a record row -- the drive goes on (lead 2026-12-07: a display failure turns off only that
        display)."""
        if self.media is not None:
            import teleop_media

            p = self.scan_permit
            if not p.anchor_frozen and not rotation_idle(self):
                p.anchor_frozen = True  # (c): from the first arm the truck may move, the start anchor stays put
            self.media.offer(teleop_media.Offer(scan=p.shown_scan, snapshot=p.snapshot,
                                                generation=p.generation, now_ns=now_ns, anchor=p.anchor,
                                                anchor_restarts=p.anchor_restarts, restarts=p.restarts,
                                                hold=bool(p.hold), anchor_frozen=p.anchor_frozen))
        # (c): the map loader's outcome and the placement's end are notes and record rows, not displays turned off
        sources = self.displays + ([self.site_loader] if self.site_loader is not None else [])
        for d in sources:
            for ev in d.take_events():
                if ev.get("t") == "site_map_placement":
                    if "slam_fallback" not in ev:  # f-2: the SLAM row says it; the map stays on (c)'s placement
                        self.site_note = "출발점 기준 위치 끊김 — 국소 지도로 표시"
                elif ev.get("t") == "site_map":
                    if not ev.get("loaded"):
                        self.site_note = f"현장 지도 없음({ev.get('why') or '?'}) — 국소 지도로 표시, 조종은 그대로"
                else:
                    what, why = str(ev.get("what") or "?"), ev.get("why") or "?"
                    self.display_off[what] = why
                    self.channels.put(None, {"t": "event", "kind": "display_off", "reason": f"{what}: {why}"})
                if self.record is not None:
                    self.record.put_row({**ev, "host_ns": now_ns})

    def notes(self, now_ns: int) -> list[str]:
        """The console's session row (state.notes): the power-cycle hint while the MCU sends nothing. The truck is
        already stopping by then -- the arbiter's feedback loss and the MCU's own command expiry -- so this only tells
        the operator what to do."""
        if self._started_ns is None:
            self._started_ns = now_ns
        since = self._started_ns if self._last_rx_ns is None else self._last_rx_ns
        notes = [NO_STATE_HINT] if now_ns - since >= NO_STATE_HINT_S * 1e9 else []
        rate = self.core.rate
        if rate.verdict == rt.RATE_OUT:
            notes.append(RATE_OUT_NOTE)
        elif rate.verdict != rt.RATE_VERIFIED and self.host.state is not None:
            prog = rate.progress_s()
            notes.append("MCU 시계 확인 중 — 확인 뒤 무장할 수 있습니다" if prog is None else
                         f"MCU 시계 확인 중 {prog[0]:.0f}/{max(prog[1], prog[0]):.0f} s — 확인 뒤 무장할 수 있습니다")
        notes += self.start_notes
        if self.explore_unseen_shown or (self.goto_strict and getattr(self.scan_permit, "unseen_shown", False)):
            notes.append(EXPLORE_UNSEEN_NOTE)
        elif self.survey_by_hand:
            notes.append(HAND_SURVEY_NOTE)
        for what, why in self.display_off.items():
            notes.append(f"{DISPLAY_LABEL.get(what, what)} 표시 꺼짐({why}) — 조종은 그대로")
        if self.site_note is not None:
            notes.append(self.site_note)
        notes.append(rt.START_GUIDANCE_TEXT)  # what nobody is asked to state: the operator's own look (2026-12-07)
        if self.degrade:
            notes += self.degrade_notes()
        else:
            notes += self.no_lidar_notes()
        watch = self.core.watch
        warned = 0 if watch is None or self.degrade else watch.counts.get("watch_wheel", 0)
        if warned:
            notes.append(f"바퀴 감시 경고 {warned} 회(목표와 실제 바퀴 속도 차) — 멈추지 않고 계속, 기록됨")
        if self.profile is not None:
            p = self.profile
            seg = p.segment
            notes.append(f"일정표 {p.profile.name}: " + (
                f"시행 {p.trial} {seg.label} ({seg.kind})" if seg is not None else
                f"시행 {p.trial} 끝 {p.result} — 조종 입력을 놓으면 손 조작으로 돌아갑니다" if p.state == "zeroing"
                else "대기 — 정지·무장 뒤 다리 터미널에서 Enter"))
        return notes

    def lidar_view(self) -> dict:
        """The parts table's lidar row (plan 2.7): unconfigured with why, unjudgeable with the permit's reason, or ok."""
        if self.lidar_note is not None:
            return {"state": "unconfigured", "reason": self.lidar_note}
        if self.core.part_off.get("lidar"):
            return {"state": "off", "reason": "operator"}  # hardware-day review item 20: the scan left unread
        if self.scan_permit is None:
            return ({"state": "unconfigured", "reason": "not_given"} if self.core.floor_permit is no_scan
                    else {"state": "synthetic", "reason": None})  # the rehearsal's model-only permit
        why = self.scan_permit.health()
        return {"state": "ok", "reason": None} if why is None else {"state": "unjudgeable", "reason": why}

    def no_lidar_notes(self) -> list[str]:
        """A non-DEGRADE session started without its lidar (user 2026-12-05: warn and go on instead of refusing): the
        floor permit has no scan, so it does not drive -- the line says so and what to do next (lead 2026-12-06)."""
        if self.lidar_note is None:
            return []
        why = LIDAR_NOTES.get(self.lidar_note, self.lidar_note)
        if self.survey is not None or self.profile is not None:  # always non-DEGRADE (plan 2.8)
            return [f"라이다 없음({why}) — 조사·일정표 세션은 라이다 없이 주행 불가 · 라이다를 고친 뒤 다시 시작"]
        return [f"라이다 없음({why}) — 이 세션(비DEGRADE)에서는 주행 불가 · --no-degrade 없이 다시 시작하면 "
                "DEGRADE 로 주행 가능"]

    def guidance_lines(self) -> list[str]:
        """The lines that hold for the whole session: the operator's own look and the DEGRADE session's switched-off
        list (shown small and folded, below the top line)."""
        return [rt.START_GUIDANCE_TEXT] + (self.degrade_notes() if self.degrade else [])

    def _hand_back_step(self, now_ns: int) -> None:
        """Whom the truck goes back to after a hand drive a passing silence ended (``HandBack``)."""
        a = self.arbiter
        self.hand_back.step(now_ns / 1e9, a, driving=bool(self.core.phase == rt.READY and a.armed),
                            board_stopped=self.core.board_stopped())
        rows, self.hand_back.rows = self.hand_back.rows, []
        if self.record is not None:
            for row in rows:
                self.record.put_row({"t": "hand_back", "host_ns": now_ns, **row})

    def _note_why(self, rec: dict) -> None:
        """Keep what the top line needs from this cycle: a stop (the core's own, else the arbiter's) with the board's
        fault bits at that moment, and the arming's wait."""
        st = self.host.state
        flags = 0 if st is None else int(st.fault_flags)
        ev = self.arbiter.events
        if len(ev) < self._why_ev:
            self._why_ev = 0
        for e in ev[self._why_ev:]:
            if e.get("event") == "mode" and e.get("to") == "STOPPED":
                self._why_stop = (str(e.get("reason")), flags)
                rec["stopped_by"] = str(e.get("reason"))  # the record tells a pressed STOP ("stop:...") from the rest
            elif e.get("event") == "control_gen" and str(e.get("reason")).startswith("stop:"):
                rec.setdefault("stopped_by", str(e["reason"]))  # pressed while already stopped: shown too
        self._why_ev = len(ev)
        if rec.get("stop"):
            self._why_stop = (str(rec["stop"]), flags)
        self._arm_wait = rec.get("arm_wait")
        if st is None or st.mode not in (Mode.FAULT, Mode.ESTOP):
            self._clear_sent_ns = None  # the FAULT episode is over
        elif self._clear_answer(st) == "NOT_SENT" and not self._clear_not_sent_told:
            self._clear_not_sent_told = True  # queued, then dropped before the write (Codex r3 P2)
            self._clear_failed("dropped_from_queue")

    def why_view(self) -> dict | None:
        st = self.host.state
        rate = self.core.rate
        prog = rate.progress_s() if rate.verdict != rt.RATE_VERIFIED else None
        return stop_why.why_view(mcu_mode=None if st is None else st.mode,
                                 fault_flags=0 if st is None else int(st.fault_flags), mode=self.arbiter.mode,
                                 stop=self._why_stop, arm_wait=self._arm_wait, clock_progress=prog,
                                 degrade=self.degrade,
                                 clear_answer=self._clear_answer(st), advisory=self._advisory(),
                                 handover=None if self.core.handover is None
                                 else self.core.handover.view(time.monotonic_ns()),
                                 pause=self._pause_told(time.monotonic_ns()))

    RESUMED_TOLD_NS = 5_000_000_000

    HAND_BACK_TOLD_S = 3.0

    def _pause_told(self, now_ns: int) -> tuple[str, str] | None:
        core = self.core
        o, now = self.hand_back.offer, now_ns / 1e9
        if o is not None:
            if self.hand_back.how(now) == "press":
                return o["why"], "hand_press"
            if o["back"] is None:
                return o["why"], "hand_away"
            if self._arm_wait is None or now - o["back"] <= self.HAND_BACK_TOLD_S:
                return o["why"], "hand_back"
            return None  # the arming waits for something longer: that line instead
        if core.hold_for is not None:
            goal = self.goto.goal
            return core.hold_for, "press" if goal is not None and goal.press else "auto"
        if core.paused is not None:
            return core.paused["why"], "hand" if self.arbiter.lease_handoff is None else "auto"
        r = core.resumed
        return (r["why"], "resumed") if r is not None and 0 <= now_ns - r["ns"] <= self.RESUMED_TOLD_NS else None

    def _advisory(self) -> str | None:
        """The obstacle a DEGRADE or hand-driven survey session only shows (``advisory:<why>``), while armed."""
        return self.core.advisory_now() if self.core.phase == rt.READY else None

    def _clear_answer(self, st) -> str | None:
        """What became of this clear, for the top line (``stop_why.clear_answer``)."""
        return stop_why.clear_answer(st, getattr(self.host, "_state_rx_ns", None), self._clear_sent_ns, self._clear_seq,
                                     getattr(self.host, "last_dropped", {}).get("CLEAR_FAULTS"))

    def degrade_notes(self) -> list[str]:
        """The DEGRADE session's lines (plan 2.7, 2.8): open loop and the cap always, then what is switched off."""
        notes = [self.core.cap_note() + " · 바퀴 감시·탈출 보조 꺼짐"]
        one = self.scan_permit.single_wheel() if self.scan_permit is not None and hasattr(
            self.scan_permit, "single_wheel") else None
        if one is not None:
            notes.append(f"한쪽 바퀴 오도메트리(정확도 낮음) — {one} 바퀴와 조향각으로 위치 계산, 국소 지도·표시용")
        if self.lidar_note is not None:
            notes.append(f"라이다 미구성 · 장애물 정지 꺼짐 ({LIDAR_NOTES.get(self.lidar_note, self.lidar_note)})")
        elif self.lidar_view()["state"] == "unjudgeable":
            notes.append(f"라이다 판단 불가({self.lidar_view()['reason']}) → 장애물 정지 꺼짐")
        elif self.core.obstacle_advisory:
            notes.append("장애물 판정은 표시만 · 멈추지 않음(사람 판단)")
        return notes

    def close(self, now_ns: int) -> bool:
        """Leave the MCU disarmed: a DISARM written, a few cycles to let it out; then the device goes through the link's
        one release path (P4b-1 1-5). False: the recovery claim's release timed out (the run ends with a failure)."""
        stop = getattr(self, "_disk_stop", None)  # absent on a bridge built only for its close (tool tests)
        if stop is not None:
            stop.set()  # the free-space watcher ends with the session
        if self._gc_cb in gc.callbacks:
            gc.callbacks.remove(self._gc_cb)
        record = getattr(self, "_record", None)  # absent on a bridge built only for its close (tool tests)
        if record is not None and hasattr(self, "video_counts"):
            try:
                record.put_row({**self.video_summary(), "host_ns": now_ns})  # design 7: recorded only
            except Exception:  # noqa: BLE001 -- the summary never keeps the DISARM below from going out
                pass
        release = getattr(self.dev, "close", None)  # a test device without a release path: nothing to release
        try:
            gate = getattr(getattr(self, "core", None), "handover", None)  # absent on a close-only bridge (tests)
            held = None if gate is None or gate.opened else gate.disarm_hold(now_ns)
            if held is not None:
                # hub-started and never armed (the gate still shut): the closed console's brake is left to run out --
                # a DISARM now could cut it short (Codex PR-1a r1 P1-2); the hub's next child gates again
                self.close_stop = held
            elif getattr(self.dev, "ever_connected", True) is not False:
                # (never opened, or refused at its first opening: nothing to disarm, and no opening now -- 8.1)
                self.host.request_disarm(now_ns)
                disarm_seq = self.host.queued_disarm_seq()
                until = now_ns + int(HUB_CLOSE_WAIT_S * 1e9)
                k = 0
                while True:
                    now_ns = time.monotonic_ns()
                    self.dev.receive(self.host, now_ns)
                    self.dev.transmit(self.host, now_ns)
                    time.sleep(CYCLE_S)
                    k += 1
                    self.close_stop = disarm_answered(self.host.state, disarm_seq, self.host.health(now_ns).fresh)
                    if k >= 5 and (not self.hub_wait or self.close_stop is None or now_ns >= until):
                        break  # five cycles as before; a hub-started close waits on for the answer
            else:
                self.close_stop = "never_connected"
        except Exception as exc:  # noqa: BLE001 -- recorded for the hub, raised on as before
            self.close_stop = f"close_error:{type(exc).__name__}"
            raise
        finally:
            released = True if release is None else release("exit")  # even when the DISARM cycles failed (r3 P2-2)
        return released


HUB_CLOSE_WAIT_S = 1.0  # a hub-started close: how long the DISARM's answer is waited for (the hub's limit is 90 s)

RECORD_SCHEMA = "teleop_bridge_record/1"


def start_kernels() -> dict:
    """The obstacle and permission kernels for this session (2026-12-07, Jetson): numba when installed (warmed up
    now, before the loop), else the reference kept; the record header's ``kernels``. ``cache`` is the on-disk
    state before the warm-up (kernels.cache_state)."""
    from forklift_core import kernels

    cache = None
    if kernels.find_numba():
        try:
            cache = kernels.cache_state()
        except OSError as exc:  # the cache state is a note: unreadable, it stays unknown and the start goes on
            cache = {"error": f"{type(exc).__name__}: {exc}"}
    before = kernels.mode()
    try:
        mode = kernels.prefer_compiled()
        warm = kernels.warm_up()
        version = None
        if mode == "numba":
            import numba

            version = numba.__version__
    except Exception as exc:  # noqa: BLE001 -- numba found but not loadable here (Codex kernels r1 P2)
        if kernels._ASKED != "auto":
            raise  # FORKLIFT_KERNELS named a mode: it fails as asked, not silently replaced
        kernels.set_mode(before)  # auto: the session keeps the mode it had, and says why
        return {"mode": before, "numba": None, "warm_up_s": 0.0, "cache": cache,
                "error": f"{type(exc).__name__}: {exc}"[:300]}
    from forklift_core.perception.obstacle_grid import prefer_cells

    return {"mode": mode, "numba": version, "warm_up_s": round(float(warm), 3), "cache": cache, "map_cells": prefer_cells()}


def kernel_env_refusal(env) -> str | None:
    """The scan layer refreshes on a worker thread: FORKLIFT_KERNELS_DUAL and FORKLIFT_PERF_DUMP wrap the kernels in
    decorators that switch the process-wide kernel mode, so off the main thread they would run a mode the session did
    not choose or record (Codex kernels r2 P2; Isaac's threaded layer worker refuses the same pair)."""
    named = [k for k in ("FORKLIFT_KERNELS_DUAL", "FORKLIFT_PERF_DUMP") if env.get(k)]
    if not named:
        return None
    return (f"{' and '.join(named)} cannot be used with the teleop bridge: its scan layer refreshes on a worker thread "
            "and those decorators change process-wide state off the main thread")


def kernel_note(head: dict) -> str | None:
    """The console's start line about the kernels: a slow kernel always, a compile at start when it happened
    (a new deploy drops the cache), nothing on a warm start."""
    if head["mode"] != "numba":
        why = f"numba 로드 실패({head['error']})" if head.get("error") else "numba 없음"
        return (f"느린 커널({head['mode']}) — {why}: 새 snapshot 마다 허가 계산이 길어 무장 중 loop_slow 가 날 수 "
                "있음 · perf extra(numba) 설치 권장")
    cache = head.get("cache") or {}
    if cache.get("fresh", 0) < cache.get("modules", 0):
        return (f"커널 numba {head['numba']} · 시작 때 컴파일 {head['warm_up_s']:.1f} s(캐시 없음 또는 새 배포로 "
                "무효) — 다음 시작부터 짧음")
    return None
VEHICLE_YAML = REPO / "config" / "real" / "vehicle.yaml"
BRIDGE_PARAMS_YAML = REPO / "config" / "real" / "teleop_bridge.yaml"
SAFETY_WATCH_YAML = REPO / "config" / "real" / "safety_watch.yaml"
LIDAR_YAML = REPO / "config" / "real" / "lidar.yaml"
TELEOP_PARTS_YAML = REPO / "config" / "real" / "teleop_parts.yaml"
BATTERY_YAML = REPO / "config" / "real" / "battery.yaml"
LIFT_TIMED_YAML = REPO / "config" / "real" / "lift_timed.yaml"
LIDAR_NOTES = {"not_given": "스캔 소켓 없음", "mount_unmeasured": "장착 미측정", "socket_bind_failed": "소켓 바인딩 실패"}


def _file_identity_path(path) -> dict:
    try:
        return {"path": str(Path(path).resolve().relative_to(REPO))}
    except ValueError:
        return {"path": str(path)}


def _file_identity(path: Path) -> dict:
    data = Path(path).read_bytes()
    return {**_file_identity_path(path), "sha256": hashlib.sha256(data).hexdigest()}


def _battery_head() -> dict:
    """The record header's battery scale (battery plan 3): the file by hash and the values the screen converted with, or
    why there were none. Rows keep the raw reading only."""
    try:
        head = _file_identity(BATTERY_YAML)
    except OSError as error:
        return {**_file_identity_path(BATTERY_YAML), "scale": None, "error": str(error)}
    try:
        return {**head, "scale": dataclasses.asdict(load_battery_scale(BATTERY_YAML))}
    except ValueError as error:
        return {**head, "scale": None, "error": str(error)}


def lidar_setup(scan_socket, lidar_mount, lidar_mask, *, degrade: bool):
    """The lidar's mount and mask for the scan permit: ``(scan_args, note)`` -- ``scan_args`` None for no lidar, with
    ``note`` saying why when the session goes on without one -- or 2 when the start is refused. A mount config/real/
    lidar.yaml has not measured starts the session without the lidar, DEGRADE (plan 2.8) or not (user 2026-12-05:
    warn and go on; a non-DEGRADE session then has no scan and does not drive, and the console says so). A mount or
    mask given and malformed is refused either way."""
    if scan_socket is None and lidar_mount is not None:
        print("--lidar-mount needs --scan-socket", file=sys.stderr)
        return 2
    if scan_socket is None:
        return None, None
    import bridge_scan

    try:
        if lidar_mount is not None:
            return (bridge_scan.parse_mount(lidar_mount), bridge_scan.parse_mask(lidar_mask)), None
        # PR 7 design 4: the mount and mask's one source is config/real/lidar.yaml -- used only once S7 has
        # measured it (measured: true); until then the mount is given here, as before
        from forklift_core.sensors.lidar_cfg import load_lidar_config

        lid = load_lidar_config()
        if not lid.mount_measured:
            if lidar_mask:
                bridge_scan.parse_mask(lidar_mask)  # a mask given is checked even when the lidar is left out
            print("teleop_bridge: config/real/lidar.yaml's mount is not measured (S7): no lidar"
                  + ("" if degrade else " -- a non-DEGRADE session does not drive without it (give --lidar-mount)"),
                  file=sys.stderr)
            return None, "mount_unmeasured"
        mask = bridge_scan.parse_mask(lidar_mask) if lidar_mask else [
            (math.degrees(a), math.degrees(b)) for a, b in lid.mask_rad]
        return (lid.mount, mask), None
    except ValueError as exc:
        print(str(exc), file=sys.stderr)
        return 2


def lidar_mount_head(scan_args, given: bool, load_lidar=None) -> tuple[dict | None, str | None]:
    """``(what the record's header holds of the LiDAR's mount, the console's line or None)``: the mount the scans are placed with and
    where it is from, and config/real/lidar.yaml's beside it when ``--lidar-mount`` gave another -- told, never refused (the truck's of 2026-12-30:
    the scans lay 1.2 deg off the file's angle, the map was built with the file's, and nothing said so)."""
    if scan_args is None:
        return None, None
    from teleop_slam import MOUNT_TOL

    def told(m):
        return {"x_m": round(m[0], 4), "y_m": round(m[1], 4), "z_m": round(m[2], 4), "yaw_deg": round(math.degrees(m[3]), 3)}

    used = [float(v) for v in scan_args[0]]
    head = {**told(used), "from": "--lidar-mount" if given else "lidar.yaml"}
    if not given:
        return head, None
    if load_lidar is None:
        from forklift_core.sensors.lidar_cfg import load_lidar_config as load_lidar
    try:
        own = [float(v) for v in load_lidar().mount]
    except Exception:  # noqa: BLE001 -- the file unreadable: the mount given is used all the same
        return {**head, "file": None}, None
    off = [a - b for a, b in zip(used, own, strict=True)]
    off[3] = math.remainder(off[3], math.tau)
    head["file"] = told(own)
    if all(abs(d) <= MOUNT_TOL for d in off):
        return head, None
    return head, (f"라이다 장착값을 실행 인자(--lidar-mount)에서 받아 lidar.yaml 과 다릅니다: 방향 {head['yaw_deg']:.1f}°(파일 {head['file']['yaw_deg']:.1f}°), "
                  f"위치 차 {1000 * math.hypot(*off[:3]):.0f} mm · 지도와 어긋날 수 있으니 인자를 빼고 다시 켜세요")


def slam_live_setup(args, *, vehicle, media, record, load_lidar=None):
    """Teleop console f-2: the SLAM thread (``teleop_slam.LiveSlam``, not started -- the CLI starts it after the
    server) for a session whose start status is ``starting``. Its SDK socket is ``--sdk-socket``, else
    ``scan_sdk.sock`` beside ``--scan-socket`` (the scan service makes both in one folder, deploy/jetson/README.md);
    the child bridge's ``--out`` is ``<record stem>.slam_bridge`` beside the record, its stderr
    ``<record stem>.slam_bridge.stderr``. The
    odometry is the survey build's (``survey_build.OdomSteps`` with ``odom_params``) on the vehicle the bridge loaded;
    the rear offset comes with the site (the loader child), the laser from ``lidar.yaml``'s mount."""
    import teleop_slam

    from forklift_core.live.survey_build import RUN_STATE_DELAY_S, OdomSteps, odom_params

    if load_lidar is None:
        from forklift_core.sensors.lidar_cfg import load_lidar_config as load_lidar
    lid = load_lidar()
    sdk = args.sdk_socket or str(Path(args.scan_socket).with_name("scan_sdk.sock"))
    rec = Path(args.record).resolve()
    folder, stem = rec.parent, rec.stem  # named after the record: another record in the same folder is another one
    out_dir, bundle_root = folder / f"{stem}.slam_bridge", args.bundle_root

    def launch(site):
        return teleop_slam.ChildBridge(
            teleop_slam.child_argv(bundle_root=bundle_root, out_dir=out_dir, map_id=site.map_id,
                                   registration_id=site.registration_id),
            stderr_path=folder / f"{stem}.slam_bridge.stderr")

    return teleop_slam.LiveSlam(inputs=teleop_slam.SlamInputs(), media=media,
                                # the link's bounds come converted from RAW (hostclock, v3): the budget on their length
                                steps=OdomSteps(vehicle, odom_params(vehicle), mono_budget_s(RUN_STATE_DELAY_S)),
                                start_ns=time.monotonic_ns(),
                                launch=launch, connect=teleop_slam.connect_unix,
                                feed_open=lambda: teleop_slam.SdkFeed(sdk, lid), lidar_mount=lid.mount,
                                record=None if record is None else record.put_row)


def host_commit() -> str | None:
    """The host's commit (plan 2.8's deployment pair), None outside a git checkout."""
    import subprocess

    try:
        out = subprocess.run(["git", "-C", str(REPO), "rev-parse", "HEAD"], capture_output=True, text=True,
                             timeout=5, check=True)
    except (OSError, subprocess.SubprocessError):
        return None
    return out.stdout.strip() or None


def arm_failed_text(detail: dict, after: str = "request") -> str:
    """The console's line for an ARM that failed in a DEGRADE session (plan 1.1-1.2); ``after`` "armed": the MCU
    answered ARMED and the first zero DRIVE was never confirmed."""
    why = str(detail.get("reason") or "")
    if after == "armed":
        how = {"arm_timeout": "시간 초과", "zero_expired": "송신 전 만료"}.get(why, f"보드 {why}")
        return f"무장 뒤 첫 정지 명령 확인 없음({how}) · 다시 무장하세요"
    if why == "arm_timeout":
        last = detail.get("last_reject")
        if last in (None, "none"):
            return "ARM 응답 없음 · 원인 미확인(구형 펌웨어일 수 있음)"
        return f"ARM 응답 없음 · 보드의 마지막 거부 사유 {last}"
    if why.startswith("rejected: "):
        return f"ARM 거부 · {why[len('rejected: '):]}"
    return f"ARM 실패 · {why}"


def teleop_identity(degrade: bool, duty_cap: float, lidar_note: str | None, parts=None) -> dict:
    """The record header's teleop part (plan 2.8): DEGRADE or not, the cap at start, the parts file, the host commit
    and why there is no lidar."""
    return {"degrade": degrade, "duty_cap": rt.clamp_duty_cap(duty_cap) if degrade else None,
            "parts": (None if not degrade else _file_identity(TELEOP_PARTS_YAML) if parts is None
                      else {**_file_identity_path(parts.path), "sha256": parts.sha256}),  # the bytes the session parsed
            "host_commit": host_commit(),
            "lidar": lidar_note}


def recovery_start(record, *, recorded: bool = True) -> tuple[dict, str | None, str | None]:
    """The recovery record as the session starts on it (lead assignment 2026-12-07: read by the bridge instead of the
    operator's ``--no-open-recovery``): (the record header's summary, the terminal warning or None, the console note or
    None). An open or unreadable record is warned about and shown; it never refuses (the truck may be driven out of a
    recovery by hand -- the operator sees that the forks may be caught). ``record``: a ``recovery_record`` read;
    ``recorded``: the session writes a record (else the console says the warning is in the terminal log only)."""
    kept = "기록됨" if recorded else "터미널 로그에만 남음"
    st = record.status
    if st == "open":
        opened = record.opened or {}
        reason = opened.get("reason")
        summary = {"status": st, "recovery_id": record.recovery_id, "generation": record.generation,
                   "reason": reason, "opened_unix": opened.get("time_unix")}
        rid = (record.recovery_id or "")[:8]
        return (summary,
                f"teleop_bridge: an open recovery record ({reason}, {rid}): the forks may be caught -- going on "
                "(not a refusal, recorded)",
                f"시작 때 열린 복구 기록이 있었습니다({reason}, {rid}) — 포크가 팔레트에 걸려 있을 수 있습니다. "
                f"막지 않고 계속, {kept}")
    if st == "broken":
        return ({"status": st, "error": record.error},
                f"teleop_bridge: the recovery record cannot be read ({record.error}) -- going on (recorded)",
                f"시작 때 복구 기록을 읽을 수 없었습니다({record.error}) — 막지 않고 계속, {kept}")
    if st == "closed":
        return {"status": st, "generation": record.generation}, None, None
    return {"status": st}, None, None


@dataclasses.dataclass(frozen=True)
class LoadedConfig:
    """The vehicle (with its chassis model) and the bridge parameters as parsed from one read of each file, with the
    content hashes of exactly those bytes (Codex warn r2 P1: a file read again could differ from what was parsed)."""
    vehicle: object
    params: object
    hashes: dict  # vehicle, chassis_model, bridge_params -> sha256


def load_config_once() -> LoadedConfig:
    """Read vehicle.yaml, the chassis model it names and teleop_bridge.yaml once each; parse and hash those bytes.
    Raises OSError / ValueError / yaml.YAMLError when one cannot be read or parsed."""
    import yaml

    vpath = Path(VEHICLE_YAML).resolve()
    vbytes = vpath.read_bytes()
    vdata = yaml.safe_load(vbytes.decode("utf-8"))
    if not isinstance(vdata, dict) or not isinstance(vdata.get("chassis_model"), str):
        raise ValueError("vehicle config must name its chassis_model file")
    cbytes = (vpath.parent / vdata["chassis_model"]).resolve().read_bytes()
    vehicle = real_vehicle_from_mapping(vdata, yaml.safe_load(cbytes.decode("utf-8")))
    pbytes = Path(BRIDGE_PARAMS_YAML).read_bytes()
    params = rt.load_bridge_params(BRIDGE_PARAMS_YAML, vehicle, text=pbytes.decode("utf-8"))
    return LoadedConfig(vehicle, params, {"vehicle": hashlib.sha256(vbytes).hexdigest(),
                                          "chassis_model": hashlib.sha256(cbytes).hexdigest(),
                                          "bridge_params": hashlib.sha256(pbytes).hexdigest()})


def config_identity(profile_path: str | None, profile_bytes: bytes | None = None) -> dict:
    """What the record was made with (D4 design 2, lead 2026-11-15): the vehicle file with its calibration id, the
    bridge's encoder-speed premises and the drive profile, each by content hash -- an analysis given another file
    is refused instead of silently using different numbers."""
    vehicle = {**_file_identity(VEHICLE_YAML), "calibration_id": load_real_vehicle(VEHICLE_YAML).calibration_id,
               "chassis_model": _file_identity(chassis_model_path(VEHICLE_YAML))}  # the file vehicle.yaml names
    out = {"vehicle": vehicle, "bridge_params": _file_identity(BRIDGE_PARAMS_YAML), "profile": None}
    if profile_path is not None:
        import yaml

        # the same bytes give the hash and the parsed name -- the CLI passes the bytes it parsed for the run itself
        # (Codex #530 P2: a file read twice could change between the two reads)
        data = Path(profile_path).read_bytes() if profile_bytes is None else profile_bytes
        ident = _file_identity(Path(profile_path))
        ident["sha256"] = hashlib.sha256(data).hexdigest()
        out["profile"] = {**ident, "name": (yaml.safe_load(data) or {}).get("name")}
    return out


OVERRUN_TOLERANCE_NS = 2_000_000  # a cycle starting this much past its slot counts as an overrun


def on_sigterm(stop_asked: dict):
    """SIGTERM (the service manager's stop) only asks: the loop ends at a cycle's boundary and the close disarms and
    writes the footer -- never an exception in the middle of a frame. Returns the handler it replaced (None: not the
    main thread, nothing installed)."""
    import signal
    import threading

    if threading.current_thread() is not threading.main_thread():
        return None

    def ask(signum, frame):  # noqa: ARG001
        stop_asked["v"] = True

    return signal.signal(signal.SIGTERM, ask)


def restore_sigterm(prev) -> None:
    if prev is not None:
        import signal

        signal.signal(signal.SIGTERM, prev)


def freeze_startup() -> dict:
    """The start-up's objects out of every later collection, once before the first cycle, as the operating run does
    (real_run.Runner.run): the Jetson 2026-12-07 (numba loaded, teleop_20261207_211319) had one generation-2
    collection of 208 ms inside a cycle. Returns what the record keeps."""
    t = time.perf_counter()
    gc.collect()
    gc.freeze()
    return {"t": "gc_freeze", "collect_ms": round((time.perf_counter() - t) * 1e3, 3), "frozen": gc.get_freeze_count()}


def run(bridge: Bridge, *, duration_s: float | None, clock=time.monotonic_ns, sleep=time.sleep,
        stop=lambda: False, rotate_s: float | None = None, idle=lambda: True, keep_frozen: bool = False) -> list[int]:
    """The 50 Hz wall-clock loop. Every cycle starts at least a period after the previous one started; a late start
    is counted and the schedule restarts from it -- no catching up (Codex impl P2-6: two cycles 5 ms apart each took
    a 20 ms slew). ``stop()``: true ends the loop at a cycle's boundary (SIGTERM from the service manager; the close
    then disarms and writes the footer). ``rotate_s``: after this long the loop ends at the first cycle where
    ``idle()`` holds (the truck not armed) -- the boot service's record rotation, never in the middle of a drive (Codex
    teleop r2 P2). ``keep_frozen``: what the session keeps leaves the collections as its start-up did (``KeptFrozen``).
    Returns the start times (tests)."""
    period = int(CYCLE_S * 1e9)
    t0 = clock()
    kept = KeptFrozen(t0) if keep_frozen else None
    slot = t0
    starts: list[int] = []
    for _ in itertools.count():
        now = clock()
        if (duration_s is not None and now - t0 >= duration_s * 1e9) or stop():
            break
        if rotate_s is not None and now - t0 >= rotate_s * 1e9 and idle():
            break
        if now - slot > OVERRUN_TOLERANCE_NS:
            bridge.overruns += 1
        if getattr(getattr(bridge, "dev", None), "ended", None) is not None:
            break  # the link ended (its recovery claim lost, or a release timed out): nothing more can be sent
        starts.append(now)
        bridge.beat_ns = time.monotonic_ns()  # the console hub's look at a loop that stopped turning (``alive_view``)
        bridge.cycle(now)
        if kept is not None:
            bridge.rss_mb = kept.tick(now)
        slot = now + period  # from this cycle's actual start
        delay = (slot - clock()) / 1e9
        if delay > 0:
            sleep(delay)
    bridge.beat_ns = None  # the close takes as long as it takes (the hub's own stop limit judges it)
    return starts


def alive_view(bridge) -> dict:
    """``GET /api/v1/alive``, on the server's thread: how long ago the main loop last turned (None before its first
    cycle and once it has ended). No lock and not the link's clock: the main thread may be stuck holding either."""
    beat = getattr(bridge, "beat_ns", None)
    s = getattr(getattr(getattr(bridge, "core", None), "host", None), "state", None)
    return {"loop_age_s": None if beat is None else round((time.monotonic_ns() - beat) / 1e9, 3),
            "stacks": STACKS_ARMED["v"],
            # the last STATE the loop took in, for the hub's log
            "board": None if s is None else {
                "mode": s.mode.name, "arm_gen": s.arm_gen, "faults": int(s.fault_flags), "mcu_time_us": s.mcu_time_us,
                "wheel_rad_s": [round(float(s.wheel_rate_left_rad_s), 3), round(float(s.wheel_rate_right_rad_s), 3)],
                "counts": [s.wheel_count_left, s.wheel_count_right]}}


STACKS_ARMED = {"v": False}


def arm_stacks() -> None:
    """SIGUSR1 writes the main thread's Python stack on stderr, from the signal itself: also while it waits for a lock
    (the console hub asks before it ends a stuck console). A signal to the process is the main thread's to take; the
    other threads run on meanwhile, and reading their stacks crashed the process before the stuck one was written."""
    import faulthandler
    import signal
    import threading

    if threading.current_thread() is threading.main_thread():
        faulthandler.register(signal.SIGUSR1, all_threads=False, chain=False)
        STACKS_ARMED["v"] = True


def start_camera(bridge, store, record, *, opener=None):
    """Teleop console (b): the D435i colour picture, opened once before the console starts (tools/teleop_camera
    open_camera: its own thread, a deadline). Opened: the display attached and its worker started, a record row; not
    opened: the console starts without it, a note for the session and a record row -- the drive is the same either
    way. Returns (``OpenedCamera`` or None, the close the session's cleanup calls after the DISARM or None) -- past
    the open's deadline the camera may still be opening, and what it opens is closed then too."""
    import teleop_camera

    if opener is None:
        def opener():
            return teleop_camera.open_camera(
                store, epoch=bridge.epoch, hold_factory=teleop_camera.hold_from_files,
                model_of=lambda owner: teleop_camera.model_from_files(owner, vehicle_yaml=VEHICLE_YAML,
                                                                     lift=bridge.vehicle.lift),
                depth_of=_depth_binder(store, bridge.epoch, bridge.fork_shown))
    def off(why) -> None:
        print(f"teleop_bridge: the camera picture is off ({why})", file=sys.stderr, flush=True)
        bridge.start_notes.append(f"카메라 없음({why}) — 조종은 그대로")
        if record is not None:
            record.put_row({"t": "camera", "on": False, "why": str(why), "host_ns": time.monotonic_ns()})

    try:
        camera = opener()
    except teleop_camera.CameraUnavailable as why:
        off(why)
        return None, None if why.late is None else why.late.close
    reset = getattr(camera, "reset", None)
    rgb = "color" not in ((reset or {}).get("still_missing") or [])
    if not rgb:
        # #27 (Codex r3 P2-3): the colour stayed silent after the open's reset -- its display is neither started nor
        # attached and its tap removed, so a late colour frame is never published; the depth picture goes on
        owner = getattr(camera.hold, "owner", None)
        if owner is not None:
            owner.color_tap = None
    else:
        if callable(getattr(camera.display, "tick", None)):
            # before its worker starts: no frame published unregistered (Codex impl r1 P2-6)
            camera.display.gated = True
        try:
            camera.display.start()
        except Exception as exc:  # noqa: BLE001 -- its worker could not start: closed here, the console starts
            camera.display.stop()
            teleop_camera.close_quietly(camera.hold)
            off(f"{type(exc).__name__}: {exc}")
            return None, None
        bridge.attach_display(camera.display)
    depth_why = camera.depth_why
    if camera.depth is not None:
        try:  # teleop console (d): its own worker; a failure here is the depth picture's only (Codex plan P2)
            camera.depth.start()
        except Exception as exc:  # noqa: BLE001
            camera.depth.stop()
            owner = getattr(camera.hold, "owner", None)
            if owner is not None:
                owner.depth_tap = None
            camera.depth, depth_why = None, f"{type(exc).__name__}: {exc}"
        else:
            bridge.attach_display(camera.depth)
    if camera.depth is None:
        bridge.start_notes.append(f"깊이 화면 없음({depth_why or 'not_made'}) — 조종은 그대로")
    if camera.model is None:
        bridge.start_notes.append(f"카메라 위치를 읽지 못해 화면 위 겹쳐 그리기 없음({camera.model_why})")
    if reset is not None:  # #27: the open's one hardware reset
        still = list(reset.get("still_missing") or [])
        bridge.start_notes.append(f"카메라 재설정 1회(첫 표본 없음: {','.join(reset['missing'])})"
                                  + (f" — 아직 없음: {','.join(still)}" if still else " — 정상"))
    if record is not None:
        record.put_row({"t": "camera", "on": True, "width": camera.width, "model": camera.model,
                        "model_why": camera.model_why, "depth": camera.depth is not None, "depth_why": depth_why,
                        "reset": reset, "host_ns": time.monotonic_ns()})
    return camera, camera.hold.close


def _fork_shown(vehicle):
    """Shown only: without it the page has no height, and the drive is the same."""
    try:
        from forklift_core.live.fork_shown import ForkShown
        from forklift_core.plant.lift_timed import load_lift_timed

        lift = getattr(vehicle, "lift", None)
        return ForkShown(load_lift_timed(LIFT_TIMED_YAML), 1 if lift is None else int(lift.value("duty_sign") or 1)).start()
    except Exception as exc:  # noqa: BLE001
        print(f"teleop_bridge: no fork height ({type(exc).__name__}: {exc})", file=sys.stderr, flush=True)
        return None


def _depth_binder(store, epoch, forks=None):
    """Teleop console (d): the depth display made here, before the camera's opening thread, so that thread only binds
    it to the owner within the open's deadline (Codex depth r1 P2); a display that could not be made is that thread's
    depth reason, never the colour picture's."""
    try:
        import teleop_depth

        display = teleop_depth.DepthDisplay(store, epoch=epoch)
    except Exception as exc:  # noqa: BLE001
        made = exc

        def depth_of(owner):
            raise made
        return depth_of

    spare = [display]

    def depth_of(owner):
        # the one made here for the first owner; a fresh one for an owner opened again after a #27 reset (its frame
        # numbers start over -- Codex #27 r1 P2-6)
        d = spare.pop() if spare else teleop_depth.DepthDisplay(store, epoch=epoch)
        d.loss_probe = owner.loss_probe
        d.forks, d.intrinsics = forks, lambda: owner.depth_intrinsics
        return d
    return depth_of


def rotation_idle(bridge) -> bool:
    """The record rotation's moment (Codex teleop r3/r4 P2): the arbiter not armed and the MCU's own last STATE
    neither ARMED nor STOPPING (or no STATE at all) -- never while it still brakes; a board resting in FAULT or ESTOP
    rotates (nothing of ours moves it)."""
    from forklift_core.mcu_link.messages import Mode

    st = bridge.host.state
    return not bridge.arbiter.armed and (st is None or st.mode not in (Mode.ARMED, Mode.STOPPING))


def session_degrade(*, no_degrade: bool, surveying: bool, profile) -> bool:
    """DEGRADE unless ``--no-degrade``; a survey and a profile always drive as before (plan 2.8: the survey's
    odometry rebuild, the profile's trials, rest on every part -- DEGRADE surveys: later)."""
    return not no_degrade and not surveying and not profile


GOTO_DRIVE = REPO / "tools" / "goto_drive.py"


def goto_permit_link(drive_meta, scan_permit, vehicle, core=None, link_path=None, *, explore: bool = False,
                     link=None) -> bool:
    """Drive to a spot (plan D3/D6) and the autonomous survey (``explore``, plan 2026-12-22-explore-steer-link): with a
    drive map or in a ``--survey-explore`` session only, the permit reads the loose link (config/real/steer_link.yaml,
    the table the goto client steers by) -- its odometry turns on the link's wheel, and both arc checks of the core
    cover the wheels' band behind the link (Codex BC r1 P1-4); every other session keeps the rigid reading. ``link``: the table
    already read (the survey header's). True when it was set."""
    if (drive_meta is None and not explore) or scan_permit is None:
        return False
    from forklift_core.plant import steer_link

    if link is None:
        link = steer_link.load(link_path) if link_path else steer_link.load()
    base = vehicle.steering.wheelbase_m
    scan_permit.set_link(link, base)
    if core is not None:
        core.link_band = lambda q: steer_link.wheel_curvature_band(link, q, base)
    return True


def hand_table(link_path=None):
    """``(the loose link's table, None)``, or ``(None, why)``: whatever is wrong with the file, the truck drives on."""
    from forklift_core.plant import steer_link

    try:
        return (steer_link.load(link_path) if link_path else steer_link.load()), None
    except Exception as exc:  # noqa: BLE001
        print(f"teleop_bridge: the steering table is not read ({exc}): the pose turns by the motor's angle", file=sys.stderr)
        return None, str(exc)


def survey_turns(explore_link, table) -> dict:
    """What a survey's header says its odometry turns by, for its map build: the table alone (exploring), or it and the rear wheels
    as the console's pose does (driven by hand); without a table nothing -- the motor's angle, live too."""
    if explore_link is not None:
        return {"steer_link": explore_link.spec()}
    return {} if table is None or table[0] is None else {"steer_link": table[0].spec(), "turn_wheels": True}


def hand_turn_link(drive_meta, scan_permit, vehicle, *, exploring: bool, record=None, table=None) -> bool:
    """Hand driving without a map, a survey too: the pose turns on the loose link's table and the rear wheels
    (``ScanPermit.set_turn``), not on the motor's angle. ``table``: ``hand_table``'s answer already had (the one in the
    survey's header, which its map build turns by). A table that cannot be read is a warning: it drives on as before. A drive map
    and an exploring survey have their own rule (``goto_permit_link``)."""
    if drive_meta is not None or exploring or scan_permit is None or not hasattr(scan_permit, "set_turn"):
        return False
    link, why = table or hand_table()
    if link is None:
        if record is not None:
            record.put_row({"t": "turn_table", "ok": False, "why": why})
        return False
    scan_permit.set_turn(link, vehicle.steering.wheelbase_m)
    if record is not None:
        record.put_row({"t": "turn_table", "ok": True, "label": link.label})
    return True


def set_wheel_split(core, vehicle, link_path=None) -> bool:
    """Every closed-loop session: the rear wheels' speeds split for the turn the measured steering makes through the
    loose link's table, not the commanded angle's (2026-12-22, three current stops at full lock). True when set."""
    if core.degrade:
        return False
    from forklift_core.plant import steer_link

    link = steer_link.load(link_path) if link_path else steer_link.load()
    core.wheel_split = steer_link.WheelSplit(link, vehicle.steering.wheelbase_m)
    return True


def goto_permit_fallback(drive_meta, scan_permit, *, real: bool, path=None, dmap=None) -> bool:
    """Drive to a spot (a) (docs/plans/2026-12-22-goto-permit-survey-fallback.md): with a drive map only, the strict
    permit's survey fallback -- the settings (config/real/goto_permit_fallback.yaml: the real truck's look bounds or
    the model's) and the drive map's grid. True when it was set."""
    if drive_meta is None or scan_permit is None or not hasattr(scan_permit, "set_fallback"):
        return False
    from forklift_core.survey import permit_fallback as pf

    cfg = pf.load_config(path or REPO / "config" / "real" / "goto_permit_fallback.yaml", real=real)
    if dmap is None:
        import teleop_site_map

        from forklift_core.survey.goto import DriveMap

        map_id, data, origin, res = teleop_site_map.read_bundle(drive_meta["bundle"], drive_meta["map_id"])
        dmap = DriveMap(data, tuple(origin), float(res), tuple(drive_meta["zone"]), map_id)
    scan_permit.set_fallback(cfg, dmap)
    return True


class GotoChild:
    """Drive-to-spot plan D5: the goto client on this console's port, known by ``token`` (its environment, never its
    command line); its report beside the record (or in the working folder). One that ends while the console runs (its
    connection closed, an error) is started again after ``AGAIN_S``, longer each time it ends young: without it nothing
    tells where the truck is on the map, and a truck with a pallet on its forks waits for a console started anew."""

    AGAIN_S, AGAIN_MAX_S, YOUNG_S = 2.0, 30.0, 60.0

    def __init__(self, args, port: int, token: str, record, goto=None):
        self.args, self.port, self.token, self.record, self.goto = args, int(port), token, record, goto
        self.out = (Path(args.record).resolve().parent if args.record else Path.cwd()) / "goto_drive.json"
        self.n, self.ending, self.lock = 0, threading.Event(), threading.Lock()
        self.proc = self._start()
        threading.Thread(target=self._keep, name="goto-child", daemon=True).start()

    def argv(self) -> list[str]:
        # each start's report under its own name: what the one before it did stays
        self.last = out = self.out if self.n <= 1 else self.out.with_name(f"goto_drive_{self.n}.json")
        return [sys.executable, str(GOTO_DRIVE), "--port", str(self.port), "--drive-map", str(self.args.drive_map),
                "--here", str(Path(self.args.drive_map).resolve().parent / "goto_here.json"),
                "--report", str(out), "--vehicle", str(VEHICLE_YAML)]

    def _start(self):
        import subprocess

        self.n += 1
        argv = self.argv()
        proc = subprocess.Popen(argv, env={**os.environ, "FORKLIFT_GOTO_TOKEN": self.token}, stdin=subprocess.DEVNULL)
        self._row(pid=proc.pid, report=argv[argv.index("--report") + 1])
        return proc

    def _row(self, **what) -> None:
        if self.record is not None:
            self.record.put_row({"t": "goto_child", **what, "host_ns": time.monotonic_ns()})

    def _keep(self) -> None:
        wait_s = self.AGAIN_S
        while True:
            began, proc = time.monotonic(), self.proc
            code = proc.wait()
            if self.ending.is_set():
                return
            wait_s = min(2.0 * wait_s, self.AGAIN_MAX_S) if time.monotonic() - began < self.YOUNG_S else self.AGAIN_S
            print(f"teleop_bridge: the goto client ended ({code}); again in {wait_s:.0f} s", file=sys.stderr, flush=True)
            why = self._why(code)
            self._row(ended=code, why=why, again_s=wait_s)
            if self.goto is not None:
                self.goto.child_gone = {"why": why, "times": self.n, "again_s": wait_s}
            while not self.ending.wait(wait_s):
                with self.lock:  # never one more after ``stop``
                    if self.ending.is_set():
                        return
                    try:
                        self.proc = self._start()
                        break
                    except OSError as exc:
                        print(f"teleop_bridge: the goto client did not start: {exc}", file=sys.stderr, flush=True)
            if self.ending.is_set():
                return

    def _why(self, code: int) -> str:
        """For the page: the client's own word on why it ended, or how it was ended."""
        try:
            return self.last.with_suffix(".end").read_text(encoding="utf-8")[:200].translate({ord(c): " " for c in "<>&"})
        except (OSError, UnicodeDecodeError):
            return f"신호 {-code}" if code < 0 else f"종료 코드 {code}"

    def stop(self, wait_s: float = 5.0) -> None:
        """The goto client ends with the console: asked first, killed after ``wait_s``."""
        import subprocess

        self.ending.set()
        with self.lock:
            proc = self.proc
        if proc.poll() is None:
            proc.terminate()
            try:
                proc.wait(wait_s)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()


def start_explorer(args, port: int, survey_folder, record):
    """``--start-explorer``: the autonomous survey's explorer on this console's port, its report beside the record."""
    import explorer_child

    report = explorer_child.report_path(args.record, survey_folder)
    from teleop_site_map import rear_offset_from

    child = explorer_child.ExplorerChild(explorer_child.explorer_argv(port, report), report=report, record=record,
                                         unseen=explorer_child.unseen_path(survey_folder), ahead_m=rear_offset_from(VEHICLE_YAML))
    child.start()
    return child


def site_map_loader(args, map_start, surveying: bool, store, media):
    """Teleop console (c): the session's survey map loader, or None (no map asked for, a survey drive, or no bundle
    root). It loads off the cycle and, once it has the map, puts the PNG where the server serves it and attaches the
    map to the media worker; a refusal is one note. Every parse (the pointer, the registry, the bundle, the chassis for
    the rear offset) and the PNG encoding run in a child interpreter: none of them holds this process's GIL against the
    20 ms cycle (Codex impl r3 P2-2)."""
    import teleop_site_map

    if args.no_site_map or surveying:
        return None
    if args.map_bundle is not None:
        argv = teleop_site_map.child_argv(vehicle=VEHICLE_YAML, check_folder=args.map_bundle, check_start=map_start,
                                           drive_map=getattr(args, "drive_map", None),
                                           drive_area=getattr(args, "drive_area", None))
    elif args.bundle_root:
        argv = teleop_site_map.child_argv(vehicle=VEHICLE_YAML, bundle_root=args.bundle_root)
    else:
        return None

    def load():
        return teleop_site_map.load_in_child(argv)

    def ready(site):
        store.put_static(site.url, "image/png", site.png)
        media.attach_site(site, site.rear_offset_m)

    return teleop_site_map.SiteMapLoader(load, ready)


def main(argv=None) -> int:
    """SIGTERM is turned into a stop request for the whole session -- before the record exists until its close is
    done (Codex teleop r1 P2-1) -- so a service stop ends the way the session's own end does."""
    stop_asked = {"v": False}
    prev = on_sigterm(stop_asked)
    try:
        return _main(argv, stop_asked)
    finally:
        restore_sigterm(prev)


def _main(argv, stop_asked: dict) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--device", required=True)
    ap.add_argument("--baud", type=int, choices=sorted(_BAUDS))
    for name in ("empty_forks", "forks_clear", "lift_low", "no_open_recovery"):
        # the old start statements: still taken so an old command line runs, and change nothing (2026-12-07)
        ap.add_argument("--" + name.replace("_", "-"), action="store_true", help=argparse.SUPPRESS)
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--web-root", default=str(REPO / "console" / "web"))
    ap.add_argument("--record")
    ap.add_argument("--markers", action="store_true")
    ap.add_argument("--no-safety-watch", action="store_true",
                    help="turn the real truck's safety watch off (config/real/safety_watch.yaml; on by default)")
    ap.add_argument("--profile", help="drive profile YAML (G6): Enter on this terminal starts a trial; needs --record")
    ap.add_argument("--duration-s", type=float)
    ap.add_argument("--hub-fd", type=int, default=None,
                    help="the console hub's pipe (plan 2026-12-10-console-hub 3): the close's stop verdict as one line")
    ap.add_argument("--handover-gate", action="store_true",
                    help="hub-started: no ARM and no automatic DISARM until this connection saw the truck stand")
    ap.add_argument("--record-min-free-gb", type=float,
                    help="pause the record (the session goes on) once the free space under it falls below this")
    ap.add_argument("--rotate-s", type=float,
                    help="end the session after this many seconds at the first cycle the truck is not armed (the boot "
                         "service starts the next one with a new record; never in the middle of a drive)")
    ap.add_argument("--no-degrade", action="store_true",
                    help="the session as before parts could go missing (docs/plans/2026-12-04-teleop-degraded-parts.md:"
                         " every part required; a survey always drives this way)")
    ap.add_argument("--obstacle-stop", action="store_true",
                    help="DEGRADE and a survey driven by hand: a judged obstacle stops the truck (plan 2.6, 2.8) "
                         "instead of only being shown -- the default since 2026-12-08 is the person's judgement first "
                         "(user). In a --survey-explore session the explorer always stops for a seen obstacle; with this "
                         "switch it is also held by what the LiDAR has not seen, as before 2026-12-22")
    ap.add_argument("--duty-cap", type=float, default=rt.DUTY_CAP_DEFAULT,
                    help=f"DEGRADE: the open-loop duty cap at start ({rt.DUTY_CAP_RANGE[0]}-{rt.DUTY_CAP_RANGE[1]}, "
                         f"default {rt.DUTY_CAP_DEFAULT}; the console changes it)")
    ap.add_argument("--bench", help="rehearsal only: the bench's bench.json; required on a pty device (the model "
                                   "MCU), refused on any other; the record is marked synthetic")
    ap.add_argument("--synthetic-permit", action="store_true",
                    help="rehearsal only: open the floor permission on the model MCU (needs --bench and a passing "
                         "model-peer check; refused on a real device). No operating launcher passes it.")
    ap.add_argument("--scan-socket", help="7b: the scan adapter's Unix socket (bind here); with --lidar-mount the "
                                         "floor permission comes from the real scan")
    ap.add_argument("--lidar-mount", help="7b: x,y,z,yaw_deg of the LiDAR in the rear-axle frame (measured, S7)")
    ap.add_argument("--sdk-socket", default=None,
                    help="f-2: the scan service's SDK socket the live SLAM pose binds (default: scan_sdk.sock beside "
                         "--scan-socket); not in a survey, which binds it as --survey-socket")
    ap.add_argument("--lidar-mask", help="7b: a:b,c:d degree intervals (sensor frame) the truck's body hides")
    ap.add_argument("--survey", metavar="NAME", help="real survey (docs/plans/2026-12-03-real-survey-map.md 2.1): "
                    "record a survey drive into <bundle root>/NAME_s<n>/ (the console's survey start / mark / end); "
                    "needs --site-record and --survey-socket")
    ap.add_argument("--survey-supplement", metavar="FOLDER",
                    help="a supplement drive (plan 2.3-6) into an existing survey folder <root>/NAME_s<n>; with "
                         "--site-record (the folder's own) and --survey-socket; start and end only")
    ap.add_argument("--survey-explore", action="store_true",
                    help="the autonomous survey (plan 2026-10-27 A-v6 PR-4b): the survey card offers [자동 탐사] "
                         "after the last mark, handing the lease to the explorer client (live_console_probe.py "
                         "--scenario explore --explore-handoff; field sheet 4b); "
                         "needs --survey and the scan permit (--scan-socket)")
    ap.add_argument("--survey-finish", action="store_true",
                    help="with --start-explorer: the survey ends by itself once the explorer has come back and nobody took "
                         "the truck")
    ap.add_argument("--start-explorer", action="store_true",
                    help="with --survey-explore: this bridge starts the explorer client itself (the field sheet's "
                         "command) and ends it with the session; [조사 시작] waits until it is attached "
                         "(the console hub's survey mode with 자동 탐사)")
    ap.add_argument("--site-record", help="the survey's site record (site_record/1 YAML; copied into the folder)")
    ap.add_argument("--survey-socket", help="the second scan adapter's socket (--source sdk; bound here, raw frames)")
    ap.add_argument("--bundle-root", default=os.environ.get("SLAM_BUNDLE_ROOT"),
                    help="the map bundles' root (default $SLAM_BUNDLE_ROOT)")
    ap.add_argument("--map-bundle", metavar="FOLDER",
                    help="teleop console (c): show this survey bundle under the console for a format/display check "
                         "(not the site's map); needs --map-start and the scan permit")
    ap.add_argument("--map-start", metavar="X,Y,YAW",
                    help="the start (map <- base_link, metres, radians) the truck stands on for --map-bundle")
    ap.add_argument("--drive-map", metavar="FILE",
                    help="drive to a spot (docs/plans/2026-12-22-drive-to-spot.md D7): a drive_map/1 file (the survey "
                    "bundle, its zone and start); the map is shown, a click goes there through the goto client this "
                    "bridge starts (tools/goto_drive.py); needs the scan permit (--scan-socket)")
    ap.add_argument("--no-site-map", action="store_true",
                    help="teleop console (c): no survey map under the console (default: the operating site's map "
                         "under the bundle root, when there is one)")
    ap.add_argument("--camera", choices=("auto", "off"), default="auto",
                    help="teleop console (b): the D435i colour picture on the console (display only; auto: tried on "
                         "a real device, the console starts without it when it does not open; off on a bench device)")
    args = ap.parse_args(argv)
    drive_meta = drive_dmap = None
    if args.drive_map is not None:
        if args.map_bundle is not None or args.no_site_map or args.scan_socket is None:
            print("--drive-map shows its own map and needs the scan permit (--scan-socket); not with --map-bundle or "
                  "--no-site-map", file=sys.stderr)
            return 2
        import goto_drive

        try:
            drive_meta = goto_drive.read_drive_map(args.drive_map)
            drive_dmap = goto_drive.drive_map_of(drive_meta, args.drive_map)
        except (OSError, ValueError) as exc:
            print(f"--drive-map: {exc}", file=sys.stderr)
            return 2
        args.map_bundle = drive_meta["bundle"]
        args.map_start = ",".join(repr(v) for v in drive_meta["start_pose"])
        args.drive_area = drive_dmap.area_id  # what the page's picture must be of (its loader reads the files again)
    if (args.map_bundle is None) != (args.map_start is None):
        print("--map-bundle and --map-start go together", file=sys.stderr)
        return 2
    if args.map_bundle is not None and args.scan_socket is None:
        print("--map-bundle needs the scan permit (--scan-socket): the truck is placed by its odometry", file=sys.stderr)
        return 2
    map_start = None
    if args.map_start is not None:
        try:
            map_start = tuple(float(v) for v in args.map_start.split(","))
        except ValueError:
            map_start = ()
        if len(map_start) != 3 or not all(math.isfinite(v) for v in map_start):
            print("--map-start is x,y,yaw (three finite numbers)", file=sys.stderr)
            return 2
    if args.survey is not None and args.survey_supplement is not None:
        print("--survey and --survey-supplement are two kinds of drive: give one", file=sys.stderr)
        return 2
    if args.survey is not None and not (args.site_record and args.survey_socket and args.bundle_root):
        print("--survey needs --site-record, --survey-socket and a bundle root (--bundle-root or $SLAM_BUNDLE_ROOT)",
              file=sys.stderr)
        return 2
    if args.survey_supplement is not None and not (args.site_record and args.survey_socket):
        print("--survey-supplement needs --site-record and --survey-socket", file=sys.stderr)
        return 2
    if args.survey_explore and (args.survey is None or not args.scan_socket):
        print("--survey-explore needs --survey and the scan permit (--scan-socket): the explorer drives on its scans",
              file=sys.stderr)
        return 2
    if args.survey_explore and args.profile:
        # the profile rewrites the commands' ratios: the explorer's held zeros would drive (Codex 2026-12-22, as
        # --drive-map's)
        print("--survey-explore takes no --profile", file=sys.stderr)
        return 2
    if args.survey_finish and not args.start_explorer:
        print("--survey-finish needs --start-explorer", file=sys.stderr)
        return 2
    if args.start_explorer and not args.survey_explore:
        print("--start-explorer needs --survey-explore", file=sys.stderr)
        return 2
    explore_link = None
    if args.survey_explore:
        from forklift_core.plant import steer_link

        explore_link = steer_link.load()  # read once: the record's header and the drive are of one table
    surveying = args.survey is not None or args.survey_supplement is not None
    turn_table = hand_table() if surveying and explore_link is None else None  # a survey driven by hand: once too
    if surveying and drive_meta is not None:
        print("--drive-map is not a survey drive", file=sys.stderr)
        return 2
    if args.profile and drive_meta is not None:
        # a drive profile rewrites the commands' ratios: the goto client's held zeros would drive (Codex BC r1 P1-8)
        print("--drive-map takes no --profile", file=sys.stderr)
        return 2
    if not surveying and (args.site_record or args.survey_socket):
        print("--site-record and --survey-socket belong to --survey", file=sys.stderr)
        return 2
    if surveying:
        from forklift_core.live.site_record import SiteFileRefused, load_site_record

        try:
            load_site_record(args.site_record)  # the form checked before anything is made (plan 2.5)
        except (OSError, SiteFileRefused) as exc:
            print(f"the site record {args.site_record} is refused: {exc}", file=sys.stderr)
            return 2
    if args.scan_socket is not None and args.synthetic_permit:
        print("--scan-socket is not combined with --synthetic-permit", file=sys.stderr)
        return 2
    degrade = session_degrade(no_degrade=args.no_degrade, surveying=surveying, profile=args.profile)
    got = lidar_setup(args.scan_socket, args.lidar_mount, args.lidar_mask, degrade=degrade)
    if got == 2:
        return 2
    scan_args, lidar_note = got
    mount_head, mount_note = lidar_mount_head(scan_args, args.lidar_mount is not None)
    if mount_note is not None:
        print(f"teleop_bridge: {mount_note}", file=sys.stderr)
    if lidar_note is None and degrade and args.scan_socket is None and not args.synthetic_permit:
        lidar_note = "not_given"
    try:
        synthetic = writer_marker(args.device, args.bench)
    except (SyntheticRefused, OSError, ValueError) as exc:
        print(str(exc), file=sys.stderr)
        return 2
    if args.synthetic_permit and synthetic is None:
        print("--synthetic-permit is for the rehearsal's model MCU only: give a pty device with --bench", file=sys.stderr)
        return 2
    if synthetic is not None:
        synthetic["permit"] = bool(args.synthetic_permit)
    recovery_head, recovery_warning, recovery_note = recovery_start(recovery_record.peek_record(),
                                                                    recorded=bool(args.record))
    if recovery_warning is not None:
        print(recovery_warning, file=sys.stderr, flush=True)
    if args.markers and not args.record:
        print("--markers needs --record", file=sys.stderr)
        return 2
    profile = None
    if args.profile:
        if not args.record or args.markers:
            print("--profile needs --record and takes the terminal's Enter (not with --markers)", file=sys.stderr)
            return 2
        import yaml

        try:
            profile_bytes = Path(args.profile).read_bytes()  # read once: the run and the header use these bytes
            profile = yaml.safe_load(profile_bytes)
        except (OSError, yaml.YAMLError) as e:
            print(f"the profile {args.profile} cannot be read: {e}", file=sys.stderr)
            return 2
    parts = None
    if degrade:
        # read and checked once, before anything is made: the header and the bridge take this parse (Codex impl review
        # rounds 21-22 P2)
        import yaml

        try:
            parts = load_parts(TELEOP_PARTS_YAML, duty_sign=load_real_vehicle(VEHICLE_YAML).wheel_duty_sign)
        except (OSError, ValueError, yaml.YAMLError) as e:
            print(f"the configuration cannot be identified: {e}", file=sys.stderr)
            return 2
    record = None
    identity = None
    if args.record or surveying:
        # computed before the record exists: a file that cannot be read stops here, leaving no half-made record
        try:
            identity = config_identity(args.profile, profile_bytes if args.profile else None)
            teleop_head = teleop_identity(degrade, args.duty_cap, lidar_note, parts=parts) if args.record else None
        except (OSError, ValueError) as e:
            print(f"the configuration cannot be identified: {e}", file=sys.stderr)
            return 2
    else:
        teleop_head = None
    refusal = kernel_env_refusal(os.environ)
    if refusal is not None:
        print(f"teleop_bridge: {refusal}", file=sys.stderr)
        return 2
    kernel_head = start_kernels()  # before the record and the loop: a compile never lands in a cycle
    print(f"kernels: {kernel_head['mode']} (warm-up {kernel_head['warm_up_s']:.1f} s, cache {kernel_head['cache']})",
          file=sys.stderr)
    if args.record:
        try:
            sink = open(args.record, "x", encoding="utf-8")  # noqa: SIM115 -- a new record per run (design 3)
        except FileExistsError:
            print(f"the record {args.record} exists: give a new path", file=sys.stderr)
            return 2
        record = RecordWriter(sink, sync_every_s=FSYNC_EVERY_S)
        marks = None
        if args.markers or args.profile:
            # Enter marks events (--markers) or starts the trial (--profile): whether it can, in the record (R2-1)
            active, why = marker_input_state()
            marks = {"requested": "profile_start" if args.profile else "markers", "active": active, "why": why}
        record.put_row({"t": "header", "schema": RECORD_SCHEMA, "tool": "teleop_bridge.py", "device": args.device, "link_clock": LINK_CLOCK,
                        "device_id": device_identity(args.device), "synthetic": synthetic, "host_boot_id": host_boot_id(), "start_wall": time.time(),
                        "start_mono_ns": time.monotonic_ns(), "config": identity,
                        "safety_watch": None if args.no_safety_watch else _file_identity(SAFETY_WATCH_YAML),
                        "battery": _battery_head(),
                        "teleop": teleop_head, "kernels": kernel_head, "lidar_mount": mount_head,
                        # what the start took for granted: nothing stated by the operator (2026-12-07)
                        "start": {"operator_statement": None, "assumed": list(rt.START_GUIDANCE),
                                  "recovery_record": recovery_head},
                        **({} if marks is None else {"markers": marks})})
    survey = None
    if surveying:
        from forklift_core.live.survey_record import SurveyRecorder

        head = {"tool": "teleop_bridge.py", "device": args.device, "device_id": device_identity(args.device),
                "link_clock": LINK_CLOCK,  # delay_bound_s converted from the RAW clock (hostclock, v3)
                "synthetic": synthetic, "host_boot_id": host_boot_id(), "start_wall": time.time(),
                "start_mono_ns": time.monotonic_ns(), "config": identity, "lidar": _file_identity(LIDAR_YAML),
                # the chassis geometry the survey drove with (rear axle offset): registration compares it with the
                # URDF it reads (Codex code review P2: parameters.yaml's hash does not cover the URDF)
                "chassis_urdf": _file_identity(chassis_model_path(VEHICLE_YAML).parent / "forklift.urdf")}
        head.update(survey_turns(explore_link, turn_table))  # the map build runs the same over the record
        try:
            if args.survey is not None:
                survey = SurveyRecorder.open(args.bundle_root, args.survey, site_record=args.site_record,
                                             state_row=state_row, scan_socket=args.survey_socket, header=head)
            else:
                survey = SurveyRecorder.open_supplement(args.survey_supplement, site_record=args.site_record,
                                                        state_row=state_row, scan_socket=args.survey_socket,
                                                        header=head)
        except (OSError, ValueError) as exc:
            print(f"the survey cannot start: {exc}", file=sys.stderr)
            if record is not None:
                record.close({"refused": "survey"})
            return 2
    # from the record's creation on, every exit path closes it (Codex code review P2-3: a failed start left the writer
    # and the sink open)
    bridge = server = scan_sock = camera = camera_close = goto_child = None
    goto_token = secrets.token_hex(16)  # drive to a spot: the goto client's, through its environment only
    started = False
    out: dict = {}
    code = 0
    try:
        if survey is not None:  # inside the cleanup: a failed print still closes the survey (Codex ④a impl r1 P2)
            print(json.dumps({"survey": str(survey.path)}), flush=True)
        floor = SyntheticPermit(args.device, synthetic["bench"]) if args.synthetic_permit else no_scan
        scan_permit = None
        try:
            loaded = load_config_once()  # one read: the scan permit and the bridge take the same parse
        except Exception as exc:  # noqa: BLE001 -- unreadable or malformed: nothing to run with (not a quality call)
            print(f"the configuration cannot be loaded: {exc}", file=sys.stderr)
            if record is not None:
                record.put_row({"t": "refused", "why": "config_unreadable", "detail": str(exc)})
            return 2
        if scan_args is not None:
            from forklift_core.sensors.scan_feed import bind_socket

            try:
                scan_sock = bind_socket(args.scan_socket)
            except OSError as exc:
                # plan 2.8: the session starts without the lidar and says why (DEGRADE or not since the user's
                # 2026-12-05 decision; a non-DEGRADE one then does not drive and the console says so)
                print(f"teleop_bridge: the scan socket cannot be bound ({exc}): no lidar", file=sys.stderr, flush=True)
                lidar_note = "socket_bind_failed"
                if record is not None:
                    record.put_row({"t": "lidar_unconfigured", "why": lidar_note, "detail": str(exc)})
        # the person at the controls of a survey judges the obstacles, up to the hand-over in an exploring one
        # (``Bridge._explore_step``); a profile has no such person
        by_hand = surveying and not (args.profile or args.obstacle_stop)
        if scan_sock is not None:
            import bridge_scan

            from forklift_core.sensors.scan_feed import ScanFeed

            scan_vehicle = loaded.vehicle  # the bridge's own vehicle parse (Codex warn r1/r2 P1)
            scan_permit = bridge_scan.ScanPermit(
                ScanFeed(sock=scan_sock), mount=scan_args[0], mask_deg=scan_args[1],
                raw_link=True,  # the link's PairClock: bounds converted from RAW (hostclock, v3)
                config_path=REPO / "config" / "real" / "obstacle_layer_real.yaml",
                vehicle=scan_vehicle,
                # an advisory-only permit gives this back as the command cap: DEGRADE's is the vehicle's maximum
                v_max_mps=(rt.vehicle_max_axle_mps(scan_vehicle) if degrade
                           else scan_vehicle.teleop_speed_limit_mps),
                accel_mps2=float(loaded.params.axle_accel_mps2),
                allow_synthetic=synthetic is not None, degrade=degrade,
                advisory_only=bool(degrade) and not args.obstacle_stop, by_hand=by_hand)
        # the link's clock (hostclock, v3): MONOTONIC stamps that keep their RAW twins for the delay bound and the rate
        # guard -- the link and the Bridge share the one instance, so every receipt and write stamp has its twin
        # A --bench model's MCU clock follows this host's MONOTONIC (mcu_model.c), so there the "RAW" twin is MONOTONIC
        # too: the strict path runs unchanged and a slewing host does not latch the rate guard (Codex impl r1 P2)
        pclock = PairClock() if synthetic is None else PairClock(raw=mono_ns)
        link = (ReconnectingLink(args.device, baud=args.baud, clock=pclock, exclusive=True)
                if synthetic is None
                else ReconnectingLink(args.device, baud=args.baud, opener=bench_opener(open_raw, synthetic["bench"]),
                                      clock=pclock, exclusive=True))
        bridge = Bridge(link, record=record, clock=pclock,
                        record_min_free_b=(None if args.record_min_free_gb is None or record is None
                                           else int(args.record_min_free_gb * 2**30)),
                        record_dir=None if not args.record else str(Path(args.record).resolve().parent),
                        safety_watch=not args.no_safety_watch,
                        profile=profile, floor_permit=floor, scan_permit=scan_permit, survey=survey,
                        degrade=degrade, duty_cap=args.duty_cap, lidar_note=lidar_note, parts=parts, loaded=loaded,
                        obstacle_advisory=not args.obstacle_stop, survey_advisory=by_hand,
                        handover=HandoverGate() if args.handover_gate else None, hub_wait=args.hub_fd is not None,
                        goto=None if drive_meta is None else GotoSession(
                            map_id=drive_meta["map_id"], zone=drive_dmap.zone, child_token=goto_token,
                            erased=None if drive_dmap.erased is None else int(drive_dmap.erased.sum()),
                            area_id=drive_dmap.area_id))
        goto_permit_link(drive_meta, scan_permit, bridge.vehicle, bridge.core, explore=bool(args.survey_explore),
                         link=explore_link)
        hand_turn_link(drive_meta, scan_permit, bridge.vehicle, exploring=bool(args.survey_explore), record=record, table=turn_table)
        set_wheel_split(bridge.core, bridge.vehicle)
        goto_permit_fallback(drive_meta, scan_permit, real=synthetic is None, dmap=drive_dmap)
        bridge.survey_explore = bool(args.survey_explore)
        if bridge.survey_explore:
            # the zone of the site record this survey copied (its own bytes, the hash the record carries): a zone the
            # operator shrank for the room is the explorer's too (Codex PR-4b r1 P1-2)
            from forklift_core.live.site_record import load_site_record
            bridge.survey_zone = [float(v) for v in load_site_record(survey.folder / "site_record.yaml").zone]
        if mount_note is not None:
            bridge.start_notes.append(mount_note)
        if recovery_note is not None:
            bridge.start_notes.append(recovery_note)  # shown for the whole session, as the record header has it
        knote = kernel_note(kernel_head)
        if knote is not None:
            bridge.start_notes.append(knote)  # a slow kernel, or a compile at start (the record header has the rest)
        before = loaded.hashes  # the bytes the scan permit and the bridge parsed
        if identity is not None:
            # the configuration the bridge loaded is the one the header names (Codex #530 P2: the files are read by
            # the header and by the bridge at two moments); ``before`` hashes the bytes both parsed
            changed = [what for what, then, now in (
                ("vehicle", identity["vehicle"]["sha256"], before["vehicle"]),
                ("chassis_model", identity["vehicle"]["chassis_model"]["sha256"], before["chassis_model"]),
                ("bridge_params", identity["bridge_params"]["sha256"], before["bridge_params"]))
                if then != now]
            if bridge.vehicle.calibration_id != identity["vehicle"]["calibration_id"]:
                changed.append("calibration_id")
            parts_head = None if teleop_head is None else teleop_head["parts"]
            if parts_head is not None and (bridge.parts is None or parts_head["sha256"] != bridge.parts.sha256):
                changed.append("teleop_parts")  # the parts file the core loaded is the header's (Codex impl r20 P2)
            if changed and (survey is not None or args.profile):
                # a survey's or a profile's header is what its build or analysis reads the settings from: a header
                # that no longer names the files loaded stays refused there
                print(f"the configuration changed while starting ({', '.join(changed)}): start again (a survey or "
                      "profile record's header must name the files it ran with)", file=sys.stderr)
                if record is not None:  # a survey may run on its own record only (Codex warn r1 P1-3)
                    record.put_row({"t": "refused", "why": "config_changed", "what": changed})
                return 2
            if changed:
                # user 2026-12-05: warn, record the files as the bridge loaded them, and go on (was a refusal)
                now = {**before, "calibration_id": bridge.vehicle.calibration_id,
                       "teleop_parts": None if bridge.parts is None else bridge.parts.sha256}
                print(f"teleop_bridge: the configuration changed while starting ({', '.join(changed)}): going on with "
                      "the files as now loaded (recorded)", file=sys.stderr, flush=True)
                if record is not None:
                    record.put_row({"t": "config_changed", "what": changed, "now": {k: now[k] for k in changed}})
                bridge.start_notes.append(f"시작 중 설정 파일이 바뀌었습니다({', '.join(changed)}) — 지금 파일로 계속, "
                                          "기록에 새 해시")
        try:
            # the first opening before anything else starts: a device held by another executor is refused first,
            # whatever else fails later (design 8.1, Codex executor-lock impl round 2 P2)
            link.open_first(bridge.host, time.monotonic_ns())
        except DeviceBusy as busy:
            print(f"teleop_bridge: {busy}", file=sys.stderr, flush=True)
            if record is not None:
                record.put_row({"t": "refused", "why": "device_busy", "holder": busy.holder})
            code = 2
            return code
        if bridge.profile is not None:
            def on_enter(_label, host_ns):
                why = bridge.profile_start(host_ns)
                print(json.dumps({"profile_start": bridge.profile.trial if why is None else None, "refused": why}),
                      flush=True)
            reader = marker_reader(on_enter)
            bridge.marker_poll = reader.poll if reader.active else None
            print(json.dumps({"profile": bridge.profile.profile.name, "planned_s": round(bridge.profile.profile.planned_s, 1),
                              "start": "Enter" if reader.active else f"off: {reader.reason}"}), flush=True)
        if args.markers:
            reader = marker_reader(bridge.mark)
            bridge.marker_poll = reader.poll if reader.active else None
            print(json.dumps({"markers": "on" if reader.active else f"off: {reader.reason}"}), flush=True)
        store = MediaStore()
        site_load = None
        live_slam = None  # f-2: the SLAM thread, made with the start status, started after the server
        if scan_permit is not None:
            import teleop_media

            media = teleop_media.ConsoleMedia(store, epoch=bridge.epoch, mount=scan_permit.mount,
                                              range_max_m=SCAN_RANGE_MAX_M)
            bridge.attach_media(media)
            media.start()  # its own thread: never the 20 ms tick
            site_load = site_map_loader(args, map_start, surveying, store, media)
            import teleop_slam

            # (f): why the SLAM pose is off at the start, or the live path (f-2); a status, never a stop
            bridge.slam_pose = teleop_slam.start_status(
                surveying=surveying, no_site_map=args.no_site_map, check_map=args.map_bundle is not None,
                bundle_root=args.bundle_root, record=record is not None and bool(args.record),
                lidar_mount=None if args.lidar_mount is None else scan_args[0])
            if bridge.slam_pose["state"] == "starting":
                try:
                    live_slam = slam_live_setup(args, vehicle=bridge.vehicle, media=media, record=record)
                except Exception as exc:  # noqa: BLE001 -- the SLAM pose goes off, the console starts
                    bridge.slam_pose = {"state": "off", "why": "internal"}
                    if record is not None:
                        record.put_row({"t": "slam_error", "error": f"{type(exc).__name__}: {exc}"[:500]})
            if record is not None:
                record.put_row({"t": "slam_pose", **bridge.slam_pose})
        bridge.fork_shown = _fork_shown(bridge.vehicle)
        if args.camera == "auto" and synthetic is None:
            camera, camera_close = start_camera(bridge, store, record)
        # #27 (Codex r2 P2-6): colour still silent after the open's reset -- no colour picture declared, no video
        rgb = camera is not None and "color" not in ((getattr(camera, "reset", None) or {}).get("still_missing") or [])
        # teleop console (e) design 2: the video switch, once, from the opened camera and its profile
        video_bound, video_why = video_switch(
            rgb, None if camera is None else camera.hold.owner.camera,
            None if camera is None else camera.hold.owner.profile_sha256, bridge.arbiter.config.video_max_age_s,
            approvable=camera is not None and bool(getattr(camera.hold.owner, "approvable", False)))
        bridge.set_video(video_bound, video_why)
        if record is not None:
            record.put_row({"t": "video_switch", "on": video_bound is not None, "bound_s": video_bound,
                            "why": video_why, "host_ns": time.monotonic_ns()})
        server = LiveServer(bridge.channels, store,
                            welcome(bridge.epoch, scan=scan_permit is not None,
                                    camera=None if camera is None else {"width": camera.width,
                                                                        "model": camera.model,
                                                                        "depth": camera.depth is not None,
                                                                        "rgb": rgb},
                                    video_off=bridge.video_off, lift=bridge.degrade),
                            host=args.host, port=args.port, web_root=Path(args.web_root),
                            alive=lambda: alive_view(bridge))
        if args.hub_fd is not None:
            arm_stacks()
        server.start()
        started = True
        if drive_meta is not None:
            goto_child = GotoChild(args, server.port, goto_token, record, bridge.goto)
        if args.start_explorer:
            bridge.survey_finish = args.survey_finish
            bridge.explorer = start_explorer(args, server.port, survey.folder, record)
        if site_load is not None:
            bridge.site_loader = site_load
            site_load.start()  # teleop console (c): after the server and before the cycle; nothing waits on it
        if live_slam is not None:
            # f-2: after the server, before the cycle; its status is state.slam_pose from now on
            media.slam = live_slam
            bridge.live_slam = live_slam
            bridge.slam_inputs = live_slam.inputs
            live_slam.start()
        print(json.dumps({"console": f"http://{args.host}:{server.port}/", "command_cap_mps": round(bridge.cap, 4),
                          "overspeed_mps": round(bridge.overspeed_mps, 4),
                          "floor_permit": ("synthetic_permit (rehearsal, model MCU only)" if args.synthetic_permit
                                           else "scan (7b, provisional: the memo's operating conditions)"
                                           if scan_permit is not None else "no_scan (bring-up 7 adds the scan)"),
                          "degrade": degrade, "duty_cap": bridge.core.duty_cap if degrade else None,
                          "lidar": lidar_note, "video": video_why or f"on (bound {video_bound:.3f} s)"}),
              flush=True)
        try:
            frozen = freeze_startup()  # before the loop's time base: the collection spends none of a cycle
            bridge._gc_ms = 0.0  # that collection is the start's, not the first cycle's (Codex kernels r1 P3)
            if record is not None:
                record.put_row({**frozen, "host_ns": time.monotonic_ns()})
            run(bridge, duration_s=args.duration_s, stop=lambda: stop_asked["v"], rotate_s=args.rotate_s,
                idle=lambda: rotation_idle(bridge), keep_frozen=True)
        except KeyboardInterrupt:
            pass
        except DeviceBusy as busy:
            # one executor per device (real safety wiring design 8.1): held at the first opening, the link ends
            # refused -- nothing was written, and the close below cannot reopen it
            print(f"teleop_bridge: {busy}", file=sys.stderr, flush=True)
            if record is not None:
                record.put_row({"t": "refused", "why": "device_busy", "holder": busy.holder})
            code = 2
    finally:
        st = {"released": True}

        def stop_child():
            # after the release (its DISARM): the client's end never delays the truck's stop (Codex BC r1 P1-9)
            if goto_child is not None:
                goto_child.stop()
            if bridge is not None and bridge.explorer is not None:
                bridge.explorer.stop()

        def close_scan():
            permit = None if bridge is None else getattr(bridge, "scan_permit", None)
            if permit is not None:
                permit.close()  # the layer worker's thread ends (docs/plans/2026-12-07-teleop-scan-worker.md)
            if scan_sock is not None:
                scan_sock.close()

        def leave_place():
            # where the drive knew the truck to stand, for the operating run's start (start_place): a candidate, no more
            if bridge is not None and args.bundle_root:
                from forklift_core.live.start_place import leave_drive

                leave_drive(args.bundle_root, bridge)

        def release():
            if bridge is not None:
                bridge._disk_stop.set()  # every exit path ends the free-space watcher (Codex teleop r6 P3)
            if bridge is not None and getattr(bridge, "looped", False):
                out["overruns"] = bridge.overruns
                st["released"] = bridge.close(time.monotonic_ns())
            elif bridge is not None:
                # no control cycle ran (the console failed to start, or --duration-s 0): nothing of ours to stop, so
                # no DISARM -- it would cut short a stop the previous run left -- and the fd is closed, releasing the
                # lock (Codex executor-lock impl rounds 3-4)
                if bridge._gc_cb in gc.callbacks:
                    gc.callbacks.remove(bridge._gc_cb)
                if getattr(bridge.dev, "link", None) is not None and hasattr(bridge.dev, "close"):
                    st["released"] = bridge.dev.close("exit")  # the one release path (P4b-1 1-5)

        def link_rows():
            if bridge is not None and getattr(bridge.dev, "abandoned", False):
                st["released"] = False  # a release that timed out, the first opening's included (round 3 P3)
            if bridge is not None and getattr(bridge.dev, "ended", None) is not None:
                out["link_ended"] = bridge.dev.ended
            if not st["released"]:
                out["release_timeout"] = True  # the recovery claim could not be released: the fd was kept (1-5)
                if record is not None:
                    record.put_row({"t": "release_timeout", "host_ns": time.monotonic_ns()})
            if record is not None and out.get("link_ended") is not None:
                record.put_row({"t": "link_ended", "why": out["link_ended"], "host_ns": time.monotonic_ns()})

        def stop_media():
            if bridge is not None:
                # after the DISARM (release): a stuck worker's join never delays the stop; one display's failing
                # stop never skips another's
                run_all(*[d.stop for d in bridge.displays])
                if bridge.live_slam is not None:
                    # f-2 plan 8: its sockets, then the child (the container) -- up to 85 s, inside the unit's 90 s
                    bridge.slam_inputs = None
                    out["slam"] = bridge.live_slam.stop()

        def close_camera():
            if camera_close is not None:
                camera_close()  # after its display stopped; a close that raises keeps the lock (process end)

        def stop_server():
            if started:
                server.stop()

        def close_survey():
            if survey is not None:
                out["survey"] = survey.close(time.monotonic_ns())  # an unfinished survey ends without its end row

        def hub_verdict():
            # after the release: the stop the close saw, for the console hub (plan 2026-12-10-console-hub 3)
            if args.hub_fd is None:
                return
            why = "no_bridge" if bridge is None else (
                bridge.close_stop if getattr(bridge, "looped", False) else "no_cycle")
            write_close_verdict(args.hub_fd, mode="teleop", stop="confirmed" if why is None else "unconfirmed",
                                reason=why, detail={"released": st.get("released")})

        def close_record():
            if record is not None:
                out["record"] = record.close({"overruns": out.get("overruns"),
                                              "markers": 0 if bridge is None else bridge._markers,
                                              "paused": bool(bridge is not None and bridge.record_paused),
                                              "end_mono_ns": time.monotonic_ns()})

        try:
            # every step runs whatever an earlier one raised (Codex P4b-1 round 4 P2-3)
            run_all(close_scan, release, leave_place, stop_child, stop_media, close_camera, link_rows, hub_verdict, stop_server, close_survey,
                    close_record,
                    lambda: print(json.dumps(out), flush=True))
        finally:
            if out.get("link_ended") is not None or out.get("release_timeout"):
                code = code or 1
    return code


if __name__ == "__main__":
    sys.exit(main())
