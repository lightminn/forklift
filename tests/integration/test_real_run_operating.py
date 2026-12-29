"""The operating REAL run end to end (operating unlock U3e-1, docs/plans/2026-11-26-real-operating-assembly.md 6.1).

The run is ``tools/real_autonomy.run_real`` in a child (``real_operating_child.py``) on the MCU model behind a pty
the test makes, as an operating board: ``--hil-plant 0`` (outputs open, e-stop wired), the operating product string
and serial handed to ``RealTtyTransport.open``. Its sources are the operating ones: the real scan source on a
datagram socket this test feeds with the scan adapter's own v2 frames (an empty corridor: every beam at a far finite
range, pose-independent), the real SLAM source on ``FakeBridge`` in the real bridge's comparison mode (map id and
mount compared, the digest on every ready), no IMU device. The site is a valid temporary one -- its lidar.yaml first,
then the survey report, registry and bundle from that file's hash, and an S10 precondition record bound to it --
with evidence in tests/fixtures/operating/ (the assembly takes evidence inside the repository only).

The judgement runs as it is in every case (the unlock's lock was removed by U3e-2): the site's configs are measured, so
a valid site assembles; the repository's own provisional stop model keeps a site closed (case 1).

What this shows is the wiring and the contract on the wall clock -- the empty corridor's run and stop. It is no
evidence of obstacle projection, SLAM matching or any field value. CPU: as the HIL runs, 4 CPUs or more (a partial
forklift-ws1-pytest naming a test_real_run_* file gives 4)."""

from __future__ import annotations

import asyncio
import contextlib
import json
import math
import os
import shutil
import signal
import socket
import subprocess
import sys
import threading
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
import yaml

pytest.importorskip("websockets")

from websockets.asyncio.client import connect  # noqa: E402

import rt_evidence  # noqa: E402
import truck_scene  # noqa: E402
from fake_slam_bridge import FakeBridge  # noqa: E402
from test_real_run_hil import Console, accept_rows, accepted, mcu_model  # noqa: E402,F401

REPO = Path(__file__).resolve().parents[2]
REAL = REPO / "config" / "real"
sys.path.insert(0, str(REPO / "tests" / "fixtures" / "replay"))
sys.path.insert(0, str(REPO / "tests" / "unit" / "live"))
import make_record as mr  # noqa: E402

from forklift_core.live import real_preconditions as rp  # noqa: E402
from forklift_core.live import recovery_record as rec  # noqa: E402
from forklift_core.live import real_run as rr  # noqa: E402
from forklift_core.live import start_place  # noqa: E402
from forklift_core.live.real_autonomy import SCAN_MAX_AGE_S  # noqa: E402
from forklift_core.live.real_site import REAL_ENCODER_MODEL  # noqa: E402
from forklift_core.localization import slam_map as sm  # noqa: E402
from forklift_core.plant.real_vehicle import chassis_model_path, load_real_vehicle  # noqa: E402
from forklift_core.sensors.lidar_cfg import load_lidar_config  # noqa: E402

SERIAL = "E2E0OPERATING0000000001"
ABBREV = "0123456789ab"
PRODUCT = f"forklift-mcu normal OPEN {ABBREV} rec=1f4207f4"
BOOT = 0x0B00700  # mcu_model's default --boot-id
RUN = mr.RUN
EVIDENCE = "tests/fixtures/operating/evidence.md"
BOUND = "tests/fixtures/operating/bound.md"
PALLET = [2.6, 0.0, 0.0]  # as the HIL S10: about 1.34 m of rear-axle travel to the lift, under the 1.5 m hold
D5_CAP = 0.06  # real_loop.DECLARED_SPEED_MPS: the cap at the pallet while d5_pocket is bypassed


def _sha(path) -> str:
    import hashlib

    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def _measured(node):
    if isinstance(node, dict):
        for k, v in node.items():
            if k == "provenance" and isinstance(v, dict):
                v["measured"] = True
            else:
                _measured(v)
    elif isinstance(node, list):
        for v in node:
            _measured(v)
    return node


def _bundle(root, drawn=None):
    """``drawn``: boxes [x, y, half length, half width, yaw] on the map; None: a small map with nothing on it."""
    folder = root / "site_bundle"
    folder.mkdir()
    (folder / "map.posegraph").write_bytes(b"graph")
    (folder / "map.data").write_bytes(b"data")
    grid = dict(data=np.zeros((50, 70), np.int8), origin=np.asarray((-1.0, -2.5, 0.0)), resolution_m=0.1)
    if drawn:
        r = [math.hypot(q[2], q[3]) for q in drawn]
        x0, y0 = (min(q[k] - a for q, a in zip(drawn, r)) for k in (0, 1))
        nx, ny = (int((max(q[k] + a for q, a in zip(drawn, r)) - o) / 0.05) + 1 for k, o in ((0, x0), (1, y0)))
        x, y = np.meshgrid(x0 + 0.05 * (np.arange(nx) + 0.5), y0 + 0.05 * (np.arange(ny) + 0.5))
        data = np.zeros((ny, nx), np.int8)
        for bx, by, a, b, w in drawn:
            u, v = (x - bx) * math.cos(w) + (y - by) * math.sin(w), (y - by) * math.cos(w) - (x - bx) * math.sin(w)
            data[(np.abs(u) <= a + 0.025) & (np.abs(v) <= b + 0.025)] = 100
        grid = dict(data=data, origin=np.asarray((x0, y0, 0.0)), resolution_m=0.05)
    np.savez(folder / "grid.npz", **grid)
    hashes = {name: sm.file_sha256(folder / name) for name in sm.BUNDLE_FILES}
    map_id = sm.map_id_of(hashes)
    (folder / "manifest.json").write_text(json.dumps({"format": sm.FORMAT, "map_id": map_id, "files": hashes}))
    return folder, map_id



def _shipped_mode_facts() -> dict:
    """The facts the run's bound applies to and the scan producer answers with: the record maker's launch facts and
    baud rate, and the shipped lidar.yaml's own mode row (Standard since 2026-12-07: 0x81, 252 us) -- the loader
    refuses a bound in another mode's answer, and a frame in another answer than the bound is source_mismatch."""
    d = yaml.safe_load((REAL / "lidar.yaml").read_text())
    row = d["scan_modes"][d["scan_mode"]]
    return {**{k: mr.FACTS[k] for k in ("image_id", "usb", "host", "baudrate")},
            "ans_type": int(row["ans_type"]), "sample_period_us": row["sample_period_us"]}


SDK_FACTS = _shipped_mode_facts()

class Site:
    """A valid temporary operating site (plan 6.1): configs measured, lidar.yaml first, the survey and registry bound
    to it, the S10 precondition record bound to the board this test gives."""

    def __init__(self, root: Path, *, record_over=None, layer_over=None, cfg_over=None, placed=True, bounds=None,
                 pallet=None, pallet_size=(0.6, 0.4), pallet_kind=None, product=PRODUCT, drawn=None):
        self.root, self.product = root, product
        cfg = self.cfg = root / "cfg"
        cfg.mkdir(parents=True)
        shutil.copy(REAL / "imu.yaml", cfg / "imu.yaml")
        auto = yaml.safe_load((REAL / "autonomy.yaml").read_text())
        auto.update(mission_time_budget_s=60, insert_time_min_s=20)  # the test's run is short (plan 6.1)
        (cfg / "autonomy.yaml").write_text(yaml.safe_dump(auto, sort_keys=False))
        for name in ("vehicle.yaml", "obstacle_layer.yaml", "safety_watch.yaml", "obstacle_layer_real.yaml"):
            d = _measured(yaml.safe_load((REAL / name).read_text()))
            if name == "vehicle.yaml":
                d["chassis_model"] = str((REAL / d["chassis_model"]).resolve())
                # the HIL model is built from the repository's vehicle.yaml (a single-turn lift): the site's lift is
                # the same kind, or C1 asks the board for this file's calibration (lift L2a-1)
                d["lift"]["travel_m"]["provenance"]["measured"] = False
            if name == "obstacle_layer_real.yaml" and layer_over is not None:
                layer_over(d)
            (cfg / name).write_text(yaml.safe_dump(d, sort_keys=False))
        lidar = yaml.safe_load((REAL / "lidar.yaml").read_text())
        lidar["timing"].update(first_beam_err_s=0.002, basis="engineering", decision_id="D-E2E", basis_doc=BOUND,
                               applies_to=dict(SDK_FACTS))
        lidar["mount"]["measured"] = True
        (cfg / "lidar.yaml").write_text(yaml.safe_dump(lidar, sort_keys=False))
        if cfg_over is not None:
            cfg_over(cfg)  # 5b-2b: the owner's files, before the survey and the precondition record bind the configs
        # the survey: its report hashes this lidar.yaml (made first) and the chassis
        bundles = root / "bundles"
        bundles.mkdir()
        folder, self.map_id = _bundle(bundles, drawn)
        s10a = yaml.safe_load((REAL / "s10a.yaml").read_text())
        self.pallet = list(PALLET if pallet is None else pallet)
        s10a.update(map_id=self.map_id, check_pallet_pose=self.pallet, start_rear=[0.0, 0.0, 0.0])
        s10a["pallet"].update(depth_m=float(pallet_size[0]), width_m=float(pallet_size[1]), surface_m=0.0)
        if pallet_kind is not None:  # its own insertion depth (config/real/pallet_kinds.yaml)
            s10a["pallet"]["kind"] = pallet_kind
        s10a["destination"].update(surface_m=0.0)
        if bounds is not None:
            s10a["bounds"] = list(bounds)
        if not placed:  # registered before the pallet and the drop had a place (map placement D7)
            s10a["check_pallet_pose"] = s10a["destination"]["pose"] = None
        (cfg / "s10a.yaml").write_text(yaml.safe_dump(s10a, sort_keys=False))
        self.site_record = root / "site_record.yaml"
        self.site_record.write_text("site: e2e hall\n")
        vehicle = cfg / "vehicle.yaml"
        urdf = chassis_model_path(vehicle).parent / "forklift.urdf"
        self.rear_offset = rr.chassis_reference(urdf)[1]
        start_base = [self.rear_offset, 0.0, 0.0]
        report = {"kind": "site_survey/1", "ok": True, "site": "e2e hall", "site_record_sha256": _sha(self.site_record),
                  "map_id": self.map_id, "encoder_model": REAL_ENCODER_MODEL, "start_pose": start_base,
                  "config_sha256": {"lidar": _sha(cfg / "lidar.yaml"), "chassis": _sha(urdf)},
                  "vehicle_calibration_id": load_real_vehicle(vehicle).calibration_id, "raw": [],
                  "site_check": {"points": 5, "map_id": self.map_id}, "zone": list(s10a["bounds"]),  # = S10-A bounds
                  "l4": {"verdict": "pass", "map_id": self.map_id}, "erase": {"verdict": "pass", "map_id": self.map_id}}
        rpath = folder / "site_survey_report.json"
        rpath.write_text(json.dumps(report))
        row = {"name": "e2e", "site": "e2e hall", "site_record_sha256": _sha(self.site_record),
               "survey_report": {"path": "site_bundle/site_survey_report.json", "sha256": _sha(rpath)},
               "encoder_model": REAL_ENCODER_MODEL, "folder": folder.name, "map_id": self.map_id,
               "start_pose": start_base, "start_relocalizable": False, "start_reloc_evidence": None,
               "s10a_sha256": _sha(cfg / "s10a.yaml"),  # C6: the S10-A the row was registered with (plan 2.7-2)
               "registration_id": "e2e-r1"}
        self.registry = root / "registry.yaml"
        self.registry.write_text(yaml.safe_dump({"bundles": [row]}))
        self.bundle_root = bundles
        self.write_pointer()  # 2026-12-08 slam launch hook: the run checks the current site before the board
        self.record = cfg / "s10_preconditions.yaml"
        self.write_record(self.full_record())
        if record_over is not None:
            rec = self.full_record()
            record_over(rec)
            self.write_record(rec)
        self.laser = rr.bridge_laser_xyz_yaw(load_lidar_config(cfg / "lidar.yaml"), self.rear_offset)

    def write_pointer(self, **over):
        """The current-site pointer and the registry's lock file a registration leaves (site_pointer), naming this
        site's registration -- ``over`` replaces fields (a stale site)."""
        from forklift_core.live import site_pointer as sp

        c = self.cfg
        fields = dict(s10a=(c / "s10a.yaml").resolve(), site_record=self.site_record.resolve(),
                      registry=self.registry.resolve(), bundle_root=self.bundle_root.resolve(),
                      journal=(self.root / "journal.json").resolve(), map_id=self.map_id, registration_id="e2e-r1",
                      s10a_sha256=_sha(c / "s10a.yaml"), site_record_sha256=_sha(self.site_record))
        fields.update(over)
        Path(str(self.registry) + ".lock").touch()
        (self.bundle_root / sp.POINTER).write_bytes(sp.pointer_bytes(**fields))

    def paths(self):
        c = self.cfg
        return dict(record_path=self.record, lidar_path=c / "lidar.yaml", imu_path=c / "imu.yaml",
                    settings_path=c / "autonomy.yaml", s10a_path=c / "s10a.yaml",
                    layer_path=c / "obstacle_layer_real.yaml", budget_path=c / "obstacle_layer.yaml",
                    vehicle_path=c / "vehicle.yaml", watch_path=c / "safety_watch.yaml")

    def write_record(self, rec):
        self.record.write_text(yaml.safe_dump(rec, sort_keys=False))

    def full_record(self):
        self.write_record({"schema": rp.SCHEMA, "items": {}, "config_exceptions": []})
        board = {"usb_product": self.product, "usb_serial": SERIAL, "state_seen": True, "drive_refusal": None, "boot_id": BOOT}
        f = rp.gather(board=board, **self.paths())
        stop = dict(f.stop_files)
        common = {"status": "pass", "evidence": EVIDENCE, "date": "2026-12-01"}
        binds = {
            "s5_safety": {"board_serial": SERIAL, "product": self.product, "stop_files": stop},
            "iwdg_evidence": {"commit": ABBREV + "cdef0123", "board_serial": SERIAL},
            "fault_detection": {"board_serial": SERIAL, "product": self.product},
            "port_review": {},
            "scan_load": {"lidar_sha256": f.lidar_sha256, "scan_image": mr.FACTS["image_id"]},
            "scan_coverage": {"lidar_sha256": f.lidar_sha256, "start_rear": list(f.s10a.start_rear),
                              "check_pallet_pose": list(f.s10a.check_pallet_pose or self.pallet), "corridor_half_width_m": 0.10,
                              "map_id": f.s10a.map_id, "inserted_offset_m": f.inserted_offset_m},
            "s10_speed": {"approved_max_speed_mps": 0.20, "tested_speed_mps": 0.20, "approved_cases": ["A"]},
            "start_taped": {"start_rear": list(f.s10a.start_rear)},
            "lift": {"board_serial": SERIAL, "lift_target_m": f.settings["lift_target_m"],
                     "lift_rate_mps": f.settings["lift_rate_mps"], "test_pallet": f.s10a.pallet_id,
                     "lift_mechanism": f"test only, {EVIDENCE}", "pallet_mass_kg": 4.5,
                     "vehicle_calibration_id": f.vehicle_calibration_id},
            "firmware_build": {"product": self.product, "firmware_vehicle_calibration_id": f.vehicle_calibration_id,
                               "readback_sha256": "0" * 64, "board_lift_rate_max_mps": 0.10},
            "stop_model": {"stop_files": stop, "lidar_sha256": f.lidar_sha256},
            "jetson_load": {"stop_files": stop, "scan_image_tag": f.scan_image_tag, "scan_mode": f.scan_mode,
                            "scan_image": mr.FACTS["image_id"], "scan_ranges": rp.expected_ranges(f),
                            "no_return_policy_sha256": f.no_return_policy_sha256,
                            # the kernels this machine's run computes with (item 19): numba where installed
                            "kernels": f.kernel_mode},
        }
        items = {name: {**common, "binds": b} for name, b in binds.items()}
        target = float(f.settings["lift_target_m"])
        items["lift"].update(
            origin={"state_lift_m_at_floor": 0.0, "tape_cm_at_target": target * 100, "state_lift_m_at_target": target},
            hold=[{"raised_cm": target * 40, "sag_cm_after_60s": 0.1, "worst": True, "worst_reason": "test only"},
                  {"raised_cm": target * 100, "sag_cm_after_60s": 0.2}],
            sag_limit_cm=1.0, sag_limit_decision_id="D-E2E")
        return {"schema": rp.SCHEMA, "items": items, "config_exceptions": []}

    MODEL_BOOT_ID = 0xB00700  # mcu_model --boot-id, by default

    def argv(self, device, out_dir, duration_s, scan_socket, slam_socket, *extra):
        c = self.cfg
        # these scans show no map (one range all round): the person has pointed at the truck's place on the map, as the
        # operating page then asks (docs/plans/2026-12-25-operating-start-place.md)
        assert start_place.write_place(self.bundle_root, map_id=self.map_id, pose=(0.0, 0.0, 0.0), by="person",
                                       board={"boot_id": self.MODEL_BOOT_ID, "counts": [0, 0]})
        # review 18: left out, the operating run opens the D435i owner; these rigs have no camera (a later
        # --imu-device d435i in *extra wins: argparse keeps the last)
        return ["--run", "--client", "real", "--imu-device", "none", "--device", str(device), "--scan-socket",
                str(scan_socket),
                "--slam-bridge", str(slam_socket), "--site-record", str(self.site_record),
                "--bundle-root", str(self.bundle_root), "--registry", str(self.registry),
                "--s10a", str(c / "s10a.yaml"), "--settings", str(c / "autonomy.yaml"),
                "--vehicle", str(c / "vehicle.yaml"), "--watch", str(c / "safety_watch.yaml"),
                "--layer", str(c / "obstacle_layer_real.yaml"), "--budget", str(c / "obstacle_layer.yaml"),
                "--lidar-config", str(c / "lidar.yaml"), "--imu-config", str(c / "imu.yaml"),
                "--preconditions", str(self.record), "--duration-s", str(duration_s), "--out-dir", str(out_dir),
                # these rigs' model turns its wheels with the motor: no table unless a test names one (the last wins)
                "--steer-link", "none",
                # PR-c2 C6: these runs are S10's unless a mode flag is given (the full transport is the default)
                *(() if {"--full-transport", "--stop-at-lift"} & set(extra) else ("--stop-at-lift",)), *extra]


class ScanProducer(threading.Thread):
    """The scan container's stand-in: the adapter's own v2 frames (``SdkStream`` + ``make_frame``) of an empty
    corridor at 10 Hz on the run's datagram socket, a new scan id and first-sample time each revolution. ``cut()``
    stops sending (the run sees a receive gap). Bundle 5a: the next ``sparse_next`` frames carry four beams in five as
    no return (NaN); ``mode`` "empty" makes every beam NaN; the next ``long_next`` frames span 0.2 s (longer than
    lidar.yaml's 0.12 s period, a defect of that frame alone). ``behind_m``: something flat that far behind the LiDAR
    (its 0 deg points to the rear, lidar.yaml), 20 degrees to each side. ``behind_unseen``: no return from the 60
    degrees to each side of straight behind (``ranges`` "nr1", the operating driver's: +inf; without it: NaN); ``ahead_unseen``: of straight ahead. ``last_valid_ns``: the newest frame sent not empty;
    ``first_empty_ns``: the first frame sent empty."""

    def __init__(self, path, *, n=800, range_m=8.0, hz=10.0, ranges=None):
        super().__init__(daemon=True)
        ra = mr._adapter()  # noqa: SLF001 -- the record maker's import of the ROS adapter module
        self.ra, self.path, self.n, self.range_m, self.period = ra, str(path), n, float(range_m), 1.0 / hz
        self.stream = ra.SdkStream(RUN, {k: v for k, v in mr.FACTS.items() if k in ("image_id", "usb", "host")})
        self.ranges_said = ranges
        self._starts("fedcba9876543210")
        self.no_return = np.inf if ranges == "nr1" else np.nan
        self._halt, self._cut = threading.Event(), threading.Event()
        self.sent, self.cut_ns = 0, None
        self.mode, self.long_next, self.long_sent, self.sparse_next, self.last_valid_ns = "normal", 0, 0, 0, None
        self.first_empty_ns = None
        self.behind_m, self.behind_unseen, self.ahead_unseen = None, False, False
        self.span_s = 0.098  # first beam to last
        self.world = None  # tests/integration/truck_scene.py's: what stands round the truck, instead of the empty corridor
        self.silent_deg = None  # (from, to): nothing comes back from these bearings of the truck (0 ahead, left positive)
        self.sock = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)

    def _starts(self, start_id):
        self.start_id = start_id
        self.stream.on_info(json.dumps({"format": "sdk_mono_v2", "run": RUN, "start": start_id,
                                        **{k: SDK_FACTS[k] for k in ("ans_type", "sample_period_us", "baudrate")},
                                        **({} if self.ranges_said is None else {"ranges": self.ranges_said})}))

    def cut(self):
        self.cut_ns = time.monotonic_ns()
        self._cut.set()

    def back(self):
        """The LiDAR's driver started anew after ``cut``: a new connection."""
        self.stream = self.ra.SdkStream(RUN, {k: v for k, v in mr.FACTS.items() if k in ("image_id", "usb", "host")})
        self._starts(f"{int(self.start_id, 16) - 1:016x}")
        self._cut.clear()

    def stop(self):
        self._halt.set()
        self.join(5)
        self.sock.close()

    def _ranges(self, empty_):
        r = np.full(self.n, self.range_m)
        if empty_:
            r[:] = np.nan
        elif self.sparse_next > 0:
            r[np.arange(self.n) % 5 != 0] = np.nan
        if self.behind_m is not None and not empty_:
            a = -math.pi + 2 * math.pi / self.n * np.arange(self.n)
            near = np.abs(a) <= math.radians(20.0)
            r[near] = float(self.behind_m) / np.cos(a[near])
        if self.behind_unseen and not empty_:
            r[np.abs(-math.pi + 2 * math.pi / self.n * np.arange(self.n)) <= math.radians(60.0)] = self.no_return
        if self.ahead_unseen and not empty_:
            r[np.abs(-math.pi + 2 * math.pi / self.n * np.arange(self.n)) >= math.radians(120.0)] = self.no_return
        if self.silent_deg is not None and not empty_:
            b = np.mod(360.0 / self.n * np.arange(self.n) + 180.0, 360.0) - 180.0  # from its -180 deg, straight ahead
            r[(b >= self.silent_deg[0]) & (b < self.silent_deg[1])] = self.no_return
        return list(r)

    def run(self):
        j = 0
        while not self._halt.is_set():
            if not self._cut.is_set() and os.path.exists(self.path):
                long_ = self.long_next > 0
                empty_ = self.mode == "empty"  # one read: the frame made and its record agree (Codex impl r3)
                span = 0.2 if long_ else self.span_s
                now = time.monotonic_ns()
                first = now - int(span * 1e9) - 2_000_000 - (0 if self.world is None else truck_scene.LOG_LATE_NS)
                seen = self._ranges(empty_) if self.world is None or empty_ else list(self.world(first, int(span * 1e9), self.n, 12.0))
                msg = SimpleNamespace(
                    ranges=seen, intensities=[], angle_min=-math.pi,
                    angle_increment=2 * math.pi / self.n, time_increment=float(np.float32(span / (self.n - 1))),
                    scan_time=float(np.float32(span)), range_min=0.1, range_max=12.0,
                    header=SimpleNamespace(stamp=SimpleNamespace(sec=first // 10**9, nanosec=first % 10**9),
                                           frame_id=f"laser@sdk_mono_v2#{RUN}.{self.start_id}"))
                off = time.time_ns() - time.monotonic_ns()
                out, why = self.stream.on_scan(first, msg.scan_time, now, off, frame_id=msg.header.frame_id)
                if why is None:
                    j += 1
                    frame = self.ra.make_frame(msg, scan_id=j, recv_mono_ns=now, sys_minus_mono_ns=off, gen=out["gen"],
                                               stamp_kind=out["stamp_kind"], sdk=out["sdk"])
                    with contextlib.suppress(OSError):
                        self.sock.sendto(frame, self.path)
                        self.sent += 1
                        if long_:
                            self.long_next -= 1
                            self.long_sent += 1
                        if not empty_:
                            self.last_valid_ns = now
                        elif self.first_empty_ns is None:
                            self.first_empty_ns = now
                        if self.sparse_next > 0 and not empty_:
                            self.sparse_next -= 1
            self._halt.wait(self.period)


class OperatingConsole(Console):
    """The HIL test's console client, from the run's own page: the REAL console refuses any other Origin."""

    async def _open(self):
        self.ws = await connect(f"ws://127.0.0.1:{self.port}/api/v1/control", origin=f"http://127.0.0.1:{self.port}")
        await self.ws.send(json.dumps({"t": "hello", "api": "console/1", "client_id": "e2e-test"}))
        welcome = json.loads(await self.ws.recv())
        self.token, self.epoch = welcome.get("request_token"), welcome["session_epoch"]
        self.reader = asyncio.ensure_future(self._read())


class Operating:
    """The model on the test's pty, the scan producer, the fake bridge and the run's child."""

    def __init__(self, model, tmp_path: Path, site: Site, *, duration_s=120, model_args=(),
                 product=None, extra_argv=(), fake_owner=None, slam_path=None, record_close_fails=False,
                 recovery_state=None, scan_ranges=None, slow=None, fork_camera=None):
        self.tmp, self.site = tmp_path, site
        self.out = tmp_path / "run"
        self.logs = rt_evidence.memory_folder(tmp_path)  # in memory while it runs; close() brings them to tmp_path
        master, slave = os.openpty()
        self.slave_name = os.ttyname(slave)
        self.model = subprocess.Popen([str(model), "--link-fd", str(master), "--hil-plant", "0",
                                       "--duration-ms", str(int((duration_s + 60) * 1000)),
                                       "--accept-log", str(self.accept_log), "--axis-log", str(self.axis_log),
                                       *map(str, model_args)],
                                      pass_fds=(master,), start_new_session=True)
        os.close(master)
        self._slave = slave
        self.bridge = FakeBridge(tmp_path / "slam.sock", map_id=site.map_id, laser=site.laser)
        self.bridge.start()
        self.scan = ScanProducer(tmp_path / "scan.sock", ranges=scan_ranges)
        self.scan.start()
        cfg = tmp_path / "child.json"
        cfg.write_text(json.dumps({"argv": site.argv(self.slave_name, self.out, duration_s, tmp_path / "scan.sock",
                                                     slam_path or self.bridge.path, *extra_argv),
                                   "product": site.product if product is None else product, "serial": SERIAL,
                                   "writes_log": str(self.writes_log), "fake_owner": None if fake_owner is None else {**fake_owner, "axis_log": str(self.axis_log), **(
                                       {"reads": {**fake_owner["reads"], "axis_log": str(self.axis_log)}} if fake_owner.get("reads") else {})},
                                   "record_close_fails": record_close_fails, "slow": slow,
                                   "fork_camera": None if fork_camera is None else {**fork_camera, "axis_log": str(self.axis_log)},
                                   "recovery_state": None if recovery_state is None else str(recovery_state),
                                   "fd": slave}))
        self.proc = subprocess.Popen([sys.executable, str(REPO / "tests/integration/real_operating_child.py"),
                                      str(cfg)], stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True,
                                     env={**os.environ, "PYTHONPATH": str(REPO / "src"),
                                          **({} if recovery_state is None else {"FORKLIFT_STATE_DIR": str(recovery_state)})},
                                     start_new_session=True,
                                     pass_fds=(slave,))
        # the child holds the slave now; the test's own copy closed at once -- one open file description shared by
        # both, so the lock the child takes on it is released only when every copy is closed (the run's own release
        # must be what frees the device)
        os.close(slave)
        self._slave = None
        self.port = None
        self.lines = []

    def wait_console(self, timeout=60):
        """The console line, read with a deadline that holds when the child prints nothing (or hangs)."""
        import select

        end = time.monotonic() + timeout
        fd = self.proc.stdout.fileno()
        os.set_blocking(fd, False)
        buf = b""
        try:
            while time.monotonic() < end:
                ready, _, _ = select.select([fd], [], [], max(0.0, end - time.monotonic()))
                if not ready:
                    break
                chunk = os.read(fd, 65536)  # never a blocking readline: a line without its newline keeps the deadline
                if not chunk:
                    break
                buf += chunk
                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    text = line.decode() + "\n"
                    self.lines.append(text)
                    if text.startswith('{"console"'):
                        self.port = json.loads(text)["port"]
                        return self.port
        finally:
            if buf:
                self.lines.append(buf.decode(errors="replace"))
            os.set_blocking(fd, True)
        return None

    def finish(self, sig=None, timeout=60):
        if sig is not None and self.proc.poll() is None:
            self.proc.send_signal(sig)
        out, err = self.proc.communicate(timeout=timeout)
        self.lines += out.splitlines(keepends=True)
        self.stderr = err
        return self.proc.returncode

    def end(self):
        text = "".join(self.lines)
        i = text.rfind('{\n  "run"')
        return json.loads(text[i:]) if i >= 0 else None

    def rows(self):
        p = self.out / "run.jsonl"
        if not p.exists():
            return []
        # the run may be writing a row as this reads: only whole lines (a newline after them) are rows (ws1 25812:
        # a half-written tick row failed json.loads while the test polled)
        text = p.read_text()
        whole = text if text.endswith("\n") else text[:text.rfind("\n") + 1]
        return [json.loads(x) for x in whole.splitlines() if x.strip()]

    @property
    def writes_log(self):
        return self.logs / "writes.jsonl"

    @property
    def accept_log(self):
        return self.logs / "accept.log"

    @property
    def axis_log(self):
        """Where the model's axes really were: what the tests' operator looks at."""
        return self.logs / "axis.log"

    def writes(self):
        if not self.writes_log.exists():
            return []
        return [json.loads(x) for x in self.writes_log.read_text().splitlines() if x.strip()]

    def close(self):
        for p in (self.proc, self.model):
            if p.poll() is None:
                p.kill()
            with contextlib.suppress(Exception):
                p.wait(10)
        for pipe in (self.proc.stdout, self.proc.stderr):
            with contextlib.suppress(Exception):
                pipe.close()
        self.scan.stop()
        self.bridge.closing()
        self.bridge.stop()
        if self._slave is not None:
            with contextlib.suppress(OSError):
                os.close(self._slave)
        rt_evidence.bring_back(self.logs, self.tmp)  # before a failed test's records are kept (tests/conftest.py)
        self.logs = self.tmp


def _motion_bytes(writes, since_ns=None):
    return sum(w["n"] for w in writes if w["kind"] in ("ARM", "DRIVE") and (since_ns is None or w["ns"] >= since_ns))


@contextlib.contextmanager
def operating(model, tmp_path, site, **kw):
    run = Operating(model, tmp_path, site, **kw)
    try:
        yield run
    finally:
        run.close()


def _explain(run):
    return f"stdout:\n{''.join(run.lines)[-3000:]}\nstderr:\n{(getattr(run, 'stderr', '') or '')[-3000:]}"


# --- case 1: the repository's provisional stop model on an otherwise valid site --------------------------------
def _repository_stop_model(layer: dict) -> None:
    """The repository's own C13 provenance (measured: false until S5) back over the site's measured copy."""
    repo = yaml.safe_load((REAL / "obstacle_layer_real.yaml").read_text())
    layer["permission"]["stop_model"] = repo["permission"]["stop_model"]


def test_the_repository_stop_model_keeps_a_valid_site_closed_and_nothing_reaches_the_board(mcu_model, tmp_path):
    """U3e-2 (the lock gone): a site valid in everything but the repository's provisional stop model (C13, measured
    only at S5) is refused with exactly those two reasons, and not one byte (no resync byte either) reaches the
    board."""
    site = Site(tmp_path / "site", layer_over=_repository_stop_model)
    with operating(mcu_model, tmp_path, site) as run:
        code = run.finish(timeout=90)
        end = run.end()
        assert code == 2, _explain(run)
        assert end is not None and end["end"]["refused"] == [
            "precondition:C13:layer:permission.stop_model.latency_s:unmeasured",
            "precondition:C13:layer:permission.stop_model.decel_mps2:unmeasured"], _explain(run)
        assert sum(w["n"] for w in run.writes()) == 0, run.writes()[:5]
        assert '"console"' not in "".join(run.lines), _explain(run)  # no console start line (Codex U3e-2 P3)


# --- the operator's steps on the REAL console ---------------------------------------------------------------------
def _events(rows, t):
    return [r for r in rows if r.get("t") == t]


def _written_moving(rows):
    """The moving DRIVEs written whole, with their queued speed by seq."""
    speed = {q["seq"]: q["speed_mps"] for q in _events(rows, "frame_queued") if q.get("purpose") == "drive"}
    return [speed[w["seq"]] for w in _events(rows, "frame_written")
            if w["kind"] == "DRIVE" and speed.get(w["seq"]) not in (None, 0.0)]


def _lease(c):
    c.wait(lambda s: s["permit"]["state"] == "OFF" and s.get("standing"), 20)
    r = c.ask("lease_request")
    assert r["t"] == "ack", r
    c.lease = r["lease_id"]


def _confirm_start(c, timeout=30.0):
    """The session starts by relocalizing (PR 7 design 6.1, 6): the start generation confirmed on the bridge's first
    instance -- asked again while the evidence of this epoch is not there yet -- until ``confirmed``. The operating
    session always opens one: none at all is a failure, not a pass."""
    end = time.monotonic() + timeout
    assert isinstance(c.status.get("relocalize_generation"), int), c.status.get("relocalize_generation")
    while True:
        gen = c.status.get("relocalize_generation")
        if gen is None:
            assert (c.status.get("relocalize") or {}).get("state") == "confirmed", c.status.get("relocalize")
            return
        r = c.ask("relocalize_confirm", generation=gen)
        if r["t"] == "ack":
            s = c.wait(lambda s: (s.get("relocalize") or {}).get("state") not in ("waiting", None), 20)
            if s["relocalize"]["state"] == "confirmed":
                return
        assert time.monotonic() < end, f"the start generation was not confirmed: {r} {c.status.get('relocalize')}"
        time.sleep(0.3)


def _bypass(c, check):
    r = c.ask("check_bypass", check=check, on=True)
    assert r["t"] == "ack", r
    c.wait(lambda s: check in s["bypassed"], 5)


def _register(c):
    r = c.ask("pallet_register", pallet_id="P-S10", pose=list(PALLET))
    assert r["t"] == "ack" and isinstance(r.get("register_serial"), int) and r.get("region"), r
    return r


def _confirm_pallet(c, reg, timeout=20.0):
    """The pallet confirmation as the console sends it (plan 2.6, U3c): the registration and the still span."""
    end = time.monotonic() + timeout
    while True:
        s = c.wait(lambda s: isinstance(s.get("still_serial"), int), 20)
        r = c.ask("operator_start", pallet_id="P-S10", targets_revision=reg["targets_revision"],
                  register_serial=reg["register_serial"], still_serial=s["still_serial"])
        if r["t"] == "ack" or time.monotonic() > end or r.get("reason") not in ("slam_stale", "not_still",
                                                                                 "still_changed"):
            return r
        time.sleep(0.3)


def _ready_to_submit(c):
    _lease(c)
    _confirm_start(c)
    _bypass(c, "d5_pocket")
    _bypass(c, "imu")  # no IMU device on this run: C7 is opened by the session's override (plan 2.7, 6.1)
    return _register(c)


# --- case 3: the normal path -------------------------------------------------------------------------------------
def test_the_operating_run_drives_to_the_lift_stops_and_disarms(mcu_model, tmp_path):
    """Plan 6.1 case 3: relocalization confirmed -> pallet registered -> d5_pocket and imu overridden -> pallet
    confirmed -> submitted -> ARM -> moving DRIVEs, at most 0.20 m/s on the way and 0.06 m/s in the insert -> lift -> the lifted check answered by the lift's encoder ->
    s10_lifted, the S10 stop's DISARM confirmed on the board -> the run's own closing DISARM confirmed, exit 0."""
    site = Site(tmp_path / "site")
    with operating(mcu_model, tmp_path, site, duration_s=150) as run:
        assert run.wait_console() is not None, _explain(run)
        c = OperatingConsole(run.port)
        try:
            reg = _ready_to_submit(c)
            r = _confirm_pallet(c, reg)
            assert r["t"] == "ack" and r.get("region"), r
            r = c.ask("mission_submit", pallet_id="P-S10", destination_id="D-S10",
                      targets_revision=reg["targets_revision"])
            assert r["t"] == "ack", r
            s = c.wait(lambda s: s["operator_request"] is not None or s["permit"]["state"] == "LATCHED", 120)
            # the lift told by its encoder: nobody is asked (docs/plans/2026-12-25-fewer-presses.md)
            assert s["operator_request"] is None and [q["how"] for q in s["self_checks"]] == ["measured"], \
                (s["permit"], s["mission"], s["last_refusal"], s["operator_request"])
            # PR-c2 "two results, in order" (Codex impl round 1 P2-10): the console still open over the end
            run.bridge.closing()
            code = run.finish(signal.SIGINT, timeout=60)
        finally:
            with contextlib.suppress(Exception):
                c.close()
            if run.proc.poll() is None:
                run.bridge.closing()
                code = run.finish(signal.SIGINT, timeout=60)
        rows = run.rows()
        end = _events(rows, "end")[-1]
        assert code == 0, _explain(run)
        # the console was shown the mission's result, then the session's final verdict -- the CLI's own exit
        assert c.final is not None and c.final["exit"] == code and c.final["verdict"] == end["verdict"], c.final
        kinds = [k for k, _ in c.seen]
        assert kinds[-1] == "final" and kinds.count("final") == 1, kinds[-5:]
        shown = [m for k, m in c.seen if k == "status" and m.get("end_reason") == "s10_lifted"]
        assert shown, c.seen[-5:]  # the result reached the console before the final verdict
        assert end["closing"] == "confirmed" and end["record_incomplete"] is None, end
        assert [e["reason"] for e in end["results"]] == ["s10_lifted"], end
        perm = _events(rows, "permit")
        assert any(p["event"] == "control_stop_confirmed" for p in perm), perm[-6:]  # the S10 stop DRIVE taken
        disarmed = [p for p in perm if p["event"] == "disarmed"]
        assert disarmed and disarmed[0]["ns"] < end["closing_started_ns"], perm[-6:]  # the S10 DISARM answered
        # a start alone may ask 0.09 m/s (lead 2026-12-22); every other DRIVE of the insert keeps the bypass's cap, and
        # the approach the site's own (lead 2026-12-24)
        starts = {q["seq"] for q in _events(rows, "frame_queued") if q.get("wheel_start")}
        at_pallet = {q for r in _events(rows, "tick") if r.get("phase") == "insert" for q in r["seqs"]}
        insert = [r for r in rows if r.get("t") != "frame_queued" or r["seq"] in at_pallet]
        moving = _written_moving([r for r in insert if r.get("t") != "frame_queued" or r["seq"] not in starts])
        assert moving and max(abs(v) for v in moving) <= D5_CAP + 1e-9, moving
        assert max(abs(v) for v in _written_moving(insert)) <= 0.09 + 1e-9
        assert max(abs(v) for v in _written_moving(rows)) <= 0.20 + 1e-9
        grants = [r for r in rows if r.get("t") == "real_operating"]
        assert grants and grants[0]["granted"] is True and grants[0]["boot"] == BOOT, grants
        assert run.bridge.error is None and run.bridge.digest is not None
        assert _motion_bytes(run.writes()) > 0


# --- the pallet and its drop placed on the map (docs/plans/2026-12-17-map-placement.md) ------------------------------
def test_a_placement_on_the_map_is_driven_to_and_is_there_on_the_next_run(mcu_model, tmp_path):
    """A site registered with neither a pallet nor a drop (D7) is assembled; with the same files and the same
    registration the map and its picture are on the console, the pallet's placing is its registration, a drop placed after it keeps that, the start goes in the page's
    order (the bypass seen on, the confirmation, the submit) and the truck drives. The next run opens with both."""
    import urllib.request

    site = Site(tmp_path / "site", placed=False)
    spot, drop = [PALLET[0] + 0.30, PALLET[1], PALLET[2]], [4.0, -1.2, -1.5708]
    for name in ("a", "b"):
        (tmp_path / name).mkdir()
    with operating(mcu_model, tmp_path / "a", site, duration_s=150) as run:
        assert run.wait_console() is not None, _explain(run)
        c = OperatingConsole(run.port)
        try:
            s = c.wait(lambda s: s.get("placement") is not None, 10)
            assert s["map"]["pose"] is None and s["path"] is None  # its place is not confirmed yet
            assert s["placement"]["pallet"] is None and s["placement"]["drop"] is None
            assert (s["placement"]["pallet_id"], s["placement"]["drop_id"]) == ("P-S10", "D-S10")
            site_map = s["map"]["site_map"]
            with urllib.request.urlopen(f"http://127.0.0.1:{run.port}{site_map['url']}", timeout=5) as got:
                assert got.headers["Content-Type"] == "image/png" and got.read(8) == b"\x89PNG\r\n\x1a\n"
            assert site_map["map_id"] == site.map_id
            _lease(c)
            _confirm_start(c)
            _bypass(c, "imu")
            at = c.wait(lambda s: s["map"]["pose"] is not None, 10)["map"]["pose"]
            assert math.hypot(at["x_m"], at["y_m"]) < 0.05, at
            put = c.ask("place", item="pallet", id="P-S10", pose=spot)
            assert put["t"] == "ack" and isinstance(put["register_serial"], int), put
            assert c.ask("place", item="drop", id="D-S10", pose=drop)["t"] == "ack"
            s = c.wait(lambda s: s["placement"]["rev"] >= put["placement_rev"] + 1, 5)
            assert s["placement"]["start_bypass"] == ["d5_pocket"]
            assert s["register_region"]["register_serial"] == put["register_serial"]
            reg = {"targets_revision": s["targets_revision"], "register_serial": put["register_serial"]}
            assert s["register_region"]["targets_revision"] == reg["targets_revision"]
            # judged in its own process on the survey map, with the route from where the truck stands (PR-4)
            s = c.wait(lambda s: (s["placement"]["check"] or {}).get("state") in ("ok", "bad", "failed"), 60)
            check = s["placement"]["check"]
            assert check["state"] == "ok" and check["rev"] == s["placement"]["rev"] and len(check["path"]) > 5, check
            _bypass(c, "d5_pocket")
            r = _confirm_pallet(c, reg)
            assert r["t"] == "ack" and r["region"][:2] == pytest.approx(spot[:2]), r
            r = c.ask("mission_submit", pallet_id="P-S10", destination_id="D-S10", targets_revision=reg["targets_revision"])
            assert r["t"] == "ack", r
            _moving_accepted(run)
            s = c.wait(lambda s: s["case_a_view"] is not None, 10)
            assert not [w for w in s["warnings"] if w["kind"] == "case_a_placement"], s["warnings"]
            way, at = s["path"], s["map"]["pose"]  # from where the truck stood to before the pallet, on the same map
            assert 2 <= len(way) <= 200 and math.hypot(way[0][0] - at["x_m"], way[0][1] - at["y_m"]) < 0.5, (way[:2], at)
            assert way[-1][0] < spot[0] and math.dist(way[-1], spot[:2]) < 3.0, (way[-1], spot)
            assert set(s["battery"]) == {"low_v", "v", "raw", "measured"} and s["battery"]["low_v"] == 11.3, s["battery"]
            assert c.ask("place", item="pallet", id="P-S10", pose=None)["reason"] == "mission_active"
        finally:
            with contextlib.suppress(Exception):
                c.close()
            run.bridge.closing()
            run.finish(signal.SIGINT, timeout=60)
    with operating(mcu_model, tmp_path / "b", site, duration_s=60) as run:
        assert run.wait_console() is not None, _explain(run)
        c = OperatingConsole(run.port)
        try:
            s = c.wait(lambda s: s.get("placement") is not None, 10)
            assert s["placement"]["pallet"]["pose"] == pytest.approx(spot)
            assert s["placement"]["drop"]["pose"] == pytest.approx(drop)
            assert s["register_region"]["register_serial"] == s["placement"]["pallet"]["register_serial"]
        finally:
            with contextlib.suppress(Exception):
                c.close()
            run.bridge.closing()
            run.finish(signal.SIGINT, timeout=60)


# --- PR-c2: the operating full transport ends by itself (Codex PR-c2 impl round 3 P2-3) ----------------------------
FULL_S = 600  # the run's own budget is computed (D3); the deadline only bounds a run that never completes


# the lift's KTH at a non-zero raw angle at its zero (the firmware's zero offset moves with it): at raw 0 every frame
# reads 0x0000 and the multi-turn count is never trusted, so row 4b's gate would have no usable STATE
# The model ticks on this host's wall clock: a host stall longer than the lift counter's 3 ms gap (vehicle.yaml lift
# gap_us) loses the multi-turn count and raises the epoch, which voids a row 4b approval bound to the epoch -- a
# loaded test host, not the MCU's 1 kHz tick. The operating e2e gives the model a 0.5 s test gap (and a speed
# bound the core accepts with it, still 3x the plant's lift).
LIFT_COUNTED = ("--kth-start-raw", "2048,1000")  # M off raw 0: a 0x0000 at rest is a stuck-low line
LIFT_STALL_PROOF = ("--lift-turns", "2:500000")  # 2 counts/ms x 0.5 s: the core's 1536-count bound


def self_answers(rows) -> list:
    """What the vehicle answered itself on the way, in order: ``(kind, how)``. Asked again at one stage counts once."""
    said = [(r["kind"], r["how"]) for r in _events(rows, "self_check") if r["how"] != "again"]
    return [q for i, q in enumerate(said) if i == 0 or q != said[i - 1]]


def _lift_epoch_after_stalls(model, *args) -> tuple[int, int]:
    """The model's lift epoch before and after three 10 ms SIGSTOP stalls (the count must be trusted first)."""
    from test_mcu_host_pty import Bench  # noqa: PLC0415

    from forklift_core.mcu_link.messages import LiftStatus  # noqa: PLC0415

    b = Bench(Path(model), "--hil-plant", "0", *LIFT_COUNTED, *args)
    try:
        assert b.run_until(lambda: b.state() is not None
                           and b.state().lift_status & int(LiftStatus.COUNT_VALID), timeout_s=5.0), b.state()
        before = int(b.state().lift_epoch)
        for _ in range(3):
            stalled_at = int(b.state().mcu_time_us)
            b.proc.send_signal(signal.SIGSTOP)
            time.sleep(0.010)
            b.proc.send_signal(signal.SIGCONT)
            # a STATE the board sent 100 ms after the stall (not one kept from before it)
            assert b.run_until(lambda t=stalled_at: int(b.state().mcu_time_us) > t + 100_000, timeout_s=2.0), b.state()
        s = b.state()
        assert s.lift_status & int(LiftStatus.COUNT_VALID), s
        return before, int(s.lift_epoch)
    finally:
        b.close()


def test_a_host_stall_loses_the_model_lift_count_unless_given_the_test_gap(mcu_model):
    before, after = _lift_epoch_after_stalls(mcu_model)
    assert after > before  # the board's own 3 ms gap: each stall is a loss
    before, after = _lift_epoch_after_stalls(mcu_model, *LIFT_STALL_PROOF)
    assert after == before


def test_the_model_refuses_a_lift_turns_value_it_cannot_read_whole(mcu_model):
    master, slave = os.openpty()
    try:
        for args in (["--lift-turns", "2:500000junk"], ["--lift-turns", "2"], ["--lift-turns", "2:5:6"],
                     ["--lift-turns", "2:500000", "--lift-turns", "2:500000"], ["--lift-turns"]):
            r = subprocess.run([str(mcu_model), "--link", os.ttyname(slave), "--duration-ms", "50", *args],
                               capture_output=True, text=True, timeout=10)
            assert r.returncode == 2 and "--lift-turns" in r.stderr, (args, r.returncode, r.stderr)
    finally:
        os.close(master)
        os.close(slave)


def _board_lift_identity(model) -> dict:
    """The model board's own STATE identifiers a row 4b approval binds (calibration id, boot, count origin, epoch),
    read from one trusted lift count of a short run of the same model with the same arguments (the plant starts the
    same each time, so the origin -- the first trusted raw count -- is the one the operating run will see)."""
    from test_mcu_host_pty import Bench  # noqa: PLC0415

    from forklift_core.mcu_link.messages import LiftStatus  # noqa: PLC0415

    b = Bench(Path(model), "--hil-plant", "0", *LIFT_COUNTED, *LIFT_STALL_PROOF)
    try:
        assert b.run_until(lambda: b.state() is not None
                           and b.state().lift_status & int(LiftStatus.COUNT_VALID), timeout_s=5.0), b.state()
        s = b.state()
        return {"vehicle_calibration": int(s.vehicle_calibration), "boot_id": int(s.boot_id),
                "lift_origin_count": int(s.lift_origin_count), "lift_epoch": int(s.lift_epoch)}
    finally:
        b.close()


def _closed_record(state: Path) -> None:
    """The vehicle's recovery record closed by an earlier run (as the HIL transport tests' ``closed_record``)."""
    state.mkdir(parents=True, exist_ok=True)
    (state / rec.RECORD_NAME).write_text(json.dumps({
        "schema": 1, "status": "closed", "generation": "run-0", "recovery_id": None, "opened": None, "grant": None,
        "closed": {"time_unix": 1.0, "how": "field_recovery", "by": "run-0"}}))


def _approved_inside_free(identity: dict):
    """A site whose layer file carries row 4b's per-state mapping, bound to the board's identifiers and this site's
    LiDAR settings hash -- what the hardware day writes once both cargo states are approved (the operating loader
    refuses a plain ``true``). The range spans the model's whole lift travel; the error terms are test values."""
    def over(cfg: Path) -> None:
        import hashlib  # noqa: PLC0415

        layer = yaml.safe_load((cfg / "obstacle_layer_real.yaml").read_text())
        binding = {**identity, "lidar_sha256": hashlib.sha256((cfg / "lidar.yaml").read_bytes()).hexdigest()}
        layer["grid"]["inside_free_observed"] = {
            "lift_speed_bound_mps": 0.12, "reading_error_m": 0.002,
            "unloaded": {"lift_m": [-0.05, 0.40], "binding": binding},
            "loaded": {"lift_m": [-0.05, 0.40], "binding": binding}}
        (cfg / "obstacle_layer_real.yaml").write_text(yaml.safe_dump(layer, sort_keys=False))
    return over


def test_the_operating_full_transport_ends_by_itself_with_the_final_verdict_shown_then_exit_0(mcu_model, tmp_path):
    """No signal (``--one-mission``): the operator answers lifted / settled / withdrawn, the mission completes, the run collects it and
    ends on ``mission_done``; the console is shown the result, then the one ``real_final`` (exit 0, the insert
    record closed, the device released), and the process exits 0. The site has both cargo states approved by row 4b
    (bound to the model board), as the hardware day has before the operating full transport is expected to finish by
    itself: without it the body's own cells stay unknown and the return may stop on the obstacle handling (the
    teleop-assisted finish, held by the HIL test of the layer file's value)."""
    identity = _board_lift_identity(mcu_model)
    site = Site(tmp_path / "site", cfg_over=_approved_inside_free(identity))
    state = tmp_path / "state"
    _closed_record(state)  # the vehicle's record closed: the opening claims it and the insert opens and closes its own
    with operating(mcu_model, tmp_path, site, duration_s=FULL_S, extra_argv=("--full-transport", "--one-mission"),
                   recovery_state=state, model_args=(*LIFT_COUNTED, *LIFT_STALL_PROOF)) as run:
        assert run.wait_console() is not None, _explain(run)
        c = OperatingConsole(run.port)
        answered, seen = [], set()
        try:
            reg = _ready_to_submit(c)
            r = _confirm_pallet(c, reg)
            assert r["t"] == "ack" and r.get("region"), r
            r = c.ask("mission_submit", pallet_id="P-S10", destination_id="D-S10",
                      targets_revision=reg["targets_revision"])
            assert r["t"] == "ack", r
            end_at = time.monotonic() + FULL_S
            while run.proc.poll() is None and time.monotonic() < end_at:
                s = c.status
                op = None if s is None else s.get("operator_request")
                if op is not None and op["serial"] not in seen:
                    seen.add(op["serial"])
                    with contextlib.suppress(AssertionError):  # the run may end while answering
                        a = c.ask("operator_answer", kind=op["kind"], serial=op["serial"],
                                  verdict=rt_evidence.looked_at(run.axis_log, op))
                        if a["t"] == "ack":
                            answered.append(op["kind"])
                time.sleep(0.05)
            code = run.finish(timeout=90)  # never a signal: the run ended on its own or the test fails here
        finally:
            with contextlib.suppress(Exception):
                c.close()
            if run.proc.poll() is None:
                run.bridge.closing()
                run.finish(signal.SIGINT, timeout=60)
    rows = run.rows()
    end = _events(rows, "end")[-1]
    phases = []
    for r in _events(rows, "tick"):
        if not phases or phases[-1] != r.get("phase"):
            phases.append(r.get("phase"))
    latched = next((p for p in _events(rows, "permit") if p.get("event") == "latched"), None)
    warns: dict = {}
    for w in _events(rows, "warning"):
        warns[w.get("kind")] = warns.get(w.get("kind"), 0) + 1
    gate_rows = _events(rows, "inside_free")
    verdicts: dict = {}
    for g in gate_rows:
        verdicts[g.get("verdict")] = verdicts.get(g.get("verdict"), 0) + 1
    tail_verdicts: dict = {}
    for g in gate_rows[-100:]:
        tail_verdicts[g.get("verdict")] = tail_verdicts.get(g.get("verdict"), 0) + 1
    unconf = [{k: w.get(k) for k in ("states", "reasons", "time_s")} for w in _events(rows, "warning")
              if w.get("kind") == "layer_inside_free_unconfirmed"]
    story = (f"gate verdicts {verdicts}, last 100 {tail_verdicts}; start issues {unconf}; probe {identity}; "
             f"phases {phases[-14:]}; answered {answered}; results {end.get('results')}; latch "
             f"{None if latched is None else (latched.get('reason'), latched.get('phase'))}; warnings {warns}; "
             f"last status mission {None if c.status is None else c.status.get('mission')} refusal "
             f"{None if c.status is None else c.status.get('last_refusal')}")
    cfg_ev = _events(rows, "inside_free_config")
    assert cfg_ev and cfg_ev[0]["per_scan_gate"] is True, cfg_ev  # the 4b gate assembled from the site's mapping
    assert "layer_inside_free_unconfirmed" not in warns, story  # both states usable on the board of now
    assert code == 0 and end["reason"] == "mission_done" and end["verdict"] == "done", story
    assert [e["reason"] for e in end["results"]][-1:] == ["complete"], end["results"]
    # nobody is asked: the lift's encoder and the distance answer (docs/plans/2026-12-25-fewer-presses.md)
    assert not answered and self_answers(rows) == [("lifted", "measured"), ("settled", "measured"),
                                                   ("withdrawn", "distance")], (answered, self_answers(rows))
    assert end["insert_record"]["state"] == "closed" and end["claim_released"] is True, end
    on_disk = rec.read_record(rec.RecordPaths(state / rec.RECORD_NAME, state / rec.LOCK_NAME))
    assert on_disk.status == "closed" and on_disk.closed["how"] == "withdrawn", on_disk
    assert c.final is not None and c.final["exit"] == 0 and c.final["verdict"] == "done", c.final
    assert c.final["claim_released"] is True and c.final["insert_record"]["state"] == "closed", c.final
    kinds = [k for k, _ in c.seen]
    assert kinds[-1] == "final" and kinds.count("final") == 1, kinds[-5:]
    assert [m for k, m in c.seen if k == "status" and m.get("end_reason") == "complete"], c.seen[-5:]


# --- case 4: refused before departure ----------------------------------------------------------------------------
def test_a_submit_without_the_pallet_confirmation_never_moves_the_board(mcu_model, tmp_path):
    """Plan 6.1 case 4: everything else ready, no pallet confirmation -> the submit's exact refusal, and not one ARM
    or DRIVE byte for the whole run."""
    site = Site(tmp_path / "site")
    with operating(mcu_model, tmp_path, site, duration_s=150) as run:  # run time to spare: only the confirmation lacks
        assert run.wait_console() is not None, _explain(run)
        c = OperatingConsole(run.port)
        try:
            reg = _ready_to_submit(c)
            r = c.ask("mission_submit", pallet_id="P-S10", destination_id="D-S10",
                      targets_revision=reg["targets_revision"])
            assert r["t"] == "reject" and r["reason"].endswith("operator_start:unconfirmed"), r
            time.sleep(2.0)
        finally:
            with contextlib.suppress(Exception):
                c.close()
            run.bridge.closing()
            code = run.finish(signal.SIGINT, timeout=60)
        assert code == 0, _explain(run)
        assert _motion_bytes(run.writes()) == 0, [w for w in run.writes() if w["kind"] in ("ARM", "DRIVE")][:5]


def test_one_reason_left_in_the_judgement_refuses_the_assembly(mcu_model, tmp_path):
    """Plan 6.1 case 4: with fault_detection unset the judgement is exactly that one reason -- the run is
    not assembled and nothing reaches the board."""
    site = Site(tmp_path / "site", record_over=lambda rec: rec["items"].__setitem__("fault_detection", None))
    with operating(mcu_model, tmp_path, site) as run:
        code = run.finish(timeout=90)
        end = run.end()
        assert code == 2, _explain(run)
        assert end["end"]["refused"] == ["precondition:C3:fault_detection:unset"], _explain(run)
        assert sum(w["n"] for w in run.writes()) == 0


# --- case 5: the scan cut while driving --------------------------------------------------------------------------
def _moving_accepted(run, timeout_s=90, since_ns=0):
    """The model's acceptance row of the first moving DRIVE the run wrote after ``since_ns`` (same boot and seq, at or after its last
    write's entry)."""
    end_t = time.monotonic() + timeout_s
    while True:
        assert time.monotonic() < end_t, "no moving DRIVE accepted by the board"
        rows = run.rows()
        speed = {q["seq"]: q["speed_mps"] for q in _events(rows, "frame_queued") if q.get("purpose") == "drive"}
        written = [w for w in _events(rows, "frame_written")
                   if w["kind"] == "DRIVE" and speed.get(w["seq"]) not in (None, 0.0) and w["written_ns"] > since_ns]
        acc = accept_rows(run.accept_log) if run.accept_log.exists() else []
        for w in written:
            hit = accepted(acc, "DRIVE", w["seq"], BOOT, w["last_write_ns"] or w["written_ns"])
            if hit is not None and hit["verdict"] == "accepted":
                return hit
        time.sleep(0.2)


def _moving_rows(rows):
    """The moving DRIVEs written whole (their frame_written rows)."""
    speed = {q["seq"]: q["speed_mps"] for q in _events(rows, "frame_queued") if q.get("purpose") == "drive"}
    return [w for w in _events(rows, "frame_written") if w["kind"] == "DRIVE" and speed.get(w["seq"]) not in (None, 0.0)]


def _driving_accepted(run, c):
    reg = _ready_to_submit(c)
    assert _confirm_pallet(c, reg)["t"] == "ack"
    assert c.ask("mission_submit", pallet_id="P-S10", destination_id="D-S10",
                 targets_revision=reg["targets_revision"])["t"] == "ack"
    return _moving_accepted(run)


def test_sparse_scans_and_a_too_long_frame_warn_and_the_truck_drives_on(mcu_model, tmp_path):
    """Bundle 5a (user 2026-12-06): while driving, one frame spanning longer than the period is dropped alone (no
    boundary, no latch), and two scans with four beams in five missing are taken by the layer with one warning at
    their start and one at their end, kept from SLAM; the truck goes on moving."""
    site = Site(tmp_path / "site")
    with operating(mcu_model, tmp_path, site, duration_s=150) as run:
        assert run.wait_console() is not None, _explain(run)
        c = OperatingConsole(run.port)
        try:
            _driving_accepted(run, c)
            t0 = time.monotonic_ns()
            run.scan.long_next = 1
            time.sleep(1.0)
            # two sparse revolutions: SLAM, offered neither, sees 0.3 s between good scans -- inside its 0.5 s
            # freshness limit with the first beam's lead (Codex impl r1 P2-5, r2 P2); what is checked is the layer's
            # intake and the warnings, not SLAM's own stop
            run.scan.sparse_next = 2
            time.sleep(1.5)
            t1 = time.monotonic_ns()
            # the tick under way at t1 ends before the console closes: a latch is stamped with its tick's start, so the
            # close's own stop could fall inside the window (ws1 29254, 2026-12-17: the SIGINT came 0.4 ms after it)
            time.sleep(0.1)
        finally:
            with contextlib.suppress(Exception):
                c.close()
            run.bridge.closing()
            code = run.finish(signal.SIGINT, timeout=60)
        rows = run.rows()
        assert run.scan.long_sent == 1
        warned = [(w["kind"], w.get("sensor"), w.get("episode")) for w in _events(rows, "warning")
                  if w["kind"].startswith("scan_sparse")]
        assert warned[:2] == [("scan_sparse", "lidar", 1), ("scan_sparse_end", "lidar", 1)], warned
        assert not [p for p in _events(rows, "permit") if p.get("event") == "latched" and t0 <= p["ns"] <= t1], \
            [(p["event"], p.get("reason")) for p in _events(rows, "permit") if p["ns"] >= t0]
        assert not [b for b in _events(rows, "scan_boundary") if t0 <= b["ns"] <= t1]
        assert [w for w in _moving_rows(rows) if t0 <= w["written_ns"] <= t1]  # moving through it
        end = run.end()["end"]
        assert end["scan_counts"].get("layer_scan_too_long") == 1, end["scan_counts"]
        assert end["layer_counts"].get("scans_sparse") == 2 and run.scan.sparse_next == 0, end["layer_counts"]
        assert end["counts"].get("slam_skipped_sparse") == 2, end["counts"]  # neither offered SLAM
        vs = end["scan_valid_summary"]["lidar"]  # plan 2026-12-07 D2a: in the end row, after the closing
        assert vs["sparse"] == 2 and vs["accepted"] > 2 and vs["longest_sparse"]["scans"] >= 1, vs
        assert code == 0, _explain(run)


def test_empty_scans_while_driving_stop_the_truck_by_the_layers_deadline(mcu_model, tmp_path):
    """Bundle 5a (Codex plan r6): scans with every beam missing are no obstacle evidence -- never placed, the scan
    deadline unmet. The map in use is driven on from only as far as its age, held against the stop, allows (lead 2026-12-24),
    ``SCAN_MAX_AGE_S`` at most: past it no moving DRIVE is written, and the warning names the empty scan."""
    site = Site(tmp_path / "site")
    with operating(mcu_model, tmp_path, site, duration_s=150) as run:
        assert run.wait_console() is not None, _explain(run)
        c = OperatingConsole(run.port)
        try:
            _driving_accepted(run, c)
            run.scan.mode = "empty"
            time.sleep(3.0)
        finally:
            with contextlib.suppress(Exception):
                c.close()
            run.bridge.closing()
            code = run.finish(signal.SIGINT, timeout=60)
        rows = run.rows()
        w = [x for x in _events(rows, "warning") if x["kind"] == "scan_sparse"]
        assert w and w[0]["reason"] == "empty_scan" and w[0]["sensor"] == "lidar", _events(rows, "warning")
        # the last scan with beams began before the first empty one was made: past its greatest age no moving DRIVE is
        # queued, nor one queued earlier written out (Codex impl r4 P2) -- whichever saw it first, the layer's old map
        # or the SLAM, which has no scan to answer either
        by = run.scan.first_empty_ns + int(SCAN_MAX_AGE_S * 1e9)
        queued = _events(rows, "frame_queued")
        assert any(q.get("purpose") == "hold" and run.scan.first_empty_ns <= q["decided_ns"] <= by for q in queued)
        moved = [q for q in queued if q.get("purpose") == "drive" and q["speed_mps"] != 0.0 and q["decided_ns"] > by]
        assert moved == [], moved[:3]
        sent = [w for w in _moving_rows(rows) if w["written_ns"] > by + 1_000_000]
        assert sent == [], sent[:3]
        end = run.end()["end"]
        assert end["layer_counts"].get("scans_empty", 0) >= 10, end["layer_counts"]
        assert code == 0, _explain(run)


def test_a_scan_cut_while_driving_stands_the_truck_and_no_motion_byte_follows(mcu_model, tmp_path):
    """Plan 6.1 case 5 (Codex impl round 1 P2-test-1): a moving DRIVE accepted by the board first; then the scans stop
    -- the host lets go on the scan's own evidence (a scan boundary), its DISARM is written and a DISARMED STATE of the
    same boot naming its seq comes back, all before the test's signal; from there on, no ARM or DRIVE byte. The mission
    stands for the scans' return (2026-12-29; until then it was latched and over)."""
    site = Site(tmp_path / "site")
    with operating(mcu_model, tmp_path, site, duration_s=150) as run:
        assert run.wait_console() is not None, _explain(run)
        c = OperatingConsole(run.port)
        try:
            reg = _ready_to_submit(c)
            assert _confirm_pallet(c, reg)["t"] == "ack"
            assert c.ask("mission_submit", pallet_id="P-S10", destination_id="D-S10",
                         targets_revision=reg["targets_revision"])["t"] == "ack"
            moving_accepted = _moving_accepted(run)
            run.scan.cut()
            c.wait(lambda s: s["permit"]["state"] == "REARMING", 30)
            time.sleep(1.5)  # its DISARM goes out and is answered
            assert c.status["mission"]["status"] == "running", c.status["mission"]
            signal_ns = time.monotonic_ns()
        finally:
            with contextlib.suppress(Exception):
                c.close()
            run.bridge.closing()
            code = run.finish(signal.SIGINT, timeout=60)
        rows = run.rows()
        perm = _events(rows, "permit")
        latch = next((p for p in perm if p.get("event") == "let_go" and p["ns"] >= run.scan.cut_ns), None)
        # the verification table's transition: the scan source's boundary after the cut, and the latch it causes
        # (impl round 2 P2-4) -- not any scan-named stop
        assert latch is not None and latch.get("reason") == "scan_generation_changed", [
            (p["event"], p.get("reason")) for p in perm if p["ns"] >= run.scan.cut_ns]
        boundary = [b for b in _events(rows, "scan_boundary") if run.scan.cut_ns <= b["ns"] <= latch["ns"]]
        assert boundary, _events(rows, "scan_boundary")[-3:]
        assert latch["ns"] < signal_ns
        from forklift_core.mcu_link.messages import Mode

        dis = [w for w in _events(rows, "frame_written") if w["kind"] == "DISARM" and latch["ns"] <= w["written_ns"]
               < signal_ns]
        assert dis, [(p["event"], p.get("reason")) for p in perm if p["ns"] >= run.scan.cut_ns]
        boot = moving_accepted["boot"]
        conf = [st for st in _events(rows, "state") if st["boot"] == boot and st["last_rx_seq"] == dis[0]["seq"]
                and st["mode"] == int(Mode.DISARMED) and st["rx_ns"] > dis[0]["written_ns"]]
        assert conf and conf[0]["rx_ns"] < signal_ns, (dis[0], conf[:1], signal_ns)
        assert _motion_bytes(run.writes(), since_ns=latch["ns"]) == 0, [
            w for w in run.writes() if w["kind"] in ("ARM", "DRIVE") and w["ns"] >= latch["ns"]][:5]
        assert code == 0, _explain(run)  # the signal's closing confirmed


# --- case 2: the command line on the repository's own settings -------------------------------------------------------
def test_the_command_line_takes_the_real_preparation_and_refuses_an_unregistered_site(tmp_path):
    """Plan 6.1 case 2 (Codex round 2 P3): every required argument given, the repository's own configuration, a site
    record the registry does not hold -> the preparation refuses (precondition:site_bundle:no_row) before the device
    is ever opened. It shows the CLI runs the operating preparation itself."""
    site_record = tmp_path / "site_record.yaml"
    site_record.write_text("site: nowhere\n")
    device = tmp_path / "no-device"
    args = [sys.executable, str(REPO / "tools/real_autonomy.py"), "--run", "--client", "real", "--device", str(device),
            "--scan-socket", str(tmp_path / "scan.sock"), "--slam-bridge", str(tmp_path / "slam.sock"),
            "--site-record", str(site_record), "--bundle-root", str(tmp_path), "--duration-s", "30",
            "--out-dir", str(tmp_path / "run"), "--imu-device", "none"]
    p = subprocess.run(args, capture_output=True, text=True, timeout=120,
                       env={**os.environ, "PYTHONPATH": str(REPO / "src")})
    assert p.returncode == 2, p.stdout + p.stderr
    text = p.stdout
    doc = json.loads(text[text.rfind('{\n  "run"'):])
    assert doc["end"]["refused"] == ["precondition:site_bundle:no_row"], doc
    assert doc["end"]["opened"] == [] and not device.exists() and not (tmp_path / "scan.sock").exists()


# --- case 6: what the tool itself owns -----------------------------------------------------------------------------
def _try_lock(path) -> bool:
    """A competitor's attempt on the device: open it and take the executor lock (both must succeed)."""
    import fcntl

    try:
        fd = os.open(path, os.O_RDWR | os.O_NONBLOCK | os.O_NOCTTY)
    except OSError:
        return False
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        return True
    except OSError:
        return False
    finally:
        os.close(fd)


def _driving(c, run):
    reg = _ready_to_submit(c)
    assert _confirm_pallet(c, reg)["t"] == "ack"
    assert c.ask("mission_submit", pallet_id="P-S10", destination_id="D-S10",
                 targets_revision=reg["targets_revision"])["t"] == "ack"
    end_t = time.monotonic() + 90
    while not _written_moving(run.rows()):
        assert time.monotonic() < end_t, "no moving DRIVE written"
        time.sleep(0.2)


def test_a_stale_current_site_is_refused_before_the_board_and_a_current_one_passes_on(tmp_path):
    """2026-12-08 slam launch hook 1.2: the run checks the current site right before the board. A pointer naming
    another S10-A refuses with nothing opened and the end row names both values; the site's own pointer lets the run
    go on to the board (here no device: device_unopenable)."""
    site = Site(tmp_path / "site")
    device = tmp_path / "no-device"

    def run(out):
        argv = site.argv(device, out, 30, tmp_path / f"{out.name}.sock", tmp_path / "slam.sock")
        p = subprocess.run([sys.executable, str(REPO / "tools/real_autonomy.py"), *argv], capture_output=True,
                           text=True, timeout=120, env={**os.environ, "PYTHONPATH": str(REPO / "src")})
        text = p.stdout
        return p.returncode, json.loads(text[text.rfind('{\n  "run"'):])["end"], p.stderr

    site.write_pointer(s10a_sha256="0" * 64)
    code, end, err = run(tmp_path / "stale")
    assert code == 2 and end["refused"] == ["current_site_stale:s10a_sha256"], end
    assert end["opened"] == [] and not device.exists()
    assert end["current_site"]["run"]["s10a_sha256"] == _sha(site.cfg / "s10a.yaml")
    assert end["current_site"]["pointer"]["s10a_sha256"] == "0" * 64
    assert "current_site_stale:s10a_sha256" in err
    site.write_pointer()
    code, end, err = run(tmp_path / "current")
    assert code == 2 and end["reason"].startswith("device_unopenable"), end
    assert "current_site" not in end


def test_a_signal_while_driving_holds_the_device_until_the_disarm_is_confirmed(mcu_model, tmp_path):
    """Plan 6.1 case 6 (Codex round 2 P2-3): SIGTERM while moving DRIVEs are written -- until the closing DISARM is
    confirmed no other process can take the device's lock; once the run has let go, one can."""
    site = Site(tmp_path / "site")
    with operating(mcu_model, tmp_path, site, duration_s=150) as run:
        assert run.wait_console() is not None, _explain(run)
        c = OperatingConsole(run.port)
        tries = []
        try:
            _driving(c, run)
            run.bridge.closing()
            run.proc.send_signal(signal.SIGTERM)
            give_up = time.monotonic() + 60
            while run.proc.poll() is None:
                ok = _try_lock(run.slave_name)
                tries.append((time.monotonic_ns(), ok, run.proc.poll() is None))  # stamped after the attempt returned
                assert time.monotonic() < give_up, "the run did not end after SIGTERM"
                time.sleep(0.002)
        finally:
            with contextlib.suppress(Exception):
                c.close()
            run.bridge.closing()
            code = run.finish(timeout=60)
        after = _try_lock(run.slave_name)
        rows = run.rows()
        end = _events(rows, "end")[-1]
        assert end["closing"] == "confirmed" and end["reason"] == "signal", end
        assert code == 0, _explain(run)
        confirmed = end["closing_confirmed_ns"]
        early = [ok for ns, ok, _alive in tries if ns < confirmed]
        assert early and not any(early), tries[:5]  # never the competitor's before the DISARM was confirmed
        # the device let go by the run itself after the confirmation, while its cleanup still ran -- not by its exit
        assert any(ok and alive for ns, ok, alive in tries if ns >= confirmed), tries[-5:]
        assert after is True


def test_a_lost_device_while_driving_revokes_and_is_never_reopened(mcu_model, tmp_path):
    """Plan 6.1 case 6: the board's link goes away while moving (the model killed: the pty's other end closes) -- the
    run ends with link_lost, the permission revoked, no reopening, and a non-zero exit."""
    site = Site(tmp_path / "site")
    with operating(mcu_model, tmp_path, site, duration_s=150) as run:
        assert run.wait_console() is not None, _explain(run)
        c = OperatingConsole(run.port)
        try:
            _driving(c, run)
            run.bridge.closing()
            run.model.kill()
            run.model.wait(10)
            code = run.finish(timeout=60)
        finally:
            with contextlib.suppress(Exception):
                c.close()
        rows = run.rows()
        end = _events(rows, "end")[-1]
        assert end["closing"] == "link_lost" and end.get("device_lost"), end
        revoked = [r for r in rows if r.get("t") == "real_operating" and r.get("granted") is False]
        assert revoked and str(revoked[0]["reason"]).startswith("device_lost"), revoked
        assert code != 0, _explain(run)
        assert end["opened"] == [run.slave_name]  # opened once



def test_the_child_takes_only_the_tests_pty(tmp_path):
    """Codex U3e-1 implementation round 1 P1: the child that hands out a test identity runs only on
    the pty fd the test gave it -- a regular file's fd (or a real tty's) is refused before anything else."""
    f = tmp_path / "not-a-pty"
    f.write_bytes(b"")
    fd = os.open(f, os.O_RDWR)
    try:
        cfg = tmp_path / "child.json"
        cfg.write_text(json.dumps({"argv": [], "product": PRODUCT, "serial": SERIAL, "fd": fd,
                                   "writes_log": str(tmp_path / "w.jsonl")}))
        p = subprocess.run([sys.executable, str(REPO / "tests/integration/real_operating_child.py"), str(cfg)],
                           capture_output=True, text=True, timeout=60, pass_fds=(fd,),
                           env={**os.environ, "PYTHONPATH": str(REPO / "src")})
    finally:
        os.close(fd)
    assert p.returncode == 2 and json.loads(p.stdout)["refused"] == ["child_fd_not_a_pty"], p.stdout + p.stderr
    assert not (tmp_path / "w.jsonl").exists()
