#!/usr/bin/env python3
"""The real truck's mount and wheel calibration (docs/design/2026-12-03-p3-calibrate-d435i-owner.md 2.4).

Every subcommand keeps its raw input and the computation in a measurement record
(``<records>/calib_<command>_<stamp>.json``, raw data beside it, hashed in the record) and writes only what the
operating loader takes, as one atomic value-token replacement (``station/config_patch``); a provenance's ``source``
is ``real_calibrate:<command>:<first 12 hex of the record's sha256>``. The candidate file is read by its operating
loader before it replaces the old one. What the write voids (S10 items, C12, survey maps, the IMU level reference)
is printed one line each -- nothing to confirm.

Planned remount order: ``invalidate-mount`` (under the device lock, before taking the camera off) -> remount ->
``camera-mount`` -> ``imu-level``. Until both succeed the depth mount record and the level reference disagree and
C7 stays closed.

``imu-stand`` is the short way to the tilt watch (docs/validation/2026-12-22-imu-standing-tilt.md): the truck stands
about 10 s on the level floor, no tape and no camera-mount needed. It writes the level reference
(``safety_watch.yaml``) and the delay bound with its basis (``imu.yaml``) for the capture the operating run opens.

  python tools/real_calibrate.py camera-mount --xy X Y --yaw-deg Y --nominal-pitch-deg P --rides-lift no
  python tools/real_calibrate.py imu-level --deck-level-deg 0.2
  python tools/real_calibrate.py imu-stand
  python tools/real_calibrate.py lidar-mount --scans S.json --xyz X Y Z --yaw-deg Y --wall-side front \\
      --wall-dist-m D1 D2 --corner-span-m L --wall-sector A B
  python tools/real_calibrate.py wheel-radius --vehicle-at-record V.yaml --trial REC START END DIST (x3)
  python tools/real_calibrate.py invalidate-mount --serial SN
  python tools/real_calibrate.py check
"""

from __future__ import annotations

import argparse
import dataclasses
import hashlib
import json
import math
import os
import re
import sys
import tempfile
import time
from pathlib import Path
from typing import NamedTuple

import numpy as np
import yaml

REPO = Path(__file__).resolve().parents[1]

from forklift_core.plant.real_vehicle import (  # noqa: E402
    chassis_path_from,
    load_real_vehicle,
    real_vehicle_from_mapping,
)
from forklift_core.safety.real_watch import (  # noqa: E402
    LEVEL_WITHOUT_MOUNT,
    imu_config_from,
    imu_level_ref_for,
    load_watch_config,
)
from forklift_core.sensors.depth_cfg import (  # noqa: E402
    load_depth_config,
    mount_record,
)
from forklift_core.sensors.imu_source import (  # noqa: E402
    imu_source_config_from,
    imu_timing_approval,
)
from forklift_core.sensors.lidar_cfg import lidar_config_from  # noqa: E402
from forklift_core.station import calibration as cal  # noqa: E402
from forklift_core.station import imu_stand  # noqa: E402
from forklift_core.station.calibration import CalibrationRefused  # noqa: E402
from forklift_core.station.config_patch import (  # noqa: E402
    ConfigPatchRefused,
    patch_config,
)
from forklift_core.station.invalidation import invalidated_by  # noqa: E402

SCHEMA = "real_calibrate/1"
CHECK_IMU_DEG = 1.0          # check: provisional limits against the recorded calibration
CHECK_HEIGHT_M = 0.02
CHECK_ANGLE_DEG = 1.0
IMU_LEVEL_S = 5.0            # imu-level: one unbroken stand this long in device time ...
IMU_LEVEL_SHARE = 0.9        # ... with at least this share of what the opened accel rate gives in it
CAMERA_FRAMES = 15
STAND_WAIT_S = 60.0          # imu-stand: look this long for one stand of imu_stand.SPAN_S
STAND_POLL_S = 0.5


class Paths(NamedTuple):
    depth: Path
    watch: Path
    lidar: Path
    vehicle: Path
    s10: Path
    records: Path
    layer: Path = REPO / "config" / "real" / "obstacle_layer_real.yaml"  # the operating run's (C14's policy input)
    imu: Path = REPO / "config" / "real" / "imu.yaml"  # these three: imu-stand
    camera_owner: Path = REPO / "config" / "real" / "camera_owner.yaml"
    s10a: Path = REPO / "config" / "real" / "s10a.yaml"


def default_paths(records: Path | None = None) -> Paths:
    c = REPO / "config" / "real"
    return Paths(depth=c / "depth.yaml", watch=c / "safety_watch.yaml", lidar=c / "lidar.yaml",
                 vehicle=c / "vehicle.yaml", s10=c / "s10_preconditions.yaml",
                 records=records or REPO / "records" / "calibration")


class Outcome(NamedTuple):
    sha12: str
    record: Path
    status: str                  # config_patch's: written | written_durability_unknown
    invalidated: list
    report_error: str | None = None  # the write landed but what it voids could not be worked out
    warnings: tuple = ()             # (code, detail) the result was written with (wheel-radius, lead 2026-12-08)


class CheckOutcome(NamedTuple):
    code: int                    # 0 matches, 1 differs, 3 unknown
    lines: list


class TrialArg(NamedTuple):
    record: str
    start_marker: int
    end_marker: int
    distance_m: float


# --- shared ---------------------------------------------------------------------------------------------------------
def _read(path: Path) -> dict:
    return yaml.safe_load(Path(path).read_text(encoding="utf-8"))


def _sha(path: Path) -> str:
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def _on_temp(path: Path, data: bytes, loader):
    """Run a path loader on candidate bytes in a temporary file beside ``path`` (relative references still resolve)."""
    fd, tmp = tempfile.mkstemp(dir=Path(path).parent, prefix=".calib-check-", suffix=Path(path).suffix)
    try:
        with os.fdopen(fd, "wb") as f:
            f.write(data)
        return loader(tmp)
    finally:
        os.unlink(tmp)


def _fsync_path(path: Path) -> None:
    fd = os.open(path, os.O_RDONLY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


def _owned(path: Path) -> bool:
    return os.stat(path).st_uid == os.getuid()


def _parse_mountinfo(data: bytes) -> set:
    """The mount points in a ``/proc/<pid>/mountinfo`` table (field 5): split on the kernel's own ASCII separators
    (newline, space), octal escapes (``\\040``) undone, decoded as the filesystem encoding does -- a no-break space
    or a byte that is not UTF-8 is still part of a path (Codex 5a round 8 P2-2)."""
    out = set()
    for line in data.split(b"\n"):
        fields = line.split(b" ")
        if len(fields) > 4:
            out.add(os.fsdecode(re.sub(rb"\\([0-7]{3})", lambda m: bytes([int(m.group(1), 8)]), fields[4])))
    return out


def _mount_points() -> set | None:
    """The mount table's mount points, or None where it cannot be read."""
    try:
        return _parse_mountinfo(Path("/proc/self/mountinfo").read_bytes())
    except OSError:
        return None


def _is_mount(path: Path, points: set | None) -> bool:
    """A mount root: in the kernel's mount table (which names a bind mount of a folder from the same filesystem,
    where ``os.path.ismount`` sees the same device and says no -- Codex 5a round 7 P2); ``os.path.ismount`` only
    where the table cannot be read (``points`` None)."""
    return os.path.ismount(path) if points is None else str(path) in points


def _make_synced(folder: Path) -> Path:
    """Make ``folder`` (and any missing folder above it) and sync every folder's entry into its parent -- whoever
    made them: another calibration may have made one and stopped before syncing its parent (a folder's entry is on
    disk only once its parent is synced). The records folder, every folder this call made and every folder this
    user owns (which this user's tools may have made) has its entry synced into its parent, whoever owns the parent
    (a group-writable shared folder, Codex 5a round 5 P2). The walk ends at a mount root (the container's
    bind-mounted checkout, a session mount under a 0711 folder: its entry lives on the filesystem above, round 6 P2)
    and at the first folder another user owns and this call did not make (``/home``): whoever prepared those synced
    their entries; this tool does not answer for them. Every sync the walk needs must succeed or the calibration is
    refused before anything is written (round 4 P2-2). Returns the real path, which the writes then use (round 9
    P2: ``pending/../calibration`` with ``pending`` missing is made at its real path, so it must be written there)."""
    folder = Path(os.path.realpath(folder))  # the table records real paths: walk the real one (round 8 P2-1)
    made, d = set(), folder
    while not d.exists():
        made.add(d)
        d = d.parent
    folder.mkdir(parents=True, exist_ok=True)
    points = _mount_points()
    for d in (folder, *folder.parents):
        if d.parent == d or _is_mount(d, points) or (d != folder and d not in made and not _owned(d)):
            break
        try:
            _fsync_path(d.parent)
        except OSError as e:
            raise CalibrationRefused("records_not_durable", f"{d.parent}: {e}") from e
    return folder


def _r6(values) -> list:
    return [round(float(v), 6) for v in values]


def _provenance(command: str, sha12: str) -> dict:
    return {"source": f"real_calibrate:{command}:{sha12}", "measured": True, "until": None}


def _write_record(paths: Paths, command: str, body: dict, raw: dict | None) -> tuple[Path, str]:
    """The raw arrays (npz) and the record (JSON) under a new stamp; never over an existing file."""
    records = _make_synced(paths.records)  # the real path: made, written and synced at one place
    stamp = time.strftime("%Y%m%dT%H%M%S") + f"_{time.time_ns() % 10**9:09d}"
    base = records / f"calib_{command}_{stamp}"
    doc = {"schema": SCHEMA, "command": command, "taken_wall": time.time(), **body}
    if raw:
        raw_path = base.with_name(base.name + "_raw.npz")
        with open(raw_path, "xb") as f:
            np.savez_compressed(f, **{k: np.asarray(v) for k, v in raw.items()})
            f.flush()
            os.fsync(f.fileno())
        doc["raw"] = {"file": raw_path.name, "sha256": _sha(raw_path)}
    data = (json.dumps(doc, indent=1, sort_keys=True, default=_jsonable) + "\n").encode()
    path = base.with_suffix(".json")
    with open(path, "xb") as f:
        f.write(data)
        f.flush()
        os.fsync(f.fileno())
    _fsync_path(records)  # the evidence on disk before the configuration names it
    return path, hashlib.sha256(data).hexdigest()[:12]


def _jsonable(x):
    if dataclasses.is_dataclass(x):
        return dataclasses.asdict(x)
    if isinstance(x, (np.floating, np.integer)):
        return x.item()
    if isinstance(x, (Path, np.ndarray)):
        return str(x) if isinstance(x, Path) else x.tolist()
    raise TypeError(type(x).__name__)


def _s10(paths: Paths) -> dict:
    return _read(paths.s10) if Path(paths.s10).exists() else {}


def _outcome(paths: Paths, kind: str, sha12: str, rec: Path, patch, extra=None) -> Outcome:
    """What the write voids, from the bytes it replaced and wrote (read under the file lock). The write has landed:
    a failure here is reported apart (``report_error``, exit 5), never as a refusal."""
    try:
        kw = extra(patch) if extra is not None else {}
        lines = invalidated_by(kind, old_sha=patch.before_sha256, new_sha=patch.after_sha256, s10=_s10(paths), **kw)
    except Exception as e:  # noqa: BLE001 -- anything: the configuration is already replaced
        return Outcome(sha12, rec, patch.status, [], f"{type(e).__name__}: {e}")
    return Outcome(sha12, rec, patch.status, lines)


def chassis_frame(paths: Paths) -> dict:
    """The chassis model ``vehicle.yaml`` names: base_link's offset ahead of the rear axle and its height above the
    floor (the real path's own readings, ``real_run.chassis_reference`` / ``real_depth.base_z_from_urdf``)."""
    from forklift_core.live.real_depth import base_z_from_urdf
    from forklift_core.live.real_run import chassis_reference
    from forklift_core.plant.real_vehicle import chassis_model_path

    urdf = chassis_model_path(paths.vehicle).parent / "forklift.urdf"
    return {"urdf": str(urdf), "urdf_sha256": _sha(urdf), "rear_axle_offset_m": float(chassis_reference(urdf)[1]),
            "base_z_m": float(base_z_from_urdf(urdf))}


# --- validators: the operating loaders on the candidate bytes -------------------------------------------------------
def _check_depth(path: Path):
    def check(data: bytes):
        _on_temp(path, data, load_depth_config)
        mount = yaml.safe_load(data)["mount"]
        if mount["base_from_optical"] is not None:
            cal.to_rotation_translation(mount["base_from_optical"])
    return check


def _check_watch(path: Path):
    def check(data: bytes):
        _on_temp(path, data, load_watch_config)
        imu_config_from(yaml.safe_load(data))
    return check


def _check_imu(data: bytes):
    raw = yaml.safe_load(data)
    imu_source_config_from(raw)
    imu_timing_approval(raw)


def _would_write(path: Path, data: bytes, edits: dict, validate) -> None:
    """The patch on a copy of the bytes read, raising as ``patch_config`` would: with two files to write, both are
    known to go before the first is replaced."""
    with tempfile.TemporaryDirectory() as d:
        copy = Path(d) / path.name
        copy.write_bytes(data)
        patch_config(copy, edits, validate=validate)


def _check_lidar(data: bytes):
    lidar_config_from(yaml.safe_load(data))


def _check_vehicle(path: Path):
    return lambda data: _on_temp(path, data, load_real_vehicle)


# --- camera-mount / imu-level / invalidate-mount --------------------------------------------------------------------
def run_camera_mount(paths: Paths, *, frames, intr: dict, depth_scale: float, serial: str, xy, yaw_deg: float,
                     nominal_pitch_deg: float, rides_lift: bool, lift_at_bottom: bool) -> Outcome:
    if rides_lift and not lift_at_bottom:
        raise CalibrationRefused("lift_not_at_bottom", "a camera riding the lift is measured at its lower stop")
    frame = chassis_frame(paths)
    res = cal.camera_mount(frames, intr, depth_scale=depth_scale, xy=xy, yaw_deg=yaw_deg,
                           nominal_pitch_deg=nominal_pitch_deg, rear_axle_offset_m=frame["rear_axle_offset_m"],
                           base_z_m=frame["base_z_m"])
    old = _sha(paths.depth)
    # a depth.yaml from before the key (plan 2026-12-07-camera-mount-lower-stop): the mount is written without it and
    # recognition warns lift_reference: unrecorded (Codex lower-stop round 1 P2-2: never refuse for it)
    has_ref = _has_lift_ref_key(paths.depth)
    rec, sha12 = _write_record(paths, "camera-mount", {
        "serial": serial, "inputs": {"xy": list(xy), "yaw_deg": yaw_deg, "nominal_pitch_deg": nominal_pitch_deg,
                                     "rides_lift": rides_lift, "lift_at_bottom": lift_at_bottom,
                                     "intrinsics": intr, "depth_scale": depth_scale},
        "frame": frame, "result": res, "config": {"path": str(paths.depth), "sha256_before": old}},
        {"depth_z16": np.stack([np.asarray(f) for f in frames])})
    edits = {("mount", "base_from_optical"): _r6(res.base_from_optical), ("mount", "rides_lift"): bool(rides_lift),
             ("mount", "measured"): True, ("mount", "record"): {"serial": serial, "sha12": sha12}}
    if has_ref:
        edits[("mount", "lift_at_measure")] = "lower_stop" if rides_lift else None
    elif rides_lift:
        print("warning: depth.yaml has no mount.lift_at_measure (older file): the lift reference is not recorded and "
              "recognition will warn lift_reference: unrecorded")
    patch = patch_config(paths.depth, edits, validate=_check_depth(paths.depth), expect_sha256=old)
    return _outcome(paths, "depth", sha12, rec, patch)


def _has_lift_ref_key(path: Path) -> bool:
    return "lift_at_measure" in ((_read(path).get("mount")) or {})


def _mount_record(paths: Paths) -> dict:
    raw = _read(paths.depth)
    record = mount_record(raw)
    if (raw.get("mount") or {}).get("measured") is not True or record is None:
        raise CalibrationRefused("mount_not_measured", "run camera-mount first (depth.yaml mount.record)")
    return {"serial": record[0], "sha12": record[1]}


def run_imu_level(paths: Paths, *, samples, serial: str, deck_level_deg: float, window: dict | None = None) -> Outcome:
    """``window``: how the stand was taken (device-time span, opened accel rate, count), kept in the record."""
    record = _mount_record(paths)
    if record["serial"] != serial:
        raise CalibrationRefused("mount_other_device", f"opened {serial}, mount measured on {record['serial']}")
    watch_data = paths.watch.read_bytes()  # one read: the tolerance judged with and the bytes the patch expects
    tol = float(yaml.safe_load(watch_data.decode("utf-8"))["imu"]["level_tol_deg"])
    res = cal.level_reference(samples, deck_level_deg=deck_level_deg, level_tol_deg=tol)
    old = hashlib.sha256(watch_data).hexdigest()
    rec, sha12 = _write_record(paths, "imu-level", {
        "serial": serial, "mount_record": record["sha12"], "window": window,
        "inputs": {"deck_level_deg": deck_level_deg, "level_tol_deg": tol},
        "result": res, "config": {"path": str(paths.watch), "sha256_before": old}},
        {"accel_mps2": np.asarray(samples, float)})
    patch = patch_config(paths.watch, {
        ("imu", "level_ref"): _r6(res.ref), ("imu", "level_ref_for"): {"serial": serial, "mount_record": record["sha12"]},
        ("imu", "provenance"): _provenance("imu-level", sha12)}, validate=_check_watch(paths.watch),
        expect_sha256=old)
    return _outcome(paths, "watch", sha12, rec, patch)


def _stand_mount(paths: Paths, serial: str) -> tuple:
    """``(level_ref_for's mount_record, base_from_optical rotation, its name)``: the measured camera mount of this
    device, or the nominal one of depth.yaml (the tilt only needs it to say the direction in the truck's frame)."""
    raw = _read(paths.depth)
    mount, record = raw.get("mount") or {}, mount_record(raw)
    if mount.get("measured") is True and record is not None:
        if record[0] != serial:
            raise CalibrationRefused("mount_other_device", f"opened {serial}, mount measured on {record[0]}")
        return record[1], np.asarray(mount["base_from_optical"], float).reshape(4, 4)[:3, :3], "measured"
    if record is not None:  # C7 compares no pair with an old one left behind (_owner_imu)
        raise CalibrationRefused("mount_record_left", "depth.yaml mount.record without a measured mount: run "
                                                      "invalidate-mount first")
    return LEVEL_WITHOUT_MOUNT, imu_stand.nominal_rotation(float(mount["nominal"]["tilt_down_rad"])), "nominal"


def _stand_limits(paths: Paths) -> dict:
    """The speed cap of the operating run and the shorter of the chassis model's track and wheelbase."""
    from forklift_core.plant.real_vehicle import chassis_model_path

    d = _read(chassis_model_path(paths.vehicle))["dimensions"]
    return {"speed_mps": float(_read(paths.s10a)["max_speed_mps"]),
            "base_m": min(float(d["wheel_track_m"]), float(d["front_axle_x_m"]) - float(d["rear_axle_x_m"]))}


def run_imu_stand(paths: Paths, *, accel, gyro, head, open_ns, accel_hz: float, serial: str, profile_sha256: str,
                  facts: dict | None = None, streams: dict | None = None, span_s: float = imu_stand.SPAN_S) -> Outcome:
    """The stand's level reference into ``safety_watch.yaml`` and its delay bound into ``imu.yaml`` (first: the watch
    without its bound qualifies nothing). ``accel`` / ``gyro`` / ``head``: ``station/imu_stand`` rows; the bound is
    for the capture ``profile_sha256`` names only."""
    record_for, rotation, mount = _stand_mount(paths, serial)
    watch_data, imu_data = paths.watch.read_bytes(), paths.imu.read_bytes()  # one read: judged with and replaced
    limits = _stand_limits(paths)
    res = imu_stand.stand(accel, gyro, head=head, open_ns=open_ns, accel_hz=accel_hz,
                          source_cfg=imu_source_config_from(yaml.safe_load(imu_data.decode("utf-8"))),
                          watch_cfg=imu_config_from(yaml.safe_load(watch_data.decode("utf-8"))),
                          base_from_optical=rotation, mount=mount, span_s=span_s, **limits)
    sha = {"watch": hashlib.sha256(watch_data).hexdigest(), "imu": hashlib.sha256(imu_data).hexdigest()}

    def imu_edits(sha12: str) -> dict:
        return {("timing", "delay_bound_s"): float(res.delay_bound_s), ("timing", "measured"): False,
                ("timing", "basis"): "stand", ("timing", "decision_id"): f"real_calibrate:imu-stand:{sha12}",
                ("timing", "basis_doc"): imu_stand.BASIS_DOC,
                ("timing", "applies_to"): {"profile_sha256": profile_sha256}}

    def watch_edits(sha12: str) -> dict:
        return {("imu", "level_ref"): _r6(res.level.ref),
                ("imu", "level_ref_for"): {"serial": serial, "mount_record": record_for},
                ("imu", "provenance"): _provenance("imu-stand", sha12)}

    _would_write(paths.imu, imu_data, imu_edits("0" * 12), _check_imu)
    _would_write(paths.watch, watch_data, watch_edits("0" * 12), _check_watch(paths.watch))

    def raw(rows, name):
        return {f"{name}_host_ns": np.array([r[0] for r in rows], np.int64),
                f"{name}_device_s": np.array([np.nan if imu_stand.device_s(r) is None else imu_stand.device_s(r)
                                              for r in rows], float),
                f"{name}_xyz": np.array([r[4] for r in rows], float).reshape(-1, 3)}

    rec, sha12 = _write_record(paths, "imu-stand", {
        "serial": serial, "mount_record": record_for, "profile_sha256": profile_sha256, "capture": facts,
        "streams": streams, "inputs": {"accel_hz": accel_hz, "motion_open_host_ns": open_ns, **limits},
        "floor": "assumed level: the person stands the truck on it, no spirit level", "result": res,
        "config": {"watch": {"path": str(paths.watch), "sha256_before": sha["watch"]},
                   "imu": {"path": str(paths.imu), "sha256_before": sha["imu"]}}},
        {**raw(accel, "accel"), **raw(gyro, "gyro"), **raw(head, "head")})
    bound = patch_config(paths.imu, imu_edits(sha12), validate=_check_imu, expect_sha256=sha["imu"])
    try:
        patch = patch_config(paths.watch, watch_edits(sha12), validate=_check_watch(paths.watch),
                             expect_sha256=sha["watch"])
    except (ConfigPatchRefused, OSError) as e:  # written to between the two, or its folder or lock not writable
        raise CalibrationRefused("half_written", f"{paths.imu} was written, {paths.watch} was not ({e}): "
                                                 "run imu-stand again") from e
    _print_stand(res)
    out = _outcome(paths, "watch", sha12, rec, patch)._replace(warnings=res.warnings)
    return out if bound.status == "written" else out._replace(status=bound.status)


def _print_stand(r) -> None:
    g, ms = r.gravity_truck, 1e3
    print(f"서 있는 {r.span_s:.1f} 초로 기울기 기준을 잡았습니다 (표본 {r.level.n})")
    print(f"  카메라: 아래로 {r.pitch_down_deg:.2f}도, 옆으로 {r.roll_deg:+.2f}도 · 표본 하나의 흔들림 "
          f"{r.level.spread_deg:.2f}도(99 %), 1 초 평균의 움직임 {r.drift_deg:.2f}도")
    print(f"  차 기준 중력 방향: [{g[0]:+.4f}, {g[1]:+.4f}, {g[2]:+.4f}] (연직에서 {r.off_vertical_deg:.2f}도, "
          f"{'잰' if r.mount == 'measured' else '설계'} 장착으로 바꿈)")
    upper = "모름" if r.delay_upper_s is None else f"길어도 {r.delay_upper_s * ms:.0f} ms"
    print(f"  지연: {upper}, 들쭉날쭉한 폭 {r.delay_spread_s * ms:.1f} ms · 쓰는 상한 {r.delay_bound_s * ms:.0f} ms · "
          f"{r.speed_mps} m/s 에서 {r.delay_harmless_s * ms:.0f} ms 까지는 괜찮음(바퀴 하나가 턱을 오를 때 {imu_stand.LEAN_EXTRA_DEG:.0f}도 더 기우는 시간)")
    if r.watch is not None:
        print(f"  주의: 이 10 초에서도 기울기 감시가 끊겼습니다({r.watch}). 기준은 썼지만 운영 중에 같은 일이 나면 무장이 "
              "거부되거나 차가 섭니다. 다른 프로그램을 끄고 한 번 더 하고, 그래도 나오면 imu 우회를 켜고 쓰세요")


def _stood_level(watch_raw: dict) -> str | None:
    """The serial an ``imu-stand`` level reference without a mount record was taken on, else None."""
    level = imu_level_ref_for(watch_raw)
    return level[0] if level is not None and level[1] == LEVEL_WITHOUT_MOUNT else None


def run_invalidate_mount(paths: Paths, *, serial: str | None = None) -> Outcome:
    """Before a planned remount (the caller holds the lock of ``serial``): the mount record cleared, so the level
    reference matches nothing until camera-mount and imu-level have both run again. Only ``written`` lets the remount
    start. A mount record naming another camera than ``serial`` is refused (its lock is not the one held); read here,
    under that lock, and the patch refused if depth.yaml changed after this read (another camera's camera-mount
    under its own lock)."""
    data = paths.depth.read_bytes()  # one read: decided on, hashed, and checked again under the file lock
    raw = yaml.safe_load(data.decode("utf-8"))
    current = mount_record(raw)
    if current is not None and serial is not None and current[0] != serial:
        raise CalibrationRefused("mount_other_device", f"locked {serial}, mount measured on {current[0]}")
    watch_data = paths.watch.read_bytes()
    stood = _stood_level(yaml.safe_load(watch_data.decode("utf-8")))
    if stood is not None and serial is not None and stood != serial:
        raise CalibrationRefused("mount_other_device", f"locked {serial}, imu-stand taken on {stood}")
    old = hashlib.sha256(data).hexdigest()
    rec, sha12 = _write_record(paths, "invalidate-mount", {
        "serial": serial, "previous": raw.get("mount"), "config": {"path": str(paths.depth), "sha256_before": old}},
        None)
    cleared = None
    if stood is not None:  # imu-stand's: no mount record goes stale with it, so it is cleared here
        cleared = patch_config(paths.watch, {("imu", "level_ref_for"): {"serial": None, "mount_record": None}},
                               validate=_check_watch(paths.watch),
                               expect_sha256=hashlib.sha256(watch_data).hexdigest())
    edits = {("mount", "measured"): False, ("mount", "record"): {"serial": None, "sha12": None}}
    if "lift_at_measure" in (raw.get("mount") or {}):
        edits[("mount", "lift_at_measure")] = None
    patch = patch_config(paths.depth, edits,
                         validate=_check_depth(paths.depth), expect_sha256=old)
    out = _outcome(paths, "depth", sha12, rec, patch)
    if cleared is None:
        return out
    watch = _outcome(paths, "watch", sha12, rec, cleared)  # what binds the watch file's hash goes with it
    return out._replace(status=out.status if out.status != "written" else watch.status,
                        invalidated=out.invalidated + watch.invalidated,
                        report_error=out.report_error or watch.report_error)


# --- lidar-mount ----------------------------------------------------------------------------------------------------
def run_lidar_mount(paths: Paths, *, scans, xyz, tape_yaw_deg: float, wall_side: str, wall_dist_m,
                    corner_span_m: float, wall_sector_deg) -> Outcome:
    if len(xyz) != 3 or not all(math.isfinite(float(v)) for v in xyz):
        raise CalibrationRefused("xyz", repr(xyz))
    res = cal.lidar_mount_yaw(scans, wall_side=wall_side, wall_dist_m=wall_dist_m, corner_span_m=corner_span_m,
                              wall_sector_deg=wall_sector_deg, tape_yaw_deg=tape_yaw_deg)
    old = _sha(paths.lidar)
    rec, sha12 = _write_record(paths, "lidar-mount", {
        "inputs": {"xyz": list(xyz), "tape_yaw_deg": tape_yaw_deg, "wall_side": wall_side,
                   "wall_dist_m": list(wall_dist_m), "corner_span_m": corner_span_m,
                   "wall_sector_deg": list(wall_sector_deg)},
        "result": res, "not_checked_by_the_scan": ["xyz", "tilt"],
        "config": {"path": str(paths.lidar), "sha256_before": old}},
        {f"scan{i}": np.asarray(s, float) for i, s in enumerate(scans)})
    patch = patch_config(paths.lidar, {("mount", "xyz"): _r6(xyz), ("mount", "yaw_deg"): round(res.yaw_deg, 6),
                                       ("mount", "measured"): True}, validate=_check_lidar,
                         expect_sha256=old)
    return _outcome(paths, "lidar", sha12, rec, patch, extra=lidar_policy_extra(paths))


def lidar_policy_extra(paths: Paths):
    """The no-return policy hashes of a lidar write's replaced and written bytes (C14 binds the policy the mount
    shapes -- Codex implementation r1 P2-5)."""
    from forklift_core.live.real_preconditions import no_return_policy_sha256_of

    def extra(patch) -> dict:
        return {"old_policy_sha": no_return_policy_sha256_of(patch.before, paths.vehicle, paths.layer),
                "new_policy_sha": no_return_policy_sha256_of(patch.after, paths.vehicle, paths.layer)}
    return extra


# --- wheel-radius ---------------------------------------------------------------------------------------------------
def _read_record(path: Path, data: bytes | None = None) -> tuple[dict, list, dict]:
    """A teleop record (``tools/teleop_bridge.py``): the header, the STATE rows and the markers by index, parsed from
    ``data`` (the bytes the caller read and hashed) or one read of ``path``. Only a record whose header says
    ``synthetic: null`` explicitly is the real truck's (the model MCU writes ``{bench}``), and only one closed by its
    footer with nothing dropped or failed to write."""
    header, states, markers, last = None, [], {}, None
    if data is None:
        data = Path(path).read_bytes()
    for line in data.decode("utf-8").splitlines():
        if not line.strip():
            continue
        row = json.loads(line)
        last = row
        t = row.get("t")
        if t == "header" and header is None:
            header = row
        elif t == "state":
            states.append(row)
        elif t == "marker":
            if row["index"] in markers:
                raise CalibrationRefused("marker_repeated", f"{path}: {row['index']}")
            markers[row["index"]] = int(row["host_ns"])
    if header is None or "synthetic" not in header or header["synthetic"] is not None:
        raise CalibrationRefused("record_not_real", f"{path}: header synthetic {None if header is None else header.get('synthetic', '<missing>')!r}")
    if last is None or last.get("t") != "footer":
        raise CalibrationRefused("record_unclosed", f"{path}: no footer as the last row")
    if last.get("dropped") != 0 or last.get("write_errors") != 0:
        raise CalibrationRefused("record_lossy", f"{path}: dropped {last.get('dropped')!r}, write errors "
                                 f"{last.get('write_errors')!r}")
    return header, states, markers


def _measured_counts(raw: dict) -> None:
    counts = (raw or {}).get("wheel_counts") or {}
    for side in ("left", "right"):
        prov = (counts.get(side) or {}).get("provenance") or {}
        if prov.get("measured") is not True:
            raise CalibrationRefused("cpr_not_measured", f"wheel_counts.{side} is not an S2 measurement")


def run_wheel_radius(paths: Paths, *, trials, vehicle_at_record: Path) -> Outcome:
    # one read of each input: the hash, the parse and the loader all see those bytes (Codex 5a round 2 P2-5)
    at_data = Path(vehicle_at_record).read_bytes()
    at_sha = hashlib.sha256(at_data).hexdigest()
    at_raw = yaml.safe_load(at_data.decode("utf-8"))
    _measured_counts(at_raw)
    chassis_path = chassis_path_from(vehicle_at_record, at_raw)  # relative to the file it really is, as the loader
    chassis_data = chassis_path.read_bytes()
    chassis_sha = hashlib.sha256(chassis_data).hexdigest()
    chassis = yaml.safe_load(chassis_data.decode("utf-8"))
    veh_at = real_vehicle_from_mapping(at_raw, chassis)
    model_radius = float(chassis["dimensions"]["wheel_radius_m"])
    if not veh_at.teleop_speed_limit_mps > 0:
        raise CalibrationRefused("no_speed_limit", "vehicle teleop_speed_limit_mps")
    cache, wheel_trials, sources = {}, [], {}
    for t in trials:
        if t.record not in cache:
            data = Path(t.record).read_bytes()
            cache[t.record] = _read_record(Path(t.record), data)
            sources[t.record] = hashlib.sha256(data).hexdigest()
        header, states, markers = cache[t.record]
        recorded_vehicle = ((header.get("config") or {}).get("vehicle")) or {}
        recorded = recorded_vehicle.get("sha256")
        if recorded != at_sha:
            raise CalibrationRefused("vehicle_not_the_recorded_one", f"{t.record}: header {recorded}, file {at_sha}")
        # the chassis model too: its radius is the 10 % band's centre, and vehicle.yaml names it only by path
        # (Codex 5a round 4 P2-1); a header without it (before teleop_bridge wrote it) is not this vehicle's either
        recorded_model = (recorded_vehicle.get("chassis_model") or {}).get("sha256")
        if recorded_model != chassis_sha:
            raise CalibrationRefused("chassis_model_not_the_recorded_one",
                                     f"{t.record}: header {recorded_model}, {chassis_path} {chassis_sha}")
        if t.start_marker not in markers or t.end_marker not in markers:
            raise CalibrationRefused("marker_missing", f"{t.record}: {t.start_marker} / {t.end_marker}")
        # one segment of one record is used once: the record is named by its content, not its path
        wheel_trials.append(cal.WheelTrial(record=sources[t.record], states=states, start_ns=markers[t.start_marker],
                                           end_ns=markers[t.end_marker], distance_m=float(t.distance_m)))
    res = cal.wheel_radius(wheel_trials, counts_per_rev=veh_at.counts_per_wheel_rev,
                           speed_max_mps=veh_at.teleop_speed_limit_mps, nominal_radius_m=max(veh_at.wheel_radius_m),
                           model_radius_m=model_radius)
    old = _sha(paths.vehicle)
    rec, sha12 = _write_record(paths, "wheel-radius", {
        "inputs": {"trials": [t._asdict() for t in trials], "records_sha256": sources,
                   "vehicle_at_record": {"path": str(vehicle_at_record), "sha256": at_sha,
                                         "counts_per_wheel_rev": list(veh_at.counts_per_wheel_rev),
                                         "chassis_model": {"path": str(chassis_path),
                                                           "sha256": chassis_sha,
                                                           "wheel_radius_m": model_radius}}},
        "result": res, "config": {"path": str(paths.vehicle), "sha256_before": old}}, None)
    patch = patch_config(paths.vehicle, {("wheel_radius", "left"): round(res.left, 6),
                                         ("wheel_radius", "right"): round(res.right, 6),
                                         ("wheel_radius", "provenance"): _provenance("wheel-radius", sha12)},
                         validate=_check_vehicle(paths.vehicle), expect_sha256=old)

    def ids(pt):
        def cid(data):
            return _on_temp(paths.vehicle, data, load_real_vehicle).calibration_id
        return {"old_calibration_id": cid(pt.before), "new_calibration_id": cid(pt.after)}

    out = _outcome(paths, "vehicle", sha12, rec, patch, ids)
    faults = (("faults_recorded", ", ".join(res.faults_seen)),) if res.faults_seen else ()
    return out._replace(warnings=tuple(res.warnings) + faults)


# --- check ----------------------------------------------------------------------------------------------------------
def _angles_of(up) -> tuple[float, float]:
    n = np.asarray(up, float)
    return math.degrees(math.atan2(-n[2], -n[1])), math.degrees(math.atan2(n[0], -n[1]))


def run_check(paths: Paths, *, samples, frames, intr: dict, depth_scale: float, serial: str) -> CheckOutcome:
    """A short stand against the recorded calibration: 0 matches, 1 differs, 3 unknown (missing calibration, another
    device or mount record, a floor the check cannot read). Writes nothing."""
    depth_raw, watch_raw = _read(paths.depth), _read(paths.watch)
    mount = depth_raw.get("mount") or {}
    try:
        record, level_for = mount_record(depth_raw), imu_level_ref_for(watch_raw)
        imu_cfg = imu_config_from(watch_raw)  # the stored settings as the watch reads them (a zero level_ref refuses)
    except ValueError as e:
        return CheckOutcome(3, [str(e)])
    if mount.get("measured") is not True or mount.get("base_from_optical") is None or record is None:
        return CheckOutcome(3, ["camera mount not measured"])
    if level_for is None:
        return CheckOutcome(3, ["IMU level reference not taken on this mount: run imu-level"])
    if record[0] != serial or level_for[0] != serial:
        return CheckOutcome(3, [f"opened {serial}; mount on {record[0]}, level on {level_for[0]}"])
    if level_for[1] != record[1]:
        return CheckOutcome(3, ["the IMU level reference was taken on another mount record: run imu-level"])
    lines, code = [], 0
    a = np.asarray(samples, float)
    if a.ndim != 2 or a.shape[1:] != (3,) or not len(a) or not np.isfinite(a).all():
        return CheckOutcome(3, ["accelerometer stand unusable: shape or non-finite sample"])
    norms = np.linalg.norm(a, axis=1)
    if np.abs(norms - cal.G).max() > cal.LEVEL_NORM_TOL:  # every sample, not the mean: one zero hides in 300
        return CheckOutcome(3, ["accelerometer stand unusable: a sample's magnitude is not gravity"])
    mean = (a / norms[:, None]).mean(axis=0)
    if not np.linalg.norm(mean) > 0.9:
        return CheckOutcome(3, ["accelerometer stand unusable: the directions disagree"])
    mean /= np.linalg.norm(mean)
    ref = np.asarray(imu_cfg.level_ref, float)
    off = math.degrees(math.acos(max(-1.0, min(1.0, float(mean @ (ref / np.linalg.norm(ref)))))))
    lines.append(f"imu: {off:.2f} deg from level_ref (limit {CHECK_IMU_DEG})")
    code = max(code, int(off > CHECK_IMU_DEG))
    m = np.asarray(mount["base_from_optical"], float).reshape(4, 4)
    pitch0, roll0 = _angles_of(m[2, :3])
    try:
        base_z = chassis_frame(paths)["base_z_m"]
        res = cal.camera_mount(frames, intr, depth_scale=depth_scale, xy=(0.0, 0.0), yaw_deg=0.0,
                               nominal_pitch_deg=pitch0, rear_axle_offset_m=0.0, base_z_m=base_z)
    except CalibrationRefused as e:
        return CheckOutcome(3, lines + [f"camera: floor unreadable ({e.code})"])
    dh, dp, dr = res.height_m - (m[2, 3] + base_z), res.pitch_deg - pitch0, res.roll_deg - roll0
    lines.append(f"camera: height {dh * 100:+.1f} cm, pitch {dp:+.2f} deg, roll {dr:+.2f} deg")
    code = max(code, int(abs(dh) > CHECK_HEIGHT_M or abs(dp) > CHECK_ANGLE_DEG or abs(dr) > CHECK_ANGLE_DEG))
    return CheckOutcome(code, lines)


# --- the command line: the device under one lock over the take and the write ---------------------------------------
def _first_serial(rs) -> str:
    devices = rs.context().query_devices()
    if len(devices) == 0:
        raise CalibrationRefused("camera_open_failed", "no RealSense device found")
    return str(devices[0].get_info(rs.camera_info.serial_number))


def _take(paths: Paths, rs, *, takes, then, owner_kw: dict | None = None):
    """Lock the device by serial, open the owner, ``takes(owner)`` (the stationary samples), close, then
    ``then(take)`` -- the configuration write -- still under the lock. The lock is released exactly when nothing can
    be streaming: before the owner exists, or after a close that returned; a close that raised keeps it (the process
    end releases it), whatever happened before."""
    from d435i_owner import D435iOwner

    from forklift_core.sensors.device_lock import DeviceLock

    depth_cfg = load_depth_config(paths.depth)
    gap = float(_read(paths.watch)["imu"]["gap_max_s"])
    lock = DeviceLock(_first_serial(rs)).acquire()
    quiet = True  # nothing streams
    try:
        owner = D435iOwner(depth_cfg=depth_cfg, rs=rs, lock=lock, accel_gap_s=gap,
                           depth_gap_s=depth_cfg.receive_gap_s, **(owner_kw or {}))
        quiet = False
        try:
            owner.start()
            take = {"serial": owner.serial, **takes(owner)}
        finally:
            owner.close()  # raises on a failed stop / close: quiet stays False and the lock is kept
            quiet = True
        return then(take)
    finally:
        if quiet:
            lock.release()


def _depth_take(n: int, fps: float):
    def takes(owner) -> dict:
        frames = owner.stationary_samples("depth", n, timeout_s=n / fps + 3.0)
        return {"depth": frames, "intr": owner.depth_intrinsics, "depth_scale": owner.depth_scale}
    return takes


def _level_take(owner) -> dict:
    """``IMU_LEVEL_S`` of device time unbroken, at least ``IMU_LEVEL_SHARE`` of what the opened accel rate gives."""
    accel, span = owner.stationary_window("accel", span_s=IMU_LEVEL_S, min_share=IMU_LEVEL_SHARE,
                                          timeout_s=IMU_LEVEL_S / IMU_LEVEL_SHARE + 2.0)
    return {"accel": accel, "window": {"span_s": float(span), "accel_hz": owner.accel_hz, "samples": len(accel),
                                       "need_s": IMU_LEVEL_S, "share": IMU_LEVEL_SHARE}}


def _stand_owner(paths: Paths) -> dict:
    """The owner's arguments as the operating run gives them (``real_autonomy``'s ``hold_d435i``): the delay bound
    is for that capture's fingerprint."""
    from forklift_core.sensors.camera_owner_cfg import camera_owner_from

    imu, camera = imu_source_config_from(_read(paths.imu)), camera_owner_from(_read(paths.camera_owner))
    return {"gyro_hz": imu.gyro_hz, "accel_hz": imu.accel_hz, "camera": camera, "colour": bool(camera.color_enabled)}


def _stand_samples(owner, *, source_cfg, watch_cfg) -> dict:
    """The newest ``imu_stand.SPAN_S`` that is a stand and over which the watch holds, looked for up to
    ``STAND_WAIT_S``: samples through the operating run's own IMU face, each stamped on arrival. A stand on which the
    watch stopped (a sample came later than the bound) is looked past, from its end on; the last such stand is taken,
    with its warning, when no time is left for another."""
    from d435i_owner import FIRST_SAMPLE_S

    owner.wait_first(FIRST_SAMPLE_S)
    if not owner.approvable:
        raise CalibrationRefused("capture_unknown", f"the opened camera does not name itself: {owner.facts}")
    rows: dict = {"a": [], "g": []}
    lost: list = []
    hz = float(owner.accel_hz)

    def on_sample(stream, dev_us, ts_ms, dom, xyz):
        rows[stream].append((time.monotonic_ns(), dev_us, ts_ms, dom, tuple(float(v) for v in xyz)))

    face = owner.imu_face()
    face.start(on_sample, on_lost=lost.append)
    try:
        print(f"차를 평평한 바닥에 가만히 세워 두세요 (약 {imu_stand.SPAN_S:.0f} 초)", flush=True)
        end, why, begin, taken = time.monotonic() + STAND_WAIT_S, "no samples", 0, None
        while True:
            time.sleep(STAND_POLL_S)
            if lost:
                raise CalibrationRefused("device_lost", str(lost[0]))
            accel = imu_stand.window(rows["a"][begin:], imu_stand.SPAN_S)
            if accel:
                gyro = [r for r in rows["g"][:] if accel[0][0] <= r[0] <= accel[-1][0]]
                try:
                    level, _drift = imu_stand.still_level(accel, gyro, accel_hz=hz, span_s=imu_stand.SPAN_S,
                                                          level_tol_deg=watch_cfg.level_tol_deg)
                except CalibrationRefused as e:
                    why = str(e)
                else:
                    taken = accel, gyro
                    stop = imu_stand.why_stopped(accel, level, source_cfg=source_cfg, watch_cfg=watch_cfg)
                    if stop is None or end - time.monotonic() < imu_stand.SPAN_S:
                        break  # it held, or no time for another stand
                    begin = len(rows["a"])
                    print(f"표본이 고르게 오지 않아 한 번 더 봅니다 ({stop})", flush=True)
            if time.monotonic() >= end:
                if taken is None:
                    raise CalibrationRefused("no_stand", f"in {STAND_WAIT_S:.0f} s: {why}")
                break
        accel, gyro = taken
    finally:
        face.stop()
    if lost:  # told while the last stand was being judged, or by the stop itself
        raise CalibrationRefused("device_lost", str(lost[0]))
    return {"accel": accel, "gyro": gyro, "head": list(owner.accel_head), "open_ns": owner.motion_open_ns,
            "accel_hz": hz, "span_s": imu_stand.SPAN_S, "profile_sha256": owner.profile_sha256, "facts": owner.facts,
            "streams": owner.stream_counts()}


def _scans_from(path: Path, count: int = 3) -> list:
    """The last ``count`` scans a fresh feed accepts from a record's ``survey_scan`` rows (the teleop bridge's survey
    record), as (angle rad, range m) pairs; invalid beams dropped."""
    import base64

    from forklift_core.live.survey_scans import iter_rows
    from forklift_core.sensors.scan_feed import ScanFeed

    feed, kept = ScanFeed(), []
    for row in iter_rows(path):
        if row.get("t") != "survey_scan":
            continue
        try:
            data = base64.b64decode(row["frame"], validate=True)
        except (KeyError, TypeError, ValueError):
            continue
        scan, _ = feed.judge(data, int(row.get("host_recv_ns") or 0))
        if scan is not None:
            kept.append([(float(a), float(r)) for a, r in zip(scan.angles, scan.ranges, strict=True)
                         if math.isfinite(r)])
    if len(kept) < count:
        raise CalibrationRefused("need_three_scans", f"{path}: {len(kept)} accepted scans")
    return kept[-count:]


def _print_outcome(out: Outcome) -> int:
    print(f"record {out.record} (sha12 {out.sha12}); config {out.status}")
    for code, detail in out.warnings:
        print(f"  warning: {code}: {detail} (written; see the record)")
    for line in out.invalidated:
        print(f"  voids: {line}")
    if out.status != "written":
        print("the file was replaced but its folder sync failed: check it before going on")
        return 4
    if out.report_error is not None:
        print(f"the file was written; what it voids could not be worked out ({out.report_error}): S10 items, C12 "
              "and survey maps bound to the old file must be checked by hand")
        return 5
    return 0


def _parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--records", type=Path, default=None, help="measurement record folder (default records/calibration)")
    ap.add_argument("--layer", type=Path, default=None,
                    help="the obstacle layer the operating run uses (real_autonomy --layer; default "
                         "config/real/obstacle_layer_real.yaml): lidar-mount compares C14's no-return policy with it")
    sub = ap.add_subparsers(dest="cmd", required=True)
    c = sub.add_parser("camera-mount", help="the depth mount from the empty floor in front of the truck")
    c.add_argument("--xy", type=float, nargs=2, required=True, metavar=("X", "Y"), help="tape, rear-axle frame (m)")
    c.add_argument("--yaw-deg", type=float, required=True)
    c.add_argument("--nominal-pitch-deg", type=float, required=True,
                   help="the mount's designed downward pitch; the floor normal must lie within 15 deg of it")
    c.add_argument("--rides-lift", choices=("yes", "no"), required=True)
    c.add_argument("--lift-at-bottom", action="store_true", help="seen at its lower mechanical stop (rides-lift yes)")
    i = sub.add_parser("imu-level", help="the IMU level reference on the start tape (after camera-mount)")
    i.add_argument("--deck-level-deg", type=float, required=True, help="spirit level on the deck (<= 0.5)")
    sub.add_parser("imu-stand", help="about 10 s standing on the level floor: the tilt watch's level reference and "
                                     "delay bound (no camera-mount needed)")
    lm = sub.add_parser("lidar-mount", help="the scan's yaw against a straight wall, with the tape position")
    src = lm.add_mutually_exclusive_group(required=True)
    src.add_argument("--scans", type=Path, help="JSON: three scans of [angle rad, range m] pairs")
    src.add_argument("--scans-from", type=Path, help="a record with survey_scan rows: its last three accepted scans")
    lm.add_argument("--xyz", type=float, nargs=3, required=True)
    lm.add_argument("--yaw-deg", type=float, required=True, help="the tape yaw")
    lm.add_argument("--wall-side", choices=sorted(cal.WALL_SIDES), required=True)
    lm.add_argument("--wall-dist-m", type=float, nargs=2, required=True, metavar=("D1", "D2"))
    lm.add_argument("--corner-span-m", type=float, required=True)
    lm.add_argument("--wall-sector", type=float, nargs=2, required=True, metavar=("A", "B"))
    w = sub.add_parser("wheel-radius", help="rolling radii from three straight teleop runs between tape marks")
    w.add_argument("--vehicle-at-record", type=Path, required=True)
    w.add_argument("--trial", nargs=4, action="append", required=True, metavar=("RECORD", "START", "END", "DIST_M"))
    inv = sub.add_parser("invalidate-mount", help="before a planned remount: clear the depth mount record")
    inv.add_argument("--serial", help="the camera's serial (default: depth.yaml mount.record.serial)")
    sub.add_parser("check", help="a short stand against the recorded calibration (0 / 1 / 3)")
    return ap


def _invalidate(paths: Paths, serial) -> int:
    from forklift_core.sensors.device_lock import DeviceLock

    current = mount_record(_read(paths.depth))
    if current is not None and serial is not None and serial != current[0]:
        raise CalibrationRefused("mount_other_device", f"--serial {serial}, mount measured on {current[0]}")
    serial = serial or (current[0] if current is not None else _stood_level(_read(paths.watch)))
    if not serial:
        raise CalibrationRefused("no_serial", "give --serial: depth.yaml names no measured camera")
    lock = DeviceLock(str(serial)).acquire()  # busy while anything streams from that camera
    try:
        code = _print_outcome(run_invalidate_mount(paths, serial=str(serial)))  # the record read again under the lock
    finally:
        lock.release()
    if code == 0:
        print("the mount record is cleared: remount, then camera-mount and imu-level (or imu-stand alone)")
    return code


def _check_report(paths: Paths, t: dict) -> int:
    out = run_check(paths, samples=t["accel"], frames=t["depth"], intr=t["intr"], depth_scale=t["depth_scale"],
                    serial=t["serial"])
    for line in out.lines:
        print(line)
    print({0: "matches", 1: "differs", 3: "unknown"}[out.code])
    return out.code


def main(argv=None, *, paths: Paths | None = None, rs=None) -> int:
    """Exit 0 written (check: matches), 1 check differs, 2 refused (nothing written; ``half_written`` names the one
    of imu-stand's two files that was), 3 check unknown, 4 written but
    the folder sync failed, 5 written but what it voids could not be worked out."""
    a = _parser().parse_args(argv)
    paths = paths or default_paths(a.records)
    if a.records is not None:
        paths = paths._replace(records=a.records)
    if a.layer is not None:
        paths = paths._replace(layer=a.layer)
    try:
        if a.cmd == "wheel-radius":
            trials = [TrialArg(r, int(s), int(e), float(d)) for r, s, e, d in a.trial]
            return _print_outcome(run_wheel_radius(paths, trials=trials, vehicle_at_record=a.vehicle_at_record))
        if a.cmd == "lidar-mount":
            scans = json.loads(a.scans.read_text()) if a.scans is not None else _scans_from(a.scans_from)
            return _print_outcome(run_lidar_mount(paths, scans=scans, xyz=a.xyz, tape_yaw_deg=a.yaw_deg,
                                                  wall_side=a.wall_side, wall_dist_m=a.wall_dist_m,
                                                  corner_span_m=a.corner_span_m, wall_sector_deg=a.wall_sector))
        if a.cmd == "invalidate-mount":
            return _invalidate(paths, a.serial)
        if rs is None:
            import pyrealsense2 as rs
        fps = load_depth_config(paths.depth).fps
        if a.cmd == "camera-mount":
            return _take(paths, rs, takes=_depth_take(CAMERA_FRAMES, fps),
                         then=lambda t: _print_outcome(run_camera_mount(
                             paths, frames=t["depth"], intr=t["intr"], depth_scale=t["depth_scale"],
                             serial=t["serial"], xy=a.xy, yaw_deg=a.yaw_deg, nominal_pitch_deg=a.nominal_pitch_deg,
                             rides_lift=a.rides_lift == "yes", lift_at_bottom=a.lift_at_bottom)))
        if a.cmd == "imu-level":
            return _take(paths, rs, takes=_level_take,
                         then=lambda t: _print_outcome(run_imu_level(paths, samples=t["accel"], serial=t["serial"],
                                                                     deck_level_deg=a.deck_level_deg,
                                                                     window=t["window"])))
        if a.cmd == "imu-stand":
            cfgs = {"source_cfg": imu_source_config_from(_read(paths.imu)),
                    "watch_cfg": imu_config_from(_read(paths.watch))}
            return _take(paths, rs, takes=lambda o: _stand_samples(o, **cfgs), owner_kw=_stand_owner(paths),
                         then=lambda t: _print_outcome(run_imu_stand(paths, **t)))
        depth_take = _depth_take(3, fps)
        return _take(paths, rs, takes=lambda o: {"accel": o.stationary_samples("accel", 300, timeout_s=3.5),
                                                 **depth_take(o)},
                     then=lambda t: _check_report(paths, t))
    except Exception as e:  # noqa: BLE001 -- a lock, take, loader or write refusal: its code; nothing written
        code = getattr(e, "code", type(e).__name__)
        print(f"refused: {code}: {e}", file=sys.stderr)
        return 3 if a.cmd == "check" else 2


__all__ = ["Paths", "Outcome", "CheckOutcome", "TrialArg", "default_paths", "run_camera_mount", "run_imu_level",
           "run_imu_stand", "run_invalidate_mount", "run_lidar_mount", "run_wheel_radius", "run_check", "main"]


if __name__ == "__main__":
    sys.exit(main())
