"""What a calibration write voids (docs/design/2026-12-03-p3-calibrate-d435i-owner.md 2.6): one line per S10 item
bound to the file's old hash (``live/real_preconditions.ITEMS`` binds), C12 when the vehicle calibration id changes,
and the survey maps bound to them. Shown to the operator as they are; nothing to confirm.
"""

from __future__ import annotations

from forklift_core.live.real_preconditions import ITEMS

# file kind -> how the S10 binds name its hash
_BIND_KEYS = {"lidar": ("lidar_sha256",), "vehicle": ("stop_files", "vehicle"), "watch": ("stop_files", "watch")}


def _bound_to(binds: dict, kind: str, sha: str) -> bool:
    path = _BIND_KEYS.get(kind)
    if path is None or not isinstance(binds, dict):
        return False
    if len(path) == 1:
        return binds.get(path[0]) == sha
    sub = binds.get(path[0])
    return isinstance(sub, dict) and sub.get(path[1]) == sha


def invalidated_by(kind: str, *, old_sha: str, new_sha: str, s10: dict, old_calibration_id: str | None = None,
                   new_calibration_id: str | None = None) -> list[str]:
    """``kind``: ``lidar`` | ``vehicle`` | ``watch`` | ``depth``; ``s10``: the parsed s10_preconditions record."""
    if old_sha == new_sha:
        return []
    lines = []
    items = (s10 or {}).get("items") or {}
    for name, (cond, _binds) in ITEMS.items():
        item = items.get(name)
        if isinstance(item, dict) and _bound_to(item.get("binds"), kind, old_sha):
            lines.append(f"{cond} {name}: bound to the old {kind} file -- measure again")
    if kind == "lidar":
        lines.append("survey maps: bound to lidar.yaml's hash -- survey again before operating on them")
    if kind == "vehicle" and old_calibration_id != new_calibration_id:
        fb = items.get("firmware_build")
        if isinstance(fb, dict) and (fb.get("binds") or {}).get("firmware_vehicle_calibration_id") == old_calibration_id:
            lines.append(f"C12 firmware_build: built for calibration id {old_calibration_id} -- rebuild and flash")
        lines.append(f"survey maps: bound to vehicle calibration id {old_calibration_id} -- survey again")
    if kind == "depth":
        lines.append("IMU level reference (safety_watch.yaml imu.level_ref_for): stale until imu-level is run again")
    if kind == "watch":
        lines.append("C7: the IMU watch is judged on the new bytes at the next start")
    return lines


__all__ = ["invalidated_by"]
