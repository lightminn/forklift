"""What a calibration write voids (docs/design/2026-12-03-p3-calibrate-d435i-owner.md 2.6): one line per judged S10
item bound to the file's old hash (``live/real_preconditions.ITEMS`` binds), C12 when the vehicle calibration id
changes, and the survey maps bound to the old binding (named by it: the registry is not searched -- every map whose
report names it fails ``real_site.check_site`` from now on). Shown to the operator as they are; nothing to confirm.
The caller passes the hashes of the bytes the write replaced and wrote (``config_patch.PatchResult``).
"""

from __future__ import annotations

from forklift_core.live.real_preconditions import ITEMS, WARN_ITEMS

# file kind -> how the S10 binds name its hash
_BIND_KEYS = {"lidar": ("lidar_sha256",), "vehicle": ("stop_files", "vehicle"), "watch": ("stop_files", "watch")}


def _side(name: str) -> str:
    """Whether the voided item refuses the operating run or only warns (hardware-day review item 1, user 2026-12-08)."""
    return " (warning: the run goes on)" if name in WARN_ITEMS else " (refused until then)"


def _bound_to(binds: dict, kind: str, sha: str) -> bool:
    path = _BIND_KEYS.get(kind)
    if path is None or not isinstance(binds, dict):
        return False
    if len(path) == 1:
        return binds.get(path[0]) == sha
    sub = binds.get(path[0])
    return isinstance(sub, dict) and sub.get(path[1]) == sha


def invalidated_by(kind: str, *, old_sha: str, new_sha: str, s10: dict, old_calibration_id: str | None = None,
                   new_calibration_id: str | None = None, old_policy_sha: str | None = None,
                   new_policy_sha: str | None = None) -> list[str]:
    """``kind``: ``lidar`` | ``vehicle`` | ``watch`` | ``depth``; ``s10``: the parsed s10_preconditions record. For a
    lidar write, ``old_policy_sha`` / ``new_policy_sha`` are the no-return policy hashes of the bytes replaced and
    written (``real_preconditions.no_return_policy_sha256_of``; None when unreadable): C14 binds the policy, not the
    file (2026-12-07, Codex implementation r1 P2-5)."""
    if old_sha == new_sha:
        return []
    lines = []
    items = (s10 or {}).get("items") or {}
    for name, (cond, _binds) in ITEMS.items():
        item = items.get(name)
        if isinstance(item, dict) and item.get("status") is not None and _bound_to(item.get("binds"), kind, old_sha):
            lines.append(f"{cond} {name}: bound to the old {kind} file -- measure again{_side(name)}")
    c14 = items.get("jetson_load")
    if kind == "lidar" and isinstance(c14, dict) and c14.get("status") is not None:
        bound = (c14.get("binds") or {}).get("no_return_policy_sha256") if isinstance(c14.get("binds"), dict) else None
        if new_policy_sha is None or old_policy_sha is None:
            lines.append("C14 jetson_load: the no-return policy before or after this write could not be computed -- "
                         "the next start compares it")
        elif old_policy_sha != new_policy_sha and bound == old_policy_sha:
            lines.append("C14 jetson_load: bound to the old no-return policy (lidar mount) -- measure again"
                         + _side("jetson_load"))
    if kind == "lidar":
        lines.append(f"survey maps whose report names lidar.yaml {old_sha[:12]}: check_site refuses them "
                     "(lidar) -- survey again before operating on them")
    if kind == "vehicle" and old_calibration_id != new_calibration_id:
        fb = items.get("firmware_build")
        if isinstance(fb, dict) and (fb.get("binds") or {}).get("firmware_vehicle_calibration_id") == old_calibration_id:
            lines.append(f"C12 firmware_build: built for calibration id {old_calibration_id} -- rebuild and flash"
                         + _side("firmware_build"))
        lines.append(f"survey maps whose report names vehicle calibration id {old_calibration_id}: check_site "
                     "refuses them (vehicle_calibration) -- survey again")
    if kind == "depth":
        lines.append("IMU level reference (safety_watch.yaml imu.level_ref_for): stale until imu-level "
                     "(or imu-stand) is run again")
    if kind == "watch":
        lines.append("C7: the IMU watch is judged on the new bytes at the next start")
    return lines


__all__ = ["invalidated_by"]
