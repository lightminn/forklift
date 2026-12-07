"""Teleop console (f): the live SLAM pose under the teleop console (docs/plans/2026-12-07-teleop-console-site-map.md
§(f)). f-1 here: the session's ``state.slam_pose`` -- ``{"state", "why"}`` -- and why it is off at the start.

``state.slam_pose`` is its own field: ``state.slam`` is the Isaac console's (mode, map_id, reloc) and keeps that
meaning. ``state`` is one of ``STATES``; ``why`` names the reason when it is ``off`` or ``lost`` (codes below, words on
the page). The field is sent only in a session with a scan permit (SLAM's scans and the map view need one).

The start's reasons, first match wins:

- ``surveying``: a survey drive records the map; nothing localizes on it;
- ``no_site_map``: ``--no-site-map``;
- ``check_map``: ``--map-bundle`` is a format/display check, not a registered site -- SLAM runs only on the operating
  site's registered bundle (the start check, the bridge's parameters);
- ``no_site``: no bundle root (``--bundle-root`` / ``$SLAM_BUNDLE_ROOT``), so no operating site;
- ``lidar_unreadable``: ``config/real/lidar.yaml`` could not be read;
- ``lidar_timing_unmeasured``: its first-beam time bound is not usable (``LidarConfig.bound_usable``: 7a-3's bench
  measures ``first_beam_err_s``; until then operating mode sends no scan, so no SLAM pose can come out -- plan f.5);
- ``live_path_pending``: everything above holds, but the live path (f-2) is not in this build.

A SLAM pose that is off never stops the truck or the console: it is a row in the health panel and one record row.
"""

from __future__ import annotations

STATES = ("starting", "localizing", "localized", "lost", "off")
WHY = ("surveying", "no_site_map", "check_map", "no_site", "lidar_unreadable", "lidar_timing_unmeasured",
       "live_path_pending")


def start_status(*, surveying: bool, no_site_map: bool, check_map: bool, bundle_root, load_lidar=None) -> dict:
    """``{"state": "off", "why": <code>}`` for the session's start (the module text's order). ``load_lidar``: the
    LiDAR config's reader (default ``lidar_cfg.load_lidar_config``); read only when the earlier reasons do not hold."""
    def off(why: str) -> dict:
        return {"state": "off", "why": why}

    if surveying:
        return off("surveying")
    if no_site_map:
        return off("no_site_map")
    if check_map:
        return off("check_map")
    if not bundle_root:
        return off("no_site")
    if load_lidar is None:
        from forklift_core.sensors.lidar_cfg import load_lidar_config as load_lidar
    try:
        lidar = load_lidar()
    except Exception:  # noqa: BLE001 -- any unreadable file (YAML, values) is this reason, never a stop
        return off("lidar_unreadable")
    if not lidar.bound_usable:
        return off("lidar_timing_unmeasured")
    return off("live_path_pending")


__all__ = ["STATES", "WHY", "start_status"]
