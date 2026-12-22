"""Teleop console (c): the survey map under the console (plan 2026-12-07-teleop-console-site-map).

The map is loaded once per session off the cycle (capped before anything is read or expanded, every file hashed and
parsed from the same bytes), sent as one PNG over HTTP, and the truck placed on it by start-referenced odometry for as
long as the scan permit's history never restarts. Any refusal or failure turns only the site map off."""

from __future__ import annotations

import fcntl
import hashlib
import io
import json
import math
import sys
import urllib.request
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
import yaml

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "tools"))

import teleop_media as tm  # noqa: E402
import teleop_site_map as sm  # noqa: E402
from console.live.server import LiveServer, MediaStore  # noqa: E402
from forklift_core.live import site_pointer as sp  # noqa: E402
from forklift_core.localization import slam_map  # noqa: E402
from forklift_core.localization.slam_pose import compose  # noqa: E402

MOUNT = (0.40, 0.0, 0.30, 0.0)
REAR = 0.34
S = 1_000_000_000
START = (2.0, 1.0, math.pi / 2)  # map <- base_link


def _grid(h=4, w=5):
    data = np.full((h, w), -1, np.int8)
    data[0, 0] = 0  # free at the lowest y
    data[h - 1, w - 1] = 100  # occupied at the highest y
    return data


def _bundle(folder: Path, data=None, origin=(-1.0, -2.0, 0.0), res=0.05) -> str:
    folder.mkdir(parents=True, exist_ok=True)
    buf = io.BytesIO()
    np.savez(buf, data=_grid() if data is None else data, origin=np.asarray(origin, float), resolution_m=np.float64(res))
    (folder / "grid.npz").write_bytes(buf.getvalue())
    (folder / "map.posegraph").write_bytes(b"graph")
    (folder / "map.data").write_bytes(b"data")
    return _rehash(folder)


def _rehash(folder: Path) -> str:
    hashes = {n: hashlib.sha256((folder / n).read_bytes()).hexdigest() for n in slam_map.BUNDLE_FILES}
    map_id = slam_map.map_id_of(hashes)
    (folder / "manifest.json").write_text(json.dumps({"format": slam_map.FORMAT, "files": hashes, "map_id": map_id}))
    return map_id


# ------------------------------------------------------------------------------------------------------- PNG
def test_the_png_is_grey_alpha_with_the_top_row_the_highest_y():
    px = sm.decode_png(sm.encode_png(_grid()))
    assert px.shape == (4, 5, 2)
    assert tuple(px[0, 4]) == sm.PIXEL_OCCUPIED  # grid row 3 (highest y) is the image's top row
    assert tuple(px[3, 0]) == sm.PIXEL_FREE
    assert tuple(px[1, 1]) == sm.PIXEL_UNKNOWN and px[1, 1, 1] == 0  # unknown is transparent


def test_a_place_the_build_erased_is_dotted_and_a_wall_stays_a_wall():
    data = np.zeros((4, 4), np.int8)
    data[0, 0] = 100
    gone = np.zeros((4, 4), bool)
    gone[:2, :2] = True
    px = sm.decode_png(sm.encode_png(data, gone))[::-1]
    assert tuple(px[0, 0]) == sm.PIXEL_OCCUPIED and tuple(px[1, 1]) == sm.PIXEL_ERASED
    assert tuple(px[0, 1]) == tuple(px[1, 0]) == tuple(px[3, 3]) == sm.PIXEL_FREE


def test_the_drive_map_s_erased_places_reach_the_page_and_the_client(tmp_path):
    """Drive to a spot (docs/plans/2026-12-22-drive-area-whole-map.md): the loader child's PNG and the goto client's
    map are of the same file."""
    sys.path.insert(0, str(REPO / "tests/unit/survey"))
    import drive_map_fixture as fx
    import goto_drive as gd

    from forklift_core.survey import drive_map_file as dmf

    map_id = _bundle(tmp_path / "room_s1b1", np.zeros((160, 240), np.int8), (-3.0, -4.0, 0.0))
    folder = fx.make_build(tmp_path, rep=fx.report(map_id), bundle=False, erased=[[(120, 0), (121, 0)]])
    path = tmp_path / dmf.FILE
    dmf.write_drive_map(dmf.judge_build(folder, 1, sm.read_bundle), path)
    dmap, _seeds, meta = gd.load_drive_map(path, REAR)
    assert dmap.zone == pytest.approx((-3.0, 9.0, -4.0, 4.0)) and meta["zone"] == fx.ZONE
    assert dmap.erased.any() and dmap.erased[80, 180]
    site = sm.load_in_child(sm.child_argv(vehicle=REPO / "config" / "real" / "vehicle.yaml",
                                          check_folder=tmp_path / "room_s1b1", check_start=fx.START, drive_map=path))
    px = sm.decode_png(site.png)[::-1]
    dotted = (px == sm.PIXEL_ERASED).all(axis=2)
    assert dotted.any() and not (dotted & ~dmap.erased).any()


def test_the_page_s_map_is_of_the_bridge_s_drive_area_or_none(tmp_path):
    """Codex area r1 P2: the mask gone after the bridge read it -- the picture would show another area."""
    sys.path.insert(0, str(REPO / "tests/unit/survey"))
    import drive_map_fixture as fx
    import goto_drive as gd
    import teleop_bridge as tb

    from forklift_core.survey import drive_map_file as dmf

    map_id = _bundle(tmp_path / "room_s1b1", np.zeros((160, 240), np.int8), (-3.0, -4.0, 0.0))
    folder = fx.make_build(tmp_path, rep=fx.report(map_id), bundle=False, erased=[[(120, 0), (121, 0)]])
    path = tmp_path / dmf.FILE
    dmf.write_drive_map(dmf.judge_build(folder, 1, sm.read_bundle), path)
    dmap = gd.load_drive_map(path, REAR)[0]
    args = SimpleNamespace(no_site_map=False, map_bundle=str(tmp_path / "room_s1b1"), bundle_root=None,
                           drive_map=str(path), drive_area=dmap.area_id)

    def shown():
        store, sites = MediaStore(), []
        loader = tb.site_map_loader(args, fx.START, False, store, SimpleNamespace(attach_site=lambda s, _o: sites.append(s)))
        loader.start()
        loader.join(60.0)
        return sites, loader.refused

    sites, refused = shown()
    assert len(sites) == 1 and refused is None
    (folder / "b1" / "mask.json").unlink()
    assert gd.load_drive_map(path, REAR)[0].area_id != dmap.area_id
    assert shown() == ([], "drive_area")


# ---------------------------------------------------------------------------------------------------- bundle
def test_a_check_bundle_loads_with_its_label_start_and_declaration(tmp_path):
    map_id = _bundle(tmp_path / "b")
    site = sm.load_check(tmp_path / "b", START)
    assert site.map_id == map_id and site.source == "check" and site.label == sm.LABEL_CHECK
    assert site.start_pose == START and site.registration_id is None
    d = site.declaration()
    assert d["url"] == f"/api/v1/site_map/{map_id}.png" and d["frame"] == "map"
    assert d["origin_m"] == [-1.0, -2.0] and d["width"] == 5 and d["height"] == 4 and d["resolution_m"] == 0.05


def test_the_cell_cap_refuses_from_the_header_before_the_array_is_read(tmp_path, monkeypatch):
    _bundle(tmp_path / "b")
    monkeypatch.setattr(sm, "CELL_CAP", 19)
    real_load = np.load
    monkeypatch.setattr(np, "load", lambda *a, **k: pytest.fail("the array was expanded") or real_load(*a, **k))
    with pytest.raises(sm.SiteMapRefused, match="grid_shape"):
        sm.load_check(tmp_path / "b", START)


def test_the_byte_cap_refuses_before_any_file_is_read(tmp_path, monkeypatch):
    _bundle(tmp_path / "b")
    monkeypatch.setattr(sm, "BYTES_CAP", 10)
    with pytest.raises(sm.SiteMapRefused, match="bundle_too_large"):
        sm.load_check(tmp_path / "b", START)


def test_a_rotated_origin_a_changed_file_and_a_bad_start_are_refused(tmp_path):
    _bundle(tmp_path / "r", origin=(0.0, 0.0, 0.3))
    with pytest.raises(sm.SiteMapRefused, match="rotated_origin"):
        sm.load_check(tmp_path / "r", START)
    _bundle(tmp_path / "c")
    (tmp_path / "c" / "map.data").write_bytes(b"other")
    with pytest.raises(sm.SiteMapRefused, match="bundle_files"):
        sm.load_check(tmp_path / "c", START)
    _bundle(tmp_path / "s")
    with pytest.raises(sm.SiteMapRefused, match="start_pose"):
        sm.load_check(tmp_path / "s", (0.0, float("nan"), 0.0))


def _site_root(root: Path, *, map_id=None, start=(1.0, 0.5, 0.25), row_registration="reg-1") -> str:
    mid = _bundle(root / "site_a")
    (root / "s10a.yaml").write_bytes(b"s10a: 1\n")
    (root / "site.yaml").write_bytes(b"site: 1\n")
    sha = hashlib.sha256(b"site: 1\n").hexdigest()
    s10a_sha = hashlib.sha256(b"s10a: 1\n").hexdigest()
    registry = root / sp.REGISTRY
    registry.write_text(yaml.safe_dump({"bundles": [
        {"name": "site_a", "site_record_sha256": sha, "encoder_model": "real_wheel_odometry/1", "folder": "site_a",
         "map_id": map_id or mid, "start_pose": list(start), "registration_id": row_registration,
         "s10a_sha256": s10a_sha}]}))
    (root / (sp.REGISTRY + ".lock")).write_bytes(b"")
    (root / sp.POINTER).write_bytes(sp.pointer_bytes(
        s10a=root / "s10a.yaml", site_record=root / "site.yaml", registry=registry, bundle_root=root,
        journal=root / "journal", map_id=mid, registration_id="reg-1", s10a_sha256=s10a_sha,
        site_record_sha256=sha))
    return mid


def test_the_operating_site_loads_from_the_pointer_and_its_registry_row(tmp_path):
    mid = _site_root(tmp_path)
    site = sm.load_site(tmp_path)
    assert site.map_id == mid and site.source == "site" and site.label == sm.LABEL_SITE
    assert site.registration_id == "reg-1" and site.start_pose == (1.0, 0.5, 0.25)


def test_a_registration_holding_the_lock_is_a_refusal_not_a_wait(tmp_path):
    _site_root(tmp_path)
    with open(tmp_path / (sp.REGISTRY + ".lock"), "rb") as held:
        fcntl.flock(held.fileno(), fcntl.LOCK_EX)
        with pytest.raises(sm.SiteMapRefused, match="registration_in_progress"):
            sm.load_site(tmp_path)


def test_a_pending_registration_no_pointer_or_a_mismatched_row_is_refused(tmp_path):
    _site_root(tmp_path / "p")
    (tmp_path / "p" / sp.PENDING).write_bytes(b"")
    with pytest.raises(sm.SiteMapRefused, match="registration_pending"):
        sm.load_site(tmp_path / "p")
    _site_root(tmp_path / "n")
    (tmp_path / "n" / sp.POINTER).unlink()
    with pytest.raises(sm.SiteMapRefused, match="no_pointer"):
        sm.load_site(tmp_path / "n")
    _site_root(tmp_path / "m", map_id="f" * 64)
    with pytest.raises(sm.SiteMapRefused, match="pointer_row:.*map_id"):
        sm.load_site(tmp_path / "m")
    with pytest.raises(sm.SiteMapRefused, match="no_bundle_root"):
        sm.load_site(None)


def test_a_row_of_another_registration_or_changed_pointer_files_is_refused(tmp_path):
    """Codex impl r1 P2-3: the pointer, the live row and the files the pointer names are one registration."""
    _site_root(tmp_path / "r", row_registration="reg-2")  # the same map, another registration's row
    with pytest.raises(sm.SiteMapRefused, match="pointer_row:.*registration_id"):
        sm.load_site(tmp_path / "r")
    _site_root(tmp_path / "s")
    (tmp_path / "s" / "s10a.yaml").write_bytes(b"s10a: 2\n")  # the S10-A changed since the registration
    with pytest.raises(sm.SiteMapRefused, match="pointer_row:.*s10a_sha256"):
        sm.load_site(tmp_path / "s")
    _site_root(tmp_path / "f")
    (tmp_path / "f" / "site.yaml").unlink()
    with pytest.raises(sm.SiteMapRefused, match="pointer_files_unreadable"):
        sm.load_site(tmp_path / "f")


def test_the_grid_arrays_are_checked_from_their_headers_and_the_extent_must_be_drawable(tmp_path):
    """Codex impl r1 P2-4/P2-5: a cell dtype that would expand past the cap, a far origin and a huge cell are refused
    before the page ever sees them."""
    _bundle(tmp_path / "d", data=_grid().astype(np.float64))
    with pytest.raises(sm.SiteMapRefused, match="grid_shape"):
        sm.load_check(tmp_path / "d", START)
    _bundle(tmp_path / "o", origin=(1e20, 0.0, 0.0))
    with pytest.raises(sm.SiteMapRefused, match="extent"):
        sm.load_check(tmp_path / "o", START)
    _bundle(tmp_path / "r", res=50.0)
    with pytest.raises(sm.SiteMapRefused, match="extent"):
        sm.load_check(tmp_path / "r", START)
    # Codex impl r2 P2-1: a "data" member beside "data.npy" is never what is loaded
    _bundle(tmp_path / "x")
    import zipfile

    with zipfile.ZipFile(tmp_path / "x" / "grid.npz", "a") as z:
        buf = io.BytesIO()
        np.lib.format.write_array(buf, np.zeros((4, 5), np.float64))
        z.writestr("data", buf.getvalue())
    _rehash(tmp_path / "x")
    _map_id, data, _origin, _res = sm.read_bundle(tmp_path / "x")
    assert data.dtype == np.int8 and np.array_equal(data, _grid())
    # Codex impl r2 P2-2: the manifest has its own cap, far below the bundle's
    _bundle(tmp_path / "m")
    (tmp_path / "m" / "manifest.json").write_bytes(b" " * (sm.MANIFEST_CAP + 1))
    with pytest.raises(sm.SiteMapRefused, match="bundle_too_large"):
        sm.read_bundle(tmp_path / "m")
    big = tmp_path / "grown.bin"
    big.write_bytes(b"x" * 11)
    with pytest.raises(sm.SiteMapRefused, match="bundle_too_large"):
        sm._read_capped(big, 10)  # noqa: SLF001 -- a file grown past its stat is never read to its end
    assert sm._read_capped(big, 11) == b"x" * 11  # noqa: SLF001


def test_the_loader_runs_once_off_the_caller_and_reports_one_event(tmp_path):
    _bundle(tmp_path / "b")
    got = []
    ok = sm.SiteMapLoader(lambda: sm.load_check(tmp_path / "b", START), got.append)
    ok.start()
    ok.join(5)
    assert len(got) == 1 and ok.site is got[0]
    assert [e["loaded"] for e in ok.take_events()] == [True] and ok.take_events() == []
    bad = sm.SiteMapLoader(lambda: sm.load_check(tmp_path / "missing", START), got.append)
    bad.start()
    bad.join(5)
    (ev,) = bad.take_events()
    assert ev == {"t": "site_map", "loaded": False, "why": bad.refused} and "bundle_file_missing" in bad.refused


def test_the_png_is_served_over_http_and_not_on_the_media_socket(tmp_path):
    from console.live.server import CAPS_HZ

    store = MediaStore()
    store.put_static("/api/v1/site_map/x.png", "image/png", b"\x89PNG-bytes")
    from forklift_core.live.link import Channels

    server = LiveServer(Channels(), store, {"t": "welcome"})
    port = server.start()
    try:
        with urllib.request.urlopen(f"http://127.0.0.1:{port}/api/v1/site_map/x.png", timeout=5) as r:
            assert r.status == 200 and r.headers["Content-Type"] == "image/png" and r.read() == b"\x89PNG-bytes"
    finally:
        server.stop()
    assert "site_map" not in CAPS_HZ and store.get("site_map") is None


# ------------------------------------------------------------------------------------------------- placement
def _media(start=START):
    store = MediaStore()
    m = tm.ConsoleMedia(store, epoch=7, mount=MOUNT, range_max_m=12.0)
    m.attach_site(sm.SiteMap(map_id="m1", registration_id=None, start_pose=start, origin_m=(0.0, 0.0),
                             resolution_m=0.05, width=4, height=4, png=b"", label="x", source="check"), REAR)
    return m, store


def _offer(t_s=10.0, pose=(0.0, 0.0, 0.0), *, anchor=(0.0, 0.0, 0.0), anchor_restarts=0, restarts=0, hold=False,
           snapshot=None, gen=1, frozen=False):
    return tm.Offer(scan=(t_s, pose, np.linspace(-math.pi, math.pi, 8, endpoint=False), np.full(8, 2.0), gen),
                    snapshot=snapshot, generation=gen, now_ns=int(t_s * S), anchor=anchor,
                    anchor_restarts=anchor_restarts, restarts=restarts, hold=hold, anchor_frozen=frozen)


def test_the_truck_is_placed_on_the_map_by_start_referenced_odometry():
    m, store = _media()
    m.offer(_offer(pose=(1.0, 0.0, 0.0)))
    m.step(10 * S)
    frame, source, gen, _place, _restarts = m.view
    assert (frame, source, gen) == ("map", "start_odometry", 1)
    # the anchor (odom origin) is the start's rear axle: base (2, 1, 90 deg) minus 0.34 m along its heading
    pose, view = m.placed_pose({"x_m": 1.0, "y_m": 0.0, "yaw_rad": 0.0, "frame": "odom", "age_s": 0.0})
    assert view == {"frame": "map", "source": "start_odometry", "gen": 1}
    assert pose["frame"] == "map" and math.isclose(pose["x_m"], 2.0, abs_tol=1e-12)
    assert math.isclose(pose["y_m"], 1.0 - REAR + 1.0) and math.isclose(pose["yaw_rad"], math.pi / 2)
    _seq, item = store.get("scan")
    assert item["head"]["frame"] == "map" and item["head"]["view_gen"] == 1
    assert math.isclose(item["head"]["pose"]["y_m"], 1.0 - REAR + 1.0 + 0.40)  # the mount ahead along +y
    _seq, grid = store.get("grid")
    assert grid["head"]["withdrawn"] and grid["head"]["reason"] == "map_view" and grid["head"]["view_gen"] == 1


def test_a_history_restart_or_a_hold_ends_the_placement_for_the_session():
    for kw, why in (({"restarts": 1}, "odometry_restart"), ({"hold": True}, "hold")):
        m, store = _media()
        m.offer(_offer())
        m.step(10 * S)
        assert m.view[0] == "map"
        m.offer(_offer(10.1, **kw))
        m.step(int(10.1 * S))
        assert m.view[:3] == ("odom", "odom", 2)
        assert m.take_events() == [{"t": "site_map_placement", "ended": why}]
        _seq, item = store.get("scan")
        assert item["head"]["frame"] == "odom" and item["head"]["view_gen"] == 2  # the last scan placed again
        m.offer(_offer(10.2))  # the counter back where it was does not restore the map view
        m.step(int(10.2 * S))
        assert m.view[0] == "odom" and m.placed_pose(None) == (None, {"frame": "odom", "source": "odom", "gen": 2})


def test_a_restart_after_the_first_arm_while_the_map_was_loading_never_places_the_truck():
    m, _store = _media()
    m.offer(_offer(anchor_restarts=0, restarts=2, frozen=True))
    m.step(10 * S)
    assert m.view == tm.ODOM_VIEW
    assert m.take_events() == [{"t": "site_map_placement", "ended": "odometry_restart_before_map"}]


def test_a_restart_before_the_first_arm_waits_for_the_new_anchor_and_places_on_it():
    """The Jetson check 2026-12-07: the history restarted at the second STATE, before the map was loaded and before
    any arm -- the truck still stood at the start, so the placement waits for the permit's new anchor."""
    m, _store = _media()
    m.offer(_offer(anchor=None, anchor_restarts=0, restarts=1))  # cleared, the new history has no pose yet
    m.step(10 * S)
    assert m.view == tm.ODOM_VIEW and m.take_events() == []
    m.offer(_offer(10.1, pose=(5.0, 1.0, 0.0), anchor=(5.0, 1.0, 0.0), anchor_restarts=1, restarts=1))
    m.step(int(10.1 * S))
    assert m.view[:2] == ("map", "start_odometry") and m.take_events() == []
    pose, view = m.placed_pose({"x_m": 5.0, "y_m": 1.0, "yaw_rad": 0.0, "frame": "odom"}, 1)
    assert view["source"] == "start_odometry" and pose["source"] == "start_odometry"
    start_rear = tm.rear_from_base(m._site.start_pose, m.rear_offset_m)  # noqa: SLF001
    assert (pose["x_m"], pose["y_m"], pose["yaw_rad"]) == pytest.approx(start_rear)
    m.offer(_offer(10.2, anchor=(5.0, 1.0, 0.0), anchor_restarts=1, restarts=2, frozen=True))
    m.step(int(10.2 * S))  # a later restart, once placed, still ends it
    assert m.view[0] == "odom" and m.take_events() == [{"t": "site_map_placement", "ended": "odometry_restart"}]


# --- f-2: the live SLAM place (plan f-2 6) --------------------------------------------------------------------
SLAM_PLACE = (2.5, 0.5, 0.1)


def _slam(place=SLAM_PLACE, at_s=10.0, restarts=0):
    return SimpleNamespace(published=None if place is None else (place, int(at_s * S), restarts))


def test_the_site_is_readable_for_the_slam_thread():
    m, _store = _media()
    assert m.site is m._site  # noqa: SLF001
    assert tm.ConsoleMedia(MediaStore(), epoch=1, mount=MOUNT, range_max_m=12.0).site is None


def test_a_fresh_slam_place_is_the_map_view_and_the_scan_is_placed_under_it():
    m, store = _media()
    m.offer(_offer(pose=(1.0, 0.0, 0.0)))
    m.step(10 * S)
    assert m.view[:3] == ("map", "start_odometry", 1)
    m.slam = _slam()
    m.offer(_offer(10.1, pose=(1.0, 0.0, 0.0)))
    m.step(int(10.1 * S))
    assert m.view == ("map", "slam", 2, SLAM_PLACE, 0)
    pose, view = m.placed_pose({"x_m": 1.0, "y_m": 0.0, "yaw_rad": 0.0, "frame": "odom"})
    assert view == {"frame": "map", "source": "slam", "gen": 2}
    assert (pose["x_m"], pose["y_m"], pose["yaw_rad"]) == pytest.approx(compose(SLAM_PLACE, (1.0, 0.0, 0.0)))
    _seq, item = store.get("scan")
    assert item["head"]["view_gen"] == 2 and item["head"]["frame"] == "map"
    laser = compose(compose(SLAM_PLACE, (1.0, 0.0, 0.0)), (MOUNT[0], MOUNT[1], MOUNT[3]))
    assert (item["head"]["pose"]["x_m"], item["head"]["pose"]["y_m"]) == pytest.approx(laser[:2])


def test_a_new_slam_place_replaces_the_place_and_places_the_last_scan_again_without_a_new_gen():
    m, store = _media()
    m.slam = _slam()
    m.offer(_offer())
    m.step(10 * S)
    assert m.view[:3] == ("map", "slam", 1)
    seq0, _ = store.get("scan")
    m.slam = _slam((2.6, 0.4, 0.12), at_s=10.05)
    m.offer(_offer())  # the same scan (same stamp)
    m.step(int(10.1 * S))
    assert m.view == ("map", "slam", 1, (2.6, 0.4, 0.12), 0)
    seq1, item = store.get("scan")
    assert seq1 > seq0 and item["head"]["view_gen"] == 1
    assert item["head"]["pose"]["x_m"] == pytest.approx(compose((2.6, 0.4, 0.12), (MOUNT[0], MOUNT[1], MOUNT[3]))[0])
    m.offer(_offer())
    m.step(int(10.15 * S))  # the same place again: nothing placed again
    assert store.get("scan")[0] == seq1


def test_a_stale_slam_place_falls_back_to_cs_rule_with_one_warning():
    m, _store = _media()
    m.slam = _slam(at_s=10.0)
    m.offer(_offer())
    m.step(10 * S)
    assert m.view[1] == "slam"
    m.offer(_offer(11.2))
    m.step(int(11.2 * S))  # 1.2 s after the reply was handed over
    assert m.view[:3] == ("map", "start_odometry", 2)
    assert m.take_events() == [{"t": "site_map_placement", "slam_fallback": "stale"}]
    m.offer(_offer(11.3))
    m.step(int(11.3 * S))
    assert m.take_events() == [] and m.view[:3] == ("map", "start_odometry", 2)
    m.slam = _slam(at_s=11.35)  # fresh again: back on it
    m.offer(_offer(11.4))
    m.step(int(11.4 * S))
    assert m.view[:3] == ("map", "slam", 3)


@pytest.mark.parametrize("kw, slam_restarts", [({"restarts": 1}, 0), ({"hold": True}, 0), ({}, 1)])
def test_a_slam_place_of_another_permit_history_or_under_a_hold_is_not_taken(kw, slam_restarts):
    m, _store = _media()
    m.slam = _slam(restarts=slam_restarts)
    m.offer(_offer(**kw))
    m.step(10 * S)
    assert m.view[1] != "slam"


def test_a_slam_place_is_not_used_once_the_display_worker_is_off():
    """f-2 impl review r1 P2-2: only the worker keeps a SLAM place fresh; with it off the state leaves the place."""
    m, _store = _media()
    m.slam = _slam()
    m.offer(_offer())
    m.step(10 * S)
    assert m.view[1] == "slam"
    m.off = "store failed"
    odom = {"x_m": 1.0, "y_m": 0.0, "yaw_rad": 0.0, "frame": "odom"}
    pose, view = m.placed_pose(odom)  # (c)'s start placement still holds: the map view on it (impl r2 P2-2)
    assert view == {"frame": "map", "source": "start_odometry", "gen": 2} and pose["source"] == "start_odometry"
    start_rear = tm.rear_from_base(m._site.start_pose, m.rear_offset_m)  # noqa: SLF001
    assert (pose["x_m"], pose["y_m"], pose["yaw_rad"]) == pytest.approx(compose(start_rear, (1.0, 0.0, 0.0)))
    pose, view = m.placed_pose(odom, restarts=1)  # a restart ends it too: the odom view, latched
    assert view == {"frame": "odom", "source": "odom", "gen": 3} and pose["source"] == "odom"
    assert m.placed_pose(odom)[1] == {"frame": "odom", "source": "odom", "gen": 3}


@pytest.mark.parametrize("how", ["break", "ended"])
def test_a_break_or_an_ended_slam_leaves_the_slam_place_on_the_same_cycle(how):
    """f-2 impl review r3 P2-1: the state message does not wait for the worker to see a disconnect or SLAM's end."""
    m, _store = _media()
    m.slam = SimpleNamespace(published=(SLAM_PLACE, 10 * S, 0), inputs=SimpleNamespace(broken=False))
    m.offer(_offer())
    m.step(10 * S)
    odom = {"x_m": 1.0, "y_m": 0.0, "yaw_rad": 0.0, "frame": "odom"}
    assert m.placed_pose(odom)[1]["source"] == "slam"
    if how == "break":
        m.slam.inputs.broken = True
    else:
        m.slam.published = None
    pose, view = m.placed_pose(odom)
    assert view["source"] == "start_odometry" and pose["source"] == "start_odometry"


def test_without_a_slam_place_the_view_is_cs_as_before():
    m, _store = _media()
    m.slam = _slam(place=None)
    m.offer(_offer())
    m.step(10 * S)
    assert m.view[:3] == ("map", "start_odometry", 1) and m.take_events() == []


def test_the_state_pose_names_its_source():
    m, _store = _media()
    assert m.placed_pose({"x_m": 1.0, "y_m": 0.0, "yaw_rad": 0.0, "frame": "odom"})[0]["source"] == "odom"
    assert m.placed_pose(None)[0] is None


def test_a_placement_failure_turns_off_only_the_site_map():
    m, store = _media(start=("not", "a", "pose"))
    m.offer(_offer())
    m.step(10 * S)
    assert m.site_off and m.off is None and m.site_declaration() is None and m.view[0] == "odom"
    (ev,) = m.take_events()
    assert ev["t"] == "display_off" and ev["what"] == "site_map"
    _seq, item = store.get("scan")
    assert item["head"]["frame"] == "odom"  # the scan display goes on


def test_without_a_site_the_media_stays_as_console_a_left_it():
    store = MediaStore()
    m = tm.ConsoleMedia(store, epoch=7, mount=MOUNT, range_max_m=12.0)
    m.offer(_offer())
    m.step(10 * S)
    assert m.view == tm.ODOM_VIEW and m.site_declaration() is None
    assert store.get("scan")[1]["head"]["frame"] == "odom"
    with pytest.raises(ValueError):
        m.attach_site(object(), float("nan"))


def test_the_state_leaves_the_map_view_on_the_cycle_that_sees_the_restart_even_with_the_worker_off():
    """Codex impl r1 P2-2: the control thread checks the permit's own counter and hold; once over, the view stays
    over (a hold released later, or a worker that never runs again, does not bring the old placement back)."""
    m, _store = _media()
    m.offer(_offer())
    m.step(10 * S)
    odom = {"x_m": 0.0, "y_m": 0.0, "yaw_rad": 0.0, "frame": "odom", "age_s": 0.0}
    assert m.placed_pose(odom, 0, False)[1]["frame"] == "map"
    m.off = "packing failed"  # the scan display is off: the worker no longer switches the view
    pose, view = m.placed_pose(odom, 1, False)
    assert pose == dict(odom, source="odom") and view == {"frame": "odom", "source": "odom", "gen": 2}
    assert m.placed_pose(odom, 0, False)[1] == {"frame": "odom", "source": "odom", "gen": 2}  # latched
    m2, _ = _media()
    m2.offer(_offer())
    m2.step(10 * S)
    assert m2.placed_pose(odom, 0, True)[1]["frame"] == "odom"
    assert m2.placed_pose(odom, 0, False)[1]["frame"] == "odom"  # the hold released: still over


def test_entering_the_map_view_after_a_stale_withdrawal_withdraws_again_for_the_map_view():
    """Codex impl r1 P2-6: a grid withdrawn ``no_recent_scan`` before the map view is withdrawn again ``map_view``
    under the new view generation."""
    store = MediaStore()
    m = tm.ConsoleMedia(store, epoch=7, mount=MOUNT, range_max_m=12.0)
    m.offer(tm.Offer(scan=None, snapshot=None, generation=1, now_ns=10 * S))
    m.step(10 * S)
    assert store.get("grid")[1]["head"]["reason"] == "no_recent_scan"
    m.attach_site(sm.SiteMap(map_id="m1", registration_id=None, start_pose=START, origin_m=(0.0, 0.0),
                             resolution_m=0.05, width=4, height=4, png=b"", label="x", source="check"), REAR)
    m.offer(_offer(10.1))
    m.step(int(10.1 * S))
    head = store.get("grid")[1]["head"]
    assert head["reason"] == "map_view" and head["view_gen"] == m.view[2] == 1


# ------------------------------------------------------------------------------------------------- the child
VEHICLE = REPO / "config" / "real" / "vehicle.yaml"


def test_the_child_loads_the_map_and_the_rear_offset_and_the_parent_only_reads_the_pipe(tmp_path):
    """Codex impl r3 P2-2: every parse runs in a child interpreter; the bridge gets the declaration, the start, the
    rear offset and the same PNG bytes."""
    map_id = _bundle(tmp_path / "b")
    site = sm.load_in_child(sm.child_argv(vehicle=VEHICLE, check_folder=tmp_path / "b", check_start=START))
    assert site.map_id == map_id and site.source == "check" and site.start_pose == START
    assert site.png == sm.encode_png(_grid()) and (site.width, site.height) == (5, 4)
    assert site.rear_offset_m is not None and 0.0 < site.rear_offset_m < 1.0
    with pytest.raises(sm.SiteMapRefused, match="bundle_file_missing"):
        sm.load_in_child(sm.child_argv(vehicle=VEHICLE, check_folder=tmp_path / "missing", check_start=START))
    with pytest.raises(sm.SiteMapRefused, match="no_registry"):
        sm.load_in_child(sm.child_argv(vehicle=VEHICLE, bundle_root=tmp_path / "nowhere"))
    with pytest.raises(sm.SiteMapRefused, match="FileNotFoundError"):
        sm.load_in_child(sm.child_argv(vehicle=tmp_path / "no_vehicle.yaml", check_folder=tmp_path / "b",
                                       check_start=START))


def test_a_negative_start_reaches_the_child_as_one_argument(tmp_path):
    """Codex impl r4 P2-1: the random_m demo start (-1.75, 0, 0) is not read as an option."""
    _bundle(tmp_path / "b")
    site = sm.load_in_child(sm.child_argv(vehicle=VEHICLE, check_folder=tmp_path / "b", check_start=(-1.75, 0.0, 0.0)))
    assert site.start_pose == (-1.75, 0.0, 0.0)


@pytest.mark.parametrize("script, why", [
    ("import sys; sys.stdout.write('x' * 50_000_000)", "loader_header_too_long"),  # no newline within the cap
    ("import sys, json; sys.stdout.write(json.dumps({'png_bytes': 10**12}) + '\\n')", "loader_output"),
    ("import sys, json; sys.stdout.write(json.dumps({'png_bytes': 4}) + '\\nabcdEXTRA')", "loader_output"),
    ("import sys; sys.stderr.write('ImportError: no numpy\\n'); sys.exit(1)", "loader_failed:ImportError"),
    ("import time; time.sleep(30)", "load_timeout"),
])
def test_the_parent_reads_a_bounded_amount_and_refuses_what_it_does_not_expect(monkeypatch, script, why):
    """Codex impl r4 P2-2: the header is capped before it is collected, the PNG by its stated length within PNG_CAP;
    anything else, a crash or a child out of time is one refusal."""
    import time

    monkeypatch.setattr(sm, "_child_cmd", lambda argv: [sys.executable, "-c", script])
    t0 = time.monotonic()
    with pytest.raises(sm.SiteMapRefused, match=why):
        sm.load_in_child([], timeout_s=2.0)
    assert time.monotonic() - t0 < 10.0


def test_a_header_with_negative_dimensions_is_refused_before_any_allocation(tmp_path):
    """Codex impl r3 P2-1: (-a) x (-b) is positive in Python, overflows in NumPy."""
    import zipfile

    folder = tmp_path / "n"
    _bundle(folder)
    hdr = io.BytesIO()
    np.lib.format.write_array_header_1_0(hdr, {"descr": "|i1", "fortran_order": False, "shape": (-50000, -2000)})
    with zipfile.ZipFile(folder / "grid.npz", "w") as z:
        z.writestr("data.npy", hdr.getvalue())
        for name, value in (("origin.npy", np.zeros(3)), ("resolution_m.npy", np.float64(0.05))):
            buf = io.BytesIO()
            np.lib.format.write_array(buf, np.asarray(value))
            z.writestr(name, buf.getvalue())
    _rehash(folder)
    with pytest.raises(sm.SiteMapRefused, match="grid_shape"):
        sm.read_bundle(folder)


def test_the_parent_keeps_its_gil_free_while_the_child_loads_a_large_map(tmp_path):
    """A 2000 x 2000 map loaded in the child: a 2 ms ticker in this process never waits 20 ms (the cycle's period)."""
    import threading
    import time

    data = np.full((2000, 2000), -1, np.int8)
    data[::7, ::3] = 0
    data[::11, ::5] = 100
    _bundle(tmp_path / "big", data=data, res=0.05)
    gaps, stop = [], threading.Event()

    def tick():
        last = time.perf_counter()
        while not stop.is_set():
            time.sleep(0.002)
            now = time.perf_counter()
            gaps.append(now - last)
            last = now

    t = threading.Thread(target=tick, daemon=True)
    t.start()
    try:
        site = sm.load_in_child(sm.child_argv(vehicle=VEHICLE, check_folder=tmp_path / "big", check_start=START))
    finally:
        stop.set()
        t.join(2)
    assert site.width == site.height == 2000 and len(gaps) > 20
    assert max(gaps) < 0.020, sorted(gaps)[-5:]
