"""The offline L4 start check's run (docs/plans/2026-12-03-real-survey-map.md 2.7-4): the operating start --
``RealScanSource``, the layer's intake and ``RealSlamSource(mode="operating")`` -- on a synthetic survey record, against
the real-mode bridge's state machine (``BridgeCore``) behind a socket pair with slam_toolbox played by a script. No
ROS: the host clock is a counter the loop's ``sleep`` advances."""

from __future__ import annotations

import base64
import json
import socket
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
import yaml

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "tests" / "fixtures" / "survey"))
sys.path.insert(0, str(REPO / "tools"))
import make_survey as ms  # noqa: E402

from forklift_core.localization import slam_map  # noqa: E402
from forklift_core.localization import slam_real_link as rl  # noqa: E402
from forklift_core.localization.real_bridge_core import BridgeCore  # noqa: E402
from forklift_core.localization.start_reloc import base_from_rear  # noqa: E402

S = 1_000_000_000
MAP_ID = "a" * 64
# still 8 s from the first STATE ([survey start] at 0.5 s), then 4 s at 0.2 m/s and 2 s still; no marks
LEGS = [(8.0, 0.0), (4.0, 0.2), (2.0, 0.0)]
BUTTONS = {"mark_1": None, "mark_2": None, "mark_3": None, "survey_end": 13.0}


def room_grid(res=0.05) -> slam_map.Grid:
    """TEST ONLY: ``make_survey.ROOM`` drawn on a grid (walls and pillars occupied)."""
    (x0, x1), (y0, y1) = ms.ROOM["x"], ms.ROOM["y"]
    ox, oy = x0 - 0.5, y0 - 0.5
    w, h = int(round((x1 - x0 + 1.0) / res)), int(round((y1 - y0 + 1.0) / res))
    xs = ox + (np.arange(w) + 0.5) * res
    ys = oy + (np.arange(h) + 0.5) * res
    gx, gy = np.meshgrid(xs, ys)
    occ = np.zeros((h, w), bool)
    for edge in (x0, x1):
        occ |= (np.abs(gx - edge) <= res) & (gy >= y0 - res) & (gy <= y1 + res)
    for edge in (y0, y1):
        occ |= (np.abs(gy - edge) <= res) & (gx >= x0 - res) & (gx <= x1 + res)
    for px, py, r in ms.ROOM["pillars"]:
        occ |= np.abs(np.hypot(gx - px, gy - py) - r) <= res
    return slam_map.Grid(np.where(occ, 100, 0).astype(np.int8), (ox, oy, 0.0), res)


GRID = room_grid()


class FakeBridge:
    """``BridgeCore`` on the far end of a socket pair -- its ``io`` is this object; slam_toolbox is a script: an instance
    is ready ``ready_ticks`` ticks after it starts, each start scan that expects a /pose is answered at ``pose`` (map
    <- base_link) ``pose_ticks`` ticks later, the map with the first."""

    def __init__(self, sock, laser, *, host, pose, ready_ticks=50, pose_ticks=1, map_id=MAP_ID):
        self.sock, self.host, self.pose, self.ready_ticks = sock, host, tuple(pose), ready_ticks
        self.pose_ticks = pose_ticks
        sock.setblocking(False)
        self.core = BridgeCore(self, SimpleNamespace(map_id=map_id, grid=GRID), laser)
        self.buf, self.ready_in, self.poses, self.mapped, self.published = b"", None, [], False, []

    # the core's io
    def send(self, frame):
        self.sock.sendall(frame)

    def start_instance(self, k, pose):
        self.ready_in = [k, self.ready_ticks]

    def stop_instance(self, k):
        return True

    def publish(self, k, scan, stamp_ns):
        self.published.append(stamp_ns)
        if self.core.awaited["expect"]:
            self.poses.append([k, stamp_ns, self.pose_ticks])

    def now_ns(self):
        return self.host()

    def tick(self):
        try:
            while True:
                chunk = self.sock.recv(1 << 16)
                if not chunk:
                    break
                self.buf += chunk
        except BlockingIOError:
            pass
        while len(self.buf) >= 4:
            n = int.from_bytes(self.buf[:4], "big")
            if len(self.buf) < 4 + n:
                break
            body, self.buf = self.buf[4:4 + n], self.buf[4 + n:]
            self.core.on_frame(rl.decode(body))
        if self.ready_in is not None:
            self.ready_in[1] -= 1
            if self.ready_in[1] <= 0:
                k, self.ready_in = self.ready_in[0], None
                self.core.on_instance_ready(k)
        for p in self.poses:
            p[2] -= 1
        due = [p for p in self.poses if p[2] <= 0]
        self.poses = [p for p in self.poses if p[2] > 0]
        for k, stamp, _ in due:
            self.core.on_pose(k, stamp, self.pose)
            if not self.mapped:
                self.mapped = True
                self.core.on_map(k, GRID)
        self.core.tick()


@pytest.fixture(scope="module")
def settings():
    import make_record as mr
    import real_survey_build as rsb

    return rsb.load_settings(ms.VEHICLE, mr.LIDAR_YAML)


def layer_cfg(lidar):
    from forklift_core.live.real_run import real_layer_cfg

    return real_layer_cfg(yaml.safe_load((REPO / "config/real/obstacle_layer_real.yaml").read_text()), lidar)


def record(tmp_path, settings, *, legs=LEGS, buttons=BUTTONS, edit=None):
    """The synthetic survey in ``ms.ROOM`` (360 beams from the lidar mount); ``edit(j, first_ns, head, ranges)``:
    TEST ONLY, change scan ``j``'s frame (its head dict and ranges array, in place)."""
    m = settings.lidar_cfg.mount
    path = tmp_path / "survey.jsonl"
    made = ms.write_survey(path, legs=legs, buttons=buttons, room=ms.ROOM, beams=360, scan_lead_s=1.5,
                           mount=(float(m[0]), float(m[1]), float(m[-1])))
    if edit is not None:
        from forklift_core.sensors.scan_feed import _LEN, MAGIC

        rows = [json.loads(line) for line in path.read_text().splitlines()]
        j = 0
        for row in rows:
            if row.get("t") != "survey_scan":
                continue
            data = base64.b64decode(row["frame"])
            (hlen,) = _LEN.unpack_from(data, len(MAGIC))
            start = len(MAGIC) + _LEN.size
            head = json.loads(data[start:start + hlen])
            ranges = np.frombuffer(data[start + hlen:start + hlen + 4 * head["n"]], "<f4").copy()
            rest = data[start + hlen + 4 * head["n"]:]
            if edit(j, made["firsts"][j], head, ranges):
                raw = json.dumps(head).encode()
                row["frame"] = base64.b64encode(MAGIC + _LEN.pack(len(raw)) + raw + ranges.tobytes() + rest).decode()
            j += 1
        path.write_text("".join(json.dumps(r) + "\n" for r in rows))
    return path, made


def run(path, settings, *, pose_err=(0.0, 0.0, 0.0), ready_ticks=100, pose_ticks=1, lidar=None, map_id=MAP_ID,
        pre=True):
    from forklift_core.live import survey_l4

    lidar = settings.lidar_cfg if lidar is None else lidar
    clock = [7_000 * S]  # this host's clock: another boot than the record's
    a, b = socket.socketpair(socket.AF_UNIX, socket.SOCK_STREAM)
    start = base_from_rear((0.0, 0.0, 0.0), settings.rear_offset_m)
    pose = (start[0] + pose_err[0], start[1] + pose_err[1], start[2] + pose_err[2])
    bridge = FakeBridge(b, settings.laser_xyz_yaw, host=lambda: clock[0], pose=pose, ready_ticks=ready_ticks,
                        pose_ticks=pose_ticks)
    inputs = survey_l4.l4_inputs(path, vehicle=settings.vehicle, params=settings.params, lidar_cfg=lidar,
                                 layer_cfg=layer_cfg(lidar))
    first = survey_l4.precheck(inputs) if pre else None
    if first is not None:
        a.close(), b.close()
        return first, bridge
    out = survey_l4.run(inputs, a, map_id=map_id, start_rear=(0.0, 0.0, 0.0), rear_offset_m=settings.rear_offset_m,
                        base_from_laser=settings.laser_xyz_yaw, host=lambda: clock[0],
                        sleep=lambda s: clock.__setitem__(0, clock[0] + int(s * 1e9)), on_tick=bridge.tick)
    a.close(), b.close()
    return out, bridge


def test_a_still_start_on_the_map_passes(tmp_path, settings):
    path, made = record(tmp_path, settings)
    out, bridge = run(path, settings)
    assert out["verdict"] == "pass", out
    assert out["map_id"] == MAP_ID
    sent = out["sent"]
    assert len(sent) == 7
    lo, hi = out["scene"]["lo_ns"], out["scene"]["hi_ns"]
    assert lo == made["buttons"]["survey_start"]
    assert all(s["flo_ns"] >= lo and s["last_ns"] <= hi for s in sent)
    # the clock held at lo for the rest of the bridge's bring-up (100 ticks of 20 ms, 1 s of it the pre-roll)
    assert out["held_ns"] >= 900_000_000
    assert [r["status"] for r in out["replies"]] == ["processed", "skipped", "skipped", "skipped", "processed",
                                                       "processed", "processed"]
    assert out["map_from_base"] is not None
    assert np.allclose(out["map_from_base"][:2], base_from_rear((0.0, 0.0, 0.0), settings.rear_offset_m)[:2],
                       atol=1e-6)


def test_a_start_off_the_map_is_not_localized(tmp_path, settings):
    path, _ = record(tmp_path, settings)
    out, _ = run(path, settings, pose_err=(0.6, 0.0, 0.0))
    assert out["verdict"] == "fail" and out["reason"] == "not_localized", out


def test_a_bridge_that_never_comes_up_fails_on_the_deadline(tmp_path, settings):
    path, _ = record(tmp_path, settings)
    out, _ = run(path, settings, ready_ticks=10 ** 6)
    assert out["verdict"] == "fail" and "no end state within" in out["reason"], out


def test_a_start_scan_past_the_scene_is_unjudged(tmp_path, settings):
    # the truck moves 2.1 s after [survey start]: the scene holds enough scans for the pre-check, but the seven start
    # scans, slam_toolbox taking 0.2 s per /pose, run past the first motion
    path, _ = record(tmp_path, settings, legs=[(2.6, 0.0), (4.0, 0.2), (6.0, 0.0)])
    out, _ = run(path, settings, pose_ticks=10)
    assert out["verdict"] == "unjudged" and out["reason"] == "start_scans_outside_scene", out


def test_a_record_with_no_measured_bound_is_unjudged_before_the_bridge(tmp_path, settings):
    import dataclasses

    path, _ = record(tmp_path, settings)
    out, bridge = run(path, settings, lidar=dataclasses.replace(settings.lidar_cfg, mount_measured=False))
    assert out["verdict"] == "unjudged" and out["reason"] == "too_few_scene_scans", out
    assert bridge.core.session is None  # no bridge was asked


def _producer_from(first_ns):
    def edit(j, first, head, ranges):
        if first >= first_ns:
            head["gen"] = int(head["gen"]) + 1
            return True
        return False
    return edit


def test_a_producer_change_after_the_first_start_scan_fails(tmp_path, settings):
    t0 = ms.T0
    # the start's scans are sent from about 0.5 s (the scene's start) on the record clock
    path, _ = record(tmp_path, settings, edit=_producer_from(t0 + int(0.95 * S)))
    out, _ = run(path, settings)
    assert out["verdict"] == "fail" and out["reason"] == "start_check_generation_changed", out


def test_a_producer_change_before_the_first_start_scan_passes_on_the_new_one(tmp_path, settings):
    path, _ = record(tmp_path, settings, edit=_producer_from(ms.T0 + int(0.2 * S)))
    out, _ = run(path, settings)
    assert out["verdict"] == "pass", out


def test_one_scan_with_too_few_valid_beams_is_dropped_alone(tmp_path, settings):
    hit = []

    def edit(j, first, head, ranges):
        if not hit and first >= ms.T0 + int(0.8 * S):
            hit.append(first)
            ranges[: int(len(ranges) * 0.7)] = 0.0  # a no-return code: not a valid beam
            return True
        return False

    path, _ = record(tmp_path, settings, edit=edit)
    out, _ = run(path, settings)
    assert out["verdict"] == "pass", out
    assert out["counts"]["layer"].get("too_few_valid_beams") == 1
    assert all(s["flo_ns"] > hit[0] + 50_000_000 or s["flo_ns"] < hit[0] - 50_000_000 for s in out["sent"])


def test_a_source_fatal_fails_even_if_ready_comes_later(tmp_path, settings):
    def edit(j, first, head, ranges):
        if ms.T0 + int(1.2 * S) <= first < ms.T0 + int(1.3 * S):
            head["synthetic"] = True
            return True
        return False

    path, _ = record(tmp_path, settings, edit=edit)
    out, bridge = run(path, settings, pre=False)  # the run's own look (the pre-check would stop it first)
    assert out["verdict"] == "fail" and out["reason"] == "scan_synthetic", out
    assert out["sent"]  # the start check was under way


def test_a_synthetic_frame_fails_the_pre_check(tmp_path, settings):
    """Plan 2.7-4 (Codex C3 round 7 P2): a source that stops on the synthetic mark is a fail, never hidden as too few
    scans."""
    from forklift_core.live import survey_l4

    def edit(j, first, head, ranges):
        if ms.T0 + int(1.0 * S) <= first < ms.T0 + int(1.1 * S):  # inside the input window
            head["synthetic"] = True
            return True
        return False

    path, _ = record(tmp_path, settings, edit=edit)
    inputs = survey_l4.l4_inputs(path, vehicle=settings.vehicle, params=settings.params, lidar_cfg=settings.lidar_cfg,
                                 layer_cfg=layer_cfg(settings.lidar_cfg))
    pre = survey_l4.precheck(inputs)
    assert pre is not None and pre["verdict"] == "fail" and pre["reason"] == "scan_synthetic", pre
