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
    <- base_link) ``pose_ticks`` ticks later, the map with the first. ``hold(index)``: TEST ONLY, true while the
    /pose of the ``index``-th published scan (1-based) is to wait."""

    def __init__(self, sock, laser, *, host, pose, ready_ticks=50, pose_ticks=1, map_id=MAP_ID):
        self.sock, self.host, self.pose, self.ready_ticks = sock, host, tuple(pose), ready_ticks
        self.pose_ticks = pose_ticks
        sock.setblocking(False)
        self.core = BridgeCore(self, SimpleNamespace(map_id=map_id, grid=GRID), laser)
        self.buf, self.ready_in, self.poses, self.mapped, self.published = b"", None, [], False, []
        self.hold = None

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
            self.poses.append([k, stamp_ns, self.pose_ticks, len(self.published)])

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
        due = [p for p in self.poses if p[2] <= 0 and not (self.hold is not None and self.hold(p[3]))]
        self.poses = [p for p in self.poses if p not in due]
        for k, stamp, _, _ in due:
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
        pre=True, tick=None, busy_ns=0, host_step_ns=0):
    """``tick(bridge)``: TEST ONLY, in place of the bridge's own tick (it calls it); ``busy_ns``: each tick's work,
    added to this host's clock after it; ``host_step_ns``: how far this host's clock moves at every read of it. The
    loop's ``sleep`` refuses a negative time as ``time.sleep`` does."""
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
    def host():
        clock[0] += host_step_ns
        return clock[0]

    def sleep(s):
        if s < 0:
            raise ValueError("sleep length must be non-negative")
        clock[0] += int(s * 1e9)

    out = survey_l4.run(inputs, a, map_id=map_id, start_rear=(0.0, 0.0, 0.0), rear_offset_m=settings.rear_offset_m,
                        base_from_laser=settings.laser_xyz_yaw, host=host, sleep=sleep,
                        on_tick=lambda: (bridge.tick() if tick is None else tick(bridge),
                                         clock.__setitem__(0, clock[0] + busy_ns)))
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
    # the bridge's own words (its endpoint fractions) are kept: a field failure says why (ws1 job 24059)
    assert out["start_reason"].startswith("slam_not_localized: endpoint fractions ["), out["start_reason"]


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
    """Plan 2.2-8: a LiDAR config with no usable first-beam bound (before 7a-3) qualifies no frame for the layer, so
    no scene scan is eligible -- unjudged, a practice survey, before any bridge is asked."""
    import dataclasses

    path, _ = record(tmp_path, settings)
    lidar = dataclasses.replace(settings.lidar_cfg, first_beam_err_s=None)
    assert not lidar.bound_usable
    out, bridge = run(path, settings, lidar=lidar)
    assert out["verdict"] == "unjudged" and out["reason"] == "too_few_scene_scans", out
    assert out["eligible"] == 0 and out["counts"]["source"].get("layer_no_time_bound", 0) > 0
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


def _capture(monkeypatch, name):
    """TEST ONLY: the instances ``survey_l4`` makes of its class ``name``."""
    from forklift_core.live import survey_l4

    made, base = [], getattr(survey_l4, name)

    class Captured(base):
        def __init__(self, *a, **kw):
            super().__init__(*a, **kw)
            made.append(self)

    monkeypatch.setattr(survey_l4, name, Captured)
    return made


def _synthetic(data: bytes) -> bytes:
    from forklift_core.sensors.scan_feed import _LEN, MAGIC

    (hlen,) = _LEN.unpack_from(data, len(MAGIC))
    start = len(MAGIC) + _LEN.size
    head = json.loads(data[start:start + hlen])
    head["synthetic"] = True
    raw = json.dumps(head).encode()
    return MAGIC + _LEN.pack(len(raw)) + raw + data[start + hlen:]


def test_a_source_fatal_fails_even_if_ready_comes_later(tmp_path, settings, monkeypatch):
    """Plan 2.7-4: the bridge sends ``ready`` and, before the loop reads it, the next datagram is a synthetic one: the
    source's own end is looked at first -- fail, the ready waiting on the socket never counted."""
    socks = _capture(monkeypatch, "RecordSocket")
    clocks = _capture(monkeypatch, "RecordClock")
    path, _ = record(tmp_path, settings)
    done = []

    def tick(bridge):
        bridge.tick()
        if not done and bridge.core.cur is not None and bridge.core.cur["phase"] == "ready":
            done.append(True)  # ready is on its way: the next datagram the source reads is a synthetic one
            sock = socks[0]
            ns, data = sock._q.popleft()
            sock._q.appendleft((min(ns, clocks[0]()), _synthetic(data)))

    out, bridge = run(path, settings, pre=False, tick=tick)
    assert done and bridge.core.cur["phase"] == "ready"
    assert out["verdict"] == "fail" and out["reason"] == "scan_synthetic", out
    assert len(out["sent"]) == 7


def test_input_left_at_the_end_point_is_unjudged_even_with_ready_in_the_same_tick(tmp_path, settings, monkeypatch):
    """Codex C3a round 1 P1: the record ends with input the source has not read (it reads 8 a call) and the start's
    ``ready`` is read in that very tick -- the input-left verdict comes first."""
    from forklift_core.live import survey_l4

    clocks = _capture(monkeypatch, "RecordClock")

    class Unread(survey_l4.RecordSocket):
        @property
        def exhausted(self):  # TEST ONLY: as if a backlog were still waiting at the end point
            return False

    monkeypatch.setattr(survey_l4, "RecordSocket", Unread)
    path, made = record(tmp_path, settings, buttons={**BUTTONS, "survey_end": 4.0})
    end = made["buttons"]["survey_end"]

    def tick(bridge):
        # the seventh /pose waits until the next tick is the end point's: ready is read there
        bridge.hold = lambda index: index >= 7 and clocks[0]() + survey_l4.TICK_NS < end
        bridge.tick()

    out, bridge = run(path, settings, pre=False, tick=tick)
    assert out["start_state"] == "ready"  # read in the end point's tick
    assert out["verdict"] == "unjudged" and out["reason"] == "input_left", out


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


def test_processing_time_does_not_stretch_the_tick(tmp_path, settings):
    """Codex C3a round 1 P2: the loop keeps the operating loop's absolute tick times -- 7 ms of work in each tick does
    not add to its 20 ms, so the seven start scans of a short scene stay inside it."""
    path, _ = record(tmp_path, settings, legs=[(2.6, 0.0), (4.0, 0.2), (6.0, 0.0)])
    out, _ = run(path, settings, busy_ns=7_000_000)
    assert out["verdict"] == "pass", out


def test_a_clock_read_past_the_boundary_does_not_sleep_a_negative_time(tmp_path, settings):
    """Codex C3a round 2 P2: the host clock moves between the read that places the next tick and the read before the
    sleep (here 3 ms at every read, with 13 ms of work): the loop does not sleep then, as the operating loop does."""
    path, _ = record(tmp_path, settings)
    out, _ = run(path, settings, busy_ns=13_000_000, host_step_ns=3_000_000)
    assert out["verdict"] in ("pass", "unjudged", "fail"), out


# --- the build's `l4` command (tools/real_survey_build.py) -------------------------------------------------------------
def _cli_parts(tmp_path, settings, **kw):
    import make_record as mr

    path, made = record(tmp_path, settings, **kw)
    bundle = tmp_path / "bundle"
    bundle.mkdir()
    (bundle / "manifest.json").write_text(json.dumps({"map_id": MAP_ID, "files": {}}))
    site = tmp_path / "site_record.yaml"
    site.write_text(ms.ROOM_SITE)
    args = ["l4", "--record", str(path), "--site-record", str(site), "--bundle", str(bundle), "--layer",
            str(REPO / "config/real/obstacle_layer_real.yaml"), "--vehicle", str(ms.VEHICLE), "--lidar",
            str(mr.LIDAR_YAML)]
    return args, tmp_path / "l4.json"


def test_the_l4_command_pre_check_alone_goes_on_without_a_file(tmp_path, settings, capsys):
    import real_survey_build as rsb

    args, out = _cli_parts(tmp_path, settings)
    assert rsb.main([*args, "--out", str(out)]) == 0
    assert not out.exists() and json.loads(capsys.readouterr().out.splitlines()[-1]) == {"ok": True, "precheck": "go"}


def test_the_l4_command_writes_a_pre_check_verdict_with_its_map(tmp_path, settings):
    import real_survey_build as rsb

    # the truck moves 1.5 s after [survey start]: no 2 s start still, so no scene
    args, out = _cli_parts(tmp_path, settings, legs=[(2.0, 0.0), (4.0, 0.2), (6.0, 0.0)])
    assert rsb.main([*args, "--out", str(out)]) == 1
    block = json.loads(out.read_text())
    assert block["verdict"] == "unjudged" and block["reason"] == "no_scene" and block["map_id"] == MAP_ID
    assert rsb.main([*args, "--out", str(out)]) == 2  # never replaced


def test_the_l4_command_without_a_bridge_is_an_environment_failure(tmp_path, settings):
    import real_survey_build as rsb

    args, out = _cli_parts(tmp_path, settings)
    assert rsb.main([*args, "--out", str(out), "--socket", str(tmp_path / "none.sock"), "--wait-s", "0.2"]) == 3
    assert not out.exists()


def test_the_l4_command_runs_the_check_against_a_bridge_on_its_socket(tmp_path, settings):
    """The whole command on a real Unix socket and this host's clock: the fake bridge ticks every 20 ms in a thread
    (about 4 s)."""
    import threading
    import time

    import real_survey_build as rsb

    args, out = _cli_parts(tmp_path, settings)
    path = tmp_path / "slam.sock"
    server = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    server.bind(str(path))
    server.listen(1)
    start = base_from_rear((0.0, 0.0, 0.0), settings.rear_offset_m)
    stop = threading.Event()

    def serve():
        conn, _ = server.accept()
        bridge = FakeBridge(conn, settings.laser_xyz_yaw, host=time.monotonic_ns, pose=start, ready_ticks=25)
        while not stop.is_set():
            bridge.tick()
            time.sleep(0.02)
        conn.close()

    th = threading.Thread(target=serve, daemon=True)
    th.start()
    try:
        rc = rsb.main([*args, "--out", str(out), "--socket", str(path), "--image", "sha256:img"])
    finally:
        stop.set()
        th.join(2.0)
        server.close()
    block = json.loads(out.read_text())
    assert rc == 0 and block["verdict"] == "pass", block
    assert block["map_id"] == MAP_ID and block["image"] == "sha256:img" and len(block["sent"]) == 7
    assert block["start_rear"] == [0.0, 0.0, 0.0]


def test_the_l4_check_hashes_the_bytes_it_replays(tmp_path, settings, monkeypatch):
    """Codex C3a round 4 P1: the record is copied once; a record replaced after that is neither hashed nor replayed
    (here the replacement drops every row after the header: the copy still gives its verdict)."""
    import hashlib

    import real_survey_build as rsb

    from forklift_core.live import survey_l4

    args, out = _cli_parts(tmp_path, settings, legs=[(2.0, 0.0), (4.0, 0.2), (6.0, 0.0)])
    path = Path(args[args.index("--record") + 1])
    before = hashlib.sha256(path.read_bytes()).hexdigest()
    inner, seen = survey_l4.l4_inputs, []

    def swap(record, **kw):
        seen.append(Path(record))
        path.write_text(path.read_text().splitlines()[0] + "\n")  # the folder's record replaced meanwhile
        return inner(record, **kw)

    monkeypatch.setattr(survey_l4, "l4_inputs", swap)
    assert rsb.main([*args, "--out", str(out)]) == 1
    block = json.loads(out.read_text())
    assert seen and seen[0] != path and block["record_sha256"] == before and block["reason"] == "no_scene"
    assert block["lidar_sha256"] == settings.lidar_sha256 and block["calibration_id"] == settings.calibration_id


def test_the_l4_check_records_the_code_hash_only_when_the_bridge_and_client_agree(tmp_path, settings, monkeypatch):
    """Codex C3a round 14 P1: the runner's hash taken before the bridge started must equal the check's own at its start
    and end; a hash taken before an update (here: another value) records none."""
    import real_survey_build as rsb

    args, out = _cli_parts(tmp_path, settings)
    now = rsb.code_sha256()
    monkeypatch.setattr(rsb, "_l4_check", lambda **kw: {"verdict": "pass", "code_sha256": now})
    block = rsb.l4_check(record=Path(args[args.index("--record") + 1]), site_record=None, bundle=None, layer=None,
                         settings=settings, socket_path=tmp_path / "s", code_before=rsb.code_sha256())
    assert block["code_sha256"] == rsb.code_sha256()
    block = rsb.l4_check(record=Path(args[args.index("--record") + 1]), site_record=None, bundle=None, layer=None,
                         settings=settings, socket_path=tmp_path / "s", code_before="0" * 64)
    assert block["code_sha256"] is None
    # Codex C3a round 15: a different hash in the middle of the run (changed and changed back) records none either
    monkeypatch.setattr(rsb, "_l4_check", lambda **kw: {"verdict": "pass", "code_sha256": "1" * 64})
    block = rsb.l4_check(record=Path(args[args.index("--record") + 1]), site_record=None, bundle=None, layer=None,
                         settings=settings, socket_path=tmp_path / "s", code_before=rsb.code_sha256())
    assert block["code_sha256"] is None


def test_l4_judges_an_empty_scan_by_the_operating_layers_own_rule():
    """Codex 5a impl r1 P2-3: with limit_m 0.04 m a plain 1.0 m return gives the grid no evidence (the operating layer's
    ``empty_scan``) and is not offered; a near return under the same limit is evidence and goes on."""
    import collections
    import math

    from forklift_core.live import survey_l4
    from forklift_core.live.real_layer import RealScan, _checked_sensors, evidence_config

    root = Path(__file__).resolve().parents[3]
    layer = yaml.safe_load((root / "config/real/obstacle_layer_real.yaml").read_text())
    from forklift_core.live.real_run import _layer_sensors

    sensors = _checked_sensors(_layer_sensors(layer))
    n = 360
    angles = np.linspace(-math.pi, math.pi, n, endpoint=False)

    def scan(r):
        return RealScan("lidar", 1.0, 1.1, angles, np.full(n, r), np.ones(n, bool), np.zeros(n, bool), np.full(n, 0.04))

    offered = []
    source = SimpleNamespace(offer_for=offered.append)
    gate = SimpleNamespace(layer_last_s=None)
    counts: collections.Counter = collections.Counter()
    far, near = scan(1.0), scan(-np.inf)
    survey_l4._deliver(source, gate, [far, near], sensors, counts, evidence_config(layer))  # noqa: SLF001
    assert counts == {"empty_scan": 1} and offered == [near]
