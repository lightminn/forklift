"""The operating unlock U2a (docs/plans/2026-11-26-real-operating-assembly.md 2.2-2.3): the real scan source on a
datagram socket -- the adapter's frames judged in receipt order, a receive gap and its end, a socket error, a synthetic
frame, the per-call caps, SLAM told each generation before an offer and offered only what the layer took -- the IMU's
operating start judged against the watch, and the operating layer file from lidar.yaml."""

import base64
import dataclasses
import json
import socket
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

from forklift_core.live import real_sources as rs
from forklift_core.sensors.scan_feed import decode_frame

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "tests" / "fixtures" / "replay"))
import make_record as mr  # noqa: E402

MS = 1_000_000


@pytest.fixture(scope="module")
def frames(tmp_path_factory):
    """(receipt ns, frame bytes) of a recorded adapter stream (v2 frames, SDK times, facts the test bound applies to)."""
    path = tmp_path_factory.mktemp("rec") / "obs.jsonl"
    mr.write_record(path, seconds=4.0, imu=False)
    out = []
    for line in path.read_text().splitlines():
        row = json.loads(line)
        if row.get("t") == "scan":
            out.append((int(row["host_recv_ns"]), base64.b64decode(row["frame"])))
    assert len(out) > 20
    return out


class Slam:
    def __init__(self):
        self.log = []

    def generation(self, gen):
        self.log.append(("gen", gen))

    def offer(self, s):
        self.log.append(("offer", s.gen, s.key))


class Clock:
    def __init__(self, ns=0):
        self.ns = ns

    def __call__(self):
        return self.ns


_OPEN: list = []


def pair():
    a, b = socket.socketpair(socket.AF_UNIX, socket.SOCK_DGRAM)
    b.setblocking(False)
    _OPEN.extend((a, b))
    return a, b


@pytest.fixture(autouse=True)
def _close_sockets():
    yield
    while _OPEN:
        _OPEN.pop().close()  # every test's pair closed (ws1 runs with -W error: no ResourceWarning)


def source(sock, clock, slam=None):
    return rs.RealScanSource(sock, mr.lidar_config(), 0, slam=slam, clock=clock)


def test_the_recorded_stream_is_delivered_and_slam_takes_what_the_layer_takes(frames):
    tx, rx = pair()
    clock, slam = Clock(), Slam()
    src = source(rx, clock, slam)
    delivered = 0
    for recv, data in frames:
        tx.send(data)
        clock.ns = recv
        assert src.scan_source_events(recv) == []
        out = src.scans(recv)
        delivered += len(out)
        for layer in out:
            src.offer_for(layer)  # the run's branch after the layer accepted it
            src.offer_for(layer)  # a second call offers nothing (each scan once)
    assert delivered > 0 and src.fatal is None
    offers = [e for e in slam.log if e[0] == "offer"]
    assert len(offers) == delivered  # only what the layer took, each once
    # every offer's generation was told before it
    told = None
    for e in slam.log:
        if e[0] == "gen":
            told = e[1]
        else:
            assert e[1] == told


def test_a_quiet_gap_is_lost_then_connected(frames):
    tx, rx = pair()
    clock = Clock()
    src = source(rx, clock, Slam())
    recv, data = frames[0]
    tx.send(data)
    clock.ns = recv
    src.scans(recv)
    gen0 = src.feed.generation
    quiet = recv + rs.SCAN_GAP_NS + MS
    clock.ns = quiet
    assert src.scan_source_events(quiet) == [("lost", "lidar")] and src.feed.generation == gen0 + 1
    tx.send(frames[1][1])
    clock.ns = quiet + MS
    assert src.scan_source_events(quiet + MS) == [("connected", "lidar")]


def test_the_same_lidar_silent_for_less_than_the_end_is_no_gap(frames):
    """Lead 2026-12-17 (row 2): the layer stands the truck from 0.35 s on; the source calls the lidar lost at 1.0 s."""
    tx, rx = pair()
    clock = Clock()
    src = source(rx, clock, Slam())
    tx.send(frames[0][1])
    clock.ns = frames[0][0]
    src.scans(clock.ns)
    gen0 = src.feed.generation
    clock.ns = frames[0][0] + 950 * MS
    assert src.scan_source_events(clock.ns) == [] and src.feed.generation == gen0
    tx.send(frames[1][1])
    clock.ns += MS
    assert src.scan_source_events(clock.ns) == [] and src.counts["receive_gaps"] == 0
    clock.ns += 1001 * MS
    assert src.scan_source_events(clock.ns)[0] == ("lost", "lidar")


def test_a_gap_ended_on_the_read_that_ends_it_is_still_opened(frames):
    tx, rx = pair()
    clock = Clock()
    src = source(rx, clock)
    tx.send(frames[0][1])
    clock.ns = frames[0][0]
    src.scans(clock.ns)
    tx.send(frames[1][1])
    clock.ns = frames[0][0] + rs.SCAN_GAP_NS + 5 * MS  # no quiet call saw the gap
    assert src.scan_source_events(clock.ns) == [("lost", "lidar"), ("connected", "lidar")]
    assert src.counts["receive_gaps"] == 1


def test_a_scan_the_layer_refused_never_reaches_slam(frames):
    tx, rx = pair()
    clock, slam = Clock(), Slam()
    src = source(rx, clock, slam)
    out, i = [], 0
    while not out:  # the feed's first scans establish its reference before any is delivered
        recv, data = frames[i]
        tx.send(data)
        clock.ns = recv
        out = src.scans(recv)
        i += 1
    # the layer refused it: offer_for is never called; the next call forgets it
    tx.send(frames[i][1])
    clock.ns = frames[i][0]
    src.scans(clock.ns)
    src.offer_for(out[0])  # too late: no longer pending
    assert [e for e in slam.log if e[0] == "offer"] == []


def test_a_gap_inside_one_read_drops_the_scans_before_it(frames):
    """Codex U2a round 1 P2-1: one call reads a scan, then a scan past a gap -- the layer sees lost, connected and the
    later scan only; SLAM is never told the older generation after the gap's."""
    class Seq(Clock):
        queue: list = []

        def __call__(self):
            return self.queue.pop(0) if self.queue else self.ns

    tx, rx = pair()
    slam, clock = Slam(), Seq()
    src = source(rx, clock, slam)
    i = 0
    while src.counts["delivered"] == 0:  # warm the feed one frame per call
        tx.send(frames[i][1])
        clock.ns = frames[i][0]
        src.scans(clock.ns)
        i += 1
    k = next(j for j in range(i + 1, len(frames)) if frames[j][0] - frames[i][0] > rs.SCAN_GAP_NS)
    tx.send(frames[i][1])
    tx.send(frames[k][1])
    clock.queue = [frames[i][0], frames[k][0]]
    now = clock.ns = frames[k][0]
    told = len(slam.log)
    # U3a: the gap's new feed generation is an evidence boundary too (Codex U3a round 1 P1)
    assert src.scan_source_events(now) == [("lost", "lidar"), ("boundary", "lidar"), ("connected", "lidar")]
    out = src.scans(now)
    assert src.counts["before_gap_dropped"] == 1 and src.counts["receive_gaps"] == 1 and len(out) <= 1
    gens = [e[1] for e in slam.log[told:] if e[0] == "gen"]
    # the dropped scan's (older) generation is never told: only the gap's and the later scan's
    assert gens and all(g[0] == src.feed.generation for g in gens)


def test_the_last_scans_of_a_call_reach_the_layer_and_slam(frames):
    tx, rx = pair()
    clock, slam = Clock(), Slam()
    src = source(rx, clock, slam)
    i = 0
    while src.counts["delivered"] == 0:  # warm the feed one frame per call
        tx.send(frames[i][1])
        clock.ns = frames[i][0]
        for layer in src.scans(clock.ns):
            src.offer_for(layer)
        i += 1
    before = len([e for e in slam.log if e[0] == "offer"])
    burst = frames[i:i + 6]
    for _recv, data in burst:
        tx.send(data)
    clock.ns = burst[-1][0]
    out = src.scans(clock.ns)
    assert len(out) == rs.SCANS_PER_CALL and src.counts["cut"] == len(burst) - rs.SCANS_PER_CALL
    # C14: the cut frames are not counted as delivered by their image and format
    assert sum(v for k, v in src.counts.items() if k.startswith("taken_source:")) == src.counts["delivered"]
    want = [decode_frame(data)[0]["scan_id"] for _recv, data in burst][-rs.SCANS_PER_CALL:]
    assert [src._pending[id(layer)].scan_id for layer in out] == want  # noqa: SLF001 -- the layer's four
    for layer in out:
        src.offer_for(layer)
    offers = [e for e in slam.log if e[0] == "offer"][before:]
    assert [e[2][2] for e in offers] == want  # SLAM's four: the same, the newest, in order


def test_one_call_delivers_one_generation(frames, monkeypatch):
    """Codex U2a round 2 P2-1: a read holding scans of a producer generation and then of a newer one delivers the newer
    one's only -- SLAM is never told the older generation after the newer, the layer never takes the older."""
    tx, rx = pair()
    clock, slam = Clock(), Slam()
    src = source(rx, clock, slam)
    i = 0
    while src.counts["delivered"] == 0:
        tx.send(frames[i][1])
        clock.ns = frames[i][0]
        for layer in src.scans(clock.ns):
            src.offer_for(layer)
        i += 1
    real = src.feed.judge
    switch_at = frames[i + 2][0]
    switched: set = set()

    def judge(data, recv):
        scan, why = real(data, recv)
        if scan is not None and recv >= switch_at:
            scan = dataclasses.replace(scan, producer_gen=(scan.producer_gen or 0) + 1)  # a new producer
            switched.add(scan.producer_gen)
        return scan, why

    monkeypatch.setattr(src.feed, "judge", judge)
    burst = frames[i:i + 4]
    stamps = iter(r for r, _ in burst)
    clock_ns = clock.ns
    monkeypatch.setattr(src, "clock", lambda: next(stamps, clock_ns))
    for _recv, data in burst:
        tx.send(data)
    told = len(slam.log)
    out = src.scans(burst[-1][0])
    for layer in out:
        src.offer_for(layer)
    gens = [e[1] for e in slam.log[told:] if e[0] == "gen"]
    offers = [e for e in slam.log[told:] if e[0] == "offer"]
    ids = [decode_frame(data)[0]["scan_id"] for _r, data in burst]
    # U3a: the producer change is an evidence boundary -- the older scans of the read are dropped there
    assert src.counts["before_boundary_dropped"] == 2 and len(out) == 2
    assert src.scan_source_events(burst[-1][0]) == [("boundary", "lidar")] and src.counts["boundaries"] == 1
    assert src.last_boundary == "generation_changed"
    assert [e[2][2] for e in offers] == ids[2:]  # exactly the newer generation's two scans
    assert gens and all(g[1] in switched for g in gens) and all(e[1][1] in switched for e in offers)


def test_a_newer_generation_the_layer_cannot_take_still_drops_the_older(frames, monkeypatch):
    """Codex U2a round 3 P3: the newer generation's scan has no layer scan (no bound): nothing of the older goes."""
    from forklift_core.sensors import lidar_cfg

    tx, rx = pair()
    clock, slam = Clock(), Slam()
    src = source(rx, clock, slam)
    i = 0
    while src.counts["delivered"] == 0:
        tx.send(frames[i][1])
        clock.ns = frames[i][0]
        for layer in src.scans(clock.ns):
            src.offer_for(layer)
        i += 1
    real, real_layer = src.feed.judge, lidar_cfg.to_layer_scan
    switch_at = frames[i + 2][0]
    switched: set = set()

    def judge(data, recv):
        scan, why = real(data, recv)
        if scan is not None and recv >= switch_at:
            scan = dataclasses.replace(scan, producer_gen=(scan.producer_gen or 0) + 1)
            switched.add(scan.producer_gen)
        return scan, why

    def to_layer(scan, *a, **kw):
        return (None, "no_bound") if scan.producer_gen in switched else real_layer(scan, *a, **kw)

    monkeypatch.setattr(src.feed, "judge", judge)
    monkeypatch.setattr(lidar_cfg, "to_layer_scan", to_layer)
    burst = frames[i:i + 4]
    stamps = iter(r for r, _ in burst)
    monkeypatch.setattr(src, "clock", lambda: next(stamps, burst[-1][0]))
    for _recv, data in burst:
        tx.send(data)
    told = len(slam.log)
    out = src.scans(burst[-1][0])
    assert out == [] and src.counts["before_boundary_dropped"] == 2 and src.counts["boundaries"] == 3
    assert src.last_boundary.startswith("qualification:") and src.last_refusal == "frame:no_bound"
    assert [e for e in slam.log[told:] if e[0] == "offer"] == []
    # SLAM is still told the newer generation (the older one's pending replies are void -- Codex U2a round 4 P3)
    gens = [e[1] for e in slam.log[told:] if e[0] == "gen"]
    assert gens and gens[-1][1] in switched and all(g[1] in switched for g in gens)
    assert gens[-1][0] == src.feed.generation  # each lost qualification opened a feed generation SLAM was told


def test_a_socket_error_ends_the_run():
    clock = Clock(10)

    class Broken:
        def recv(self, n):
            raise ConnectionResetError("gone")

        def close(self):
            pass

    slam = Slam()
    src = source(Broken(), clock, slam)
    src.scans(10)
    assert src.fatal == "scan_socket_error" and slam.log and slam.log[-1][0] == "gen"


def test_a_synthetic_frame_ends_the_run(frames, monkeypatch):
    tx, rx = pair()
    clock = Clock()
    src = source(rx, clock)
    real = src.feed.judge

    def judge(data, recv):
        scan, why = real(data, recv)
        if scan is not None:
            scan.meta["synthetic"] = True
        return scan, why

    monkeypatch.setattr(src.feed, "judge", judge)
    for recv, data in frames[:10]:
        tx.send(data)
        clock.ns = recv
        src.scans(recv)
        if src.fatal:
            break
    assert src.fatal == "scan_synthetic" and src.counts["synthetic"] == 1


def test_a_synthetic_frame_the_feed_refuses_still_ends_the_run(frames, monkeypatch):
    """Codex U2a round 1 P3: the feed's own count of synthetic heads, whatever its verdict."""
    tx, rx = pair()
    clock = Clock()
    src = source(rx, clock)

    def judge(data, recv):
        src.feed.synthetic_frames += 1
        return None, "bad_meta"

    monkeypatch.setattr(src.feed, "judge", judge)
    tx.send(frames[0][1])
    clock.ns = frames[0][0]
    assert src.scan_source_events(clock.ns) == [("lost", "lidar")]
    assert src.fatal == "scan_synthetic"


def test_reads_per_call_are_capped_and_the_rest_is_a_backlog(frames):
    tx, rx = pair()
    clock = Clock(frames[11][0])
    src = source(rx, clock)
    for _recv, data in frames[:12]:
        tx.send(data)
    first = src.scans(clock.ns)
    assert src.counts["read_capped"] == 1 and len(first) <= rs.SCANS_PER_CALL
    clock.ns += MS
    src.scans(clock.ns)
    assert src.counts["receive_gaps"] == 0  # a backlog is never a gap


def test_the_imu_start_is_judged_against_the_watch_with_the_opened_profile():
    class Device:
        def __init__(self, hz):
            self.hz, self.cb = hz, None

        def start(self, cb, on_lost=None):
            self.cb, self.on_lost = cb, on_lost

        def profile_info(self):
            return {"actual": {"accel_hz": self.hz}}

    cfg = mr.imu_config()
    dev = Device(200)
    src, fits, prof = rs.start_real_imu(cfg, dev, gap_max_s=0.05)
    assert fits is True and prof["actual"]["accel_hz"] == 200
    assert dev.on_lost == src.lost  # a removed device is the source's boundary at once
    _src, fits, _ = rs.start_real_imu(cfg, Device(5), gap_max_s=0.05)  # a fallback rate the watch cannot hold
    assert fits is False
    with pytest.raises(ValueError):
        rs.start_real_imu(mr.imu_config(measured=False, delay_bound_s=None), Device(200), gap_max_s=0.05)


@pytest.mark.parametrize("profile", [{}, {"actual": {}}, {"actual": {"accel_hz": None}}, {"actual": {"accel_hz": 0}},
                                     {"actual": {"accel_hz": True}}, {"requested": {"accel_hz": 200}},
                                     {"actual": {"accel_hz": float("inf")}}, {"actual": {"accel_hz": float("nan")}}])
def test_a_profile_that_does_not_say_its_opened_rate_never_fits(profile):
    dev = SimpleNamespace(start=lambda cb, on_lost=None: None, profile_info=lambda: profile)
    _src, fits, _ = rs.start_real_imu(mr.imu_config(), dev, gap_max_s=0.05)
    assert fits is False


def test_the_operating_layer_file_takes_the_lidar_mount_period_and_measured_flag(tmp_path):
    import yaml

    from forklift_core.live import real_run as rr

    layer = yaml.safe_load((REPO / "config/real/obstacle_layer_real.yaml").read_text())
    lidar = yaml.safe_load((REPO / "config/real/lidar.yaml").read_text())
    lidar["mount"].update(xyz=[0.3, 0.05, 0.25], yaw_deg=10.0, measured=True)
    lidar["timing"]["scan_period_s"] = 0.12
    p = tmp_path / "lidar.yaml"
    p.write_text(yaml.safe_dump(lidar))
    from forklift_core.sensors.lidar_cfg import load_lidar_config

    out = rr.real_layer_cfg(layer, load_lidar_config(p))
    assert out["bridge"]["scan_period_s"] == pytest.approx(0.12)
    (xy_yaw, _primary, info), = rr._layer_sensors(out).values()  # noqa: SLF001
    assert xy_yaw[0] == pytest.approx(0.3) and xy_yaw[1] == pytest.approx(0.05) and info == {"measured": True}
    # the HIL and replay layers stay unmeasured
    assert rr._layer_sensors(layer)["lidar"][2] == {"measured": False}  # noqa: SLF001


def test_real_sources_are_refused_on_a_hil_run():
    from forklift_core.live import real_run as rr
    from forklift_core.live.real_assembly import AssemblyRefused

    prep = SimpleNamespace(paths=SimpleNamespace(hil=True), replay=None)
    with pytest.raises(AssemblyRefused) as err:
        rr.make_real_sources(prep, None, None, scan_sock=None, slam_socket="/nonexistent")
    assert err.value.reasons == ["real_sources_on_hil"]


_PREP_LIDAR: list = []


def _prep(tmp_path, imu_watch=None):
    from forklift_core.live import real_run as rr

    return SimpleNamespace(paths=rr.RunPaths(s10a=REPO / "config/real/s10a.yaml", hil=False), replay=None,
                           lidar=mr.lidar_config(),
                           map_id="m" * 64, start_ns=0, start_known=False, cfg=SimpleNamespace(start_rear=(0.0, 0.0, 0.0)),
                           rear_offset_m=0.34, epoch=5, watches=SimpleNamespace(imu=imu_watch))


def test_make_real_sources_on_a_listening_bridge(tmp_path):
    """The REAL client throughout, the SLAM's scans the scan source's own branch (no layer branch), no depth, the
    IMU not built without a device, every part on the closers."""
    from forklift_core.live import real_run as rr
    from forklift_core.mcu_link.build_policy import Client

    path = tmp_path / "slam.sock"
    srv = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    srv.bind(str(path))
    srv.listen(1)
    tx, rx = pair()
    try:
        host = SimpleNamespace(state=None)
        prep = _prep(tmp_path)
        _PREP_LIDAR[:] = [prep.lidar]
        src = rr.make_real_sources(prep, host, SimpleNamespace(), scan_sock=rx, slam_socket=str(path))
        assert src.client is Client.REAL and src.slam.client is Client.REAL
        assert isinstance(src.scans, rs.RealScanSource) and src.scans.slam is src.slam
        assert src.slam_feed == src.scans.offer_for and src.scans.cfg is _PREP_LIDAR[0]
        assert src.imu is None and src.imu_qualified is False and src.depth is None
        assert src.slam.hil_gate is None
        # the hello carries base_link <- laser from the run's one LiDAR calibration (plan 2.3, U2b)
        assert src.slam.base_from_laser == rr.bridge_laser_xyz_yaw(prep.lidar, prep.rear_offset_m)
        for fn in src.closers:
            fn()
        with pytest.raises(OSError):
            rx.recv(1)  # the scan socket closed by the closers
    finally:
        srv.close()
        tx.close()


def test_an_unmeasured_imu_is_not_started_and_not_qualified(tmp_path):
    from forklift_core.live import real_run as rr

    path = tmp_path / "slam.sock"
    srv = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    srv.bind(str(path))
    srv.listen(1)
    started = []
    device = SimpleNamespace(start=lambda cb, on_lost=None: started.append(cb), stop=lambda: None,
                             profile_info=lambda: {})
    watch = SimpleNamespace(cfg=SimpleNamespace(gap_max_s=0.05))
    tx, rx = pair()
    try:
        src = rr.make_real_sources(_prep(tmp_path, watch), SimpleNamespace(state=None), SimpleNamespace(),
                                   scan_sock=rx, slam_socket=str(path), imu_device=device)
        assert src.imu is None and src.imu_qualified is False and started == []  # config/real/imu.yaml unmeasured
        for fn in src.closers:
            fn()
    finally:
        srv.close()
        tx.close()


def test_a_refused_bridge_refuses_the_sources_and_closes_the_scan_socket(tmp_path):
    from forklift_core.live import real_run as rr
    from forklift_core.live.real_assembly import AssemblyRefused

    tx, rx = pair()
    with pytest.raises(AssemblyRefused) as err:
        rr.make_real_sources(_prep(tmp_path), SimpleNamespace(state=None), SimpleNamespace(), scan_sock=rx,
                             slam_socket=str(tmp_path / "none.sock"))
    assert err.value.reasons[0].startswith("slam_bridge:")
    with pytest.raises(OSError):
        rx.recv(1)  # the call owns the scan socket: closed on its own refusal


def _measured_imu(tmp_path, monkeypatch, *, level_measured):
    """config/real/imu.yaml read as measured; the watch file with its level reference measured or not."""
    import yaml

    from forklift_core.live import real_run as rr
    from forklift_core.sensors import imu_source

    cfg = mr.imu_config()
    monkeypatch.setattr(imu_source, "imu_source_config_from", lambda raw: cfg)
    watch = yaml.safe_load((REPO / "config/real/safety_watch.yaml").read_text())
    watch["imu"]["provenance"]["measured"] = level_measured
    wp = tmp_path / "watch.yaml"
    wp.write_text(yaml.safe_dump(watch))
    from forklift_core.safety.real_watch import load_imu_config

    prep = _prep(tmp_path, SimpleNamespace(cfg=load_imu_config(wp)))
    prep.paths = rr.RunPaths(s10a=REPO / "config/real/s10a.yaml", hil=False, watch=wp)
    prep.hashes = {"watch": rr._sha(wp), "imu": rr._sha(prep.paths.imu_config)}  # noqa: SLF001 -- as prep hashed them
    return prep


def test_a_running_watch_other_than_the_judged_one_does_not_qualify(tmp_path, monkeypatch):
    """Codex U2a round 3 P2: the watch built from another read (A -> B -> A) is not the judged one."""
    import dataclasses as dc

    from forklift_core.live import real_run as rr

    prep = _measured_imu(tmp_path, monkeypatch, level_measured=True)
    prep.watches.imu = SimpleNamespace(cfg=dc.replace(prep.watches.imu.cfg, gap_max_s=0.09))
    started = []
    device = SimpleNamespace(start=lambda cb, on_lost=None: started.append(cb), stop=lambda: None,
                             profile_info=lambda: {"actual": {"accel_hz": 200}})
    _tx, rx = pair()
    src = rr.make_real_sources(prep, SimpleNamespace(state=None), SimpleNamespace(), scan_sock=rx,
                               slam_socket=_bridge(tmp_path), imu_device=device)
    assert src.imu is None and src.imu_qualified is False and started == []
    for fn in src.closers:
        fn()


def test_an_imu_judged_on_other_bytes_than_prep_hashed_is_not_started(tmp_path, monkeypatch):
    from forklift_core.live import real_run as rr

    for name in ("watch", "imu"):
        prep = _measured_imu(tmp_path, monkeypatch, level_measured=True)
        prep.hashes[name] = "0" * 64  # the file changed since prep read it
        started = []
        device = SimpleNamespace(start=lambda cb, on_lost=None: started.append(cb), stop=lambda: None,
                                 profile_info=lambda: {"actual": {"accel_hz": 200}})
        _tx, rx = pair()
        src = rr.make_real_sources(prep, SimpleNamespace(state=None), SimpleNamespace(), scan_sock=rx,
                                   slam_socket=_bridge(tmp_path / name), imu_device=device)
        assert src.imu is None and src.imu_qualified is False and started == [], name
        for fn in src.closers:
            fn()


def _bridge(tmp_path):
    tmp_path.mkdir(parents=True, exist_ok=True)
    path = tmp_path / "slam.sock"
    srv = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    srv.bind(str(path))
    srv.listen(1)
    _OPEN.append(srv)
    return str(path)


def test_an_imu_with_its_level_unmeasured_is_not_started(tmp_path, monkeypatch):
    from forklift_core.live import real_run as rr

    prep = _measured_imu(tmp_path, monkeypatch, level_measured=False)
    started = []
    device = SimpleNamespace(start=lambda cb, on_lost=None: started.append(cb), stop=lambda: None,
                             profile_info=lambda: {"actual": {"accel_hz": 200}})
    _tx, rx = pair()
    src = rr.make_real_sources(prep, SimpleNamespace(state=None), SimpleNamespace(), scan_sock=rx,
                               slam_socket=_bridge(tmp_path), imu_device=device)
    assert src.imu is None and src.imu_qualified is False and started == []
    for fn in src.closers:
        fn()


def test_a_qualified_imu_is_started_and_stopped_by_the_closers(tmp_path, monkeypatch):
    from forklift_core.live import real_run as rr

    prep = _measured_imu(tmp_path, monkeypatch, level_measured=True)
    log = []
    device = SimpleNamespace(start=lambda cb, on_lost=None: log.append("start"), stop=lambda: log.append("stop"),
                             profile_info=lambda: {"actual": {"accel_hz": 200}})
    _tx, rx = pair()
    src = rr.make_real_sources(prep, SimpleNamespace(state=None), SimpleNamespace(), scan_sock=rx,
                               slam_socket=_bridge(tmp_path), imu_device=device)
    assert src.imu is not None and src.imu_qualified is True and log == ["start"]
    for fn in reversed(src.closers):
        fn()
    assert log == ["start", "stop"]


def test_an_unfit_imu_whose_stop_fails_keeps_its_stop_on_the_closers(tmp_path, monkeypatch):
    from forklift_core.live import real_run as rr

    prep = _measured_imu(tmp_path, monkeypatch, level_measured=True)
    log, fail = [], [True]

    def stop():
        log.append("stop")
        if fail[0]:
            raise RuntimeError("busy")

    device = SimpleNamespace(start=lambda cb, on_lost=None: log.append("start"), stop=stop,
                             profile_info=lambda: {"actual": {"accel_hz": 5}})
    _tx, rx = pair()
    src = rr.make_real_sources(prep, SimpleNamespace(state=None), SimpleNamespace(), scan_sock=rx,
                               slam_socket=_bridge(tmp_path), imu_device=device)
    assert src.imu is None and src.imu_qualified is False and log == ["start", "stop"]
    fail[0] = False
    for fn in reversed(src.closers):
        fn()
    assert log == ["start", "stop", "stop"]  # tried again by the run's closers, once it can
    for fn in reversed(src.closers):
        fn()
    assert log.count("stop") == 2  # and not again once done


# --- U3a: a lost qualification within one producer generation --------------------------------------------------------
def test_a_lost_qualification_in_one_producer_generation_is_a_boundary(frames, monkeypatch):
    """Codex U3 split round 2 P1: good A, unqualified B, good C of the same producer -- B is a boundary: A of the same
    read is dropped, the feed opens a generation SLAM is told before C, and the loop gets ("boundary", sensor)."""
    from forklift_core.sensors import lidar_cfg

    tx, rx = pair()
    clock, slam = Clock(), Slam()
    src = source(rx, clock, slam)
    i = 0
    while src.counts["delivered"] == 0:
        tx.send(frames[i][1])
        clock.ns = frames[i][0]
        for layer in src.scans(clock.ns):
            src.offer_for(layer)
        i += 1
    bad_id = decode_frame(frames[i + 1][1])[0]["scan_id"]
    real_layer = lidar_cfg.to_layer_scan

    def to_layer(scan, *a, **kw):
        return (None, "no_bound") if scan.scan_id == bad_id else real_layer(scan, *a, **kw)

    monkeypatch.setattr(lidar_cfg, "to_layer_scan", to_layer)
    burst = frames[i:i + 3]
    stamps = iter(r for r, _ in burst)
    monkeypatch.setattr(src, "clock", lambda: next(stamps, burst[-1][0]))
    for _recv, data in burst:
        tx.send(data)
    gen_before = src.feed.generation
    told = len(slam.log)
    assert src.scan_source_events(burst[-1][0]) == [("boundary", "lidar")]
    out = src.scans(burst[-1][0])
    for layer in out:
        src.offer_for(layer)
    assert src.counts["before_boundary_dropped"] == 1 and len(out) == 1  # A dropped, C delivered
    assert src.feed.generation == gen_before + 1 and src.last_refusal == "frame:no_bound"
    offers = [e for e in slam.log[told:] if e[0] == "offer"]
    gens = [e[1] for e in slam.log[told:] if e[0] == "gen"]
    assert [o[1][0] for o in offers] == [src.feed.generation] and gens[0][0] == src.feed.generation


@pytest.mark.parametrize("why", ["scan_too_long", "no_beam_timing", "no_acquisition_time"])
def test_a_defect_of_one_frame_drops_that_frame_only(frames, monkeypatch, why):
    """Bundle 5a (Codex plan r1-r3, lidar_cfg.FRAME_DEFECTS): good A, defective B, good C of the same producer -- B
    alone is dropped and counted; no boundary, no feed generation, A and C both delivered in the generation SLAM had."""
    from forklift_core.sensors import lidar_cfg

    tx, rx = pair()
    clock, slam = Clock(), Slam()
    src = source(rx, clock, slam)
    i = _warm(src, tx, clock, frames)
    bad_id = decode_frame(frames[i + 1][1])[0]["scan_id"]
    real_layer = lidar_cfg.to_layer_scan
    monkeypatch.setattr(lidar_cfg, "to_layer_scan", lambda scan, *a, **kw: (
        (None, why) if scan.scan_id == bad_id else real_layer(scan, *a, **kw)))
    burst = frames[i:i + 3]
    stamps = iter(r for r, _ in burst)
    monkeypatch.setattr(src, "clock", lambda: next(stamps, burst[-1][0]))
    for _recv, data in burst:
        tx.send(data)
    gen_before, boundaries = src.feed.generation, src.counts["boundaries"]
    told = len(slam.log)
    assert src.scan_source_events(burst[-1][0]) == []
    out = src.scans(burst[-1][0])
    for layer in out:
        src.offer_for(layer)
    assert len(out) == 2 and src.counts["before_boundary_dropped"] == 0
    assert src.counts[f"layer_{why}"] == 1 and src.last_refusal == f"frame:{why}"
    assert src.feed.generation == gen_before and src.counts["boundaries"] == boundaries
    offers = [e for e in slam.log[told:] if e[0] == "offer"]
    assert [o[1][0] for o in offers] == [gen_before, gen_before]
    assert bad_id not in [o[2][2] for o in offers]


def test_a_frame_defect_on_a_new_producers_first_frame_is_still_a_boundary(frames, monkeypatch):
    """Bundle 5a (Codex plan r3): the producer change is judged first -- its frame being defective too does not make
    it a single-frame drop."""
    from forklift_core.sensors import lidar_cfg

    tx, rx = pair()
    clock, slam = Clock(), Slam()
    src = source(rx, clock, slam)
    i = _warm(src, tx, clock, frames)
    real, real_layer = src.feed.judge, lidar_cfg.to_layer_scan
    switch_at = frames[i + 1][0]

    def judge(data, recv):
        scan, why = real(data, recv)
        if scan is not None and recv >= switch_at:
            scan = dataclasses.replace(scan, producer_gen=(scan.producer_gen or 0) + 1)
        return scan, why

    first_new = decode_frame(frames[i + 1][1])[0]["scan_id"]
    monkeypatch.setattr(src.feed, "judge", judge)
    monkeypatch.setattr(lidar_cfg, "to_layer_scan", lambda scan, *a, **kw: (
        (None, "scan_too_long") if scan.scan_id == first_new else real_layer(scan, *a, **kw)))
    burst = frames[i:i + 2]  # the read ends on the defective frame: no good frame of the new producer after it
    stamps = iter(r for r, _ in burst)
    monkeypatch.setattr(src, "clock", lambda: next(stamps, burst[-1][0]))
    for _recv, data in burst:
        tx.send(data)
    told = len(slam.log)
    assert src.scan_source_events(burst[-1][0]) == [("boundary", "lidar")]
    assert src.last_boundary == "generation_changed" and src.last_refusal == "frame:scan_too_long"
    out = src.scans(burst[-1][0])
    # Codex 5a impl r1 P2-1: SLAM is told the new generation now (what it holds of the old one is void), the
    # defective frame itself is neither delivered nor offered
    gens = [e[1] for e in slam.log[told:] if e[0] == "gen"]
    assert gens and gens[-1][1] == src._producer  # noqa: SLF001
    assert out == [] and not [e for e in slam.log[told:] if e[0] == "offer"]


def _warm(src, tx, clock, frames):
    i = 0
    while src.counts["delivered"] == 0:
        tx.send(frames[i][1])
        clock.ns = frames[i][0]
        for layer in src.scans(clock.ns):
            src.offer_for(layer)
        i += 1
    return i


def test_the_clock_established_again_in_one_producer_generation_is_a_boundary(frames, monkeypatch):
    """Codex U3a round 1 P1: a feed generation raised for the clock (same producer) is a boundary, not only SLAM's."""
    tx, rx = pair()
    clock, slam = Clock(), Slam()
    src = source(rx, clock, slam)
    i = _warm(src, tx, clock, frames)
    real = src.feed.judge
    calls = {"n": 0}

    def judge(data, recv):
        calls["n"] += 1
        if calls["n"] == 2:
            src.feed.new_generation("clock")  # the clock pair established again on this frame
        return real(data, recv)

    monkeypatch.setattr(src.feed, "judge", judge)
    burst = frames[i:i + 3]
    stamps = iter(r for r, _ in burst)
    monkeypatch.setattr(src, "clock", lambda: next(stamps, burst[-1][0]))
    for _recv, data in burst:
        tx.send(data)
    assert src.scan_source_events(burst[-1][0]) == [("boundary", "lidar")]
    out = src.scans(burst[-1][0])
    assert src.counts["before_boundary_dropped"] == 1 and len(out) == 2
    assert src.last_boundary == "feed_generation:clock"


def _reframed(data, **head):
    from forklift_core.sensors.scan_feed import decode_frame, encode_frame

    h, ranges, inten = decode_frame(data)
    h.update(head)
    return encode_frame(h, ranges, inten)


@pytest.mark.parametrize("other", ["producer", "clock"])
def test_another_lidar_run_or_clock_after_a_short_silence_is_a_boundary_before_any_of_its_scans(frames, other):
    """Lead 2026-12-17 (row 2): only the same lidar on the same clock goes on after the wait."""
    from forklift_core.sensors.scan_feed import JUMP_NS

    tx, rx = pair()
    clock, slam = Clock(), Slam()
    src = source(rx, clock, slam)
    i = _warm(src, tx, clock, frames)
    k = next(j for j in range(i, len(frames)) if frames[j][0] - frames[i - 1][0] > 700 * MS)
    assert frames[k][0] - frames[i - 1][0] < rs.SCAN_GAP_NS
    log = []
    for recv, data in frames[k:]:
        h = decode_frame(data)[0]
        head = {"gen": int(h.get("gen") or 0) + 1} if other == "producer" else \
            {"sys_minus_mono_ns": int(h["sys_minus_mono_ns"]) + 2 * JUMP_NS}
        tx.send(_reframed(data, **head))
        clock.ns = recv
        log += [kind for kind, _ in src.scan_source_events(recv)] + ["scan"] * len(src.scans(recv))
    assert "scan" in log and log[0] == "boundary" and "lost" not in log, log[:5]


def test_the_current_producers_clock_jump_is_one_boundary_through_its_re_establishment(frames, monkeypatch):
    """Codex U3a round 2 P2, on the real ScanFeed: A's clock pair jumps -- the boundary and SLAM's cut at the jump,
    none more when the clock is established again."""
    from forklift_core.sensors.scan_feed import JUMP_NS

    tx, rx = pair()
    clock, slam = Clock(), Slam()
    src = source(rx, clock, slam)
    i = _warm(src, tx, clock, frames)
    events = []
    told = len(slam.log)
    gen_before = src.feed.generation
    delivered_before = src.counts["delivered"]
    for recv, data in frames[i:i + 20]:
        h = __import__("forklift_core.sensors.scan_feed", fromlist=["decode_frame"]).decode_frame(data)[0]
        tx.send(_reframed(data, sys_minus_mono_ns=int(h["sys_minus_mono_ns"]) + 2 * JUMP_NS))
        clock.ns = recv
        events += src.scan_source_events(recv)
        src.scans(recv)
    assert events.count(("boundary", "lidar")) == 1 and src.last_boundary == "clock_jump"
    assert src.counts["delivered"] > delivered_before and not src.feed.establishing  # re-established, no 2nd boundary
    assert src.feed.generation > gen_before and src.counts["feed_clock_jump"] == 1
    gens = [e[1] for e in slam.log[told:] if e[0] == "gen"]
    assert gens and gens[0][0] == gen_before + 1  # SLAM told at the jump itself


def test_a_stray_candidates_clock_refusal_is_no_boundary(frames, monkeypatch):
    """Codex U3a round 2 P2: a frame of another producer whose pair jumped is refused on the candidate's own clock --
    the current producer's evidence stands."""
    from forklift_core.sensors.scan_feed import JUMP_NS, decode_frame

    tx, rx = pair()
    clock, slam = Clock(), Slam()
    src = source(rx, clock, slam)
    i = _warm(src, tx, clock, frames)
    recv, data = frames[i]
    h = decode_frame(data)[0]
    tx.send(_reframed(data, gen=int(h.get("gen") or 1) + 7, sys_minus_mono_ns=int(h["sys_minus_mono_ns"]) + 2 * JUMP_NS))
    clock.ns = recv
    assert src.scan_source_events(recv) == [] and src.counts["boundaries"] == 0
    tx.send(frames[i + 1][1])
    clock.ns = frames[i + 1][0]
    assert src.scan_source_events(clock.ns) == [] and len(src.scans(clock.ns)) == 1


def test_a_socket_error_after_scans_is_a_boundary_before_the_loss(frames):
    """Codex U3a round 2 P2: the boundary comes before the loss, so the loop throws the evidence away before its
    install."""
    tx, rx = pair()
    clock, slam = Clock(), Slam()
    src = source(rx, clock, slam)
    i = _warm(src, tx, clock, frames)

    class Broken:
        def recv(self, n):
            raise ConnectionResetError("gone")

        def close(self):
            pass

    src.sock = Broken()
    clock.ns = frames[i][0]
    assert src.scan_source_events(clock.ns) == [("boundary", "lidar"), ("lost", "lidar")]
    assert src.fatal == "scan_socket_error"


def test_a_boundary_before_any_scan_was_taken_is_none(frames, monkeypatch):
    """Nothing taken yet: no evidence to void, so the start (the feed establishing) never latches the run."""
    tx, rx = pair()
    clock = Clock()
    src = source(rx, clock)
    monkeypatch.setattr(src.feed, "judge", lambda data, recv: (None, "clock_jump"))
    tx.send(frames[0][1])
    clock.ns = frames[0][0]
    assert src.scan_source_events(clock.ns) == [] and src.counts["boundaries"] == 0


def test_a_slam_refusal_at_the_jump_still_hands_the_boundary_over_first(frames):
    """Codex U3a round 3 P2: SLAM refusing the new generation (start_check_generation_changed) does not swallow the
    boundary queued before it -- the loop gets the event, then the error on its next call."""
    from forklift_core.sensors.scan_feed import JUMP_NS, decode_frame

    tx, rx = pair()
    clock = Clock()

    class Refusing(Slam):
        refuse = False

        def generation(self, gen):
            if self.refuse:
                raise RuntimeError("start_check_generation_changed")
            super().generation(gen)

    slam = Refusing()
    src = source(rx, clock, slam)
    i = _warm(src, tx, clock, frames)
    slam.refuse = True
    recv, data = frames[i]
    h = decode_frame(data)[0]
    tx.send(_reframed(data, sys_minus_mono_ns=int(h["sys_minus_mono_ns"]) + 2 * JUMP_NS))
    clock.ns = recv
    assert src.scan_source_events(recv) == [("boundary", "lidar")]
    with pytest.raises(RuntimeError, match="start_check_generation_changed"):
        src.scans(recv)
    with pytest.raises(RuntimeError):
        src.scan_source_events(recv + MS)  # nothing more to hand over: the error again


def test_a_candidates_clock_jump_while_the_current_one_re_establishes_is_no_boundary(frames, monkeypatch):
    """Codex U3a round 3 P3: the restored establishing state is the current producer's -- a refusal of another
    producer's frame never opens a second boundary."""
    from forklift_core.sensors.scan_feed import decode_frame

    tx, rx = pair()
    clock, slam = Clock(), Slam()
    src = source(rx, clock, slam)
    i = _warm(src, tx, clock, frames)
    recv, data = frames[i]
    h = decode_frame(data)[0]
    other = _reframed(data, gen=int(h.get("gen") or 1) + 9)

    def judge(d, r):
        src.feed.establishing = True  # the current producer re-establishing, its state restored by the feed
        return None, "clock_jump"

    monkeypatch.setattr(src.feed, "judge", judge)
    tx.send(other)
    clock.ns = recv
    assert src.scan_source_events(recv) == [] and src.counts["boundaries"] == 0


@pytest.mark.parametrize("on_read", [False, True])
def test_a_slam_refusal_at_a_receive_gap_still_hands_the_boundary_over_first(frames, on_read):
    """Codex U3a round 4 P2: a gap seen on a quiet call or on the read that ends it queues its boundary before SLAM is
    told -- a refusal there keeps the events (lost, boundary) and is raised after them."""
    tx, rx = pair()
    clock = Clock()

    class Refusing(Slam):
        refuse = False

        def generation(self, gen):
            if self.refuse:
                raise RuntimeError("start_check_generation_changed")
            super().generation(gen)

    slam = Refusing()
    src = source(rx, clock, slam)
    i = _warm(src, tx, clock, frames)
    slam.refuse = True
    later = frames[i - 1][0] + rs.SCAN_GAP_NS + 5 * MS
    if on_read:
        tx.send(frames[i][1])
    clock.ns = later
    events = src.scan_source_events(later)
    assert events[:2] == [("lost", "lidar"), ("boundary", "lidar")]
    with pytest.raises(RuntimeError, match="start_check_generation_changed"):
        src.scans(later)


# --- 5b-2b: C7 for the D435i owner's IMU face (5b-2 plan step 5) ----------------------------------------------------
OWNER_PROFILE = "ab" * 32
MOUNT = ("SN1", "0123456789ab")


def _owner_prep(tmp_path, *, approval=True, measured=False, bound=0.03, level_measured=True, mount=MOUNT,
                level=MOUNT, mount_measured=True, gap=None):
    """The operating prep with --imu-device: the owner's four files written under tmp_path, read once by prep."""
    import shutil

    import yaml

    from forklift_core.live import real_run as rr
    from forklift_core.safety.real_watch import load_imu_config

    tmp_path.mkdir(parents=True, exist_ok=True)
    imu = yaml.safe_load((REPO / "config/real/imu.yaml").read_text())
    imu["timing"].update(delay_bound_s=bound, measured=measured, basis=None, decision_id=None, basis_doc=None,
                         applies_to={"profile_sha256": None})
    if approval:
        imu["timing"].update(basis="engineering", decision_id="imu-delay-x", basis_doc="docs/x.md",
                             applies_to={"profile_sha256": OWNER_PROFILE})
    depth = yaml.safe_load((REPO / "config/real/depth.yaml").read_text())
    depth["mount"]["record"] = {"serial": mount[0], "sha12": mount[1]} if mount else {"serial": None, "sha12": None}
    depth["mount"]["measured"] = mount_measured
    watch = yaml.safe_load((REPO / "config/real/safety_watch.yaml").read_text())
    watch["imu"]["provenance"]["measured"] = level_measured
    if gap is not None:
        watch["imu"]["gap_max_s"] = gap
    watch["imu"]["level_ref_for"] = ({"serial": level[0], "mount_record": level[1]} if level
                                     else {"serial": None, "mount_record": None})
    for name, doc in (("imu.yaml", imu), ("depth.yaml", depth), ("safety_watch.yaml", watch)):
        (tmp_path / name).write_text(yaml.safe_dump(doc))
    shutil.copy(REPO / "config/real/camera_owner.yaml", tmp_path / "camera_owner.yaml")
    paths = rr.RunPaths(s10a=REPO / "config/real/s10a.yaml", hil=False, watch=tmp_path / "safety_watch.yaml",
                        imu_config=tmp_path / "imu.yaml", depth=tmp_path / "depth.yaml",
                        camera_owner=tmp_path / "camera_owner.yaml", imu_owner=True)
    prep = _prep(tmp_path, SimpleNamespace(cfg=load_imu_config(paths.watch)))
    prep.paths = paths
    prep.hashes = {"watch": rr._sha(paths.watch), "imu": rr._sha(paths.imu_config)}  # noqa: SLF001
    prep.owner_files, more = rr.read_owner_files(paths, prep.hashes)
    prep.hashes.update(more)
    return prep


def _face(log, *, serial="SN1", profile=OWNER_PROFILE, approvable=True, hz=200):
    def probe():
        return None

    return SimpleNamespace(start=lambda cb, on_lost=None: log.append("start"), stop=lambda: log.append("stop"),
                           loss_probe=probe,
                           profile_info=lambda: {"actual": {"accel_hz": hz},
                                                 "owner": {"serial": serial, "profile_sha256": profile,
                                                           "approvable": approvable}})


def _owner_sources(tmp_path, prep, face):
    from forklift_core.live import real_run as rr

    _tx, rx = pair()
    src = rr.make_real_sources(prep, SimpleNamespace(state=None), SimpleNamespace(), scan_sock=rx,
                               slam_socket=_bridge(tmp_path / "b"), imu_device=face)
    for fn in reversed(src.closers):
        _OPEN.append(SimpleNamespace(close=fn))
    return src


def test_the_owner_face_qualifies_on_an_approval_for_its_capture_and_level_reference(tmp_path):
    log = []
    face = _face(log)
    src = _owner_sources(tmp_path, _owner_prep(tmp_path), face)
    assert src.imu_qualified is True and src.imu is not None and src.imu_reason is None and log == ["start"]
    assert src.imu.approval.decision_id == "imu-delay-x" and src.imu._probe is face.loss_probe  # noqa: SLF001


@pytest.mark.parametrize("prep_kw, face_kw, reason", [
    ({"approval": False}, {}, "imu_delay_bound_unapproved"),
    ({"approval": False, "measured": True}, {}, "imu_delay_bound_unapproved"),  # measured alone: not the owner's
    ({}, {"profile": "cd" * 32}, "imu_delay_bound_not_for_profile"),  # only an option readback differs
    ({}, {"approvable": False}, "imu_delay_bound_not_for_profile"),  # a device fact unknown
    ({}, {"serial": "SN2"}, "imu_level_ref_not_for_device"),
    ({"level": ("SN1", "fedcba987654")}, {}, "imu_level_ref_not_for_device"),  # re-mounted, imu-level not redone
    ({"mount": None}, {}, "imu_level_ref_not_for_device"),  # invalidate-mount, camera-mount not redone
    ({"level": None}, {}, "imu_level_ref_not_for_device"),
    ({"level_measured": False}, {}, "imu_watch_unqualified"),
    ({"mount_measured": False}, {}, "imu_level_ref_not_for_device"),  # Codex 5b-2b r1 P2-3: an old pair left behind
])
def test_the_owner_face_is_refused_before_it_starts(tmp_path, prep_kw, face_kw, reason):
    log = []
    src = _owner_sources(tmp_path, _owner_prep(tmp_path, **prep_kw), _face(log, **face_kw))
    assert src.imu_qualified is False and src.imu is None and src.imu_reason == reason and log == []


def test_a_bound_outside_the_watch_budget_is_stopped_again(tmp_path):
    log = []
    src = _owner_sources(tmp_path, _owner_prep(tmp_path, bound=0.046), _face(log))  # 46 ms + 5 ms > 50 ms
    assert src.imu_qualified is False and src.imu is None and src.imu_reason == "imu_profile_unfit"
    assert log == ["start", "stop"]


def test_a_widened_watch_does_not_widen_the_approval_budget(tmp_path):
    """Codex 5b-2b round 1 P2-2: B + one accel period within 50 ms whatever the watch's own gap limit says."""
    log = []
    src = _owner_sources(tmp_path, _owner_prep(tmp_path, bound=0.05, gap=0.06), _face(log))
    assert src.imu_qualified is False and src.imu_reason == "imu_profile_unfit" and log == ["start", "stop"]


def test_make_real_sources_builds_the_recognition_feed_on_the_owners_ring(tmp_path):
    """The recognition feed (docs/plans/2026-12-05-recognition-feed.md): an owner with a ring and a measured mount ->
    the loop's Setup on the real sources, its worker on the closers; without an owner nothing of it starts."""
    import numpy as np
    import yaml

    from forklift_core.live import real_run as rr
    from forklift_core.sensors.frame_ring import FrameRing

    path = tmp_path / "slam.sock"
    srv = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    srv.bind(str(path))
    srv.listen(2)
    depth = yaml.safe_load((REPO / "config/real/depth.yaml").read_text())
    m = np.eye(4)
    m[:3, :3] = ((0.0, 0.0, 1.0), (-1.0, 0.0, 0.0), (0.0, -1.0, 0.0))
    m[:3, 3] = (0.4, 0.0, 0.2)
    depth["mount"].update(base_from_optical=m.ravel().tolist(), rides_lift=False, measured=True,
                          record={"serial": "123", "sha12": "0123456789ab"})
    ring = FrameRing(depth_bound_ns=None, color_bound_ns=None, receive_gap_ns=300_000_000, capacity=16, queue_max=32,
                     color_pair_max_ns=67_000_000, camera_generation=1, profile_sha256=None,
                     mount_record="0123456789ab", provisional_depth_bound_ns=50_000_000)
    owner = SimpleNamespace(ring=ring, serial="123")
    sys.path.insert(0, str(REPO / "tests" / "unit" / "perception"))
    from test_bundled_layered_front import _spec

    try:
        for with_owner in (True, False):
            tx, rx = pair()
            prep = _prep(tmp_path)
            prep.owner_files = {"depth": yaml.safe_dump(depth).encode()}
            prep.base_z_m = 0.05
            prep.cfg = SimpleNamespace(start_rear=(0.0, 0.0, 0.0), pallet_id="P-S10", check_pallet_pose=(3.0, 0.0, 0.0))
            src = rr.make_real_sources(prep, SimpleNamespace(state=None), SimpleNamespace(), scan_sock=rx,
                                       slam_socket=str(path), owner=owner if with_owner else None,
                                       recognition_spec=(_spec(), "sh") if with_owner else None)
            if with_owner:
                assert src.recognition is not None and src.recognition_reason is None
                assert src.recognition.ranges.recognition_range("P-S10")[0].x == 3.0
                assert src.recognition.warnings()["ring_bound_provisional"] == {"depth_bound_s": 0.05}
            else:
                assert src.recognition is None and src.recognition_reason == "no_ring"
            for fn in src.closers:
                fn()
            tx.close()
    finally:
        srv.close()


def test_each_frame_the_layer_took_is_counted_by_the_image_and_range_format_that_ran(frames):
    """C14 (docs/plans/2026-12-07-c14-jetson-load-check.md): the end row's scan_counts say which image ran and which
    range format it gave, from the frames themselves."""
    from forklift_core.sensors.lidar_cfg import TAKEN_SOURCE

    tx, rx = pair()
    clock = Clock()
    src = source(rx, clock)
    delivered = 0
    for recv, data in frames:
        tx.send(data)
        clock.ns = recv
        delivered += len(src.scans(recv))
    taken = {k: v for k, v in src.counts.items() if k.startswith(TAKEN_SOURCE)}
    f = mr.FACTS
    assert list(taken) == [f"{TAKEN_SOURCE}{f['image_id']}|{f['ans_type']}|{f.get('ranges') or 'none'}"], taken
    assert sum(taken.values()) == src.counts["delivered"] == delivered > 0  # what reached the layer, not the cut
