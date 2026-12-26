"""The S6 teleop bridge end to end (docs/design/2026-11-12-teleop-bridge.md 9): the CLI's Bridge (arbiter, encoder
speed, arm state machine, port) against the firmware core built as the MCU model over a pty, a console speaking
console/1 through the Channels with request tokens. What it proves: the protocol, arming, the stops and the
recording on a real core -- not a real motor's currents, directions or stopping (the model's plant is synthetic)."""

import io
import itertools
import hashlib
import json
import math
import os
import signal
import subprocess
import sys
import threading
import time
import tty
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from forklift_core.mcu_link.messages import Arm, Drive, LinkDecoder, Mode

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "tools"))
sys.path.insert(0, str(REPO / "tests" / "integration"))
import teleop_bridge as tb  # noqa: E402
from forklift_core.live import real_teleop as rt  # noqa: E402
from forklift_core.sensors import bench_lidar  # noqa: E402
from forklift_core.sensors.lidar_cfg import load_lidar_config  # noqa: E402
from real_mcu_link import TtyLink  # noqa: E402
from test_bringup_tool import mcu_model  # noqa: E402,F401 -- the module-scoped model build
import model_board  # noqa: E402
import rt_evidence  # noqa: E402
import importlib.util  # noqa: E402

# 7b: the synthetic scan world of the scan permit's unit tests (boxes); the scan itself is the truck's own (LIDAR)
_bscan_spec = importlib.util.spec_from_file_location(
    "test_bridge_scan_helpers", REPO / "tests" / "unit" / "tools" / "test_bridge_scan.py")
bscan_t = importlib.util.module_from_spec(_bscan_spec)
_bscan_spec.loader.exec_module(bscan_t)
LIDAR = load_lidar_config()  # config/real/lidar.yaml: where it stands, how it is turned, what the body hides

# The end-to-end harness does not test loop_slow (D5 3.12; its unit tests do): its own loop is not real time, so a
# loaded CI node could stop an armed truck through it. Out of reach rather than a magic number.
HARNESS_LOOP_SLOW_OFF = 10**6


class PtyDevice:
    """The bridge's device on a pty master: receive only, then transmit only (design 5)."""

    def __init__(self, fd):
        self.tty, self.tx_enabled = TtyLink(fd), True
        self.last_read_ns = None
        self.dec = LinkDecoder()
        self.sent = []
        self.clock = None  # the CLI's link clock (PairClock), as ReconnectingLink(clock=...) stamps with it

    def use_clock(self, clock):
        """``ReconnectingLink(path, clock=...)``'s stand-in: receipt and write stamps from the CLI's PairClock, so the
        strict delay bound finds their RAW twins (hostclock, v3) as it does on the real link."""
        self.clock = clock
        return self

    def watch(self, host):
        """Every frame the host reports written, decoded (the host's log, chained)."""
        orig = host._log

        def log(what, now_ns, data, info):
            if what == "written":
                for r in self.dec.feed(bytes(data), now_ns):
                    self.sent.append((now_ns, r.message))
            orig(what, now_ns, data, info)
        host._log = log

    def open_first(self, host, now_ns):
        """ReconnectingLink's early first opening (design 8.1): the pty is already open."""

    def receive(self, host, now_ns):
        events = []
        data = self.tty.read_available()
        if data:
            # as ReconnectingLink: the read time the record keeps, from the link clock when it has one
            self.last_read_ns = time.monotonic_ns() if self.clock is None else self.clock()
            events += host.on_bytes(data, now_ns if self.clock is None else self.last_read_ns)
        return events + host.tick(now_ns if self.clock is None else self.clock())

    def transmit(self, host, now_ns):
        if self.tx_enabled:
            self.tty.pump_writes(host, now_ns, self.clock)
        return []


class Model:
    def __init__(self, exe, *extra):
        self.master, self.slave = os.openpty()
        tty.setraw(self.slave)
        os.set_blocking(self.master, False)
        self.proc = subprocess.Popen([str(exe), "--link", os.ttyname(self.slave), *extra])

    def close(self):
        self.proc.send_signal(signal.SIGTERM)
        self.proc.wait(timeout=5)
        os.close(self.master)
        os.close(self.slave)


class Console:
    """A console/1 client on the Channels: a token, a lease, echoes of the newest tick, teleop messages."""

    def __init__(self, bridge):
        self.b, self.ch = bridge, bridge.channels
        self.token = self.ch.issue_token()
        self.ch.connect("c1", "op", control=True, token=self.token)
        self.seq, self.rseq = itertools.count(1), itertools.count(1)
        self.tick, self.lease, self.replies = None, None, []
        self.events = []  # the vehicle's event messages (the console logs them)
        self.states = []  # the state messages (teleop console (a): the pose the map draws)

    def pump(self):
        for _conn, msg in self.ch.take_out():
            if msg.get("t") == "tick":
                self.tick = msg
            elif msg.get("t") == "event":
                self.events.append(msg)
            elif msg.get("t") == "state":
                self.states.append(msg)
            elif "request_id" in msg:
                self.replies.append(msg)
                if msg.get("lease_id"):
                    self.lease = msg["lease_id"]

    def request(self, kind, **fields):
        msg = {"t": kind, "request_id": f"r{next(self.seq)}", "session_epoch": self.b.epoch,
               "request_token": self.token, "request_seq": next(self.rseq),
               "control_gen": self.b.arbiter.control_gen, **fields}
        if self.lease is not None:
            msg.setdefault("lease_id", self.lease)
        self.ch.message("c1", "op", msg)

    def stop(self):
        self.ch.message("c1", "op", {"t": "stop", "session_epoch": self.b.epoch, "request_id": f"s{next(self.seq)}"})

    def echo(self):
        if self.tick is not None and self.lease is not None:
            self.ch.message("c1", "op", {"t": "echo", "session_epoch": self.b.epoch, "lease_id": self.lease,
                                         "echo": {"state_seq": self.tick["state_seq"], "token": self.tick["token"]}})

    def teleop(self, speed_ratio=1.0, curvature_ratio=0.0, deadman=True, **extra):
        a = self.b.arbiter
        self.ch.message("c1", "op", {
            "t": "teleop", "session_epoch": self.b.epoch, "lease_id": self.lease, "control_gen": a.control_gen,
            "arm_gen": a.arm_gen, "seq": next(self.seq), "mode": "direct", "lift_dir": 0, "deadman": deadman,
            "speed_ratio": speed_ratio, "curvature_ratio": curvature_ratio,
            "echo": {"state_seq": self.tick["state_seq"], "token": self.tick["token"]}, **extra})


class Run:
    def __init__(self, exe, *extra, floor=lambda c, d, v: (1.0, "ok"), profile=None, scan_permit=None,
                 degrade=False, obstacle_advisory=False, survey=None, goto=None, survey_advisory=False):
        self.model = Model(exe, *extra)
        self.dev = PtyDevice(self.model.master)
        # the operating rate guard (D5 3.11, rho 0.001): the model MCU runs on the host's monotonic clock, so its rate
        # verifies in ~20 s. A widened rho (0.05 until 2026-11-16) verified early with a range deviation of up to 5 %,
        # and that deviation is the delay bound's drift coefficient: ws1 showed age stales of 51-53 ms made of anchor
        # 20.8 + offset 6.7 + drift 23.8 ms at k 0.046 (job 19326) -- a harness artifact, not the operating bound
        self.b = tb.Bridge(self.dev, floor_permit=floor, profile=profile, loaded=model_board.config(tb.load_config_once),
                           rate_rho=rt.RATE_RHO_MAX, scan_permit=scan_permit, degrade=degrade, survey=survey,
                           # the harness keeps plan 2.6's obstacle stop unless a test asks for the 2026-12-08 advisory
                           obstacle_advisory=obstacle_advisory, goto=goto, survey_advisory=survey_advisory)
        # this harness is not real time: on a loaded CI node its own cycles can run late three times in a second and
        # stop the armed truck as loop_slow (D5 3.12) -- a test artefact; loop_slow has its own unit tests
        self.b.core.loop_slow_count = HARNESS_LOOP_SLOW_OFF
        self.dev.watch(self.b.host)
        self.c = Console(self.b)
        self.recs = []

    def cycles(self, n, *, teleop=None, until=None):
        for _ in range(n):
            self.c.pump()
            self.c.echo()
            if teleop is not None and self.b.arbiter.mode == "TELEOP" and self.b.arbiter.armed and self.c.tick:
                self.c.teleop(**teleop)
            rec = self.b.cycle(time.monotonic_ns())
            self.recs.append(rec)
            if until is not None and until(rec):
                return rec
            time.sleep(tb.CYCLE_S)
        return self.recs[-1] if self.recs else None

    def to_ready(self):
        rec0, ev0 = len(self.recs), len(self.b.arbiter.events)
        self.cycles(25)
        self.c.request("lease_request")
        self.cycles(10)
        assert self.c.lease, self.c.replies
        self.cycles(40)  # a confirmed stand
        self.c.request("mode_request", to="TELEOP")
        self.cycles(5)
        assert self.b.arbiter.mode == "TELEOP", self.c.replies[-3:]
        # the arrival procedure's order (D5 3.11): the console shows the clock verified, then the operator arms --
        # and, like the operator, only with no safety latch showing: a host stall over the cap while waiting marks the
        # link stale, the arbiter disarms and latches no_feedback until it sees the truck standing again, and an ARM
        # meanwhile is refused "invalid" (ws1 2026-11-16, the loop evidence of the arm attempt itself was clean)
        a = self.b.arbiter
        # the operating rate check takes ~20 s on the model (laptop 20.7 s); 2,500 cycles leave room under ws1 load
        self.cycles(2500, until=lambda r: r.get("rate") == "verified" and a.preempt_latch is None)
        assert self.b.core.rate.verdict == "verified", self.b.core.rate.progress_s()
        arms = 0
        while True:
            replies_before = len(self.c.replies)
            self.c.request("arm")
            arms += 1
            self.cycles(60, until=lambda r: r["phase"] == "ready" or a.preempt_latch is not None)
            refused = [x for x in self.c.replies[replies_before:] if x.get("t") == "reject" and x.get("of") == "arm"]
            if self.b.core.phase == "ready" or arms >= 3 or not (refused or a.preempt_latch is not None):
                break
            self.cycles(400, until=lambda r: a.preempt_latch is None)  # the latch released: the operator arms again
        if self.b.core.phase != "ready":
            self.cycles(60, until=lambda r: r["phase"] == "ready")
        ok = self.b.core.phase == "ready"
        # the evidence over the whole of to_ready, written for every call (passed or not) to the file the root
        # tests/conftest.py prints in the run's summary: cycle gaps (would loop_slow, off in this harness, have fired:
        # over 40 ms three times within 1 s), the arbiter's latches and disarms, ARM attempts, and on a failure every
        # change of the bridge record and the replies -- whole, not cut by pytest's assertion repr
        recs = self.recs[rec0:]
        gaps = [(x["now_ns"], x["cycle_gap_ms"]) for x in recs if x.get("cycle_gap_ms") is not None]
        slow = [t for t, g in gaps if g > rt.LOOP_SLOW_GAP_S * 1e3]
        would = [t for t in slow if sum(1 for u in slow if 0 <= t - u <= rt.LOOP_SLOW_WINDOW_S * 1e9)
                 >= rt.LOOP_SLOW_COUNT]
        events = [{k: v for k, v in e.items() if k != "t"} for e in a.events[ev0:]
                  if e.get("event") in ("disarm", "latch_released", "arm", "stand_unconfirmed")]
        # which side went stale (lead 2026-11-16): host_gap = the bridge stalled past the 150 ms cap (the operating
        # path); mcu_gap / age = the MCU model's STATEs stopped or came late (this test's own process) -- with the
        # other clock's gap at that moment and the bridge's cycle gap of that record
        # the stale's own "terms" (taken with its bound on receipt) stay; the cycle record's terms -- taken after the
        # STATE's own receipt may have added an anchor -- go under their own key (ws1 job 19326 lost one to a clash)
        stale = [{**d, "cycle_gap_ms": x.get("cycle_gap_ms"), "cycle_terms": x.get("delay_terms"), "rate": x.get("rate"),
                  "rate_range_at_end": list(self.b.core.rate.range) if self.b.core.rate.range else None}
                 for x in recs for d in x.get("stale_detail", ())]
        # the DelayBound's own size (lead 2026-11-16: the to_ready latches came from a loose bound, the operating path;
        # the harness's rearm only gathers evidence until that is fixed)
        delays = [x["delay_s"] for x in recs if x.get("delay_s") is not None]
        evidence = {"ready": ok, "arms": arms, "latches": sum(1 for e in events if e.get("event") == "latch_released"),
                    "age_stale": sum(1 for d in stale if d.get("why") == "age"),
                    "delay_max_ms": round(max(delays) * 1e3, 3) if delays else None, "stale": stale, "cycles": len(gaps), "over_40ms": len(slow),
                    "max_gap_ms": max((g for _t, g in gaps), default=None), "would_loop_slow": bool(would),
                    "latch_events": events}
        if not ok:
            changes, last = [], None
            for x in recs:
                key = (x.get("phase"), x.get("stop") or x.get("pause"), x.get("disarm"), x.get("arm_wait"), x.get("rate"),
                       tuple(x.get("link_events") or ()), x.get("rate_changed"))
                if key != last:
                    changes.append(key)
                    last = key
            evidence.update(latch=a.preempt_latch, mode=a.mode, changes=changes[-20:],
                            replies=self.c.replies[-6:], last=recs[-1] if recs else None)
        path = os.environ.get("FORKLIFT_LOOP_EVIDENCE")
        if path:
            with open(path, "a", encoding="utf-8") as f:
                f.write(json.dumps(evidence, default=str) + "\n")
        assert ok, f"not ready (full evidence in the LOOP_EVIDENCE summary): latch={a.preempt_latch} " \
                   f"arms={arms} events={events[-6:]}"

    def nonzero(self, since=0):
        return [m for _t, m in self.dev.sent[since:] if isinstance(m, Drive)
                and (m.left_wheel_rad_s != 0.0 or m.right_wheel_rad_s != 0.0)]

    def close(self):
        self.model.close()


def cli_loop(bridge, stop) -> list[int]:
    """The CLI's own loop as its main runs it on the truck: the start-up frozen out of the collector
    (``freeze_startup``) and what the session keeps frozen every 5 s (``keep_frozen``). A wall-clock harness that ran
    ``tb.run`` bare had each whole collection walk all it kept and land inside a cycle (2026-12-22: 49-89 ms on the
    loop thread with a browser attached, the board's 100 ms DRIVE life ran out, COMMAND_TIMEOUT) -- a stop the truck,
    which freezes, does not have. The freeze is undone after the loop for the tests after it in the process."""
    import gc

    tb.freeze_startup()
    try:
        return tb.run(bridge, duration_s=None, stop=stop, keep_frozen=True)
    finally:
        gc.unfreeze()


@pytest.fixture
def run(mcu_model):  # noqa: F811
    # the kernels the operating bridge takes before its loop (start_kernels: numba when installed, warmed up), so the
    # cycle times here are the ones that run (plan 2026-12-11-teleop-permit-cycle 4.1: the reference kernels made
    # a scan's install 100 ms and the advisory tests flaky)
    from forklift_core import kernels

    before = kernels.mode()
    tb.start_kernels()
    made = []

    def make(*extra, **kw):
        r = Run(mcu_model, *extra, **kw)
        made.append(r)
        return r
    try:
        yield make
        for r in made:
            r.close()
    finally:
        kernels.set_mode(before)  # a close that times out does not leave the next test on these kernels (Codex r1 P2)


def test_an_operator_teleop_drives_the_model_under_the_bound_and_a_stop_disarms_it(run):
    r = run()
    r.to_ready()
    assert r.b.host.state.mode == Mode.ARMED
    r.cycles(60, teleop={"speed_ratio": 1.0})
    assert r.nonzero(), r.recs[-1]
    moving = [x for x in r.recs if x.get("speed") and x["speed"]["signed"] > 0.05]
    assert moving and max(x["speed"]["bound"] for x in moving) <= r.b.vehicle.teleop_speed_limit_mps
    n = len(r.dev.sent)
    r.c.stop()
    r.cycles(30)
    assert r.b.arbiter.mode == "STOPPED" and r.nonzero(n) == []
    assert r.b.host.state.mode == Mode.DISARMED


def test_a_wall_escape_against_the_model(run):
    """Standing-direction-rule design 5 (end to end): a wall behind holds the forward request at a stand; the bridge
    offers the escape on the state message, the operator approves it, the model's wheels drive forward straight and
    slow, and the escape ends on its measured formula within the budget."""
    r = run(floor=lambda c, d, v: (1.0, "ok") if d > 0 else (0.0, "blocked_behind"))
    r.b.record = io.StringIO()
    r.to_ready()
    r.cycles(60, teleop={"speed_ratio": 1.0}, until=lambda rec: r.b.core.offer is not None)
    offer = r.b.core.offer
    assert offer is not None and offer["direction"] == 1, r.recs[-1]
    n = len(r.dev.sent)
    assert r.nonzero(n) == []
    st0 = r.b.host.state
    c0 = (st0.wheel_count_left, st0.wheel_count_right)
    r.c.request("escape_approve", arm_gen=r.b.arbiter.arm_gen, offer_id=offer["offer_id"])
    r.cycles(400, teleop={"speed_ratio": 1.0},
             until=lambda rec: rec.get("escape_end") is not None or r.b.arbiter.mode == "STOPPED")
    assert any(m.get("of") == "escape_approve" and m["t"] == "ack" for m in r.c.replies), r.c.replies[-3:]
    end = r.b.core.escape_log[-1]
    assert end["event"] == "end" and end["reason"] == "distance", r.b.core.escape_log
    drives = r.nonzero(n)
    assert drives and all(m.left_wheel_rad_s > 0 and m.right_wheel_rad_s > 0 for m in drives)
    assert max(max(m.left_wheel_rad_s, m.right_wheel_rad_s) for m in drives) * r.b.vehicle.wheel_radius_m[0] \
        <= 0.05 + 1e-9
    # the model's wheel PI creeps the wheels back after the zero (its negative integral, design 3): the record
    # follows the travel to the stand or to its 5 s limit
    r.cycles(320, teleop={"speed_ratio": 1.0, "deadman": False},
             until=lambda rec: any(e["event"] in ("settled", "settle_timeout")
                                   for e in rec.get("escape_events", ())))
    st1 = r.b.host.state
    m_per = 2 * math.pi * r.b.vehicle.wheel_radius_m[0] / r.b.vehicle.counts_per_wheel_rev[0]
    travel = max(abs(st1.wheel_count_left - c0[0]), abs(st1.wheel_count_right - c0[1])) * m_per
    assert 0.03 < travel <= 0.20, travel
    # Codex impl review P2-2: every step reaches the JSONL record and the console's event log
    r.c.pump()  # the last cycle's messages
    kinds = [m["kind"] for m in r.c.events]
    assert kinds[:3] == ["escape_offer", "escape_approved", "escape_start"] and "escape_end" in kinds, kinds
    assert {"escape_settled", "escape_settle_timeout"} & set(kinds), kinds
    tail = r.b.core.escape_log[-1]
    # from the start to the tail's end, every count both ways (the creep back adds): at least the net, within budget
    assert travel - 1e-4 <= max(tail["travel_m"]) <= 0.20
    rows = [json.loads(x) for x in r.b.record.sink.getvalue().splitlines()]
    logged = [e["event"] for row in rows for e in row.get("escape_events", [])]
    assert logged == [e["event"] for e in r.b.core.escape_log]


def test_the_cli_floor_without_a_scan_moves_nothing(run):
    """--no-degrade (the Bridge's default here): no scan source, nothing moves. A DEGRADE session drives under the
    operator's cap instead (test_teleop_bridge_degrade.py)."""
    r = run(floor=tb.no_scan)
    r.to_ready()
    r.cycles(40, teleop={"speed_ratio": 1.0})
    assert r.nonzero() == [] and r.b.host.state.mode == Mode.ARMED


class CastFeed:
    """7b without the A2M12: a scan every 100 ms cast from the permit's own odometry pose against boxes (the
    synthetic world of tests/unit/tools/test_bridge_scan.py), from where the truck has its LiDAR."""

    def __init__(self, boxes):
        self.boxes, self.permit, self.last, self.k = boxes, None, None, 0
        self.rng = np.random.default_rng(1)

    def where(self):
        return self.permit.pose

    def poll(self):
        now = time.monotonic_ns()
        if self.permit is None or not self.permit.hist or (self.last is not None and now - self.last < 100_000_000):
            return []
        self.last = now
        angles, ranges = bench_lidar.scan(self.where(), bscan_t.WALLS + self.boxes, LIDAR,
                                          view=bench_lidar.bench_view(), rng=self.rng)
        self.k += 1
        return [bscan_t.scan(self.k, now, ranges, angles)]


def _scan_run(run, boxes):
    feed = CastFeed(boxes)
    permit = bscan_t.bs.ScanPermit(feed, mount=LIDAR.mount, config_path=bscan_t.CONFIG, vehicle=bscan_t.VEH,
                                   v_max_mps=bscan_t.VEH.teleop_speed_limit_mps)
    feed.permit = permit
    return run(scan_permit=permit), permit


def test_the_scan_permit_opens_on_an_empty_floor_and_drives(run):
    r, permit = _scan_run(run, [])
    r.to_ready()
    r.cycles(60, teleop={"speed_ratio": 1.0})
    assert r.nonzero(), (r.recs[-1].get("scan"), permit.status())
    assert all("scan" in x for x in r.recs[-10:]) and permit.status()["scans_used"] > 10


def test_the_scan_permit_holds_the_truck_before_a_box(run):
    r, permit = _scan_run(run, [bscan_t.BOX_AHEAD])
    r.to_ready()
    r.cycles(40, teleop={"speed_ratio": 1.0})
    assert r.nonzero() == [] and permit.status()["scans_used"] > 10
    # what blocked it (autonomous survey v6 PR-4a): the record carries the block once when it starts, with the cells
    # ahead; the state carries it while it holds, beside the permit's own limit and reason
    blocks = [x["permit_block"] for x in r.recs if "permit_block" in x]
    assert blocks, [x.get("scan") for x in r.recs[-3:]]
    first = blocks[0]
    assert first["direction"] == 1 and first["check"] in ("stop_arc", "path", "arc")
    assert first["first_cell_xy_m"] is not None and first["cells_xy_m"]
    keys = [tuple(str(b.get(k)) for k in ("blocked", "check", "first_cell_xy_m", "direction")) for b in blocks]
    assert all(a != b for a, b in zip(keys[:-1], keys[1:], strict=True)), keys  # a block that holds is written once
    held = [s["permit"] for s in r.c.states if (s.get("permit") or {}).get("blocked")]
    assert held and held[-1]["reason"] == held[-1]["blocked"] and held[-1]["limit_mps"] == 0.0


def test_the_console_shows_the_scan_the_grid_and_the_pose_while_driving_and_the_cycle_only_offers(run):
    """Teleop console (a): with the display worker running on its own thread the armed truck drives as before; the
    store holds the scan and the grid in the permit's odometry frame, the state carries the pose in the same frame,
    and the cycle's own share (one offer, the event drain) stays far below the 20 ms tick on every armed cycle."""
    import teleop_media
    from console.live.server import MediaStore

    r, permit = _scan_run(run, [])
    store = MediaStore()
    media = teleop_media.ConsoleMedia(store, epoch=r.b.epoch, mount=permit.mount, range_max_m=tb.SCAN_RANGE_MAX_M)
    r.b.attach_media(media)
    spent = []
    step = r.b._media_step

    def timed(now_ns):
        t0 = time.perf_counter()
        step(now_ns)
        spent.append(time.perf_counter() - t0)

    media.start(period_s=0.02)
    try:
        r.to_ready()
        r.b._media_step = timed  # the armed drive only: what loop_slow would judge on the truck
        r.cycles(60, teleop={"speed_ratio": 1.0})
        assert r.nonzero(), (r.recs[-1].get("scan"), permit.status())
        end = time.monotonic() + 2.0
        while (store.get("grid") is None or store.get("scan") is None) and time.monotonic() < end:
            time.sleep(0.02)
    finally:
        media.stop()
    assert media.off is None and media.counts["scan"] > 5 and media.counts["grid"] >= 1
    _, scan = store.get("scan")
    _, grid = store.get("grid")
    assert scan["head"]["frame"] == grid["head"]["frame"] == "odom"
    assert grid["head"]["correction_version"] == permit.generation
    pose = r.c.states[-1].get("pose")
    assert pose is not None and pose["frame"] == "odom" and pose["age_s"] < 1.0
    # PR-4a (plan 2026-10-27 A-v6): the odometry pose with its stamp and restarts, the scan's own number, stamp and
    # odometry origin on the same clock, and the autonomy planner's curvature in the limits
    odom = pose["odom"]
    assert (odom["x_m"], odom["y_m"], odom["yaw_rad"]) == (pose["x_m"], pose["y_m"], pose["yaw_rad"])
    assert odom["restarts"] == permit.restarts and odom["stamp_s"] > 0
    # PR-4c: the LiDAR mount with the permit's own-hit angles (here none), which the explorer leaves out as it does
    mount = r.c.states[-1]["lidar_mount"]
    assert (mount["x_m"], mount["yaw_rad"], mount["self_mask_rad"]) == (permit.mount[0], permit.mount[3], [])
    head = scan["head"]
    assert head["scan_id"] >= 1 and head["odom_pose"] == head["pose"] and head["stamp_s"] > 0
    assert abs(head["stamp_s"] - odom["stamp_s"]) < 1.0  # one clock (host monotonic seconds)
    kappa = r.c.states[-1]["limits"]["planner_curvature_inv_m"]
    lo, hi = r.b.vehicle.auto_command_curvature_range
    assert kappa == min(-lo, hi) and 0 < kappa <= r.c.states[-1]["limits"]["curvature_inv_m"] + 1e-9
    # every armed cycle's share, not a percentile: loop_slow stops the truck on three late cycles in a second
    assert len(spent) >= 50 and max(spent) < 5e-3, sorted(spent)[-5:]


def test_the_console_puts_the_truck_and_its_scan_on_the_survey_map_and_the_cycle_only_offers(run, tmp_path):
    """Teleop console (c): a survey map loaded off the cycle is declared in the state with its view; the pose and the
    scan go out in "map" under the same view generation, the local grid is withdrawn ``map_view``, the PNG is served
    over HTTP, and the cycle's share stays under 5 ms on every armed cycle."""
    import urllib.request

    import teleop_media
    import teleop_site_map
    from console.live.server import LiveServer, MediaStore
    from forklift_core.live.link import Channels  # the HTTP route only: the test console keeps the bridge's channels

    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "unit" / "tools"))
    from test_teleop_site_map import _bundle

    _bundle(tmp_path / "b")
    r, permit = _scan_run(run, [])
    store = MediaStore()
    media = teleop_media.ConsoleMedia(store, epoch=r.b.epoch, mount=permit.mount, range_max_m=tb.SCAN_RANGE_MAX_M)
    r.b.attach_media(media)
    args = SimpleNamespace(no_site_map=False, map_bundle=str(tmp_path / "b"), bundle_root=None)
    loader = tb.site_map_loader(args, (0.5, 0.25, 0.0), False, store, media)
    spent = []
    step = r.b._media_step

    def timed(now_ns):
        t0 = time.perf_counter()
        step(now_ns)
        spent.append(time.perf_counter() - t0)

    media.start(period_s=0.02)
    server = LiveServer(Channels(), store, tb.welcome(r.b.epoch, scan=True))
    port = server.start()
    try:
        r.b.site_loader = loader
        loader.start()
        loader.join(5)
        assert loader.site is not None, loader.refused
        r.to_ready()
        r.b._media_step = timed
        r.cycles(60, teleop={"speed_ratio": 1.0})
        assert r.nonzero(), (r.recs[-1].get("scan"), permit.status())
        end = time.monotonic() + 2.0
        while (store.get("scan") is None or store.get("scan")[1]["head"]["frame"] != "map") and time.monotonic() < end:
            time.sleep(0.02)
        r.cycles(5)
        with urllib.request.urlopen(f"http://127.0.0.1:{port}{loader.site.url}", timeout=5) as resp:
            assert resp.read() == loader.site.png
    finally:
        server.stop()
        media.stop()
    st = r.c.states[-1]
    assert st["site_map"]["map_id"] == loader.site.map_id and st["site_map"]["label"] == teleop_site_map.LABEL_CHECK
    assert st["view"]["frame"] == "map" and st["view"]["source"] == "start_odometry"
    assert st["pose"]["frame"] == "map" and st["pose"]["source"] == "start_odometry"
    assert permit.anchor_frozen  # the first arm froze the start anchor (a later restart ends the placement)
    _, scan = store.get("scan")
    _, grid = store.get("grid")
    assert scan["head"]["frame"] == "map" and scan["head"]["view_gen"] == st["view"]["gen"]
    assert grid["head"]["withdrawn"] and grid["head"]["reason"] == "map_view"
    assert media.off is None and media.site_off is None and r.b.site_note is None
    assert len(spent) >= 50 and max(spent) < 5e-3, sorted(spent)[-5:]


class _TimedFeed:
    """The SDK feed's stand-in: a measured scan every 100 ms (one reader: the SLAM thread)."""

    def __init__(self):
        self.last, self.k = None, 0

    def poll(self):
        from test_teleop_live_slam import _scan

        now = time.monotonic_ns()
        if self.last is not None and now - self.last < 100_000_000:
            return []
        self.last, self.k = now, self.k + 1
        # stamped 150 ms back: this harness's STATEs come up to 75 ms apart under load, past the source's one-tick
        # odometry retry (``slam_no_odom``); the truck's 20 ms STATEs cover an arrival-stamped scan within it
        return [_scan(self.k, now - 150_000_000)]

    def close(self):
        pass


class _TimedInputs:
    """``SlamInputs`` with the cycle's own share of each call measured (plan f-2 9: the append is the cycle's)."""

    def __init__(self, inner):
        self.inner, self.spent = inner, []

    def put_state(self, *a, **kw):
        t0 = time.perf_counter()
        self.inner.put_state(*a, **kw)
        self.spent.append(time.perf_counter() - t0)

    def put_break(self, why):
        self.inner.put_break(why)


def test_the_live_slam_pose_puts_the_armed_truck_on_the_map_and_the_cycle_only_appends(run, tmp_path):
    """Teleop console f-2: with the SLAM thread running (a stand-in child, the fake bridge on a real socket, the
    survey build's odometry on the model MCU's STATEs) the standing truck localizes on (c)'s placement, the armed
    truck drives on with the state's view ``slam``, and the cycle's share -- its appends and the media offer, summed
    per cycle -- stays under 5 ms on every armed cycle."""
    import teleop_media
    import teleop_site_map
    import teleop_slam
    from console.live.server import MediaStore
    from forklift_core.live.survey_build import OdomSteps, odom_params

    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "unit" / "tools"))
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    from fake_slam_bridge import FakeBridge
    from test_teleop_live_slam import Child

    r, permit = _scan_run(run, [])
    store = MediaStore()
    media = teleop_media.ConsoleMedia(store, epoch=r.b.epoch, mount=permit.mount, range_max_m=tb.SCAN_RANGE_MAX_M)
    r.b.attach_media(media)
    site = teleop_site_map.SiteMap(map_id="m" * 16, registration_id="r" * 32, start_pose=(1.0, 0.5, 0.2),
                                   origin_m=(0.0, 0.0), resolution_m=0.05, width=4, height=4, png=b"", label="x",
                                   source="check")
    media.attach_site(site, 0.34)
    path = str(tmp_path / "slam.sock")
    fake = FakeBridge(path)
    fake.start()
    rows = []
    live = teleop_slam.LiveSlam(inputs=teleop_slam.SlamInputs(), media=media,
                                # this harness's STATE delay bounds reach ~60 ms under load, past the run's 50 ms
                                # inclusion (an entry left out breaks every scan over it): widened here only
                                steps=OdomSteps(bscan_t.VEH, odom_params(bscan_t.VEH), state_delay_s=0.2),
                                start_ns=time.monotonic_ns(),
                                launch=lambda _site: Child({"ok": True, "socket": path, "map_id": site.map_id}),
                                connect=teleop_slam.connect_unix, feed_open=_TimedFeed, record=rows.append)
    timed_inputs = _TimedInputs(live.inputs)
    media.slam, r.b.live_slam, r.b.slam_inputs = live, live, timed_inputs
    spent = []
    step = r.b._media_step
    seen = [0]

    def timed(now_ns):
        # one cycle's share: its STATEs' appends (one read may take several) and the media step (impl r2 P2-5)
        appends = sum(timed_inputs.spent[seen[0]:])
        seen[0] = len(timed_inputs.spent)
        t0 = time.perf_counter()
        step(now_ns)
        spent.append(time.perf_counter() - t0 + appends)

    media.start(period_s=0.02)
    live.start()
    try:
        r.to_ready()  # the truck stands for the rate check: the start check runs meanwhile
        flips = [(x["state"], x["why"]) for x in rows if x["t"] == "slam_pose"]
        assert live.status["state"] == "localized", (live.status, live.replies, flips, live.source.counts)
        assert ("lost", "stale") not in flips, (flips, live.source.counts)
        assert r.c.states[-1]["slam_pose"] == {"state": "localized", "why": None}
        seen[0] = len(timed_inputs.spent)
        r.b._media_step = timed
        sent, first, replies0, drive_ns = len(r.dev.sent), len(r.c.states), live.replies, time.monotonic_ns()
        r.cycles(60, teleop={"speed_ratio": 1.0})
        assert r.nonzero(since=sent), (r.recs[-1].get("scan"), permit.status())
        replies_driving = live.replies - replies0
        place_ns = None if live.published is None else live.published[1]
        driving = r.c.states[first:]
        r.cycles(5)
    finally:
        r.b.slam_inputs = None
        fake.closing()
        live.stop()
        fake.stop()
        media.stop()
    # while it drove (f-2 impl review r1 P2-4, r2 P2-4): SLAM went on answering during the armed drive, the place
    # shown at its end came from a reply taken while driving (not one from the stand kept fresh for a second), and the
    # drive's states carry the slam view from its second half on. (This harness's own stalls -- cycle gaps over
    # 100 ms with SLAM off too -- stop the model MCU within about 100 armed cycles, so the drive stays at 60; the
    # model's wheels barely turn, under 1 mm, so a distance on the map is not this harness's to show.)
    assert replies_driving >= 3 and place_ns is not None and place_ns >= drive_ns, (replies_driving, place_ns, drive_ns)
    tail = driving[len(driving) // 2:]
    assert tail and all(st.get("view", {}).get("source") == "slam" for st in tail), \
        [st.get("view", {}).get("source") for st in driving]
    assert all(st.get("pose") and st["pose"]["frame"] == "map" and st["pose"]["source"] == "slam" for st in tail), \
        [st.get("pose") for st in tail][:3]  # every one of them carries the pose (impl review r3 P2-2)
    assert live.closed["child"]["close"]["container_left"] is False and rows[-1]["t"] == "slam_close"
    assert fake.error is None
    assert len(spent) >= 50 and len(timed_inputs.spent) >= 50
    assert max(spent) < 5e-3, sorted(spent)[-3:]


def test_a_disconnect_is_a_slam_break_at_its_edge():
    """f-2 impl review r1 P2-1: the host's disconnect reaches the SLAM queue before the next connection's STATE."""
    import teleop_slam

    fresh = tb.LateFreshness()
    inputs = teleop_slam.SlamInputs()
    holder = SimpleNamespace(slam_inputs=inputs)
    fresh.on_lost = lambda: tb.Bridge._slam_link_lost(holder)
    fresh.on_disconnect()
    items = inputs.take()
    assert [(it.kind, it.why) for it in items] == [("break", "disconnect")]
    assert inputs.broken  # the state message leaves a SLAM place on this same cycle (impl review r3 P2-1)
    holder.slam_inputs = None  # SLAM off: nothing to tell
    fresh.on_disconnect()


def test_the_live_slam_setup_takes_the_sdk_socket_beside_the_scan_socket_and_the_record_folder(tmp_path):
    """f-2 plan 1-2: ``scan_sdk.sock`` beside ``--scan-socket`` unless given; the child's ``--out`` is a new folder
    beside the record, its stderr there; the laser mount is lidar.yaml's; nothing starts until the CLI starts it."""
    import teleop_slam

    lid = SimpleNamespace(mount=(0.1, 0.0, 0.25, 0.0))
    args = SimpleNamespace(sdk_socket=None, scan_socket="/run/scan/scan.sock", record=str(tmp_path / "teleop.jsonl"),
                           bundle_root="/bundles")
    rows = []
    live = tb.slam_live_setup(args, vehicle=bscan_t.VEH, media=SimpleNamespace(), record=SimpleNamespace(
        put_row=rows.append), load_lidar=lambda: lid)
    assert isinstance(live, teleop_slam.LiveSlam) and live._thread is None  # noqa: SLF001
    assert live.lidar_mount == lid.mount and live.rear_offset_m is None
    made = {}

    class Feed:
        def __init__(self, path, cfg):
            made.update(path=path, cfg=cfg)

    class Child:
        def __init__(self, argv, *, stderr_path):
            made.update(argv=argv, stderr=stderr_path)

    orig = (teleop_slam.SdkFeed, teleop_slam.ChildBridge)
    teleop_slam.SdkFeed, teleop_slam.ChildBridge = Feed, Child
    try:
        live._feed_open()  # noqa: SLF001
        live._launch(SimpleNamespace(map_id="m1", registration_id="r1"))  # noqa: SLF001
    finally:
        teleop_slam.SdkFeed, teleop_slam.ChildBridge = orig
    assert made["path"] == "/run/scan/scan_sdk.sock" and made["cfg"] is lid
    argv = made["argv"]
    out = tmp_path / "teleop.slam_bridge"  # named after the record (f-2 impl review r1 P2-5)
    assert argv[argv.index("--out") + 1] == str(out) and not out.exists()
    assert argv[argv.index("--bundle-root") + 1] == "/bundles"
    assert argv[argv.index("--expect-map-id") + 1] == "m1" and argv[argv.index("--expect-registration-id") + 1] == "r1"
    assert made["stderr"] == tmp_path / "teleop.slam_bridge.stderr"
    args.sdk_socket = "/elsewhere/sdk.sock"
    live = tb.slam_live_setup(args, vehicle=bscan_t.VEH, media=SimpleNamespace(), record=None, load_lidar=lambda: lid)
    teleop_slam.SdkFeed = Feed
    try:
        live._feed_open()  # noqa: SLF001
    finally:
        teleop_slam.SdkFeed = orig[0]
    assert made["path"] == "/elsewhere/sdk.sock"


def test_a_refused_survey_map_is_one_note_and_the_drive_goes_on(run, tmp_path):
    import teleop_media
    import teleop_site_map
    from console.live.server import MediaStore

    r, permit = _scan_run(run, [])
    store = MediaStore()
    media = teleop_media.ConsoleMedia(store, epoch=r.b.epoch, mount=permit.mount, range_max_m=tb.SCAN_RANGE_MAX_M)
    r.b.attach_media(media)
    args = SimpleNamespace(no_site_map=False, map_bundle=str(tmp_path / "missing"), bundle_root=None)
    loader = tb.site_map_loader(args, (0.0, 0.0, 0.0), False, store, media)
    r.b.site_loader = loader
    import teleop_slam

    # (f-1): the CLI's start status for this session (a check map); the state carries it, the drive goes on
    r.b.slam_pose = teleop_slam.start_status(surveying=False, no_site_map=False, check_map=True, bundle_root=None)
    loader.start()
    loader.join(5)
    r.to_ready()
    r.cycles(40, teleop={"speed_ratio": 1.0})
    assert r.nonzero()
    assert r.c.states[-1]["slam_pose"] == {"state": "off", "why": "check_map"}
    assert r.b.site_note and "현장 지도 없음" in r.b.site_note and "bundle_file_missing" in r.b.site_note
    assert "site_map" not in r.c.states[-1] and r.c.states[-1]["view"]["frame"] == "odom"
    assert any(r.b.site_note in n for n in r.c.states[-1].get("notes", []))
    # no map asked for, a survey drive, or no bundle root: no loader at all
    for kw in ({"no_site_map": True}, {"map_bundle": None}):
        assert tb.site_map_loader(SimpleNamespace(**{**vars(args), **kw}), None, False, store, media) is None
    assert tb.site_map_loader(args, None, True, store, media) is None


def test_the_cli_refuses_half_a_map_bundle_setup(tmp_path, capsys):
    assert tb.main(["--device", "pty", "--map-bundle", str(tmp_path)]) == 2
    assert "go together" in capsys.readouterr().err
    assert tb.main(["--device", "pty", "--map-bundle", str(tmp_path), "--map-start", "0,0,0"]) == 2
    assert "needs the scan permit" in capsys.readouterr().err
    assert tb.main(["--device", "pty", "--scan-socket", str(tmp_path / "s.sock"), "--map-bundle", str(tmp_path),
                    "--map-start", "0,0"]) == 2
    assert "three finite" in capsys.readouterr().err


def test_the_loose_link_odometry_is_the_drive_maps_and_the_autonomous_surveys():
    """The lead's pin (PR-BC): only a session with --drive-map or --survey-explore (lead 2026-12-22) turns the permit's odometry on the steering table's
    wheel; without it the permit keeps the rigid reading it always had."""
    feed = CastFeed([])
    permit = bscan_t.bs.ScanPermit(feed, mount=LIDAR.mount, config_path=bscan_t.CONFIG, vehicle=bscan_t.VEH,
                                   v_max_mps=bscan_t.VEH.teleop_speed_limit_mps)
    assert permit.steer_link is None and permit._through_link(0.2)[0] == 0.2
    core = SimpleNamespace(link_band=None)
    assert tb.goto_permit_link(None, permit, bscan_t.VEH, core) is False and permit.steer_link is None
    assert core.link_band is None
    assert tb.goto_permit_link({"map_id": "m"}, permit, bscan_t.VEH, core) is True and permit.steer_link is not None
    assert permit._through_link(0.2)[0] != 0.2  # the table's wheel, not the motor
    lo, hi = core.link_band(math.radians(15.29))  # both arc checks cover the wheels behind the link (Codex BC r1 P1-4)
    assert 0.1 < lo < hi < 0.3


def test_the_goto_clients_drive_stops_at_the_vehicle_limit_not_degrades_raised_bound():
    """Codex BC r2 P1-3: while the goto client holds the truck the overspeed stop is judging teleop's (the vehicle
    limit); the operator's own DEGRADE bound comes back when it gives the truck back."""
    from forklift_core.safety.arbiter import ArbiterConfig
    from forklift_core.live import real_teleop as rtl
    from forklift_core.safety.teleop_drive import TeleopLimits

    def rt_limits(cap):
        return rtl.uncapped_teleop_limits(TeleopLimits(), cap)

    strict = {"on": True}
    goto = SimpleNamespace(fix=None, step=lambda now, arb: None, strict=lambda arb: strict["on"], events=[],
                           outline=lambda: None, narrow=lambda: 0.0, spot=lambda: None)
    own, judging = rt_limits(1.016), rt_limits(0.3)
    arb = SimpleNamespace(config=ArbiterConfig(teleop_limits=own), drive=SimpleNamespace(limits=own), lease_handoff=None)
    br = SimpleNamespace(goto=goto, arbiter=arb, goto_strict=False, core=SimpleNamespace(strict=False, limit_mps=1.27,
                                                                                   mt=SimpleNamespace(goto=False)),
                         overspeed_mps=1.27, strict_overspeed_mps=0.5, limits=own, strict_limits=judging,
                         scan_permit=None, record=None, _goto_ev=0, _fb_fix_sent=None)
    br._use_limits = lambda lim: tb.Bridge._use_limits(br, lim)
    tb.Bridge._goto_step(br, 1_000_000_000)
    assert br.core.strict and br.core.limit_mps == 0.5 and br.core.mt.goto
    # the command cap too: the obstacle checks run at it (Codex BC r2 P1-3; DEGRADE's 1.016 m/s stop arc, HIL)
    assert arb.config.teleop_limits is judging and arb.drive.limits is judging
    strict["on"] = False
    tb.Bridge._goto_step(br, 2_000_000_000)
    assert not br.core.strict and br.core.limit_mps == 1.27
    assert arb.config.teleop_limits is own and arb.drive.limits is own


def test_the_cli_refuses_a_drive_map_it_cannot_run(tmp_path, capsys, monkeypatch):
    """Drive to a spot (plan D7): its map needs the scan permit, a readable drive_map/1 file and no second map."""
    dm = tmp_path / "drive_map.json"
    sys.path.insert(0, str(REPO / "tests" / "unit" / "survey"))
    import drive_map_fixture as fx

    dm.write_text(json.dumps(fx.bind({"format": "drive_map/1", "bundle": "b", "map_id": fx.MAP, "zone": [-1, 4, -1, 3],
                                      "start_pose": [0.34, 0.0, 0.0]}, tmp_path)))
    import numpy as np
    import teleop_site_map

    # the map itself reads (the drive area is worked out as the bridge starts): what refuses is the arguments
    monkeypatch.setattr(teleop_site_map, "read_bundle",
                        lambda folder, map_id: (map_id, np.zeros((80, 100), np.int8), (-1.0, -1.0, 0.0), 0.05))
    sock = str(tmp_path / "s.sock")
    assert tb.main(["--device", "pty", "--drive-map", str(dm)]) == 2
    assert "needs the scan permit" in capsys.readouterr().err
    assert tb.main(["--device", "pty", "--scan-socket", sock, "--drive-map", str(dm), "--map-bundle", "x",
                    "--map-start", "0,0,0"]) == 2
    assert "not with --map-bundle" in capsys.readouterr().err
    assert tb.main(["--device", "pty", "--scan-socket", sock, "--drive-map", str(dm), "--profile", "p.yaml",
                    "--record", str(tmp_path / "rec")]) == 2
    assert "takes no --profile" in capsys.readouterr().err  # its ratios would turn the client's zeros into a drive
    dm.write_text("{}")
    assert tb.main(["--device", "pty", "--scan-socket", sock, "--drive-map", str(dm)]) == 2
    assert "not a drive_map/1" in capsys.readouterr().err


def test_the_camera_picture_turning_off_mid_drive_leaves_the_drive_and_tells_the_operator(run):
    """Teleop console (b): the colour tap (an SDK thread) feeds the camera display's own worker; the device lost
    mid-drive turns off only the picture -- one console event, a session note, a record row -- and the armed truck
    drives on."""
    import numpy as np
    import teleop_camera
    from console.live.server import MediaStore

    r = run()
    r.b.record = io.StringIO()
    store = MediaStore()
    lost = {"why": None}
    cam = teleop_camera.CameraDisplay(store, epoch=r.b.epoch, loss_probe=lambda: lost["why"])
    r.b.attach_display(cam)
    stop = threading.Event()

    def sdk():
        k = 0
        while not stop.wait(0.033):
            k += 1
            cam.tap(time.monotonic_ns(), np.zeros((48, 64, 3), np.uint8), k, k * 33.0)

    th = threading.Thread(target=sdk, daemon=True)
    th.start()
    cam.start(period_s=0.02)
    try:
        r.to_ready()
        r.cycles(20, teleop={"speed_ratio": 1.0})
        end = time.monotonic() + 2.0
        while store.get("camera_rgb") is None and time.monotonic() < end:
            time.sleep(0.02)
        assert store.get("camera_rgb") is not None and r.nonzero()
        lost["why"] = "device_disconnected"
        end = time.monotonic() + 2.0
        while cam.off is None and time.monotonic() < end:
            time.sleep(0.02)
        n = len(r.dev.sent)
        r.cycles(30, teleop={"speed_ratio": 1.0})
        # the drive goes on through every cycle after the picture went off, still armed, no stop (Codex camera b
        # r1 P2: one moving DRIVE sent before the event was handled would not show a stop that followed it)
        moving = r.nonzero(n)
        assert len(moving) >= 25 and moving[-1] == [m for _t, m in r.dev.sent if isinstance(m, Drive)][-1]
        assert r.b.arbiter.mode == "TELEOP" and r.b.arbiter.armed, r.recs[-1]
        assert not any(x.get("stop") or x.get("pause") for x in r.recs[-30:]), r.recs[-1]
    finally:
        stop.set()
        cam.stop()
        th.join(1.0)
    why = "camera_lost: device_disconnected"
    assert store.get("camera_rgb") is None and cam.off == why
    assert [e["reason"] for e in r.c.events if e.get("kind") == "display_off"] == [f"camera_rgb: {why}"]
    assert f"카메라 표시 꺼짐({why}) — 조종은 그대로" in r.c.states[-1]["notes"]
    rows = [json.loads(x) for x in r.b.record.sink.getvalue().splitlines()]
    assert [(x["what"], x["why"]) for x in rows if x.get("t") == "display_off"] == [("camera_rgb", why)]


def test_the_cli_refuses_half_a_scan_setup(tmp_path, capsys):
    # PR 7 design 4: the mount's one source is config/real/lidar.yaml once measured; unmeasured, the session starts
    # without the lidar (user 2026-12-05, test_teleop_bridge_warn_not_refuse); a mount given half or malformed is
    # still refused
    assert tb.main(["--device", "pty", "--lidar-mount", "0.9,0,1.05,0"]) == 2
    assert "needs --scan-socket" in capsys.readouterr().err
    assert tb.main(["--device", "pty", "--scan-socket", str(tmp_path / "s.sock"), "--lidar-mount", "0.9,0,1.05"]) == 2
    assert "four finite" in capsys.readouterr().err
    assert tb.main(["--device", "pty", "--scan-socket", str(tmp_path / "s.sock"), "--lidar-mount", "0.9,0,1.05,0",
                    "--synthetic-permit"]) == 2
    assert "not combined" in capsys.readouterr().err


def test_a_tx_cut_lets_the_mcu_expiry_run_and_the_truck_goes_on_after_it(run):
    r = run()
    r.to_ready()
    r.cycles(20, teleop={"speed_ratio": 1.0})
    r.dev.tx_enabled = False
    rec = r.cycles(60, teleop={"speed_ratio": 1.0}, until=lambda x: x.get("stop") or x.get("pause"))
    assert str(rec.get("pause", "")).startswith("mcu_") and not rec.get("stop"), rec
    assert r.b.arbiter.mode == "TELEOP" and not r.b.arbiter.armed
    r.dev.tx_enabled = True
    r.cycles(40)
    assert r.b.host.state.mode == Mode.DISARMED and r.b.core.phase in ("idle", "held")
    r.cycles(200, until=lambda _x: r.b.arbiter.preempt_latch is None and r.b.arbiter.stop_confirmed)
    r.c.request("arm")
    r.cycles(200, until=lambda x: x["phase"] == "ready")
    n = len(r.dev.sent)
    r.cycles(20, teleop={"speed_ratio": 1.0})
    assert r.nonzero(n) and r.b.host.state.mode == Mode.ARMED, r.recs[-1]


def test_a_locked_board_is_never_armed(run):
    r = run("--outputs-locked", "1")
    r.cycles(25)
    r.c.request("lease_request")
    r.cycles(50)
    r.c.request("mode_request", to="TELEOP")
    r.cycles(5)
    # the operating rate check first (D5 3.11): before it the bridge holds the ARM itself and the board is never asked
    r.cycles(2500, until=lambda x: x.get("rate") == "verified")
    assert r.b.core.rate.verdict == "verified", r.b.core.rate.progress_s()
    r.c.request("arm")
    r.cycles(30)
    assert r.b.host.state.mode == Mode.DISARMED and r.b.arbiter.mode == "STOPPED"
    # refused for the lock, before any ARM reached the board -- not an ARM that failed stale, which stops with the
    # same mcu_arm_refused prefix (Codex 2026-12-13 P2)
    assert any(x.get("stop") == "mcu_arm_refused:build_refused: outputs_locked" for x in r.recs), \
        [x.get("stop") for x in r.recs if x.get("stop")]
    assert not any(isinstance(m, Arm) for _t, m in r.dev.sent)


def test_the_cli_starts_on_the_model_with_an_open_recovery_record_warns_and_records_it(mcu_model, tmp_path,  # noqa: F811
                                                                                       monkeypatch, capsys):
    """2026-12-07 (lead assignment, operating HIL): no start statement on the command line, an open recovery record in
    the vehicle's state directory -- the session starts against the model MCU, warns on the terminal, shows it on the
    console and in the record header, never refuses, and leaves the MCU disarmed at the end. The record is read, not
    written."""
    state = tmp_path / "state"
    state.mkdir()
    body = {"schema": 1, "status": "open", "generation": "run-7", "recovery_id": "cd" * 16,
            "opened": {"time_unix": 1.0, "reason": "insert", "unconfirmed": False}, "closed": None, "grant": None}
    (state / "recovery_record.json").write_text(json.dumps(body))
    monkeypatch.setenv("FORKLIFT_STATE_DIR", str(state))
    m = Model(mcu_model)
    made = []
    orig = tb.Bridge.__init__

    def init(self, *a, **k):
        orig(self, *a, **k)
        made.append(self)

    try:
        dev = PtyDevice(m.master)
        monkeypatch.setattr(tb, "ReconnectingLink", lambda path, baud=None, clock=None, **kw: dev.use_clock(clock))
        monkeypatch.setattr(tb.Bridge, "__init__", init)
        rec = tmp_path / "run.jsonl"
        code = tb.main(["--device", "pty", "--port", "0", "--record", str(rec), "--duration-s", "1.0"])
        err = capsys.readouterr().err
        assert code == 0 and "open recovery record" in err and "stays closed" not in err
        rows = [json.loads(x) for x in rec.read_text().splitlines()]
        assert rows[0]["start"]["operator_statement"] is None
        assert rows[0]["start"]["recovery_record"]["status"] == "open"
        assert rows[-1]["t"] == "footer"
        b = made[0]
        assert b.safety == rt.bench_safety() and any("열린 복구 기록" in n for n in b.notes(time.monotonic_ns()))
        assert b.host.state is not None and b.host.state.mode == Mode.DISARMED
        assert json.loads((state / "recovery_record.json").read_text()) == body
    finally:
        m.close()


def test_the_loop_never_catches_up():
    """Codex impl P2-6: a 35 ms first cycle -- the next starts 20 ms after the late one, not 5 ms."""
    t = {"now": 0}
    took = iter([35_000_000] + [1_000_000] * 10)

    class Fake:
        overruns = 0

        def cycle(self, now):
            t["now"] += next(took)

    def sleep(s):
        t["now"] += int(s * 1e9)

    starts = tb.run(Fake(), duration_s=0.12, clock=lambda: t["now"], sleep=sleep)
    gaps = [b - a for a, b in zip(starts, starts[1:])]
    assert min(gaps) >= 20_000_000 and gaps[0] == 35_000_000


def test_the_cli_exits_armed_and_leaves_the_mcu_disarmed(mcu_model, tmp_path, monkeypatch, capsys):  # noqa: F811
    """Codex re-review P3: armed (READY) when the loop ends -- the closing DISARM, written after the ARM, is the
    frame the MCU took last, and it is DISARMED."""
    m = Model(mcu_model)
    seen = {}

    def run_armed(bridge, *, duration_s, **_kw):
        c = Console(bridge)
        recs = []

        def cycles(n, until=None):
            for _ in range(n):
                c.pump()
                c.echo()
                rec = bridge.cycle(time.monotonic_ns())
                recs.append(rec)
                if until is not None and until(rec):
                    return
                time.sleep(tb.CYCLE_S)

        # the operating rate guard (rho 0.001), as the shared rig's to_ready: a widened rho 0.05 verified within a
        # second but made the delay bound's drift up to 5 % of the time since each anchor, so on a loaded ws1 the ARM
        # met a bound near 0.05 s -- the first ARMED STATE refused stale (job 28274, 0.048 at the ARM, 0.051 at the
        # receipt) or the link already stale and no arming (job 28280, 0.058): a harness artifact (as job 19326 was
        # for the rig, 2026-11-16), not the bridge's behaviour
        a = bridge.arbiter
        cycles(25)
        c.request("lease_request")
        cycles(50)
        c.request("mode_request", to="TELEOP")
        cycles(5)
        # the arrival procedure's order (12.3a): the clock verified and no safety latch showing, then the ARM; the
        # operating check takes ~20 s on the model, 2,500 cycles leave room under ws1 load
        cycles(2500, until=lambda r: r.get("rate") == "verified" and a.preempt_latch is None)
        seen["verified"] = bridge.core.rate.verdict == "verified"
        # each ARM waits for its own end (ready or a stop); only one a host stall ended -- the arbiter's safety latch
        # (stale / no_feedback) -- is repeated, like the operator, once the latch is released: a retry while an ARM is
        # still in progress would cancel it with a new arm_gen (Codex 2026-12-13 P2)
        for _ in range(3):
            c.request("arm")
            cycles(300, until=lambda r: r["phase"] == "ready" or bool(r.get("stop") or r.get("pause")) or a.preempt_latch is not None)
            if bridge.core.phase == "ready" or a.preempt_latch is None:
                break
            cycles(400, until=lambda r: a.preempt_latch is None)
        seen["ready"] = bridge.core.phase == "ready" and bridge.host.state.mode == Mode.ARMED
        seen["seq_at_ready"] = bridge.host._seq
        seen["bridge"] = bridge

    try:
        dev = PtyDevice(m.master)
        monkeypatch.setattr(tb, "ReconnectingLink", lambda path, baud=None, clock=None, **kw: dev.use_clock(clock))
        monkeypatch.setattr(tb, "run", run_armed)

        class NoServer:  # the stand-in console reads the channels itself (a real server would drain them)
            port = 0

            def __init__(self, *a, **k):
                pass

            def start(self):
                pass

            def stop(self):
                pass

        monkeypatch.setattr(tb, "LiveServer", NoServer)
        code = tb.main(["--device", "pty", "--port", "0", "--record", str(tmp_path / "r.jsonl")])
        assert code == 0 and seen["verified"] and seen["ready"], seen
        b = seen["bridge"]
        assert b.host.state.mode == Mode.DISARMED
        assert b.host.state.last_rx_seq >= seen["seq_at_ready"]  # a frame queued after READY: the closing DISARM
    finally:
        m.close()


def test_the_cli_runs_against_the_model_records_and_disarms_at_the_end(mcu_model, tmp_path, monkeypatch,  # noqa: F811
                                                                       capsys):
    m = Model(mcu_model)
    made = []
    orig = tb.Bridge.__init__

    def init(self, *a, **k):
        orig(self, *a, **k)
        made.append(self)

    try:
        dev = PtyDevice(m.master)
        monkeypatch.setattr(tb, "ReconnectingLink", lambda path, baud=None, clock=None, **kw: dev.use_clock(clock))
        monkeypatch.setattr(tb.Bridge, "__init__", init)
        rec = tmp_path / "run.jsonl"
        code = tb.main(["--device", "pty", "--port", "0", "--record", str(rec), "--duration-s", "1.0"])
        out = capsys.readouterr().out
        assert code == 0 and '"command_cap_mps"' in out and "no_scan" in out
        assert rec.read_text().count("\n") >= 20
        rows = [json.loads(x) for x in rec.read_text().splitlines()]
        # record design 3: a header first, a footer last with the counts, STATE rows with their read time, and the
        # STATEs taken while closing (after the last cycle row) are in it
        assert rows[0]["t"] == "header" and rows[0]["schema"] == tb.RECORD_SCHEMA
        # D4 (lead 2026-11-15): the record names the configuration it was made with, by content hash
        cfg = rows[0]["config"]
        vehicle = tb.load_real_vehicle(tb.VEHICLE_YAML)
        assert cfg["vehicle"]["calibration_id"] == vehicle.calibration_id
        assert cfg["vehicle"]["sha256"] == hashlib.sha256(tb.VEHICLE_YAML.read_bytes()).hexdigest()
        assert cfg["vehicle"]["path"] == "config/real/vehicle.yaml"
        chassis = tb.chassis_model_path(tb.VEHICLE_YAML)
        assert cfg["vehicle"]["chassis_model"]["sha256"] == hashlib.sha256(chassis.read_bytes()).hexdigest()
        assert cfg["bridge_params"]["sha256"] == hashlib.sha256(tb.BRIDGE_PARAMS_YAML.read_bytes()).hexdigest()
        assert cfg["profile"] is None
        # teleop degraded parts plan 2.8: DEGRADE by default, the cap, the parts file by hash, the host commit
        tel = rows[0]["teleop"]
        assert tel["degrade"] is True and tel["duty_cap"] == rt.DUTY_CAP_DEFAULT and tel["lidar"] == "not_given"
        assert tel["parts"]["sha256"] == hashlib.sha256(tb.TELEOP_PARTS_YAML.read_bytes()).hexdigest()
        assert tel["host_commit"] is None or len(tel["host_commit"]) == 40
        # battery plan 3 (Codex r1 P3): the scale the screen used, so a later correction leaves the old volts recoverable
        bat = rows[0]["battery"]
        assert bat["sha256"] == hashlib.sha256(tb.BATTERY_YAML.read_bytes()).hexdigest()
        assert bat["scale"] == {"divider_ratio": 11.0, "adc_vref_v": 3.3, "adc_full_scale": 65535, "measured": False,
                                "low_v": 11.3}
        assert rows[-1]["t"] == "footer" and rows[-1]["dropped"] == 0 and rows[-1]["write_errors"] == 0
        states = [i for i, r in enumerate(rows) if r.get("t") == "state"]
        cycles = [i for i, r in enumerate(rows) if "t" not in r]
        assert states and all("read_ns" in rows[i] and "mcu_time_us" in rows[i] for i in states)
        assert states[-1] > cycles[-1]
        b = made[0]
        assert b.host.state is not None and b.host.state.mode == Mode.DISARMED
        assert b.host.state.last_rx_seq == b.host._seq - 1  # the closing DISARM was the last frame the MCU took
    finally:
        m.close()


def test_the_record_keeps_every_state_the_host_took_and_the_markers(run):
    """Record design 3/4: one state row per STATE the host accepted (not the core's trimmed samples), each with the
    host time it was given and the read time, and an operator marker as a row of its own."""
    r = run()
    r.b.record = io.StringIO()
    taken = []
    orig = r.b.core.add_sample
    r.b.core.add_sample = lambda s: (taken.append(s), orig(s))[1]
    r.cycles(30)
    r.b.mark("m1 fwd #1 start", 123)
    r.cycles(5)
    rows = [json.loads(x) for x in r.b.record.sink.getvalue().splitlines()]
    states = [x for x in rows if x.get("t") == "state"]
    assert len(states) == len(taken) > 10
    assert [x["host_ns"] for x in states] == [s.host_ns for s in taken]
    assert all(x["read_ns"] >= x["host_ns"] for x in states)  # read after the cycle started
    marks = [x for x in rows if x.get("t") == "marker"]
    assert marks == [{"t": "marker", "host_ns": 123, "index": 0, "label": "m1 fwd #1 start"}]


def test_the_cli_refuses_an_existing_record_and_markers_without_a_record(tmp_path, capsys):
    rec = tmp_path / "old.jsonl"
    rec.write_text("x\n")
    assert tb.main(["--device", "pty", "--record", str(rec)]) == 2
    assert "exists" in capsys.readouterr().err and rec.read_text() == "x\n"
    assert tb.main(["--device", "pty", "--markers"]) == 2
    assert "--markers needs --record" in capsys.readouterr().err


def test_a_failed_start_or_ctrl_c_still_closes_the_record_with_its_footer(mcu_model, tmp_path, monkeypatch):  # noqa: F811
    """Codex code review P2-3: from the record's creation on every exit path closes it -- a console that fails to
    start, and Ctrl-C in the loop."""
    m = Model(mcu_model)
    try:
        dev = PtyDevice(m.master)
        monkeypatch.setattr(tb, "ReconnectingLink", lambda path, baud=None, clock=None, **kw: dev.use_clock(clock))

        class BadServer:
            def __init__(self, *a, **k):
                pass

            def start(self):
                raise OSError("port in use")

        monkeypatch.setattr(tb, "LiveServer", BadServer)
        rec = tmp_path / "fail.jsonl"
        with pytest.raises(OSError):
            tb.main(["--device", "pty", "--record", str(rec)])
        rows = [json.loads(x) for x in rec.read_text().splitlines()]
        assert rows[0]["t"] == "header" and rows[-1]["t"] == "footer"

        class NoServer:
            port = 0

            def __init__(self, *a, **k):
                pass

            def start(self):
                pass

            def stop(self):
                pass

        monkeypatch.setattr(tb, "LiveServer", NoServer)
        real_run = tb.run

        def run_then_interrupt(bridge, *, duration_s, **kw):
            real_run(bridge, duration_s=0.4)
            raise KeyboardInterrupt

        monkeypatch.setattr(tb, "run", run_then_interrupt)
        rec2 = tmp_path / "ctrlc.jsonl"
        assert tb.main(["--device", "pty", "--record", str(rec2)]) == 0
        rows = [json.loads(x) for x in rec2.read_text().splitlines()]
        assert rows[-1]["t"] == "footer" and any(r.get("t") == "state" for r in rows)
    finally:
        m.close()


# --- D5: link freshness by MCU-time gap end to end (docs/design/2026-11-15-d5-link-gap-mcu-time.md 5.2, lead 10) ---

def _stall_then(r, gap_ms, n=10, teleop=None):
    """One cycle gap of ``gap_ms`` (the loop's own 20 ms sleep included); the model keeps sending meanwhile."""
    time.sleep(max(0.0, gap_ms / 1000.0 - tb.CYCLE_S))
    i = len(r.recs)
    r.cycles(n, teleop=teleop)
    gaps = [(b["now_ns"] - a["now_ns"]) / 1e6 for a, b in zip(r.recs[i - 1:], r.recs[i:])]
    return r.recs[i:], gaps[0]


def _events(recs):
    return [e for x in recs for e in x.get("link_events", [])]


@pytest.mark.parametrize("gap_ms", [30, 50, 70, 80])
def test_a_bridge_stall_with_states_queued_keeps_the_arm(run, gap_ms):
    r = run()
    r.to_ready()
    stand = {"speed_ratio": 0.0}
    r.cycles(10, teleop=stand)
    overshoots = []  # written after the loop: a file write between attempts would add to the next measured gap
    for _attempt in range(3):  # a scheduler overshoot past the band is retried, never judged
        recs, measured = _stall_then(r, gap_ms, teleop=stand)
        if measured <= gap_ms + 12:
            break
        overshoots.append(round(measured, 3))
    for n, ms in enumerate(overshoots):
        rt_evidence.retry("stall_overshoot", final=n == 2, gap_ms=gap_ms, measured_ms=ms)
    assert measured <= gap_ms + 12, measured
    assert "stale" not in _events(recs) and "authorization_revoked" not in _events(recs), (measured, recs[0])
    assert r.b.core.phase == "ready" and r.b.host.ready


@pytest.mark.parametrize("gap_ms", [166, 328])
def test_a_bridge_stall_over_the_cap_is_a_disconnect(run, gap_ms):
    r = run()
    r.to_ready()
    r.cycles(10, teleop={"speed_ratio": 0.0})
    recs, measured = _stall_then(r, gap_ms, n=15)
    assert measured > 150
    details = [d for x in recs for d in x.get("stale_detail", [])]
    assert "stale" in _events(recs) and any(d.get("why") == "host_gap" for d in details), (measured, details)
    assert not r.b.host.authorized and r.b.core.phase != "ready"


def test_an_mcu_silence_of_60ms_is_a_disconnect(run):
    r = run()
    r.to_ready()
    r.cycles(10, teleop={"speed_ratio": 0.0})
    i = len(r.recs)
    r.model.proc.send_signal(signal.SIGSTOP)
    try:
        t_end = time.monotonic() + 0.060
        while time.monotonic() < t_end:
            r.cycles(1, teleop={"speed_ratio": 0.0})
    finally:
        r.model.proc.send_signal(signal.SIGCONT)
    r.cycles(15, teleop={"speed_ratio": 0.0})
    details = [d for x in r.recs[i:] for d in x.get("stale_detail", [])]
    assert "stale" in _events(r.recs[i:]) and details, r.recs[i:i + 5]
    assert details[0].get("why") in ("age", "mcu_gap") and not r.b.host.authorized


def test_the_config_identity_names_a_profile_by_hash_and_name(tmp_path):
    prof = REPO / "config" / "profiles" / "m1_m3" / "m1_fwd_v010.yaml"
    cfg = tb.config_identity(str(prof))
    assert cfg["profile"] == {"path": "config/profiles/m1_m3/m1_fwd_v010.yaml",
                              "sha256": hashlib.sha256(prof.read_bytes()).hexdigest(), "name": "m1_fwd_v010"}
    other = tmp_path / "p.yaml"
    other.write_bytes(prof.read_bytes() + b"# edited\n")
    assert tb.config_identity(str(other))["profile"]["sha256"] != cfg["profile"]["sha256"]


def test_an_unreadable_profile_stops_before_the_record_exists(tmp_path, capsys):
    """Codex #530 P2: the configuration is identified before the record file is made."""
    rec = tmp_path / "run.jsonl"
    code = tb.main(["--device", "pty", "--port", "0", "--record", str(rec), "--profile", str(tmp_path / "none.yaml")])
    assert code == 2 and not rec.exists() and "cannot be read" in capsys.readouterr().err


def test_a_configuration_changed_while_starting_is_recorded_and_the_drive_goes_on(mcu_model, tmp_path,  # noqa: F811
                                                                                 monkeypatch, capsys):
    """User 2026-12-05: a plain driving session warns, records the files as loaded and goes on (a profile or survey
    session still refuses: test_teleop_bridge_warn_not_refuse)."""
    m = Model(mcu_model)
    try:
        dev = PtyDevice(m.master)
        monkeypatch.setattr(tb, "ReconnectingLink", lambda path, baud=None, clock=None, **kw: dev.use_clock(clock))
        real = tb.config_identity

        def stale(*a, **kw):
            out = real(*a, **kw)
            # the header saw another chassis file than the bridge then loads (a file hash, not only the id)
            out["vehicle"] = {**out["vehicle"], "chassis_model": {**out["vehicle"]["chassis_model"], "sha256": "0" * 64}}
            return out

        monkeypatch.setattr(tb, "config_identity", stale)
        rec = tmp_path / "run.jsonl"
        code = tb.main(["--device", "pty", "--port", "0", "--record", str(rec), "--duration-s", "1.0"])
        assert code == 0 and "configuration changed" in capsys.readouterr().err
        rows = [json.loads(x) for x in rec.read_text().splitlines()]
        assert rows[0]["t"] == "header" and rows[-1]["t"] == "footer" and not any(r.get("t") == "refused" for r in rows)
        changed = next(r for r in rows if r.get("t") == "config_changed")
        assert changed["what"] == ["chassis_model"] and len(changed["now"]["chassis_model"]) == 64
    finally:
        m.close()



def test_the_state_carries_the_battery_reading_for_display_only(run):
    """Battery plan 3: the console state carries the board's battery reading in volts by config/real/battery.yaml's
    unmeasured scale. The model has no PC5 input, so its 111-byte STATE reads 0, which is no value."""
    r = run()
    r.to_ready()
    r.cycles(10)
    assert r.b.host.state.battery_adc == 0
    assert r.c.states[-1]["battery"] == {"low_v": 11.3, "v": None, "raw": 0, "measured": False}


def test_the_state_says_when_the_board_itself_has_armed(run):
    """What a script waits for after its ARM (tools/hwday/steer_lift_run.py): the arbiter is armed some cycles before the board."""
    r = run()
    r.to_ready()
    r.cycles(10)
    told = [(s["armed"], s["arm_gen"], s["board_ready"]) for s in r.c.states]
    assert told[0][2] is None and told[-1] == (True, r.b.arbiter.arm_gen, r.b.arbiter.arm_gen)
    assert all(armed and gen == ready for armed, gen, ready in told if ready is not None)
    r.c.request("disarm")
    r.cycles(10)
    assert r.c.states[-1]["board_ready"] is None


# --- hand driving goes on by itself after a silence of the console (lead 2026-12-24, live/hand_back.py) ---

class _Page:
    """The page as console/web/js/handback.js has it (its own tests: handback.test.mjs): it asks by the state's
    ``hand_back`` for the lease, TELEOP and the arming, and sends the lever as it is now with the armed state's
    generation. ``away``: the tunnel stands -- what either side sends waits in it, in order."""

    def __init__(self, r, speed=0.4):
        self.r, self.c, self.speed = r, r.c, speed
        self.pressed, self.asked_ns, self.st = False, 0, None
        self.waiting: list = []
        self.away = False
        self._message = r.c.ch.message
        r.c.ch.message = lambda *a: self.waiting.append(a) if self.away or self.waiting else self._message(*a)

    def back(self):
        self.away = False

    def turn(self):
        c = self.c
        if not self.away:  # what waited comes in its order over several cycles: a later one does not hide the old
            now, self.waiting = self.waiting[:8], self.waiting[8:]
            for a in now:
                self._message(*a)
        if not self.away:
            c.pump()  # the bridge's own queue keeps what it sent meanwhile, as the socket did
            self.st = c.states[-1] if c.states else None
        st = self.st
        if st is None:
            return
        if self.away or (st["lease"]["holder"] == "op"):
            c.echo()
        if st["mode"] == "TELEOP" and st["armed"] and c.lease:
            c.ch.message("c1", "op", {
                "t": "teleop", "session_epoch": self.r.b.epoch, "lease_id": c.lease, "control_gen": st["control_gen"],
                "arm_gen": st["arm_gen"], "seq": next(c.seq), "mode": "direct", "lift_dir": 0, "deadman": True,
                "speed_ratio": self.speed, "curvature_ratio": 0.0, "drive_input_released": self.speed == 0.0,
                "echo": {"state_seq": c.tick["state_seq"], "token": c.tick["token"]}})
        o, now = st.get("hand_back"), time.monotonic_ns()
        if self.away or not o or o["client_id"] != "op" or not (o["how"] == "auto" or self.pressed) \
                or now - self.asked_ns < 300_000_000:
            return
        ask = None
        if st["lease"]["holder"] is None:
            c.lease, ask = None, ("lease_request", {})
        elif st["lease"]["holder"] == "op" and st["mode"] == "PAUSED" and st["stopped_confirmed"]:
            ask = ("mode_request", {"to": "TELEOP"})
        elif st["lease"]["holder"] == "op" and st["mode"] == "TELEOP" and not st["armed"] and st["stop_latch"] is None:
            ask = ("arm", {})
        if ask is not None:
            self.asked_ns = now
            c.request(ask[0], control_gen=st["control_gen"], **ask[1])

    def cycles(self, seconds, until=None):
        i, end = len(self.r.recs), time.monotonic() + seconds
        while time.monotonic() < end:
            self.turn()
            rec = self.r.b.cycle(time.monotonic_ns())
            self.r.recs.append(rec)
            if until is not None and until(rec):
                break
            time.sleep(tb.CYCLE_S)
        return self.r.recs[i:]


def _driving(rec):
    return rec["phase"] == "ready" and (rec.get("applied_mps") or 0.0) > 0.0


def _hand_drive(run, **kw):
    r = run()
    rows = []
    r.b.record = SimpleNamespace(put_row=rows.append, put_state=lambda *a: None, put_cycle=lambda *a, **k: None)
    r.to_ready()
    p = _Page(r, **kw)
    assert _driving(p.cycles(8.0, until=_driving)[-1])
    p.cycles(1.0)
    return r, p, rows


@pytest.mark.parametrize("away_s", [1.0, 5.0])
def test_a_silence_under_ten_seconds_goes_on_by_itself_with_the_lever_as_it_is(run, away_s):
    r, p, rows = _hand_drive(run)
    gen = r.b.arbiter.arm_gen
    p.away = True
    gone = p.cycles(away_s)
    assert not _driving(gone[-1]) and r.b.core.phase != "ready"  # it stopped by itself, as before
    p.back()
    n = len(p.c.states)
    back = p.cycles(10.0, until=_driving)
    assert _driving(back[-1]), (back[-1]["phase"], r.b.arbiter.mode, p.c.replies[-4:], rows)
    assert r.b.arbiter.arm_gen > gen  # the commands that waited named the old arming: none of them drove
    assert all(not _driving(x) for x in back if x["arm_gen"] == gen)
    p.cycles(0.5)
    texts = {(s.get("why") or {}).get("text") for s in p.c.states[n:] if s.get("hand_back")}
    assert "연결이 돌아와 다시 준비하는 중" in texts
    assert p.c.states[-1]["hand_back"] is None and p.c.states[-1]["why"] is None
    assert [x["what"] for x in rows if x.get("t") == "hand_back"] == ["offered", "resumed"]


def test_half_a_second_does_not_stop_it(run):
    """The commands live 1.0 s on the truck (``COMMAND_MAX_AGE_S``, user 2026-12-08)."""
    r, p, rows = _hand_drive(run)
    p.away = True
    recs = p.cycles(0.5)
    p.back()
    recs += p.cycles(2.0)
    assert all(_driving(x) for x in recs) and not [x for x in rows if x.get("t") == "hand_back"]


def test_a_silent_board_leaves_the_lease_and_the_page_only_arms_again(run):
    r, p, rows = _hand_drive(run)
    gen, lease = r.b.arbiter.arm_gen, r.c.lease
    r.model.proc.send_signal(signal.SIGSTOP)
    try:
        p.cycles(0.2)
    finally:
        r.model.proc.send_signal(signal.SIGCONT)
    assert r.b.core.phase != "ready"
    assert _driving(p.cycles(10.0, until=_driving)[-1]), (r.b.arbiter.mode, p.c.replies[-3:], rows)
    assert r.b.arbiter.arm_gen > gen and r.c.lease == lease


def test_a_lever_let_go_meanwhile_arms_and_stands(run):
    r, p, _rows = _hand_drive(run)
    p.away = True
    p.cycles(0.5)  # the full lever's commands wait in the tunnel
    p.speed = 0.0
    p.cycles(0.8)
    p.back()
    back = p.cycles(10.0, until=lambda rec: rec["phase"] == "ready")
    assert back[-1]["phase"] == "ready"
    assert not any(_driving(x) for x in back + p.cycles(1.0))


def test_twelve_seconds_away_wait_for_one_press(run):
    r, p, _rows = _hand_drive(run)
    p.away = True
    p.cycles(12.0)
    p.back()
    p.cycles(2.0)
    assert r.b.core.phase != "ready" and p.st["hand_back"]["how"] == "press" and "[이어 가기]" in p.st["why"]["text"]
    p.pressed = True
    assert _driving(p.cycles(8.0, until=_driving)[-1])


def test_another_page_that_took_the_truck_or_a_stop_meanwhile_keeps_it(run):
    r, p, _rows = _hand_drive(run)
    p.away = True
    p.cycles(11.5)
    ch, b = r.c.ch, r.b
    token = ch.issue_token()
    ch.connect("c2", "op2", control=True, token=token)
    p._message("c2", "op2", {"t": "lease_request", "request_id": "x1", "session_epoch": b.epoch, "request_token": token,
                             "request_seq": 1})
    p.cycles(0.1)
    assert b.arbiter.lease.client_id == "op2"
    p.pressed = True
    p.back()
    p.cycles(0.7)  # within the other page's lease: it sends no echo here
    assert b.arbiter.lease.client_id == "op2" and p.st["hand_back"] is None and not b.arbiter.armed


def test_a_stop_pressed_in_the_silence_is_a_stop(run):
    r, p, _rows = _hand_drive(run)
    p.away = True
    p.cycles(1.5)
    p.c.stop()  # waits in the tunnel with the rest
    p.back()
    p.cycles(3.0)
    assert r.b.arbiter.mode == "STOPPED" and p.st["hand_back"] is None and r.b.core.phase != "ready"
