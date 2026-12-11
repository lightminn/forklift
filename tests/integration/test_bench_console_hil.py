"""The bench console's back end (plan 2026-11-27 3, 3.1 B1) against the firmware core built as the bench image on the
fake board (``mcu_model --bench 1``, pty). A browser stand-in speaks the console protocol on the channels: the lease,
the tick echo, the requests through the ledger. It proves the run's order (BENCH_SET, BENCH_ARM, the axis's zero, the
duty, one zero, the board's own stop), the three cancellations (STOP, the lease, the connection), the refusals, the
record and the clear -- not currents or speeds of a real motor (the model's plant is synthetic). The model's command
validity is the board's 150 ms; the pty's timing is the host's scheduler, so no settling timing is judged here."""

import dataclasses
import json
import os
import signal
import subprocess
import sys
import time
import tty
from pathlib import Path

import pytest

from forklift_core.mcu_link.messages import (BenchCountState, BenchDriveState, BenchRunFlag, FaultFlag, Mode,
                                             StateFlag)
from forklift_core.plant.mcu_host import HostEvent

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "tools"))
sys.path.insert(0, str(REPO / "tests" / "integration"))
import bench_console  # noqa: E402
from real_mcu_link import BenchTtyLink  # noqa: E402
from test_bringup_tool import mcu_model  # noqa: E402,F401 -- the module-scoped model build

BENCH5 = "forklift-mcu commission OPEN model rec=00000000 lim=lr1 bench16"  # what the bench9 model says


class PtyDevice:
    """The console's device on a pty master: one opening (the product told once), then reads and gated writes."""

    def __init__(self, fd: int, product: str) -> None:
        self.fd, self.product = fd, product
        self.link = None
        self.opened = False
        self.extra_events: list = []

    def attach(self, console) -> None:
        self.link = BenchTtyLink(self.fd, gate=console.gate)

    def receive(self, host, now):
        events, self.extra_events = self.extra_events, []
        if not self.opened:
            self.opened = True
            events.append(HostEvent("connected", {"path": "pty", "product": self.product}))
            events += host.link_identity(self.product)
        data = self.link.read_available()
        if data:
            events += host.on_bytes(data, now)
        events += host.tick(now)
        return events

    def transmit(self, host, now):
        self.link.pump_writes(host, now)
        return []


class Model:
    def __init__(self, exe, *extra):
        self.master, self.slave = os.openpty()
        tty.setraw(self.slave)
        os.set_blocking(self.master, False)
        argv = [str(exe), "--link", os.ttyname(self.slave), "--commission-build", "1", "--bench", "1"]
        self.proc = subprocess.Popen(argv + list(extra), stdout=subprocess.PIPE)
        # the model's own product (bench console plan 4.5 A1c decision 2): the rigs run only against a bench8 model
        from forklift_core.plant import bench_limits

        self.product = bench_limits.read_model_product(self.proc.stdout.fileno())
        if not bench_limits.bench_image(self.product):
            self.close()  # no child or pty outlives a refused model (Codex A1c-1 r1 P2-5)
            raise AssertionError(f"the model is not this tool's bench image: {self.product!r}")

    def close(self):
        self.proc.send_signal(signal.SIGTERM)
        self.proc.wait(timeout=5)
        self.proc.stdout.close()
        os.close(self.master)
        os.close(self.slave)


class Browser:
    """The console page's protocol on the channels (no server): lease, echo, requests with the connection's token."""

    def __init__(self, console, client="laptop", conn="c1"):
        self.c, self.client, self.conn = console, client, conn
        self.token = console.channels.issue_token()
        console.channels.connect(conn, client, True, self.token)
        self.seq = 0
        self.lease_id = None
        self.replies: dict = {}
        self.results: list = []
        self.clears: list = []
        self.echo = True
        self.peers: list = []  # other tabs on the same channels: the messages for them are handed on

    def send(self, kind, *, leased=True, seq=None, request_id=None, **fields):
        if seq is None:
            self.seq += 1
            seq = self.seq
        rid = request_id or f"{kind}-{seq}"
        msg = {"t": kind, "request_id": rid, "session_epoch": self.c.epoch, "request_token": self.token,
               "request_seq": seq, **fields}
        if leased:
            msg.setdefault("lease_id", self.lease_id)
            msg.setdefault("control_gen", self.c.arbiter.control_gen)
        self.c.channels.message(self.conn, self.client, msg)
        return rid

    def pump(self):
        for conn, msg in self.c.channels.take_out():
            for tab in [self] + self.peers:
                if conn in (None, tab.conn):
                    tab._take(msg)

    def _take(self, msg):
        if True:
            t = msg.get("t")
            if t in ("ack", "reject"):
                self.replies[msg.get("request_id")] = msg
                if t == "ack" and msg.get("of") == "lease_request":
                    self.lease_id = msg["lease_id"]
            elif t == "tick" and self.echo and self.lease_id is not None:
                self.c.channels.message(self.conn, self.client, {
                    "t": "echo", "session_epoch": self.c.epoch, "lease_id": self.lease_id,
                    "echo": {"state_seq": msg["state_seq"], "token": msg["token"]}})
            elif t == "bench_result":
                self.results.append(msg)
            elif t == "clear_result":
                self.clears.append(msg)


@pytest.fixture
def rig(mcu_model, tmp_path):  # noqa: F811
    made = []

    def make(*extra, product=None, handover=None):
        m = Model(mcu_model, *extra)
        made.append(m)
        dev = PtyDevice(m.master, m.product if product is None else product)  # the model's own, unless a test overrides
        c = bench_console.BenchConsole(dev, runs_root=tmp_path / "runs", handover=handover)
        dev.attach(c)
        b = Browser(c)

        def run_until(pred, timeout=5.0):
            end = time.monotonic() + timeout
            while time.monotonic() < end:
                c.cycle()
                b.pump()
                if pred():
                    return True
                time.sleep(bench_console.CYCLE_S)
            return False

        assert run_until(lambda: c.not_ready() is None, 5.0), c.not_ready()
        b.send("lease_request", leased=False, seq=None)
        assert run_until(lambda: b.lease_id is not None, 2.0)
        return c, b, run_until

    yield make
    for m in made:
        m.close()


def written_kinds(c):
    return [k for _seq, (k, _ns) in sorted(c.written.items(), key=lambda kv: kv[1][1])]


def record_rows(res):
    return [json.loads(x) for x in (Path(res["record"]) / "run.jsonl").read_text().splitlines()]


def assert_stopped_in_time(res, axis=0, bound_s=0.2):
    """Plan 3 HIL acceptance: after the cancellation no non-zero frame is written, and the axis's duty in STATE is
    zero within the command validity (150 ms) plus a margin after the last non-zero command written."""
    rows = record_rows(res)
    stop = next(r for r in rows if r.get("t") == "stop")
    nonzero = [r for r in rows if r.get("t") == "written" and r.get("kind") == "COMMISSION" and r.get("duty_e4")]
    assert not [r for r in nonzero if r["host_ns"] > stop["host_ns"]], "a non-zero COMMISSION after the cancel"
    assert nonzero, "the run never drove: nothing to bound"
    assert any(r.get("t") == "state" and r["duty_e4"][axis] != 0 for r in rows), "the board never reported the duty"
    last = nonzero[-1]["host_ns"]
    zero = next(r for r in rows if r.get("t") == "state" and r["host_ns"] > last and r["duty_e4"][axis] == 0)
    assert zero["host_ns"] - last <= bound_s * 1e9, (zero["host_ns"] - last) / 1e9


RUN = dict(axis="L", duty=0.1, seconds=0.6, power_switch_in_hand=True)


def test_a_wheel_run_drives_ends_with_one_zero_and_the_boards_own_stop(rig):
    c, b, run_until = rig()
    rid = b.send("bench_run", **RUN)
    assert run_until(lambda: b.results, 6.0), b.replies
    res = b.results[-1]
    assert b.replies[rid]["t"] == "ack"
    assert res["closed"] == "ended" and res["stop_reason"] == "end_zero" and res["cleanup_confirmed"], res
    assert res["verdict"]["run_cleanup"]["ok"], res
    kinds = written_kinds(c)
    assert "ARM" not in kinds and kinds.index("BENCH_SET") < kinds.index("BENCH_ARM")
    assert "DISARM" not in kinds  # the board stopped itself
    assert c.host.state.mode == Mode.DISARMED
    d = Path(res["record"])
    rows = [json.loads(x) for x in (d / "run.jsonl").read_text().splitlines()]
    assert rows[0]["t"] == "request" and any(r["t"] == "state" for r in rows) and rows[-1]["t"] == "result"
    assert json.loads((d / "result.json").read_text())["run_id"] == res["run_id"]


def test_a_steering_run_with_its_range_off(rig):
    c, b, run_until = rig()
    b.send("bench_run", axis="M", duty=0.2, seconds=1.0, bypass=["steer_range"], bench_duty_max=0.25,
           bench_time_max=5.0, power_switch_in_hand=True)
    assert run_until(lambda: b.results, 6.0), b.replies
    res = b.results[-1]
    assert res["closed"] == "ended" and res["verdict"]["run_cleanup"]["ok"], res
    assert res["bypass_mcu"] == ["steer_range"] and res["bench_set"]["time_ms"][2] == 5000


def test_a_shared_stop_mid_drive_ends_with_a_zero_and_no_disarm(rig):
    c, b, run_until = rig()
    b.send("bench_run", axis="L", duty=0.1, seconds=1.4, power_switch_in_hand=True)
    assert run_until(lambda: c.run is not None and c.run.nonzero_written and c.host.state.duty_e4[0] != 0, 4.0)
    n_before = len(c.written)
    b.c.channels.message(b.conn, b.client, {"t": "stop", "request_id": "S1", "source": "console"})
    assert run_until(lambda: b.results, 4.0)
    res = b.results[-1]
    assert res["aborted"] == "stop" and res["stop_reason"] == "end_zero" and res["cleanup_confirmed"], res
    assert_stopped_in_time(res)
    after = [k for _s, (k, _n) in sorted(list(c.written.items())[n_before:], key=lambda kv: kv[1][1])]
    assert "DISARM" not in after  # driving: the zero ends it, the board brakes and disarms itself
    assert c.arbiter.mode == "PAUSED"  # the bench released the STOPPED lock once the stop was confirmed


def test_a_lost_lease_cancels_the_run(rig):
    c, b, run_until = rig()
    b.send("bench_run", axis="L", duty=0.1, seconds=1.4, power_switch_in_hand=True)
    assert run_until(lambda: c.run is not None and c.run.nonzero_written and c.host.state.duty_e4[0] != 0, 4.0)
    b.echo = False  # the heartbeat stops
    assert run_until(lambda: b.results, 4.0)
    res = b.results[-1]
    assert res["aborted"] in ("lease_expired", "lease_lost") and res["cleanup_confirmed"], res
    assert_stopped_in_time(res)


def test_a_lost_connection_cancels_the_run(rig):
    c, b, run_until = rig()
    b.send("bench_run", axis="L", duty=0.1, seconds=1.4, power_switch_in_hand=True)
    assert run_until(lambda: c.run is not None and c.run.nonzero_written and c.host.state.duty_e4[0] != 0, 4.0)
    c.channels.disconnect(b.conn, b.client)
    assert run_until(lambda: c.last_result is not None, 4.0)
    res = c.last_result
    assert res["aborted"] in ("lease_lost", "disconnected") and res["cleanup_confirmed"], res
    assert_stopped_in_time(res)


def test_a_bench_stop_before_the_arm_cancels_with_nothing_armed(rig):
    c, b, run_until = rig()
    b.send("bench_run", **RUN)
    b.send("bench_stop")
    assert run_until(lambda: b.results, 4.0)
    res = b.results[-1]
    assert res["closed"] == "no_drive" and not res["verdict"]["run_cleanup"]["ok"]
    assert "BENCH_ARM" not in written_kinds(c)


@pytest.mark.parametrize("fields,why", [
    (dict(bypass=["kth_invalid"]), "M or H"),  # A2-2: open on steering and lift, never on a wheel
    (dict(mode="hold"), "hold: an object"),
    (dict(axis="L", source="kth"), "mt for a wheel"),  # A1c-3: a wheel's measured source is MT, never KTH
    (dict(stop={"turns": 1}, count_sign=1, source="none"), "distance: source mt"),
    (dict(power_switch_in_hand="true"), "power_switch_in_hand: true or false"),
    (dict(absent=["L"]), "absent"),
])
def test_refusals_before_anything_is_sent(rig, fields, why):
    c, b, run_until = rig()
    rid = b.send("bench_run", **{**RUN, **fields})
    assert run_until(lambda: rid in b.replies, 2.0)
    rep = b.replies[rid]
    assert rep["t"] == "reject" and why in rep.get("detail", ""), rep
    assert not {"BENCH_SET", "BENCH_ARM"} & set(written_kinds(c))


def test_a_second_run_while_one_runs_is_busy_and_a_resend_is_not_a_second_run(rig):
    c, b, run_until = rig()
    rid = b.send("bench_run", **RUN)
    assert run_until(lambda: rid in b.replies, 2.0)
    b.send("bench_run", seq=b.seq, request_id=rid, **RUN)  # the page's resend of the same request
    other = b.send("bench_run", **RUN)
    assert run_until(lambda: other in b.replies, 2.0)
    assert b.replies[other]["reason"] == "busy_running"
    assert run_until(lambda: b.results, 6.0)
    run_until(lambda: False, 0.3)
    assert len(b.results) == 1


def test_clear_faults_needs_a_latched_board_and_a_cause(rig):
    c, b, run_until = rig()
    rid = b.send("clear_faults", cause="")
    assert run_until(lambda: rid in b.replies, 2.0) and b.replies[rid]["detail"] == "cause: required"
    rid = b.send("clear_faults", cause="test")
    assert run_until(lambda: rid in b.replies, 2.0) and b.replies[rid]["reason"] == "not_latched"


def test_a_fault_is_cleared_through_a_disarm_then_the_clear(rig):
    c, b, run_until = rig("--fault-at-ms", "300")
    assert run_until(lambda: c.host.state is not None and c.host.state.mode == Mode.FAULT, 3.0)
    rid = b.send("clear_faults", cause="model fault")
    assert run_until(lambda: b.clears, 6.0), b.replies
    out = b.clears[-1]
    assert b.replies[rid]["t"] == "ack" and out["before"]["mode"] == "FAULT"
    assert out["result"] in ("cleared", "unconfirmed", "not_ready"), out  # the model's fault may persist
    kinds = written_kinds(c)
    assert kinds.index("DISARM") < kinds.index("CLEAR_FAULTS")


def test_the_stream_carries_the_generation_and_the_lease(rig):
    c, b, run_until = rig()
    run_until(lambda: False, 0.1)
    st = [m for m in c.messages if m.get("t") == "bench_state"][-1]
    assert st["control_gen"] == c.arbiter.control_gen and st["lease"]["client_id"] == "laptop"
    assert st["product"] == BENCH5 and st["ready"] and st["board"]["mode"] == "DISARMED"
    json.dumps(st, allow_nan=False)  # no NaN reaches the shared encoder


def test_another_bench_generation_is_never_ready(mcu_model, tmp_path):  # noqa: F811
    m = Model(mcu_model)
    try:
        dev = PtyDevice(m.master, "forklift-mcu commission OPEN v0-test rec=0 lim=lr1 bench4")
        c = bench_console.BenchConsole(dev, runs_root=tmp_path / "runs")
        dev.attach(c)
        end = time.monotonic() + 2.0
        while time.monotonic() < end:
            c.cycle()
            time.sleep(0.002)
        assert c.not_ready() == "bench_refused:not_bench6_image"
    finally:
        m.close()


def test_a_cut_transmit_stops_the_board_by_its_command_expiry(rig):
    """HIL acceptance (3): the Jetson's writes stop mid-drive; the board's 150 ms expiry ends the run."""
    c, b, run_until = rig()
    b.send("bench_run", **{**RUN, "seconds": 1.4})
    assert run_until(lambda: c.run is not None and c.run.phase == "drive", 4.0)
    run_until(lambda: False, 0.1)
    c.dev.transmit = lambda host, now: []  # nothing reaches the board from here
    assert run_until(lambda: b.results, 5.0)
    res = b.results[-1]
    assert res["stop_reason"] == "command_timeout" and not res["verdict"]["run_cleanup"]["ok"], res
    assert c.host.state.mode in (Mode.DISARMED, Mode.FAULT)
    rows = record_rows(res)
    last = [r for r in rows if r.get("t") == "written" and r.get("kind") == "COMMISSION" and r.get("duty_e4")][-1]
    zero = next(r for r in rows if r.get("t") == "state" and r["host_ns"] > last["host_ns"] and r["duty_e4"][0] == 0)
    assert zero["host_ns"] - last["host_ns"] <= 0.25e9  # the board's own 150 ms expiry, with the pty's margin


def test_a_short_written_command_then_stop_is_never_taken(rig):
    """A non-zero COMMISSION written up to just before its delimiter, then STOP, then EAGAIN: abandoned, the poison
    follows, the board never names its seq, and the run closes with the board stopped (plan 3 partial writes)."""
    c, b, run_until = rig()
    b.send("bench_run", **{**RUN, "seconds": 1.4})
    assert run_until(lambda: c.run is not None and c.run.phase == "drive", 4.0)
    state = {"seq": None, "calls": 0}
    real_write = os.write

    def writer(fd, data):
        cur = c.dev.link._cur
        if state["seq"] is None and cur is not None and cur.kind == "COMMISSION" and cur.nonzero \
                and bytes(data) == bytes(cur.data):
            state["seq"] = int(cur.seq) & 0xFFFF
            b.c.channels.message(b.conn, b.client, {"t": "stop", "request_id": "S1", "source": "console"})
            return real_write(fd, data[:-1])  # everything but the delimiter
        if state["seq"] is not None and state["calls"] < 2 and cur is not None:
            state["calls"] += 1
            raise BlockingIOError
        return real_write(fd, data)

    c.dev.link._write = writer
    assert run_until(lambda: b.results, 5.0)
    assert state["seq"] is not None
    res = b.results[-1]
    assert res["aborted"] == "stop" and c.host.state.mode == Mode.DISARMED, res
    assert c.dev.link.abandoned >= 1
    rows = [json.loads(x) for x in (Path(res["record"]) / "run.jsonl").read_text().splitlines()]
    assert not any(r.get("t") == "state" and r["last_rx_seq"] == state["seq"] for r in rows)


def test_a_reopening_mid_drive_sends_nothing_until_a_pair_after_the_boundary(rig):
    """The board ends its arming at a connection boundary itself: the console sends no DISARM or zero after it. The
    model keeps its connection generation (no reopening of its own), so no pair after the boundary ever comes and the
    run closes unconfirmed -- with not one frame written after the boundary."""
    c, b, run_until = rig()
    b.send("bench_run", **{**RUN, "seconds": 1.4})
    assert run_until(lambda: c.run is not None and c.run.phase == "drive", 4.0)
    c.dev.extra_events.append(HostEvent("connected", {"path": "pty", "product": BENCH5}))
    assert run_until(lambda: c.run is None or c.run.link_reopened, 1.0)
    n = len(c.written)
    assert run_until(lambda: b.results, 8.0)
    assert len(c.written) == n
    assert not b.results[-1]["verdict"]["run_cleanup"]["ok"]


def test_a_steering_run_leaving_its_window_stops(rig):
    c, b, run_until = rig()
    v = c.host.state.steering_rad
    b.send("bench_run", axis="M", duty=0.15, seconds=1.4, window=[v - 0.02, v + 0.02], bench_duty_max=0.15,
           bench_time_max=2.0, power_switch_in_hand=True)
    assert run_until(lambda: b.results, 6.0), b.replies
    res = b.results[-1]
    assert (res["aborted"] or "").startswith("window"), res
    assert c.host.state.mode == Mode.DISARMED


def test_a_second_tab_without_the_lease_is_refused(rig):
    c, b, run_until = rig()
    other = Browser(c, client="tablet", conn="c2")
    b.peers.append(other)
    run_until(lambda: False, 0.05)
    rid = other.send("bench_run", leased=False, lease_id="none", control_gen=c.arbiter.control_gen, **RUN)
    assert run_until(lambda: rid in other.replies, 2.0)
    assert other.replies[rid]["t"] == "reject" and other.replies[rid]["reason"] in ("no_lease", "stale_lease")


def test_no_record_no_run(rig, tmp_path):
    c, b, run_until = rig()
    c.runs_root = tmp_path / "a_file"
    c.runs_root.write_text("not a directory")
    rid = b.send("bench_run", **RUN)
    assert run_until(lambda: rid in b.replies, 2.0)
    assert b.replies[rid]["reason"] == "record_unavailable" and "BENCH_SET" not in written_kinds(c)


def test_a_record_write_failure_mid_drive_cancels_and_stops(rig):
    c, b, run_until = rig()
    b.send("bench_run", **{**RUN, "seconds": 1.4})
    assert run_until(lambda: c.run is not None and c.run.phase == "drive", 4.0)

    def broken(_s):
        raise OSError("disk full")

    c.run.rec._f.write = broken
    assert run_until(lambda: b.results, 5.0)
    res = b.results[-1]
    assert (res["aborted"] or "").startswith("record_error") and c.host.state.mode == Mode.DISARMED, res


def test_a_stop_right_after_the_arm_went_out_lets_the_arming_zero_land_and_never_drives(rig):
    """ARM written -> STOP before the ARMED STATE -> the host's arming zero must still go out (else the arming stays
    open), then the stop zero / DISARM: no non-zero COMMISSION, the board ends DISARMED (round 3 P1-2)."""
    c, b, run_until = rig()
    b.send("bench_run", **RUN)
    assert run_until(lambda: c.run is not None and c.run.arm_written_ns is not None, 4.0)
    b.c.channels.message(b.conn, b.client, {"t": "stop", "request_id": "S1", "source": "console"})
    assert run_until(lambda: b.results, 5.0)
    res = b.results[-1]
    assert res["closed"] == "no_drive" and res["aborted"] == "stop", res
    assert c.host.state.mode == Mode.DISARMED
    rows = record_rows(res)
    commissions = [r for r in rows if r.get("t") == "written" and r.get("kind") == "COMMISSION"]
    assert any(r["axis"] == 0 and r["duty_e4"] == 0 for r in commissions), commissions  # the arming zero went out
    assert not any(r["duty_e4"] != 0 for r in commissions), commissions
    # the stop's own zero was taken while preparing, so the run's DISARM ended it, its answer confirmed
    assert any(r.get("t") == "written" and r.get("kind") == "DISARM" for r in rows)
    assert res["cleanup_confirmed"], res


def test_a_reopening_whose_new_generation_shows_up_late_closes_and_the_next_run_goes(rig):
    """The pair after the boundary arrives late (injected: the model keeps its generation, so the boundary is taken
    as coming from another one): nothing is sent before it, the run closes once the board shows it stopped, and the
    next request runs normally."""
    c, b, run_until = rig()
    b.send("bench_run", **{**RUN, "seconds": 1.4})
    assert run_until(lambda: c.run is not None and c.run.nonzero_written, 4.0)  # the board drives now
    c.dev.extra_events.append(HostEvent("connected", {"path": "pty", "product": BENCH5}))
    assert run_until(lambda: c.run is None or c.run.link_reopened, 1.0)
    n = len([1 for v in c.fate.values() if v == "written"])
    run_until(lambda: False, 0.2)  # no pair after the boundary yet: nothing is written
    assert len([1 for v in c.fate.values() if v == "written"]) == n
    boot, gen = c.last_seen
    c.boundary_from = (boot, (gen + 1) & 0xFF)  # the board's new generation, as a real reopening would show
    assert run_until(lambda: b.results, 6.0)
    res = b.results[-1]
    assert res["aborted"] == "link_reopened" and res["stop_reason"] == "command_timeout", res
    assert res["cleanup_confirmed"], res
    rid = b.send("bench_run", **RUN)
    assert run_until(lambda: len(b.results) == 2, 6.0), b.replies.get(rid)
    assert b.results[-1]["verdict"]["run_cleanup"]["ok"], b.results[-1]


def test_an_idle_stop_is_released_once_the_board_shows_it_stopped(rig):
    c, b, run_until = rig()
    b.c.channels.message(b.conn, b.client, {"t": "stop", "request_id": "S9", "source": "console"})
    gen = c.arbiter.control_gen
    rid = b.send("bench_run", control_gen=gen + 1, **RUN)  # a start sent with the STOP, before its release
    assert run_until(lambda: rid in b.replies, 1.0)
    assert b.replies[rid]["reason"] in ("stopped", "stale_control"), b.replies[rid]
    assert run_until(lambda: c.arbiter.mode == "PAUSED", 1.0)
    rid2 = b.send("bench_run", **RUN)  # asked again after the release: it runs
    assert run_until(lambda: b.results, 6.0), b.replies.get(rid2)
    assert b.results[-1]["verdict"]["run_cleanup"]["ok"], b.results[-1]


def test_the_result_carries_the_peak_current_from_the_runs_states(rig):
    c, b, run_until = rig()
    b.send("bench_run", **RUN)
    assert run_until(lambda: b.results, 6.0)
    res = b.results[-1]
    rows = record_rows(res)
    peak = [max(abs(r["current_ma"][k]) for r in rows if r.get("t") == "state") for k in range(4)]
    assert res["peak_current_ma"] == peak


@pytest.mark.parametrize("sig", [signal.SIGINT, signal.SIGTERM])
def test_ctrl_c_or_sigterm_ends_the_model_console_cleanly(mcu_model, tmp_path, sig):  # noqa: F811
    """Both signals only ask (Codex C round 4 P1): the loop ends at a cycle boundary, exit 0, the model child gone."""
    import select

    log = tmp_path / "err.txt"
    with open(log, "w") as err:
        proc = subprocess.Popen([sys.executable, str(REPO / "tools" / "bench_console.py"), "--model", str(mcu_model),
                                 "--port", "0", "--runs-root", str(tmp_path / "runs")],
                                stdout=subprocess.PIPE, stderr=err, text=True,
                                env={**os.environ, "PYTHONPATH": f"{REPO / 'src'}:{REPO}"})
        try:
            line, end, fd = b"", time.monotonic() + 10.0, proc.stdout.fileno()  # the whole start line, bounded
            while b"\n" not in line and time.monotonic() < end:
                if select.select([fd], [], [], max(0.0, end - time.monotonic()))[0]:
                    chunk = os.read(fd, 4096)
                    if not chunk:
                        break
                    line += chunk
            line = line.decode(errors="replace")
            assert line.endswith("\n") and json.loads(line).get("t") == "started", (line, log.read_text())
            time.sleep(0.5)
            assert proc.poll() is None, log.read_text()  # alive when the signal goes
            proc.send_signal(sig)
            assert proc.wait(timeout=10) == 0
        finally:
            if proc.poll() is None:
                proc.kill()
                proc.wait(timeout=5)
            proc.stdout.close()
    out = subprocess.run(["pgrep", "-f", f"{mcu_model} --link"], capture_output=True, text=True)
    assert out.stdout.strip() == ""


def test_a_model_ending_after_its_first_state_is_one_lost_device(mcu_model, tmp_path):  # noqa: F811
    from forklift_core.plant.mcu_host import HostEvent  # noqa: F401

    holder = {}
    dev = bench_console.ModelDevice(str(mcu_model), gate=lambda f, w: holder["c"].gate(f, w))
    c = bench_console.BenchConsole(dev, runs_root=tmp_path / "runs")
    holder["c"] = c
    events = []
    real = c._device_event
    c._device_event = lambda e, now: (events.append(e.kind), real(e, now))
    try:
        end = time.monotonic() + 5.0
        while c.not_ready() is not None and time.monotonic() < end:
            c.cycle()
            time.sleep(0.002)
        assert c.not_ready() is None
        dev.proc.terminate()
        dev.proc.wait(timeout=5)
        for _ in range(5):
            c.cycle()
        assert events.count("disconnected") == 1 and c.not_ready() is not None
    finally:
        dev.close()


def test_an_exit_while_driving_with_the_board_silent_still_records_the_run(rig):
    """The tool stopped mid-drive and the board went silent (a terminal Ctrl-C can end both): the run is closed at the
    exit deadline with a record, never left without one (Codex C round 5 P2-1)."""
    c, b, run_until = rig()
    b.send("bench_run", **{**RUN, "seconds": 1.4})
    assert run_until(lambda: c.run is not None and c.run.nonzero_written, 4.0)
    record = c.run.rec.dir
    c.dev.receive = lambda host, now: host.tick(now)  # nothing more comes from the board
    bench_console.shutdown(c, wait_s=0.5)
    assert c.run is None
    res = json.loads((record / "result.json").read_text())
    assert res["aborted"] == "tool_exit", res  # the first cause; the verdict says the cleanup went unconfirmed
    assert not res["verdict"]["run_cleanup"]["ok"] and "cleanup_unconfirmed" in res["verdict"]["run_cleanup"]["why"], res


def test_a_clear_with_no_state_after_its_clear_is_unconfirmed_not_refused(rig):
    """CLEAR sent, then not one STATE: the clear closes 'unconfirmed', its 'after' empty -- never 'not_cleared' from a
    sample made before the CLEAR (Codex C round 5 P2-2)."""
    c, b, run_until = rig("--fault-at-ms", "300")
    assert run_until(lambda: c.host.state is not None and c.host.state.mode == Mode.FAULT, 3.0)
    b.send("clear_faults", cause="model fault")
    assert run_until(lambda: c.clear is not None and c.clear.clear_seq is not None
                     and c.clear.clear_seq in c.written, 4.0)
    c.dev.receive = lambda host, now: host.tick(now)  # the board silent from the CLEAR on
    assert run_until(lambda: b.clears, 4.0)
    out = b.clears[-1]
    assert out["result"] == "unconfirmed" and out["after"] is None, out


def _after_the_clear_went_out(c, b, run_until):
    assert run_until(lambda: c.host.state is not None and c.host.state.mode == Mode.FAULT, 3.0)
    b.send("clear_faults", cause="model fault")
    assert run_until(lambda: c.clear is not None and c.clear.clear_seq is not None
                     and c.clear.clear_seq in c.written, 4.0)
    c.dev.receive = lambda host, now: host.tick(now)  # the board silent from here: only the injected STATE counts
    return c.host.state


def test_a_state_made_before_the_clear_but_received_after_it_does_not_decide(rig):
    """A STATE the board made before it read the CLEAR, arriving after the CLEAR went out, says nothing of the CLEAR:
    the clear is 'unconfirmed' with no 'after' (Codex C round 6 P2)."""
    c, b, run_until = rig("--fault-at-ms", "300")
    st = _after_the_clear_went_out(c, b, run_until)
    late = dataclasses.replace(st, mcu_time_us=st.mcu_time_us + 1)  # still FAULT, last_rx_seq the DISARM's
    c.host._state, c.host._state_rx_ns = late, int(c.clock())
    assert run_until(lambda: b.clears, 4.0)
    out = b.clears[-1]
    assert out["result"] == "unconfirmed" and out["after"] is None, out


def test_a_board_out_of_fault_without_this_clears_echo_is_unconfirmed(rig):
    """Out of FAULT with another seq in last_rx_seq: some CLEAR worked -- an old host's late one can (contract 8.4) --
    but nothing ties it to this request, so it is 'unconfirmed', what was seen in its why (Codex C round 7 P2-1)."""
    c, b, run_until = rig("--fault-at-ms", "300")
    st = _after_the_clear_went_out(c, b, run_until)
    after = dataclasses.replace(st, mcu_time_us=st.mcu_time_us + 1000, mode=Mode.DISARMED,
                                last_rx_seq=(c.clear.clear_seq + 3979) & 0xFFFF,
                                flags=st.flags | StateFlag.DRIVERS_READY, fault_flags=FaultFlag(0))
    c.host._state, c.host._state_rx_ns = after, int(c.clock())
    assert run_until(lambda: b.clears, 4.0)
    out = b.clears[-1]
    assert out["result"] == "unconfirmed" and out["after"] is None and "DISARMED" in out["why"], out


def test_a_link_change_after_the_clear_went_out_is_unconfirmed_not_refused(rig):
    """The CLEAR written whole, then the link lost: the board may have taken it, so 'unconfirmed' with no 'after'
    (Codex C round 7 P2-2)."""
    c, b, run_until = rig("--fault-at-ms", "300")
    _after_the_clear_went_out(c, b, run_until)
    c.conn += 1  # the link the request was bound to is gone
    assert run_until(lambda: b.clears, 4.0)
    out = b.clears[-1]
    assert out["result"] == "unconfirmed" and out["after"] is None, out


def _inject_pair(c, st, bst):
    c.host._state, c.host._state_rx_ns = st, int(c.clock())
    c._on_state(st, c.host._state_rx_ns)  # as the host does for every STATE it accepts
    if bst is not None:
        c.host.bench_state, c.host.bench_state_rx_ns, c.host.bench_state_boot = bst, int(c.clock()), st.boot_id
        c.host.bench_state_of = st


def test_a_new_board_generation_before_the_clear_refuses_it_with_no_after(rig):
    """The board's connection generation changes on the same opening before the CLEAR goes out: refused, and the new
    generation's STATE is not the request's 'after' (Codex C round 8 P2)."""
    c, b, run_until = rig("--fault-at-ms", "300")
    assert run_until(lambda: c.host.state is not None and c.host.state.mode == Mode.FAULT
                     and c.host.bench_state_of is c.host.state, 3.0)
    c.dev.receive = lambda host, now: host.tick(now)  # the board silent: only the injected pair counts
    st, bst = c.host.state, c.host.bench_state
    b.send("clear_faults", cause="model fault")
    assert run_until(lambda: c.clear is not None, 2.0)
    new = dataclasses.replace(st, mcu_time_us=st.mcu_time_us + 1000, mode=Mode.DISARMED)
    _inject_pair(c, new, dataclasses.replace(bst, conn_gen=(bst.conn_gen + 1) & 0xFFFFFFFF))
    assert run_until(lambda: b.clears, 4.0)
    out = b.clears[-1]
    assert out["result"] == "refused" and out["after"] is None, out


def test_a_state_whose_pair_is_not_in_yet_never_clears(rig):
    """After the CLEAR's echo, a ready DISARMED STATE whose BENCH_STATE has not come in (the host reads the pair in two)
    may be of a new generation: the clear is not decided on it (Codex C round 8 P2)."""
    c, b, run_until = rig("--fault-at-ms", "300")
    assert run_until(lambda: c.host.state is not None and c.host.state.mode == Mode.FAULT, 3.0)
    b.send("clear_faults", cause="model fault")
    assert run_until(lambda: c.clear is None or c.clear.phase == "ready", 6.0)
    if c.clear is None:
        pytest.skip("the model cleared within one read")  # nothing left to decide
    c.dev.receive = lambda host, now: host.tick(now)
    st = c.host.state
    new = dataclasses.replace(st, mcu_time_us=st.mcu_time_us + 1000, mode=Mode.DISARMED,
                              flags=st.flags | StateFlag.DRIVERS_READY, fault_flags=FaultFlag(0))
    _inject_pair(c, new, None)  # its pair not in: bench_state_of is still the older STATE
    assert run_until(lambda: b.clears, 6.0)
    out = b.clears[-1]
    assert out["result"] != "cleared" and out["after"] is None, out


def test_the_clear_is_not_written_on_a_state_whose_pair_is_not_in(rig):
    """The CLEAR's bytes go out only on the latest STATE's own pair: a newer STATE with its BENCH_STATE not in yet (a
    new generation is possible) holds the frame, refusing nothing; its pair arriving frees it (Codex C round 9 P2-1)."""
    from types import SimpleNamespace

    c, b, run_until = rig("--fault-at-ms", "300")
    assert run_until(lambda: c.host.state is not None and c.host.state.mode == Mode.FAULT
                     and c.host.bench_state_of is c.host.state, 3.0)
    c.dev.receive = lambda host, now: host.tick(now)
    st, bst = c.host.state, c.host.bench_state
    b.send("clear_faults", cause="model fault")
    assert run_until(lambda: c.clear is not None, 2.0)
    c.clear.clear_seq = 4321
    frame = SimpleNamespace(kind="CLEAR_FAULTS", seq=4321, expires_ns=None, nonzero=False, echo=None, generation=0)
    assert c.frame_allowed(frame)
    newer = dataclasses.replace(st, mcu_time_us=st.mcu_time_us + 1000)
    c.host._state, c.host._state_rx_ns = newer, int(c.clock())  # its pair not in
    assert not c.frame_allowed(frame)
    _inject_pair(c, newer, dataclasses.replace(bst, conn_gen=(bst.conn_gen + 1) & 0xFFFFFFFF))
    assert not c.frame_allowed(frame)  # its pair names a new generation: the request no longer holds
    _inject_pair(c, newer, bst)
    assert c.frame_allowed(frame)
    bench_console.shutdown(c, wait_s=0.0)  # the request closed with its record


def test_an_echo_pair_followed_in_the_same_read_by_a_newer_state_is_kept(rig):
    """CLEAR echo STATE + its BENCH_STATE + a newer STATE naming a later frame, in one read: the echo of the completed
    pair is kept, and the clear goes on to its ready check (Codex C round 9 P2-2)."""
    c, b, run_until = rig("--fault-at-ms", "300")
    st = _after_the_clear_went_out(c, b, run_until)
    bst = c.host.bench_state
    echo = dataclasses.replace(st, mcu_time_us=st.mcu_time_us + 500, mode=Mode.BOOT, last_rx_seq=c.clear.clear_seq,
                               fault_flags=FaultFlag(0))
    _inject_pair(c, echo, bst)
    newer = dataclasses.replace(echo, mcu_time_us=echo.mcu_time_us + 500, last_rx_seq=(c.clear.clear_seq + 7) & 0xFFFF)
    _inject_pair(c, newer, dataclasses.replace(bst))  # a second completed pair in the same read (round 10 P2-2)
    assert run_until(lambda: c.clear is None or c.clear.phase == "ready", 2.0)
    assert c.clear is not None and c.clear.phase == "ready"
    ready = dataclasses.replace(newer, mcu_time_us=newer.mcu_time_us + 500, mode=Mode.DISARMED,
                                flags=newer.flags | StateFlag.DRIVERS_READY)
    _inject_pair(c, ready, bst)
    assert run_until(lambda: b.clears, 2.0)
    assert b.clears[-1]["result"] == "cleared", b.clears[-1]


def test_a_state_received_before_the_clear_went_out_is_not_its_echo(rig):
    """A STATE naming the CLEAR's seq but received before the CLEAR's last byte went out is not its reply; one received
    after is (Codex C round 10 P2-1)."""
    c, b, run_until = rig("--fault-at-ms", "300")
    st = _after_the_clear_went_out(c, b, run_until)
    seq = c.clear.clear_seq
    t_written = c.written[seq][1]
    c.clear.echoed.discard(seq)
    named = dataclasses.replace(st, mcu_time_us=st.mcu_time_us + 10, last_rx_seq=seq)
    c._on_state(named, t_written - 1)
    assert seq not in c.clear.echoed
    c._on_state(dataclasses.replace(named, mcu_time_us=named.mcu_time_us + 10), t_written + 1)
    assert seq in c.clear.echoed
    bench_console.shutdown(c, wait_s=0.0)


def test_the_rest_of_a_clear_already_partly_out_is_not_held_for_a_pair(rig):
    """The CLEAR's first bytes out, then a STATE whose pair is not in: the rest still goes (holding a partial frame is
    abandoning it); a pair naming a new generation stops it (Codex C round 10 P2-3)."""
    from types import SimpleNamespace

    c, b, run_until = rig("--fault-at-ms", "300")
    assert run_until(lambda: c.host.state is not None and c.host.state.mode == Mode.FAULT
                     and c.host.bench_state_of is c.host.state, 3.0)
    c.dev.receive = lambda host, now: host.tick(now)
    st, bst = c.host.state, c.host.bench_state
    b.send("clear_faults", cause="model fault")
    assert run_until(lambda: c.clear is not None, 2.0)
    c.clear.clear_seq = 4321
    frame = SimpleNamespace(kind="CLEAR_FAULTS", seq=4321, expires_ns=None, nonzero=False, echo=None, generation=0)
    newer = dataclasses.replace(st, mcu_time_us=st.mcu_time_us + 1000)
    c.host._state, c.host._state_rx_ns = newer, int(c.clock())  # its pair not in
    assert not c.frame_allowed(frame)  # a first byte waits
    link = c.dev.link
    saved = (link._cur, link._off)
    link._cur, link._off = SimpleNamespace(seq=4321), 3
    try:
        assert c.frame_allowed(frame)  # the rest goes
        _inject_pair(c, newer, dataclasses.replace(bst, conn_gen=(bst.conn_gen + 1) & 0xFFFFFFFF))
        assert not c.frame_allowed(frame)  # a new generation stops it
    finally:
        link._cur, link._off = saved
    bench_console.shutdown(c, wait_s=0.0)


def test_a_partly_written_clear_stops_on_new_fault_bits_and_after_its_request_closed(rig):
    """The rest of a partly written CLEAR: new fault bits in the latest STATE stop it without waiting for its pair, and
    once the request is closed the check answers no (the link then abandons the frame) instead of raising (Codex C
    round 11 P2-1, P2-2)."""
    from types import SimpleNamespace

    c, b, run_until = rig("--fault-at-ms", "300")
    assert run_until(lambda: c.host.state is not None and c.host.state.mode == Mode.FAULT
                     and c.host.bench_state_of is c.host.state, 3.0)
    c.dev.receive = lambda host, now: host.tick(now)
    st = c.host.state
    b.send("clear_faults", cause="model fault")
    assert run_until(lambda: c.clear is not None, 2.0)
    c.clear.clear_seq = 4321
    frame = SimpleNamespace(kind="CLEAR_FAULTS", seq=4321, expires_ns=None, nonzero=False, echo=None, generation=0)
    link = c.dev.link
    saved = (link._cur, link._off)
    link._cur, link._off = SimpleNamespace(seq=4321), 3
    try:
        extra = next(f for f in FaultFlag if f and not (st.fault_flags & f))
        more = dataclasses.replace(st, mcu_time_us=st.mcu_time_us + 1000, fault_flags=st.fault_flags | extra)
        c.host._state, c.host._state_rx_ns = more, int(c.clock())  # its pair not in
        assert not c.frame_allowed(frame)
        bench_console.shutdown(c, wait_s=0.0)  # the request closed
        assert c.clear is None and not c.frame_allowed(frame)
    finally:
        link._cur, link._off = saved


def test_a_closed_clears_partly_written_disarm_loses_its_leave(rig):
    """The clear's own DISARM partly out when the request closes: the frame check answers no, so the link abandons it
    instead of finishing it as a stop frame of the session (Codex C round 12 P2)."""
    from types import SimpleNamespace

    c, b, run_until = rig("--fault-at-ms", "300")
    assert run_until(lambda: c.host.state is not None and c.host.state.mode == Mode.FAULT
                     and c.host.bench_state_of is c.host.state, 3.0)
    c.dev.receive = lambda host, now: host.tick(now)
    b.send("clear_faults", cause="model fault")
    assert run_until(lambda: c.clear is not None, 2.0)
    c.clear.disarm_seq = 4322
    c.cleanup_seqs.add(4322)
    frame = SimpleNamespace(kind="DISARM", seq=4322, expires_ns=None, nonzero=False, echo=None, generation=0)
    link = c.dev.link
    saved = (link._cur, link._off)
    link._cur, link._off = SimpleNamespace(seq=4322), 3
    try:
        assert c.frame_allowed(frame)  # the request holds: the rest goes
        bench_console.shutdown(c, wait_s=0.0)  # the request closed
        assert c.clear is None and 4322 not in c.cleanup_seqs and not c.frame_allowed(frame)
    finally:
        link._cur, link._off = saved


def test_the_next_run_records_the_previous_result_whole_and_again_before_its_arm(rig):
    """bench6 (plan 4.2 A1b-1 decision 7): a run recovering the board's last result records every result field (a CLI
    distance run's confirmation, cut and flags included) and the last one seen again right before its BENCH_ARM."""
    c, b, run_until = rig()
    b.send("bench_run", **RUN)
    assert run_until(lambda: len(b.results) == 1, 6.0), b.replies
    first = b.results[-1]
    assert run_until(lambda: c.run is None and c.host.state.mode == Mode.DISARMED, 3.0)
    b.send("bench_run", **RUN)
    assert run_until(lambda: len(b.results) == 2, 6.0), b.replies
    rows = record_rows(b.results[-1])
    prev = [r for r in rows if r.get("t") == "bench_previous_result"]
    final = [r for r in rows if r.get("t") == "bench_previous_result_final"]
    assert len(prev) == 1 and len(final) == 1, rows
    for row in (prev[0], final[0]):
        assert row["run_id"] == first["run_id"] and row["stop_reason"] == "end_zero"
        assert {"distance_confirm", "cut_position", "distance_ref", "run_flags", "end_evidence_age_ms",
                "source"} <= set(row)
    i_final = rows.index(final[0])
    i_arm = next(i for i, r in enumerate(rows) if r.get("t") == "written" and r.get("kind") == "BENCH_ARM")
    assert i_final < i_arm


def test_a_speed_run_drives_the_wheel_on_its_count_at_the_slope_and_reports_its_figures(rig):
    """2026-12-02: a speed run on the model -- an MT measuring duty run on the wire, the duty set by the host's PI
    on the wheel count, never 0 before the end zero and never faster than 0.5 duty a second; the result carries the
    speed figures and the live stream the target, the measured speed and the duty."""
    c, b, run_until = rig()
    seen = []
    rid = b.send("bench_run", axis="L", mode="speed", speed={"rps": 2.0}, duty=0.2, seconds=2.0,
                 power_switch_in_hand=True)

    def watch():
        r = (c.state_message(time.monotonic_ns()).get("run") or {})
        if r.get("speed"):
            seen.append(r["speed"])
        return b.results

    assert run_until(watch, 8.0), b.replies
    assert b.replies[rid]["t"] == "ack"
    res = b.results[-1]
    assert res["kind"] == "speed" and res["closed"] == "ended" and res["cleanup_confirmed"], res
    assert res["speed"] is not None and res["speed"]["target_rps"] == 2.0 and res["speed"]["cap"] == 0.2, res
    assert seen and seen[-1]["target_rps"] == 2.0
    assert res["stop_reason"] == "end_zero" and res["start"] == "accepted", res  # the first frame classified
    rows = record_rows(res)
    pairs = [r for r in rows if r.get("t") == "bench_pair" and r.get("run_id") == res["run_id"]]
    assert pairs and all(p_["source"] == 2 for p_ in pairs)  # an MT measuring run: the board checks the count (r3 P1)
    cmds = [r for r in rows if r.get("t") == "written" and r.get("kind") == "COMMISSION"]
    first = next(i for i, r in enumerate(cmds) if r.get("duty_e4"))  # after the arming's readiness zeros
    first_zero = next(i for i in range(first, len(cmds)) if not cmds[i].get("duty_e4"))
    assert all(not r.get("duty_e4") for r in cmds[first_zero:])  # no zero before the end zero, none after it
    nonzero = cmds[first:first_zero]
    assert nonzero and all(abs(r["duty_e4"]) <= 2000 for r in nonzero)
    for a, b_ in zip(nonzero, nonzero[1:]):
        dt = (b_["host_ns"] - a["host_ns"]) / 1e9
        assert abs(b_["duty_e4"] - a["duty_e4"]) <= 0.5 * max(dt, 0.02) * 10000 + 2, (a, b_)
    assert abs(nonzero[-1]["duty_e4"]) <= 100  # ramped down before the end zero (0.01 at most left)
    span = (cmds[first_zero]["host_ns"] - nonzero[0]["host_ns"]) / 1e9
    assert span >= 2.0 - 0.3, span  # the end zero at the run's end, not early


# the homing reads a raw 0x0000 frame as no evidence (Codex home r1 P1-1): start the model's H off the zero angle
HOME_KTH = ("--kth-start-raw", "1000,1000")


def _homing_by_time(monkeypatch):
    """The model's lift draws no current and has no floor: the bottom judged by time alone (0.5 s after the first
    count), a stand-in for the count standing still with the current up."""
    from forklift_core.plant import bench_home as bh

    def at_bottom(self):
        w = self._window
        if w and self.start_t is not None and w[-1][0] / 1e6 - self.start_t >= 0.5:
            self.bottom_window_a = 0.0
            return True
        return False

    monkeypatch.setattr(bh.HomeController, "_at_bottom", at_bottom)
    return bh


def model_stall_before_kth_loss(rows: list, run_id: int) -> str | None:
    """Why a homing's KTH loss is the host's and not the code's, from its record alone (lead 2026-12-04), or None.

    The MCU model runs on the wall clock; a stall of its process over BENCH_KTH_GAP_US (3 ms) leaves a gap between
    KTH frames that the firmware rightly counts as a loss -- the run is marked UNCLEAN and the console ends the homing
    as lost feedback 0.3 s on (ws1 24225, 24229: STATE ``cycle_overruns`` up by one in the very STATE whose pair first
    carried the mark, while another session's -n 8 job shared the node). Only this run's driving pairs on the lift's
    KTH count (its run id, axis H, source KTH, before the console's stop), and only an overrun counted between the
    last clean pair and the first marked one (both ends' STATEs, same boot and arming): an older overrun, another
    run's mark or one during the stop's cleanup is no excuse (Codex flake r2 P2); both pairs must be ARMED and
    DRIVING with the clean one's count VALID and not 0x0000 -- a mark in PREP, or a count lost before the overrun,
    is no excuse either (r3 P2). The board counts an overrun from
    2 ms, so the counter names a stall in that window, not its exact length."""
    end = next((k for k, r in enumerate(rows) if r.get("t") == "stop"), len(rows))
    pairs = [r for r in rows[:end] if r.get("t") == "bench_pair" and r.get("run_id") == run_id
             and r.get("axis") == 3 and r.get("source") == 1]
    k = next((k for k, r in enumerate(pairs) if int(r["run_flags"]) & int(BenchRunFlag.UNCLEAN)), None)
    if not k:  # none marked, or the first pair already marked (no clean pair before it to bound the window)
        return None
    clean, loss = pairs[k - 1], pairs[k]

    def driving(p: dict) -> bool:  # the firmware sends the run's id from PREP on (Codex flake r3 P2)
        return p.get("mode") == Mode.ARMED.name and (int(p["drive"]) & 0x3) == int(BenchDriveState.DRIVING)

    if not (driving(clean) and driving(loss) and clean["count_state"] == int(BenchCountState.VALID)
            and clean["raw_angle"] != 0):
        return None  # the mark not while driving, or the count already unusable before it (a 0x0000 frame)
    ident = (loss["boot_id"], loss["arm_gen"])
    states = {int(r["mcu_time_us"]): r for r in rows[:end] if r.get("t") == "state"
              and (r.get("boot_id"), r.get("arm_gen")) == ident}
    a, b = states.get(int(clean["mcu_time_us"])), states.get(int(loss["mcu_time_us"]))
    if (clean["boot_id"], clean["arm_gen"]) != ident or a is None or b is None:
        return None
    if int(b["cycle_overruns"]) <= int(a["cycle_overruns"]):
        return None
    return (f"MCU model stalled on the host: cycle_overruns {a['cycle_overruns']} -> {b['cycle_overruns']} between "
            f"the STATEs at mcu_time_us {a['mcu_time_us']} (last clean KTH pair) and {b['mcu_time_us']} (the run's "
            f"first KTH loss mark)")


def _stall_rows(overrun_at_us: int | None, loss_at_us: int | None, *, loss_run: int = 7,
                stop_before_us: int | None = None, driving_from_us: int = 0, zero_at_us: int | None = None) -> list:
    rows = []
    for k in range(10):
        t = 10_000 * k
        if stop_before_us is not None and t == stop_before_us:
            rows.append({"t": "stop", "why": "home_feedback_lost"})
        lost = loss_at_us is not None and t >= loss_at_us
        rows.append({"t": "state", "mcu_time_us": t, "boot_id": 5, "arm_gen": 2,
                     "cycle_overruns": 1 if overrun_at_us is not None and t >= overrun_at_us else 0})
        rows.append({"t": "bench_pair", "mcu_time_us": t, "boot_id": 5, "arm_gen": 2, "axis": 3, "source": 1,
                     "run_id": loss_run if lost else 7, "run_flags": 1 if lost else 0,
                     "mode": "ARMED", "drive": int(BenchDriveState.DRIVING if t >= driving_from_us
                                                   else BenchDriveState.PREP),
                     "count_state": int(BenchCountState.VALID), "raw_angle": 0 if t == zero_at_us else 1234})
    return rows


@pytest.mark.parametrize(("rows", "skips"), [
    (_stall_rows(None, 50_000), False),                          # a loss with no overrun: a real failure
    (_stall_rows(50_000, 50_000), True),                         # the overrun in the very STATE of the mark
    (_stall_rows(40_001, 50_000), True),                         # between the last clean pair and the mark
    (_stall_rows(30_000, 50_000), False),                        # an older overrun, before the last clean pair
    (_stall_rows(0, 50_000), False),                             # one before the run's driving even began
    (_stall_rows(60_000, 50_000), False),                        # only after the mark
    (_stall_rows(30_000, None), False),                          # an overrun but no loss: nothing to excuse
    (_stall_rows(50_000, 50_000, loss_run=8), False),            # the mark on another run's pairs
    (_stall_rows(50_000, 50_000, stop_before_us=50_000), False),  # both only after the console's stop
    (_stall_rows(50_000, 50_000, driving_from_us=60_000), False),  # the overrun and the mark both in PREP
    (_stall_rows(50_000, 50_000, zero_at_us=40_000), False),     # the last pair before the mark already 0x0000
])
def test_only_a_model_overrun_at_the_kth_loss_excuses_a_lost_homing(rows, skips):
    why = model_stall_before_kth_loss(rows, 7)
    assert (why is not None) == skips, why
    if skips:
        assert "cycle_overruns 0 -> 1 between the STATEs at mcu_time_us 40000" in why, why
        assert "and 50000 (the run's first KTH loss mark)" in why, why


def test_a_homing_finds_a_plastic_bottom_that_slows_the_lift_without_stopping_it(rig, monkeypatch):
    """User 2026-12-03: the lift's plastic bottom does not stop it dead, the resistance grows and the count goes on
    moving a little. The model's lift meets such a floor 250 counts down (softness 8 counts, 15 % of the travel never
    taken away, the current rising toward 4 A per unit duty): the real judgement -- the motion under 20 % of this
    run's free descent with the current up, over a 0.6 s window -- finds it although the count moves more than the old
    rule's 8 counts in the window there, and the back-off from the judged count gives the origin at the rest. The model's lift is slow (0.1 m/s
    per unit duty, about 196 counts/s at a 0.3 cap), so the run asks the slowest speed with gains that reach the cap
    at it, and a 40-count back-off. (At 350 counts down the pressed lift came to rest about 386 counts down, at the
    model's raw angle 0: a 0x0000 frame, no usable count -- the documented stand-still at raw 0 -- in about one batch
    run in five; 250 keeps it well clear of that.)"""
    # the judgement's own ratio, before the report rounds it to 3 places (ws1 24052/24091/24117/24164: a judged
    # 0.1995..0.2 reads 0.2, so the reported value cannot be held to the rule's strict "< 0.2")
    made = []

    class Kept(bench_console.bh.HomeController):
        def __init__(self, *a, **kw):
            super().__init__(*a, **kw)
            made.append(self)

    monkeypatch.setattr(bench_console.bh, "HomeController", Kept)
    c, b, run_until = rig(*HOME_KTH, "--lift-soft-floor", "250:8:4:0.15")
    rid = b.send("bench_run", axis="H", mode="home", seconds=8.0,
                 home={"rps": 0.05, "cap": 0.3, "still_s": 0.6, "backoff_turns": 40 / 4096, "bottom_a": 1.0, "kp": 1.0, "ki": 10.0},
                 power_switch_in_hand=True)
    assert run_until(lambda: b.results, 14.0), b.replies
    assert b.replies[rid]["t"] == "ack"
    res = b.results[-1]
    h = res["home"]
    if h["outcome"] != "homed" and res.get("aborted") == "home_feedback_lost":
        # a homing that ended (homed) is judged whatever the host did; one lost to the model's own stall is skipped,
        # named (lead 2026-12-04) -- without an overrun at or before the KTH loss it fails below
        rows = [json.loads(x) for x in Path(res["record"], "run.jsonl").read_text().splitlines() if x.strip()]
        why = model_stall_before_kth_loss(rows, res["run_id"])
        if why is not None:
            pytest.skip(why)
    assert res["stop_reason"] == "end_zero" and h["outcome"] == "homed", (h, res.get("aborted"))
    assert h["bottom_rule"] == "slowed" and h["bottom_window_a"] >= 1.0, h
    (ctl,) = {id(m): m for m in made if m.bottom_rule == "slowed"}.values()
    assert ctl.bottom_ratio < ctl.s.slow_ratio == 0.2 and h["bottom_speed_ratio"] == round(ctl.bottom_ratio, 3), h
    # the count still moving at the bottom: past the old rule's 8 counts over the judgement's window
    assert h["bottom_window_counts"] > 8, h
    assert h["travel_counts"] >= 250 and h["origin_count"] == res["rest"]["cumulative"], (h, res["rest"])
    assert h["backoff_counts"] >= 40, h


def test_a_stop_after_the_homings_back_off_gives_no_origin(rig, monkeypatch):
    """Codex home r1 P1-2: a STOP pressed while the homing ramps down after its back-off ends the run with the stop's
    zero and the lift settles -- that is no origin (ended_early), whatever the board's end reason."""
    _homing_by_time(monkeypatch)
    c, b, run_until = rig(*HOME_KTH)
    b.send("bench_run", axis="H", mode="home", seconds=4.0, home={"backoff_turns": 2 / 4096},
           power_switch_in_hand=True)
    assert run_until(lambda: c.run is not None and c.run.home_ctl is not None and c.run.home_ctl.phase == "stop",
                     8.0)
    b.send("bench_stop")
    assert run_until(lambda: b.results, 8.0), b.replies
    res = b.results[-1]
    h = res["home"]
    assert h["bottom_found"] and h["origin_count"] is None and not h["clean_end"], h
    assert h["outcome"] == "ended_early" and res["aborted"] is not None, (h, res["aborted"])


def test_a_homing_turns_round_on_the_board_without_a_zero_and_reports_its_figures(rig, monkeypatch):
    """2026-12-03: the lift homing on the model -- a KTH measuring duty run on H, the duty from the host's loop: down,
    round through the smallest step to the other sign (the board takes either sign on a run with no stop), up, and the
    end zero; never a zero in between. The model's lift draws no current and has no floor, so the bottom is judged
    here by time alone (a stand-in for the count standing still with the current up)."""
    bh = _homing_by_time(monkeypatch)
    c, b, run_until = rig(*HOME_KTH)
    rid = b.send("bench_run", axis="H", mode="home", seconds=4.0, home={"backoff_turns": 2 / 4096},
                 power_switch_in_hand=True)
    assert run_until(lambda: b.results, 10.0), b.replies
    assert b.replies[rid]["t"] == "ack"
    res = b.results[-1]
    assert res["kind"] == "home" and res["closed"] == "ended" and res["cleanup_confirmed"], res
    assert res["stop_reason"] == "end_zero" and res["start"] == "accepted", res
    h = res["home"]
    assert h["bottom_found"] and h["backoff_end_count"] is not None and h["phase"] == "stop", h
    # the model's lift stays where it stops: the rest settles, the origin is that count (Codex home r1)
    assert res["rest"]["result"] == "settled_at_100hz", res["rest"]
    assert h["outcome"] == "homed" and h["clean_end"] and h["origin_count"] == res["rest"]["cumulative"], h
    assert h["settings"]["cap"] == bh.CAP_DEFAULT
    assert res["current_limit_a"] == bh.ILIM_DEFAULT_A
    rows = record_rows(res)
    pairs = [r for r in rows if r.get("t") == "bench_pair" and r.get("run_id") == res["run_id"]]
    assert pairs and all(p_["source"] == 1 for p_ in pairs)  # a KTH measuring run
    assert any(r.get("t") == "home_settings" for r in rows) and any(r.get("t") == "home" for r in rows)
    cmds = [r for r in rows if r.get("t") == "written" and r.get("kind") == "COMMISSION"]
    first = next(i for i, r in enumerate(cmds) if r.get("duty_e4"))
    first_zero = next(i for i in range(first, len(cmds)) if not cmds[i].get("duty_e4"))
    assert all(not r.get("duty_e4") for r in cmds[first_zero:])  # no zero before the end zero, none after it
    nonzero = cmds[first:first_zero]
    assert all(abs(r["duty_e4"]) <= 600 for r in nonzero)
    assert nonzero[0]["duty_e4"] < 0 and nonzero[-1]["duty_e4"] > 0  # down first, up at the end
    for a, b_ in zip(nonzero, nonzero[1:]):
        dt = (b_["host_ns"] - a["host_ns"]) / 1e9
        assert abs(b_["duty_e4"] - a["duty_e4"]) <= 0.5 * max(dt, 0.02) * 10000 + 2, (a, b_)
        if a["duty_e4"] * b_["duty_e4"] < 0:
            assert abs(a["duty_e4"]) == 1 and abs(b_["duty_e4"]) == 1, (a, b_)  # round through the smallest step
    # the board took every command: no refusal echoed while driving
    refusals = [r for r in rows if r.get("t") == "state" and r.get("reject_reason") not in (None, "NONE")]
    assert not refusals, refusals[:3]


def test_a_homing_the_host_ends_by_its_time_gives_no_origin(rig, monkeypatch):
    """Codex home r2 P1-2: backed off but the host never saw its finish (the last smallest step's pair lost, here
    ``finished`` held false) -- the host's own time ends it with a clean-looking end zero on the board; still no
    origin, because the host did not end it on its finish."""
    bh = _homing_by_time(monkeypatch)
    monkeypatch.setattr(bh.HomeController, "finished", property(lambda self: False))
    c, b, run_until = rig(*HOME_KTH)
    b.send("bench_run", axis="H", mode="home", seconds=3.0, home={"backoff_turns": 2 / 4096},
           power_switch_in_hand=True)
    assert run_until(lambda: b.results, 10.0), b.replies
    res = b.results[-1]
    h = res["home"]
    assert h["bottom_found"] and h["backoff_end_count"] is not None, h
    assert not h["host_finished"] and not h["clean_end"] and h["origin_count"] is None, h
    assert h["outcome"] == "ended_early", h


def test_a_0x0000_while_the_homing_rests_gives_no_origin(rig, monkeypatch):
    """Codex home r3 P1: after the host's finish, one 0x0000 pair of this arming (the braking or the rest) may hide a
    turn the board re-anchored across: the origin's continuity watch runs on to the rest's end -- no origin."""
    _homing_by_time(monkeypatch)
    orig = bench_console.BenchConsole._on_pair
    hit = []

    def on_pair(self, st, bst, received_ns):
        r = self.run
        if r is not None and r.home_ctl is not None and r.home_ctl.host_finished and not hit:
            hit.append(True)
            bst = dataclasses.replace(bst, raw_angle=0)
        return orig(self, st, bst, received_ns)

    monkeypatch.setattr(bench_console.BenchConsole, "_on_pair", on_pair)
    c, b, run_until = rig(*HOME_KTH)
    b.send("bench_run", axis="H", mode="home", seconds=4.0, home={"backoff_turns": 2 / 4096},
           power_switch_in_hand=True)
    assert run_until(lambda: b.results, 10.0), b.replies
    res = b.results[-1]
    h = res["home"]
    assert hit and h["host_finished"] and h["continuity_lost"], h
    assert h["origin_count"] is None and h["outcome"] == "count_lost", h


def test_a_window_out_in_the_homings_finishing_cycle_gives_no_clean_end(rig, monkeypatch):
    """Codex home r3 P2: the window's way out read in the same cycle as the finish goes first -- a window stop, not
    the host's finish."""
    _homing_by_time(monkeypatch)
    orig = bench_console.BenchConsole._window_out

    def window_out(r, states):
        if r.ask.kind == "home" and r.home_ctl is not None and r.home_ctl.finished:
            return 0.21
        return orig(r, states)

    monkeypatch.setattr(bench_console.BenchConsole, "_window_out", staticmethod(window_out))
    c, b, run_until = rig(*HOME_KTH)
    b.send("bench_run", axis="H", mode="home", seconds=4.0, home={"backoff_turns": 2 / 4096},
           power_switch_in_hand=True)
    assert run_until(lambda: b.results, 10.0), b.replies
    res = b.results[-1]
    h = res["home"]
    assert not h["host_finished"] and not h["clean_end"] and h["origin_count"] is None, h


def test_pairs_lost_while_the_homing_rests_give_no_origin(rig, monkeypatch):
    """Codex home r4 P1: pairs lost on the link after the finish (100 ms of them here) may have carried a 0x0000
    stretch the board re-anchored across: the board-time gap gives no origin, whatever the rest shows later."""
    _homing_by_time(monkeypatch)
    orig = bench_console.BenchConsole._on_pair
    gap = {}

    def on_pair(self, st, bst, received_ns):
        r = self.run
        if r is not None and r.home_ctl is not None and r.home_ctl.host_finished:
            t0 = gap.setdefault("t0", st.mcu_time_us)
            if t0 < st.mcu_time_us <= t0 + 100_000:
                gap["dropped"] = gap.get("dropped", 0) + 1
                return None  # lost on the link
        return orig(self, st, bst, received_ns)

    monkeypatch.setattr(bench_console.BenchConsole, "_on_pair", on_pair)
    c, b, run_until = rig(*HOME_KTH)
    b.send("bench_run", axis="H", mode="home", seconds=4.0, home={"backoff_turns": 2 / 4096},
           power_switch_in_hand=True)
    assert run_until(lambda: b.results, 10.0), b.replies
    res = b.results[-1]
    h = res["home"]
    assert gap.get("dropped", 0) >= 5 and h["host_finished"] and h["continuity_lost"], (gap, h)
    assert h["origin_count"] is None and h["outcome"] == "count_lost", h


def test_the_rests_last_pairs_lost_give_no_origin(rig, monkeypatch):
    """Codex home r5 P1: the rest's last 100 ms of pairs lost on the link -- the lift may have sunk in them: the
    close is more than the watch's gap after the last pair received, no origin."""
    _homing_by_time(monkeypatch)
    orig = bench_console.BenchConsole._on_pair
    dropped = []

    def on_pair(self, st, bst, received_ns):
        r = self.run
        if (r is not None and r.ask.kind == "home" and r.phase == "rest" and r.rest_until_ns is not None
                and received_ns >= r.rest_until_ns - 100_000_000):
            dropped.append(received_ns)
            return None  # lost on the link
        return orig(self, st, bst, received_ns)

    monkeypatch.setattr(bench_console.BenchConsole, "_on_pair", on_pair)
    c, b, run_until = rig(*HOME_KTH)
    b.send("bench_run", axis="H", mode="home", seconds=4.0, home={"backoff_turns": 2 / 4096},
           power_switch_in_hand=True)
    assert run_until(lambda: b.results, 10.0), b.replies
    h = b.results[-1]["home"]
    assert len(dropped) >= 5 and h["host_finished"] and h["continuity_lost"], (len(dropped), h)
    assert h["origin_count"] is None and h["outcome"] == "count_lost", h


def test_the_rests_last_pairs_late_on_the_link_give_no_origin(rig, monkeypatch):
    """Codex home r6-r7 P1: the rest's last 100 ms of pairs delivered only after the close (here: held back and never
    passed on) -- the pairs seen do not span the observation in board time: no origin."""
    _homing_by_time(monkeypatch)
    orig = bench_console.BenchConsole._on_pair
    held = []

    def on_pair(self, st, bst, received_ns):
        r = self.run
        if r is not None and r.ask.kind == "home" and r.phase == "rest" and r.home_ctl is not None:
            t0 = r.home_ctl._rest_t0
            if t0 is not None and st.mcu_time_us - t0 > 480_000:
                held.append(st.mcu_time_us)
                return None
        return orig(self, st, bst, received_ns)

    monkeypatch.setattr(bench_console.BenchConsole, "_on_pair", on_pair)
    c, b, run_until = rig(*HOME_KTH)
    b.send("bench_run", axis="H", mode="home", seconds=4.0, home={"backoff_turns": 2 / 4096},
           power_switch_in_hand=True)
    assert run_until(lambda: b.results, 10.0), b.replies
    h = b.results[-1]["home"]
    assert held and h["host_finished"] and h["continuity_lost"], (len(held), h)
    assert h["origin_count"] is None, h


def test_a_hub_started_console_starts_a_run_only_after_the_handover_stand(rig):
    """Console hub plan 2026-12-10 3: the run waits in recover until the gate's stand window closes -- not as the 3 s
    start failure -- then runs as before; the exit's verdict is confirmed on the resting model."""
    from forklift_core.live.handover_gate import HandoverGate, STAND_S

    gate = HandoverGate()
    c, b, run_until = rig(handover=gate)
    assert run_until(lambda: gate.opened, 3.0)  # the resting model: a stand within its window
    gate.opened = False  # as if the window had just begun (a fresh hub-started session)
    gate.lost("test")
    t0 = time.monotonic()
    rid = b.send("bench_run", **RUN)
    assert run_until(lambda: c.run is not None and c.run.handover_wait is not None, 1.0)
    # the gate's window starts again from the next STATE after the loss (no_state until then): standing once it is in
    assert run_until(lambda: c.state_message(int(c.clock()))["handover"]["reason"] == "handover:standing", 1.0), \
        c.state_message(int(c.clock()))["handover"]
    assert run_until(lambda: b.results, 8.0), b.replies
    res = b.results[-1]
    assert b.replies[rid]["t"] == "ack" and res["closed"] == "ended", res
    rows = record_rows(res)
    wait = next(r for r in rows if r.get("t") == "handover_wait")
    opened = next(r for r in rows if r.get("t") == "handover_open")
    assert (opened["host_ns"] - wait["host_ns"]) / 1e9 >= STAND_S - 0.05
    assert opened["evidence"]["kind"] == "wheels_still"
    assert time.monotonic() - t0 >= STAND_S
    assert c.hub_close_stop(int(c.clock())) is None
