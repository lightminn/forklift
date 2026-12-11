"""B3-2 (docs/plans/2026-12-11-real-insert-depth-observe.md): the observer on the real loop's C mission -- the
proven stand before the insert gives ``P0`` through the loop's own STATE entries (settled evidence, lift, gens) and
the rig's raw scans, the transition into ``lift`` ends the insertion lifted on ``path_end``, and the row is decided
from a standing pair (A's approach has no stand: ``no_p0``, test_real_run_insert_depth.py and the HIL file)."""

import pytest

from forklift_core.live import insert_depth_real as idr

from test_insert_depth_real import Sync, SyncSaver
from test_real_loop_b_mission import ended, run_until, stages
from test_real_loop_c_mission import _to_check, c_open, c_rig, c_submitted  # noqa: F401


def observed(r, tmp_path):
    events = []
    r.loop.events = events.append
    r.loop.insert_depth = idr.InsertDepthObserver(mount=r.lidar_mount, run_id="t", out_dir=tmp_path, worker=Sync(),
                                                  saver=SyncSaver(), settings={}, revision=None)
    return events


def test_the_c_missions_stand_gives_p0_and_the_lift_decides_the_row(c_open, tmp_path):
    r = c_rig(rig_kw={"real_layer": True})
    events = observed(r, tmp_path)
    c_submitted(r)
    _to_check(r)
    run_until(r, lambda: r.core.ms.phase == "lift" or ended(r), limit=8000)
    assert r.core.ms.phase == "lift", (r.core.commands.end_reason, stages(r))
    r.tick(150)  # the verdict's pair is decided 1 s after the lift
    rows = [e for e in events if e.get("t") == "insert_depth_real"]
    finals = [e for e in rows if e.get("final")]
    assert len(finals) == 1, rows
    row = finals[0]
    assert row["end_reason"] == "path_end" and row["candidate"] is True, row
    assert row.get("reason") != "no_p0", row  # the proven stand before the insert is P0
    assert row.get("p0_scan_id") is not None and row.get("end_scan_id") is not None, row
    assert not [e for e in rows if str(e.get("reason", "")).startswith("exception")], rows
    # the loop's odometry between the pair is the rig's 0.45 m insert; the rig has no IMU (tilt_unknown) and its
    # box outline too little axis information for a verdict -- the match ran on the pair the wiring chose
    assert row["odom_travel_m"] == pytest.approx(0.45, abs=0.01) and row["npz"] == "insert_depth/t_1.npz", row
    assert (row["reason"], row["match_reason"]) == ("tilt_unknown", "axis_information"), row


# --- the hooks on a stand-in loop (Codex B3-2 impl round 1) ----------------------------------------------------------
import subprocess  # noqa: E402
import types  # noqa: E402
from types import SimpleNamespace  # noqa: E402

import numpy as np  # noqa: E402

from forklift_core.live import real_run as rr  # noqa: E402
from forklift_core.live.real_layer import RealScan  # noqa: E402
from forklift_core.live.real_loop import RealLoop  # noqa: E402


class Spy:
    def __init__(self):
        self.calls = []

    def __getattr__(self, name):
        def rec(*a, **k):
            self.calls.append((name, a, k))
            return []
        return rec


def stand_in(phase="insert", transitions=()):
    core = SimpleNamespace(state={"transitions": list(transitions)}, ms=SimpleNamespace(phase=phase),
                           commands=SimpleNamespace(mission_id="m1", mission_gen=1, status="running", end_reason=None),
                           paths={"insert": SimpleNamespace(poses=[(1.0, 0.0, 0.0)])},
                           hooks=SimpleNamespace(rear=lambda: (0.0, 0.0, 0.0)))
    fake = SimpleNamespace(insert_depth=Spy(), core=core, _t=lambda ns: ns / 1e9, odom_pose=(0.0, 0.0, 0.0),
                           _id_seen=0, _id_open=None, _id_src_gen=None, _id_src_changes=0, _id_scan_serial=0,
                           scan_boundaries=0, odom_gen=0, imu_watch=None, real_layer=None, rows=[], _id_states=(),
                           _outstanding_kind=None, _look_serial=0, _id_last_state=None)
    for name in ("_insert_depth_tick", "_insert_depth_end", "_insert_depth_event", "_insert_depth_error",
                 "_insert_depth_gens", "insert_depth_scans", "_insert_depth_state", "_insert_depth_states",
                 "insert_depth_source_gen"):
        setattr(fake, name, types.MethodType(getattr(RealLoop, name), fake))
    fake._emit = fake.rows.append
    fake.warn = lambda *a, **k: None
    return fake


def test_a_transition_whose_phase_never_changed_is_no_end():
    """P2-3: the core appends the row before the phase changes; an exception between leaves the phase in insert --
    no lifted end, the insertion stays open until the mission's end says how it ended."""
    f = stand_in(transitions=[{"from": "approach", "to": "insert", "time_s": 1.0}])
    f._insert_depth_tick(int(1.02e9))
    f.core.state["transitions"].append({"from": "insert", "to": "lift", "time_s": 2.0})
    f._insert_depth_tick(int(2.02e9))
    assert [c[0] for c in f.insert_depth.calls if c[0] != "poll"] == ["insert_started"]
    f.core.commands.status, f.core.commands.end_reason = "recovery_required", "insert_end:boom"
    f._insert_depth_tick(int(2.04e9))
    ended = [c for c in f.insert_depth.calls if c[0] == "insert_ended"]
    assert len(ended) == 1 and ended[0][2]["lifted"] is False and ended[0][2]["reason"] == "insert_end:boom"


def test_the_states_are_judged_by_the_first_look_after_them_and_never_ask_the_port():
    """Rounds 1-3 P2-1: ``port.outstanding`` moves the port's settled-since, so a STATE waits for the first look
    ``_still`` makes after its receipt and is judged by that look's kind and the MCU deadline known then (a DRIVE
    sent later in the tick does not reach back); a STATE after the newest look waits for the next."""
    f = stand_in()

    class NoPort:
        def outstanding(self, *_):
            raise AssertionError("a look of its own")
    f.port, f._look_serial = NoPort(), 0
    late, early = SimpleNamespace(lift_m=0.01, mcu_time_us=200), SimpleNamespace(lift_m=0.01, mcu_time_us=50)
    e = (0.0, 0.1, (0.0, 0.0, 0.0), True, True)

    def look(kind, until):
        f._look_serial += 1
        f._outstanding_kind = (f._look_serial, kind, until)

    def judged():
        f._insert_depth_states(0)
        got = [c[1][0].settled for c in f.insert_depth.calls if c[0] == "offer_state"]
        f.insert_depth.calls.clear()
        return got
    f._insert_depth_state(e, late, 0)
    f._insert_depth_state(e, early, 0)
    assert judged() == []  # no look since
    look("settled", 100)
    f._motion_mcu_until = 10_000  # the tick's DRIVE after the look
    assert judged() == [True, False]
    f._insert_depth_state(e, late, 0)
    look("pending", 100)
    assert judged() == [False]
    assert not f.rows


def test_a_boundary_after_the_last_state_is_a_zero_length_unsettled_entry():
    """Round 3 P2-2: the scan source is read after the tick's STATEs; a boundary there reaches the observer before
    the transitions as an entry no stand runs across. An IMU-only change adds none (tilt_unknown, not a break)."""
    f = stand_in()
    f._look_serial, f._outstanding_kind = 0, None
    f._insert_depth_state((0.0, 0.1, (0.0, 0.0, 0.0), True, True), SimpleNamespace(lift_m=0.0, mcu_time_us=1), 0)
    f._outstanding_kind, f._motion_mcu_until = (1, "settled", None), None
    f.scan_boundaries = 1
    f._insert_depth_states(0)
    offered = [c[1][0] for c in f.insert_depth.calls if c[0] == "offer_state"]
    assert [(o.lo, o.hi, o.settled, o.gens[1]) for o in offered] == [(0.0, 0.1, True, 0), (0.1, 0.1, False, 1)]
    f.insert_depth.calls.clear()
    f.imu_watch = SimpleNamespace(counts={"generation": 1})
    f._insert_depth_states(0)
    assert not [c for c in f.insert_depth.calls if c[0] == "offer_state"]


def test_a_replay_producer_change_is_a_boundary_for_scans_and_states():
    """P2-4: the replay's scans carry the producer generation told to SLAM; a change bumps the observer's boundary."""
    f = stand_in()
    n = 4

    def scan(gen):
        return RealScan("lidar", 0.0, 0.1, np.zeros(n), np.ones(n), np.ones(n, bool), np.zeros(n, bool),
                        source_gen=gen)
    f.insert_depth_scans([scan((1, 7)), scan((1, 7)), scan((1, 8))])
    got = [c[1][0].boundary for c in f.insert_depth.calls if c[0] == "offer_scan"]
    assert got == [0, 0, 1] and f._insert_depth_gens()[1] == 1 and not f.rows


def test_a_failed_entry_into_insert_opens_nothing():
    """Round 2 P2-3: ``raise_pick -> insert`` appended, the phase never changed: no insertion, no serial."""
    f = stand_in(phase="raise_pick", transitions=[{"from": "raise_pick", "to": "insert", "time_s": 1.0}])
    f._insert_depth_tick(int(1.02e9))
    f.core.commands.status = "recovery_required"
    f._insert_depth_tick(int(1.04e9))
    assert [c[0] for c in f.insert_depth.calls if c[0] != "poll"] == [] and f._id_open is None


def test_a_told_generation_without_a_delivered_scan_is_a_boundary():
    """Round 2 P2-2: the replay tells SLAM a new producer even when its scan never reaches the layer."""
    f = stand_in()
    n = 4
    sc = RealScan("lidar", 0.0, 0.1, np.zeros(n), np.ones(n), np.ones(n, bool), np.zeros(n, bool), source_gen=(1, 7))
    f.insert_depth_scans([sc], (1, 7))
    f.insert_depth_scans([], (1, 8))
    assert f._insert_depth_gens()[1] == 1
    f._insert_depth_state((0.0, 0.1, (0.0, 0.0, 0.0), True, True), SimpleNamespace(lift_m=0.0, mcu_time_us=1), 0)
    assert f._id_states[-1][2][1] == 1  # the STATE after it carries the new boundary


def test_git_head_reads_the_checkouts_commit_from_its_files():
    """P2-5: no process inside the start-up budget; the same commit ``git rev-parse`` gives."""
    want = subprocess.run(["git", "-C", str(rr.REPO), "rev-parse", "HEAD"], capture_output=True, text=True).stdout
    if not want.strip():
        assert rr.git_head(rr.REPO) is None  # a copied tree without .git (ws1's test runs): none, no raise
        pytest.skip("no git checkout here")
    assert rr.git_head(rr.REPO) == want.strip()
