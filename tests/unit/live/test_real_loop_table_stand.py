"""Standing until the motor is there, with the measured play table (docs/plans/2026-12-22-operating-link-play.md 3a): the
leg start's standing steer judged by the motor's own way, at every start from a stand, ended by a motor that no longer
turns, 10 s in all per stand -- and nothing new without the table."""

import math
from types import SimpleNamespace

import pytest
import real_loop_rig as rig
from test_real_loop_axis_watch_table import table
from test_real_loop_cusp_presteer import cusp_rig, moving, statuses
from test_real_loop_stop_replan import ENDED, drives_since, run_until, warnings

DEG = math.pi / 180


def straight(q):
    """The motor's target for straight wheels from the angle q, by the loop's own table."""
    return rig.KIN.play.motor_target(rig.KIN.cfg.steering.angle(0.0), q)


def put(r, q):
    """The fake motor somewhere else, its watches told (a hand moved it, not the motor)."""
    r.mcu.q = q
    for a in (r.loop._axis, r.loop._stand):  # noqa: SLF001
        if a is not None:
            a.update(q0=q, at=q, aim=q)


def on_the_new_leg(r, q=0.4):
    run_until(r, lambda rec: r.core.ms.phase == "transport" and r.core.trackers["transport"].leg_index == 1)
    put(r, q)


def motor(r, monkeypatch, turn):
    """The fake MCU's steering goes ``turn(where it was, where the DRIVE wants it)`` instead of there at once."""
    receive = type(r.mcu).receive

    def turned(self, m, seq):
        q = self.q
        out = receive(self, m, seq)
        self.q = turn(q, self.q)
        return out

    monkeypatch.setattr(type(r.mcu), "receive", turned)


def ends(r):
    return [w for w in warnings(r, "cusp_presteer") if w["status"] in ("steered", "timeout", "ended")]


def until_moving(r, limit=6000):
    k = len(r.transport.sent)
    run_until(r, lambda rec: bool(moving(drives_since(r, k))) or r.core.commands.status in ENDED, limit=limit)
    assert moving(drives_since(r, k)), (r.core.commands.status, r.core.commands.end_reason, statuses(r))


def test_with_the_table_a_new_leg_waits_for_the_motor_and_then_drives(monkeypatch):
    table(monkeypatch)
    r = cusp_rig()
    on_the_new_leg(r)
    until_moving(r)
    assert statuses(r)[:2] == ["install", "steered"]
    assert abs(r.mcu.q - straight(r.mcu.q)) < 0.06
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")


@pytest.mark.parametrize("off, stands", ((5.0, False), (7.0, True)))
def test_it_stands_over_six_degrees_of_the_motors_own_way(monkeypatch, off, stands):
    table(monkeypatch)
    r = cusp_rig()
    on_the_new_leg(r, 0.4)
    # below straight's own angle on the side the motor comes from
    q = next(q / 1000 for q in range(400, -400, -1) if abs(abs(q / 1000 - straight(q / 1000)) - off * DEG) < 1e-3)
    put(r, q)
    until_moving(r)
    assert ("install" in statuses(r)) is stands


def test_a_motor_two_degrees_short_is_enough_and_waits_in_between_hold_nothing(monkeypatch):
    """Codex on the design, P2-1: within the end's 0.05 rad but over the hand-over's 0.01, every wait's watch was handed
    over again by a zero-wheel DRIVE: with a wait every other tick the leg never drove."""
    table(monkeypatch)
    r = cusp_rig()
    on_the_new_leg(r)
    short = 2 * DEG
    motor(r, monkeypatch, lambda q, want: q if abs(want - q) <= short else want + math.copysign(short, q - want))
    run_until(r, lambda rec: "steered" in statuses(r) or r.core.commands.status in ENDED)
    assert "steered" in statuses(r)
    judge = r.loop._presteer_would_trip  # noqa: SLF001
    asked = []
    monkeypatch.setattr(r.loop, "_presteer_would_trip", lambda k: asked.append(k) or judge(k))
    r.loop._axis = {"h0": float(r.mcu.lift), "q0": float(r.mcu.q), "at": float(r.mcu.q), "aim": float(r.mcu.q),  # noqa: SLF001
                    "end_pending": False}
    monkeypatch.setattr(r.loop, "_axis_end", lambda *a, **k: None)
    k = len(r.transport.sent)
    for _ in range(100):
        r.tick()
    assert moving(drives_since(r, k)) and not asked


def test_a_motor_that_does_not_turn_ends_the_stand_after_three_seconds_of_steering(monkeypatch):
    table(monkeypatch)
    r = cusp_rig()
    on_the_new_leg(r)
    motor(r, monkeypatch, lambda q, want: q)
    until_moving(r)
    end = ends(r)[-1]
    assert end["status"] == "timeout" and end["why"] == "motor_still" and 2.9 < end["elapsed_s"] < 4.0
    assert abs(end["error_rad"]) > 6 * DEG
    assert statuses(r).count("install") == 1  # not again before the wheels have rolled


def test_a_slow_motor_is_not_cut_at_three_seconds_and_ends_at_ten(monkeypatch):
    table(monkeypatch)
    r = cusp_rig()
    on_the_new_leg(r)
    motor(r, monkeypatch, lambda q, want: q + max(-0.0006, min(0.0006, want - q)))  # 0.03 rad/s: 0.3 rad in 10 s
    until_moving(r)
    end = ends(r)[-1]
    assert end["status"] == "timeout" and end["why"] == "time" and end["elapsed_s"] == pytest.approx(10.0, abs=0.1)


def judged(r, curvature, *, speed=0.05, standing=True, tracking="tracking", held=False):
    """One tick's judgement of a request on the leg the truck is on, and what the stage says to it."""
    tr = r.core.trackers["transport"]
    r.loop._pre_follow = ("transport", tr, tr.leg_index)  # noqa: SLF001
    r.loop.play_standing = lambda: standing
    t = r.loop._t(r.now)  # noqa: SLF001
    v = speed * tr.leg_ahead()[1]
    r.loop._cusp_presteer_judge(t, SimpleNamespace(status=tracking), v, curvature, held)  # noqa: SLF001
    return r.loop._backoff_steer(t, v, held)  # noqa: SLF001


def quiet(monkeypatch, q=0.0):
    """A leg judged once and steered, standing, its motor where straight wants it."""
    table(monkeypatch)
    r = cusp_rig()
    on_the_new_leg(r)
    until_moving(r)
    r.loop._measured_steering = lambda: q  # noqa: SLF001
    q0 = straight(q)
    r.loop._measured_steering = lambda: q0  # noqa: SLF001
    r.core.backoff_steer = None
    return r


def test_a_target_turned_round_at_the_stand_is_steered_to_before_the_leg_goes_on(monkeypatch):
    r = quiet(monkeypatch)
    assert judged(r, 0.0) is None and r.core.backoff_steer is None
    assert judged(r, 0.3, standing=False) is None and r.core.backoff_steer is None  # rolling: it creeps on, counted
    assert judged(r, 0.3)[0] == "steer" and r.core.backoff_steer["kind"] == "cusp"


def test_a_new_legs_first_request_is_judged_before_the_stop_is_confirmed(monkeypatch):
    """Codex's second look, P2-11: the leg goes over sooner than the 0.2 s of standing readings."""
    r = quiet(monkeypatch)
    r.loop._cusp_judged = {}  # noqa: SLF001
    assert judged(r, 0.3, standing=False)[0] == "stop" and r.core.backoff_steer is not None


def test_no_stand_between_the_first_moving_drive_and_its_proof(monkeypatch):
    r = quiet(monkeypatch)
    fd = {"proven": False, "mission_id": r.core.commands.mission_id}
    r.loop._first_drive = fd  # noqa: SLF001
    assert judged(r, 0.3) is None and r.core.backoff_steer is None
    fd["proven"] = True
    assert judged(r, 0.3)[0] == "steer"


def test_ten_seconds_in_all_until_the_wheels_roll(monkeypatch):
    """Codex's second look, P2-12: a correction after each success began a new 10 s."""
    r = quiet(monkeypatch)
    stood, installs = 0.0, 0
    for k in range(12):
        curvature = 0.3 if k % 2 == 0 else -0.3
        if judged(r, curvature) is None:
            break
        installs += 1
        since = r.core.backoff_steer["since_s"]
        r.now += int(3.0e9)
        q = rig.KIN.play.motor_target(rig.KIN.cfg.steering.angle(curvature), r.loop._measured_steering())  # noqa: SLF001
        r.loop._measured_steering = lambda q=q: q  # noqa: SLF001
        assert judged(r, curvature) is None
        stood += r.loop._t(r.now) - since  # noqa: SLF001
    assert installs == 4 and stood == pytest.approx(12.0) and ends(r)[-1]["status"] == "timeout"
    x, y, yaw = r.loop.odom_pose
    last = 0.3 if installs % 2 == 0 else -0.3
    r.loop.odom_pose = (x + 0.009, y, yaw)
    assert judged(r, last) is None
    r.loop.odom_pose = (x + 0.011, y, yaw)
    assert judged(r, last) is not None


def test_a_motor_on_target_is_the_end_only_at_a_request(monkeypatch):
    r = quiet(monkeypatch)
    assert judged(r, 0.3)[0] == "steer"
    q = rig.KIN.play.motor_target(rig.KIN.cfg.steering.angle(0.3), r.loop._measured_steering())  # noqa: SLF001
    r.loop._measured_steering = lambda: q  # noqa: SLF001
    r.now += int(2e7)
    assert judged(r, 0.3, speed=0.0) is None and r.core.backoff_steer is not None
    r.now += int(2e7)
    assert judged(r, 0.3) is None and r.core.backoff_steer is None


def test_a_reading_no_steering_has_is_no_motor_on_target(monkeypatch):
    r = quiet(monkeypatch)
    assert judged(r, 0.3)[0] == "steer"
    r.loop._measured_steering = lambda: math.nan  # noqa: SLF001
    assert judged(r, 0.3)[0] == "stop"


def test_the_approach_stands_too_and_its_own_clocks_do_not_count_it(monkeypatch):
    table(monkeypatch)
    r = rig.Rig(frames=True, operator="confirm_all", full_transport=True)
    r.events = []
    r.loop.events = r.events.append
    r.start()
    r.submit()
    run_until(r, lambda rec: r.core.ms.phase == "approach" and r.core.trackers.get("approach") is not None)
    put(r, 0.4)
    motor(r, monkeypatch, lambda q, want: q + max(-0.01, min(0.01, want - q)))  # 0.5 rad/s, as the real one
    until_moving(r)
    w = warnings(r, "cusp_presteer")
    assert [x["status"] for x in w] == ["install", "steered"] and w[0]["phase"] == "approach"
    core, t = r.core, r.loop._t(r.now)  # noqa: SLF001
    (since, until), = core.steer_stands
    assert until - since == pytest.approx(w[1]["elapsed_s"], abs=0.05) and until - since > 0.5
    assert core.commands.work_elapsed(since - 1.0, t) - core.docking_elapsed(since - 1.0, t) == pytest.approx(until - since)
    assert core.docking_elapsed(until, t) == core.commands.work_elapsed(until, t)


def test_the_insert_does_not_stand(monkeypatch):
    table(monkeypatch)
    r = cusp_rig()
    run_until(r, lambda rec: r.core.ms.phase == "insert" and r.core.trackers.get("insert") is not None)
    put(r, 0.4)
    run_until(r, lambda rec: r.core.ms.phase != "insert" or r.core.commands.status in ENDED)
    assert not [w for w in warnings(r, "cusp_presteer") if w["phase"] == "insert"]


def test_the_way_rolled_counts_from_where_the_last_stand_to_steer_ended(monkeypatch):
    """Codex 3a impl r1 P2-2: the account began 9 mm before the stop, and 2 mm after it gave a new 10 s."""
    r = quiet(monkeypatch)
    x, y, yaw = r.loop.odom_pose
    judged(r, 0.0)
    r.loop.odom_pose = (x + 0.009, y, yaw)
    assert judged(r, 0.3)[0] == "steer"
    r.now += int(10.1e9)
    assert judged(r, 0.3) is None and ends(r)[-1]["why"] == "time"
    r.loop.odom_pose = (x + 0.011, y, yaw)
    assert judged(r, 0.3) is None and r.core.backoff_steer is None


def test_a_motor_that_breaks_loose_after_the_last_drive_is_waited_for(monkeypatch):
    """Codex 3a impl r1 P2-1: every DRIVE of the three seconds was written before the motor moved."""
    r = quiet(monkeypatch)
    assert judged(r, 0.3)[0] == "steer"
    st, q = r.core.backoff_steer, r.loop._measured_steering()  # noqa: SLF001
    st["seqs"].append(7)
    for _ in range(st["turned"].maxlen):
        r.loop._table_stand_written(7)  # noqa: SLF001
    r.loop._table_stand_seen(q + 0.01)  # noqa: SLF001 -- one STATE of the tick's, back by the next (r2 P2-3)
    r.loop._table_stand_seen(q)  # noqa: SLF001
    assert judged(r, 0.3)[0] == "steer"
    for _ in range(st["turned"].maxlen):
        r.loop._table_stand_written(7)  # noqa: SLF001
    assert judged(r, 0.3) is None and ends(r)[-1]["why"] == "motor_still"


def test_a_start_the_blocked_escape_owns_gets_no_stand_of_the_tables(monkeypatch):
    """Codex 3a impl r1 P2-3: its stage ran out, and the next tick's request stood for 10 s more."""
    r = quiet(monkeypatch)
    tr = r.core.trackers["transport"]
    r.core.backoff_steer = {"kind": "blocked", "phase": "transport", "tracker": id(tr), "count": 1, "noted": [],
                            "mission_id": r.core.commands.mission_id, "since_s": r.loop._t(r.now) - 60.0,  # noqa: SLF001
                            "kappa_inv_m": 0.3}
    judged(r, 0.3)
    assert r.core.backoff_steer is None  # its own limit
    assert judged(r, 0.3) is None and r.core.backoff_steer is None
    x, y, yaw = r.loop.odom_pose
    r.loop.odom_pose = (x + 0.02, y, yaw)
    assert judged(r, 0.3)[0] == "steer"


def test_the_approachs_clock_is_told_before_it_is_read(monkeypatch):
    """Codex 3a impl r1 P2-5: the tick's own 20 ms of the stand were counted, enough to end the approach at its limit."""
    table(monkeypatch)
    r = rig.Rig(frames=True, operator="confirm_all", full_transport=True)
    r.start()
    r.submit()
    run_until(r, lambda rec: r.core.ms.phase == "approach" and r.core.trackers.get("approach") is not None)
    put(r, 0.4)
    motor(r, monkeypatch, lambda q, want: q + max(-0.01, min(0.01, want - q)))
    run_until(r, lambda rec: r.core.backoff_steer is not None)
    follow, read = r.core.follow, []
    since = r.core.backoff_steer["since_s"]

    def seen(t, *a, **kw):
        if r.core.backoff_steer is not None:
            read.append(r.core.docking_elapsed(since, t))
        return follow(t, *a, **kw)

    monkeypatch.setattr(r.core, "follow", seen)
    run_until(r, lambda rec: r.core.backoff_steer is None)
    assert len(read) > 10 and max(read) == pytest.approx(0.0, abs=1e-9)


@pytest.mark.parametrize("every", (2, 3))
def test_steering_between_waits_is_no_move_of_the_axis_own(monkeypatch, every):
    """The stand's DRIVEs and a snapshot's waits in turn, the motor on its way: the watch stops nothing, and it ends."""
    table(monkeypatch)
    r = cusp_rig()
    on_the_new_leg(r)
    motor(r, monkeypatch, lambda q, want: q + max(-0.01, min(0.01, want - q)))
    stage, n = r.loop._backoff_steer, [0]  # noqa: SLF001

    def between(t, v, held):
        out = stage(t, v, held)
        if out is not None and out[0] == "steer":
            n[0] += 1
            if n[0] % every == 0:
                return "stop", out[1]
        return out

    monkeypatch.setattr(r.loop, "_backoff_steer", between)
    until_moving(r)
    assert statuses(r)[:2] == ["install", "steered"] and n[0] > 40
