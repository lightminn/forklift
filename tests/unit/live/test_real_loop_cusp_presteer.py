"""docs/plans/2026-12-19-cusp-presteer.md (``real_cusp_presteer``, off by default): in transport and return_home a new
leg whose first valid request finds the steering more than the creep threshold away from its target stands -- the
blocked escape's standing steer (stop confirmed, the wait's axis watch handed over, zero-wheel steering DRIVEs) --
until the wheel is within the threshold of the tracker's current target or 10 s of work time ran out (a warning, the
leg then goes on as today). The rig's fake MCU sets its steering to each DRIVE's at once, so a cusp's steering error is
put in by the measured angle at the leg switch."""

from pathlib import Path
from types import SimpleNamespace

import pytest
from real_loop_rig import CuspPath, Rig
from test_real_loop_stop_replan import ENDED, ON, drives_since, run_until, warnings

from forklift_core.live import real_cusp
from forklift_core.mcu_link.messages import Drive
from forklift_core.plant import steer_link
from forklift_core.plant.kinematics import RealKinematics
from forklift_core.plant.real_vehicle import load_real_vehicle

PRESTEER = {"real_cusp_presteer": True}
Q_OFF = 0.4  # the measured steering at the cusp, the new leg's target straight (0)


def cusp_rig(options=None, x1=1.5, xc=1.4):
    """The transport backs from the pallet to a cusp at ``xc`` (no heading miss there), then forward to ``x1``."""
    r = Rig(frames=True, operator="confirm_all", full_transport=True, core_options={**ON, **(options or {})})
    r.live_legs = {"transport": lambda rear: CuspPath(float(rear[0]), xc, x1, -1, yaw_c=0.0)}
    r.events = []
    r.loop.events = r.events.append
    r.start()
    r.submit()
    return r


def to_leg_switch(r, q=Q_OFF):
    """Ticks to the transport's leg switch; the measured steering then set to ``q`` (and the wait's axis watch, if on,
    started on it: a fake MCU's steering set in mid-hold would be a move the watch latches on)."""
    run_until(r, lambda rec: r.core.ms.phase == "transport" and r.core.trackers["transport"].leg_index == 1)
    r.mcu.q = q
    if r.loop._axis is not None:  # noqa: SLF001
        r.loop._axis["q0"] = q  # noqa: SLF001
    return r.loop._t(r.now)  # noqa: SLF001


def statuses(r):
    return [w["status"] for w in warnings(r, "cusp_presteer")]


def moving(frames):
    return [m for m in frames if m.left_wheel_rad_s != 0.0 or m.right_wheel_rad_s != 0.0]


def until_stage_ends(r, limit=4000):
    """The DRIVEs written by the stage's own ticks; the tick its end is noted may drive already (Codex plan r2 P2-6),
    so its frames are left out, as in the blocked stage's helper."""
    frames = []
    for _ in range(limit):
        k = len(r.transport.sent)
        r.tick()
        st = r.core.backoff_steer
        if (any(s in ("steered", "timeout", "ended") for s in statuses(r)) or r.core.commands.status in ENDED
                or (st is not None and st.get("outcome") is not None)):
            return frames
        frames += drives_since(r, k)
    raise AssertionError(f"the stage did not end: {statuses(r)}")


def test_the_leg_after_a_cusp_stands_and_steers_before_it_drives():
    r = cusp_rig(PRESTEER)
    t_switch = to_leg_switch(r)
    frames = until_stage_ends(r)
    ws = warnings(r, "cusp_presteer")
    assert [w["status"] for w in ws] == ["install", "steered"], ws
    assert ws[0]["phase"] == "transport" and ws[0]["leg"] == 1 and ws[0]["error_rad"] == pytest.approx(Q_OFF, abs=0.02)
    assert ws[0]["time_s"] > t_switch  # judged on the new leg's first valid request, not on the switch tick
    assert frames and not moving(frames), [(m.left_wheel_rad_s, m.right_wheel_rad_s) for m in moving(frames)]
    assert [m for m in frames if abs(m.steering_rad) < Q_OFF - 0.1]  # it steered standing
    assert abs(r.mcu.q) <= r.loop.kin.creep_threshold_rad + 1e-9
    k = len(r.transport.sent)
    run_until(r, lambda rec: moving(drives_since(r, k)))
    assert not warnings(r, "cusp_off_tolerance") and r.core.hooks.cusp_monitor().stop is None
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")
    got = r.loop.session.results[-1]["cusp_presteer"]
    assert got["legs"] >= 1 and got["steered"] >= 1 and got["timeouts"] == 0 and got["stand_s"] > 0.0


def test_without_the_option_nothing_stands_and_nothing_is_recorded():
    r = cusp_rig()
    to_leg_switch(r)
    k = len(r.transport.sent)
    run_until(r, lambda rec: moving(drives_since(r, k)))
    assert not warnings(r, "cusp_presteer") and r.core.backoff_steer is None
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert "cusp_presteer" not in r.loop.session.results[-1]


def test_a_steering_within_the_threshold_installs_nothing():
    r = cusp_rig(PRESTEER)
    to_leg_switch(r, q=0.03)
    k = len(r.transport.sent)
    run_until(r, lambda rec: moving(drives_since(r, k)))
    assert not warnings(r, "cusp_presteer") and r.core.backoff_steer is None


def test_a_steering_that_does_not_turn_times_out_and_the_leg_drives(monkeypatch):
    r = cusp_rig(PRESTEER)
    to_leg_switch(r)
    real_receive = type(r.mcu).receive

    def stuck(self, msg, seq):
        q = self.q
        real_receive(self, msg, seq)
        if isinstance(msg, Drive):
            self.q = q  # the steering motor does not move
    monkeypatch.setattr(type(r.mcu), "receive", stuck)
    frames = until_stage_ends(r, limit=8000)
    ws = warnings(r, "cusp_presteer")
    assert [w["status"] for w in ws] == ["install", "timeout"], ws
    assert ws[1]["elapsed_s"] == pytest.approx(10.0, abs=0.1)
    assert not moving(frames)
    k = len(r.transport.sent)
    run_until(r, lambda rec: moving(drives_since(r, k)) or r.core.commands.status in ENDED)
    assert moving(drives_since(r, k)), "the leg never drove after the limit"
    assert "steered" not in statuses(r)  # decided once
    assert r.core.backoff_steer is None and r.core.commands.status == "running"


@pytest.mark.parametrize("x1", [1.44], ids=["short_last_leg"])
def test_a_short_leg_standing_long_reaches_no_stall(x1, monkeypatch):
    """A 4 cm leg after the cusp standing 6 s (the steering held back for that long): neither the cusp watch's
    no_progress nor the end window's end_stall, and no arrival while it stands."""
    r = cusp_rig(PRESTEER, x1=x1)
    to_leg_switch(r)
    real_receive = type(r.mcu).receive
    t0 = r.loop._t(r.now)  # noqa: SLF001

    def slow(self, msg, seq):
        q = self.q
        real_receive(self, msg, seq)
        if isinstance(msg, Drive) and r.loop._t(r.now) - t0 < 6.0:  # noqa: SLF001
            self.q = q
    monkeypatch.setattr(type(r.mcu), "receive", slow)
    until_stage_ends(r, limit=8000)
    assert statuses(r) == ["install", "steered"], statuses(r)
    assert r.core.hooks.cusp_monitor().stop is None
    assert not warnings(r, "cusp_off_tolerance") and not warnings(r, "endpoint_off_tolerance")
    assert r.core.ms.phase == "transport"
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")


def test_the_monitor_forgets_its_windows_and_end_hold_on_a_stand():
    m = real_cusp.RealCuspMonitor(replan_phases=("transport",))
    m._progress.append((0.0, 0.0))  # noqa: SLF001
    m._mid.append((0.0, 0.0, 0.0))  # noqa: SLF001
    m._end = {"since": 0.0, "p": 0.0, "last": 0.0}  # noqa: SLF001
    m.note_obstacle(False, end_hold=True)
    m.note_stand()
    assert not m._progress and not m._mid and m._end is None and not m._end_hold  # noqa: SLF001


def test_a_blocked_backoff_stage_replaces_a_cusp_stage():
    r = cusp_rig(PRESTEER)
    to_leg_switch(r)
    run_until(r, lambda rec: r.core.backoff_steer is not None)
    st = r.core.backoff_steer
    assert st["kind"] == "cusp"
    t = r.loop._t(r.now)  # noqa: SLF001
    r.core.install_backoff_steer(t, {"phase": "transport", "tracker": id(r.core.trackers["transport"]),
                                     "mission_id": r.core.commands.mission_id, "since_s": t, "count": 1,
                                     "kappa_inv_m": 0.0, "noted": []})
    ws = warnings(r, "cusp_presteer")
    assert ws[-1]["status"] == "ended" and ws[-1]["why"] == "blocked", ws
    assert "kind" not in r.core.backoff_steer


def installed(r):
    to_leg_switch(r)
    run_until(r, lambda rec: r.core.backoff_steer is not None)
    st = r.core.backoff_steer
    assert st["kind"] == "cusp" and st["leg"] == 1
    return st


def test_the_wait_axis_watch_is_handed_over_before_the_steering_turns():
    r = cusp_rig(PRESTEER)
    st = installed(r)
    r.loop.play_standing = lambda: True
    r.loop._axis = {"h0": 0.0, "q0": Q_OFF, "end_pending": False}  # noqa: SLF001 -- the stand's wait started one
    assert r.loop._backoff_steer(r.loop._t(r.now), -0.05, False) == ("hand", st["kappa_inv_m"])  # noqa: SLF001
    r.loop._axis = None  # noqa: SLF001
    assert r.loop._backoff_steer(r.loop._t(r.now), -0.05, False)[0] == "steer"  # noqa: SLF001


def test_with_the_play_contact_unknown_the_stage_does_not_end_on_the_motor_angle():
    r = cusp_rig(PRESTEER)
    st = installed(r)
    play = SimpleNamespace(active=True, contact_known=False, wheel_range=lambda m: (float(m) - 0.045, float(m) + 0.045))
    r.loop.kin = SimpleNamespace(**{n: getattr(r.loop.kin, n) for n in ("cfg", "presteer_threshold_rad",
                                                                      "creep_threshold_rad")}, play=play)
    r.loop._axis = None  # noqa: SLF001
    r.loop._measured_steering = lambda: 0.0  # noqa: SLF001 -- the motor at the straight target (Codex plan r3 P2-2)
    st["kappa_inv_m"] = 0.0
    assert r.loop._backoff_steer(r.loop._t(r.now), -0.05, False) is not None  # noqa: SLF001
    assert st["outcome"] is None
    play.contact_known, play.wheel_range = True, (lambda m: (float(m), float(m)))
    assert r.loop._backoff_steer(r.loop._t(r.now), -0.05, False) is None and r.core.backoff_steer is None  # noqa: SLF001
    assert statuses(r)[-1] == "steered"


def test_a_leg_a_blocked_stage_owned_gets_no_cusp_stage_after_it():
    r = cusp_rig(PRESTEER)
    to_leg_switch(r)
    tr = r.core.trackers["transport"]
    t = r.loop._t(r.now)  # noqa: SLF001
    r.core.install_backoff_steer(t, {"phase": "transport", "tracker": id(tr), "mission_id": r.core.commands.mission_id,
                                     "since_s": t, "count": 1, "kappa_inv_m": 0.0, "noted": []})
    r.loop._cusp_presteer_judge(t, None, 0.0, 0.0, False)  # noqa: SLF001 -- a tick under the blocked stage
    r.core.backoff_steer = None  # its timeout
    k = len(r.transport.sent)
    run_until(r, lambda rec: moving(drives_since(r, k)) or r.core.commands.status in ENDED)
    assert not warnings(r, "cusp_presteer")


def test_past_the_limit_the_stage_hands_its_own_axis_watch_over_before_any_normal_drive():
    """Codex plan r3 P1: the stage's own wait started an axis watch and the standstill never confirmed -- past the
    limit (and past the blocked stage's grace) a hand-over frame, never a normal DRIVE while the watch is on."""
    r = cusp_rig(PRESTEER)
    st = installed(r)
    r.loop.play_standing = lambda: False
    r.loop._axis = {"h0": 0.0, "q0": Q_OFF, "end_pending": False}  # noqa: SLF001
    got = r.loop._backoff_steer(st["since_s"] + 16.0, -0.05, False)  # noqa: SLF001
    assert got is not None and got[0] == "hand" and statuses(r)[-1] == "timeout"
    r.loop._axis = None  # noqa: SLF001
    assert r.loop._backoff_steer(st["since_s"] + 16.1, -0.05, False) is None and r.core.backoff_steer is None  # noqa: SLF001


def test_a_new_leg_is_judged_on_the_tick_after_a_switch_inside_follow():
    """Codex plan r3 P2-3: the judgement looks at the leg before this tick's follow -- a switch inside it is not the new
    leg's first request; the next tick is."""
    r = cusp_rig(PRESTEER)
    to_leg_switch(r)
    tr = r.core.trackers["transport"]
    t = r.loop._t(r.now)  # noqa: SLF001
    req = SimpleNamespace(status="tracking")
    r.loop._measured_steering = lambda: Q_OFF  # noqa: SLF001
    r.loop._pre_follow = ("transport", tr, tr.leg_index - 1)  # noqa: SLF001 -- switched inside follow
    r.loop._cusp_presteer_judge(t, req, 0.05 * tr.leg_ahead()[1], 0.0, False)  # noqa: SLF001
    assert r.core.backoff_steer is None
    r.loop._pre_follow = ("transport", tr, tr.leg_index)  # noqa: SLF001
    r.loop._cusp_presteer_judge(t, req, 0.05 * tr.leg_ahead()[1], 0.0, False)  # noqa: SLF001
    assert r.core.backoff_steer is not None and r.core.backoff_steer["kind"] == "cusp"


def test_a_first_success_past_the_limit_is_a_timeout():
    """Codex r4 P2-4: the steering reaches the target only after 10 s -- ``timeout``, not ``steered``."""
    r = cusp_rig(PRESTEER)
    st = installed(r)
    r.loop._axis = None  # noqa: SLF001
    st["kappa_inv_m"] = 0.0
    r.loop._measured_steering = lambda: 0.0  # noqa: SLF001
    assert r.loop._backoff_steer(st["since_s"] + 10.02, -0.05, False) is None  # noqa: SLF001
    assert statuses(r) == ["install", "timeout"] and r.core.backoff_steer is None


def test_a_stale_blocked_stage_gives_way_to_the_new_legs_judgement():
    """Codex r4 P2-3: a blocked stage of an earlier path still in the slot -- cleared before the new path's first
    request is judged, so that request installs the cusp stage on its own tick."""
    r = cusp_rig(PRESTEER)
    to_leg_switch(r)
    tr = r.core.trackers["transport"]
    t = r.loop._t(r.now)  # noqa: SLF001
    r.core.backoff_steer = {"phase": "transport", "tracker": id(object()), "mission_id": r.core.commands.mission_id,
                            "since_s": t, "count": 1, "kappa_inv_m": 0.0, "noted": []}
    r.loop._measured_steering = lambda: Q_OFF  # noqa: SLF001
    r.loop._pre_follow = ("transport", tr, tr.leg_index)  # noqa: SLF001
    r.loop._cusp_presteer_judge(t, SimpleNamespace(status="tracking"), 0.05 * tr.leg_ahead()[1], 0.0, False)  # noqa: SLF001
    assert r.core.backoff_steer is not None and r.core.backoff_steer["kind"] == "cusp"


def test_a_wait_after_steered_hands_its_watch_over_before_the_legs_first_move():
    """Codex r7 P1: the stage ended ``steered`` and the leg has not moved; a later wait's axis watch is on when the
    permission allows the move -- that tick's frame is the hand-over (wheels 0), the move comes after it, marked as the
    stage's ``move``."""
    r = cusp_rig(PRESTEER)
    to_leg_switch(r, q=0.0)  # nothing to steer: the leg as the stage would have left it, not moved yet
    tr = r.core.trackers["transport"]
    r.loop._presteer_after = {"tracker": tr, "leg": tr.leg_index, "mission": r.core.commands.mission_id,  # noqa: SLF001
                              "stage_s": 1.0}
    r.mcu.q = 0.05  # the wait held the steering 0.05 from this leg's straight: its next DRIVE would move the watch
    # a wait's watch still on at this tick's permission (the rig's last frames were moves, which would end it at the
    # tick's STATE: kept on for the one tick)
    r.loop._axis = {"h0": float(r.mcu.lift), "q0": float(r.mcu.q), "end_pending": False}  # noqa: SLF001
    end_ = r.loop._axis_end  # noqa: SLF001
    r.loop._axis_end = lambda *a, **k: None  # noqa: SLF001
    k = len(r.transport.sent)
    r.tick()
    first = drives_since(r, k)
    assert first and not moving(first), first
    r.loop._axis_end, r.loop._axis = end_, None  # noqa: SLF001
    k = len(r.transport.sent)
    run_until(r, lambda rec: moving(drives_since(r, k)))
    assert r.loop._presteer_after["moved"]  # noqa: SLF001 -- kept for the leg (Codex r8 P1): a later wait hands over too
    run_until(r, lambda rec: abs(r.loop._measured_steering() or 0.0) < 1e-3)  # noqa: SLF001
    r.mcu.q = 0.05
    r.loop._axis = {"h0": float(r.mcu.lift), "q0": float(r.mcu.q), "end_pending": False}  # noqa: SLF001
    r.loop._axis_end = lambda *a, **k: None  # noqa: SLF001
    k = len(r.transport.sent)
    r.tick()
    assert drives_since(r, k) and not moving(drives_since(r, k))
    r.loop._axis_end, r.loop._axis = end_, None  # noqa: SLF001
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")


def test_a_short_wait_on_the_steered_leg_with_the_steering_kept_rolls_on_as_before():
    """Codex r9 P2: a short snapshot wait mid-drive on the steered leg whose next steering stays within half the watch's
    tolerance -- no hand-over, the drive goes on."""
    r = cusp_rig(PRESTEER)
    to_leg_switch(r, q=0.0)
    tr = r.core.trackers["transport"]
    r.loop._presteer_after = {"tracker": tr, "leg": tr.leg_index, "mission": r.core.commands.mission_id,  # noqa: SLF001
                              "stage_s": 1.0, "moved": True}
    r.loop._axis = {"h0": float(r.mcu.lift), "q0": float(r.mcu.q), "end_pending": False}  # noqa: SLF001
    r.loop._axis_end = lambda *a, **k: None  # noqa: SLF001
    k = len(r.transport.sent)
    r.tick()
    assert moving(drives_since(r, k))


def test_the_trip_check_reads_the_measured_tables_motor_target():
    """docs/plans/2026-12-22-operating-link-play.md 1: no settle-in to follow, no ``comp`` to read."""
    r = cusp_rig(PRESTEER)
    vehicle = load_real_vehicle(Path(__file__).resolve().parents[3] / "config/real/vehicle.yaml")
    kin = r.loop.kin = RealKinematics(vehicle, link=steer_link.load(use="loose"))
    kin.play.measured(0.0)
    r.loop._measured_steering = lambda: 0.0  # noqa: SLF001
    motor = kin.play.motor_target(vehicle.steering.angle(0.1), 0.0)
    for q0, trips in ((motor, False), (motor - 0.03, True)):
        r.loop._axis = {"h0": 0.0, "q0": q0, "end_pending": False}  # noqa: SLF001
        assert r.loop._presteer_would_trip(0.1) is trips  # noqa: SLF001


def test_the_trip_check_follows_the_play_settle_in_outside_the_auto_angles():
    """Codex r10 P1: a wheel outside the AUTO angles -- the frame's steering settles in first (``settle_target``), so the
    check reads that, not the bare motor target; without changing the play model's state."""
    r = cusp_rig(PRESTEER)
    calls = []
    play = SimpleNamespace(active=True, contact_known=True, _settled=False,
                           comp=SimpleNamespace(auto_angle_range=(-0.19, 0.19)),
                           wheel=lambda m: float(m), settle_target=lambda t: calls.append(t) or 0.17,
                           motor_target=lambda t, m: float(t))
    # the frame's bare target 0.19 is within 0.01 of the watch's 0.1966; settled in to 0.17 it is not
    r.loop.kin = SimpleNamespace(cfg=SimpleNamespace(steering=SimpleNamespace(angle=lambda k: 0.19)), play=play)
    r.loop._measured_steering = lambda: 0.1966  # noqa: SLF001 -- past the AUTO angles
    r.loop._axis = {"h0": 0.0, "q0": 0.1966, "end_pending": False}  # noqa: SLF001
    assert r.loop._presteer_would_trip(0.3) and calls == [0.19]  # noqa: SLF001
    assert play._settled is False


@pytest.mark.parametrize("table", (False, True))
def test_with_the_table_a_waits_watch_is_handed_over_before_the_motor_crosses_the_play(monkeypatch, table):
    """Codex 2a r1 P2: a snapshot wait's watch began at 0, the motor drifted to +0.012, straight is asked: the table sends
    the motor to about +0.056 -- past the watch's 0.02 rad on the first DRIVE's STATE, an emergency stop for a normal
    start. The tick hands the watch over first (wheels 0, the steering held). Without the table the motor goes back to 0
    and the drive goes on as before."""
    import real_loop_rig as rig

    from forklift_core.plant.link_play import LinkPlay

    if table:
        monkeypatch.setattr(rig.KIN, "play", LinkPlay(steer_link.load(use="loose"), rig.KIN.cfg.steering))
    r = cusp_rig()
    to_leg_switch(r, q=0.0)
    k0 = len(r.transport.sent)
    run_until(r, lambda rec: moving(drives_since(r, k0)))
    before = drives_since(r, k0)[-1].steering_rad
    r.mcu.q = 0.012
    r.loop._axis = {"h0": float(r.mcu.lift), "q0": 0.0, "end_pending": False}  # noqa: SLF001
    end_ = r.loop._axis_end  # noqa: SLF001
    r.loop._axis_end = lambda *a, **k: None  # noqa: SLF001
    k = len(r.transport.sent)
    r.tick()
    frames = drives_since(r, k)
    assert frames and bool(moving(frames)) is not table
    if table:
        assert all(m.steering_rad == before for m in frames)  # the steering held where the last frame had it
    r.loop._axis_end, r.loop._axis = end_, None  # noqa: SLF001
    k = len(r.transport.sent)
    run_until(r, lambda rec: moving(drives_since(r, k)))
