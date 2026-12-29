"""The registered pallet's insert follows the SLAM to its end (docs/plans/2026-12-17-insert-follow-slam.md): with the steering's
play the motor's angle is not the wheels', and 1.4 m held on the odometry ended 17 cm off inside the pallet (mock day run 29597)."""

import math

import pytest
from forklift_core.live import real_autonomy as ra
from real_loop_rig import PALLET, Plan, Rig

FOLLOW = {"known_approach_late_hold": True, "known_insert_follow": True}
TIP_M = 1.29
FACE_X = PALLET[0] - 0.3
APPROACH_X, INSERT_X = FACE_X - 0.10 - TIP_M, FACE_X - TIP_M + 0.33


def rig(bypass=True, margin=0.045, layer=False, before=None, **options):
    r = Rig(frames=True, operator="confirm_all", full_transport=True, reloc=True, plan=Plan(APPROACH_X, INSERT_X),
            real_layer=layer, core_options={**FOLLOW, **options})
    if bypass:
        r.loop.bypass.add("d5_pocket")
    r.core.insert_side_margin_m = margin
    r.start()
    if before is not None:
        before(r)
    r.submit()
    return r


def ended(r):
    return r.permit.state == ra.LATCHED or r.core.commands.end_reason is not None


def run_until(r, cond, limit=8000):
    for _ in range(limit):
        rec = r.tick()
        if cond(rec):
            return rec
    raise AssertionError(f"not reached: phase {r.core.ms.phase} end {r.core.commands.end_reason} permit {r.permit.state} "
                         f"mode {r.tracker.mode}")


def to_lift(r):
    run_until(r, lambda rec: r.core.ms.phase == "lift" or ended(r))
    assert r.core.ms.phase == "lift", (r.core.ms.phase, r.core.commands.end_reason)


def holds(r):
    return [(h["phase"], h["event"]) for h in r.core.slam["holds"]]


def test_the_hold_begins_at_the_lift():
    r = rig()
    run_until(r, lambda rec: r.core.ms.phase == "insert")
    assert r.core.docking_follows_slam() is True and r.tracker.mode == "tracking" and holds(r) == []
    to_lift(r)
    assert holds(r) == [("lift", "hold")] and r.tracker.mode == "holding"
    assert r.core.hold_mission_id == r.core.commands.mission_id


def test_a_correction_inside_the_pocket_is_followed():
    r = rig()
    run_until(r, lambda rec: r.core.ms.phase == "insert")
    r.slam.correction = (0.0, 0.005, 0.0)
    r.tick(12)
    assert r.tracker.applied[0] == (0.0, 0.005, 0.0) == tuple(r.core.obstacle["applied"])
    to_lift(r)


def test_only_the_insert_looks_further_ahead():
    r = rig()
    run_until(r, lambda rec: r.core.ms.phase == "insert")
    assert r.core.trackers["insert"].config.lookahead_m == 0.60 and r.core.trackers["approach"].config.lookahead_m == 0.28


@pytest.mark.parametrize("bypass, option", [(False, True), (True, False)])
def test_with_the_pocket_check_on_or_the_option_off_the_hold_is_as_before(bypass, option):
    r = rig(bypass=bypass, known_insert_follow=option)
    to_lift(r)
    assert r.core.docking_follows_slam() is False
    assert holds(r) == [("approach", "hold")] and r.core.trackers["insert"].config.lookahead_m == 0.28


def test_a_jump_stands_and_is_dropped_when_not_said_again():
    r = rig()
    run_until(r, lambda rec: r.core.ms.phase == "insert" and r.core.trackers["insert"].remaining_to_goal_m() < 0.3)
    r.slam.correction = (0.0, 0.04, 0.0)
    run_until(r, lambda rec: r.tracker.jump is not None, limit=20)
    r.slam.correction = (0.0, 0.0, 0.0)
    r.tick(2)
    assert r.core.slam_jump_why() == "slam_jump"
    run_until(r, lambda rec: r.tracker.jump is None, limit=20)
    assert r.tracker.applied[0] == (0.0, 0.0, 0.0)
    assert [e["how"] for e in r.core.state["slam_jumps"]] == ["dropped"]
    to_lift(r)


def test_a_jump_said_twice_is_followed():
    r = rig()
    run_until(r, lambda rec: r.core.ms.phase == "insert")
    r.slam.correction = (0.0, 0.025, 0.0)
    run_until(r, lambda rec: r.tracker.applied[0] == (0.0, 0.025, 0.0), limit=40)
    assert [e["how"] for e in r.core.state["slam_jumps"]] == ["confirmed"]
    to_lift(r)


def test_answers_that_never_agree_end_the_insert():
    r = rig()
    run_until(r, lambda rec: r.core.ms.phase == "insert")
    for k in range(400):
        r.slam.correction = (0.0, 0.05 if (k // 5) % 2 else -0.05, 0.0)
        r.tick()
        if ended(r):
            break
    assert "insert_slam_jump" in str(r.core.commands.end_reason), r.core.commands.end_reason
    assert r.tracker.applied[0] == (0.0, 0.0, 0.0)


@pytest.mark.parametrize("phase", ["approach", "insert"])
def test_a_place_missed_sideways_at_the_end_is_warned_and_the_mission_goes_on(phase):
    """The tracker arrives within 8 mm only; a correction of the last centimetres left it standing for good."""
    r = rig()
    run_until(r, lambda rec: r.core.ms.phase == phase and r.core.trackers[phase].remaining_to_goal_m() < 0.02)
    r.slam.correction = (0.0, 0.015, 0.0)
    to_lift(r)
    rows = r.core.state.get("endpoint_off_tolerance", [])
    assert [q["phase"] for q in rows] and rows[0]["phase"] == phase and rows[0]["position_error_m"] > 0.008


@pytest.mark.parametrize("phase", ["approach", "insert"])
def test_a_place_missed_sideways_ends_where_the_permission_lets_the_last_millimetres_not_be_crept(phase):
    """Mock day 29704: 1.1 mm of the way left, 9.7 mm off it, and the permission's own zero until the mission's end."""
    r = rig()
    permission = r.core.permission

    def short(*a, **k):
        out = permission(*a, **k)
        if r.core.ms.phase == phase and r.core.trackers[phase].remaining_to_goal_m() < 0.003:
            r.core.state["motion_hold"] = "residual_over_allowed"
            out.requested_speed, out.obstacle_hold = 0.0, True
        return out

    r.core.permission = short
    run_until(r, lambda rec: r.core.ms.phase == phase and r.core.trackers[phase].remaining_to_goal_m() < 0.02)
    r.slam.correction = (0.0, 0.010, 0.0)
    to_lift(r)
    rows = r.core.state.get("endpoint_off_tolerance", [])
    assert rows and rows[0]["phase"] == phase and rows[0]["position_error_m"] > 0.008
    assert 0.0 < rows[0]["way_left_m"] <= 0.008  # the depth it falls short by, in the insert


def test_a_correction_that_moves_the_truck_back_at_the_approachs_end_drives_on():
    """Codex round 4 P2: the way left is the present pose's, not the nearest there was."""
    r = rig()
    run_until(r, lambda rec: r.core.ms.phase == "approach" and r.core.trackers["approach"].here_to_goal_m() is not None
              and r.core.trackers["approach"].here_to_goal_m() < 0.02)
    r.slam.correction = (0.0, 0.010, 0.0)
    run_until(r, lambda rec: r.core.trackers["approach"].here_to_goal_m() < 0.0085)  # just before the end (0.008 m)
    r.slam.correction = (-0.040, 0.010, 0.0)  # said again by the next answer: a jump agreed
    run_until(r, lambda rec: r.core.ms.phase == "insert")
    rows = r.core.state.get("endpoint_off_tolerance", [])
    assert rows and rows[0]["way_left_m"] <= 0.008, rows


def test_forks_beside_the_pocket_before_the_insert_end_the_mission_with_the_cargo_free():
    r = rig()
    run_until(r, lambda rec: r.core.ms.phase == "approach" and r.core.trackers["approach"].remaining_to_goal_m() < 0.03)
    for k in range(4):
        r.slam.correction = (0.0, 0.015 * (k + 1), 0.0)
        r.tick(6)
    run_until(r, lambda rec: ended(r) or r.core.ms.phase == "insert")
    assert r.core.ms.phase != "insert" and r.core.commands.end_reason == "insert_side_margin:before"
    assert r.core.cargo.relation == "free" and not r.core.cargo.pocket_entered and r.core.field_recovery is None
    r.tick(50)
    pallet = next(iter(r.core.targets.pallets.values()))  # still placed where the operator put it, as is the drop
    assert pallet.state != "unknown" and (pallet.pose.x_m, pallet.pose.y_m) == pytest.approx(PALLET[:2])
    assert r.core.targets.destinations


def test_forks_outside_the_margin_in_the_pocket_stop_for_the_field_recovery():
    r = rig()
    rows = emitted(r)
    run_until(r, lambda rec: r.core.ms.phase == "insert" and r.core.trackers["insert"].remaining_to_goal_m() < 0.2)
    for k in range(4):
        r.slam.correction = (0.0, 0.016 * (k + 1), 0.0)
        r.tick(6)
    run_until(r, lambda rec: ended(r), limit=100)
    assert r.core.commands.end_reason == "insert_side_margin:inside"
    row = [q for q in rows if q["t"] == "docking_end"][0]["insert_side"]  # told before the mission's end clears it
    assert row["side_m"] > 0.045 == row["margin_m"]


def test_a_margin_nobody_knows_is_warned_once_and_limits_nothing():
    r = rig(margin=None)
    run_until(r, lambda rec: r.core.ms.phase == "insert")
    for k in range(4):
        r.slam.correction = (0.0, 0.016 * (k + 1), 0.0)
        r.tick(6)
    to_lift(r)


def test_the_side_is_the_worst_of_the_tips_and_the_face():
    from forklift_core.mission.insert_follow import fork_side_m

    pallet = (3.0, 0.0, 0.0)
    tips, face = fork_side_m((1.71, 0.01, 0.0), pallet, tip_m=1.29, pallet_depth_m=0.6)
    assert tips == pytest.approx(0.01) == face
    yaw = math.radians(2.0)
    tips, face = fork_side_m((1.71, 0.0, yaw), pallet, tip_m=1.29, pallet_depth_m=0.6)
    assert tips == pytest.approx(1.29 * math.sin(yaw)) and face == pytest.approx(0.99 * math.tan(yaw))
    # the pallet turned by half a turn is entered from its other side: the same line
    tips, face = fork_side_m((1.71, 0.01, 0.0), (3.0, 0.0, math.pi), tip_m=1.29, pallet_depth_m=0.6)
    assert abs(tips) == pytest.approx(0.01) == abs(face)


def test_a_slam_gone_quiet_in_the_pocket_stands_and_goes_on_with_its_return():
    r = rig()
    run_until(r, lambda rec: r.core.ms.phase == "insert" and r.core.trackers["insert"].remaining_to_goal_m() < 0.3)
    r.slam.auto = False
    r.tick(60)
    x0 = r.loop.odom_pose[0]
    r.tick(40)
    assert r.loop.odom_pose[0] == pytest.approx(x0, abs=1e-4) and not ended(r)
    r.slam.auto = True
    to_lift(r)


def test_the_real_run_follows():
    from forklift_core.live.real_run import core_options

    assert core_options({"drive_acceleration_mps2": 0.3}, 0.2)["known_insert_follow"] is True


def emitted(r):
    rows, was = [], r.loop._emit  # noqa: SLF001
    r.loop._emit = lambda row: (rows.append(row), was(row))[1]  # noqa: SLF001
    return rows


@pytest.mark.parametrize("bypass", [True, False])
def test_the_answers_of_the_approach_and_the_insert_are_recorded_held_or_followed(bypass):
    r = rig(bypass=bypass)
    rows = emitted(r)
    run_until(r, lambda rec: r.core.ms.phase == "insert")
    r.slam.correction = (0.0, 0.004, 0.0)
    to_lift(r)
    got = [q for q in rows if q["t"] == "docking_slam"]
    assert {q["phase"] for q in got} == {"approach", "insert"}
    last = got[-1]
    assert last["received"] == [0.0, 0.004, 0.0] and last["jump"] is False
    assert last["applied"] == ([0.0, 0.004, 0.0] if bypass else [0.0, 0.0, 0.0])
    assert last["mode"] == ("tracking" if bypass else "holding") and len(last["rear"]) == 3 and "odom" in last


def test_the_gyro_is_recorded_raw_from_the_approach_to_the_lift():
    class Gyro:
        on, n = False, 0

        def keep_gyro(self, on):
            self.on = on

        def drain_gyro(self):
            self.n += 40
            return [(k, None, 0.0, 0.0, 0.01) for k in range(self.n - 40, self.n)] if self.on else []

    r = rig()
    rows, g = emitted(r), Gyro()
    r.loop.gyro_source = g
    run_until(r, lambda rec: r.core.ms.phase == "approach")
    to_lift(r)
    r.tick(3)
    got = [q for q in rows if q["t"] == "imu_gyro"]
    assert {q["phase"] for q in got} >= {"approach", "insert"} and g.on is False
    assert all(len(s) == 5 for q in got for s in q["samples"])
    n = [s[0] for q in got for s in q["samples"]]
    assert n == sorted(n) and len(got) < len(n)  # batched


@pytest.mark.parametrize("depth, width, margin", [
    (0.295, 0.455, 0.045),  # the bundled pallet entered at its 45.5 cm face, 19.0 cm between the forks' centres
    (0.455, 0.295, None),  # the forks do not go in on that side
    (0.6, 0.8, None),  # another pallet: its walls are not known here
    (None, None, None),
])
def test_the_margin_is_the_measured_bundled_pallets_recognition_or_not(depth, width, margin):
    from types import SimpleNamespace

    from forklift_core.live.real_run import pallet_side_margin

    got = pallet_side_margin(SimpleNamespace(pallet_depth_m=depth, pallet_width_m=width))
    assert got == (None if margin is None else pytest.approx(margin))


def test_an_unreadable_measurement_file_leaves_the_margin_unknown(tmp_path):
    from types import SimpleNamespace

    from forklift_core.live.real_run import pallet_side_margin

    cfg = SimpleNamespace(pallet_depth_m=0.295, pallet_width_m=0.455)
    assert pallet_side_margin(cfg, tmp_path / "none.yaml") is None
    (tmp_path / "bad.yaml").write_text("face_42: {leg_spacing_cm: {value: null}}\n")
    assert pallet_side_margin(cfg, tmp_path / "bad.yaml") is None


def test_the_run_argument_turns_it_off():
    from forklift_core.live.real_run import core_options

    assert core_options({"drive_acceleration_mps2": 0.3}, 0.2, insert_follow=False)["known_insert_follow"] is False


def test_the_status_says_whether_the_next_registered_pallets_insert_follows():
    r = rig()
    r.tick(1)
    assert r.loop.real_status(r.now)["insert_follow"] == {"on": True, "why": None}
    r = rig(bypass=False)
    r.tick(1)
    assert r.loop.real_status(r.now)["insert_follow"] == {"on": False, "why": "d5_pocket_on"}
    r = rig(known_insert_follow=False)
    r.tick(1)
    assert r.loop.real_status(r.now)["insert_follow"] == {"on": False, "why": "switched_off"}


def insert_begun(r):
    run_until(r, lambda rec: r.core.ms.phase == "insert" and r.core.trackers["insert"].remaining_to_goal_m() < 0.3)


@pytest.mark.parametrize("along", [-0.015, 0.015])
def test_along_the_way_in_the_insert_drives_by_the_wheels(along):
    """Codex implementation review P1-1: corrections leaning along the pallet pass the jump and the side checks, and drove
    the forks 22 mm deeper than a hold does. The depth is the wheels' from the insert's first correction."""
    ends = []
    for lean in (0.0, along):
        r = rig()
        insert_begun(r)
        r.slam.correction = (lean, 0.0, 0.0)
        r.tick(12)
        r.slam.correction = (2 * lean, 0.0, 0.0)
        to_lift(r)
        ends.append(r.loop.odom_pose[0])
    assert ends[0] == pytest.approx(INSERT_X, abs=0.01) and ends[1] == pytest.approx(ends[0], abs=0.003)


def test_a_correction_gone_and_back_along_the_way_in_does_not_end_the_insert_short():
    """Codex implementation review P1-2: 60 mm forward and back used the path up 40 mm before its end."""
    r = rig()
    run_until(r, lambda rec: r.core.ms.phase == "insert" and r.core.trackers["insert"].remaining_to_goal_m() < 0.05)
    r.slam.correction = (0.06, 0.013, 0.0)
    r.tick(12)
    r.slam.correction = (0.0, 0.0, 0.0)
    to_lift(r)
    assert r.loop.odom_pose[0] == pytest.approx(INSERT_X, abs=0.01)


def test_the_jumps_three_seconds_do_not_run_while_the_slam_is_silent():
    """Codex implementation review P2-3: the wait is for answers that agree; a silence has the stale wait's own end."""
    r = rig()
    insert_begun(r)
    r.slam.correction = (0.0, 0.033, 0.0)
    run_until(r, lambda rec: r.tracker.jump is not None, limit=20)
    r.slam.auto = False
    r.tick(175)
    assert not ended(r) and r.core.slam_jump_why() == "slam_jump"
    r.slam.correction = (0.0, -0.033, 0.0)  # neither: the candidate is this one now, its answer still waited for
    r.slam.auto = True
    run_until(r, lambda rec: r.tracker.jump is not None and r.tracker.jump[1] < 0.0, limit=20)
    r.tick()
    assert not ended(r)


def test_the_next_mission_judges_its_own_answers_only():
    """Codex implementation review P2-4: three answers of the mission before ended the next one at its first."""
    r = rig()
    insert_begun(r)
    r.core._side_seen, r.core._slam_jump = (3, 2), {"time_s": 0.0}  # noqa: SLF001 -- as a mission ended there leaves them
    r.core._docking_of = "an-earlier-mission"  # noqa: SLF001
    r.tick()
    assert r.core.insert_side_why() is None and r.core.slam_jump_why() is None
    to_lift(r)


def test_a_raised_picks_lift_watches_the_jumps_and_the_side_before_the_insert():
    """Codex implementation review P2-5: the stand-and-lift between the approach and the insert had no check."""
    r = rig()
    run_until(r, lambda rec: r.core.ms.phase == "insert")
    r.core.ms.phase = "raise_pick"
    for k in range(8):
        r.slam.correction = (0.0, min(0.015 * (k + 1), 0.06), 0.0)
        r.tick(6)
        if ended(r):
            break
    assert r.core.commands.end_reason == "insert_side_margin:before"


@pytest.mark.parametrize("along", [0.0, 0.02, 0.03, -0.03])
def test_the_drive_permission_ends_the_insert_where_the_follower_does(along):
    """With the real obstacle layer: the permission read the path's end by the map pose, the follower by the wheels --
    a correction 20 mm along the way in stood the truck short of its end until the field recovery (Codex round 2)."""
    r = rig(layer=True)
    run_until(r, lambda rec: r.core.ms.phase == "insert" and r.core.trackers["insert"].remaining_to_goal_m() < 0.3)
    for k in range(3):
        r.slam.correction = (along * (k + 1) / 3, 0.0, 0.0)
        r.tick(12)
    to_lift(r)
    assert r.loop.odom_pose[0] == pytest.approx(INSERT_X, abs=0.01)


def test_one_answer_at_the_inserts_start_does_not_set_its_depth():
    """Codex round 2 P1-1: an answer 19 mm along the way in just as the insert began, gone with the next, left it short."""
    first = rig()
    run_until(first, lambda rec: first.core.ms.phase == "insert")
    r = rig()
    r.tick(len(first.loop.records) - len(r.loop.records) - 5)
    assert r.core.ms.phase == "approach"
    r.slam.correction = (0.019, 0.0, 0.0)
    run_until(r, lambda rec: r.tracker.received[0][0] > 0.01, limit=20)
    r.slam.correction = (0.0, 0.0, 0.0)
    to_lift(r)
    assert r.loop.odom_pose[0] == pytest.approx(INSERT_X, abs=0.01)


def test_a_jump_confirmed_at_the_approachs_end_and_gone_in_the_insert_does_not_leave_it_short():
    """Codex round 2 P1-2: 60 mm along the way in ended the approach 68 mm early and set the insert's depth, then went."""
    r = rig(layer=True)
    run_until(r, lambda rec: r.core.ms.phase == "approach" and r.core.trackers["approach"].remaining_to_goal_m() < 0.08)
    r.slam.correction = (0.06, 0.0, 0.0)
    run_until(r, lambda rec: r.core.ms.phase == "insert" or ended(r), limit=600)
    assert r.core.ms.phase == "insert" and r.loop.odom_pose[0] < APPROACH_X - 0.05
    r.tick(2)
    r.slam.correction = (0.0, 0.0, 0.0)
    to_lift(r)
    assert r.loop.odom_pose[0] == pytest.approx(INSERT_X, abs=0.01)


def test_the_jumps_seconds_count_no_gap_between_the_ticks_it_is_judged_at():
    """Codex round 2 P2-4: each end of a silence added up to 0.1 s of it."""
    r = rig()
    insert_begun(r)
    r.slam.correction = (0.0, 0.033, 0.0)
    run_until(r, lambda rec: r.tracker.jump is not None, limit=20)
    r.tick(2)
    stood = r.core._jump_clock[1]
    t, rear, tracking = r.core._jump_clock[0], r.core.hooks.rear(), r.core.ms.last_tracking
    for k in (1, 2, 3):  # 60 ms of silence: these ticks are the stale wait's, the jump is not judged at them
        r.core._jump_note(t + 0.02 * k)
    r.core._jump_note(t + 0.08)
    assert r.core.docking_end(t + 0.08, rear, tracking) is None and r.core._jump_clock[1] == stood
    r.core._jump_note(t + 0.10)
    r.core.docking_end(t + 0.10, rear, tracking)
    assert r.core._jump_clock[1] == pytest.approx(stood + 0.02)


def test_answers_the_jump_check_dropped_have_no_say_in_the_inserts_depth():
    """Codex round 3 P1-1: 60 and 90 mm in turns, never two alike, dropped -- and more than half of the answers kept."""
    r = rig()
    run_until(r, lambda rec: getattr(r.tracker, "jump_watch", None) is not None)
    for k in range(250):
        r.slam.correction = (-0.06 - 0.03 * (k % 2), 0.0, 0.0) if k % 25 else (0.0, 0.0, 0.0)  # dropped each 2.4 s
        before = r.tracker.received[1]
        run_until(r, lambda rec: r.tracker.received[1] != before, limit=20)
    assert not ended(r) and r.core.ms.phase == "approach" and r.tracker.applied[0] == (0.0, 0.0, 0.0)
    r.slam.correction = (0.0, 0.0, 0.0)
    to_lift(r)
    assert r.loop.odom_pose[0] == pytest.approx(INSERT_X, abs=0.01)


def test_the_answers_of_the_window_are_those_received_in_it():
    """Codex round 3 P2-1: the last answer before the window opened had a vote."""
    r = rig()
    run_until(r, lambda rec: getattr(r.tracker, "jump_watch", None) is not None)
    n = len(r.tracker.watch_taken)
    last = r.tracker.received[1]
    assert n == 0 or last > r.loop._t(r.now) - 0.11  # noqa: SLF001
    run_until(r, lambda rec: r.tracker.received[1] != last, limit=20)
    assert len(r.tracker.watch_taken) == n + 1


# --- the play compensation through the docking (the same plan, "The compensation stops before the pallet") -----------
def test_the_play_compensation_runs_from_the_approach_into_the_insert_and_a_lost_side_drives_on(monkeypatch):
    """Every 20 ms tick of the real loop: the side found on the approach is still known in the insert, the motor gets the
    half there, and a side lost between the pocket's walls neither stands the truck nor ends it."""
    import real_loop_rig as rig_
    from forklift_core.plant.real_play import PlayCompensation, RealPlayModel

    lo, hi = rig_.KIN.cfg.steering.angle_range
    play = RealPlayModel(PlayCompensation(
        half_up_rad=0.03, half_down_rad=0.03, full_play_upper_rad=0.066, angle_range=(lo, hi), auto_angle_range=(-0.2326, 0.2326),
        command_margin_rad=0.01, ceiling_rad=(lo + 0.01, hi - 0.01), mechanism_end_rad=hi,
        conditions=frozenset({"unloaded_forward", "unloaded_reverse", "loaded_forward", "loaded_reverse"})))
    r = rig()
    monkeypatch.setattr(rig_.KIN, "play", play)
    monkeypatch.setattr(r.core.hooks, "play_standing", lambda: abs(r.loop.speed.signed_mps) < 1e-3, raising=False)
    asked, motor = [], play.motor_target
    monkeypatch.setattr(play, "motor_target", lambda q, m: asked.append((r.core.ms.phase, play.contact_known, q, motor(q, m))) or asked[-1][3])
    run_until(r, lambda rec: r.core.ms.phase == "insert")
    docked = [a for a in asked if a[0] == "approach"]
    assert docked and docked[-1][1] and play.contact_known
    for _ in range(50):
        r.tick()
    inside = [a for a in asked if a[0] == "insert"]
    assert len(inside) > 20 and all(known for _, known, _, _ in inside)
    assert any(abs(out - q) == pytest.approx(0.03) for _, _, q, out in inside)
    play.lost()
    del asked[:]
    to_lift(r)
    assert all(out == q for _, known, q, out in asked if not known) and any(not known for _, known, _, _ in asked)
    assert sum(n for (_, kind, _), n in r.loop.warn_counts.items() if kind == "play_side_unknown") == 1


def test_steered_by_the_camera_the_side_is_judged_by_it_too():
    """The pallet 5 cm beside its place on the map: by the map the forks are at the pocket's wall, by the camera in its middle."""
    r = rig()
    insert_begun(r)
    look = r.loop._deck_look_tick  # noqa: SLF001

    def seen(now_ns, rear):
        look(now_ns, rear)
        if r.core.ms.phase == "insert":
            r.core.insert_sight = (0.0, 0.0)

    r.loop._deck_look_tick = seen  # noqa: SLF001
    for k in range(4):
        r.slam.correction = (0.0, 0.016 * (k + 1), 0.0)  # past the margin: without the camera the field recovery, above
        r.tick(6)
    to_lift(r)


@pytest.mark.parametrize("yaw", [0.0, math.pi])
def test_the_pose_as_seen_keeps_the_way_along_the_pallet(yaw):
    from forklift_core.mission.insert_follow import fork_side_m, rear_as_seen

    pose = rear_as_seen((1.71, 0.03, 0.02), (3.0, 0.0, yaw), 0.01, -0.01)
    assert pose == pytest.approx((1.71, 0.01, -0.01))
    assert fork_side_m(pose, (3.0, 0.0, yaw), tip_m=1.29, pallet_depth_m=0.6)[0] == pytest.approx(0.01 - 1.29 * math.sin(0.01))


@pytest.mark.parametrize("reads", [False, True])
def test_the_camera_outside_the_margin_ends_the_insert_on_new_reads_alone(reads):
    """5 cm beside by the camera: one read of it, however many scans come meanwhile, is one answer; and with no more reads
    coming the truck does not stand there for one (Codex)."""
    r = rig()
    insert_begun(r)
    look, n = r.loop._deck_look_tick, [0]  # noqa: SLF001

    def seen(now_ns, rear):
        look(now_ns, rear)
        if r.core.ms.phase == "insert":
            n[0] += reads
            r.core.insert_sight, r.core.insert_sight_n = (0.05, 0.0), n[0] // 5

    r.loop._deck_look_tick = seen  # noqa: SLF001
    r.tick(40)
    assert ended(r) is reads
    if not reads:
        to_lift(r)
    else:
        assert r.core.commands.end_reason == "insert_side_margin:inside"


@pytest.mark.parametrize("came, back, ends", [(2, False, False), (3, False, True), (4, False, True), (3, True, False), (4, True, False)])
def test_the_camera_outside_and_then_silent(came, back, ends):
    """Three answers of it and no more reads: nothing has said the forks are inside again, the insert ends (Codex). ``back``: the
    heading, the map's own, comes back and they are inside by the last reads: it goes on (Codex)."""
    r = rig()
    insert_begun(r)
    look, n = r.loop._deck_look_tick, [0]  # noqa: SLF001

    def seen(now_ns, rear):
        look(now_ns, rear)
        if r.core.ms.phase == "insert":
            n[0] += 1
            r.core.insert_sight, r.core.insert_sight_n = (0.05, 0.0), min(n[0] // 5, came - 1)  # the first is number 0
            if back and n[0] > 5 * came:
                r.core.insert_sight = (0.0, 0.0)

    r.loop._deck_look_tick = seen  # noqa: SLF001
    r.tick(120)
    assert ended(r) is ends
    if not ends:
        to_lift(r)


@pytest.mark.parametrize("good, wrong, by_slam", [(0, 3, 0), (7, 4, 0), (0, 3, 2)])
def test_wrong_reads_in_a_row_stand_the_truck_and_do_not_end_the_insert(good, wrong, by_slam):
    """The middle of the last seven keeps wrong ones in it after they stopped: that is no answer more, and what the SLAM's
    answers had counted before the camera's came is none of the camera's (Codex)."""
    from forklift_core.survey.pallet_align import Sight

    r = rig()
    insert_begun(r)
    look, n, sight = r.loop._deck_look_tick, [0], Sight(r.core.geometry.axle_to_fork_tip_m)  # noqa: SLF001

    def seen(now_ns, rear):
        look(now_ns, rear)
        if r.core.ms.phase == "insert":
            n[0] += 1
            if n[0] % 5 == 0:
                sight.took((0.0, 0.10 if good < n[0] // 5 <= good + wrong else 0.0, 0.0))
            if sight.pose is not None:
                if by_slam and r.core.insert_sight_n == 0:
                    r.core._side_seen = (-1, by_slam)  # noqa: SLF001
                r.core.insert_sight, r.core.insert_sight_n = sight.pose[1:], n[0] // 5

    r.loop._deck_look_tick = seen  # noqa: SLF001
    to_lift(r)
    assert r.core.state["insert_side_max_m"] > 0.09


def test_with_d5_on_the_insert_ends_with_the_tips_in_the_middle_and_the_axle_beside():
    """The axle 15 mm beside the way as the tips stand in the middle: past the follower's 8 mm, and nothing left to drive."""
    r = rig(bypass=False)
    insert_begun(r)
    look = r.loop._deck_look_tick  # noqa: SLF001

    def seen(now_ns, rear):
        look(now_ns, rear)
        if r.core.ms.phase == "insert":
            r.core.insert_sight = (0.015, -0.015 / r.core.geometry.axle_to_fork_tip_m)

    r.loop._deck_look_tick = seen  # noqa: SLF001
    to_lift(r)


def _short_of_the_end(r, left_m):
    """The permission lets nothing move over the insert's last ``left_m``: what the slow program's stands and new ARMs came to."""
    permission = r.core.permission

    def short(*a, **k):
        out = permission(*a, **k)
        if r.core.ms.phase == "insert" and r.core.trackers["insert"].remaining_to_goal_m() < left_m:
            out.requested_speed, out.obstacle_hold = 0.0, True
        return out

    r.core.permission = short
    run_until(r, lambda rec: r.core.ms.phase == "insert" and r.core.trackers["insert"].remaining_to_goal_m() < left_m)
    r.tick(20)


@pytest.mark.parametrize("seen, waits_s", [(None, 10.0), (0.05, 10.0), (0.50, 0.0)])
def test_an_insert_that_comes_no_nearer_just_short_of_its_depth_is_in(seen, waits_s):
    """The truck, 2026-12-28 21:13: 11 mm short by the map (18.4 cm of 17.7 by the camera) for four minutes, then ended."""
    r = rig()
    _short_of_the_end(r, 0.015)
    r.core.insert_seen_depth_m, began = seen, r.now
    r.loop._deck_look_tick = lambda *a: None  # noqa: SLF001 -- the depth above is what the camera said
    to_lift(r)
    assert waits_s - 0.5 <= (r.now - began) / 1e9 < waits_s + 3.0
    (row,) = r.core.state["endpoint_off_tolerance"]
    assert row["phase"] == "insert" and 0.008 < row["way_left_m"] <= 0.015


def test_an_insert_stopped_well_short_of_its_depth_is_not_in():
    r = rig()
    _short_of_the_end(r, 0.06)
    r.core.insert_seen_depth_m = 0.50
    r.loop._deck_look_tick = lambda *a: None  # noqa: SLF001
    r.tick(750)
    assert r.core.ms.phase == "insert" and not r.core.state.get("endpoint_off_tolerance")


class GyroOfTruck:
    """200 Hz up to the rig's clock: the bias, the turn the wheels make by their steering, and ``rate`` more as they roll."""

    def __init__(self, r, bias=0.0025, rate=0.003):
        self.r, self.bias, self.rate, self.next, self.was, self.unseen = r, bias, rate, None, None, 0.0

    def keep_gyro(self, on):
        pass

    def drain_gyro(self):
        loop, now, out = self.r.loop, int(self.r.loop.clock()), []
        x, y, yaw = loop.odom_pose
        at = (now, (x, y), yaw - loop.held_heading._added)
        self.next, was, self.was = now if self.next is None else self.next, self.was or at, at
        if now == was[0]:
            self.was = was
            return []
        more = self.rate if at[1] != was[1] else 0.0
        self.unseen += more * (now - was[0]) / 1e9 if loop.held_heading.on else 0.0  # what the wheels do not tell, held
        w = self.bias + (at[2] - was[2]) * 1e9 / (now - was[0]) + more
        while self.next <= now:
            out.append((self.next, None, 0.0, 0.0, w + 0.001 * (-1) ** (self.next // 5_000_000)))
            loop.held_heading.push_accel(self.next, (0.0, 0.0, 9.81))
            self.next += 5_000_000
        return out


@pytest.mark.parametrize("off", [False, True])
def test_a_held_approach_turns_by_the_gyro_and_says_so_unless_the_file_is_there(off, tmp_path):
    from forklift_core.localization.held_heading import HeldHeading

    file_ = tmp_path / "wheels_heading"
    if off:
        file_.touch()

    def stand(r):
        r.loop.gyro_source = GyroOfTruck(r)
        r.loop.held_heading = HeldHeading(r.loop.odometry, sample_delay_s=0.0, off_file=file_)
        for _ in range(100):
            r.tick()

    r = rig(bypass=False, before=stand)
    rows = emitted(r)
    run_until(r, lambda rec: r.core.ms.phase == "insert" or ended(r))
    r.tick()
    got = [q for q in rows if q["t"] == "held_heading"]
    if off:
        assert got == [] and abs(r.loop.odom_pose[2]) < 1e-3
        return
    assert len(got) == 1 and got[0]["why"] is None, got
    unseen = math.degrees(r.loop.gyro_source.unseen)
    assert unseen > 1.5 and got[0]["turned_deg"] == pytest.approx(unseen, abs=0.15)
    assert abs(math.degrees(r.loop.odom_pose[2])) < 0.3  # and the truck was steered back by as much
    assert r.loop.odom_pose == tuple(r.loop.odometry.pose)
    assert [q for q in rows if q["t"] == "imu_gyro"]  # the record goes on


def test_what_the_truck_turns_beside_its_wheels_in_the_insert_is_seen_by_the_gyro_and_steered_back():
    """0.8 deg after the tips were in put a blade through a leg (mock, 2026-12-29): the wheels said nothing of it."""
    from forklift_core.localization.held_heading import HeldHeading

    def stand(r):
        r.loop.gyro_source = GyroOfTruck(r, rate=0.0)
        r.loop.held_heading = HeldHeading(r.loop.odometry, sample_delay_s=0.0)
        for _ in range(100):
            r.tick()

    r = rig(bypass=False, before=stand)
    rows, gyro = emitted(r), r.loop.gyro_source
    run_until(r, lambda rec: r.core.ms.phase == "insert" or ended(r))
    gyro.unseen, gyro.rate = 0.0, math.radians(0.15)
    to_lift(r)
    r.tick()
    got = [q for q in rows if q["t"] == "held_heading"]
    assert [q["phase"] for q in got] == ["approach", "insert"]
    unseen = math.degrees(gyro.unseen)
    assert unseen > 0.5 and got[1]["turned_deg"] == pytest.approx(unseen, abs=0.1) and got[1]["wheels_s"] == 0.0
    assert abs(math.degrees(r.loop.odom_pose[2])) < 0.3


@pytest.mark.parametrize("bad", ["drain", "sample", "off_file"])
def test_gyro_samples_that_cannot_be_had_leave_the_held_approach_to_the_wheels(bad, tmp_path):
    """They came out of the STATE's receipt and ended the mission."""
    from forklift_core.localization.held_heading import HeldHeading

    def stand(r):
        r.loop.gyro_source = GyroOfTruck(r)
        r.loop.held_heading = HeldHeading(r.loop.odometry, sample_delay_s=0.0, off_file=tmp_path / "wheels_heading")
        for _ in range(100):
            r.tick()

    r = rig(bypass=False, before=stand)
    rows, seen = emitted(r), []

    def fails(*a, **k):
        seen.append(1)
        if bad == "sample":
            return [(int(r.loop.clock()), None, "x")]
        raise RuntimeError(bad)

    setattr(*{"off_file": (r.loop.held_heading, "off")}.get(bad, (r.loop.gyro_source, "drain_gyro")), fails)
    run_until(r, lambda rec: r.core.ms.phase == "insert" or ended(r))
    assert seen and r.core.ms.phase == "insert" and not ended(r)
    assert all(q["turned_deg"] == 0.0 for q in rows if q["t"] == "held_heading")
    assert r.loop.held_heading.why.startswith("error:")
