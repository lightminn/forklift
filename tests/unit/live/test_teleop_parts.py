"""The teleop's per-wheel MT reading in a DEGRADE arming (docs/plans/2026-12-04-teleop-degraded-parts.md 2.2, 3.5):
missing (diagnosis bits, host polarity, not installed, off), moving-unconfirmed (a), (b), (c) and their release,
unobserved, and the rule that a speed is measured only when both MT readings are ok."""

import dataclasses

import pytest

from forklift_core.live.teleop_parts import MtTracker, PartsConfig
from forklift_core.mcu_link.messages import FaultFlag, McuState, Mode, RejectReason, StateFlag


def state(t_ms, cl, cr, dl=0, dr=0, *, boot=7, gen=1, faults=FaultFlag(0)):
    """A STATE at MCU time ``t_ms`` with the wheel counts and the raw L/R duty (x1e4, after duty_sign)."""
    return McuState(int(round(t_ms * 1000)), boot, gen, 0, Mode.ARMED, RejectReason.NONE, faults, cl, cr, 0.0, 0.0,
                    0.0, 0.0, (0,) * 4, (dl, dr, 0, 0), (0xC0,) * 4, 0, 0, StateFlag(0))


def drive(tr, t0_ms, t1_ms, step_l, step_r, dl, dr, c=(0, 0), **kw):
    """STATEs every 10 ms from t0 to t1 (inclusive) with counts advancing by step_l/step_r per STATE."""
    cl, cr = c
    t = t0_ms
    while t <= t1_ms + 1e-9:
        tr.on_state(state(t, cl, cr, dl, dr, **kw))
        cl += step_l
        cr += step_r
        t += 10
    return cl - step_l, cr - step_r


def observed(tr, t_ms=0):
    """Both wheels have produced counts once (out of unobserved), then stand still with zero duty."""
    tr.on_state(state(t_ms, 0, 0))
    tr.on_state(state(t_ms + 10, 1, -1))
    tr.on_state(state(t_ms + 20, 1, -1))
    return (1, -1)


def test_fresh_wheels_are_unobserved_and_the_speed_unmeasured():
    tr = MtTracker(PartsConfig())
    tr.on_state(state(0, 5, 5))
    tr.on_state(state(10, 5, 5))
    assert [tr.status(w).state for w in (0, 1)] == ["unobserved", "unobserved"]
    assert not tr.measured()


def test_both_ok_after_counts_moved_is_measured():
    tr = MtTracker(PartsConfig())
    observed(tr)
    assert [tr.status(w).state for w in (0, 1)] == ["ok", "ok"]
    assert tr.measured()


def test_one_unobserved_wheel_keeps_the_speed_unmeasured():
    tr = MtTracker(PartsConfig())
    tr.on_state(state(0, 0, 0))
    tr.on_state(state(10, 3, 0))
    assert tr.status(0).state == "ok" and tr.status(1).state == "unobserved"
    assert not tr.measured() and tr.single() == 0


@pytest.mark.parametrize("bits, missing", [
    (FaultFlag.ENCODER_GAP, (True, True)),
    (FaultFlag.ENCODER_JUMP_L, (True, False)),
    (FaultFlag.ENCODER_JUMP_R, (False, True)),
    (FaultFlag.ENCODER_STUCK_R, (False, True)),
    (FaultFlag.ENCODER_POLARITY_L, (True, False)),
])
def test_diagnosis_bits_make_the_wheel_missing_for_the_arming(bits, missing):
    tr = MtTracker(PartsConfig())
    c = observed(tr)
    tr.on_state(state(30, *c, faults=bits))
    assert tuple(tr.status(w).state == "missing" for w in (0, 1)) == missing
    assert not tr.measured()  # the STATE that carried the anomaly is not judged either
    tr.on_state(state(40, c[0] + 5, c[1] + 5))  # the bit gone, the counts moving: still missing this arming
    assert tuple(tr.status(w).state == "missing" for w in (0, 1)) == missing
    tr.on_state(state(50, c[0] + 9, c[1] + 9, gen=2))  # the next arming starts afresh
    assert tr.measured()


@pytest.mark.parametrize("states", [1, 50, 500])  # a STATE's worth to 5 s of the board's report
def test_a_gap_while_disarmed_is_over_when_the_board_says_so(states):
    """A client that wants its wheels readable before it arms never armed again after one gap between two stages."""
    def at(k, faults=FaultFlag(0)):
        return dataclasses.replace(state(30 + 10 * k, 1, -1, faults=faults), mode=Mode.DISARMED)

    tr = MtTracker(PartsConfig())
    observed(tr)
    for k in range(states):
        tr.on_state(at(k, FaultFlag.ENCODER_GAP))
        assert [tr.status(w).state for w in (0, 1)] == ["missing", "missing"] and not tr.measured()
    tr.on_state(at(states))
    assert tr.measured()


def test_not_installed_and_off_wheels_are_missing_even_when_counts_wobble():
    tr = MtTracker(PartsConfig(mt_installed=(True, False)))
    observed(tr)
    assert tr.status(1).state == "missing" and tr.status(1).reason == "not_installed"
    assert not tr.measured() and tr.single() == 0
    tr2 = MtTracker(PartsConfig())
    tr2.set_off((True, False))
    observed(tr2)
    assert tr2.status(0).reason == "off" and not tr2.measured()


def test_a_still_wheel_under_duty_is_unconfirmed_after_half_a_second():
    """(a): |duty| >= 0.05 with the counts unchanged for 0.5 s; not before."""
    tr = MtTracker(PartsConfig())
    c = observed(tr)
    cl, cr = drive(tr, 30, 520, 0, 0, 600, 0, c=c)  # only L driven; duty since 30 ms, 0.49 s
    assert tr.status(0).state == "ok"
    tr.on_state(state(540, cl, cr, 600, 0))
    assert tr.status(0).state == "unconfirmed" and tr.status(0).reason == "still_under_duty"
    assert tr.status(1).state == "ok" and not tr.measured()


def test_a_small_duty_alone_does_not_unconfirm_one_wheel():
    """Below 0.05 the wheel may be standing in stiction (0.039-0.045): (a) does not apply."""
    tr = MtTracker(PartsConfig())
    c = observed(tr)
    drive(tr, 30, 1030, 0, 0, 400, 0, c=c)
    assert tr.status(0).state == "ok"


def test_the_other_wheel_moving_unconfirms_the_still_one():
    """(b): the other wheel rolls 15000 counts (29 mm) under same-sign duty while this one counts nothing."""
    tr = MtTracker(PartsConfig())
    c = observed(tr)
    c = drive(tr, 30, 340, 0, 400, 420, 420, c=c)  # R: 400 counts / 10 ms; L under 0.05, so (a) does not apply
    assert tr.status(0).state == "ok"  # 12400 counts
    drive(tr, 350, 420, 0, 400, 420, 420, c=c)
    assert tr.status(0).state == "unconfirmed" and tr.status(0).reason == "other_moved"
    assert tr.status(1).state == "ok"


def test_a_slow_roll_of_the_other_wheel_adds_up():
    tr = MtTracker(PartsConfig())
    c = observed(tr)
    c = drive(tr, 30, 1450, 0, 100, 420, 420, c=c)
    assert tr.status(0).state == "ok"
    drive(tr, 1460, 1600, 0, 100, 420, 420, c=c)
    assert tr.status(0).reason == "other_moved"


def test_backlash_on_one_side_is_no_fault():
    """goto_run3, 2026-12-22 (3671.158 s): the left count stood for 0.3 s while the right rolled 1.7 mm (860 counts) at
    a duty of 0.037, short of a gear change; the former 200 counts stopped the drive."""
    tr = MtTracker(PartsConfig())
    c = observed(tr)
    drive(tr, 30, 340, 0, 28, 308, 365, c=c)
    assert tr.status(0).state == "ok" and tr.measured()


def test_the_other_wheel_moving_under_opposite_duty_is_not_b():
    tr = MtTracker(PartsConfig())
    c = observed(tr)
    drive(tr, 30, 440, 0, 400, -420, 420, c=c)
    assert tr.status(0).state == "ok"


def test_both_still_under_duty_is_c():
    """(c): both duties nonzero, both counts unchanged for 0.5 s (small duty: (a) does not apply)."""
    tr = MtTracker(PartsConfig())
    c = observed(tr)
    drive(tr, 30, 540, 0, 0, 400, 400, c=c)
    assert [tr.status(w).reason for w in (0, 1)] == ["both_still", "both_still"]
    assert not tr.measured()


def test_unconfirmed_is_released_when_the_count_moves_again():
    """A slow turn's inner wheel stood, then turns again: unconfirmed, then ok (never missing)."""
    tr = MtTracker(PartsConfig())
    c = observed(tr)
    cl, cr = drive(tr, 30, 430, 0, 400, 420, 420, c=c)
    assert tr.status(0).state == "unconfirmed"
    tr.on_state(state(440, cl + 3, cr + 7, 420, 420))
    assert tr.status(0).state == "ok" and tr.measured()


def test_unconfirmed_is_released_after_t_coast_of_zero_duty_not_at_once():
    tr = MtTracker(PartsConfig())
    c = observed(tr)
    cl, cr = drive(tr, 30, 540, 0, 0, 400, 400, c=c)
    assert tr.status(0).state == "unconfirmed"
    drive(tr, 550, 1540, 0, 0, 0, 0, c=(cl, cr))  # 0.99 s of zero duty
    assert tr.status(0).state == "unconfirmed"
    tr.on_state(state(1560, cl, cr))  # 1.01 s
    assert [tr.status(w).state for w in (0, 1)] == ["ok", "ok"]


def test_polarity_is_judged_in_vehicle_forward_terms_with_duty_sign():
    """duty_sign -1 on R: a raw negative duty is the vehicle's forward; R counting forward is no polarity fault."""
    tr = MtTracker(PartsConfig(duty_sign=(1, -1)))
    c = observed(tr)
    drive(tr, 30, 1530, 30, 30, 800, -800, c=c)
    assert [tr.status(w).state for w in (0, 1)] == ["ok", "ok"]
    assert tr.view()["duty_sign"] == [1, -1]


def test_a_reversed_wheel_is_missing_after_k_pol_counts_past_the_settle_time():
    tr = MtTracker(PartsConfig(k_pol=90))
    c = observed(tr)
    # R counts backwards under a forward duty; within the 0.5 s settle nothing is judged
    cl, cr = drive(tr, 30, 530, 30, -30, 800, 800, c=c)
    assert tr.status(1).state == "ok"
    cl, cr = drive(tr, 540, 550, 30, -30, 800, 800, c=(cl + 30, cr - 30))  # the first pairs after it: 60 counts
    assert tr.status(1).state == "ok"
    tr.on_state(state(560, cl + 30, cr - 30, 800, 800))
    assert tr.status(1).state == "missing" and tr.status(1).reason == "polarity"
    assert tr.status(0).state == "ok"
    assert tr.view()["wheels"][1]["opposite_counts"] >= 90


@pytest.mark.parametrize("step", [84, 167, 626])  # 0.02, 0.04, 0.15 m/s at 327680 counts a turn, a 0.125 m wheel
def test_a_reversed_wheel_is_found_by_the_first_state_past_the_threshold(step):
    tr = MtTracker(PartsConfig())
    c = observed(tr)
    cl, cr = drive(tr, 30, 530, step, -step, 800, 800, c=c)
    n = -(-PartsConfig().k_pol // step)  # judged increments to reach it
    cl, cr = drive(tr, 540, 530 + 10 * (n - 1), step, -step, 800, 800, c=(cl + step, cr - step))
    assert tr.status(1).state == "ok"
    tr.on_state(state(530 + 10 * n, cl + step, cr - step, 800, 800))
    assert tr.status(1).reason == "polarity" and tr.status(0).state == "ok"


def test_a_wheel_that_sticks_and_rocks_back_on_its_way_forward_keeps_its_polarity():
    """The truck at 0.04 m/s (2026-12-21): slips forward, sticks, rocks back some tens of counts, again and again."""
    tr = MtTracker(PartsConfig())
    cl, cr = observed(tr)
    t = 30
    for _ in range(200):  # 200 x 60 counts back: far over ``k_pol`` altogether, each far below it
        for step in (150, 150, 0, -40, -20, 0):
            cl, cr = cl + step, cr + step
            tr.on_state(state(t, cl, cr, 600, 600))
            t += 10
    assert [tr.status(w).state for w in (0, 1)] == ["ok", "ok"]
    assert tr.view()["wheels"][1]["opposite_total"] >= 10000


# The truck coming to a stop (2026-12-21, the bridge's record of 17:09, 865 s in): counts a 10 ms STATE while the forward
# duty still ramped down from 0.045, and the wheels, stopped, rocked back.
STOP_L = (146, 67, 6, -1, 0, 0, 0, 0, 0, 0, -3, 0, 0, 0, 0, -1, -11, -16, -11, -5, -3, -5, -9, -15, -11, -4, -1, -2,
          0, 0, 0, 0, 0, 0, 0, 0, 0, -1, -1, -2, -2, -2, -9, -12, -9, -5, -5, -5, -5, -1, -1, 0, -3, -6, -6, -5, -5,
          -7, -6, -4, -2, -1, -1, 0, -1, 0, -1, 0, 0, 0, 0, 0, -1)
STOP_R = (0, 0, 0, 0, 0, 0, 0, 0, 0, 0, -2, 0, 0, 0, 0, 0, -4, -1, 0, 0, -1, -3, -15, -24, -16, -1, 0, 0, 0, 0, 0, 0,
          0, 0, 0, 0, -4, -5, -4, -1, -1, 0, -7, -10, -6, -1, -3, -5, -3, -1, 0, 0, -4, -6, -5, -2, -2, -5, -4, -2, 0,
          0, -1, 0, 0, -1, 0, 0, 0, 0, 0, 0, 0)


def test_the_trucks_own_stop_keeps_both_wheels():
    tr = MtTracker(PartsConfig(duty_sign=(1, -1)))
    cl, cr = drive(tr, 30, 1030, 150, 150, 448, -509, c=observed(tr))
    for i, (left, right) in enumerate(zip(STOP_L, STOP_R, strict=True)):
        cl, cr = cl + left, cr + right
        tr.on_state(state(1040 + 10 * i, cl, cr, 263, -299))
    assert [tr.status(w).state for w in (0, 1)] == ["ok", "ok"]
    assert min(w["opposite_total"] for w in tr.view()["wheels"]) > 100  # the old limit was 20


def test_rolling_back_farther_than_it_went_forward_is_a_reversed_wheel():
    """Forward counts taken off never go below zero: a long way forward does not buy a long way back."""
    tr = MtTracker(PartsConfig())
    c = observed(tr)
    cl, cr = drive(tr, 30, 2030, 260, 260, 800, 800, c=c)
    drive(tr, 2040, 2150, 0, -200, 800, 800, c=(cl, cr))
    assert tr.status(1).reason == "polarity"


def test_coasting_after_a_reversal_is_not_a_polarity_fault():
    """Forward 0.10 m/s, then a reverse duty: the wheel rolls on forward (about 89 counts in the second 10 ms in the
    model) and turns over well inside 0.5 s."""
    tr = MtTracker(PartsConfig())
    c = observed(tr)
    cl, cr = drive(tr, 30, 1030, 260, 260, 800, 800, c=c)
    steps = [200, 89, 40, 10, 0, -20, -60, -120, -200, -250] + [-260] * 60
    t = 1040
    for s in steps:
        cl += s
        cr += s
        tr.on_state(state(t, cl, cr, -800, -800))
        t += 10
    assert [tr.status(w).state for w in (0, 1)] == ["ok", "ok"]


def test_a_continuity_break_restarts_the_settle_time():
    tr = MtTracker(PartsConfig())
    c = observed(tr)
    cl, cr = drive(tr, 30, 600, 0, 0, 800, 800, c=c)  # the duty settled (0.57 s)
    # 300 ms without a STATE: the duty's history restarts; one backwards step right after is not judged
    tr.on_state(state(900, cl, cr - 30, 800, 800))
    assert tr.status(1).state != "missing"


def test_a_new_boot_starts_unobserved():
    tr = MtTracker(PartsConfig())
    observed(tr)
    tr.on_state(state(5, 0, 0, boot=8))
    assert [tr.status(w).state for w in (0, 1)] == ["unobserved", "unobserved"]


def test_the_view_names_the_raw_counts_and_states():
    tr = MtTracker(PartsConfig())
    observed(tr)
    v = tr.view()
    assert v["measured"] is True
    assert [w["state"] for w in v["wheels"]] == ["ok", "ok"]
    assert [w["count"] for w in v["wheels"]] == [1, -1]


# ------------------------------------------------------------------ the parts file (plan 2.8)
from pathlib import Path  # noqa: E402

from forklift_core.live.teleop_parts import load_parts  # noqa: E402

REPO = Path(__file__).resolve().parents[3]


def write(tmp_path, body):
    p = tmp_path / "teleop_parts.yaml"
    p.write_text(body)
    return p


GOOD = """schema: teleop_parts/1
mt_installed: {left: true, right: false}
wheel_direction_evidence:
  left: {record: docs/x.md, date: 2026-11-26, duty_sign: 1}
  right: null
"""


def test_the_parts_file_gives_mt_installed_evidence_and_its_hash(tmp_path):
    parts = load_parts(write(tmp_path, GOOD), duty_sign=(1, -1))
    assert parts.config.mt_installed == (True, False) and parts.config.duty_sign == (1, -1)
    assert parts.direction_evidence == ({"record": "docs/x.md", "date": "2026-11-26", "observed": "same",
                                         "duty_sign": 1}, None)
    assert len(parts.sha256) == 64


@pytest.mark.parametrize("body", [
    GOOD.replace("teleop_parts/1", "teleop_parts/2"),
    GOOD.replace("right: false", "right: 0"),
    GOOD.replace("mt_installed: {left: true, right: false}", "mt_installed: {left: true}"),
    GOOD + "extra: 1\n",
    GOOD.replace("{record: docs/x.md, date: 2026-11-26, duty_sign: 1}", "{record: docs/x.md, duty_sign: 1}"),
    # Codex impl review round 26 P2-3: every record names the sign it was seen under
    GOOD.replace("{record: docs/x.md, date: 2026-11-26, duty_sign: 1}", "{record: docs/x.md, date: 2026-11-26}"),
    GOOD.replace("duty_sign: 1}", "duty_sign: true}"),
])
def test_a_malformed_parts_file_is_refused(tmp_path, body):
    with pytest.raises(ValueError):
        load_parts(write(tmp_path, body), duty_sign=(1, 1))


def test_a_wheel_seen_turning_the_other_way_is_recorded_as_reversed(tmp_path):
    """Codex impl review round 24 P2-2 (plan 2.8): the first forward/back record may show a wheel turning the other
    way -- until the user decides the sign, its evidence says so (observed: reversed); the same way is the default."""
    body = GOOD.replace("right: null",
                        "right: {record: docs/y.md, date: 2026-12-05, observed: reversed, duty_sign: 1}")
    parts = load_parts(write(tmp_path, body), duty_sign=(1, 1))
    assert parts.direction_evidence[1] == {"record": "docs/y.md", "date": "2026-12-05", "observed": "reversed",
                                           "duty_sign": 1}
    assert parts.direction_evidence[0] == {"record": "docs/x.md", "date": "2026-11-26", "observed": "same",
                                           "duty_sign": 1}
    with pytest.raises(ValueError):
        load_parts(write(tmp_path, body.replace("observed: reversed", "observed: backwards")), duty_sign=(1, 1))


@pytest.mark.parametrize("right", [
    "{record: docs/y.md, date: 2026-12-05, observed: reversed}",  # reversed without the sign it was seen under
    "{record: docs/y.md, date: 2026-12-05, observed: reversed, duty_sign: 2}",
    "{record: docs/y.md, date: 2026-12-05, duty_sign: 0}",
    "{record: docs/y.md, date: 2026-12-05}",
])
def test_a_reversed_wheel_names_the_sign_it_was_seen_under(tmp_path, right):
    """Codex impl review round 25 P2-2: the console tells 'not applied' from 'applied' by the duty_sign the wheel was
    seen under against the one in force -- a reversed record without it (or with no +1/-1) is refused."""
    with pytest.raises(ValueError):
        load_parts(write(tmp_path, GOOD.replace("right: null", f"right: {right}")), duty_sign=(1, 1))


def test_the_committed_parts_file_loads_and_records_only_l_direction():
    parts = load_parts(REPO / "config" / "real" / "teleop_parts.yaml", duty_sign=(1, 1))
    assert parts.config.mt_installed == (True, True)
    assert parts.direction_evidence[0] is not None and parts.direction_evidence[1] is None
    assert (REPO / parts.direction_evidence[0]["record"]).is_file()
    assert parts.direction_evidence[0]["duty_sign"] == 1  # the board's +1 on 2026-11-26 (plan 2.8)


def test_a_repeated_or_older_state_is_ignored():
    """The CLI feeds a STATE before the scan permit and again through add_sample: the second time changes nothing."""
    tr = MtTracker(PartsConfig())
    c = observed(tr)
    cl, cr = drive(tr, 30, 530, 30, -30, 800, 800, c=c)
    before = tr.view()
    tr.on_state(state(530, cl, cr, 800, 800))  # the same STATE again
    tr.on_state(state(520, cl - 30, cr + 30, 800, 800))  # an older one
    assert tr.view() == before


def test_a_goto_waits_longer_on_friction_than_a_person():
    """goto_run5, 2026-12-22: both wheels stood 0.5 s at a small duty 0.6 m short of the goal and ended the drive."""
    tr = MtTracker(PartsConfig())
    tr.goto = True
    c = drive(tr, 30, 1520, 0, 0, 400, 400, c=observed(tr))
    assert tr.measured()
    drive(tr, 1530, 1560, 0, 0, 400, 400, c=c)
    assert [tr.status(w).reason for w in (0, 1)] == ["both_still", "both_still"]


def _goto_tracker():
    tr = MtTracker(PartsConfig())
    tr.goto = True
    return tr, observed(tr)


@pytest.mark.parametrize("for_ms", [500, 1490, 1510, 5000, 60_000])
def test_wheels_the_permit_leaves_too_little_to_turn_are_no_dead_encoders(for_ms):
    """Beside something in the way: 1.9 cm/s, duties of 0.013 and 0.018 (2026-12-25, mock). The truck waits there or its leg
    ends; the time a wheel may stand counts from when it is driven again."""
    tr, c = _goto_tracker()
    tr.eased = True
    c = drive(tr, 30, 30 + for_ms, 0, 0, 130, 180, c=c)
    assert tr.measured()
    tr.eased = False  # the way is open: the same time as ever from here
    c = drive(tr, 40 + for_ms, 1500 + for_ms, 0, 0, 900, 900, c=c)
    assert tr.measured()
    drive(tr, 1510 + for_ms, 1600 + for_ms, 0, 0, 900, 900, c=c)
    assert not tr.measured()


@pytest.mark.parametrize("eased, duty, moves, why", [
    (False, (130, 180), (0, 0), "both_still"),  # nothing but its own command made it so small
    (True, (130, 520), (0, 0), "both_still"),  # a duty that turns a free wheel
    (True, (600, 600), (0, 0), "still_under_duty"),
    (True, (420, 420), (0, 400), "other_moved"),
])
def test_what_else_says_a_wheel_does_not_read_says_so_as_before(eased, duty, moves, why):
    tr, c = _goto_tracker()
    tr.eased = eased
    drive(tr, 30, 1700, *moves, *duty, c=c)
    assert not tr.measured() and why in [tr.status(w).reason for w in (0, 1)]


@pytest.mark.parametrize("low_ms", [100, 1000])
def test_a_permit_that_comes_and_goes_hides_no_pair_of_dead_encoders(low_ms):
    """Codex: driven at 0.09 for 1 s and eased for a moment, over and over: the driven times are one."""
    tr, c = _goto_tracker()
    t = 30
    for k in range(2):
        assert tr.measured()
        tr.eased = False
        c = drive(tr, t, t + 1000, 0, 0, 900, 900, c=c)
        t, tr.eased = t + 1010, True
        if k == 0:
            c = drive(tr, t, t + low_ms, 0, 0, 130, 180, c=c)
            t += low_ms + 10
    assert not tr.measured()
