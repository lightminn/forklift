"""The lift homing's host loop (src/forklift_core/plant/bench_home.py) on a model lift: a motor with a floor."""

import math

import pytest

from forklift_core.plant import bench_home as bh
from forklift_core.plant import bench_speed as bsp

WIRE: list = []  # the last run's wire commands (e4)


def run(start=20_000, floor=0, seconds=10.0, k=100.0, stall_a_per_duty=40.0, run_a_per_duty=3.0, down_sign=-1,
        count_sign=1, invalid=None, creep_rps=0.0, base=0, flip=False, zero=None, board_lag=0, soft=None,
        hand=None, board_ilim=False, info=None, **kw):
    """Motor shaft rev/s = k x duty (time constant 0.05 s), the count = count_sign x the shaft; down is ``down_sign``.
    The lift's travel (in count units on the down side) ends at ``floor``: there it stands (or creeps on at
    ``creep_rps``) and the current is stall_a_per_duty x |duty|. ``invalid``: (from_s, to_s) of samples without a
    valid count. ``base`` is added to every count (a wrap test). STATEs and steps every 10 ms.

    ``soft``: the plastic bottom (user 2026-12-03) -- from ``floor`` on the lift meets a resistance growing with the
    press x (counts past the floor): the shaft reaches only exp(-x / soft) of its free speed and the current rises
    toward the stall's as 1 - exp(-x / soft); it slows toward 0, never to 0. ``hand``: (from_s, share) -- from
    from_s a hand holds the lift to ``share`` of the asked speed, the current as at the floor (stall). ``board_ilim``:
    the board's current limit -- an output whose current would pass ilim is cut to it and the pair flagged.
    ``info`` gets the contact point and the deepest press."""
    s = bh.HomeSettings(down_sign=down_sign, count_sign=count_sign, **kw)
    frozen = {}
    WIRE.clear()
    h = bh.HomeController(s)
    down = down_sign * count_sign  # the count's sign going down
    pos, rps, duty, t = float(start), 0.0, 0.0, 0.0
    dt = 0.001
    duties = []
    limited, press_max = False, 0.0
    while t < seconds and not h.finished and h.fault is None:
        out = duty
        if board_ilim and soft is not None:
            x = max(0.0, down * (pos - floor))
            per = run_a_per_duty + (stall_a_per_duty - run_a_per_duty) * (1 - math.exp(-x / soft))
            limited = abs(out) * per > s.ilim_a
            if limited:
                out = math.copysign(s.ilim_a / per, out)  # the board's limit: the output it lets through
        if soft is not None:
            x = max(0.0, down * (pos - floor))
            # going down into the plastic: only exp(-x/soft) of the free speed; going up: free
            g = math.exp(-x / soft) if out * down_sign > 0 else 1.0
            rps += (k * out * g - rps) * dt / 0.05
            pos += rps * dt * bh.CPR * count_sign
            x = max(0.0, down * (pos - floor))
            press_max = max(press_max, x)
            pushing = x > 0 and out * down_sign > 0
            i_a = abs(out) * (run_a_per_duty + (stall_a_per_duty - run_a_per_duty) * (1 - math.exp(-x / soft))
                              if pushing else run_a_per_duty)
        elif hand is not None and t >= hand[0]:
            rps += (k * out - rps) * dt / 0.05
            cap_rps = hand[1] * s.rps
            if out * down_sign > 0 and abs(rps) > cap_rps:
                rps = math.copysign(cap_rps, rps)  # the hand lets it go no faster
            pos += rps * dt * bh.CPR * count_sign
            i_a = abs(out) * stall_a_per_duty
        else:
            rps += (k * out - rps) * dt / 0.05
            pos += rps * dt * bh.CPR * count_sign
            at_floor = down * (pos - floor) >= 0
            pushing = at_floor and duty * down_sign > 0
            if pushing:
                floor += down * creep_rps * dt * bh.CPR  # a creep moves the floor on with it
            if at_floor:
                pos = float(floor)
                rps = 0.0 if pushing else rps
            i_a = abs(duty) * (stall_a_per_duty if pushing else run_a_per_duty)
        t += dt
        if round(t * 1000) % 10 == 0:
            ok = invalid is None or not (invalid[0] <= t < invalid[1])
            seen = -pos if flip else pos  # flip: the count answers the duty the other way round
            count = (int(round(seen)) + base) & 0xFFFFFFFF if ok else None
            raw_zero = zero is not None and zero[0] <= t < zero[1]
            if raw_zero and count is not None:
                count = frozen.setdefault("c", count)  # a MISO stuck low: the board's count stands still
            h.sample(int(round(t * 1e6)), count, i_a, rx_s=t, raw_zero=raw_zero, limited=limited)
            if board_ilim:
                h.limited, h.limit = limited, abs(out) if limited else None
                if limited:
                    h.board_duty_e4 = None  # the console: no turn-round evidence while the limit holds
            duty = h.step(t, seconds - t, feedback_ok=not h.stale(t))
            duties.append((t, duty))
            e4 = int(round(duty * 10000))
            WIRE.append(e4 if e4 != 0 else h.dir)  # the console's never-0 command
            # the board shows each command in its next STATE (``board_lag`` STATEs later)
            if not (board_ilim and limited):
                h.board_duty_e4 = WIRE[-1 - board_lag] if len(WIRE) > board_lag else None
    if info is not None:
        info.update(contact=floor, press_max=press_max)
    return h, duties, pos



def sg(c):
    """A wire count (32-bit) as a signed number about 0."""
    return bsp.counts_diff(c, 0)


def check_shape(duties, cap=bh.CAP_DEFAULT):
    for (t0, a), (t1, b) in zip(duties, duties[1:]):
        assert abs(b - a) <= bsp.SLEW * (t1 - t0) + 1e-9  # never a step, also across the turn-round
        if a * b < 0:
            pytest.fail("the duty jumped across 0 without reaching it")
    assert all(abs(d) <= cap + 1e-12 for _, d in duties)


def test_it_finds_the_floor_backs_off_and_ends_at_0():
    h, duties, pos = run()
    s = h.summary(rest_count=int(round(pos)))
    assert s["bottom_found"] and abs(s["bottom_count"]) <= 8, s
    assert 1.8 <= s["free_rps"] <= 2.2 and s["bottom_rule"] == "slowed" and s["bottom_speed_ratio"] <= 0.2, s
    assert h.finished and s["outcome"] == "homed", s
    assert s["backoff_end_count"] >= bh.CPR // 2 and s["origin_count"] == int(round(pos)), s
    assert s["backoff_counts"] >= bh.CPR // 2 and s["travel_counts"] >= 19_990, s
    assert s["bottom_window_a"] >= bh.BOTTOM_A_DEFAULT and s["peak_current_a"] >= s["bottom_window_a"], s
    assert 0 < s["bottom_s"] < 10.0
    check_shape(duties)
    assert duties[-1][1] == 0.0
    # down first, then up: the signs of the duties in order are -, then + (zeros between)
    signs = [d > 0 for _, d in duties if d != 0]
    assert signs[0] is False and signs[-1] is True and signs == sorted(signs)

def test_the_wire_crosses_0_only_through_the_smallest_steps():
    run(start=3000)
    crossings = [(a, b) for a, b in zip(WIRE, WIRE[1:]) if a * b < 0]
    assert crossings == [(-1, 1)], crossings  # the old side's -1 on the step the output reached 0, then +1


@pytest.mark.parametrize("down_sign, count_sign, start", [(1, 1, -20_000), (-1, -1, -20_000), (1, -1, 20_000)])
def test_the_other_signs_mirror_it(down_sign, count_sign, start):
    h, duties, pos = run(start=start, down_sign=down_sign, count_sign=count_sign)
    s = h.summary(rest_count=int(round(pos)))
    assert s["outcome"] == "homed" and s["backoff_counts"] >= bh.CPR // 2, s
    assert s["travel_counts"] >= 19_990
    check_shape(duties)
    assert ([d > 0 for _, d in duties if d != 0][0] is True) == (down_sign > 0)


def test_already_at_the_floor_reads_no_travel():
    h, duties, pos = run(start=0)
    s = h.summary(rest_count=int(round(pos)))
    assert s["outcome"] == "homed" and s["travel_counts"] <= 8, s
    # no free descent to measure: the standing rule, after the start's 2 x still_s
    assert s["bottom_rule"] == "standing" and s["bottom_speed_ratio"] is None and s["bottom_s"] >= 0.6, s


def test_the_32_bit_count_wraps():
    h, duties, pos = run(start=3000, base=(1 << 32) - 1000)
    s = h.summary()
    assert s["bottom_found"] and s["backoff_end_count"] is not None, s
    assert bsp.counts_diff(s["backoff_end_count"], s["bottom_count"]) >= bh.CPR // 2


def test_a_creep_under_the_ratio_is_a_bottom_one_over_it_is_not():
    # the floor gives way at 0.3 rev/s (15 % of the 2 rev/s free descent), the current at the stall's: a bottom
    h, duties, pos = run(start=12_000, creep_rps=0.3, seconds=8.0)
    s = h.summary(rest_count=int(round(pos)))
    assert s["outcome"] == "homed" and 0.1 <= s["bottom_speed_ratio"] <= 0.2, s
    # at 0.6 rev/s (30 %) it is still going down: no bottom, the run ramps down at its end
    h, duties, _ = run(start=2000, creep_rps=0.6, seconds=6.0)
    s = h.summary()
    assert not s["bottom_found"] and s["outcome"] == "bottom_not_found" and s["origin_count"] is None, s
    check_shape(duties)
    assert duties[-1][1] == 0.0  # ramped down by the run's end


@pytest.mark.parametrize("soft", [50.0, 200.0, 800.0])
def test_a_plastic_bottom_that_slows_it_without_stopping_is_found(soft):
    # user 2026-12-03: the plastic bottom does not stop the lift dead; the resistance grows and the count goes on
    # moving a little. The speed falls under 20 % of the free descent with the current up: homed.
    info = {}
    h, duties, pos = run(start=12_000, soft=soft, info=info)
    s = h.summary(rest_count=int(round(pos)))
    assert s["outcome"] == "homed", s
    assert 1.8 <= s["free_rps"] <= 2.2 and s["bottom_speed_ratio"] <= 0.2, s
    press = -sg(s["bottom_count"])  # the floor at 0, down is negative: how far into the plastic at the judgement
    # judged a short way into the plastic: the speed under 0.4 rev/s takes a few softness lengths, and the window's
    # 0.3 s presses on (model: about 450, 710, 2,060 counts at softness 50, 200, 800; under a turn)
    assert 0 < press <= max(10 * soft, 500) and press < bh.CPR, (press, s)
    # the origin is the rest after the back-off counted from the judged count, not from the deepest press
    assert sg(s["origin_count"]) == int(round(pos)) and s["backoff_counts"] >= bh.CPR // 2, s
    assert -info["press_max"] < sg(s["bottom_count"]) + bh.CPR // 2 <= sg(s["origin_count"]), (info, s)
    check_shape(duties)


def test_the_origin_moves_with_the_press_at_the_judgement_only():
    # the same plastic run twice gives the same origin; a softer plastic judged deeper moves it by that press only
    o = {}
    for soft in (100.0, 100.0, 400.0):
        h, _, pos = run(start=12_000, soft=soft)
        s = h.summary(rest_count=int(round(pos)))
        assert s["outcome"] == "homed", s
        o.setdefault(soft, []).append((sg(s["origin_count"]), sg(s["bottom_count"])))
    (a, ab), (b, bb) = o[100.0]
    assert a == b and ab == bb
    (c, cb), = o[400.0]
    # origin - judged count is the back-off (plus what the turn-round pressed on and the ramp overshot), the same
    # for both plastics within the turn-round's few counts; the origins differ by the judged counts' difference
    assert abs((c - cb) - (a - ab)) <= 64, (a, ab, c, cb)


def test_the_board_current_limit_stands_for_the_current():
    # the board's limit on (a low 0.5 A) with the bottom current set above it: the limit flag carries the judgement
    h, _, pos = run(start=12_000, soft=200.0, board_ilim=True, ilim_a=0.5, bottom_a=0.5, cap=0.1)
    s = h.summary(rest_count=int(round(pos)))
    assert s["bottom_found"] and s["bottom_speed_ratio"] <= 0.2, s


@pytest.mark.parametrize("share, judged", [(0.5, False), (0.3, False), (0.15, True), (0.05, True)])
def test_a_hand_slowing_the_lift_reads_as_a_bottom_only_under_the_ratio(share, judged):
    # a hand on the lift from 3 s, holding it to ``share`` of the 2 rev/s with the current up: the rule cannot tell
    # a hand from the plastic -- under 20 % it is judged a bottom (a false one), at 30 % and 50 % it is not, also
    # through the run's end ramp (the slowing there is the ramp's)
    h, _, _ = run(start=10_000_000, hand=(3.0, share), seconds=6.0)
    s = h.summary()
    assert s["bottom_found"] is judged, s
    if judged:
        assert s["bottom_speed_ratio"] <= 0.2 and 1.8 <= s["free_rps"] <= 2.2, s


def test_a_stand_without_current_is_no_bottom():
    h, _, _ = run(start=2000, stall_a_per_duty=1.0, seconds=6.0)  # at most 0.06 A at the cap
    assert h.summary()["outcome"] == "bottom_not_found"
    h, _, _ = run(start=2000, stall_a_per_duty=1.0, seconds=6.0, bottom_a=0.05)  # the field lowered: found
    assert h.summary()["bottom_found"]


def test_no_floor_in_time_reports_no_bottom_and_ramps_down():
    h, duties, _ = run(start=10_000_000, seconds=3.0)
    s = h.summary(rest_count=123)
    assert s["outcome"] == "bottom_not_found" and s["origin_count"] is None and s["phase"] == "down", s
    assert duties[-1][1] == 0.0


def test_too_little_time_left_to_back_off():
    # the floor judged (about 1.06 s) before the end ramp but with under END_MARGIN + 0.5 s left after the turn's
    # ramp: no turn-round, the run ramps down at the floor
    h, duties, pos = run(start=3000, seconds=1.5)
    s = h.summary(rest_count=int(round(pos)))
    assert s["bottom_found"] and s["outcome"] == "backoff_incomplete" and s["origin_count"] is None, s
    assert all(d <= 0 for _, d in duties)


def test_a_floor_met_in_the_end_ramp_is_not_judged():
    # the run's end ramp slows the lift on its own: no judgement there (a hand or the ramp would read as a bottom)
    h, _, _ = run(start=3000, seconds=1.1)
    s = h.summary()
    assert s["outcome"] == "bottom_not_found" and h.ctl.ramp_from_s is not None, s


def test_a_lost_count_after_the_bottom_gives_no_origin():
    # the floor judged at about 1.06 s, the back-off from about 1.2 s; the count invalid from 1.3 to 1.36 s
    h, duties, pos = run(start=3000, invalid=(1.3, 1.36))
    s = h.summary(rest_count=int(round(pos)))
    assert s["bottom_found"] and s["continuity_lost"], s
    assert s["peak_current_a"] is not None
    assert s["origin_count"] is None and s["outcome"] in ("count_lost", "backoff_incomplete"), s
    check_shape(duties)


def test_a_lost_count_before_the_bottom_only_restarts_the_window():
    h, duties, pos = run(start=3000, invalid=(0.5, 0.6))
    s = h.summary(rest_count=int(round(pos)))
    assert s["outcome"] == "homed" and not s["continuity_lost"], s


def test_origin_unconfirmed_without_a_settled_rest():
    h, _, _ = run()
    assert h.summary(rest_count=None)["outcome"] == "origin_unconfirmed"


def test_the_board_limit_caps_the_output():
    s = bh.HomeSettings()
    h = bh.HomeController(s)
    h.limited, h.limit = True, 0.02
    t = 0.0
    for i in range(100):
        t = i * 0.01
        h.sample(int(t * 1e6), 5000, 0.5, rx_s=t)
        d = h.step(t, 10.0 - t)
        assert abs(d) <= 0.02 + 1e-12


@pytest.mark.parametrize("kw", [{"down_sign": 0}, {"count_sign": 2}, {"cap": 0.5}, {"cap": 0.0}, {"ilim_a": 6.0},
                                {"rps": 0.0}, {"still_s": 0.0}, {"slow_ratio": 0.0}, {"slow_ratio": 0.95}, {"backoff_turns": 0.0},
                                {"backoff_turns": 11.0}, {"bottom_a": 0.0}, {"bottom_a": 2.0},
                                {"cap": float("nan")}, {"kp": -1.0}, {"ki": 11.0}])
def test_the_values_are_checked(kw):
    with pytest.raises(ValueError):
        bh.HomeSettings(**kw)


def test_the_settings_are_recorded():
    r = bh.HomeSettings().record()
    assert r["cap"] == 0.06 and r["ilim_a"] == 1.5 and r["rps"] == 2.0 and r["still_s"] == 0.3
    assert r["backoff_counts"] == 2048 and r["down_sign"] == -1 and r["bottom_a"] == bh.BOTTOM_A_DEFAULT


def test_a_count_against_the_way_down_at_the_start_ends_the_run():
    # the count answers the duty the other way round (count_sign declared +1, really -1): within 0.3 s it moves up
    h, duties, _ = run(start=20_000, count_sign=1, flip=True, seconds=6.0)
    assert h.wrong_direction and h.fault == "home_wrong_direction"
    s = h.summary(rest_count=1)
    assert s["outcome"] == "wrong_direction" and s["origin_count"] is None and not s["bottom_found"], s
    assert duties[-1][0] < 0.35  # the caller ends the run at the fault (the model loop stops at it)


def test_the_way_down_at_the_start_raises_no_watch():
    h, _, _ = run(start=20_000, seconds=1.0)
    assert not h.wrong_direction and h.fault is None


def test_the_turn_round_waits_for_the_board_to_show_the_smallest_step():
    # the board shows each command 5 STATEs late: the new side starts only once it shows -1 (or 0)
    h, duties, pos = run(start=3000, board_lag=5)
    assert h.summary(rest_count=int(round(pos)))["outcome"] == "homed"
    i = next(k for k, (a, b) in enumerate(zip(WIRE, WIRE[1:])) if a * b < 0)
    assert WIRE[i - 5:i + 1] == [-1] * 6, WIRE[i - 8:i + 2]  # held at -1 until the board showed it
    assert WIRE[-1] in (1, 0) or abs(WIRE[-1]) <= 1


def test_no_board_echo_never_turns_round_nor_finishes():
    h = bh.HomeController(bh.HomeSettings())
    h.phase, h.bottom_count, h.count = "turn", 0, 0
    for i in range(50):
        h.step(i * 0.01, 5.0)
    assert h.phase == "turn" and h.dir == -1  # the board never showed the smallest step
    h.phase, h.backoff_end_count = "stop", 2048
    assert not h.finished


def test_a_stuck_0x0000_is_no_bottom_and_holds_the_output():
    # MISO stuck low from 0.5 s: the board's count stands still with the current up -- never a bottom
    h, duties, _ = run(start=20_000, zero=(0.5, 99.0), seconds=2.0)
    s = h.summary()
    assert not s["bottom_found"] and h.stale(1.9), s
    d_at = [abs(d) for t, d in duties if 0.6 <= t <= 1.9]
    assert max(d_at) <= max(abs(d) for t, d in duties if t < 0.5) + 1e-9  # held, never raised


def test_a_single_0x0000_on_the_way_down_keeps_the_continuity():
    h, _, pos = run(start=20_000, zero=(1.30, 1.31))
    assert h.bottom_s is not None and h.bottom_s > 1.31
    assert h.summary(rest_count=int(round(pos)))["outcome"] == "homed"


def test_a_0x0000_after_the_bottom_gives_no_origin():
    # Codex home r2 P1-1: a stretch of 0x0000 the board re-anchors on may hide whole turns of the back-off
    h, _, pos = run(start=3000, zero=(1.30, 1.31))
    assert h.bottom_s is not None and h.bottom_s < 1.30
    s = h.summary(rest_count=int(round(pos)))
    assert s["outcome"] == "count_lost" and s["origin_count"] is None, s


def test_a_board_at_0_or_on_its_current_limit_is_no_turn_round_evidence():
    # Codex home r2 P2-1: the board's current limit may hold a larger request at 0
    h = bh.HomeController(bh.HomeSettings())
    h.phase, h.bottom_count, h.count = "turn", 0, 0
    h.ctl._u = 0.0
    for e4 in (0, None, -2, 1):
        h.board_duty_e4 = e4
        h.step(0.0, 5.0)
        assert h.phase == "turn", e4
    h.board_duty_e4 = -1
    h.step(0.01, 5.0)
    assert h.phase == "backoff"


def test_the_turn_round_waits_for_a_usable_count():
    # Codex home r2 P2-2: the newest pair 0x0000 -- the old side's -1 held, never the new side's +1
    h = bh.HomeController(bh.HomeSettings())
    h.phase, h.bottom_count, h.count = "turn", 0, 0
    h.ctl._u = 0.0
    h.board_duty_e4 = -1
    h.sample(10_000, 0, 1.0, rx_s=0.01, raw_zero=True)
    for i in range(3):
        h.step(0.01 * i, 5.0, feedback_ok=not h.stale(0.01 * i))
        assert h.phase == "turn" and h.dir == -1


def test_a_one_count_back_off_that_settles_on_the_bottom_sank_back():
    # Codex home r2 P2-3: half of a 1-count back-off is not 0
    h = bh.HomeController(bh.HomeSettings(backoff_turns=1 / 4096))
    h.bottom_count, h.backoff_end_count = 100, 101
    assert h.summary(rest_count=100)["outcome"] == "sank_back"
    assert h.summary(rest_count=101)["outcome"] == "homed"


def test_an_invalid_pair_holds_the_output_at_once():
    h = bh.HomeController(bh.HomeSettings())
    for i in range(30):
        t = i * 0.01
        h.sample(int(t * 1e6), 20_000 - i * 80, 0.1, rx_s=t)
        h.step(t, 10.0, feedback_ok=not h.stale(t))
    u = h.ctl._u
    h.sample(int(0.31e6), None, 2.4, rx_s=0.31)
    assert h.stale(0.31) and h.peak_current_a == 2.4  # the current counts, the count does not
    assert abs(h.step(0.31, 10.0, feedback_ok=not h.stale(0.31))) <= u + 1e-12


def test_a_stop_after_the_back_off_or_a_sink_gives_no_origin():
    h, _, pos = run()
    rest = int(round(pos))
    assert h.summary(rest_count=rest, clean_end=False)["outcome"] == "ended_early"
    assert h.summary(rest_count=rest, clean_end=False)["origin_count"] is None
    s = h.summary(rest_count=h.bottom_count + 100)  # settled back near the bottom
    assert s["outcome"] == "sank_back" and s["origin_count"] is None, s


def test_the_continuity_watch_takes_gaps_and_unusable_pairs_after_the_bottom_only():
    # Codex home r4 P1: pairs lost on the link after the bottom (a board-time gap) give no origin
    h = bh.HomeController(bh.HomeSettings())
    h.watch(0, False)
    h.watch(200_000, True)  # before the bottom: neither counts
    assert not h.continuity_lost
    h.bottom_count = 0
    h.watch(210_000, True)
    h.watch(210_000 + int(bh.WATCH_GAP_S * 1e6), True)
    assert not h.continuity_lost
    h.watch(210_000 + int(bh.WATCH_GAP_S * 1e6) + int(bh.WATCH_GAP_S * 1e6) + 1, True)
    assert h.continuity_lost
    g = bh.HomeController(bh.HomeSettings())
    g.bottom_count = 0
    g.watch(0, True)
    g.watch(10_000, False)  # a 0x0000 or unusable pair while braking or resting
    assert g.continuity_lost


def test_the_new_side_holds_its_smallest_step_until_the_board_shows_it():
    # Codex home r3-r5 P2: once decided, the new side's smallest step only -- never larger and never back to the old
    # side -- until the board shows it with a usable count
    h = bh.HomeController(bh.HomeSettings())
    h.phase, h.bottom_count, h.count = "turn", 0, 0
    h.ctl._u = 0.0
    h.board_duty_e4 = -1
    h.step(0.0, 5.0, feedback_ok=True)
    assert h.phase == "backoff" and h.side_pending
    for i in range(1, 30):  # usable counts, the board still at -1: +1 held
        h.sample(i * 10_000, -i, 1.0, rx_s=i * 0.01)
        assert h.step(i * 0.01, 5.0, feedback_ok=True) == 0.0 and h.dir == 1 and h.side_pending
    h.sample(300_000, -30, 1.0, rx_s=0.30, raw_zero=True)  # an unusable count: +1 still, not -1
    assert h.step(0.30, 5.0, feedback_ok=not h.stale(0.30)) == 0.0 and h.dir == 1
    h.board_duty_e4 = 1
    assert h.step(0.31, 5.0, feedback_ok=not h.stale(0.31)) == 0.0 and h.side_pending  # still no usable count
    h.sample(320_000, -30, 1.0, rx_s=0.32)
    h.step(0.32, 5.0, feedback_ok=True)
    assert not h.side_pending and h.dir == 1


def test_the_watch_end_needs_the_board_time_to_keep_up_with_the_rest():
    # Codex home r5-r8 P1: from the rest's start (the newest pair then), the board time seen keeps up with the host
    # time gone to within WATCH_GAP_S at the close
    def rest(last_ms, close_s=0.6, burst_ms=0):
        h = bh.HomeController(bh.HomeSettings())
        h.bottom_count = 0
        for ms in range(0, burst_ms + 1, 10):  # a burst read at once before the rest begins
            h.watch(ms * 1000, True)
        h.rest_begin(10.0)
        for ms in range(burst_ms + 10, last_ms + 1, 10):
            h.watch(ms * 1000, True)
        h.watch_end(10.0 + close_s)
        return h.continuity_lost
    assert not rest(560) and not rest(590)
    assert rest(540)  # the last 60 ms not seen (lost, or delivered after the close)
    assert rest(560, burst_ms=30)  # a 30 ms burst before the start: its newest pair is the start, 530 ms seen
    assert not rest(620, burst_ms=30)
    assert rest(590, close_s=0.70)  # the close itself late: the last pair 110 ms old
    g = bh.HomeController(bh.HomeSettings())
    g.bottom_count = 0
    g.watch_end(1.0)  # no rest begun
    assert g.continuity_lost


def feed(h, segs, t0=0.0, c0=100_000):
    """Feed the controller 10 ms samples: each segment (seconds, rev/s going down, current A, limited) moves the count
    on at that speed (down = -1 x count with the default signs). Returns the time and count at the end."""
    t, c = t0, float(c0)
    for secs, rps, amps, lim in segs:
        for _ in range(int(round(secs / 0.01))):
            t += 0.01
            c -= rps * bh.CPR * 0.01
            h.sample(int(round(t * 1e6)), int(round(c)) & 0xFFFFFFFF, amps, rx_s=t, limited=lim)
            h.step(t, 30.0 - t)
            if h.bottom_count is not None:
                return t, c
    return t, c


def test_a_slow_start_with_its_breakaway_current_is_no_bottom():
    # Codex soft r1 P2-1: 54 counts in the first 0.3 s at 0.7 A, then the lift picks up -- no bottom
    h = bh.HomeController(bh.HomeSettings())
    feed(h, [(0.3, 54 / bh.CPR / 0.3, 0.7, False), (2.0, 2.0, 0.2, False)])
    assert h.bottom_count is None and h.free_seen, h.summary()


def test_one_count_outlier_does_not_set_the_free_speed():
    # Codex soft r1 P2-2: a free descent at 2 rev/s with one sample 3,000 counts off, then a load slows it to half
    # with the current up -- no bottom (half is over the 20 %), the free speed still about 2 rev/s
    h = bh.HomeController(bh.HomeSettings())
    t, c = feed(h, [(1.0, 2.0, 0.2, False)])
    t += 0.01
    h.sample(int(round(t * 1e6)), int(round(c - 2.0 * bh.CPR * 0.01 - 3000)) & 0xFFFFFFFF, 0.2, rx_s=t)
    h.step(t, 30.0 - t)
    feed(h, [(1.0, 2.0, 0.2, False), (2.0, 1.0, 0.5, False)], t0=t, c0=c - 2.0 * bh.CPR * 0.01)
    s = h.summary()
    assert h.bottom_count is None and s["free_rps"] <= bh.FREE_CAP * 2.0, s


@pytest.mark.parametrize("segs", [
    [(2.0, 2.0, 0.2, False), (2.0, -0.6, 0.5, False)],  # going up after the start's watch (Codex soft r1 P2-3)
    [(2.0, 2.0, 0.2, False)] + [(0.05, 1.05, 0.5, False), (0.05, -1.05, 0.5, False)] * 20,  # a to-and-fro
])
def test_a_reversal_or_a_to_and_fro_is_motion_not_a_slowing(segs):
    h = bh.HomeController(bh.HomeSettings())
    feed(h, segs)
    assert h.bottom_count is None, h.summary()


@pytest.mark.parametrize("lim, judged", [(True, True), (False, False)])
def test_the_board_limit_flag_alone_carries_the_current(lim, judged):
    # Codex soft r1 P3: the mean current under bottom_a (0.1 A), the speed slowed to 5 %: only the flag judges it
    h = bh.HomeController(bh.HomeSettings())
    feed(h, [(2.0, 2.0, 0.1, False), (1.0, 0.1, 0.1, lim)])
    assert (h.bottom_count is not None) is judged, h.summary()
    if judged:
        assert h.summary()["bottom_rule"] == "slowed"


def samples(h, rows):
    """Feed (t_s, count, current_a, limited) rows, a step after each; stops at a bottom judgement."""
    for t, c, a, lim in rows:
        h.sample(int(round(t * 1e6)), int(round(c)) & 0xFFFFFFFF, a, rx_s=t, limited=lim)
        h.step(t, 30.0 - t)
        if h.bottom_count is not None:
            return


def ramp_rows(t0, c0, secs, rps, amps=0.2, lim=False):
    """10 ms rows going down (the count falling) at ``rps``."""
    n = int(round(secs / 0.01))
    return [(t0 + 0.01 * (i + 1), c0 - rps * bh.CPR * 0.01 * (i + 1), amps, lim) for i in range(n)]


def test_a_slow_steady_descent_is_no_slowing_and_a_dithering_rest_is():
    # Codex soft r2 P2-1: asked 0.05 rev/s, the lift going 0.03 rev/s all along, freely (0.3 A) and then with 0.5 A
    # -- it never slowed: no bottom; then it stands with the count dithering +-1: a bottom (the dither is no motion)
    h = bh.HomeController(bh.HomeSettings(rps=0.05, bottom_a=0.4))
    rows = ramp_rows(0.0, 100_000, 1.5, 0.03, amps=0.3)
    rows += ramp_rows(rows[-1][0], rows[-1][1], 1.5, 0.03, amps=0.5)
    samples(h, rows)
    assert h.bottom_count is None and h.free_seen, h.summary()
    t, c = rows[-1][0], round(rows[-1][1])
    samples(h, [(t + 0.01 * (i + 1), c + (i % 2), 0.5, False) for i in range(60)])
    s = h.summary()
    assert h.bottom_count is not None and s["bottom_rule"] == "slowed" and s["bottom_speed_ratio"] < 0.2, s
    assert s["travel_counts"] >= 360, s  # judged in the rest, not in the descent


def test_a_short_approach_measures_what_it_reached():
    # Codex soft r2 P2-2, r3: from half a turn up the lift reaches about 1.2 rev/s before the floor (the asked is 2).
    # The free descent is that measured speed, never the asked one: a floor creeping on at 0.1 rev/s (8 % of it) is a
    # bottom; one creeping at 0.3 rev/s (25 %) is not -- the known limit (start two turns or more up). From about one
    # turn up it reaches about 1.56 rev/s and the 0.3 rev/s creep is found
    h, _, pos = run(start=2048, creep_rps=0.1, seconds=8.0)
    s = h.summary(rest_count=int(round(pos)))
    assert s["outcome"] == "homed" and s["bottom_rule"] == "slowed" and s["free_rps"] < 1.3, s
    h, _, _ = run(start=2048, creep_rps=0.3, seconds=8.0)
    assert h.summary()["outcome"] == "bottom_not_found"
    h, _, pos = run(start=4000, creep_rps=0.3, seconds=8.0)
    s = h.summary(rest_count=int(round(pos)))
    assert s["outcome"] == "homed" and s["free_rps"] < 1.6, s


def test_from_two_turns_up_a_fast_creep_is_found():
    h, _, pos = run(start=8192, creep_rps=0.3, seconds=8.0)
    s = h.summary(rest_count=int(round(pos)))
    assert s["outcome"] == "homed" and s["free_rps"] >= 1.6, s


@pytest.mark.parametrize("turns", [2.5, 3.0])
def test_a_slowly_accelerating_lift_takes_its_fastest_block(turns):
    # Codex soft r6 P2-2: a motor at 40 rev/s per duty (the asked 2 rev/s needs most of the cap) still accelerating
    # at the floor: the second fastest block (1.465 rev/s at 2.5 turns) left a 0.3 rev/s creep over the ratio; the
    # fastest (about 1.58) finds it
    h, _, pos = run(start=int(turns * bh.CPR), k=40.0, creep_rps=0.3, seconds=8.0)
    s = h.summary(rest_count=int(round(pos)))
    assert s["outcome"] == "homed" and s["bottom_rule"] == "slowed", s
    assert s["free_rps"] == round(max(h._blocks) / bh.CPR, 3), s


@pytest.mark.parametrize("at", range(0, 40, 3))
def test_a_spike_at_the_bottom_is_neither_the_judgement_nor_the_judged_count(at):
    # Codex soft r6 P2-1: the lift stands at the contact with the current up; one count 450 down anywhere in the
    # stand (also on the pair where the current first holds) is left out: the judgement and the judged count are
    # those of the stand without it (r7: also a spike as the newest sample -- the held one is not dropped for it)
    def judged(spike_at):
        h = bh.HomeController(bh.HomeSettings())
        rows = ramp_rows(0.0, 100_000, 1.5, 2.0)
        t, c = rows[-1][0], round(rows[-1][1])
        stand = [(t + 0.01 * (i + 1), c, 0.5, False) for i in range(80)]
        if spike_at is not None:
            stand[spike_at] = (stand[spike_at][0], c - 450, 0.5, False)
        samples(h, rows + stand)
        s = h.summary()
        return h.bottom_count, s["bottom_rule"], s["bottom_speed_ratio"], s["bottom_window_counts"], s["bottom_s"]

    clean = judged(None)
    assert clean[0] == 87_712 and clean[1] == "slowed", clean
    got = judged(at)
    assert got[:4] == clean[:4] and abs(got[4] - clean[4]) <= 0.011, got  # a spike held may delay it one pair


def test_one_count_off_in_a_slow_descent_opens_no_reference():
    # Codex soft r3 P2-1: 0.15 rev/s steady with 0.5 A (never a free descent at a quarter of the asked 2), one count
    # 450 down: no bottom (the standing rule, and the count moves past 8)
    h = bh.HomeController(bh.HomeSettings())
    rows = ramp_rows(0.0, 100_000, 2.0, 0.15, amps=0.5)
    rows[30] = (rows[30][0], rows[30][1] - 450, 0.5, False)
    samples(h, rows)
    assert h.bottom_count is None and not h.free_seen, h.summary()


def test_an_outlier_among_sparse_pairs_does_not_lift_the_reference():
    # Codex soft r3 P2-1: pairs 50 ms apart (the gap's edge), two blocks at 2.0 rev/s, the second block's last
    # count 450 down, then 0.44 rev/s with 0.5 A (22 % of 2.0): no bottom
    h = bh.HomeController(bh.HomeSettings())
    rows, t, c = [], 0.0, 100_000.0
    for rps, n in ((2.0, 7), (2.0, 9)):  # two more after the second block, so it closes before the slowing
        for _ in range(n):
            t, c = t + 0.05, c - rps * bh.CPR * 0.05
            rows.append((t, c, 0.2, False))
    rows[12] = (rows[12][0], rows[12][1] - 450, 0.2, False)  # the second block's last count (0.65 s)
    for _ in range(40):
        t, c = t + 0.05, c - 0.44 * bh.CPR * 0.05
        rows.append((t, c, 0.5, False))
    samples(h, rows)
    s = h.summary()
    assert h.bottom_count is None and s["free_rps"] is not None and s["free_rps"] < 2.2, s


@pytest.mark.parametrize("limit_at", [None, 0.1, 0.45])
def test_a_limit_flag_on_one_pair_does_not_change_a_short_approach(limit_at):
    # Codex soft r3 P2-2: 0.8 rev/s down, then 0.1 rev/s at the bottom with 0.5 A; the board's limit on one pair at
    # the start or just after contact changes nothing
    h = bh.HomeController(bh.HomeSettings())
    rows = ramp_rows(0.0, 100_000, 0.8, 0.8)
    rows += ramp_rows(rows[-1][0], rows[-1][1], 1.0, 0.1, amps=0.5)
    if limit_at is not None:
        k = int(round(limit_at / 0.01))
        rows[k] = rows[k][:3] + (True,)
    samples(h, rows)
    s = h.summary()
    assert h.bottom_count is not None and s["bottom_rule"] == "slowed", s


def test_a_lift_settled_under_the_asked_speed_slowed_by_a_hand_to_60_percent_is_no_bottom():
    # Codex soft r3 P2-3: low gains (kp 0.004, ki 0) settle the model under the asked speed without the cap; a hand
    # then holds it to 0.35 rev/s, about 60 % of what it went -- no bottom (the reference is the measured descent)
    h, _, _ = run(start=10_000_000, hand=(3.0, 0.175), seconds=6.0, kp=0.004, ki=0.0)
    s = h.summary()
    assert not s["bottom_found"] and s["free_rps"] < 1.0, s


def test_an_outlier_at_a_blocks_end_does_not_lift_the_reference():
    # Codex soft r2 P2-3: two blocks at 2.0 rev/s, the last count of the second 450 counts down, then 0.44 rev/s
    # with 0.5 A (22 % of 2.0): no bottom -- the spike screen leaves the count out
    h = bh.HomeController(bh.HomeSettings())
    rows = ramp_rows(0.0, 100_000, 0.3, 2.0)
    t, c = rows[-1][0], rows[-1][1]
    second = ramp_rows(t, c, 0.3, 2.0)
    second[-1] = (second[-1][0], second[-1][1] - 450, 0.2, False)
    t, c = second[-1][0], second[-1][1] + 450
    samples(h, rows + second + ramp_rows(t, c, 2.0, 0.44, amps=0.5))
    s = h.summary()
    assert h.bottom_count is None and s["free_rps"] < 2.2, s


def test_the_windows_and_blocks_take_whole_microseconds():
    # Codex soft r2 P3: samples exactly 50,000 us apart keep the window (a gap is more than that), and the standing
    # rule waits 2 x still_s of board time after the first count, observed or not
    h = bh.HomeController(bh.HomeSettings())
    for i in range(12):
        h.sample(50_000 * i, 1000, 0.5, rx_s=0.05 * i)
    assert len(h._window) >= 7 and h._window[0][0] < h._window[-1][0] - 250_000
    h = bh.HomeController(bh.HomeSettings())
    h.sample(0, 1000, 0.5, rx_s=0.0)
    for i in range(31):  # a gap, then 0.3 s observed: 0.39 s after the first count -- not yet 0.6
        h.sample(90_000 + 10_000 * i, 1000, 0.5, rx_s=0.09 + 0.01 * i)
    assert not h._at_bottom()
    for i in range(30):
        h.sample(400_000 + 10_000 * i, 1000, 0.5, rx_s=0.4 + 0.01 * i)
    assert h._at_bottom() and h.bottom_rule == "standing"


def test_a_block_with_too_few_samples_sets_no_free_descent():
    # Codex soft r4 P2-1: still_s 0.05 with pairs 20 ms apart -- four samples a block, one count off would rule its
    # median; such blocks set nothing (2.4 and 2.0 rev/s, the second block's last count 450 down, then 0.44 rev/s
    # with 0.5 A: no "slowed"; the standing rule sees the count moving)
    h = bh.HomeController(bh.HomeSettings(still_s=0.05))
    rows, t, c = [], 0.0, 100_000.0
    for rps, n in ((2.4, 3), (2.0, 3)):
        for _ in range(n):
            t, c = t + 0.02, c - rps * bh.CPR * 0.02
            rows.append((t, c, 0.2, False))
    rows[-1] = (t, c - 450, 0.2, False)
    for _ in range(100):
        t, c = t + 0.02, c - 0.44 * bh.CPR * 0.02
        rows.append((t, c, 0.5, False))
    samples(h, rows)
    assert h.bottom_count is None and not h.free_seen, h.summary()


def test_a_jam_held_by_the_board_limit_reads_as_a_bottom():
    # Codex soft r4 P2-2, a decision: going down at 2 rev/s, then the lift jams and the board's limit holds it to
    # 10 % with the current at the limit -- taken for the bottom (the rule cannot tell them apart)
    h = bh.HomeController(bh.HomeSettings())
    rows = ramp_rows(0.0, 100_000, 2.0, 2.0)
    rows += ramp_rows(rows[-1][0], rows[-1][1], 1.0, 0.2, amps=1.5, lim=True)
    samples(h, rows)
    assert h.bottom_count is not None and h.summary()["bottom_rule"] == "slowed"


@pytest.mark.parametrize("outlier", [0, 450])
def test_a_changing_block_with_one_count_off_sets_no_reference(outlier):
    # Codex soft r5 P2: pairs 50 ms apart, a block at 2.0 rev/s, then one slowing from 2.5 to 1.75 rev/s, then 0.45
    # rev/s with 0.5 A. Without the outlier the reference is about 2.1 and 0.45 is over 20 % of it; the second block's
    # last count 450 down is screened out (r5: it lifted the slowing block's slope): nothing is judged either way
    h = bh.HomeController(bh.HomeSettings())
    rows, t, c = [], 0.0, 100_000.0
    for _ in range(7):  # the first block: 0.05 .. 0.35 s
        t, c = t + 0.05, c - 2.0 * bh.CPR * 0.05
        rows.append((t, c, 0.2, False))
    for k in range(6):  # the second: 0.35 .. 0.65 s, its last sample the outlier
        rps = 2.5 - 0.75 * k / 5
        t, c = t + 0.05, c - rps * bh.CPR * 0.05
        rows.append((t, c, 0.2, False))
    rows[-1] = (t, c - outlier, 0.2, False)
    for _ in range(40):
        t, c = t + 0.05, c - 0.45 * bh.CPR * 0.05
        rows.append((t, c, 0.5, False))
    samples(h, rows)
    assert h.bottom_count is None, h.summary()


def test_a_steady_block_passes_the_line_check():
    assert bh._slope([(i * 10_000, 100_000 - 82 * i) for i in range(31)]) == pytest.approx(-8200.0)
    off = [(i * 10_000, 100_000 - 82 * i) for i in range(31)]
    off[30] = (300_000, off[30][1] - 450)
    assert bh._slope(off) is None


@pytest.mark.parametrize("at", [0, 1, 17, 30])
def test_a_spike_is_kept_out_of_the_free_descent(at):
    # one count 450 down at the stretch's start, its second sample, or inside a block: the free descent stays at the
    # true 2 rev/s (the spike check holds each sample one late; a bad anchor is dropped after two misses)
    h = bh.HomeController(bh.HomeSettings())
    rows = ramp_rows(0.0, 100_000, 1.5, 2.0)
    rows[at] = (rows[at][0], rows[at][1] - 450, 0.2, False)
    for t, c, a, lim in rows:
        h.sample(int(round(t * 1e6)), int(round(c)) & 0xFFFFFFFF, a, rx_s=t, limited=lim)
    assert h.free_cps == pytest.approx(2.0 * bh.CPR, rel=0.01), h._blocks


def test_a_start_overshoot_over_the_asked_speed_is_no_reference():
    # Codex soft r7 P2-1: kp 0.001, ki 0.15 overshoot to about 2.2 rev/s at the start, then settle at 2.0; a hand
    # holding the lift to 0.43 rev/s (21.5 % of 2.0) is no bottom -- no block counts over the asked speed
    h, _, _ = run(start=10_000_000, hand=(3.0, 0.215), seconds=6.0, kp=0.001, ki=0.15)
    s = h.summary()
    assert max(h._blocks) <= 2.0 * bh.CPR + 1e-9 and not s["bottom_found"], s


def test_a_repeated_to_and_fro_the_screen_cuts_is_no_bottom():
    # Codex soft r7 P2-2: after 2 rev/s down, a 100-count to-and-fro every 40 ms with 0.5 A (its path about
    # 1.22 rev/s): the screen leaves each peak out, so the window is no evidence -- no bottom
    h = bh.HomeController(bh.HomeSettings())
    rows = ramp_rows(0.0, 100_000, 1.5, 2.0)
    t, c = rows[-1][0], round(rows[-1][1])
    rows += [(t + 0.01 * (i + 1), c + (100 if i % 4 == 2 else 0), 0.5, False) for i in range(100)]
    samples(h, rows)
    assert h.bottom_count is None, h.summary()


def test_a_spike_up_in_the_back_off_does_not_end_it(monkeypatch):
    # Codex soft r7 P2-3: 1,637 counts up, one count 450 further up -- the back-off (2,048) is not taken as done on
    # it; the lift settles as far up as without the spike
    class Spiky(bh.HomeController):
        spiked = False

        def sample(self, t_us, count, current_a, rx_s=None, raw_zero=False, limited=False):
            if (count is not None and self.phase == "backoff" and not self.spiked and self.bottom_count is not None
                    and bsp.counts_diff(count, self.bottom_count) >= 1637):
                self.spiked = True
                count = (count + 450) & 0xFFFFFFFF
            super().sample(t_us, count, current_a, rx_s=rx_s, raw_zero=raw_zero, limited=limited)

    h0, _, pos0 = run(start=8192)
    clean = sg(round(pos0)) - sg(h0.bottom_count)
    monkeypatch.setattr(bh, "HomeController", Spiky)
    h, _, pos = run(start=8192)
    assert h.spiked and h.summary(rest_count=int(round(pos)))["outcome"] == "homed"
    assert sg(h.backoff_end_count) - sg(h.bottom_count) < 2048 + 200, h.summary()
    assert abs((sg(round(pos)) - sg(h.bottom_count)) - clean) <= 100, (clean, h.summary())


@pytest.mark.parametrize("share, bottom", [(0.2, True), (0.25, False)])
def test_a_start_overshoot_under_the_asked_speed_moves_the_hand_line(share, bottom):
    # Codex soft r8 P2-2, the written-down limit: still_s 0.1, kp 0.01, ki 0, cap 0.00975, 200 rev/s per duty -- the
    # start overshoots to about 1.56 rev/s and settles at about 1.33; the free descent is the overshoot, so a hand
    # holding the lift to 20 % of its settled speed (17 % of the overshoot) reads as the bottom, one at 25 % does not
    h, _, _ = run(start=10_000_000, hand=(3.0, share * 1.333 / 2.0), seconds=6.0, k=200.0, still_s=0.1, kp=0.01,
                  ki=0.0, cap=0.00975)
    s = h.summary()
    assert 1.5 < s["free_rps"] < 1.6 and s["bottom_found"] is bottom, s


def test_a_slow_block_before_the_reference_does_not_hide_it():
    # Codex soft r10 P2-2: 2.0 rev/s for a block, 1.1 for one, back to 2.0 for 1.8 s, then 0.3 rev/s with 0.5 A: the
    # bottom (the free descent is the fastest block, nothing freezes it)
    h = bh.HomeController(bh.HomeSettings())
    rows = ramp_rows(0.0, 100_000, 0.3, 2.0)
    for rps, secs, amps in ((1.1, 0.3, 0.2), (2.0, 1.8, 0.2), (0.3, 1.0, 0.5)):
        rows += ramp_rows(rows[-1][0], rows[-1][1], secs, rps, amps=amps)
    samples(h, rows)
    s = h.summary()
    assert h.bottom_count is not None and s["bottom_rule"] == "slowed" and s["free_rps"] > 1.9, s


def test_a_gradual_slowing_keeps_the_free_descent():
    # Codex soft r10 P2-3: from 2.0 rev/s, slowing steadily to 0.3 rev/s over about 6 s with 0.5 A: the free
    # descent stays 2.0 and the slowing is judged once under 20 % of it
    h = bh.HomeController(bh.HomeSettings())
    rows = ramp_rows(0.0, 100_000, 1.0, 2.0)
    for k in range(60):
        rows += ramp_rows(rows[-1][0], rows[-1][1], 0.1, 2.0 - 1.7 * (k + 1) / 60, amps=0.5)
    samples(h, rows)
    s = h.summary()
    assert h.bottom_count is not None and s["bottom_rule"] == "slowed" and s["free_rps"] > 1.9, s


@pytest.mark.parametrize("from_counts", [600, 1800])
def test_a_count_the_screen_keeps_refusing_is_no_feedback(monkeypatch, from_counts):
    # Codex soft r8 P2-1, r9 P2-2: from some way into the back-off, valid pairs alternate 140 counts off either way:
    # the screen accepts none of them, so the count is not known -- stale within SCREEN_STALE_US, and the back-off
    # ramps down at once with no origin (held for the console's 0.3 s it went on to over twice its target)
    class Jittery(bh.HomeController):
        n = 0
        stale_at = None

        def sample(self, t_us, count, current_a, rx_s=None, raw_zero=False, limited=False):
            if (count is not None and self.phase in ("backoff", "stop") and self.bottom_count is not None
                    and (self.n or bsp.counts_diff(count, self.bottom_count) >= from_counts)):
                self.n += 1
                count = (count + (140 if self.n % 2 else -140)) & 0xFFFFFFFF
            super().sample(t_us, count, current_a, rx_s=rx_s, raw_zero=raw_zero, limited=limited)
            if self.n and self.stale_at is None and self.stale(rx_s):
                self.stale_at = self.n

    monkeypatch.setattr(bh, "HomeController", Jittery)
    h, _, pos = run(start=8192, seconds=4.0)
    s = h.summary(rest_count=int(round(pos)))
    assert h.stale_at is not None and h.stale_at <= 20, (h.n, h.stale_at)
    assert s["origin_count"] is None and h.continuity_lost, s
    assert sg(round(pos)) - sg(h.bottom_count) < 3200, (sg(round(pos)) - sg(h.bottom_count), s)


def test_gaps_between_refused_pairs_do_not_keep_the_back_off_going(monkeypatch):
    # Codex soft r10 P2-1: past 600 counts of the back-off, pairs 60 ms apart (each a gap) and 140 counts off either
    # way: the screen accepts none, and only an accepted sample resets its clock -- the back-off ramps down, no origin
    class Gappy(bh.HomeController):
        n = 0
        last_t = None

        def sample(self, t_us, count, current_a, rx_s=None, raw_zero=False, limited=False):
            if (count is not None and self.phase in ("backoff", "stop") and self.bottom_count is not None
                    and (self.n or bsp.counts_diff(count, self.bottom_count) >= 600)):
                if self.last_t is not None and t_us - self.last_t < 60_000:
                    return  # the pair is lost: one in six arrives
                self.last_t = t_us
                self.n += 1
                count = (count + (140 if self.n % 2 else -140)) & 0xFFFFFFFF
            super().sample(t_us, count, current_a, rx_s=rx_s, raw_zero=raw_zero, limited=limited)

    monkeypatch.setattr(bh, "HomeController", Gappy)
    h, _, pos = run(start=8192, seconds=4.0)
    s = h.summary(rest_count=int(round(pos)))
    assert s["origin_count"] is None and h.continuity_lost and h.phase == "stop", s
    assert sg(round(pos)) - sg(h.bottom_count) < 3200, (sg(round(pos)) - sg(h.bottom_count), s)


@pytest.mark.parametrize("how", ["lost", "invalid"])
def test_a_back_off_that_loses_its_pairs_or_its_count_ramps_down_at_once(monkeypatch, how):
    # Codex soft r11 P2: past 1,800 counts of the back-off the pairs stop coming, or come without a usable count: the
    # back-off ramps down at once with no origin (held for the console's 0.3 s it went on to 3,586-4,353 counts)
    class Cut(bh.HomeController):
        cut = False

        def sample(self, t_us, count, current_a, rx_s=None, raw_zero=False, limited=False):
            if (count is not None and self.phase in ("backoff", "stop") and self.bottom_count is not None
                    and (self.cut or bsp.counts_diff(count, self.bottom_count) >= 1800)):
                self.cut = True
                if how == "lost":
                    return
                count = None
            super().sample(t_us, count, current_a, rx_s=rx_s, raw_zero=raw_zero, limited=limited)

    monkeypatch.setattr(bh, "HomeController", Cut)
    h, duties, pos = run(start=8192, seconds=4.0)
    s = h.summary(rest_count=int(round(pos)))
    assert h.cut and h.phase == "stop" and s["origin_count"] is None and h.continuity_lost, s
    assert sg(round(pos)) - sg(h.bottom_count) < 2600, (sg(round(pos)) - sg(h.bottom_count), s)


def test_a_bottom_whose_current_rises_late_keeps_the_free_descent():
    # Codex soft r9 P2-1: 3 turns up, a floor creeping on at 0.3 rev/s whose current reaches bottom_a only later
    # (5.4 A per duty at the stall): the slow blocks freeze the free descent at what it was, the bottom is found
    h, _, pos = run(start=3 * bh.CPR, creep_rps=0.3, stall_a_per_duty=5.4, seconds=8.0)
    s = h.summary(rest_count=int(round(pos)))
    assert s["outcome"] == "homed" and s["bottom_rule"] == "slowed" and s["free_rps"] > 1.8, s
