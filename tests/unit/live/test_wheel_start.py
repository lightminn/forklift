"""The real wheels' start (docs/validation/2026-12-22-low-speed-start/README.md): a recorded or a modelled normal start is
never a fault of the wheel watch or of the start's own limits; a dead wheel, motor or encoder still is."""

from __future__ import annotations

import json
import math
from pathlib import Path
from types import SimpleNamespace

import pytest

from forklift_core.live.wheel_start import IDLE, RUNNING, STARTING, WheelStart
from forklift_core.mcu_link.messages import FaultFlag
from forklift_core.safety.real_watch import SafetyWatch, load_watch_config

from wheel_friction import StickyWheel

ROOT = Path(__file__).resolve().parents[3]
FIXTURE = json.loads((ROOT / "tests/fixtures/wheel_start/truck_starts.json").read_text())
R, CPR = 0.127, 409600.0
WATCH = load_watch_config(ROOT / "config/real/safety_watch.yaml")


def start_():
    return WheelStart(wheel_radius_m=(R, R), counts_per_rev=(CPR, CPR))


def state(t_s, left, right, duty=(0.0, 0.0), faults=0, boot=1):
    return SimpleNamespace(mcu_time_us=int(round(t_s * 1e6)), boot_id=boot, wheel_count_left=int(left),
                           wheel_count_right=int(right), duty_e4=tuple(int(round(d * 1e4)) for d in duty),
                           fault_flags=int(faults))


def counts(rad):
    return rad / (2 * math.pi) * CPR


# --- the truck's own starts ---------------------------------------------------------------------------------------------
@pytest.mark.parametrize("k", range(len(FIXTURE["starts"])),
                         ids=[f"{s['record']}-{s['mcu_s']}" for s in FIXTURE["starts"]])
def test_a_recorded_start_is_no_fault(k):
    row = FIXTURE["starts"][k]
    ws, dead = start_(), []
    for us, left, right, dl, dr in row["rows"]:
        # open loop: the asked speed is the duty over the feed-forward
        dead.append(ws.step(state(us / 1e6, left, right, (dl / 1e4, dr / 1e4)), (dl + dr) / 2e4 / 0.1 * R))
    assert not any(dead), [d for d in dead if d]
    done = ws.take_done()
    if "stands" in row["what"]:
        assert not done
    else:
        assert done and all(w["other_m"] < 0.02 for d in done for w in d["wheels"]), done


# --- the board's PI on the recorded friction ----------------------------------------------------------------------------
def drive(speed, wheels, *, with_start, seconds=8.0, raised=True, waits=False, cap=0.15, at=None,
          hold=None, slow=0.0, turn=0.0):
    """The truck asked ``speed`` from a stand (a list: its value then): the watch's trip and the dead wheel's detail
    with their times, the wheels' top speed, the starts. A tick is 20 ms, a STATE 10 ms, a DRIVE acts a tick later.
    ``waits``: a zero frame every fifth tick (a snapshot wait); ``hold``: (from, to), asked only ``slow`` between;
    ``at(t, wheels)``: changes them on the way; ``turn``: the left wheel is asked this part more than the axle and the
    right one less (a curve; a function of the time too)."""
    ws, watch = start_(), SafetyWatch(WATCH, wheel_radius_m=(R, R))
    out = {"watch": None, "dead": None, "top": 0.0, "starts": [], "moved": None}
    asked = nxt = 0.0
    for ms in range(int(seconds * 1000)):
        t = ms / 1000
        if at is not None:
            at(t, wheels)
        if ms % 20 == 0:
            asked = nxt
            held = hold is not None and hold[0] <= t < hold[1]
            now = speed[0] if isinstance(speed, list) else speed
            nxt = slow if held else 0.0 if waits and ms % 100 == 80 else now
            if with_start and raised:
                nxt = ws.command(nxt, left_m=2.0, cap_mps=cap)
        k = turn(t) if callable(turn) else turn
        each = (asked * (1 + k) / R, asked * (1 - k) / R)
        for w, rate in zip(wheels, each, strict=True):
            w.step(rate)
        out["top"] = max(out["top"], *(abs(w.rate) * R for w in wheels))
        if ms % 10 == 9:
            faults = (int(FaultFlag.ENCODER_STUCK_L) if wheels[0].open_loop else 0) \
                | (int(FaultFlag.ENCODER_STUCK_R) if wheels[1].open_loop else 0)
            dead = ws.step(state(t, *(counts(w.read) for w in wheels), [w.duty for w in wheels], faults), asked, each)
            if with_start and dead is not None and out["dead"] is None:
                out["dead"], out["rolled"] = (t, dead), [abs(w.angle) * R for w in wheels]
            out["starts"] += ws.take_done()
            skip = frozenset({"watch_wheel"}) if with_start and ws.watch_waits() else frozenset()
            res = watch.step(t, armed=True, fresh=True, new_state=True, wheel_targets_rad_s=each,
                             wheel_rates_rad_s=[w.measured for w in wheels], skip=skip)
            if res.trip and out["watch"] is None:
                out["watch"] = (t, res.trip)
            if out["moved"] is None and all(abs(w.read) * R > 0.002 for w in wheels):
                out["moved"] = t
    out["ws"] = ws
    return out


CAPS = (0.06, 0.15)  # a permission that slows the start; the approved cap (a supervised mission's start too)
NORMAL = [(0.045, 0.045), (0.045, 0.065), (0.06, 0.076), (0.076, 0.076), (0.08, 0.10), (0.10, 0.10)]


@pytest.mark.parametrize("breaks", NORMAL)
@pytest.mark.parametrize("speed", [0.015, 0.03, 0.06, 0.12, -0.06])
@pytest.mark.parametrize("cap", CAPS)
def test_a_normal_start_is_no_fault(speed, breaks, cap):
    got = drive(speed, [StickyWheel(b) for b in breaks], with_start=True, cap=cap)
    assert got["watch"] is None and got["dead"] is None and got["starts"], got
    assert got["moved"] < 1.1, got  # crept speeds too: they are asked at the start's


# the planner's and the tracker's sharpest curve (vehicle.yaml auto_curvature_inv_m 0.3616) over half the track
TURN = 0.3616 * 0.265


@pytest.mark.parametrize("breaks", [*NORMAL, (0.045, 0.095), (0.095, 0.045)])
@pytest.mark.parametrize("speed", [0.015, 0.053, 0.06, 0.12])
@pytest.mark.parametrize("cap", CAPS)
def test_a_normal_start_on_a_curve_is_no_fault(speed, breaks, cap):
    """The inner wheel is asked less and breaks away later while the outer one rolls (Codex r1 P2-4)."""
    got = drive(speed, [StickyWheel(b) for b in breaks], with_start=True, cap=cap,
                turn=TURN)
    assert got["watch"] is None and got["dead"] is None and got["starts"], got


@pytest.mark.parametrize("breaks, speed, on, straight", [
    ((0.040, 0.095), 0.06, 1.0, 2.2), ((0.040, 0.076), 0.02, 4.3, 5.5), ((0.040, 0.076), 0.015, 9.0, 5.3)])
def test_a_start_on_a_curve_that_straightens_is_no_fault(breaks, speed, on, straight):
    """The outer wheel's roll is this wheel's share of it as it was asked then, not as it is asked now (Codex r2 P2).
    ``raised=False``: the start's speed held down to the mission's, as a permission's limit would."""
    asks = [speed]

    def wait(t, wheels):
        asks[0] = 0.0 if on <= t < on + 1.2 else speed

    got = drive(asks, [StickyWheel(b) for b in breaks], with_start=True, raised=False, at=wait, cap=0.06,
                turn=lambda t: TURN * max(0.0, min(1.0, (straight + 0.36 - t) / 0.36)))
    assert got["dead"] is None and got["starts"], got


def test_an_inner_wheel_that_dies_on_a_curve_is_a_fault_below_the_watchs_reach():
    """0.053 m/s of the axle asks 0.048 of the inner wheel: under the wheel watch's tolerance (Codex r1 P2-4)."""
    def dies(t, wheels):
        if t >= 3.0:
            wheels[1].motor = False

    got = drive(0.053, [StickyWheel(0.05), StickyWheel(0.05)], with_start=True, at=dies, cap=0.06, turn=TURN)
    assert got["dead"] is not None and 3.0 < got["dead"][0] < 5.0 and got["dead"][1]["wheel"] == 1, got


def test_the_watch_alone_stopped_a_normal_start():
    """What the operating run did before: 0.06 m/s to a wheel that needs 0.10 duty."""
    got = drive(0.06, [StickyWheel(0.10), StickyWheel(0.10)], with_start=False)
    assert got["watch"][1] == "watch_wheel" and got["watch"][0] < 0.6 and got["moved"] > 0.9


def test_a_crept_start_took_seconds_and_now_takes_one():
    slow = drive(0.015, [StickyWheel(0.076), StickyWheel(0.076)], with_start=False)
    now = drive(0.015, [StickyWheel(0.076), StickyWheel(0.076)], with_start=True, cap=0.06)
    assert slow["moved"] > 5.0 and now["moved"] < 0.7
    assert now["top"] < 0.08  # and does not leap off


@pytest.mark.parametrize("breaks", NORMAL)
def test_a_start_cut_by_waits_goes_on_and_is_no_fault(breaks):
    got = drive(0.06, [StickyWheel(b) for b in breaks], with_start=True, waits=True, cap=0.06)
    assert got["watch"] is None and got["dead"] is None and got["starts"], got


@pytest.mark.parametrize("breaks", [*NORMAL, (0.06, 0.09), (0.09, 0.09)])
@pytest.mark.parametrize("speed", [0.03, 0.06, 0.08])
@pytest.mark.parametrize("cap", CAPS)
def test_a_restart_after_a_stop_of_any_length_is_no_fault(speed, breaks, cap):
    """The wheels coast to a stand in 0.1-0.2 s: a stop about that long ends with them standing or nearly, and going on
    is a start like any other (seen on a permission of 0 for 0.26-0.38 s)."""
    for n in range(1, 31, 2):
        got = drive(speed, [StickyWheel(b) for b in breaks], with_start=True, seconds=5.5,
                    cap=cap, hold=(3.0, 3.0 + n / 50))
        assert got["watch"] is None and got["dead"] is None, (n / 50, got)


@pytest.mark.parametrize("breaks", [*NORMAL, (0.08, 0.09)])
@pytest.mark.parametrize("fast, slow, then", [(0.06, 0.015, 0.06), (0.12, 0.03, 0.06), (0.12, 0.05, 0.12)])
def test_going_faster_again_after_a_slow_stretch_is_no_fault(fast, slow, then, breaks):
    """The creep of a steering not arrived: the board's PI drops the duty with the request, and the wheels may stand."""
    for n in range(3, 41, 4):
        asks = [fast]

        def later(t, wheels, asks=asks):
            asks[0] = fast if t < 3.0 else then

        got = drive(asks, [StickyWheel(b) for b in breaks], with_start=True, seconds=6.0, at=later, slow=slow,
                    cap=0.06 if fast <= 0.06 else 0.15, hold=(3.0, 3.0 + n / 50))
        assert got["watch"] is None and got["dead"] is None, (n / 50, got)


@pytest.mark.parametrize("speed", [0.06, 0.12])
@pytest.mark.parametrize("kw", [dict(encoder=False), dict(motor=False)])
def test_a_wheel_that_dies_in_a_stop_is_still_a_fault(speed, kw):
    def dies(t, wheels):
        if t >= 3.0:
            wheels[1].encoder, wheels[1].motor = kw.get("encoder", True), kw.get("motor", True)

    for n in (1, 5, 10, 15, 20, 30, 60):
        got = drive(speed, [StickyWheel(0.05), StickyWheel(0.05)], with_start=True, at=dies,
                    cap=0.06 if speed <= 0.06 else 0.15, hold=(3.0, 3.0 + n / 50))
        first = min(x[0] for x in (got["watch"], got["dead"]) if x is not None)
        assert 3.0 < first < 3.0 + n / 50 + 2.5, (n / 50, got)


@pytest.mark.parametrize("on, off", [(0.1, 1.2), (0.2, 1.2), (0.2, 0.4), (0.5, 0.3), (0.7, 1.2)])
@pytest.mark.parametrize("kw", [dict(encoder=False), dict(motor=False)])
def test_waits_over_and_over_do_not_hide_a_dead_wheel(kw, on, off):
    """What a dead wheel let the other roll is kept over the waits between its starts (Codex r1 P2-2: 0.2 s of driving,
    1.2 s of waiting rolled over 100 mm without it)."""
    asks = [0.06]
    wheels = [StickyWheel(0.045), StickyWheel(0.05, **kw)]

    def pulses(t, w, asks=asks):
        asks[0] = 0.06 if t % (on + off) < on else 0.0

    got = drive(asks, wheels, with_start=True, at=pulses, cap=0.06, seconds=20.0)
    assert got["dead"] is not None and got["dead"][1]["wheel"] == 1 and got["rolled"][0] < 0.065, got


@pytest.mark.parametrize("speed", [0.015, 0.06, 0.12])
@pytest.mark.parametrize("which", ["encoder", "motor", "both_encoders", "both_motors"])
@pytest.mark.parametrize("cap", CAPS)
def test_a_dead_wheel_or_encoder_is_still_a_fault(speed, which, cap):
    dead = {"encoder": 1, "motor": 1, "both_encoders": 2, "both_motors": 2}[which]
    kw = {"encoder": False} if "encoder" in which else {"motor": False}
    wheels = [StickyWheel(0.06, **kw), StickyWheel(0.06, **(kw if dead == 2 else {}))]
    got = drive(speed, wheels, with_start=True, cap=cap)
    assert got["dead"] is not None and got["dead"][0] < 2.0 and got["dead"][1]["wheel"] == 0, got
    assert got["dead"][1]["why"] in ("other_rolled", "board_stuck", "duty"), got


@pytest.mark.parametrize("waits", [False, True])
def test_an_encoder_that_dies_on_the_way_is_still_a_fault(waits):
    def dies(t, wheels):
        if t >= 3.0:
            wheels[1].encoder = False

    for speed in (0.03, 0.06, 0.12):
        got = drive(speed, [StickyWheel(0.05), StickyWheel(0.05)], with_start=True, at=dies, waits=waits,
                    cap=0.06 if speed <= 0.06 else 0.15)
        first = min(x[0] for x in (got["watch"], got["dead"]) if x is not None)
        assert 3.0 < first < 5.5, (speed, got["watch"], got["dead"])


# --- the tracker's own rules --------------------------------------------------------------------------------------------
def stand(ws, t0, seconds, target, duty=(0.0, 0.0), at=(0, 0), faults=0):
    out = []
    for k in range(int(round(seconds * 100))):
        out.append(ws.step(state(t0 + k / 100, *at, duty, faults), target))
    return next((x for x in out if x), None)


def creep(ws, mps, seconds, duty, *, sign=-1, moves=(True, True), rock_m=0.0):
    """Both wheels asked 0.01 m/s and rolling ``mps`` (one that does not move may rock); the first dead wheel."""
    out = []
    for k in range(int(round(seconds * 100))):
        at = [sign * mps * k / 100 if m else rock_m * (k // 10 % 2) for m in moves]
        out.append((k / 100, ws.step(state(1 + k / 100, *(counts(x / R) for x in at), duty), sign * 0.01)))
    return next(((t, x) for t, x in out if x), None)


@pytest.mark.parametrize("mps", [0.001, 0.0025, 0.005])
@pytest.mark.parametrize("duty", [(-0.63, 0.31), (-0.3, 0.1), (0.3, -0.16)])
def test_a_wheel_that_creeps_is_not_dead_whatever_its_duty(mps, duty):
    """The two wheels of one axle push against each other after a curve (the truck's survey of 2026-12-23: up to 0.28
    apart); a mock day's run was ended at 2.5 mm/s, 1.8 mm into the 2 mm of a start."""
    assert creep(start_(), mps, 3.0, duty) is None


@pytest.mark.parametrize("rock_m", [0.0, 0.0004])
def test_a_wheel_that_stands_beside_a_creeping_one_is_still_dead_by_its_duty(rock_m):
    t, dead = creep(start_(), 0.0025, 3.0, (-0.1, -0.3), moves=(True, False), rock_m=rock_m)
    assert (dead["wheel"], dead["why"]) == (1, "duty") and t < 1.0, (t, dead)


@pytest.mark.parametrize("waits", [False, True])
@pytest.mark.parametrize("left_mps, right_mps, asked", [
    (0.012, 0.00065, 0.09), (0.00065, 0.00065, 0.09), (0.0026, 0.0026, 0.06), (0.0040, 0.0040, 0.06),
    (0.0006, 0.0006, 0.04)])
def test_a_wheel_that_hardly_turns_for_what_is_asked_is_still_dead_by_its_duty(left_mps, right_mps, asked, waits):
    """Codex 2026-12-23: a few mm/s of 0.06-0.09 m/s is no creep of the truck's; found as before, waits or not."""
    ws, found, x = start_(), None, [0.0, 0.0]
    for k in range(300):
        x = [x[0] + left_mps / 100, x[1] + right_mps / 100]
        dead = ws.step(state(1 + k / 100, *(counts(v / R) for v in x), (0.1, 0.2)),
                       0.0 if waits and k % 10 >= 8 else asked)
        found = found or (dead and (k / 100, dead))
    assert found and found[0] < 1.0 and (found[1]["wheel"], found[1]["why"]) == (1, "duty"), found


def test_a_rock_that_drifts_back_is_no_way_gained():
    ws, found = start_(), None
    for k in range(300):
        dead = ws.step(state(1 + k / 100, -0.0025 * k / 100 / R / (2 * math.pi) * CPR,
                             (k // 10 % 2) * 140 + k // 20, (-0.1, -0.2)), -0.01)  # its rock ends a count back each time
        found = found or (dead and (k / 100, dead))
    assert found and found[0] < 1.0 and (found[1]["wheel"], found[1]["why"]) == (1, "duty"), found


@pytest.mark.parametrize("back", ["low_duty", "wait"])
def test_a_rock_driven_forth_and_let_back_is_no_way_gained_for_ever(back):
    """Codex 2026-12-23: 0.23 mm forth under a duty that counts, back under one that does not: it never gets on."""
    ws, found = start_(), None
    for k in range(1000):
        forth = k % 20 < 10
        n = 12 * (k % 20 + 1) if forth else 12 * (19 - k % 20)
        dead = ws.step(state(1 + k / 100, 0.0025 * k / 100 / R / (2 * math.pi) * CPR, n,
                             (0.1, 0.16 if forth else 0.14 if back == "low_duty" else 0.0)),
                       0.0 if back == "wait" and not forth else 0.01)
        found = found or (dead and (k / 100, dead))
    assert found and found[0] < 5.0 and (found[1]["wheel"], found[1]["why"]) == (1, "duty"), found


def test_a_long_stand_at_a_low_duty_does_not_count_against_the_creep_after_it():
    ws, x, out = start_(), 0.0, []
    for k in range(400):
        x += 0.0025 / 100 if k >= 200 else 0.0
        n = counts(x / R)
        out.append(ws.step(state(1 + k / 100, n, n, (0.2, 0.2) if k >= 200 else (0.09, 0.09)), 0.01))
    assert not any(out), next(o for o in out if o)


@pytest.mark.parametrize("then", [0.03, 0.06, 0.09])
def test_a_creep_asked_more_before_its_two_millimetres_goes_on(then):
    ws, x, out = start_(), 0.0, []
    for k in range(200):
        x += (0.0025 if k < 58 else min(then, 0.0025 + (k - 58) * 0.004)) / 100
        n = counts(x / R)
        out.append(ws.step(state(1 + k / 100, n, n, (0.2, 0.2)), 0.01 if k < 58 else then))
    assert not any(out), next(o for o in out if o)


@pytest.mark.parametrize("back_m", [0.0004, 0.0005, 0.001])
@pytest.mark.parametrize("mps", [0.0015, 0.0025])
def test_a_creep_cut_by_a_wait_that_rolls_it_back_goes_on(mps, back_m):
    ws, x, out = start_(), 0.0, []
    for k in range(400):
        t = k / 100
        going = t < 0.0015 / mps or t >= 0.0015 / mps + 1.2
        x += mps / 100 if going else -back_m / 120
        n = counts(x / R)
        out.append(ws.step(state(1 + t, n, n, (0.2, 0.2) if going else (0.0, 0.0)), 0.01 if going else 0.0))
    assert not any(out), next(o for o in out if o)


def test_a_wheel_the_board_calls_stuck_is_dead_at_once_and_only_while_it_has_not_turned():
    ws = start_()
    assert stand(ws, 0.0, 0.05, 0.06, faults=int(FaultFlag.ENCODER_STUCK_R))["wheel"] == 1
    ws = start_()
    got = [ws.step(state(k / 100, 100 * k, 100 * k, (0.12, 0.12), int(FaultFlag.ENCODER_STUCK_R) if k > 20 else 0), 0.06)
           for k in range(60)]
    assert not any(got) and ws.phase == RUNNING


def test_wheels_rolling_against_the_command_or_without_one_are_judged_while_starting():
    """Codex r1 P2-3: a start waits for wheels that do not turn yet, not for wheels turning the other way or with
    nothing asked."""
    ws = start_()
    ws.step(state(0.0, 0, 0), 0.06)
    assert ws.watch_waits()
    ws.step(state(0.01, 0, 0), 0.0)
    assert ws.starting and not ws.watch_waits()  # nothing asked: the wheel watch judges a wheel that rolls
    ws, found = start_(), None
    for k in range(100):
        back = -int(0.078 * k / 100 / (2 * math.pi * R) * CPR)
        found = found or ws.step(state(k / 100, back, back, (0.06, 0.06)), 0.06)
    assert found["why"] == "against" and found["s"] < 0.5
    ws, found, q = start_(), None, 0.0  # the one that turned first, then runs back while the other still stands
    for k in range(100):
        q += 0.0006 if k < 10 else -0.001
        found = found or ws.step(state(k / 100, int(q / (2 * math.pi * R) * CPR), 0, (0.06, 0.06)), 0.06)
    assert (found["wheel"], found["why"]) == (0, "against") and found["s"] < 0.5


def test_a_start_asked_and_never_made_ends_by_its_time():
    ws = start_()
    got = stand(ws, 0.0, 6.0, 0.06, duty=(0.05, 0.05))
    assert got["why"] == "time" and got["s"] == pytest.approx(5.0, abs=0.05)
    # the last millimetres' slow request is the stall windows' own: no limit by time, nothing held
    ws = start_()
    assert stand(ws, 0.0, 9.0, 0.02, duty=(0.05, 0.05)) is None and ws.starting and not ws.holds_stall()


def test_the_wheel_watch_and_the_stall_windows_wait_for_the_start_and_no_longer():
    ws, t = start_(), 0.0
    assert not ws.watch_waits() and not ws.holds_stall()  # nothing asked: a truck rolling by itself is judged
    for k in range(30):
        ws.step(state(k / 100, 0, 0, (0.06, 0.06)), 0.06)
    assert ws.watch_waits() and ws.holds_stall()
    t, c = 0.3, 0
    while not ws.take_done():
        t, c = t + 0.01, c + 300
        ws.step(state(t, c, c, (0.06, 0.06)), 0.06)
    assert ws.watch_waits() and not ws.holds_stall()
    for _ in range(51):
        t, c = t + 0.01, c + 300
        ws.step(state(t, c, c, (0.06, 0.06)), 0.06)
    assert not ws.watch_waits()


def test_the_speed_asked_from_a_stand():
    ws = start_()
    assert ws.command(0.015, left_m=1.0, cap_mps=0.15) == pytest.approx(0.09)
    assert ws.command(-0.015, left_m=1.0, cap_mps=0.15) == pytest.approx(-0.09)
    assert ws.command(0.12, left_m=1.0, cap_mps=0.15) == 0.12  # never less than asked
    assert ws.command(0.015, left_m=1.0, cap_mps=0.06) == pytest.approx(0.06)
    assert ws.command(0.015, left_m=1.0, cap_mps=0.0) == 0.015  # the permission's own zero is the caller's
    assert ws.command(0.0, left_m=1.0, cap_mps=0.15) == 0.0
    assert ws.command(0.015, left_m=None, cap_mps=0.15) == 0.015
    near = ws.command(0.01, left_m=0.01, cap_mps=0.15)
    assert 0.01 < near < 0.06 and near ** 2 / 0.6 < 0.01  # stops inside what is left
    assert ws.command(0.007, left_m=0.004, cap_mps=0.15) == 0.007


def test_both_turning_the_missions_speed_goes_out_again():
    ws, c = start_(), 0
    for k in range(100):
        c += 300
        ws.step(state(k / 100, c, c, (0.06, 0.06)), 0.06)
    assert ws.phase == RUNNING and ws.command(0.015, left_m=1.0, cap_mps=0.15) == 0.015
    assert ws.command(-0.015, left_m=1.0, cap_mps=0.15) == pytest.approx(-0.09)  # the other way is a new start
    for k in range(100, 130):  # asked nothing and standing: the next one is a start again
        ws.step(state(k / 100, c, c), 0.0)
    assert ws.phase == IDLE and ws.command(0.015, left_m=1.0, cap_mps=0.15) == pytest.approx(0.09)


def test_another_boot_or_a_disarm_starts_over():
    ws = start_()
    stand(ws, 0.0, 0.5, 0.06, duty=(0.06, 0.06))
    assert ws.phase == STARTING
    ws.step(state(0.01, 9_000_000, -5, boot=2), 0.0)
    assert ws.phase == IDLE and ws._pos == [0.0, 0.0]  # noqa: SLF001 -- a count jump of a new boot is no roll
    stand(ws, 0.02, 0.5, 0.06, at=(9_000_000, -5))
    ws.reset()
    assert ws.phase == IDLE and not ws.watch_waits()


@pytest.mark.parametrize("speed", (8.7e-18, -1.7e-18, 0.0))
def test_a_slews_residual_is_no_request_to_start(speed):
    """The tick a leg ends: 0.06 m/s down at 0.3 m/s^2 leaves 8.7e-18, and the next leg is 1 m long."""
    start = WheelStart(wheel_radius_m=(0.0635, 0.0635), counts_per_rev=(4096, 4096))
    assert start.command(speed, left_m=1.0, cap_mps=0.15) == speed
    assert start.command(0.003, left_m=1.0, cap_mps=0.15) == pytest.approx(0.09)  # the first tick of a real one
