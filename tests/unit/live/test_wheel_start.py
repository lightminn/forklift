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
def drive(speed, wheels, *, with_start, seconds=8.0, raised=True, waits=False, cap=0.15, at=None):
    """The truck asked ``speed`` from a stand: the watch's trip and the dead wheel's detail with their times, the wheels'
    top speed, the starts. A tick is 20 ms, a STATE 10 ms, a DRIVE acts a tick later. ``waits``: a zero frame every
    fifth tick (a snapshot wait); ``at(t, wheels)``: changes them on the way."""
    ws, watch = start_(), SafetyWatch(WATCH, wheel_radius_m=(R, R))
    out = {"watch": None, "dead": None, "top": 0.0, "starts": [], "moved": None}
    asked = nxt = 0.0
    for ms in range(int(seconds * 1000)):
        t = ms / 1000
        if at is not None:
            at(t, wheels)
        if ms % 20 == 0:
            asked = nxt
            nxt = 0.0 if waits and ms % 100 == 80 else speed
            if with_start and raised:
                nxt = ws.command(nxt, left_m=2.0, cap_mps=cap)
        for w in wheels:
            w.step(asked / R)
        out["top"] = max(out["top"], *(abs(w.rate) * R for w in wheels))
        if ms % 10 == 9:
            faults = (int(FaultFlag.ENCODER_STUCK_L) if wheels[0].open_loop else 0) \
                | (int(FaultFlag.ENCODER_STUCK_R) if wheels[1].open_loop else 0)
            dead = ws.step(state(t, *(counts(w.read) for w in wheels), [w.duty for w in wheels], faults), asked)
            if with_start and dead is not None and out["dead"] is None:
                out["dead"] = (t, dead)
            out["starts"] += ws.take_done()
            skip = frozenset({"watch_wheel"}) if with_start and ws.watch_waits() else frozenset()
            res = watch.step(t, armed=True, fresh=True, new_state=True, wheel_targets_rad_s=(asked / R, asked / R),
                             wheel_rates_rad_s=[w.measured for w in wheels], skip=skip)
            if res.trip and out["watch"] is None:
                out["watch"] = (t, res.trip)
            if out["moved"] is None and all(abs(w.read) * R > 0.002 for w in wheels):
                out["moved"] = t
    out["ws"] = ws
    return out


NORMAL = [(0.045, 0.045), (0.045, 0.065), (0.06, 0.076), (0.076, 0.076), (0.08, 0.10), (0.10, 0.10)]


@pytest.mark.parametrize("breaks", NORMAL)
@pytest.mark.parametrize("speed", [0.015, 0.03, 0.06, 0.12, -0.06])
def test_a_normal_start_is_no_fault(speed, breaks):
    got = drive(speed, [StickyWheel(b) for b in breaks], with_start=True, cap=0.06 if abs(speed) <= 0.06 else 0.15)
    assert got["watch"] is None and got["dead"] is None and got["starts"], got
    assert got["moved"] < 1.1, got  # crept speeds too: they are asked at the start's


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


@pytest.mark.parametrize("speed", [0.015, 0.06, 0.12])
@pytest.mark.parametrize("which", ["encoder", "motor", "both_encoders", "both_motors"])
def test_a_dead_wheel_or_encoder_is_still_a_fault(speed, which):
    dead = {"encoder": 1, "motor": 1, "both_encoders": 2, "both_motors": 2}[which]
    kw = {"encoder": False} if "encoder" in which else {"motor": False}
    wheels = [StickyWheel(0.06, **kw), StickyWheel(0.06, **(kw if dead == 2 else {}))]
    got = drive(speed, wheels, with_start=True, cap=0.06 if speed <= 0.06 else 0.15)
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


def test_a_wheel_the_board_calls_stuck_is_dead_at_once_and_only_while_it_has_not_turned():
    ws = start_()
    assert stand(ws, 0.0, 0.05, 0.06, faults=int(FaultFlag.ENCODER_STUCK_R))["wheel"] == 1
    ws = start_()
    got = [ws.step(state(k / 100, 100 * k, 100 * k, (0.12, 0.12), int(FaultFlag.ENCODER_STUCK_R) if k > 20 else 0), 0.06)
           for k in range(60)]
    assert not any(got) and ws.phase == RUNNING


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
