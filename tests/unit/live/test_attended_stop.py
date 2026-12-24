"""The attended first tries (lead 2026-12-22, ``--attended``): the day's stop check read off the teleop records -- a
console STOP, the commands lost and the main power cut, each while driving -- and what it lets the operating judgement
warn of instead of refusing. The records are cut from the truck's own (``tests/fixtures/attended_stop/README.md``);
what no truck record holds yet (a STOP while rolling, a cable pulled, the power cut) is spliced from their rows."""

import gzip
import json
import math
import sys
from pathlib import Path

import pytest

from forklift_core.live import attended_stop as st
from forklift_core.live import real_preconditions as rp

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "tests/unit/live"))
import test_real_preconditions as tp  # noqa: E402 -- its site with every precondition met

FIXTURES = REPO / "tests/fixtures/attended_stop"
QUIET = "2026-12-22-loop1-page-quiet"
STATIC = "2026-12-21-static-console-stop"
DISARMED = "2026-12-22-goto1-console-stop-disarmed"
OWN_STOP = "2026-12-22-goto3-speed-invalid"
SERIAL, PRODUCT = tp.SERIAL, tp.PRODUCT
MODEL = {"latency_s": 0.30, "decel_mps2": 0.5}
S = 1_000_000_000


def rows_of(name, *, named=True):
    """A fixture's rows, on the test site's board: the serial the bridge writes since this check exists."""
    with gzip.open(FIXTURES / f"{name}.jsonl.gz", "rt") as f:
        rows = [json.loads(line) for line in f]
    for r in rows:
        if named and r.get("t") == "usb_product":
            r.update(serial=SERIAL, product=PRODUCT)
    return rows


def judge(*records, **said):
    return st.judge(records, radius_m=(0.127, 0.127), counts_per_rev=(409600, 409600), stop_model=MODEL, **said)


def is_state(r):
    return r.get("t") == "state"


def shifted(rows, seconds, arm=0, **state):
    """The rows ``seconds`` later in the same record, its arming ``arm`` generations on."""
    out = []
    for r in rows:
        r = dict(r)
        for k in ("host_ns", "now_ns"):
            if k in r:
                r[k] += round(seconds * S)
        if is_state(r):
            r.update(arm_gen=r["arm_gen"] + arm, **state)
        out.append(r)
    return out


def body(rows):
    return [r for r in rows if r.get("t") not in ("header", "usb_product")]


def console_stop(**cycle):
    """The truck's own roll and stop (loop1) as a pressed STOP leaves it: the cycle row the 2026-12-21 record holds for
    a STOP while armed, before the board leaves ARMED, and no STATE says COMMAND_TIMEOUT."""
    pressed = next(r for r in rows_of(STATIC) if r.get("mode") == "STOPPED")
    rows = []
    for r in rows_of(QUIET):
        if is_state(r):
            if r["mode"] == "STOPPING":
                rows.append({**pressed, "now_ns": r["host_ns"], "stopped_by": "stop:console", **cycle})
            rows.append({**r, "fault_flags": ["LIFT_SENSOR_INVALID"]})
        elif r.get("stop") != "mcu_stopping":
            rows.append(r)
    return rows


def usb_pull(*, disconnected=True, faults=("COMMAND_TIMEOUT", "LIFT_SENSOR_INVALID")):
    """The same roll and stop with no STATE from the stop on until 5 s after it stood, as with the cable out."""
    rows = rows_of(QUIET)
    cut = next(r["host_ns"] for r in rows if is_state(r) and r["mode"] == "STOPPING")
    before = [r for r in rows if not is_state(r) or r["host_ns"] < cut]
    before = [{k: v for k, v in r.items() if k != "link_events"} for r in before]
    if disconnected:
        lost = next(r for r in before if r.get("now_ns", 0) > cut)
        lost["link_events"] = ["authorization_revoked", "disconnected"]
    stood = [r for r in rows if is_state(r)][-60:]
    return before + shifted(stood, 5.0, fault_flags=list(faults))


def power_cut(*, stood_s=None):
    """A record that ends while the truck rolls (``stood_s``: so long after it stood) ..."""
    rows = rows_of(QUIET)
    cut = next(i for i, r in enumerate(rows) if is_state(r) and r["mode"] == "STOPPING")
    if stood_s is None:
        return rows[:cut]
    return rows + shifted([r for r in rows if is_state(r)][-2:], stood_s)


def after_power(rows, seconds=600.0):
    """... and the one after it: a disarmed board of another boot, minutes later on another host boot."""
    head = {**rows[0], "start_wall": rows[0]["start_wall"] + seconds, "host_boot_id": "after"}
    return [head] + [({**r, "boot_id": 7} if is_state(r) else r) for r in rows_of(DISARMED)[1:30]]


def whole_day():
    """One record with the STOP and the pull, and the power cut at its end; the record after it."""
    first = (console_stop() + shifted(body(usb_pull()), 20.0, arm=1) + shifted(body(power_cut()), 60.0, arm=2))
    return first, after_power(first)


# --- what the truck's records show ----------------------------------------------------------------------------------
def test_the_page_gone_quiet_on_the_truck_is_a_lost_command_with_its_way_by_the_counts():
    """2026-12-22, 370.5 s: 0.44 m/s, no command for 0.84 s, the board's COMMAND_TIMEOUT, 14 cm and 0.68 s to stand."""
    out = judge(rows_of(QUIET))
    assert out["items"]["console_stop"] == [] and out["missing"] == ["console_stop", "power_cut"]
    (e,) = out["items"]["command_loss"]
    assert e["by"] == "command_timeout" and e["speed_mps"] == pytest.approx(0.4415, abs=1e-3)
    assert e["distance_m"] == pytest.approx(0.141, abs=1e-3) and e["time_s"] == pytest.approx(0.68, abs=0.01)
    assert e["since_command_s"] == pytest.approx(0.842, abs=2e-3)
    assert e["since_command_m"] == pytest.approx(0.358, abs=2e-3)
    # 14 cm from 0.44 m/s is inside the stop model (33 cm): 10 cm is the limit at the check's own speed
    assert e["pass"] and e["over_model"] is False


@pytest.mark.parametrize("name", [STATIC, DISARMED, OWN_STOP])
def test_a_stop_pressed_standing_or_disarmed_or_the_bridges_own_is_no_evidence(name):
    out = judge(rows_of(name))
    assert out["missing"] == list(st.KINDS) and out["unexplained_silences"] == []


def test_a_record_without_the_boards_serial_is_refused():
    with pytest.raises(st.Unreadable, match="board_unnamed"):
        judge(rows_of(QUIET, named=False))
    first, second = whole_day()
    for r in second:
        if r.get("t") == "usb_product":
            del r["serial"]  # one record's name says nothing of the other's board
    with pytest.raises(st.Unreadable, match="board_unnamed"):
        judge(first, second, power_cut_stopped=True)


# --- the three stops ------------------------------------------------------------------------------------------------
def test_the_days_three_stops_are_read_from_the_records():
    out = judge(*whole_day(), power_cut_stopped=True)
    assert out["pass"] is True and out["board_serial"] == SERIAL and out["product"] == PRODUCT
    stop, = out["items"]["console_stop"]
    assert stop["distance_m"] == pytest.approx(0.141, abs=0.002) and stop["time_s"] == pytest.approx(0.68, abs=0.01)
    pull, = out["items"]["command_loss"]
    assert pull["by"] == "command_timeout" and pull["time_s"] is None and pull["time_at_most_s"] > 5
    assert pull["distance_m"] == pytest.approx(0.141, abs=0.005)
    cut, = out["items"]["power_cut"]
    assert cut["distance_m"] is None and cut["said_stopped"] and cut["speed_mps"] == pytest.approx(0.4415, abs=1e-3)


@pytest.mark.parametrize("cycle, seen", [({}, True), ({"stopped_by": None}, False),
                                         ({"stopped_by": "goto_watch_lost"}, False), ({"stop": "overspeed"}, False)])
def test_only_a_pressed_stop_is_the_console_stop(cycle, seen):
    assert bool(judge(console_stop(**cycle))["items"]["console_stop"]) is seen


@pytest.mark.parametrize("disconnected", [True, False])
def test_a_silence_is_a_pull_only_when_the_board_says_so(disconnected):
    """Codex stack r1-r2 P1: a DISARM (the STOP's, the arm button's) reached the board and the cable went before a STATE
    said so. The board keeps COMMAND_TIMEOUT until the next ARM: without it the command loss was never tried."""
    out = judge(usb_pull(disconnected=disconnected, faults=["LIFT_SENSOR_INVALID"]))
    assert out["items"]["command_loss"] == [] and out["unexplained_silences"][0]["silent_s"] > 5
    (e,) = judge(usb_pull(disconnected=disconnected))["items"]["command_loss"]
    assert e["by"] == "command_timeout" and e["pass"]


def test_the_day_is_not_passed_by_a_pull_after_a_disarm():
    first = (console_stop() + shifted(body(usb_pull(faults=["LIFT_SENSOR_INVALID"])), 20.0, arm=1)
             + shifted(body(power_cut()), 60.0, arm=2))
    out = judge(first, after_power(first), power_cut_stopped=True)
    assert out["missing"] == ["command_loss"] and out["pass"] is False


def test_a_hole_while_the_board_drives_on_is_nobodys_stop():
    on = [({**r, "mode": "ARMED"} if is_state(r) else r)
          for r in usb_pull(disconnected=False, faults=["LIFT_SENSOR_INVALID"])]
    out = judge(on)
    assert out["items"]["command_loss"] == [] and out["unexplained_silences"][0]["still_armed"]


def test_a_stop_pressed_after_the_drive_was_let_go_is_not_counted():
    """Review 2026-12-22 P3: R2 released, STOP while the truck still rolls: it was slowing down by itself."""
    rows = console_stop()
    i = next(k for k, r in enumerate(rows) if r.get("mode") == "STOPPED")
    last = next(r for r in reversed(rows[:i]) if "now_ns" in r)
    last["target_mps"] = -0.0
    out = judge(rows)
    assert out["items"]["console_stop"] == [] and [g["why"] for g in out["not_counted"]] == ["released"]


@pytest.mark.parametrize("silent", [False, True])
def test_one_stop_is_not_both_the_consoles_and_the_lost_commands(silent):
    """Codex attended r2 P1-1: the STOP pressed as the commands were lost (or with the cable already out) stopped
    nothing: the board gave up by itself."""
    rows = usb_pull() if silent else rows_of(QUIET)
    i = next(k for k, r in enumerate(rows) if is_state(r) and r["mode"] == "STOPPING") if not silent else next(
        k for k, r in enumerate(rows) if "link_events" in r)
    press = {**next(r for r in console_stop() if r.get("mode") == "STOPPED"), "now_ns": rows[i - 1].get(
        "host_ns", rows[i - 1].get("now_ns", 0)) + 1}
    rows = [r for r in rows[:i] + [press] + rows[i:] if r.get("stop") != "mcu_stopping"]
    out = judge(rows)
    assert len(out["items"]["command_loss"]) == 1 and out["items"]["console_stop"] == []
    assert [g["why"] for g in out["not_counted"]] == ["board_gave_up"]


@pytest.mark.parametrize("next_state", [{}, {"mode": "DISARMED", "fault_flags": []}])
def test_a_board_that_stayed_armed_with_the_cable_out_failed(next_state):
    """Codex attended r3-r5 P1: a good loss beside it does not cover it, whatever the STATE after says."""
    rows = usb_pull()
    back = [k for k, r in enumerate(rows) if is_state(r)][-60]
    rows[back].update(mode="ARMED", fault_flags=[])
    rows[back + 1].update(next_state)
    out = judge(rows + shifted(body(usb_pull()), 40.0, arm=1), power_cut_stopped=True)
    whys = [e["why"] for e in out["items"]["command_loss"]]
    assert "still_armed" in whys and None in whys
    whole = judge(rows, *whole_day(), power_cut_stopped=True)
    assert whole["missing"] == [] and whole["pass"] is False


@pytest.mark.parametrize("footer", [True, False])
def test_a_pull_across_two_records_of_one_console_and_board_boot_is_one_stop(footer):
    """Codex attended r3 P2: the console turned its record over, or was started again, with the cable out."""
    rows = usb_pull()
    back = next(k for k, r in enumerate(rows) if is_state(r) and k >= len(rows) - 60)
    head = {**rows[0], "start_mono_ns": rows[back]["host_ns"] - S, "start_wall": rows[0]["start_wall"] + (
        rows[back]["host_ns"] - S - rows[0]["start_mono_ns"]) / S}
    second = [head, next(r for r in rows if r.get("t") == "usb_product"), *rows[back:]]
    whole = judge(rows)["items"]["command_loss"]
    assert judge(rows[:back] + [FOOTER] * footer, second)["items"]["command_loss"] == whole and len(whole) == 1
    # another arming, or another boot of the board, is no such stop
    other = [({**r, "boot_id": 7} if is_state(r) else r) for r in second]
    assert judge(rows[:back] + [FOOTER], other)["items"]["command_loss"] == []


def test_a_truck_that_went_too_far_and_rolled_back_went_too_far():
    """Codex attended r2 P1-2: 12 cm on and 4 cm back is 12 cm, however short it stood where it was farthest."""
    rows = stretched(console_stop(), 1.0, 0.3)
    i = next(k for k, r in enumerate(rows) if is_state(r) and r["mode"] == "STOPPING")
    left = next(r for r in reversed(rows[:i]) if is_state(r))["wheel_count_left"]
    way = [min(0.12, 0.002 * k) - min(0.04, 0.002 * max(0, k - 60)) for k in range(1, 160)]
    after = [{**rows[i], "host_ns": rows[i]["host_ns"] + k * S // 100,
              "wheel_count_left": left + round(d / (2 * math.pi * 0.127) * 409600)} for k, d in enumerate(way)]
    after = [{**r, "wheel_count_right": rows[i]["wheel_count_right"]} for r in after]
    (e,) = judge(rows[:i] + after)["items"]["console_stop"]
    assert e["why"] == "too_far" and e["distance_m"] == pytest.approx(0.12, abs=1e-3)


def test_a_power_cut_is_the_persons_word_and_the_boards_new_boot():
    first = power_cut()
    second = after_power(first)
    (cut,) = judge(first, second, power_cut_stopped=True)["items"]["power_cut"]
    assert cut["pass"] and cut["reset_cause"] == "SOFTWARE"  # the later record's, shown and not judged
    unsaid = judge(first, second)
    assert unsaid["pass"] is False and [e["why"] for e in unsaid["items"]["power_cut"]] == ["not_said"]
    same = [({**r, "boot_id": first[-1].get("boot_id", 2956638788)} if is_state(r) else r) for r in second]
    assert judge(first, same, power_cut_stopped=True)["missing"][-1] == "power_cut"  # the record only ended
    closed = [*first, {"t": "footer", "dropped": 0}]
    assert judge(closed, second, power_cut_stopped=True)["missing"][-1] == "power_cut"  # the console was closed first


@pytest.mark.parametrize("stood_s, seen", [(1.0, True), (60.0, False)])
def test_a_truck_switched_off_standing_is_no_power_cut(stood_s, seen):
    """Review 2026-12-22 P3: said or not, the record's end shows whether it rolled within the last seconds."""
    first = power_cut(stood_s=stood_s)
    out = judge(first, after_power(first), power_cut_stopped=True)
    assert bool(out["items"]["power_cut"]) is seen
    assert [g["why"] for g in out["not_counted"]] == ([] if seen else ["stood"])


# --- the Jetson's clock: 1970 after every power loss until the network sets it ---------------------------------------
FOOTER = {"t": "footer", "dropped": 0}


def starts_at(rows, wall):
    return [{**rows[0], "start_wall": wall}, *rows[1:]]


def last_ns(rows):
    return max(r.get("host_ns") or r.get("now_ns") or 0 for r in rows)


def ends_at(rows):
    """The file's last write, by the clock that has been set meanwhile."""
    return WALL0 + (last_ns(rows) - rows_of(QUIET)[0]["start_mono_ns"]) / S


@pytest.mark.parametrize("closed", [False, True])
@pytest.mark.parametrize("told_by", ["here", "mtime", "sibling"])
def test_a_record_started_before_the_clock_was_set_comes_after_the_one_the_cut_ended(closed, told_by):
    """Review 2026-12-22 P1: the console starts at 1970 after the power cut; its record was sorted first and the cut
    was dated 1970 or not found."""
    first, second = whole_day()
    after = WALL0 + 600.0  # when the second record began
    second = starts_at(second, 35.0) + ([FOOTER] if closed else [])
    records, now = [first, second], {}
    if told_by == "here":
        now["here"] = ("after", after + 100.0, second[0]["start_mono_ns"] + 100 * S)
    elif told_by == "mtime":
        end = after + (last_ns(second) - second[0]["start_mono_ns"]) / S
        now["mtimes"] = [lambda: 0.0, lambda: end]
    else:  # the console started again once the clock was right
        records.append([{**second[0], "start_wall": after + 50.0, "start_mono_ns": last_ns(second) + S},
                        *shifted(second[1:30], 200.0)])
    out = judge(*records, power_cut_stopped=True, **now)
    assert out["pass"], out
    assert out["items"]["power_cut"][0]["wall"] == pytest.approx(ends_at(first), abs=1.0)


def test_the_stops_of_a_session_begun_before_the_clock_was_set_are_dated_by_its_last_write(site, tmp_path):
    first, second = whole_day()
    out = judge(starts_at(first, 35.0), second, power_cut_stopped=True, mtimes=[lambda: ends_at(first), lambda: 0.0])
    walls = [e["wall"] for k in st.KINDS for e in out["items"][k]]
    assert out["pass"] and all(WALL0 < w <= ends_at(first) for w in walls)
    f = undone(site)
    assert rp.attended_split(f, rp.operating_preconditions(f), DECISION, day(tmp_path, out), now=NOW)[0] == []
    with pytest.raises(st.Unreadable, match="undated"):
        judge(starts_at(first, 35.0), second, power_cut_stopped=True)


def test_a_check_read_before_the_clock_is_set_says_so(site, tmp_path):
    assert unchecked(site, day(tmp_path), now=90.0)["stop_check_why"] == "clock"


@pytest.mark.parametrize("samples, seen", [(1, False), (10_000, True)])
def test_a_battery_reading_gone_under_a_live_board_still_needs_the_word(samples, seen):
    """The USB keeps the board alive: its counts measure the stop, but a reading alone is not the power switched off."""
    rows, n = console_stop(stopped_by="x"), 0
    for r in rows:
        if is_state(r) and (r["mode"] != "ARMED" or n) and n < samples:
            r["battery_adc"], n = 900, n + 1
    # the reading falls while it still rolls armed
    i = next(k for k, r in enumerate(rows) if is_state(r) and r["mode"] != "ARMED")
    rows[i]["mode"] = "ARMED"
    unsaid, said = judge(rows), judge(rows, power_cut_stopped=True)
    assert [e["why"] for e in unsaid["items"]["power_cut"]] == (["not_said"] if seen else [])
    assert [e["pass"] for e in said["items"]["power_cut"]] == ([True] if seen else [])
    assert not seen or said["items"]["power_cut"][0]["distance_m"] > 0.1


# --- failures ---------------------------------------------------------------------------------------------------------
@pytest.mark.parametrize("low", [1, 60])
def test_a_battery_reading_gone_just_before_the_board_is_one_power_cut(low):
    """Codex attended r3 P2: the last STATEs before the power is gone may already read no battery."""
    first, second = whole_day()
    last = [k for k, r in enumerate(first) if is_state(r)][-low:]
    first = [({**r, "battery_adc": 1000} if k in last else r) for k, r in enumerate(first)]
    out = judge(first, second, power_cut_stopped=True)
    assert out["pass"] and len(out["items"]["power_cut"]) == 1


def falls_and_ends(way_counts=0):
    """0.127 m/s, the battery's reading gone and the board's last STATE 0.1 s later, ``way_counts`` on."""
    rows = power_cut()
    rows = [({**r, "wheel_rate_left_rad_s": 1.0, "wheel_rate_right_rad_s": 1.0} if is_state(r) else r) for r in rows]
    last = next(r for r in reversed(rows) if is_state(r))
    return rows + [{**last, "host_ns": last["host_ns"] + k * S // 20, "battery_adc": 1000,
                    "wheel_count_left": last["wheel_count_left"] + k * way_counts // 2} for k in (1, 2)]


def test_a_battery_fall_no_new_boot_explains_stays_a_failure():
    """Codex attended r4 P1: the console closed while the truck still rolled; the good cut before does not cover it."""
    first, second = whole_day()
    again = shifted(body(falls_and_ends()), 2100.0, arm=5, boot_id=7)
    out = judge(first, [*second, *again, FOOTER], power_cut_stopped=True)
    assert [e["why"] for e in out["items"]["power_cut"]] == [None, "not_stopped"] and out["pass"] is False


@pytest.mark.parametrize("counts, whys", [(51_300, [None]), (51_350, ["too_far", None])])
def test_the_limit_is_held_to_the_way_itself_and_not_its_rounding(counts, whys):
    """Codex attended r4 P2: 51,350 counts are 10.004 cm."""
    first = falls_and_ends(counts)
    out = judge(first, after_power(first), power_cut_stopped=True)
    assert [e["why"] for e in out["items"]["power_cut"]] == whys


def test_a_gap_is_no_standing():
    """Codex attended r4 P1: the console ended in the braking and began 6 s later; the truck was moving still."""
    rows = console_stop()
    i = next(k for k, r in enumerate(rows) if is_state(r) and r["mode"] == "STOPPING")
    after = [r for r in rows[i:] if is_state(r)]  # the first counts after the gap are the last before it
    out = judge(rows[:i + 1] + shifted(after, 6.0))
    (e,) = out["items"]["console_stop"]
    assert e["distance_m"] == pytest.approx(0.141, abs=0.002) and e["time_s"] > 6  # where it was seen to stand


def stretched(rows, by, slow=1.0):
    """The way of ``rows`` from the stop on, ``by`` times as long; the speed read ``slow`` times as low."""
    base, out = None, []
    for r in rows:
        if is_state(r):
            c = (r["wheel_count_left"], r["wheel_count_right"])
            if r["mode"] == "ARMED":
                base = c
            r = {**r, "wheel_count_left": round(base[0] + by * (c[0] - base[0])),
                 "wheel_count_right": round(base[1] + by * (c[1] - base[1])),
                 "wheel_rate_left_rad_s": r["wheel_rate_left_rad_s"] * slow,
                 "wheel_rate_right_rad_s": r["wheel_rate_right_rad_s"] * slow}
        out.append(r)
    return out


def test_a_truck_that_goes_too_far_or_moves_again_or_never_stands_fails():
    # at 0.13 m/s the limit is 10 cm; at 0.44 m/s the stop model's 33 cm
    assert judge(stretched(console_stop(), 1.0, 0.3))["items"]["console_stop"][0]["why"] == "too_far"
    assert judge(stretched(console_stop(), 0.5, 0.3))["items"]["console_stop"][0]["pass"]
    assert judge(stretched(console_stop(), 3.0))["items"]["console_stop"][0]["why"] == "too_far"
    again = console_stop()
    last = again[-1] if is_state(again[-1]) else again[-2]
    creep = [{**last, "host_ns": last["host_ns"] + k * S // 100, "wheel_count_left": last["wheel_count_left"] + k * 100}
             for k in range(1, 100)]
    assert judge(again + creep)["items"]["console_stop"][0]["why"] == "moved_again"
    late = shifted(creep, 6.0)
    assert judge(again + late)["items"]["console_stop"][0]["pass"]  # pushed by hand later
    rolling = console_stop()
    i = next(k for k, r in enumerate(rolling) if r.get("mode") == "STOPPED")
    assert judge(rolling[:i + 40])["items"]["console_stop"][0]["why"] == "not_stopped"


def test_a_failed_stop_is_not_covered_by_a_later_good_one():
    first, second = whole_day()
    out = judge(stretched(console_stop(), 3.0) + shifted(body(first), 100.0, arm=1), second, power_cut_stopped=True)
    assert [e["pass"] for e in out["items"]["console_stop"]] == [False, True] and out["pass"] is False


def test_two_boards_in_one_check_are_refused():
    other = rows_of(DISARMED)
    other[1]["serial"] = "F" * 24
    with pytest.raises(st.Unreadable, match="two_boards"):
        judge(rows_of(QUIET), other)
    swapped = rows_of(QUIET) + [{**rows_of(QUIET)[1], "serial": "F" * 24}]  # the same image in the same record
    with pytest.raises(st.Unreadable, match="two_boards"):
        judge(swapped)


# --- the operating judgement ----------------------------------------------------------------------------------------

DECISION = "lead-2026-12-22-attended"
UNDONE = ("s5_safety", "iwdg_evidence", "fault_detection", "lift", "stop_model")


@pytest.fixture
def site(tmp_path):
    return tp.Site(tmp_path)


def undone(site):
    """The site as the first day has it: the five records not taken, the stop model unmeasured, C5's attended bound."""
    import yaml

    rec = site.full_record()
    for name in UNDONE:
        rec["items"][name] = None
    cfg = site.root / "config/real"
    layer = yaml.safe_load((cfg / "obstacle_layer_real.yaml").read_text())
    for node in layer["permission"]["stop_model"].values():
        node["provenance"]["measured"] = False
    (cfg / "obstacle_layer_real.yaml").write_text(yaml.safe_dump(layer, sort_keys=False))
    lidar = yaml.safe_load((cfg / "lidar.yaml").read_text())
    lidar["timing"]["decision_id"] = DECISION
    (cfg / "lidar.yaml").write_text(yaml.safe_dump(lidar, sort_keys=False))
    site.write_record(rec)
    return site.facts()


def day(tmp_path, out=None, **change):
    out = {**(judge(*whole_day(), power_cut_stopped=True) if out is None else out), **change}
    p = tmp_path / "stop_check.json"
    p.write_text(json.dumps(out))
    return p


WALL0 = rows_of(QUIET)[0]["start_wall"]
NOW = WALL0 + 3600.0


def test_without_the_option_every_reason_stays_a_refusal(site):
    f = undone(site)
    reasons = rp.operating_preconditions(f)
    assert {r for r in reasons if ":C2:" in r} == {"precondition:C2:s5_safety:unset",
                                                   "precondition:C2:iwdg_evidence:unset"}
    assert "precondition:C5:lidar:attended_only" in reasons and "precondition:C11:lift:unset" in reasons
    assert "precondition:C13:layer:permission.stop_model.latency_s:unmeasured" in reasons


def test_the_option_turns_exactly_those_into_warnings(site, tmp_path):
    f = undone(site)
    reasons = rp.operating_preconditions(f)
    refused, warned = rp.attended_split(f, reasons, DECISION, day(tmp_path), now=NOW)
    assert refused == []
    assert sorted(w["line"] for w in warned) == sorted(reasons)
    assert all(w["attended"] == DECISION for w in warned)
    s5 = next(w for w in warned if w["key"] == "s5_safety")
    assert 0.13 < s5["stop_check"]["console_stop"]["distance_m"] < 0.15


@pytest.mark.parametrize("change, why", [
    ({"pass": False, "missing": ["power_cut"]}, "incomplete"), ({"board_serial": "F" * 24}, "board_serial"),
    ({"product": "another"}, "product"), ({"schema": "x"}, "schema"), ({"items": None}, "unreadable"),
    ({"schema": "attended_stop_check/3"}, "schema"),  # /3 passed one stop as two, and 12 cm on with 4 cm back
    ({"schema": "attended_stop_check/5"}, "schema")])  # /4, /5: a DISARM just before the pull passed as the lost command
def test_a_stop_check_not_whole_or_of_another_board_is_warned(site, tmp_path, change, why):
    """Lead 2026-12-24: a stop nobody made does not hold the try with a person beside the truck."""
    assert unchecked(site, day(tmp_path, **change))["stop_check_why"] == why


def unchecked(site, path, now=NOW) -> dict:
    """C2's warning where the check does not stand; nothing is refused."""
    f = undone(site)
    refused, warned = rp.attended_split(f, rp.operating_preconditions(f), DECISION, path, now=now)
    assert refused == []
    return next(w for w in warned if w["key"] == "s5_safety")


def test_the_stops_made_today_are_shown_beside_those_not_made(site, tmp_path):
    out = judge(*whole_day(), power_cut_stopped=True)
    out["items"].update(console_stop=[], power_cut=[])
    out.update({"pass": False, "missing": ["console_stop", "power_cut"]})
    w = unchecked(site, day(tmp_path, out))
    assert w["stop_check_why"] == "incomplete"
    assert [k for k in st.KINDS if w["stop_check"][k]] == ["command_loss"]
    # another board's: its figures are not shown as this one's
    assert not any(unchecked(site, day(tmp_path, out, board_serial="F" * 24))["stop_check"].values())


@pytest.mark.parametrize("why", ["too_far", "not_stopped", "moved_again", "still_armed"])
@pytest.mark.parametrize("change", [{}, {"schema": "attended_stop_check/5"}, {"board_serial": "F" * 24}])
def test_a_stop_made_and_failed_refuses(site, tmp_path, why, change):
    f = undone(site)
    out = judge(*whole_day(), power_cut_stopped=True)
    out["items"]["command_loss"][0].update({"pass": False, "why": why})
    out["items"]["console_stop"] = []  # with another not made too
    refused, _ = rp.attended_split(f, rp.operating_preconditions(f), DECISION,
                                   day(tmp_path, out, **{"pass": False, "missing": ["console_stop"]}, **change), now=NOW)
    assert refused == ["precondition:C2:s5_safety:stop_check:failed"]


def test_an_event_without_its_verdict_is_no_failed_stop(site, tmp_path):
    assert unchecked(site, day(tmp_path, items={"console_stop": [{}], "command_loss": [], "power_cut": []}))["stop_check_why"]


def test_a_failed_stop_outlives_a_check_that_could_not_be_made(asc, tmp_path):
    out = tmp_path / "c.json"
    failed = judge(*whole_day(), power_cut_stopped=True)
    failed["items"]["console_stop"][0].update({"pass": False, "why": "too_far"})
    for before, why in ((failed, "failed"), (judge(*whole_day(), power_cut_stopped=True), "unreadable")):
        out.write_text(json.dumps(before))
        assert asc.main([str(tmp_path / "none.jsonl"), "--out", str(out)]) == 2
        assert st.refusal(out, {"usb_serial": SERIAL, "usb_product": PRODUCT}, NOW)[0] == why


def test_a_power_cut_nobody_spoke_for_is_not_made(site, tmp_path):
    w = unchecked(site, day(tmp_path, judge(*whole_day(), power_cut_stopped=False)))
    assert w["stop_check_why"] == "incomplete" and w["stop_check"]["power_cut"] is None


@pytest.mark.parametrize("kind", st.KINDS)
@pytest.mark.parametrize("shift_h", [-13, 2])
def test_each_stop_is_of_the_last_twelve_hours_by_its_own_time(site, tmp_path, kind, shift_h):
    """Codex attended r1 P1-4: yesterday's stops with today's record after them are yesterday's."""
    out = judge(*whole_day(), power_cut_stopped=True)
    for e in out["items"][kind]:
        e["wall"] += shift_h * 3600
    w = unchecked(site, day(tmp_path, out))
    assert w["stop_check_why"] == "old" and not any(w["stop_check"].values())


def test_yesterdays_power_cut_is_not_made_today_by_todays_start(site, tmp_path):
    first, _ = whole_day()
    out = judge(first, after_power(first, 20 * 3600.0), power_cut_stopped=True)
    assert out["pass"]
    assert unchecked(site, day(tmp_path, out), now=WALL0 + 20 * 3600.0 + 60)["stop_check_why"] == "old"


def test_no_stop_check_is_warned(site, tmp_path):
    for path in (None, tmp_path / "none.json"):
        assert unchecked(site, path)["stop_check_why"] == "missing"


def test_an_unknown_decision_opens_nothing(site, tmp_path):
    f = undone(site)
    reasons = rp.operating_preconditions(f)
    refused, warned = rp.attended_split(f, reasons, "me", day(tmp_path), now=NOW)
    assert refused == [*reasons, "precondition:attended:decision"] and warned == []


def test_other_refusals_stay(site, tmp_path):
    # a record written and wrong, a missing value, a bad board: only "not measured / not recorded" becomes a warning
    f = undone(site)
    f.record["items"]["fault_detection"] = {"status": "fail"}
    f.layer_permission["decel_mps2"] = 0.0
    f.board["bad_build_seen"] = True
    refused, _ = rp.attended_split(f, rp.operating_preconditions(f), DECISION, day(tmp_path), now=NOW)
    assert refused == ["precondition:C1:board:bad_build_seen", "precondition:C3:fault_detection:status",
                       "precondition:C13:layer:decel_mps2:invalid"]


@pytest.mark.parametrize("item, line", [
    ({"hold": [{"raised_cm": 10.0, "sag_cm_after_60s": 9.0}], "sag_limit_cm": 0.5}, "status"),
    ({"status": None, "binds": {"test_pallet": "P-A"}}, "status"), ({"status": None, "evidence": None, "binds": {}}, None)])
def test_a_record_with_values_and_no_status_is_not_taken_for_a_test_not_made(site, tmp_path, item, line):
    """Codex attended r1 P2: the lift's sag over its limit, its ``status`` left out, stays a refusal."""
    f = undone(site)
    f.record["items"]["lift"] = item
    refused, warned = rp.attended_split(f, rp.operating_preconditions(f), DECISION, day(tmp_path), now=NOW)
    assert refused == ([] if line is None else [f"precondition:C11:lift:{line}"])
    assert any(w["key"] == "lift" for w in warned) is (line is None)


# --- the run and the tools --------------------------------------------------------------------------------------------
def _run_prep(f, monkeypatch, **paths):
    from types import SimpleNamespace

    from forklift_core.live import real_run

    monkeypatch.setattr(rp, "gather", lambda **kw: f)
    monkeypatch.setattr(real_run.time, "time", lambda: NOW)
    names = ("preconditions", "lidar_config", "imu_config", "settings", "s10a", "layer", "budget", "vehicle", "watch",
             "lift_timed")
    prep = SimpleNamespace(paths=SimpleNamespace(**{n: None for n in names}, **{"attended": None, "stop_check": None,
                                                                                **paths}),
                           geometry=SimpleNamespace(inserted_offset_m=f.inserted_offset_m),
                           vehicle=SimpleNamespace(calibration_id=f.vehicle_calibration_id), hashes={},
                           operator_load=None, lift=None, lift_inputs=None)
    return real_run.real_preconditions(prep, None, None), prep


def test_the_run_goes_on_warned_with_the_option_and_refuses_without(site, tmp_path, monkeypatch):
    f = undone(site)
    lines = set(rp.operating_preconditions(f))
    refused, prep = _run_prep(f, monkeypatch)
    assert lines <= set(refused) and not any("attended" in w for w in prep.precondition_warnings)
    refused, prep = _run_prep(f, monkeypatch, attended=DECISION, stop_check=day(tmp_path))
    assert not lines & set(refused)
    assert {w["line"] for w in prep.precondition_warnings if w.get("attended")} == lines
    refused, prep = _run_prep(f, monkeypatch, attended=DECISION)
    assert not lines & set(refused) and not any("stop_check" in r for r in refused)
    assert [w["stop_check_why"] for w in prep.precondition_warnings if w["key"] == "s5_safety"] == ["missing"]


def test_a_run_that_found_no_steering_table_is_warned_not_refused(site, monkeypatch):
    f = undone(site)
    lines = [_run_prep(f, monkeypatch, steer_link_off=why) for why in (None, "absent")]
    assert lines[0][0] == lines[1][0]
    told = [[w["line"] for w in prep.precondition_warnings] for _refused, prep in lines]
    assert told[1] == told[0] + ["precondition:C12:steer_link:absent"]


@pytest.fixture
def tool():
    sys.path.insert(0, str(REPO / "tools"))
    import real_autonomy

    return real_autonomy


OPERATING = ["--run", "--client", "real", "--device", "/dev/null", "--scan-socket", "x", "--site-record", "x",
             "--bundle-root", "x", "--out-dir", "never-made"]


@pytest.mark.parametrize("extra, why", [
    (["--attended", "me", "--stop-check", "CHECK"], "attended_decision"),
    (["--attended", DECISION], None), (["--stop-check", "CHECK"], "stop_check_needs_attended"),
    (["--attended", DECISION, "--stop-check", "none.json"], None),
    (["--attended", DECISION, "--stop-check", "CHECK"], None), ([], None)])
def test_the_arguments_are_judged_before_the_board_opens(tool, tmp_path, extra, why):
    check_ = str(day(tmp_path))
    args = tool.build_parser().parse_args(OPERATING + [check_ if x == "CHECK" else x for x in extra])
    got = [r for r in tool.real_run_refused(args) if "attended" in r or "stop_check" in r]
    assert got == ([] if why is None else [why])


def test_an_attended_run_goes_on_to_the_next_pallet(tool, tmp_path):
    """Lead 2026-12-24: the person stays beside the truck, so nothing asks for a new run at every transport."""
    for extra, one in (([], False), (["--one-mission"], True),
                       (["--attended", DECISION, "--stop-check", str(day(tmp_path))], False)):
        paths = tool.run_paths(tool.build_parser().parse_args(OPERATING + extra))
        assert paths.one_mission is one and paths.attended == (DECISION if "--attended" in extra else None)


def test_the_precheck_says_what_the_attended_run_goes_on_with(tool, site, tmp_path, monkeypatch):
    f = undone(site)
    lines = rp.operating_preconditions(f)
    args = tool.build_parser().parse_args(OPERATING + ["--precheck", "--attended", DECISION, "--stop-check",
                                                       str(day(tmp_path))])
    monkeypatch.setattr(tool.time, "time", lambda: NOW)
    refused, warned = tool.attended_or_all(args, f, lines)
    assert refused == [] and sorted(w["line"] for w in warned) == sorted(lines)
    assert tool.attended_or_all(tool.build_parser().parse_args(OPERATING), f, lines) == (lines, [])


@pytest.mark.parametrize("branch", [["--run", "--hil"], ["--run", "--hil", "--replay", "r.jsonl"], ["--dry-assemble"],
                                    ["--run", "--client", "real", "--hil"]])
@pytest.mark.parametrize("option", [["--attended", DECISION], ["--stop-check", "c.json"]])
def test_no_other_run_drops_the_options_without_a_word(tool, capsys, branch, option):
    """Codex attended r1 P2: a HIL, a replay and a dry assembly do not read them."""
    assert tool.main([*branch, *option]) == 2
    assert json.loads(capsys.readouterr().out)["refused"] == ["attended_only_on_the_operating_run"]


@pytest.fixture
def asc(monkeypatch):
    sys.path.insert(0, str(REPO / "tools"))
    import attended_stop_check

    monkeypatch.setattr(attended_stop_check.time, "time", lambda: NOW)
    return attended_stop_check


def test_the_check_tool_picks_the_days_records_from_the_consoles_folder(asc, tmp_path, capsys, monkeypatch):
    """Review 2026-12-22 P1 (c): the console was started again after the clock was set, so the record the cut ended is
    not among the two newest; and what the operating run would refuse is not called a pass here."""
    import os

    monkeypatch.setattr("forklift_core.plant.record_writer.host_boot_id", lambda: "after")
    monkeypatch.setattr(asc.time, "monotonic_ns", lambda: 0)
    first, second = whole_day()
    begun = WALL0 + 600.0
    second = starts_at(second, 35.0)
    third = [{**second[0], "start_wall": begun + 300.0, "start_mono_ns": last_ns(second) + S},
             *shifted(second[1:30], 200.0)]
    runs = {"teleop_20261221_1": (rows_of(STATIC, named=False), WALL0 - 9000), "teleop_20261222_2": (first, ends_at(first)),
            "teleop_19700101_3": (second + [FOOTER], begun + 200), "teleop_20261222_4": (third, begun + 400)}
    for name, (rows, end) in runs.items():
        p = tmp_path / name / "teleop.jsonl"
        p.parent.mkdir()
        p.write_text("".join(json.dumps(r) + "\n" for r in rows))
        os.utime(p, (end, end))
    out = tmp_path / "check.json"
    argv = [str(tmp_path), "--out", str(out), "--power-cut-stopped"]
    assert asc.main(argv) == 0
    assert [Path(r["path"]).parent.name for r in json.loads(out.read_text())["records"]] == [
        "teleop_20261222_4", "teleop_19700101_3", "teleop_20261222_2"]
    capsys.readouterr()
    monkeypatch.setattr(asc.time, "time", lambda: NOW + 13 * 3600)
    assert asc.main(argv) == 2 and "지난 12 시간의 기록이" in capsys.readouterr().out
    # an earlier pass does not outlive a check that could not be made (Codex attended r2 P2-7)
    assert st.refusal(out, {"usb_serial": SERIAL, "usb_product": PRODUCT}, NOW)[0] == "unreadable"
    named = [str(tmp_path / n / "teleop.jsonl") for n in list(runs)[1:]]
    assert asc.main(named + argv[1:]) == 2 and "12 시간보다 오래됐" in capsys.readouterr().out
    monkeypatch.setattr(asc.time, "time", lambda: 40.0)
    assert asc.main(argv) == 2 and "시계가 아직" in capsys.readouterr().out


def test_the_folder_gives_the_record_closed_during_the_check_and_todays_alone_without_a_cut(asc, tmp_path):
    """Codex attended r2 P2-5, P2-6: the console closed its record between the pull and the cut; and a main power whose
    loss the board on USB lived through leaves no record without its footer."""
    import os

    def put(name, boot, mono_s, end, *, footer):
        p = tmp_path / name / "teleop.jsonl"
        p.parent.mkdir()
        rows = [{"t": "header", "host_boot_id": boot, "start_mono_ns": 0}, {"t": "state", "host_ns": mono_s * S}]
        p.write_text("".join(json.dumps(r) + "\n" for r in rows + [FOOTER] * footer) + '{"t": "st' * (not footer))
        os.utime(p, (NOW + end, NOW + end))

    def names():
        return [p.parent.name for p in asc.records_in(tmp_path, "now")]

    with pytest.raises(st.Unreadable, match="no_records"):
        names()
    put("yesterday", "old", 50, -20 * 3600, footer=False)
    put("closed_today", "now", 100, -60, footer=True)
    put("open", "now", 200, 0, footer=False)
    assert names() == ["open", "closed_today"]
    put("cut", "first", 9000, -600, footer=False)
    put("turned_over", "first", 8800, -800, footer=True)
    put("morning", "first", 3000, -6600, footer=True)
    assert names() == ["open", "closed_today", "cut", "turned_over"]


def test_the_folder_stops_at_another_board_or_image(asc, tmp_path):
    """Codex attended r3 P2: a morning on the image before the flash is not of the afternoon's check."""
    import os

    for k, (name, serial, product) in enumerate([("now", "A", "new"), ("unseen", None, None), ("noon", "A", "new"),
                                                 ("morning", "A", "old"), ("before", "A", "new")]):
        p = tmp_path / name / "teleop.jsonl"
        p.parent.mkdir()
        rows = [{"t": "header", "host_boot_id": "now", "start_mono_ns": 0}]
        rows += [{"t": "usb_product", "serial": serial, "product": product}] * (serial is not None)
        p.write_text("".join(json.dumps(r) + "\n" for r in [*rows, FOOTER]))
        os.utime(p, (NOW - 100 * k, NOW - 100 * k))
    assert [p.parent.name for p in asc.records_in(tmp_path, "now")] == ["now", "unseen", "noon"]


def test_the_check_tool_reads_the_records_and_writes_the_days_file(asc, tmp_path, capsys):
    files = []
    for i, rows in enumerate(whole_day()):
        files.append(tmp_path / f"r{i}.jsonl")
        files[-1].write_text("".join(json.dumps(r) + "\n" for r in rows) + ('{"t": "sta' if i == 0 else ""))
    out = tmp_path / "check.json"
    assert asc.main([*map(str, files), "--out", str(out)]) == 2  # nobody said the wheels stood at the power cut
    assert json.loads(out.read_text())["items"]["power_cut"][0]["why"] == "not_said"
    assert asc.main([*map(str, files), "--out", str(out), "--power-cut-stopped"]) == 0
    got = json.loads(out.read_text())
    assert got["pass"] and got["records"][0]["sha256"] and got["schema"] == st.SCHEMA
    text = capsys.readouterr().out
    assert "콘솔 정지" in text and "14.1 cm" in text and "--power-cut-stopped" in text

    # a silence the board's watchdog did not end is told, and is no pull
    hole = tmp_path / "hole.jsonl"
    hole.write_text("".join(json.dumps(r) + "\n" for r in usb_pull(disconnected=False, faults=["LIFT_SENSOR_INVALID"])))
    assert asc.main([str(hole), "--out", str(out)]) == 2 and "선만 다시 뽑습니다" in capsys.readouterr().out
    assert json.loads(out.read_text())["items"]["command_loss"] == []
    unnamed = tmp_path / "unnamed.jsonl"
    unnamed.write_text("".join(json.dumps(r) + "\n" for r in rows_of(QUIET, named=False)))
    assert asc.main([str(unnamed), "--out", str(out)]) == 2 and "일련번호" in capsys.readouterr().out
