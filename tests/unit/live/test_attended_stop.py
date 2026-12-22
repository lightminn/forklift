"""The attended first tries (lead 2026-12-22, ``--attended``): the day's stop check read off the teleop records -- a
console STOP, the commands lost and the main power cut, each while driving -- and what it lets the operating judgement
warn of instead of refusing. The records are cut from the truck's own (``tests/fixtures/attended_stop/README.md``);
what no truck record holds yet (a STOP while rolling, a cable pulled, the power cut) is spliced from their rows."""

import gzip
import json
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
                rows.append({**pressed, "now_ns": r["host_ns"], **cycle})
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


def power_cut(*, tail_lost=False):
    """A record that ends while the truck rolls (``tail_lost``: its last seconds never reached the disk) ..."""
    rows = rows_of(QUIET)
    cut = next(i for i, r in enumerate(rows) if is_state(r) and r["mode"] == "STOPPING")
    return rows_of(DISARMED)[:30] if tail_lost else rows[:cut]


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
    assert cut["distance_m"] is None and cut["said_stopped"] and cut["rolling_in_record"]


@pytest.mark.parametrize("cycle, seen", [({"stopped_by": "stop:console"}, True), ({}, True),
                                         ({"stopped_by": "goto_watch_lost"}, False), ({"stop": "overspeed"}, False)])
def test_only_a_pressed_stop_is_the_console_stop(cycle, seen):
    assert bool(judge(console_stop(**cycle))["items"]["console_stop"]) is seen


def test_a_silence_is_a_pull_only_when_the_board_or_the_link_or_the_person_says_so():
    hole = {"disconnected": False, "faults": ["LIFT_SENSOR_INVALID"]}
    out = judge(usb_pull(**hole))
    assert out["items"]["command_loss"] == [] and out["unexplained_silences"][0]["silent_s"] > 5
    assert judge(usb_pull(**hole), usb_pulled=True)["items"]["command_loss"][0]["by"] == "said"
    assert judge(usb_pull(**{**hole, "disconnected": True}))["items"]["command_loss"][0]["by"] == "usb_lost"
    # a hole while the board drives on is nobody's stop, whatever is said
    on = [({**r, "mode": "ARMED"} if is_state(r) else r) for r in usb_pull(**hole)]
    out = judge(on, usb_pulled=True)
    assert out["items"]["command_loss"] == [] and out["unexplained_silences"][0]["still_armed"]


@pytest.mark.parametrize("tail_lost", [False, True])
def test_a_power_cut_is_the_persons_word_and_the_boards_new_boot(tail_lost):
    first = power_cut(tail_lost=tail_lost)
    second = after_power(first)
    cut = judge(first, second, power_cut_stopped=True)["items"]["power_cut"]
    assert [e["pass"] for e in cut] == [True] and cut[0]["rolling_in_record"] is not tail_lost
    unsaid = judge(first, second)
    assert unsaid["pass"] is False and [e["why"] for e in unsaid["items"]["power_cut"]] == ([] if tail_lost else ["not_said"])
    same = [({**r, "boot_id": first[-1].get("boot_id", 2956638788)} if is_state(r) else r) for r in second]
    assert judge(first, same, power_cut_stopped=True)["missing"][-1] == "power_cut"  # the record only ended
    closed = [*first, {"t": "footer", "dropped": 0}]
    assert judge(closed, second, power_cut_stopped=True)["missing"][-1] == "power_cut"  # the console was closed first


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
    ({"pass": False, "missing": ["power_cut"]}, "failed"), ({"board_serial": "F" * 24}, "board_serial"),
    ({"product": "another"}, "product"), ({"schema": "x"}, "schema")])
def test_a_stop_check_that_failed_or_is_another_boards_or_days_refuses(site, tmp_path, change, why):
    f = undone(site)
    refused, _ = rp.attended_split(f, rp.operating_preconditions(f), DECISION, day(tmp_path, **change), now=NOW)
    assert refused == [f"precondition:C2:s5_safety:stop_check:{why}"]


@pytest.mark.parametrize("kind", st.KINDS)
@pytest.mark.parametrize("shift_h", [-13, 2])
def test_each_stop_is_of_the_last_twelve_hours_by_its_own_time(site, tmp_path, kind, shift_h):
    """Codex attended r1 P1-4: yesterday's stops with today's record after them are yesterday's."""
    f = undone(site)
    out = judge(*whole_day(), power_cut_stopped=True)
    for e in out["items"][kind]:
        e["wall"] += shift_h * 3600
    refused, _ = rp.attended_split(f, rp.operating_preconditions(f), DECISION, day(tmp_path, out), now=NOW)
    assert refused == ["precondition:C2:s5_safety:stop_check:old"]


def test_yesterdays_power_cut_is_not_made_today_by_todays_start(site, tmp_path):
    f = undone(site)
    first, _ = whole_day()
    out = judge(first, after_power(first, 20 * 3600.0), power_cut_stopped=True)
    assert out["pass"]
    refused, _ = rp.attended_split(f, rp.operating_preconditions(f), DECISION, day(tmp_path, out),
                                   now=WALL0 + 20 * 3600.0 + 60)
    assert refused == ["precondition:C2:s5_safety:stop_check:old"]


def test_no_stop_check_refuses(site, tmp_path):
    f = undone(site)
    for path in (None, tmp_path / "none.json"):
        refused, _ = rp.attended_split(f, rp.operating_preconditions(f), DECISION, path, now=NOW)
        assert refused == ["precondition:C2:s5_safety:stop_check:missing"]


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
    refused, _ = _run_prep(f, monkeypatch, attended=DECISION)
    assert lines & set(refused) == set() and "precondition:C2:s5_safety:stop_check:missing" in refused


@pytest.fixture
def tool():
    sys.path.insert(0, str(REPO / "tools"))
    import real_autonomy

    return real_autonomy


OPERATING = ["--run", "--client", "real", "--device", "/dev/null", "--scan-socket", "x", "--site-record", "x",
             "--bundle-root", "x", "--out-dir", "never-made"]


@pytest.mark.parametrize("extra, why", [
    (["--attended", "me", "--stop-check", "CHECK"], "attended_decision"),
    (["--attended", DECISION], "attended_needs_stop_check"), (["--stop-check", "CHECK"], "stop_check_needs_attended"),
    (["--attended", DECISION, "--stop-check", "none.json"], "input_missing:stop_check"),
    (["--attended", DECISION, "--stop-check", "CHECK"], None), ([], None)])
def test_the_arguments_are_judged_before_the_board_opens(tool, tmp_path, extra, why):
    check_ = str(day(tmp_path))
    args = tool.build_parser().parse_args(OPERATING + [check_ if x == "CHECK" else x for x in extra])
    got = [r for r in tool.real_run_refused(args) if "attended" in r or "stop_check" in r]
    assert got == ([] if why is None else [why])


def test_an_attended_run_makes_one_mission(tool, tmp_path):
    for extra, one in (([], False), (["--one-mission"], True),
                       (["--attended", DECISION, "--stop-check", str(day(tmp_path))], True)):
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


def test_the_check_tool_reads_the_records_and_writes_the_days_file(tmp_path, capsys):
    sys.path.insert(0, str(REPO / "tools"))
    import attended_stop_check as asc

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

    # a pull neither the board nor the link shows is asked for on the same line
    hole = tmp_path / "hole.jsonl"
    hole.write_text("".join(json.dumps(r) + "\n" for r in usb_pull(disconnected=False, faults=["LIFT_SENSOR_INVALID"])))
    assert asc.main([str(hole), "--out", str(out)]) == 2 and "--usb-pulled" in capsys.readouterr().out
    assert asc.main([str(hole), "--out", str(out), "--usb-pulled"]) == 2
    assert "명령 끊김(USB 뽑기)" in capsys.readouterr().out and json.loads(out.read_text())["items"]["command_loss"]
    unnamed = tmp_path / "unnamed.jsonl"
    unnamed.write_text("".join(json.dumps(r) + "\n" for r in rows_of(QUIET, named=False)))
    assert asc.main([str(unnamed), "--out", str(out)]) == 2 and "일련번호" in capsys.readouterr().out
