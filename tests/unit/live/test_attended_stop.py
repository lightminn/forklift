"""The attended first tries (lead 2026-12-22, ``--attended``): the day's stop check read off the teleop record -- a
console STOP, the MCU's USB pulled and the main power cut, each while driving -- and what it lets the operating
judgement warn of instead of refusing. Every distance is the wheels' own counts: nobody measures anything."""

import json
import sys
from pathlib import Path

import pytest

from forklift_core.live import attended_stop as st
from forklift_core.live import real_preconditions as rp

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "tests/unit/live"))
import test_real_preconditions as tp  # noqa: E402 -- its site with every precondition met

R, CPR = 0.127, 1000.0
MS = 1_000_000
SERIAL, PRODUCT = tp.SERIAL, tp.PRODUCT
WALL0 = 1_798_000_000.0
MODEL = {"latency_s": 0.30, "decel_mps2": 0.5}


class Drive:
    """A teleop record of a truck driving straight: STATEs at 100 Hz, its wheels' counts from their speed."""

    def __init__(self, boot=7, serial=SERIAL, product=PRODUCT, start_wall=WALL0, host_boot="h1"):
        self.t, self.boot, self.arm, self.x, self.v, self.mode = 1000 * MS, boot, 1, 0.0, 0.0, "ARMED"
        self.faults, self.battery = [], 22000
        self.rows = [{"t": "header", "start_wall": start_wall, "start_mono_ns": self.t, "host_boot_id": host_boot},
                     {"t": "usb_product", "host_ns": self.t, "product": product, "serial": serial}]

    def run(self, seconds, v=None, decel=None, record=True):
        for _ in range(round(seconds * 100)):
            self.t += 10 * MS
            if decel is not None:
                self.v = max(0.0, self.v - decel * 0.01)
            elif v is not None:
                self.v = v
            self.x += self.v * 0.01
            c = round(self.x / (2 * 3.141592653589793 * R) * CPR)
            if record:
                self.rows.append({"t": "state", "host_ns": self.t, "mode": self.mode, "fault_flags": list(self.faults),
                                  "wheel_count_left": c, "wheel_count_right": (-c) % 2**32, "boot_id": self.boot,
                                  "arm_gen": self.arm, "wheel_rate_left_rad_s": self.v / R,
                                  "wheel_rate_right_rad_s": -self.v / R, "battery_adc": self.battery})
        return self

    def stop(self, reason="stop:console"):
        self.rows.append({"t": "stopped", "host_ns": self.t, "reason": reason})
        self.mode = "DISARMED"
        return self


def console_stop(d, **kw):
    return d.run(2.0, v=0.13).stop(**kw).run(3.0, decel=0.5)


def usb_pull(d, by="COMMAND_TIMEOUT"):
    d.mode, d.arm = "ARMED", d.arm + 1
    d.run(2.0, v=0.13)
    d.run(0.05, record=False)
    d.run(4.0, decel=0.5, record=False)
    d.mode, d.faults = "DISARMED", [by] if by else []
    return d.run(2.0, v=0.0)


def power_cut(d):
    d.mode, d.arm, d.faults = "ARMED", d.arm + 1, []
    return d.run(2.0, v=0.13)


def check(*records, power_seen=True):
    return st.judge([r.rows for r in records], radius_m=(R, R), counts_per_rev=(CPR, CPR), stop_model=MODEL,
                    power_cut_seen_stopped=power_seen)


def whole_day(**kw):
    first = power_cut(usb_pull(console_stop(Drive(**kw))))
    second = Drive(boot=8, start_wall=WALL0 + 400.0, host_boot="h2", **kw)
    second.mode = "DISARMED"
    return first, second.run(1.0, v=0.0)


def test_the_days_three_stops_are_read_from_the_records_with_their_distances():
    out = check(*whole_day())
    assert out["pass"] is True and out["board_serial"] == SERIAL and out["product"] == PRODUCT
    items = out["items"]
    stop = items["console_stop"][0]
    assert stop["pass"] and stop["speed_mps"] == pytest.approx(0.13, abs=0.002)
    assert stop["distance_m"] == pytest.approx(0.13**2 / (2 * 0.5), abs=0.002) and 0.2 < stop["time_s"] < 0.32
    assert stop["model_m"] == pytest.approx(0.13 * 0.30 + 0.13**2, abs=1e-3) and stop["over_model"] is False
    pull = items["link_cut"][0]
    assert pull["pass"] and pull["by"] == "command_timeout" and pull["time_s"] is None
    assert pull["distance_m"] == pytest.approx(0.13 * 0.05 + 0.13**2, abs=0.003)
    cut = items["power_cut"][0]
    assert cut["pass"] and cut["distance_m"] is None and cut["seen_stopped"] is True


def test_a_pull_the_board_ended_as_a_link_boundary_passes_and_is_told_apart():
    first = power_cut(usb_pull(console_stop(Drive()), by=None))
    out = check(first, whole_day()[1])
    assert out["items"]["link_cut"][0]["by"] == "link_boundary" and out["pass"]


@pytest.mark.parametrize("missing", ["console_stop", "link_cut", "power_cut"])
def test_a_missing_stop_is_not_a_pass(missing):
    d = Drive()
    if missing != "console_stop":
        console_stop(d)
    if missing != "link_cut":
        usb_pull(d)
    if missing != "power_cut":
        power_cut(d)
    else:
        d.run(1.0, v=0.0)
    out = check(d, whole_day()[1])
    assert out["pass"] is False and out["missing"] == [missing]


def test_a_truck_that_rolls_on_or_moves_again_fails():
    far = Drive().run(2.0, v=0.13).stop().run(3.0, decel=0.05)  # 17 cm
    assert check(far)["items"]["console_stop"][0]["why"] == "too_far"
    again = console_stop(Drive())
    again.run(0.5, v=0.0).run(1.0, v=0.05)  # DISARMED, and rolling again
    assert check(again)["items"]["console_stop"][0]["why"] == "moved_again"


def test_a_stop_pressed_standing_or_slow_is_no_evidence():
    out = check(Drive().run(2.0, v=0.02).stop().run(3.0, decel=0.5))
    assert out["missing"] == ["console_stop", "link_cut", "power_cut"] and out["items"]["console_stop"] == []


def test_a_failed_stop_is_not_covered_by_a_later_good_one():
    d = Drive().run(2.0, v=0.13).stop().run(3.0, decel=0.05)
    d.mode, d.arm = "ARMED", 2
    first = power_cut(usb_pull(console_stop(d)))
    out = check(first, whole_day()[1])
    assert [e["pass"] for e in out["items"]["console_stop"]] == [False, True] and out["pass"] is False


def test_a_power_cut_needs_the_persons_word_and_another_mcu_boot():
    assert check(*whole_day(), power_seen=False)["items"]["power_cut"][0]["why"] == "not_seen_stopped"
    first, _ = whole_day()
    same = Drive(boot=7, start_wall=WALL0 + 400.0)
    same.mode = "DISARMED"
    assert check(first, same.run(1.0, v=0.0))["missing"] == ["power_cut"]  # the record only ended: no power was cut


def test_two_boards_in_one_check_are_refused():
    with pytest.raises(ValueError, match="board"):
        check(Drive().run(0.1, v=0.0), Drive(serial="F" * 24).run(0.1, v=0.0))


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
    out = {**(check(*whole_day()) if out is None else out), **change}
    p = tmp_path / "stop_check.json"
    p.write_text(json.dumps(out))
    return p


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
    assert s5["stop_check"]["console_stop"]["distance_m"] < 0.05


@pytest.mark.parametrize("change, why", [
    ({"pass": False, "missing": ["power_cut"]}, "failed"), ({"board_serial": "F" * 24}, "board_serial"),
    ({"product": "another"}, "product"), ({"schema": "x"}, "schema"),
    ({"last_event_wall": NOW - 13 * 3600}, "old"), ({"last_event_wall": NOW + 600}, "old")])
def test_a_stop_check_that_failed_or_is_another_boards_or_days_refuses(site, tmp_path, change, why):
    f = undone(site)
    refused, _ = rp.attended_split(f, rp.operating_preconditions(f), DECISION, day(tmp_path, **change), now=NOW)
    assert refused == [f"precondition:C2:s5_safety:stop_check:{why}"]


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


def test_the_check_tool_reads_the_records_and_writes_the_days_file(tmp_path, capsys):
    sys.path.insert(0, str(REPO / "tools"))
    import attended_stop_check as asc

    files = []
    for i, d in enumerate(whole_day()):
        files.append(tmp_path / f"r{i}.jsonl")
        files[-1].write_text("".join(json.dumps(r) + "\n" for r in d.rows) + ('{"t": "sta' if i == 0 else ""))
    out = tmp_path / "check.json"
    assert asc.main([*map(str, files), "--out", str(out)]) == 2  # nobody said the wheels stood at the power cut
    assert json.loads(out.read_text())["items"]["power_cut"][0]["why"] == "not_seen_stopped"
    assert asc.main([*map(str, files), "--out", str(out), "--power-cut-stopped"]) == 0
    got = json.loads(out.read_text())
    assert got["pass"] and got["records"][0]["sha256"] and got["schema"] == st.SCHEMA
    text = capsys.readouterr().out
    assert "콘솔 정지" in text and "통과" in text and "전원" in text
