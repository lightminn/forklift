"""``--steer-link`` in the operating run's assembly and record (docs/plans/2026-12-22-operating-link-play.md 2a)."""

import dataclasses
import hashlib
import math
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

from forklift_core.live import real_run as rr
from forklift_core.live.real_assembly import AssemblyRefused
from forklift_core.plant import steer_link as sl
from forklift_core.plant.kinematics import RealKinematics
from forklift_core.plant.link_play import LinkPlay

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "plant"))
from test_real_run import InlineJobs, RealChannels, base_prep  # noqa: E402,F401
from test_real_play import entry  # noqa: E402
from test_real_run_play import _assemble  # noqa: E402

ROOT = Path(__file__).resolve().parents[3]
VEHICLE, TABLE = ROOT / "config/real/vehicle.yaml", ROOT / "config/real/steer_link.yaml"
DATA = {"lift_target_m": 0.1, "lift_rate_mps": 0.05, "drive_acceleration_mps2": 0.1, "withdraw_speed_mps": 0.05}
AUTO_CAP = 0.3616


def _linked(prep, link=None, **control):
    vehicle = dataclasses.replace(prep.vehicle, steering_control={**prep.vehicle.steering_control, **control})
    kin = RealKinematics(vehicle, link=sl.load() if link is None else link)
    settings, planner, cap = rr.planning_settings(DATA, kin)
    return dataclasses.replace(prep, vehicle=vehicle, kin=kin, settings={**prep.settings, **settings}, planner=planner,
                               cap=cap, channels=RealChannels(), jobs=InlineJobs())


def test_the_plan_keeps_to_what_the_table_surely_reaches_and_the_tracker_to_autos_range():
    kin = rr.read_vehicle(VEHICLE, link=sl.load())[1]
    settings, planner, cap = rr.planning_settings(DATA, kin)
    assert isinstance(kin.play, LinkPlay)
    assert cap == planner.curvature_limit_inv_m == pytest.approx(0.300, abs=5e-4)
    assert planner.margin_ratio * cap == pytest.approx(0.252, abs=5e-4)  # tried first
    assert settings["tracker_curvature_inv_m"] == pytest.approx(AUTO_CAP)


def test_a_strong_table_plans_no_further_than_autos_range():
    strong = sl.load()
    strong = dataclasses.replace(strong, up=strong.up * [1.0, 1.6], down=strong.down * [1.0, 1.6])
    assert rr.planning_settings(DATA, rr.read_vehicle(VEHICLE, link=strong)[1])[2] == pytest.approx(AUTO_CAP)


def test_a_table_that_surely_reaches_nothing_is_refused_with_its_reason():
    weak = sl.load()
    weak = dataclasses.replace(weak, up=weak.up * [1.0, 0.01], down=weak.down * [1.0, 0.01])
    with pytest.raises(AssemblyRefused) as err:
        rr.planning_settings(DATA, rr.read_vehicle(VEHICLE, link=weak)[1])
    assert err.value.reasons == ["steer_link_reaches_no_curvature"]


def test_the_run_assembles_on_the_table_and_records_it(base_prep):
    prep = _linked(base_prep)
    run, events = _assemble(prep)
    rows = [e for e in events if e.get("t") == "steer_link"]
    assert len(rows) == 1 and rows[0]["table"] == prep.kin.play.link.spec() and rows[0]["warnings"] == ["permit_wider"]
    assert rows[0]["curvature_inv_m"] == {"plan": prep.cap, "tracker": prep.settings["tracker_curvature_inv_m"]}
    assert not [e for e in events if e.get("t") == "play_compensation"]
    assert run.loop.kin.play is prep.kin.play


def test_the_table_comes_before_the_fixed_entry_with_a_warning(base_prep):
    _, events = _assemble(_linked(base_prep, play_compensation=entry()))
    row, = [e for e in events if e.get("t") == "steer_link"]
    assert row["warnings"] == ["permit_wider", "play_compensation_ignored"]
    assert not [e for e in events if e.get("t") == "play_compensation"]


def test_without_a_table_there_is_no_row(base_prep):
    prep = dataclasses.replace(base_prep, channels=RealChannels(), jobs=InlineJobs())
    _, events = _assemble(prep)
    assert not [e for e in events if e.get("t") == "steer_link"]


# --- the file -------------------------------------------------------------------------------------------------------
def test_the_file_is_read_once_and_hashed(tmp_path):
    link, sha = rr.read_steer_link(TABLE)
    assert link.spec() == sl.load(TABLE).spec() and sha == hashlib.sha256(TABLE.read_bytes()).hexdigest()
    paths = rr.RunPaths(s10a=tmp_path / "s10a.yaml", steer_link=TABLE)
    assert ("steer_link", TABLE) in rr._hashed_files(paths)
    assert "steer_link" not in dict(rr._hashed_files(rr.RunPaths(s10a=tmp_path / "s10a.yaml")))


def _table_in(prep):
    assert isinstance(prep.kin.play, LinkPlay) and prep.cap == pytest.approx(0.300, abs=5e-4)
    assert prep.hashes["steer_link"] == hashlib.sha256(TABLE.read_bytes()).hexdigest()


def test_the_hil_preparation_steers_through_the_named_table():
    from test_real_run import HIL_YAML

    _table_in(rr.prepare_run(rr.RunPaths(s10a=HIL_YAML, steer_link=TABLE), jobs_factory=InlineJobs))


def test_the_operating_preparation_steers_through_the_named_table(tmp_path):
    from test_real_site import make_site, prepare

    paths, _ = make_site(tmp_path)
    paths.steer_link = TABLE
    _table_in(prepare(paths))


@pytest.mark.parametrize("client", ("hil", "real"))
def test_the_tool_hands_the_path_to_the_preparation(monkeypatch, tmp_path, client):
    sys.path.insert(0, str(ROOT / "tools"))
    import real_autonomy as tool

    seen = []

    def prepare(paths, **_kw):
        seen.append(paths.steer_link)
        raise AssemblyRefused(["stop_here"])

    monkeypatch.setattr(rr, "prepare_run", prepare)
    monkeypatch.setattr(tool, "real_inputs", lambda args: {"s10a": tmp_path / "s10a.yaml"})
    args = tool.build_parser().parse_args(["--run", *(["--hil"] if client == "hil" else ["--client", "real"]),
                                          "--out-dir", str(tmp_path / "rec"), "--steer-link", str(TABLE)])
    if client == "hil":
        assert tool._run_hil(args, None, None, (), ()) == 2
    else:
        assert tool._real_body(args, None, rr, AssemblyRefused, None, SimpleNamespace(), {}, None, None, None) == 2
    assert seen == [TABLE]


@pytest.mark.parametrize("text", (None, "unit: rad\n", "[1, 2]\n", "unit: deg\nuse: loose\nup: [[0, 0]]\n", "a: [\n"))
def test_a_file_that_is_no_table_is_refused(tmp_path, text):
    path = tmp_path / "link.yaml"
    if text is not None:
        path.write_text(text)
    with pytest.raises(AssemblyRefused) as err:
        rr.read_steer_link(path)
    assert err.value.reasons[0].startswith("steer_link_unreadable:")


# --- the arguments and the header -----------------------------------------------------------------------------------
def _tool():
    sys.path.insert(0, str(ROOT / "tools"))
    import real_autonomy as tool

    return tool


def _operating_paths(monkeypatch, tmp_path, *extra):
    tool = _tool()
    monkeypatch.setattr(tool, "real_inputs", lambda args: {"s10a": tmp_path / "s10a.yaml"})
    return tool.run_paths(tool.build_parser().parse_args(["--run", "--client", "real", "--device", "/dev/null", *extra]))


def test_the_operating_run_steers_through_the_trucks_table_unless_told(monkeypatch, tmp_path):
    """Lead 2026-12-23, after the mock days with the measured link: on by default; ``none`` turns it off, unwarned."""
    paths = _operating_paths(monkeypatch, tmp_path)
    assert paths.steer_link == rr.STEER_LINK_FILE == TABLE and paths.steer_link_off is None
    for extra, want in ((("--steer-link", "none"), None), (("--steer-link", str(tmp_path / "x.yaml")), tmp_path / "x.yaml")):
        paths = _operating_paths(monkeypatch, tmp_path, *extra)
        assert (paths.steer_link, paths.steer_link_off) == (want, None)


@pytest.mark.parametrize(("text", "why"), [(None, "absent"), ("unit: deg\nuse: rigid\n", "rigid"), ("a: [\n", "unreadable")])
def test_a_truck_without_a_table_runs_without_it_and_says_so(monkeypatch, tmp_path, text, why):
    file = tmp_path / "steer_link.yaml"
    if text is not None:
        file.write_text(text)
    monkeypatch.setattr(rr, "STEER_LINK_FILE", file)
    paths = _operating_paths(monkeypatch, tmp_path)
    assert (paths.steer_link, paths.steer_link_off) == (None, why)
    row, = rr.steer_link_warning(paths)
    assert (row["file"], row["key"]) == ("steer_link", why) and row["line"] == f"precondition:C12:steer_link:{why}"
    assert row["precondition"] == "C12" and row["applied"] is None
    assert rr.steer_link_warning(rr.RunPaths(s10a=tmp_path / "s10a.yaml")) == []


def test_a_table_that_may_not_be_looked_at_is_a_warning_too(monkeypatch):
    class Shut:
        def exists(self):
            raise PermissionError("no way in")

        read_bytes = exists

    monkeypatch.setattr(rr, "STEER_LINK_FILE", Shut())
    assert rr.default_steer_link() == (None, "unreadable")


def test_a_hil_run_takes_a_table_only_when_named(monkeypatch, tmp_path):
    seen = []

    def prepare(paths, **_kw):
        seen.append(paths.steer_link)
        raise AssemblyRefused(["stop_here"])

    tool = _tool()
    monkeypatch.setattr(rr, "prepare_run", prepare)
    for extra in ((), ("--steer-link", "none"), ("--steer-link", str(TABLE))):
        args = tool.build_parser().parse_args(["--run", "--hil", "--out-dir", str(tmp_path / "rec"), *extra])
        assert tool._run_hil(args, None, None, (), ()) == 2
    assert seen == [None, None, TABLE]


def test_the_header_names_the_table_only_when_there_is_one(base_prep):
    assert "steer_link" not in rr.header_row(base_prep, synthetic=True)
    prep = _linked(base_prep)
    assert rr.header_row(prep, synthetic=True)["steer_link"] == prep.kin.play.link.spec()


# --- every cycle's steering ----------------------------------------------------------------------------------------
def test_the_tick_row_carries_the_steering_only_when_the_loop_gave_it():
    rec = SimpleNamespace(t=1.0, start_interval_s=0.02, branch="auto", reason=None, seqs=[4], phase="approach",
                          permit="driving", elapsed_s=0.001, notes=[])
    assert "steer" not in rr.tick_row(rec, 5)
    rec.steer = {"motor_rad": 0.1}
    assert rr.tick_row(rec, 5)["steer"] == {"motor_rad": 0.1}


def test_the_core_keeps_what_was_asked_and_the_motor_target():
    import numpy as np

    from forklift_core.mission.core import MissionCore

    kin = rr.read_vehicle(VEHICLE, link=sl.load())[1]
    kin.play.measured(math.radians(-9.0))
    core = SimpleNamespace(ms=SimpleNamespace(phase="approach"), _real_play_applies=lambda: True, steer_asked=None)
    core._real_play_motor = lambda *args: MissionCore._real_play_motor(core, *args)
    ask = kin.cfg.steering.angle(0.2)
    out = MissionCore._real_play_target(core, 3.0, kin.play, np.array([ask]), np.array([math.radians(-9.0)]), 0.1, False)
    assert core.steer_asked == {"t": 3.0, "target_rad": pytest.approx(ask), "motor_rad": pytest.approx(float(out[0])),
                                "moves": True, "q_rad": pytest.approx(math.radians(-9.0))}
    MissionCore._real_play_target(core, 3.02, kin.play, np.array([ask]), np.array([0.0]), 0.1, True)  # held: none asked
    assert core.steer_asked is None


def test_each_cycle_and_each_drive_carry_the_steering_with_a_table_alone(monkeypatch):
    """The first run is worked out again from these: q, the wheel's estimate and its side, what was asked, the motor's
    target, and the angle and curvature each DRIVE carried under its number (the write's own row has the time)."""
    from forklift_core.live import real_autonomy as ra

    import real_loop_rig as rig

    def driving():
        r = rig.Rig(frames=True)
        events = []
        r.loop._emit = events.append
        r.start()
        r.submit()
        for _ in range(4000):
            rec = r.tick()
            if rec.branch == "auto" and r.permit.state == ra.DRIVING:
                return r, rec, [e for e in events if e.get("t") == "frame_queued" and e["purpose"] == "drive"][-1]
        raise AssertionError("not driving")

    _, rec, frame = driving()
    assert rec.steer is None and "steer_rad" not in frame and "steer" not in rr.tick_row(rec, 0)
    play = LinkPlay(sl.load(), rig.KIN.cfg.steering)
    monkeypatch.setattr(rig.KIN, "play", play)
    r, rec, frame = driving()
    q = float(r.loop.host.state.steering_rad)
    assert set(rec.steer) == {"mcu_us", "q_rad", "wheel_rad", "wheel_inv_m", "side_known", "asked_inv_m",
                              "motor_target_rad"}
    assert rec.steer["q_rad"] == pytest.approx(q, abs=1e-6)
    assert rec.steer["wheel_rad"] == pytest.approx(play.wheel(q), abs=1e-6)
    assert rec.steer["asked_inv_m"] is not None and rec.steer["motor_target_rad"] is not None
    assert frame["seq"] in rec.seqs


def test_what_is_recorded_is_what_was_asked_and_what_was_sent(monkeypatch):
    """+0.2 1/m asked while driving: the wheels' ask, the motor's target past the play and the slewed angle on
    the wire are three different numbers, each recorded as itself."""
    from forklift_core.live import real_autonomy as ra
    from forklift_core.mcu_link.messages import Drive

    import real_loop_rig as rig

    play = LinkPlay(sl.load(), rig.KIN.cfg.steering)
    monkeypatch.setattr(rig.KIN, "play", play)
    r = rig.Rig(frames=True)
    events = []
    r.loop._emit = events.append
    r.start()
    r.submit()
    for _ in range(4000):
        if r.tick().branch == "auto" and r.permit.state == ra.DRIVING:
            break
    real = r.core.assemble_command
    monkeypatch.setattr(r.core, "assemble_command",
                        lambda t, dt, speed, _curvature, *a, **k: real(t, dt, speed, 0.2, *a, **k))
    target = rig.KIN.cfg.steering.angle(0.2)
    for _ in range(6):
        k = len(r.transport.sent)
        rec = r.tick()
        q = float(r.loop.host.state.steering_rad)
        if rec.branch != "auto":
            continue
        assert rec.steer["asked_inv_m"] == pytest.approx(0.2, abs=1e-5)
        assert rec.steer["motor_target_rad"] == pytest.approx(play.motor_target(target, q), abs=1e-5)
        row = [e for e in events if e.get("t") == "frame_queued" and e["purpose"] == "drive"][-1]
        sent = [m for _, _, _, m in r.transport.sent[k:] if isinstance(m, Drive)]
        if sent:
            assert row["steer_rad"] == pytest.approx(float(sent[-1].steering_rad), abs=2e-6)
            # the table's curvature of the angle without what was added for the motor that stops short (3b)
            slewed = row["steer_rad"] - row.get("steer_push_rad", 0.0)
            assert row["kappa_inv_m"] == pytest.approx(rig.KIN.cfg.steering.curvature(play.wheel(slewed)), abs=1e-4)
            return
    raise AssertionError("no DRIVE written")
