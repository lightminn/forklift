"""PR-2a of the real play compensation (docs/plans/2026-12-12-real-play-compensation.md section 6): the vehicle file
takes ``steering_control.play_compensation``, the kinematics builds the model from it, the standing presteer on an
unknown contact side, and the outline margin check of D1."""

import copy
import math
import sys
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import pytest
import yaml

from forklift_core.plant.kinematics import RealKinematics
from forklift_core.plant.real_play import RealPlayModel, play_for_vehicle, play_outline_refusal
from forklift_core.plant.real_vehicle import load_real_vehicle, real_vehicle_from_mapping

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "tests/unit/plant"))
from test_real_play import entry  # noqa: E402

VEHICLE = ROOT / "config/real/vehicle.yaml"




def _load(play=None):
    from forklift_core.plant.real_vehicle import chassis_path_from

    data = yaml.safe_load(VEHICLE.read_text())
    chassis = yaml.safe_load(chassis_path_from(VEHICLE, data).read_text())
    if play is not None:
        data["steering_control"]["play_compensation"] = play
    return real_vehicle_from_mapping(data, chassis)


def test_the_operating_file_has_no_entry_and_no_model():
    v = load_real_vehicle(VEHICLE)
    assert "play_compensation" not in v.steering_control
    assert RealKinematics(v).play is None


def test_an_entry_loads_and_the_kinematics_builds_the_model():
    v = _load(entry())
    kin = RealKinematics(v)
    assert isinstance(kin.play, RealPlayModel)
    assert kin.play.comp.half_up_rad == pytest.approx(0.040) and not kin.play.active
    assert v.calibration_id == load_real_vehicle(VEHICLE).calibration_id  # host only: not in the calibration id


@pytest.mark.parametrize("bad", [
    {"half_up_rad": 0.07},
    {"mode": "learn"},
    {"provenance": {"source": "x", "measured": False, "until": "y"}},
    {"conditions": ["sideways"]},
])
def test_an_incomplete_entry_refuses_the_file(bad):
    with pytest.raises(ValueError):
        _load(entry(**bad))


def test_the_presteer_target_turns_one_full_play_toward_the_centre_and_is_kept():
    v = _load(entry())
    p = RealPlayModel(play_for_vehicle(entry(), v))
    p.segment(direction=1, loaded=False)
    p.measured(0.10)
    t = p.presteer_target(0.10)
    need = p.comp.full_play_upper_rad + 0.020
    assert t == pytest.approx(0.10 - need)  # toward the centre
    p.measured(0.09)
    assert p.presteer_target(0.09) == pytest.approx(t)  # kept from its start
    q = 0.09
    while not p.contact_known:
        q -= 0.005
        p.measured(q)
    assert q >= t - 1e-9 and p.presteer_target(q) is None


def test_the_presteer_goes_the_way_with_room_near_an_end():
    v = _load(entry())
    p = RealPlayModel(play_for_vehicle(entry(), v))
    p.segment(direction=1, loaded=False)
    end = p.comp.mechanism_end_rad - float(v.steering_control["command_margin_rad"])
    m = -end + 0.02  # little room toward the left end: the presteer goes right
    p.measured(m)
    t = p.presteer_target(m)
    assert t > m and t == pytest.approx(m + p.comp.full_play_upper_rad + 0.020)


def test_no_presteer_while_off_or_known():
    v = _load(entry())
    p = RealPlayModel(play_for_vehicle(entry(), v))
    p.measured(0.0)
    assert p.presteer_target(0.0) is None  # off (no segment yet)
    p.segment(direction=-1, loaded=True)  # not listed
    assert p.presteer_target(0.0) is None


def test_a_lost_reading_restarts_the_presteer_from_the_new_reading():
    v = _load(entry())
    p = RealPlayModel(play_for_vehicle(entry(), v))
    p.segment(direction=1, loaded=False)
    p.measured(0.10)
    p.presteer_target(0.10)
    p.lost()
    p.measured(-0.20)
    assert p.presteer_target(-0.20) == pytest.approx(-0.20 + p.comp.full_play_upper_rad + 0.020)


# --- D1's outline margin (Codex plan review 6 P1) -----------------------------------------------------------------
STOP = SimpleNamespace(latency_s=0.5, decel_mps2=0.5, margin_m=0.05,
                       distance_m=lambda v: abs(v) * 0.5 + v * v / 1.0 + 0.05)
FP = [SimpleNamespace(front_m=1.29, rear_m=0.17, half_width_m=0.36)]


def _deviation(v, e, speed):
    s = STOP.distance_m(speed)
    r = max(math.hypot(max(f.front_m, f.rear_m), f.half_width_m) for f in FP)
    return (s * s / 2 + r * s) * v.steering.max_curvature_change(e)


def test_the_outline_check_passes_a_small_error_and_refuses_a_large_one():
    v = _load(entry())
    ok = play_for_vehicle(entry(evidence={**entry()["evidence"], "e_up_rad": 0.005, "e_down_rad": 0.004}), v)
    assert _deviation(v, 0.005, 0.15) <= 0.01
    assert play_outline_refusal(ok, v.steering, STOP, envelope_m=0.01, footprints=FP, max_speed_mps=0.15) is None
    bad = play_for_vehicle(entry(evidence={**entry()["evidence"], "e_up_rad": 0.004, "e_down_rad": 0.040}), v)
    assert _deviation(v, 0.040, 0.15) > 0.01
    why = play_outline_refusal(bad, v.steering, STOP, envelope_m=0.01, footprints=FP, max_speed_mps=0.15)
    assert why is not None and why.startswith("play_compensation_outline:")


def test_a_reversal_mid_presteer_moves_the_target_with_the_restarted_run():
    """Codex PR-2a r1 P2: 0.100 -> 0.050 -> 0.056 -> 0.010 restarted the run; the target follows it so the motor
    still crosses one full play from the run's own start."""
    v = _load(entry())
    p = RealPlayModel(play_for_vehicle(entry(), v))
    p.segment(direction=1, loaded=False)
    for q in (0.100, 0.050, 0.056, 0.010):
        p.measured(q)
        t = p.presteer_target(q)
    assert not p.contact_known
    assert t == pytest.approx(0.056 - p.comp.full_play_upper_rad - 0.020)
    q = 0.010
    while not p.contact_known:
        q -= 0.005
        p.measured(q)
        assert q >= t - 1e-9
    assert p.presteer_target(q) is None


def test_an_empty_key_refuses_the_file():
    with pytest.raises(ValueError):
        _load({})
    from forklift_core.plant.real_vehicle import chassis_path_from

    data = yaml.safe_load(VEHICLE.read_text())
    chassis = yaml.safe_load(chassis_path_from(VEHICLE, data).read_text())
    data["steering_control"]["play_compensation"] = None
    with pytest.raises(ValueError, match="empty"):
        real_vehicle_from_mapping(data, chassis)


def test_outside_the_auto_range_after_the_presteer():
    v = _load(entry())
    p = RealPlayModel(play_for_vehicle(entry(), v))
    p.segment(direction=1, loaded=False)
    q = 0.45
    p.measured(q)
    while not p.contact_known:
        q -= 0.005
        p.measured(q)
    assert p.outside_auto(q)  # the wheel near 0.39: past the AUTO cap's 0.2326
    while p.outside_auto(q):
        q -= 0.005
        p.measured(q)
    assert p.wheel(q) <= p.comp.auto_angle_range[1] + 0.005


def test_a_narrow_auto_range_settles_on_its_middle():
    """Codex PR-2a r3 P2: AUTO angles of about +-0.0065 rad leave no room 0.020 inside: the settle target is the
    middle, inside the range."""
    v = _load(entry())
    c = play_for_vehicle(entry(), v)
    import dataclasses

    p = RealPlayModel(dataclasses.replace(c, auto_angle_range=(-0.0065, 0.0065)))
    assert p.settle_target(-0.3) == pytest.approx(0.0) and p.settle_target(0.3) == pytest.approx(0.0)


def test_the_outline_check_counts_the_settle_band():
    from forklift_core.plant.real_play import SETTLE_BAND_RAD

    v = _load(entry())
    e = 0.012  # passes alone (7.1 mm at R 1.339), fails with the 5 mrad band (8.9 mm < 10 at R 1.339, so use 1.514)
    fp = [SimpleNamespace(front_m=1.39, rear_m=0.17, half_width_m=0.6)]
    comp = play_for_vehicle(entry(evidence={**entry()["evidence"], "e_up_rad": e, "e_down_rad": e}), v)
    s = STOP.distance_m(0.15)
    r = math.hypot(1.39, 0.6)
    alone = (s * s / 2 + r * s) * v.steering.max_curvature_change(e)
    banded = (s * s / 2 + r * s) * v.steering.max_curvature_change(e + SETTLE_BAND_RAD)
    env = (alone + banded) / 2
    assert play_outline_refusal(comp, v.steering, STOP, envelope_m=env, footprints=fp, max_speed_mps=0.15) is not None


def test_an_unmeasured_entry_widens_the_permits_outline_by_its_error_a_measured_one_is_refused():
    """Codex 2026-12-17 P1: the permit walks one arc with 10 mm around it; what a guess may turn the wheels wrong by is
    added to it, so the forks stay inside what was checked."""
    from forklift_core.live.real_run import play_outline_envelope

    kw = dict(envelope_m=0.01, footprints=FP, max_speed_mps=0.15)
    big = {**entry()["evidence"], "e_up_rad": 0.045, "e_down_rad": 0.045}
    v = _load(entry())
    guess = play_for_vehicle(entry(half_up_rad=0.045, half_down_rad=0.045, full_play_upper_rad=0.117,
                                   evidence={**big, "cross_check": None},
                                   provenance={"source": "x", "measured": False, "until": "y"}), v)
    why, envelope = play_outline_envelope(guess, v.steering, STOP, **kw)
    assert why is None and envelope == pytest.approx(_deviation(v, 0.045 + 0.005, 0.15)) and envelope > 0.02
    assert play_outline_envelope(guess, v.steering, STOP, **{**kw, "envelope_m": 0.2}) == (None, 0.2)  # never narrower
    why, envelope = play_outline_envelope(play_for_vehicle(entry(evidence=big), v), v.steering, STOP, **kw)
    assert why.startswith("play_compensation_outline:") and envelope == 0.01
    small = {**entry()["evidence"], "e_up_rad": 0.005, "e_down_rad": 0.004}
    assert play_outline_envelope(play_for_vehicle(entry(evidence=small), v), v.steering, STOP, **kw) == (None, 0.01)


DATA = {"lift_target_m": 0.1, "lift_rate_mps": 0.05, "drive_acceleration_mps2": 0.1, "withdraw_speed_mps": 0.05}
EMPTY, LOADED = ["unloaded_forward", "unloaded_reverse"], ["loaded_forward", "loaded_reverse"]


def _planned(conditions=None, **over):
    from forklift_core.live.real_run import loaded_planning, planning_settings
    from forklift_core.plant.kinematics import RealKinematics

    v = _load(None if conditions is None else entry(conditions=conditions, **over))
    kin = RealKinematics(v)
    settings, planner, cap = planning_settings(DATA, kin)
    return v, settings, planner, cap, loaded_planning(planner, kin)


def test_the_planner_first_tries_0_02_rad_inside_the_auto_cap():
    """docs/validation/2026-12-17-curvature-room: planned at the cap itself, a cusp missed by 3 deg left a return 20 cm and
    9 deg off (ws1 29782, no play), and an entry 0.0135 short another 26 cm (29709). The follower keeps the whole range."""
    v, settings, planner, cap, _ = _planned()
    assert planner.curvature_limit_inv_m == cap == settings["tracker_curvature_inv_m"]
    s = v.steering
    assert planner.margin_ratio * cap == pytest.approx(min(s.curvature(s.angle(cap) - 0.02), -s.curvature(s.angle(-cap) + 0.02)))
    assert 0.9 < planner.margin_ratio < 0.92


def test_the_carry_has_the_room_only_where_the_compensation_was_measured_with_the_pallet_on():
    """Lead 2026-12-17, Codex P2: a carry driven with the compensation off is planned as before."""
    for conditions in (None, EMPTY, ["loaded_forward"]):
        _, _, planner, cap, loaded = _planned(conditions)
        assert planner.margin_ratio is not None
        assert set(loaded) == {"loaded_planner_config", "loaded_travel_config"}, conditions
        for c in loaded.values():
            assert c.margin_ratio is None and c.curvature_limit_inv_m == cap
    _, _, planner, _, loaded = _planned(EMPTY + LOADED)
    assert planner.margin_ratio is not None and loaded == {}


def test_an_auto_range_without_the_room_is_planned_as_before():
    """Codex 2026-12-17 P2: AUTO's range may end less than 0.02 rad from straight; the run is prepared all the same."""
    from forklift_core.live.real_run import planning_margin_ratio

    s = _load(None).steering
    for k in (0.001, 0.01, 0.02):
        assert planning_margin_ratio(s, k) is None, k
    assert 0.0 < planning_margin_ratio(s, 0.1) < 1.0
    # the table itself ending there, on both sides or one (round 2 P2-3): off the table there is no curvature to take
    for low, high in ((0.014, 0.014), (0.014, 0.23), (0.23, 0.014)):
        table = replace(s, kind="table", angles_rad=(-low, 0.0, high), curvatures_inv_m=(-low / 1.5, 0.0, high / 1.5))
        assert planning_margin_ratio(table, min(low, high) / 1.5 * 0.9) is None
    # exactly 0.02 rad from a straight that is not 0: nothing is left by the rounding (round 3)
    table = replace(s, kind="table", angles_rad=(-0.3, 0.032, 0.0551), curvatures_inv_m=(-0.35, 0.0, 0.035))
    cap = float(table.curvature(0.052))
    for k in range(-8, 9):
        assert planning_margin_ratio(table, cap + k * math.ulp(cap)) != 0.0, k


def test_the_map_and_the_start_check_the_route_the_truck_will_drive(monkeypatch):
    """Codex 2026-12-17 round 2 P2-2: the carry without a loaded compensation is planned without the room, so the map's
    route and ``check_plan`` are too (7.998 m shown against 7.699 m driven)."""
    from types import SimpleNamespace

    from forklift_core.live import real_run as rr
    from forklift_core.planning import pallet_mission as pm
    from forklift_core.planning import placement_check as pc

    _, _, planner, _, loaded = _planned(EMPTY)
    want = {"transport_travel_config": loaded["loaded_travel_config"]}
    assert rr.loaded_route(loaded) == want and rr.loaded_route({}) == {}
    seen = []
    monkeypatch.setattr(pm, "plan_transport", lambda *a, **k: seen.append(k) or pm.MissionPlan(False, "x:y"))
    monkeypatch.setattr(pc, "plan_transport", pm.plan_transport)
    monkeypatch.setattr(rr.asm, "scenario_of", lambda cfg: pm.TransportScenario(
        0, pm.Pose2D(0, 0, 0), pm.PalletSite(2, 0, 0), pm.PalletSite(3, 1, 0), (), pm.Bounds(-1, 4, -1, 4)))
    cfg = SimpleNamespace(check_pallet_pose=(2, 0, 0), destination=(3, 1, 0), start_rear=(0, 0, 0), wait_pose=(0, 0, 0))
    rr.check_plan(cfg, planner, pm.SyntheticMissionGeometry(), None, loaded)
    pc.check_route((2, 0, 0), (3, 1, 0), (0, 0, 0), (0, 0, 0), geometry=None, bounds=None, occupancy=None,
                   planner=planner, loaded=want["transport_travel_config"])
    assert [k["transport_travel_config"] for k in seen] == [want["transport_travel_config"]] * 2
