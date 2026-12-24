"""K6 real-vehicle drive conversion (docs/plans/2026-11-11-sim-to-real-bringup.md P0-6)."""

import copy
import math
from pathlib import Path

import numpy as np
import pytest

from forklift_core.control.path_tracking import AckermannGeometry, ackermann_command
from forklift_core.localization.wheel_odometry import (
    AckermannOdometryGeometry,
    advance_arc,
    integrate_wheel_odometry_increments,
)
from forklift_core.plant.real_vehicle import (
    DriveRefusal,
    RealOdometry,
    RearDrive,
    load_real_vehicle,
    real_vehicle_from_mapping,
    rear_drive_command,
)

REPO = Path(__file__).resolve().parents[3]
VEHICLE_YAML = REPO / "config" / "real" / "vehicle.yaml"
CHASSIS = {"dimensions": {"front_axle_x_m": 0.32, "rear_axle_x_m": -0.34, "wheel_radius_m": 0.125,
                          "wheel_track_m": 0.53},
           "assumptions": {"steering_limit_rad": 0.2617993878}}
PROV = {"source": "test", "measured": False, "until": "S2"}


def mapping(**over):
    data = {
        "schema": "real_vehicle/1",
        "wheel_counts": {side: {"motor_counts_per_rev": 4096, "gear_ratio": 80.0, "provenance": PROV}
                         for side in ("left", "right")},
        "wheel_radius": {"left": None, "right": None, "provenance": PROV},
        "steering_map": {"kind": "ideal_bicycle", "provenance": PROV},
        "wheel_rate_limit": {"rad_s": 8.0, "provenance": PROV},
        "steering_control": {"steering_rate_rad_s": 1.0, "creep_threshold_rad": 0.05, "presteer_threshold_rad": 0.02,
                             "straight_threshold_rad": 0.01, "command_margin_rad": 0.0031, "provenance": PROV},
        "teleop_speed_limit": {"mps": 0.2, "provenance": PROV},
        "encoder_jump_limit": {side: {"rad_s": 21.3, "provenance": PROV} for side in ("left", "right")},
    }
    data.update(over)
    return data


@pytest.fixture
def cfg():
    return real_vehicle_from_mapping(mapping(), CHASSIS)


def test_repository_config_resolves_the_chassis_model_and_the_user_estimate():
    c = load_real_vehicle(VEHICLE_YAML)
    assert c.counts_per_wheel_rev == pytest.approx((409600.0, 409600.0))
    assert c.wheelbase_m == pytest.approx(0.66)
    assert c.track_m == pytest.approx(0.53)
    assert c.wheel_radius_m == (0.127, 0.127)  # S8, two taped runs (docs/validation/2026-12-21-wheel-radius.md)
    assert c.wheel_rate_limit_rad_s == 8.0
    # 2026-12-08 truck (user): a table to +-45 deg so the teleop reaches the mechanism ends, tan(q) / 0.66; AUTO keeps
    # the old map's command range through steering_control.auto_curvature_inv_m (the inner wheel at the model's 15 deg)
    assert c.steering.kind == "table"
    assert c.steering.curvature_range[1] == pytest.approx(1.51515, abs=1e-6)
    assert c.steering.angle_range[1] == pytest.approx(0.78540, abs=1e-6)
    assert c.auto_command_curvature_range[1] == pytest.approx(0.3616, abs=1e-6)
    assert c.provenance["wheel_counts.left"]["source"] == "user_confirmed_2026-12-21"
    assert c.provenance["wheel_counts.left"]["measured"] is True


def test_loading_does_not_depend_on_the_working_directory(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    assert load_real_vehicle(VEHICLE_YAML).counts_per_wheel_rev[0] == pytest.approx(409600.0)


def test_measured_counts_per_wheel_rev_may_be_fractional():
    counts = {side: {"counts_per_wheel_rev": 326041.6, "provenance": PROV} for side in ("left", "right")}
    c = real_vehicle_from_mapping(mapping(wheel_counts=counts), CHASSIS)
    assert c.counts_per_wheel_rev == (326041.6, 326041.6)


def test_effective_radius_per_side_overrides_the_nominal():
    radius = {"left": 0.124, "right": 0.1255, "provenance": PROV}
    assert real_vehicle_from_mapping(mapping(wheel_radius=radius), CHASSIS).wheel_radius_m == (0.124, 0.1255)


@pytest.mark.parametrize("bad", [
    {"schema": "real_vehicle/2"},
    {"wheel_counts": {"left": {"motor_counts_per_rev": 4096, "gear_ratio": 80.0, "counts_per_wheel_rev": 1.0,
                               "provenance": PROV},
                      "right": {"counts_per_wheel_rev": 1.0, "provenance": PROV}}},
    {"wheel_counts": {"left": {"provenance": PROV}, "right": {"counts_per_wheel_rev": 1.0, "provenance": PROV}}},
    {"wheel_counts": {"left": {"counts_per_wheel_rev": 0.0, "provenance": PROV},
                      "right": {"counts_per_wheel_rev": 1.0, "provenance": PROV}}},
    {"wheel_counts": {"left": {"counts_per_wheel_rev": 1.0},
                      "right": {"counts_per_wheel_rev": 1.0, "provenance": PROV}}},
    {"wheel_rate_limit": {"rad_s": float("nan"), "provenance": PROV}},
    {"steering_map": {"kind": "table", "points": [[-0.2, -0.3], [0.0, 0.0], [0.0, 0.1]], "provenance": PROV}},
    {"steering_map": {"kind": "table", "points": [[-0.2, 0.3], [0.2, -0.3]], "provenance": PROV}},
    {"steering_map": {"kind": "table", "points": [[0.0, 0.0]], "provenance": PROV}},
    {"steering_map": {"kind": "spline", "provenance": PROV}},
    {"extra": 1},
    {"encoder_jump_limit": {"left": {"rad_s": 21.3, "provenance": PROV},
                            "right": {"rad_s": 8.0, "provenance": PROV}}},  # not above the operating limit
    {"encoder_jump_limit": {"left": {"rad_s": float("inf"), "provenance": PROV},
                            "right": {"rad_s": 21.3, "provenance": PROV}}},
    {"encoder_jump_limit": {"left": {"rad_s": 21.3}, "right": {"rad_s": 21.3, "provenance": PROV}}},
    {"encoder_jump_limit": {"left": {"rad_s": 21.3, "provenance": PROV}}},
    {"encoder_jump_limit": {"rad_s": 21.3, "provenance": PROV}},  # one value for both: each side states its own
    {"encoder_jump_limit": {side: {"rad_s": 200.0, "provenance": PROV} for side in ("left", "right")}},  # gap < 2 ms
    {"encoder_jump_limit": {"left": {"rad_s": 21.3, "provenance": {**PROV, "measured": True}},
                            "right": {"rad_s": 30.0, "provenance": PROV}}},  # unmeasured R not L's rate
])
def test_malformed_configs_are_refused(bad):
    with pytest.raises(ValueError):
        real_vehicle_from_mapping(mapping(**bad), CHASSIS)


def test_straight_drive_runs_both_wheels_alike(cfg):
    d = rear_drive_command(0.5, 0.0, cfg)
    assert isinstance(d, RearDrive)
    assert d.left_wheel_rad_s == pytest.approx(4.0) and d.right_wheel_rad_s == pytest.approx(4.0)
    assert d.steering_rad == 0.0 and not d.speed_limited


@pytest.mark.parametrize("speed,kappa", [(0.3, 0.2), (-0.25, -0.3), (0.4, 0.36), (-0.1, 0.1)])
def test_rear_rates_and_curvature_match_the_sim_conversion_below_saturation(cfg, speed, kappa):
    d = rear_drive_command(speed, kappa, cfg)
    sim = ackermann_command(speed, kappa, AckermannGeometry(0.66, 0.53, 0.125, 0.2617993878, 8.0))
    assert d.curvature_inv_m == pytest.approx(sim.curvature_inv_m)
    assert d.speed_mps == pytest.approx(sim.speed_mps)
    assert (d.left_wheel_rad_s, d.right_wheel_rad_s) == pytest.approx(sim.wheel_rates_rad_s[2:])
    assert math.tan(d.steering_rad) / 0.66 == pytest.approx(kappa)  # ideal map: q is the bicycle angle


def test_speed_saturation_keeps_curvature_and_scales_both_wheels(cfg):
    kmax = cfg.steering.curvature_range[1]
    d = rear_drive_command(5.0, kmax, cfg)
    assert d.speed_limited and d.curvature_inv_m == kmax
    assert max(abs(d.left_wheel_rad_s), abs(d.right_wheel_rad_s)) == pytest.approx(8.0)
    assert d.right_wheel_rad_s / d.left_wheel_rad_s == pytest.approx((1 + kmax * 0.265) / (1 - kmax * 0.265))
    # Rear wheels only: a looser limit than the sim's four-wheel one (intended difference).
    assert d.speed_mps == pytest.approx(0.911465, abs=1e-6)
    sim = ackermann_command(5.0, kmax, AckermannGeometry(0.66, 0.53, 0.125, 0.2617993878, 8.0))
    assert sim.speed_mps == pytest.approx(0.890083, abs=1e-6)
    r = rear_drive_command(-5.0, -kmax, cfg)
    assert r.speed_mps == pytest.approx(-0.911465, abs=1e-6) and r.left_wheel_rad_s < 0


def test_infeasible_curvature_is_refused_not_slowed(cfg):
    kmax = cfg.steering.curvature_range[1]
    out = rear_drive_command(0.1, kmax * 1.001, cfg)
    assert isinstance(out, DriveRefusal)
    assert out.reason == "curvature_infeasible"
    assert out.requested_curvature_inv_m == pytest.approx(kmax * 1.001)
    assert out.curvature_range == cfg.steering.curvature_range
    edge = rear_drive_command(0.1, kmax + 1e-12, cfg)  # numerical noise at the edge is normalised
    assert isinstance(edge, RearDrive) and edge.curvature_inv_m == kmax
    assert isinstance(rear_drive_command(0.0, -kmax * 1.5, cfg), DriveRefusal)


def test_table_map_may_be_asymmetric_and_is_inverted(cfg):
    table = {"kind": "table", "points": [[-0.30, -0.33], [0.0, 0.0], [0.20, 0.25], [0.28, 0.36]],
             "provenance": PROV}
    c = real_vehicle_from_mapping(mapping(steering_map=table), CHASSIS)
    assert c.steering.curvature_range == (-0.33, 0.36)
    assert c.steering.angle_range == (-0.30, 0.28)
    d = rear_drive_command(0.2, 0.125, c)
    assert d.steering_rad == pytest.approx(0.10)
    assert c.steering.curvature(0.24) == pytest.approx(0.305)
    assert c.steering.curvature(0.29) is None  # outside the table: no extrapolation
    assert isinstance(rear_drive_command(0.2, -0.34, c), DriveRefusal)


def test_non_finite_requests_raise(cfg):
    with pytest.raises(ValueError):
        rear_drive_command(float("nan"), 0.0, cfg)
    with pytest.raises(ValueError):
        rear_drive_command(0.1, float("inf"), cfg)


def odo(cfg, **kw):
    return RealOdometry(cfg, max_gap_s=kw.pop("max_gap_s", 0.1), **kw)


def test_straight_counts_give_distance(cfg):
    o = odo(cfg)
    first = o.update(0, 7, 0, 0, 0.0)
    assert not first.integrated and not first.continuity_broken
    step = o.update(10_000, 7, 327680, 327680, 0.0)
    assert step.integrated and step.pose == pytest.approx((2 * math.pi * 0.125, 0.0, 0.0))


def test_counts_wrap_modulo_2_32(cfg):
    o = odo(cfg)
    o.update(0, 1, 2**31 - 100, 2**31 - 100, 0.0)
    step = o.update(10_000, 1, -(2**31) + 100, -(2**31) + 100, 0.0)  # +200 counts across the i32 boundary
    assert step.pose[0] == pytest.approx(200 * 2 * math.pi / 327680 * 0.125)


def test_boot_change_rereferences_without_a_jump(cfg):
    o = odo(cfg)
    o.update(0, 1, 0, 0, 0.0)
    o.update(10_000, 1, 1000, 1000, 0.0)
    x = o.pose[0]
    step = o.update(5_000, 2, 5, 5, 0.0)  # new boot: time and counts restart
    assert step.continuity_broken and step.reason == "boot_changed" and not step.integrated
    assert o.pose[0] == x
    nxt = o.update(15_000, 2, 105, 105, 0.0)
    assert nxt.integrated and o.pose[0] == pytest.approx(x + 100 * 2 * math.pi / 327680 * 0.125)


@pytest.mark.parametrize("bad", [float("nan"), float("inf"), 0.30])
def test_invalid_steering_breaks_the_reference_and_the_gap_is_not_integrated(cfg, bad):
    o = odo(cfg)
    o.update(0, 1, 0, 0, 0.0)
    o.update(10_000, 1, 1000, 1000, 0.0)
    x = o.pose[0]
    lost = o.update(20_000, 1, 2000, 2000, bad)  # 0.30 rad is outside the ideal map's range
    assert lost.continuity_broken and lost.reason == "steering_invalid" and not lost.integrated
    back = o.update(30_000, 1, 9000, 9000, 0.0)  # recovery sample only re-references
    assert not back.integrated and back.reason == "rereference" and o.pose[0] == x
    assert o.update(40_000, 1, 9100, 9100, 0.0).integrated


def test_long_gaps_break_the_reference(cfg):
    o = odo(cfg, max_gap_s=0.05)
    o.update(0, 1, 0, 0, 0.0)
    step = o.update(60_000, 1, 1000, 1000, 0.0)
    assert step.continuity_broken and step.reason == "gap" and o.pose == (0.0, 0.0, 0.0)


def test_non_increasing_time_is_ignored(cfg):
    o = odo(cfg)
    o.update(10_000, 1, 0, 0, 0.0)
    step = o.update(10_000, 1, 500, 500, 0.0)
    assert step.reason == "time_not_increasing" and not step.integrated and not step.continuity_broken
    assert o.update(20_000, 1, 1000, 1000, 0.0).pose[0] == pytest.approx(1000 * 2 * math.pi / 327680 * 0.125)


def test_matches_the_sim_integrator_with_changing_steering(cfg):
    """Same counts and a varying curvature: the real path (one mechanism angle) and the sim path (two
    front wheel angles of the same curvature) integrate the same poses (end-point mean curvature)."""
    n = 400
    t_us = np.arange(n) * 10_000
    kappa = 0.3 * np.sin(np.linspace(0, 3 * math.pi, n))
    counts = np.cumsum(np.r_[0, np.full(n - 1, 900)])
    o = odo(cfg)
    real = np.array([o.update(int(t), 3, int(c), int(c), math.atan(0.66 * k)).pose
                     for t, c, k in zip(t_us, counts, kappa, strict=True)])
    h = 0.265
    front = np.c_[np.arctan(0.66 * kappa / (1 - kappa * h)), np.arctan(0.66 * kappa / (1 + kappa * h))]
    inc = np.r_[0, np.diff(counts)] * 2 * math.pi / 327680
    sim = integrate_wheel_odometry_increments(t_us / 1e6, np.c_[inc, inc], front,
                                              AckermannOdometryGeometry(0.66, 0.53, 0.125))
    assert real == pytest.approx(sim, abs=1e-9)


def test_calibration_id_follows_the_resolved_values(cfg):
    same = real_vehicle_from_mapping(mapping(), copy.deepcopy(CHASSIS))
    assert same.calibration_id == cfg.calibration_id and len(cfg.calibration_id) == 16
    counts = {side: {"motor_counts_per_rev": 4096, "gear_ratio": 79.6, "provenance": PROV}
              for side in ("left", "right")}
    assert real_vehicle_from_mapping(mapping(wheel_counts=counts), CHASSIS).calibration_id != cfg.calibration_id
    prov = {"source": "other", "measured": False, "until": "S2"}
    other = mapping(wheel_rate_limit={"rad_s": 8.0, "provenance": prov})
    assert real_vehicle_from_mapping(other, CHASSIS).calibration_id == cfg.calibration_id  # values only


def test_the_lift_section_enters_the_calibration_id(cfg):
    """Lift multi-turn plan 2.7: an absent or null section is the provisional one; the whole section, its measured
    marks included, is hashed."""
    from forklift_core.plant.real_lift import provisional_section

    assert real_vehicle_from_mapping(mapping(lift=None), CHASSIS).calibration_id == cfg.calibration_id
    explicit = real_vehicle_from_mapping(mapping(lift=provisional_section()), CHASSIS)
    assert explicit.calibration_id == cfg.calibration_id and explicit.lift.section == cfg.lift.section
    sec = provisional_section()
    sec["max_duty_e4"]["value"] = 1500
    assert real_vehicle_from_mapping(mapping(lift=sec), CHASSIS).calibration_id != cfg.calibration_id
    sec = provisional_section()
    sec["turns_per_m"]["provenance"]["measured"] = True
    assert real_vehicle_from_mapping(mapping(lift=sec), CHASSIS).calibration_id != cfg.calibration_id
    sec = provisional_section()
    sec["calibration_id"] = "lift-2026-12-10"
    assert real_vehicle_from_mapping(mapping(lift=sec), CHASSIS).calibration_id != cfg.calibration_id
    with pytest.raises(ValueError):
        real_vehicle_from_mapping(mapping(lift={"turns_per_m": 4.0}), CHASSIS)


@pytest.mark.parametrize("table", [False, True])
def test_map_ends_survive_the_float32_wire(cfg, table):
    """The MCU reports q as an f32: a STATE at the map's end must not read as invalid (Codex K6 round 2)."""
    if table:
        sm = {"kind": "table", "points": [[-0.3000001, -0.33], [0.0, 0.0], [0.2800003, 0.36]], "provenance": PROV}
        cfg = real_vehicle_from_mapping(mapping(steering_map=sm), CHASSIS)
    for end in cfg.steering.angle_range:
        wire = float(np.float32(end))
        assert wire != end  # the case is real for these ends
        assert cfg.steering.curvature(wire) == pytest.approx(cfg.steering.curvature(end))
        o = odo(cfg)
        o.update(0, 1, 0, 0, wire)
        assert o.update(10_000, 1, 100, 100, wire).integrated
    beyond = cfg.steering.angle_range[1] * (1 + 1e-5)
    assert cfg.steering.curvature(beyond) is None


def test_the_operating_run_carries_the_counts_over_a_gap(cfg):
    whole, cut = odo(cfg, max_gap_s=0.05), odo(cfg, max_gap_s=0.05, carry_gaps=True)
    for k in range(101):
        whole.update(k * 10_000, 1, 40 * k, 40 * k, 0.2)
        if k in (0, 100):
            step = cut.update(k * 10_000, 1, 40 * k, 40 * k, 0.2)
    assert step.integrated and not step.continuity_broken and step.reason == "carried"
    assert cut.pose == pytest.approx(whole.pose, abs=1e-9) and cut.pose[0] > 0
    assert cut.carried[0] == pytest.approx(1.0) and cut.carried[1] > 0
    assert cut.update(2_000_000, 2, 9999, 9999, 0.2).reason == "boot_changed"
    cut.update(2_010_000, 2, 9999, 9999, 0.2, encoder_cut=True)
    assert cut.update(4_000_000, 2, 19999, 19999, 0.2).reason == "rereference"  # the counts were cut: nothing to carry


def test_a_valid_sample_ending_a_gap_is_the_next_reference(cfg):
    o = odo(cfg, max_gap_s=0.05)
    o.update(0, 1, 0, 0, 0.0)
    assert o.update(60_000, 1, 1000, 1000, 0.0).reason == "gap"
    nxt = o.update(70_000, 1, 1100, 1100, 0.0)
    assert nxt.integrated and o.pose[0] == pytest.approx(100 * 2 * math.pi / 327680 * 0.125)


@pytest.mark.parametrize("speed,kappa", [(0.4, 0.25), (-0.3, -0.2), (5.0, 0.3), (-5.0, 0.1)])
def test_unequal_sides_round_trip_through_counts(speed, kappa):
    """Different radii and count scales per side: the commanded rates, turned into counts, integrate back
    to the commanded (applied) speed and curvature."""
    counts = {"left": {"counts_per_wheel_rev": 326000.0, "provenance": PROV},
              "right": {"counts_per_wheel_rev": 328500.5, "provenance": PROV}}
    radius = {"left": 0.124, "right": 0.1262, "provenance": PROV}
    c = real_vehicle_from_mapping(mapping(wheel_counts=counts, wheel_radius=radius), CHASSIS)
    d = rear_drive_command(speed, kappa, c)
    assert isinstance(d, RearDrive)
    assert max(abs(d.left_wheel_rad_s), abs(d.right_wheel_rad_s)) <= 8.0 + 1e-12
    u_l, u_r = d.left_wheel_rad_s * 0.124, d.right_wheel_rad_s * 0.1262
    assert (u_l + u_r) / 2 == pytest.approx(d.speed_mps)
    assert (u_r - u_l) / (0.53 * d.speed_mps) == pytest.approx(d.curvature_inv_m)
    o = odo(c)
    dt = 0.01
    o.update(0, 1, 0, 0, d.steering_rad)
    n = 100
    for k in range(1, n + 1):
        cl = round(d.left_wheel_rad_s * k * dt * 326000.0 / (2 * math.pi))
        cr = round(d.right_wheel_rad_s * k * dt * 328500.5 / (2 * math.pi))
        o.update(k * 10_000, 1, cl, cr, d.steering_rad)
    expected = advance_arc(0.0, 0.0, 0.0, d.speed_mps * n * dt, d.curvature_inv_m)
    assert o.pose == pytest.approx(expected, abs=2e-5)


def test_the_optional_steering_control_keys():
    sc = {"steering_rate_rad_s": 1.0, "creep_threshold_rad": 0.05, "presteer_threshold_rad": 0.02,
          "straight_threshold_rad": 0.01, "command_margin_rad": 0.0031, "provenance": PROV}
    c = real_vehicle_from_mapping(mapping(steering_control=sc), CHASSIS)
    assert c.auto_command_curvature_range == c.command_curvature_range  # absent: the map's own
    c = real_vehicle_from_mapping(mapping(steering_control={**sc, "auto_curvature_inv_m": 0.2,
                                                            "teleop_creep_threshold_rad": 10.0}), CHASSIS)
    assert c.auto_command_curvature_range == pytest.approx((-0.2, 0.2))
    for bad in ({"auto_curvature_inv_m": 0.0}, {"teleop_creep_threshold_rad": -1.0}, {"teleop_curvature_rate_inv_m_s": 0.0}, {"other": 1.0}):
        with pytest.raises(ValueError):
            real_vehicle_from_mapping(mapping(steering_control={**sc, **bad}), CHASSIS)


def test_the_teleop_speed_limit_is_read_with_its_provenance():
    """Lead decision 2026-11-11 (truth audit 3a): teleop without SLAM under an encoder-judged cap, provisional to S5."""
    c = load_real_vehicle(VEHICLE_YAML)
    assert c.teleop_speed_limit_mps == 0.5  # user 2026-12-08 (was 0.2)
    assert c.provenance["teleop_speed_limit"]["until"] == "S5" and c.provenance["teleop_speed_limit"]["measured"] is False
    with pytest.raises(ValueError):
        real_vehicle_from_mapping(mapping(teleop_speed_limit={"mps": 0.0, "provenance": PROV}), CHASSIS)


def test_an_encoder_continuity_cut_breaks_the_odometry_and_the_next_sample_rereferences():
    """mcu-link/2 bits 17/22/23 (Codex PR review P2): nothing is integrated across them."""
    from forklift_core.plant.real_vehicle import RealOdometry, load_real_vehicle

    cfg = load_real_vehicle(Path(__file__).resolve().parents[3] / "config" / "real" / "vehicle.yaml")
    odo = RealOdometry(cfg, max_gap_s=0.5)
    odo.update(0, 1, 0, 0, 0.0)
    assert odo.update(10_000, 1, 1000, 1000, 0.0).integrated
    pose = odo.pose
    cut = odo.update(20_000, 1, 900_000, 900_000, 0.0, encoder_cut=True)  # a jump: those counts are not motion
    assert not cut.integrated and cut.continuity_broken and cut.reason == "encoder_continuity" and odo.pose == pose
    re = odo.update(30_000, 1, 901_000, 901_000, 0.0)
    assert not re.integrated and re.reason == "rereference" and odo.pose == pose
    assert odo.update(40_000, 1, 902_000, 902_000, 0.0).integrated


def test_the_encoder_jump_limit_is_the_bench_measurement_with_l_measured_and_r_taking_l():
    """2026-12-02 bench (user via the lead): L duty 1.0 unloaded at 12 V, 199.9 motor rev/s at most; 13 V x 1.25."""
    c = load_real_vehicle(VEHICLE_YAML)
    assert c.enc_jump_rad_s == 17.01
    assert c.enc_jump_rad_s == pytest.approx(199.9 * 13.0 / 12.0 * 2 * math.pi / 100.0 * 1.25, abs=0.05)
    assert c.provenance["encoder_jump_limit.left"]["measured"] is True
    right = c.provenance["encoder_jump_limit.right"]  # R is not measured: C12 asks for a lead exception
    assert right["measured"] is False and "left_applied" in right["source"]
    assert c.wheel_rate_limit_rad_s == 8.0  # the operating speed limit is apart from it


def test_the_encoder_bound_stays_on_the_motor_shaft_rate_whatever_the_counts_say():
    """The bound is a motor-shaft speed (216.6 rev/s at 13 V x 1.25, about 271 rev/s): a wheel_counts change at S2
    must recompute encoder_jump_limit from it (Codex encoder-limit r1 P2-2, r5), so each side's figure is pinned as a
    motor speed through its own gear ratio -- and the firmware's common bound (the larger side) covers both."""
    import yaml

    data = yaml.safe_load(VEHICLE_YAML.read_text())
    c = load_real_vehicle(VEHICLE_YAML)
    motor_rev_s = 216.6 * 1.25
    for i, side in enumerate(("left", "right")):
        rad_s = data["encoder_jump_limit"][side]["rad_s"]
        gear = data["wheel_counts"][side]["gear_ratio"]  # the repository states it (a counts-only form fails here)
        assert rad_s * gear / (2 * math.pi) == pytest.approx(motor_rev_s, rel=0.002)
        assert c.enc_jump_rad_s * gear / (2 * math.pi) >= motor_rev_s * 0.998


def test_the_larger_side_is_the_firmware_bound():
    lr = {"left": {"rad_s": 21.3, "provenance": PROV}, "right": {"rad_s": 22.0, "provenance": PROV}}
    assert real_vehicle_from_mapping(mapping(encoder_jump_limit=lr), CHASSIS).enc_jump_rad_s == 22.0


def test_the_read_gap_limit_keeps_the_largest_step_unfolded():
    """The firmware's fold check (drive_config_valid): gap x bound x counts/rev / 2pi <= 16383."""
    c = load_real_vehicle(VEHICLE_YAML)
    assert c.enc_gap_max_us == 14000
    for jump in (9.0, 15.0, 21.3, 40.0, 70.0):
        both = {side: {"rad_s": jump, "provenance": PROV} for side in ("left", "right")}
        g = real_vehicle_from_mapping(mapping(encoder_jump_limit=both), CHASSIS)
        steps = g.enc_gap_max_us * 1e-6 * jump * 327680.0 / (2 * math.pi)
        assert steps <= 16000.0 and g.enc_gap_max_us % 1000 == 0 and 2000 <= g.enc_gap_max_us <= 20000
    nine = {side: {"rad_s": 9.0, "provenance": PROV} for side in ("left", "right")}
    slow = real_vehicle_from_mapping(mapping(encoder_jump_limit=nine), CHASSIS)
    assert slow.enc_gap_max_us == 20000  # never above the earlier limit


def test_the_encoder_jump_limit_is_in_the_calibration_id():
    a = real_vehicle_from_mapping(mapping(), CHASSIS)
    up = {side: {"rad_s": 21.4, "provenance": PROV} for side in ("left", "right")}
    b = real_vehicle_from_mapping(mapping(encoder_jump_limit=up), CHASSIS)
    assert a.calibration_id != b.calibration_id


def test_an_unmeasured_side_takes_the_measured_sides_motor_shaft_rate_on_its_own_counts():
    """Codex encoder-limit r3: R unmeasured with a gear ratio of its own (60 against L's 80) copies L's motor-shaft
    rate, so its wheel figure is larger; L's wheel figure on R's counts is refused (it would bound R at 203 rev/s)."""
    counts = {"left": {"motor_counts_per_rev": 4096, "gear_ratio": 80.0, "provenance": PROV},
              "right": {"motor_counts_per_rev": 4096, "gear_ratio": 60.0, "provenance": PROV}}
    left = {"rad_s": 21.3, "provenance": {**PROV, "measured": True}}
    ok = real_vehicle_from_mapping(mapping(wheel_counts=counts, encoder_jump_limit={
        "left": left, "right": {"rad_s": 28.4, "provenance": PROV}}), CHASSIS)
    assert ok.enc_jump_rad_s == 28.4  # the larger side: the firmware's common bound covers both
    with pytest.raises(ValueError, match="motor-shaft rate"):
        real_vehicle_from_mapping(mapping(wheel_counts=counts, encoder_jump_limit={
            "left": left, "right": {"rad_s": 21.3, "provenance": PROV}}), CHASSIS)


def test_the_motor_shaft_speed_is_copied_whatever_each_sides_encoder_resolution():
    """Codex encoder-limit r4: L 2048 counts x 80, R 4096 x 60 -- the same motor speed is rad_s x gear ratio."""
    counts = {"left": {"motor_counts_per_rev": 2048, "gear_ratio": 80.0, "provenance": PROV},
              "right": {"motor_counts_per_rev": 4096, "gear_ratio": 60.0, "provenance": PROV}}
    left = {"rad_s": 42.6, "provenance": {**PROV, "measured": True}}
    ok = real_vehicle_from_mapping(mapping(wheel_counts=counts, encoder_jump_limit={
        "left": left, "right": {"rad_s": 56.8, "provenance": PROV}}), CHASSIS)
    assert ok.enc_jump_rad_s == 56.8
    with pytest.raises(ValueError, match="motor-shaft rate"):
        real_vehicle_from_mapping(mapping(wheel_counts=counts, encoder_jump_limit={
            "left": left, "right": {"rad_s": 28.4, "provenance": PROV}}), CHASSIS)


def test_an_encoder_cut_on_a_boots_first_sample_is_not_a_reference():
    """Codex C2a review P2: the first sample of a boot carrying an encoder cut breaks continuity too, and the next
    sample only re-references (nothing integrated from counts the MCU says are not continuous)."""
    from forklift_core.plant.real_vehicle import RealOdometry, load_real_vehicle

    cfg = load_real_vehicle(Path(__file__).resolve().parents[3] / "config" / "real" / "vehicle.yaml")
    for boots in ((1,), (1, 2)):
        odo = RealOdometry(cfg, max_gap_s=0.5)
        t = 0
        for b in boots[:-1]:
            odo.update(t, b, 0, 0, 0.0)
            t += 10_000
        first = odo.update(t, boots[-1], 900_000, 900_000, 0.0, encoder_cut=True)
        why = "encoder_continuity" if len(boots) == 1 else "boot_changed"  # a new boot breaks it anyway
        assert first.continuity_broken and not first.integrated and first.reason == why
        re = odo.update(t + 10_000, boots[-1], 901_000, 901_000, 0.0)
        assert not re.integrated and re.reason == "rereference" and odo.pose == (0.0, 0.0, 0.0)
        assert odo.update(t + 20_000, boots[-1], 902_000, 902_000, 0.0).integrated


def test_the_command_range_keeps_the_steering_margin_inside_the_map():
    """Transport plan PR-a (HIL full transport, ws1 job 24830): a target on the joint limit itself read one KTH
    count beyond it and the firmware latched STEER_OUT_OF_RANGE. Commands stay ``command_margin_rad`` inside each end;
    the map's own range stays the physical one (odometry, the encoder-speed watch)."""
    c = load_real_vehicle(VEHICLE_YAML)
    lo, hi = c.steering.angle_range
    m = c.steering_control["command_margin_rad"]
    assert m == pytest.approx(0.0031)
    klo, khi = c.command_curvature_range
    assert (klo, khi) == pytest.approx((c.steering.curvature(lo + m), c.steering.curvature(hi - m)))
    plo, phi = c.steering.curvature_range
    assert plo < klo < 0 < khi < phi


@pytest.mark.parametrize("margin", [0.0, -0.001, float("nan"), 0.3])
def test_a_command_margin_must_be_positive_and_leave_both_sides(margin):
    data = mapping()
    data["steering_control"] = {**data["steering_control"], "command_margin_rad": margin}
    with pytest.raises(ValueError):
        real_vehicle_from_mapping(data, CHASSIS)


def test_steering_control_names_the_command_margin():
    data = mapping()
    del data["steering_control"]["command_margin_rad"]
    with pytest.raises(ValueError, match="command_margin_rad"):
        real_vehicle_from_mapping(data, CHASSIS)


def test_a_table_map_keeps_straight_ahead_inside_the_command_range():
    """A table need not hold curvature(0) = 0 (Codex transport round 30 P2): the margin must leave q = 0's curvature's
    angle inside the command angles and a command curvature range with both signs."""
    data = mapping(steering_map={"kind": "table", "points": [[-0.02, -0.001], [0.02, 0.1]], "provenance": PROV})
    with pytest.raises(ValueError, match="command_margin_rad"):
        real_vehicle_from_mapping(data, CHASSIS)
    ok = mapping(steering_map={"kind": "table", "points": [[-0.2, -0.3], [0.0, 0.0], [0.2, 0.3]], "provenance": PROV})
    lo, hi = real_vehicle_from_mapping(ok, CHASSIS).command_curvature_range
    assert lo < 0 < hi


def test_wheel_duty_sign_is_one_source_for_firmware_and_host(cfg):
    """Teleop degraded parts plan 2.2/2.8: the wheels' duty_sign lives in vehicle.yaml (the firmware header and the
    host's polarity check read it); absent is (+1, +1), the old default, and leaves the calibration id as it was, a
    sign that differs from it enters the id (the driving direction changed)."""
    assert cfg.wheel_duty_sign == (1, 1)
    same = real_vehicle_from_mapping(mapping(wheel_duty_sign={"left": 1, "right": 1, "provenance": PROV}), CHASSIS)
    assert same.wheel_duty_sign == (1, 1) and same.calibration_id == cfg.calibration_id
    assert same.provenance["wheel_duty_sign"] == PROV
    flipped = real_vehicle_from_mapping(mapping(wheel_duty_sign={"left": 1, "right": -1, "provenance": PROV}),
                                        CHASSIS)
    assert flipped.wheel_duty_sign == (1, -1) and flipped.calibration_id != cfg.calibration_id


@pytest.mark.parametrize("bad", [
    {"left": 1, "right": 0, "provenance": PROV},
    {"left": 1, "right": 2, "provenance": PROV},
    {"left": True, "right": 1, "provenance": PROV},
    {"left": 1, "right": 1},
    {"left": 1, "provenance": PROV},
])
def test_wheel_duty_sign_must_be_plus_or_minus_one_with_provenance(bad):
    with pytest.raises(ValueError):
        real_vehicle_from_mapping(mapping(wheel_duty_sign=bad), CHASSIS)


def test_wheel_count_sign_is_per_side_with_its_own_provenance(cfg):
    """Lead 2026-12-09: the wheel encoders' count sign (the board's wheel_enc sign) lives in vehicle.yaml, one value and
    provenance per side (L seen on the truck, R not). Absent or (+1, +1) leaves the calibration id as it was; a flipped
    side enters it (the board's counts change)."""
    assert cfg.wheel_count_sign == (1, 1)
    meas = {"source": "seen", "measured": True, "until": "S2"}
    same = real_vehicle_from_mapping(mapping(wheel_count_sign={"left": {"value": 1, "provenance": meas},
                                                               "right": {"value": 1, "provenance": PROV}}), CHASSIS)
    assert same.wheel_count_sign == (1, 1) and same.calibration_id == cfg.calibration_id
    flipped = real_vehicle_from_mapping(mapping(wheel_count_sign={"left": {"value": -1, "provenance": meas},
                                                                  "right": {"value": 1, "provenance": PROV}}), CHASSIS)
    assert flipped.wheel_count_sign == (-1, 1) and flipped.calibration_id != cfg.calibration_id
    assert flipped.provenance["wheel_count_sign.left"] == meas
    assert flipped.provenance["wheel_count_sign.right"] == PROV
    both = real_vehicle_from_mapping(mapping(wheel_duty_sign={"left": 1, "right": -1, "provenance": PROV}), CHASSIS)
    assert both.calibration_id != real_vehicle_from_mapping(
        mapping(wheel_duty_sign={"left": 1, "right": -1, "provenance": PROV},
                wheel_count_sign={"left": {"value": -1, "provenance": meas},
                                  "right": {"value": 1, "provenance": PROV}}), CHASSIS).calibration_id


def test_the_truck_file_flips_only_the_left_count_sign():
    """Lead 2026-12-09: L counted forward negative (by hand too). 2026-12-21, R's connector back in: a hand push forward
    counts up on both sides, so R's +1 is measured too."""
    veh = load_real_vehicle(REPO / "config" / "real" / "vehicle.yaml")
    assert veh.wheel_count_sign == (-1, 1)
    assert veh.provenance["wheel_count_sign.left"]["measured"] is True
    assert veh.provenance["wheel_count_sign.right"]["measured"] is True


@pytest.mark.parametrize("bad", [
    {"left": {"value": 0, "provenance": PROV}, "right": {"value": 1, "provenance": PROV}},
    {"left": {"value": True, "provenance": PROV}, "right": {"value": 1, "provenance": PROV}},
    {"left": {"value": -1}, "right": {"value": 1, "provenance": PROV}},
    {"left": -1, "right": 1, "provenance": PROV},
    {"left": {"value": -1, "provenance": PROV}},
])
def test_wheel_count_sign_must_be_plus_or_minus_one_per_side_with_provenance(bad):
    with pytest.raises(ValueError):
        real_vehicle_from_mapping(mapping(wheel_count_sign=bad), CHASSIS)


def test_wheel_feedforward_is_its_own_value_apart_from_the_rate_limit(cfg):
    """kff (lead 2026-12-07): the wheel feed-forward (duty per wheel rad/s) is its own vehicle.yaml value, no longer
    1 / (wheel_rate_limit x 1.25). Absent is that old derived value and leaves the calibration id as it was; the same
    value given leaves it too; another value enters the id (the board's output changes)."""
    assert cfg.wheel_kff_duty_per_rad_s == pytest.approx(1.0 / (8.0 * 1.25))
    same = real_vehicle_from_mapping(mapping(wheel_feedforward={"duty_per_rad_s": 0.1, "start_duty": 0.06, "provenance": PROV}), CHASSIS)
    assert same.wheel_kff_duty_per_rad_s == 0.1 and same.calibration_id == cfg.calibration_id
    assert same.provenance["wheel_feedforward"] == PROV
    other = real_vehicle_from_mapping(mapping(wheel_feedforward={"duty_per_rad_s": 0.06, "start_duty": 0.06, "provenance": PROV}),
                                      CHASSIS)
    assert other.wheel_kff_duty_per_rad_s == 0.06 and other.calibration_id != cfg.calibration_id
    faster_limit = mapping(wheel_feedforward={"duty_per_rad_s": 0.1, "start_duty": 0.06, "provenance": PROV})
    faster_limit["wheel_rate_limit"] = {"rad_s": 6.0, "provenance": PROV}
    assert real_vehicle_from_mapping(faster_limit, CHASSIS).wheel_kff_duty_per_rad_s == 0.1  # no longer derived


@pytest.mark.parametrize("bad", [
    {"duty_per_rad_s": 0.0, "start_duty": 0.06, "provenance": PROV},
    {"duty_per_rad_s": -0.1, "start_duty": 0.06, "provenance": PROV},
    {"duty_per_rad_s": 1.5, "start_duty": 0.06, "provenance": PROV},
    {"duty_per_rad_s": 1e-46, "start_duty": 0.06, "provenance": PROV},  # a C float 0 (Codex kff P2-5)
    {"duty_per_rad_s": float("nan"), "start_duty": 0.06, "provenance": PROV},
    {"duty_per_rad_s": 0.1, "start_duty": 0.0, "provenance": PROV},
    {"duty_per_rad_s": 0.1, "start_duty": 1.0, "provenance": PROV},
    {"duty_per_rad_s": 0.1, "start_duty": 0.06},
    {"duty_per_rad_s": 0.1, "start_duty": 0.06, "provenance": PROV, "extra": 1},
])
def test_wheel_feedforward_must_be_a_duty_per_rad_s_with_provenance(bad):
    with pytest.raises(ValueError):
        real_vehicle_from_mapping(mapping(wheel_feedforward=bad), CHASSIS)


def test_the_repo_vehicle_keeps_kff_0_1_as_an_unmeasured_assumption():
    v = load_real_vehicle(VEHICLE_YAML)
    assert v.wheel_kff_duty_per_rad_s == 0.1
    assert v.provenance["wheel_feedforward"]["measured"] is False
    assert v.wheel_start_duty == 0.06


def test_without_a_start_duty_there_is_no_floor(cfg):
    """Codex kff r2 P2-2: a wheel_feedforward written before start_duty still loads (no creep floor)."""
    v = real_vehicle_from_mapping(mapping(wheel_feedforward={"duty_per_rad_s": 0.1, "provenance": PROV}), CHASSIS)
    assert v.wheel_start_duty == 0.0 and v.calibration_id == cfg.calibration_id


def test_the_start_duty_is_host_only_and_never_in_the_calibration_id(cfg):
    a = real_vehicle_from_mapping(mapping(wheel_feedforward={"duty_per_rad_s": 0.1, "start_duty": 0.06,
                                                            "provenance": PROV}), CHASSIS)
    b = real_vehicle_from_mapping(mapping(wheel_feedforward={"duty_per_rad_s": 0.1, "start_duty": 0.08,
                                                            "provenance": PROV}), CHASSIS)
    assert a.calibration_id == b.calibration_id == cfg.calibration_id and b.wheel_start_duty == 0.08


def test_kff_is_in_the_id_by_the_float_the_board_holds(cfg):
    """Codex kff P3: a value the header writes as the same C float as the derived one keeps the id; one ulp of float
    away changes it."""
    import struct
    derived = 1.0 / (8.0 * 1.25)
    same_float = struct.unpack("<f", struct.pack("<f", derived))[0]  # 0.1 as the board holds it
    near = real_vehicle_from_mapping(mapping(wheel_feedforward={"duty_per_rad_s": same_float, "start_duty": 0.06,
                                                               "provenance": PROV}), CHASSIS)
    assert near.calibration_id == cfg.calibration_id
    bits = struct.unpack("<I", struct.pack("<f", derived))[0]
    next_float = struct.unpack("<f", struct.pack("<I", bits + 1))[0]
    far = real_vehicle_from_mapping(mapping(wheel_feedforward={"duty_per_rad_s": next_float, "start_duty": 0.06,
                                                              "provenance": PROV}), CHASSIS)
    assert far.calibration_id != cfg.calibration_id


def test_one_wheels_distance_with_the_steering_gives_the_two_wheel_pose(cfg):
    """Lead 2026-12-09 (teleop single-wheel odometry): a rear wheel at y = +-track/2 rolls s (1 -+ kappa track/2) of
    the rear axle's s; one wheel's rotation divided by that gives the same pose as the two wheels' mean."""
    q = 0.15
    kappa = cfg.steering.curvature(q)
    b = cfg.track_m
    counts = [cfg.counts_per_wheel_rev[w] / (2 * math.pi * cfg.wheel_radius_m[w]) for w in (0, 1)]
    poses = {}
    for use in (None, 0, 1):
        odo = RealOdometry(cfg, max_gap_s=0.1)
        s = 0.0
        for k in range(51):
            cl, cr = round(s * (1 - kappa * b / 2) * counts[0]), round(s * (1 + kappa * b / 2) * counts[1])
            odo.update(k * 20_000, 1, cl, cr, q, use_wheel=use)
            s += 0.002
        poses[use] = odo.pose
    for use in (0, 1):
        assert poses[use] == pytest.approx(poses[None], abs=2e-4)
    assert poses[None][2] == pytest.approx(kappa * 0.1, rel=0.01)


def test_use_wheel_must_be_none_zero_or_one(cfg):
    with pytest.raises(ValueError):
        RealOdometry(cfg, max_gap_s=0.1).update(0, 1, 0, 0, 0.0, use_wheel=2)


def test_the_largest_curvature_change_over_a_width_is_at_the_maps_steepest():
    m = load_real_vehicle(REPO / "config" / "real" / "vehicle.yaml").steering
    qs = np.linspace(m.angle_range[0], m.angle_range[1], 4001)
    for w in (0.0, 0.05, 0.2, 0.47, 10.0):
        ww = min(w, m.angle_range[1] - m.angle_range[0])
        brute = max(m.curvature(min(q + ww, m.angle_range[1])) - m.curvature(q) for q in qs if q + ww <= m.angle_range[1] + 1e-12)
        assert m.max_curvature_change(w) == pytest.approx(brute, abs=1e-3), w
    assert m.max_curvature_change(0.1, (0.0, 0.3)) == pytest.approx(m.curvature(0.3) - m.curvature(0.2))
    assert m.max_curvature_change(0.1, (0.3, 0.3)) == 0.0
    assert m.curvature_span((0.1, -0.05), 0.02) == pytest.approx((m.curvature(-0.07), m.curvature(0.12)))
    assert m.curvature_span((math.nan,), 0.02) is None and m.curvature_bound((0.0,), 0.0) == 0.0
