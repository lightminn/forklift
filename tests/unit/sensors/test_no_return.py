"""Bundle 5b (docs/plans/2026-12-06-scan-intake-5b-no-return.md 3-4): a real no-return beam (+inf from a patch-0003
start marked nr1) is cleared to 1.5 m only where the mount ring lies inside the nominal body, outside the self mask
widened by the duplication bound, in a 20 degree sector some return of this scan opens, and away from a sector edge."""

import math
import sys
from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest

from forklift_core.sensors import lidar_cfg as lc
from forklift_core.sensors import scan_feed as sf

sys.path.insert(0, str(Path(__file__).resolve().parent))
from test_lidar_layer_conversion import FACTS, source  # noqa: E402

MS = 1_000_000
N = 1800  # 360 x m slots (m = 5): 0.2 degree a slot
STEP = 2 * math.pi / N
BODY = (-0.17, 0.84, 0.315)  # dls08_measured, rear-axle frame (x_min, x_max, half width)


def policy(mount=(0.22, 0.0, 0.0), **kw):
    p = dict(clear_m=1.5, ring_m=0.25, range_min_m=0.2, body=BODY, mount_xy_yaw=mount, sector_deg=20.0,
             sector_base_deg=-180.0, edge_deg=1.0, mask_pad_deg=1.0, mount_measured=False)
    p.update(kw)
    return lc.NoReturnPolicy(**p)


def cfg(mask_deg=(), pol="default"):
    return lc.LidarConfig(mount=(0.22, 0.0, 1.05, 0.0), mount_measured=False,
                          mask_rad=tuple((math.radians(a), math.radians(b)) for a, b in mask_deg), limit_m=5.7,
                          scan_period_s=0.12, first_beam_err_s=0.002, timing_basis="measured",
                          applies_to=tuple(sorted(FACTS.items())), no_return=policy() if pol == "default" else pol)


def angles():
    return -math.pi + STEP * np.arange(N)


def deg_index(d):
    return int(round((math.radians(d) + math.pi) / STEP))


def scan(ranges, no_return=None, nr1=True):
    first = 2_000 * MS
    meta = {"time_increment": 0.09 / (N - 1), "stamp_kind": lc.RX_STAMP, "source": source(),
            "first_beam_mono_ns": first, "last_beam_mono_ns": first + 90 * MS}
    if nr1:
        meta["source"]["sdk_info"]["ranges"] = "nr1"
    r = np.asarray(ranges, dtype=float)
    nr = np.isposinf(r) if no_return is None else no_return
    return sf.RealScan(1, 0, 10**12, 0, angles(), np.where(np.isfinite(r), r, np.nan), None, meta,
                       producer_gen=7, no_return=nr if nr1 else None)


def walls_everywhere(r=3.0):
    """A finite return every 2 degrees (every sector open), no-return in between."""
    out = np.full(N, np.inf)
    out[::10] = r
    return out


def convert(s, c=None):
    out, why = lc.to_layer_scan(s, c or cfg(), 0)
    assert why is None
    return out


# ------------------------------------------------------------------ the policy pieces

def test_the_nominal_mount_ring_lies_inside_the_body_in_every_direction():
    assert policy().ring_ok(angles()).all()


def test_a_mount_near_the_rear_turns_off_only_the_rear_directions():
    ok = policy(mount=(-0.05, 0.0, 0.0)).ring_ok(angles())
    back = np.abs(np.abs(angles()) - math.pi) < math.radians(30)
    assert not ok[back].any() and ok[np.abs(angles()) < math.radians(60)].all()


def test_the_mount_yaw_turns_the_ring_with_the_beam():
    # yaw +90: the sensor's 0 looks left (+y), 0.315 away; with the mount at y 0.1 the left side has 0.215 < 0.25
    ok = policy(mount=(0.22, 0.1, math.pi / 2)).ring_ok(np.array([0.0, math.pi]))
    assert list(ok) == [False, True]


def test_a_ring_wider_than_the_half_width_turns_off_the_sides():
    ok = policy(ring_m=0.35).ring_ok(np.array([math.pi / 2, -math.pi / 2, 0.0]))
    assert list(ok) == [False, False, True]


def test_a_mount_outside_the_body_turns_off_every_direction():
    assert not policy(mount=(1.0, 0.0, 0.0)).ring_ok(angles()).any()


def test_the_policy_refuses_bad_numbers():
    for kw in ({"clear_m": -1.0}, {"clear_m": math.nan}, {"clear_m": math.inf}, {"sector_deg": 0.0},
               {"sector_deg": 7.0}, {"ring_m": -0.1}):
        with pytest.raises(ValueError):
            policy(**kw)


def test_the_lidar_yaml_section_reads_and_refuses():
    raw = {"mount": {"xyz": [0.22, 0.0, 1.05], "yaw_deg": 0.0}, "height_band": {"max_tilt_deg": 1.0, "band_half_m": 0.1},
           "timing": {"scan_period_s": 0.12, "first_beam_err_s": None, "basis": None}}
    assert lc.lidar_config_from(raw).no_return_clear_m == 0.0  # no section: no clearing (an older file)
    c = lc.lidar_config_from({**raw, "no_return": {"clear_m": 1.5, "ring_margin_m": 0.05}})
    assert (c.no_return_clear_m, c.no_return_ring_margin_m) == (1.5, 0.05) and c.no_return is None
    for bad in (-1.0, math.nan, math.inf):
        with pytest.raises(ValueError):
            lc.lidar_config_from({**raw, "no_return": {"clear_m": bad, "ring_margin_m": 0.05}})


# ------------------------------------------------------------------ the conversion

def test_a_no_return_beam_in_an_open_sector_is_valid_infinite_and_limited_to_the_clear_length():
    out = convert(scan(walls_everywhere()))
    i = deg_index(10.4)  # between two returns, inside its sector
    assert out.no_return[i] and out.valid[i] and np.isposinf(out.ranges_m[i])
    assert out.limit_m[i] == pytest.approx(1.5)
    assert not out.no_return[::10].any() and out.limit_m[0] == pytest.approx(5.7)  # finite beams as before


def test_a_frame_not_marked_nr1_keeps_infinity_unknown():
    out = convert(scan(walls_everywhere(), nr1=False))
    assert out.no_return is None or not out.no_return.any()
    assert not out.valid[deg_index(10.4)]


def test_a_policy_absent_keeps_infinity_unknown():
    out = convert(scan(walls_everywhere()), cfg(pol=None))
    assert not out.valid[deg_index(10.4)]


def test_the_layer_scan_names_the_frames_range_format_under_a_policy():
    assert convert(scan(walls_everywhere())).no_return_mode == "nr1"
    assert convert(scan(walls_everywhere(), nr1=False)).no_return_mode == "none"  # an image before patch 0003
    s = scan(walls_everywhere(), nr1=False)
    s.meta["source"]["sdk_info"]["ranges"] = "nan0"
    assert convert(s).no_return_mode == "nan0"
    assert convert(scan(walls_everywhere()), cfg(pol=None)).no_return_mode is None


def test_a_scan_with_no_return_at_all_opens_no_sector():
    out = convert(scan(np.full(N, np.inf)))
    assert not out.valid.any() and set(out.no_return_closed) == set(range(18))


def test_a_covered_sector_stays_unknown_while_its_neighbours_clear():
    r = walls_everywhere()
    lo, hi = deg_index(-20.0), deg_index(0.0)  # the sector [-20, 0) all no-return (a hand over it)
    r[lo:hi] = np.inf
    out = convert(scan(r))
    assert not out.valid[lo + 10:hi - 10].any()
    assert out.valid[deg_index(10.4)] and 8 in out.no_return_closed


def test_a_cover_44_degrees_wide_across_an_edge_closes_a_sector():
    r = walls_everywhere()
    r[deg_index(-32.0):deg_index(12.0)] = np.inf  # 44 degrees across the -20 and 0 edges
    out = convert(scan(r))
    assert 8 in out.no_return_closed  # [-20, 0) wholly covered


def test_a_return_within_the_edge_band_does_not_open_its_sector():
    r = np.full(N, np.inf)
    r[deg_index(0.6)] = 3.0  # 0.6 degree inside the sector [0, 20): within 1 degree + a slot of its edge
    out = convert(scan(r))
    assert not out.valid[deg_index(10.0)]
    r[deg_index(1.6)] = 3.0
    assert convert(scan(r)).valid[deg_index(10.0)]


def test_a_no_return_beam_within_the_edge_band_needs_both_sectors_open():
    r = walls_everywhere()
    r[deg_index(-0.6):deg_index(0.6) + 1] = np.inf
    out = convert(scan(r))  # 0 degrees is straight ahead: these beams alone kept the truck from starting (12-24 mock)
    assert out.valid[deg_index(0.0)] and out.valid[deg_index(-0.2)]
    r[deg_index(0.0) + 1:deg_index(20.0)] = np.inf  # [0, 20) covered: its edge beams may hold a neighbour's slot
    out = convert(scan(r))
    assert not out.valid[deg_index(0.2)] and not out.valid[deg_index(-0.2)] and out.valid[deg_index(-2.4)]


def test_the_plus_and_minus_180_edge_is_an_edge():
    r = walls_everywhere()
    r[-3:] = np.inf  # +179.4 .. +179.8: within a degree of the +-180 edge
    assert convert(scan(r)).valid[-3:].all()
    r[:deg_index(-160.0)] = np.inf  # the sector over the edge covered
    assert not convert(scan(r)).valid[-3:].any()


def test_the_beams_without_a_value_are_named_by_their_bearing_from_the_truck():
    r = walls_everywhere()
    r[deg_index(30.0)], r[deg_index(40.2)] = np.nan, np.inf
    c = cfg(mask_deg=((50.0, 60.0),), pol=policy(mount=(0.22, 0.0, math.pi)))
    out = convert(scan(r, no_return=np.isposinf(r)), c)
    named = np.isfinite(out.silent_rad)
    assert named[deg_index(30.0)] and named[deg_index(40.2)]
    assert named[::10].sum() == 1  # every tenth slot has its return but the one at 30 degrees
    assert math.cos(out.silent_rad[deg_index(30.0)] - math.radians(210.0)) == pytest.approx(1.0, abs=1e-5)
    assert not named[deg_index(52.0):deg_index(58.0)].any()  # the truck's own
    assert out.no_return_limit_m == 1.5 and out.shut_sectors == ()
    assert convert(scan(r, nr1=False)).silent_rad is None  # a format without the mark: nothing is told apart


def test_a_short_return_does_not_open_a_sector():
    r = np.full(N, np.inf)
    r[deg_index(10.0)] = 0.1  # below range_min: the grid marks it near, it is no proof the sector is clear
    assert not convert(scan(r)).valid[deg_index(12.0)]


def test_a_self_return_duplicated_past_the_mask_does_not_open_its_sector():
    r = np.full(N, np.inf)
    r[deg_index(4.4)] = 0.5  # the truck's own return at 5.10 duplicated down to 4.30 (outside the 5-10 mask)
    out = convert(scan(r), cfg(mask_deg=[(5.0, 10.0)]))
    assert not out.valid[deg_index(15.0)]


def test_a_no_return_beam_just_outside_the_mask_is_not_promoted():
    r = walls_everywhere()
    r[deg_index(5.1)] = np.inf  # published 5.10 from 5.19: inside the widened 5.15-10 mask
    out = convert(scan(r), cfg(mask_deg=[(5.15, 10.0)]))
    assert not out.valid[deg_index(5.1)]


def test_a_ring_off_direction_is_not_promoted():
    c = cfg(pol=policy(mount=(-0.05, 0.0, 0.0)))
    out = convert(scan(walls_everywhere()), c)
    assert not out.valid[deg_index(170.4)]  # behind: the ring leaves the body
    assert out.valid[deg_index(10.4)]


def test_promoted_beams_are_not_counted_for_slam():
    from forklift_core.live import real_layer as rl

    r = np.full(N, np.inf)
    r[5::20] = 3.0  # 5 % finite, 4 degrees apart: every sector open
    out = convert(scan(r))
    assert rl.valid_fraction(out) > 0.5  # the grid's evidence counts the promoted beams
    assert rl.slam_fraction(out) == pytest.approx(0.05) and not rl.slam_eligible(out)


# ------------------------------------------------------------------ the one policy rule and its binding (plan 5)

ROOT = Path(__file__).resolve().parents[3]


def _yaml(rel):
    import yaml

    return yaml.safe_load((ROOT / rel).read_text(encoding="utf-8"))


def test_the_nominal_body_comes_from_the_measured_chassis_model():
    body = lc.nominal_body_outline(_yaml("sim/models/dls08_measured/parameters.yaml"))
    assert body == pytest.approx(BODY)


def test_the_run_policy_takes_the_lidar_file_the_chassis_and_the_layers_minimum_range():
    lidar = lc.load_lidar_config(ROOT / "config/real/lidar.yaml")
    assert (lidar.no_return_clear_m, lidar.no_return_ring_margin_m) == (2.0, 0.05)
    out = lc.run_no_return_policy(lidar, chassis=_yaml("sim/models/dls08_measured/parameters.yaml"),
                                  layer_cfg=_yaml("config/real/obstacle_layer_real.yaml"))
    p = out.no_return
    assert (p.clear_m, p.ring_m, p.range_min_m) == pytest.approx((2.0, 0.25, 0.2))
    assert p.body == pytest.approx(BODY) and p.mount_xy_yaw == pytest.approx((0.21, 0.0, math.radians(178.8)))
    assert p.ring_ok(angles()).all()  # the measured mount: every direction too
    head = lc.policy_head(out)
    assert {k: head[k] for k in p.describe()} == p.describe()
    assert head["self_mask_rad"] == [list(m) for m in lidar.mask_rad] and head["band_limit_m"] == lidar.limit_m
    assert lc.policy_head(replace(out, no_return=None)) == {"rule": lc.NO_RETURN_RULE, "disabled": True}


def test_a_replay_binds_the_records_policy():
    c = cfg()
    head = lc.policy_head(c)
    assert lc.no_return_binding_refusal(head, c, nr1_frames=3) is None
    assert lc.no_return_binding_refusal(None, replace(c, no_return=None), nr1_frames=0) is None
    # an old record (no policy, no nr1 frame) replays with no clearing whatever this tree's policy
    assert lc.no_return_binding_refusal(None, c, nr1_frames=0) is None
    assert lc.no_return_binding_refusal(None, c, nr1_frames=1) == "no_return_policy_missing"
    other = lc.policy_head(replace(c, no_return=policy(clear_m=1.2)))
    assert lc.no_return_binding_refusal(other, c, nr1_frames=1) == "no_return_policy_mismatch"
    assert lc.no_return_binding_refusal(head, replace(c, no_return=None), nr1_frames=0) == "no_return_policy_mismatch"


def test_the_binding_holds_the_self_mask_and_the_band_limit_the_promotion_reads():
    """Codex 5b impl r1 P2-1: another self mask turns promotion off in its directions, a lower height-band limit
    shortens the clear length -- a replay config that differs in either is refused."""
    import json

    c = cfg()
    head = json.loads(json.dumps(lc.policy_head(c)))  # as a record's header reads back
    assert lc.no_return_binding_refusal(head, c, nr1_frames=1) is None
    masked = replace(c, mask_rad=((math.radians(170), math.radians(190)),))
    assert lc.no_return_binding_refusal(head, masked, nr1_frames=1) == "no_return_policy_mismatch"
    assert lc.no_return_binding_refusal(head, replace(c, limit_m=0.7), nr1_frames=1) == "no_return_policy_mismatch"


def test_a_record_made_with_clearing_off_replays_with_clearing_off():
    """Codex 5b impl r1 P2-1: clear_m 0 is a policy (``disabled``) bound in the header, not a missing one."""
    off = replace(cfg(), no_return=None)
    head = lc.policy_head(off)
    assert lc.no_return_binding_refusal(head, off, nr1_frames=5) is None
    assert lc.no_return_binding_refusal(head, cfg(), nr1_frames=5) == "no_return_policy_mismatch"
