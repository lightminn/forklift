"""A raised slam job's perception support evidence, tilt window and support-overlap rules (A2b plan 2.3, 2.4, 2.8)."""

import json
import math
from types import SimpleNamespace

import numpy as np
import pytest

from sim.isaac import raised_job as RJ

SURFACE = 0.13
# conveyor_raised's pick support, roughly: 1.0 x 1.4 box centred 2.75 m ahead
RECT = SimpleNamespace(x_m=2.75, y_m=0.0, length_m=1.0, width_m=1.4, yaw_rad=0.0)
ORIGIN = {"base_z_m": 0.0, "source": "chassis_model:dls08_measured base_link on the floor plane"}
CONTROL = (0.0, 0.0, 0.0)
ENTRY = (2.20, 0.0, 0.13)  # entry face: in front of the support (setback 0.10)
CENTRE = (2.50, 0.0, 0.13)  # body centre: over the support
LEVEL = [(0.0, 0.0)]


def _evidence(entry=ENTRY, centre=CENTRE, samples=LEVEL, end=(0.0, 0.0), origin=ORIGIN, control=CONTROL,
              state="physical_edge", final_centre=None):
    return RJ.perception_support_evidence(entry, centre, samples, end, origin, control, RECT, SURFACE, state,
                                          final_centre_xy=final_centre)


def _rot(roll, pitch):
    """R_y(pitch) R_x(roll), right-handed (the yaw-free part of R_z R_y R_x)."""
    cr, sr, cp, sp = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    return ry @ rx


def test_the_nominal_scene_passes_with_the_entry_point_off_the_support():
    verdict, detail = _evidence()
    assert verdict is None
    assert detail["residual_m"] == pytest.approx(0.0, abs=1e-12) and detail["centre_on_support"] is True
    json.dumps(detail)


def test_a_body_centre_off_the_support_rectangle_is_a_mismatch():
    verdict, detail = _evidence(centre=(3.40, 0.0, 0.13))
    assert verdict == "support_mismatch" and detail["why"] == "centre_off_support"


def test_the_final_target_must_also_lie_over_the_support():
    # independent review 3-6: the raw centre is on, the corrected target the truck drives to is not
    verdict, detail = _evidence(final_centre=(3.40, 0.0))
    assert verdict == "support_mismatch" and detail["why"] == "final_target_off_support"
    assert _evidence(final_centre=(2.6, 0.1))[0] is None


@pytest.mark.parametrize("dz, verdict", [(RJ.PERCEPTION_SUPPORT_TOL_M - 0.001, None),
                                         (RJ.PERCEPTION_SUPPORT_TOL_M + 0.001, "support_mismatch"),
                                         (-(RJ.PERCEPTION_SUPPORT_TOL_M + 0.001), "support_mismatch")])
def test_the_vertical_residual_at_the_tolerance(dz, verdict):
    assert _evidence(entry=(2.2, 0.0, 0.13 + dz))[0] == verdict


def test_the_perception_tolerance_is_its_own_constant():
    """Codex r3 P2: retuning the perception tolerance must not move A2a's truth evidence."""
    assert RJ.PERCEPTION_SUPPORT_TOL_M == 0.02 and RJ.SUPPORT_EVIDENCE_TOL_M == 0.02
    import inspect
    assert "PERCEPTION_SUPPORT_TOL_M" not in inspect.getsource(RJ.support_evidence)


@pytest.mark.parametrize("change, why", [
    (dict(state="uncertain"), "support_uncertain"),
    (dict(entry=None), "no_raw_reference"),
    (dict(origin=None), "no_origin_reference"),
    (dict(entry=(2.2, float("nan"), 0.13)), "nonfinite"),
    (dict(samples=[]), "no_tilt_samples"),
    (dict(samples=[(0.0, float("inf"))]), "nonfinite"),
])
def test_unverifiable_inputs(change, why):
    verdict, detail = _evidence(**change)
    assert verdict == "support_unverified" and detail["why"] == why


@pytest.mark.parametrize("state", ["visible", "coplanar", "physical_edge"])
def test_every_seen_support_state_is_accepted(state):
    assert _evidence(state=state)[0] is None


@pytest.mark.parametrize("roll, pitch", [(0.0, 0.01), (0.01, 0.0), (0.004, -0.007), (-0.003, 0.002)])
def test_levelling_is_the_right_handed_rotation(roll, pitch):
    """The levelled point is R_y(pitch) R_x(roll) p + (0, 0, base_z): the plan's closed form."""
    p = np.array((2.3, 0.4, 0.15))
    want = _rot(roll, pitch) @ p + np.array((0.0, 0.0, 0.003))
    got = RJ.level_point(p, roll, pitch, 0.003)
    assert np.allclose(got, want, atol=1e-12)
    z = 0.003 - p[0] * math.sin(pitch) + (p[1] * math.sin(roll) + p[2] * math.cos(roll)) * math.cos(pitch)
    assert got[2] == pytest.approx(z, abs=1e-12)


@pytest.mark.parametrize("pitch_deg", [-0.5, 0.5])
def test_the_entry_point_not_the_body_centre_carries_the_vertical_residual(pitch_deg):
    """Codex r2 P1-1: at pitch +-0.5 deg a residual of TOL + 1 mm at the entry face reads TOL + 1 -+ 2.6 mm at the body
    centre 0.30 m further; the evidence must use the entry point and refuse."""
    pitch = math.radians(pitch_deg)
    over = RJ.PERCEPTION_SUPPORT_TOL_M + 0.001
    # an entry point whose levelled height is SURFACE + over at this pitch
    x = 2.2
    z_b = (SURFACE + over + x * math.sin(pitch)) / math.cos(pitch)
    entry = (x, 0.0, z_b)
    centre = (x + 0.30, 0.0, z_b)
    verdict, detail = _evidence(entry=entry, centre=centre, samples=[(0.0, pitch)], end=(0.0, pitch))
    assert verdict == "support_mismatch" and detail["residual_m"] == pytest.approx(over, abs=1e-9)
    at_centre = RJ.level_point(centre, 0.0, pitch, 0.0)[2] - SURFACE
    assert (abs(at_centre) <= RJ.PERCEPTION_SUPPORT_TOL_M) == (pitch_deg > 0)


def test_the_vertical_residual_is_the_worst_over_the_window_samples():
    """Follow-up review 2: acquisition at -0.05 deg, end at +0.05 deg, a real 23 mm offset must not pass."""
    a, b = math.radians(-0.05), math.radians(0.05)
    x = 2.2
    # raw height read at the acquisition pitch a for a pallet 23 mm up
    z_b = (SURFACE + 0.023 + x * math.sin(a)) / math.cos(a)
    entry = (x, 0.0, z_b)
    only_end, _ = _evidence(entry=entry, samples=[(0.0, b)], end=(0.0, b))
    both, detail = _evidence(entry=entry, samples=[(0.0, a), (0.0, b)], end=(0.0, b))
    assert only_end is None  # the end pose alone reads 18.6 mm
    assert both == "support_mismatch" and detail["residual_m"] == pytest.approx(0.023, abs=1e-6)


def test_the_rectangle_check_uses_the_control_pose_in_the_map():
    # the truck 0.5 m along x and turned 90 deg: base x maps to map y
    control = (2.75, -2.5, math.pi / 2)
    verdict, detail = _evidence(entry=(2.2, 0.0, 0.13), centre=(2.5, 0.0, 0.13), control=control)
    assert verdict is None and detail["centre_map_xy"] == pytest.approx([2.75, 0.0], abs=1e-9)


# ---- 2.3: the sliding tilt window --------------------------------------------------------------------------------

def test_the_window_is_the_max_over_the_last_w_ticks_including_settle():
    w = RJ.TiltWindow(width_ticks=480)
    seen = {}
    for tick in range(-120, 600):  # the runner reads the window at the tick it processes a frame
        w.push(tick, 0.002 if tick == -100 else 0.0, 0.0)
        seen[tick] = w.window(tick)["max_tilt_rad"]
    assert seen[379] == pytest.approx(0.002)  # [-101, 379] holds the settle spike
    assert seen[380] == pytest.approx(0.002)  # [-100, 380]
    assert seen[381] == 0.0  # the spike left the window: it does not block later frames


def test_the_window_records_roll_pitch_and_samples():
    w = RJ.TiltWindow(width_ticks=4)
    for tick, (r, p) in enumerate([(0.001, -0.002), (-0.003, 0.0), (0.0, 0.001)]):
        w.push(tick, r, p)
    out = w.window(2)
    assert out["max_abs_roll"] == pytest.approx(0.003) and out["max_abs_pitch"] == pytest.approx(0.002)
    assert out["samples"] == [[0.001, -0.002], [-0.003, 0.0], [0.0, 0.001]]
    assert out["ticks"] == [0, 2]
    json.dumps(out)


def test_the_limit_is_the_isaac_scene_value():
    assert RJ.TILT_LIMIT_RAD == pytest.approx(math.radians(0.05))
    assert RJ.TILT_WINDOW_TICKS == 480
    assert RJ.tilt_exceeds({"max_tilt_rad": math.radians(0.051)}) is True
    assert RJ.tilt_exceeds({"max_tilt_rad": math.radians(0.049)}) is False


def test_the_window_refuses_ticks_out_of_order():
    w = RJ.TiltWindow()
    w.push(3, 0.0, 0.0)
    with pytest.raises(ValueError):
        w.push(2, 0.0, 0.0)


def test_roll_pitch_from_a_quaternion():
    roll, pitch, yaw = 0.003, -0.002, 1.1
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    q = (cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
         cr * cp * sy - sr * sp * cy)
    assert RJ.roll_pitch(q) == pytest.approx((roll, pitch), abs=1e-12)


# ---- 2.8: the support overlap query ------------------------------------------------------------------------------

def test_the_overlap_box_is_the_footprint_plus_two_centimetres_from_below_the_surface_to_above_the_bottom():
    box = RJ.overlap_box((2.75, 0.1), 0.3, length_m=1.2, width_m=0.8, surface_m=0.13, pallet_bottom_m=0.131)
    assert box["centre_m"] == pytest.approx([2.75, 0.1, (0.08 + 0.151) / 2])
    assert box["half_extent_m"] == pytest.approx([0.62, 0.42, (0.151 - 0.08) / 2])
    assert box["yaw_rad"] == pytest.approx(0.3)


def _hit(path, *, static=True, top=0.0, rest=0.0, rigid=""):
    return {"path": path, "rigid_body": rigid, "static": static, "top_z_m": top, "rest_offset_m": rest}


EXCL = dict(robot_root="/World/Forklift", pallet_root="/World/Pallet", support="/World/Supports/pick")


def test_the_robot_the_pallet_and_the_named_support_are_excluded():
    hits = [_hit("/World/Forklift/fork_carriage/c"), _hit("/World/Pallet/block_3"), _hit("/World/Supports/pick/box")]
    assert RJ.overlap_blockers(hits, surface_is_floor=False, **EXCL) == []


def test_the_floor_is_excluded_only_by_geometry_when_the_surface_is_the_floor():
    floor = [_hit("/Environment/SM_floor28", top=0.0), _hit("/World/GroundPlane/CollisionPlane", top=0.0)]
    assert RJ.overlap_blockers(floor, surface_is_floor=True, **EXCL) == []
    # a raised surface never excludes the floor (its box starts 0.05 below the surface anyway)
    assert RJ.overlap_blockers(floor, surface_is_floor=False, **EXCL) == sorted(h["path"] for h in floor)


@pytest.mark.parametrize("hit", [
    _hit("/Environment/SM_FloorDecal_4mmPlate", top=0.004),
    _hit("/World/Plate", top=0.0008, rest=0.003),
    _hit("/World/Kinematic", top=0.0, static=False, rigid="/World/Kinematic"),
    _hit("/World/Empty", top=None),
    _hit("/World/Pillar", top=2.5),
])
def test_what_is_not_the_floor_blocks_a_floor_surface(hit):
    assert RJ.overlap_blockers([hit], surface_is_floor=True, **EXCL) == [hit["path"]]


def test_the_blockers_are_sorted_paths():
    hits = [_hit("/World/b", top=0.3), _hit("/World/a", top=0.3)]
    assert RJ.overlap_blockers(hits, surface_is_floor=False, **EXCL) == ["/World/a", "/World/b"]


def test_the_stage_prerequisites():
    ok = [{"path": "/World/Supports/pick/box", "rest_offset_m": 0.0, "time_sampled": False},
          {"path": "/World/Forklift/x", "rest_offset_m": 0.05, "time_sampled": True},  # the robot is not scanned
          {"path": "/World/Pallet/y", "rest_offset_m": 0.05, "time_sampled": True}]
    assert RJ.stage_refusal(ok) is None
    why, detail = RJ.stage_refusal(ok + [{"path": "/World/Plate", "rest_offset_m": 0.055, "time_sampled": False}])
    assert why == "surface_unsupported:stage_offsets" and detail == {"prims": [["/World/Plate", 0.055]]}
    why, detail = RJ.stage_refusal(ok + [{"path": "/World/Moving", "rest_offset_m": 0.0, "time_sampled": True}])
    assert why == "surface_unsupported:stage_time_sampled" and detail == {"prims": ["/World/Moving"]}


def test_the_new_refusal_words_are_registered():
    from forklift_core.mission import failures

    for word in ("surface_unsupported:repeat_captures", "surface_unsupported:near_recapture",
                 "surface_unsupported:stage_offsets", "surface_unsupported:stage_time_sampled",
                 "surface_unsupported:footprint_obstructed", "surface:drop_obstructed",
                 "surface:support_unverified"):
        assert failures.classify(word, strict=True) == failures.MISSION, word


# ---- the runner's reads of the core's records ---------------------------------------------------------------------

from pathlib import Path  # noqa: E402

ROOT = Path(__file__).resolve().parents[3]


def test_the_origin_reference_comes_from_the_measured_chassis_only(tmp_path):
    ref = RJ.origin_reference(ROOT / "sim/models/dls08_measured/forklift.urdf")
    assert ref == {"base_z_m": 0.0, "source": "chassis_model:dls08_measured base_link on the floor plane"}
    assert RJ.origin_reference(ROOT / "sim/models/dls08_provisional/forklift.urdf") is None
    # the measured model with its wheel 5 mm larger: base_link is no longer on the floor
    other = tmp_path / "dls08_measured" / "forklift.urdf"
    other.parent.mkdir()
    text = (ROOT / "sim/models/dls08_measured/forklift.urdf").read_text()
    other.write_text(text.replace('<cylinder radius="0.125" length="0.08" />', '<cylinder radius="0.130" length="0.08" />'))
    assert RJ.origin_reference(other) is None


def _records(**change):
    capture = {"roll_rad": 0.0, "pitch_rad": 0.0, "control_base": [0.0, 0.0, 0.0], "origin": ORIGIN,
               "tilt_window": {"samples": [[0.0, 0.0]]}}
    used = {"placement_raw_m": [list(ENTRY), list(CENTRE)], "support_state": "physical_edge"}
    attempts = [{"recognition": {"used": used, "raised_capture": capture}}]
    state = {"support_evidence": {"far_attempt": 1, "near": [{"applied": True}]}}
    for k, v in change.items():
        if k in capture:
            capture[k] = v
        elif k in used:
            used[k] = v
        else:
            state["support_evidence"][k] = v
    return state, attempts


def test_the_entry_evidence_reads_the_adopted_far_attempt():
    state, attempts = _records()
    verdict, _ = RJ.perception_evidence(state, attempts, (2.6, 0.0), RECT, SURFACE)
    assert verdict is None and state["support_evidence"]["entry"]["verdict"] is None


@pytest.mark.parametrize("change, verdict, why", [
    (dict(near=[{"applied": True}, {"applied": False}]), "support_unverified", "near_not_inherited"),
    (dict(far_attempt=None), "support_unverified", "no_far_evidence"),
    (dict(origin=None), "support_unverified", "no_origin_reference"),
    (dict(placement_raw_m=None), "support_unverified", "no_raw_reference"),
    (dict(support_state="uncertain"), "support_unverified", "support_uncertain"),
])
def test_the_entry_evidence_refusals(change, verdict, why):
    state, attempts = _records(**change)
    got, detail = RJ.perception_evidence(state, attempts, (2.6, 0.0), RECT, SURFACE)
    assert (got, detail["why"]) == (verdict, why)


def test_the_entry_evidence_checks_the_final_target():
    state, attempts = _records()
    assert RJ.perception_evidence(state, attempts, (3.4, 0.0), RECT, SURFACE)[0] == "support_mismatch"
