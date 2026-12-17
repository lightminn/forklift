"""The pallet on the truck's forks registered where the truck stands (docs/plans/2026-12-17-register-on-forks.md): the
pose is the truck's own over the last seconds of the stand, the rest is the map placement's ``place``."""

import math

import pytest

from forklift_core.live.real_placement import FORKS_STAND_S, median_pose
from forklift_core.live.site_placements import PlacementWriter, read_placements

from real_loop_rig import VEH
from test_real_loop_console import ask
from test_real_loop_recognition import PID
from test_real_loop_u3b2 import rig as op_rig
from test_real_placement import DROP, camera_rig, placed, status

DEPTH = 0.177


def forks(r, depth_m=DEPTH, **fields):
    return ask(r, "place", item="pallet", id=PID, forks={"depth_m": depth_m}, **fields)[0]


def stood(r, s=FORKS_STAND_S + 0.2):
    r.tick(math.ceil(s * 1e9 / r.step_ns))
    return r


def centre(r, rear, depth_m=DEPTH):
    ahead = float(r.core.geometry.axle_to_fork_tip_m) - depth_m + 0.6 / 2  # the rig's pallet is 0.6 m deep
    return [rear[0] + ahead * math.cos(rear[2]), rear[1] + ahead * math.sin(rear[2]), rear[2]]


def push(r, speed_mps, s):
    """The wheels turned by hand at ``speed_mps``, the board DISARMED: its counts move, nothing was commanded."""
    mcu, plain = r.mcu, type(r.mcu).advance

    def advance(dt_us):
        plain(mcu, dt_us)
        for i in (0, 1):
            mcu.rate[i] = speed_mps / VEH.wheel_radius_m[i]
            mcu.counts[i] += mcu.rate[i] * dt_us / 1e6 * VEH.counts_per_wheel_rev[i] / (2 * math.pi)

    mcu.advance = advance
    r.tick(math.ceil(s * 1e9 / r.step_ns))
    del mcu.advance


# --- the pose -------------------------------------------------------------------------------------------------------
def test_the_median_takes_a_jump_out_and_turns_the_short_way_round():
    near = math.pi - 0.001
    pose, (spread_m, spread_rad) = median_pose([(1.0, 2.0, near), (1.0, 2.0, -near), (1.5, 2.0, near), (1.0, 2.002, near)])
    assert pose[0] == 1.0 and pose[1] == pytest.approx(2.0) and abs(math.remainder(pose[2] - near, math.tau)) < 1e-9
    assert spread_m == pytest.approx(math.hypot(0.5, 0.002)) and spread_rad == pytest.approx(0.002)


def test_the_pallet_on_the_forks_is_registered_where_the_truck_stands():
    r = stood(placed(op_rig()))
    rear = r.loop.rear_in_map()
    reply = forks(r)
    assert reply["t"] == "ack", reply
    st = status(r)
    assert st["placement"]["pallet"]["pose"] == pytest.approx(centre(r, rear), abs=1e-6) == reply["pose"]
    assert st["placement"]["pallet"]["forks"]["depth_m"] == DEPTH
    assert st["register_region"]["register_serial"] == st["placement"]["pallet"]["register_serial"]


def test_the_median_of_the_stand_is_used_not_the_moment_of_the_press():
    r = stood(placed(op_rig()), 5.5)
    rear = r.loop.rear_in_map()
    stand = r.loop.placement._stood  # noqa: SLF001
    for k in range(len(stand) - 20, len(stand)):  # the last second 5 cm and 1 deg off
        stand[k] = (stand[k][0], (rear[0] + 0.05, rear[1], rear[2] + math.radians(1.0)))
    assert forks(r)["pose"] == pytest.approx(centre(r, rear), abs=1e-6)


def test_pressed_again_it_is_registered_anew_at_the_new_depth():
    r = stood(placed(op_rig()))
    rear, first = r.loop.rear_in_map(), forks(r)
    again = forks(r, 0.10)
    assert again["t"] == "ack" and again["placement_rev"] == first["placement_rev"] + 1
    assert status(r)["placement"]["pallet"]["pose"] == pytest.approx(centre(r, rear, 0.10), abs=1e-6)


def test_the_camera_looks_round_it_as_round_a_taped_one():
    r = stood(camera_rig())
    pose = forks(r)["pose"]
    assert r.loop.recognition.s.ranges.calls[-1] == ("site", tuple(pose))


# --- when it is not taken -------------------------------------------------------------------------------------------
def test_a_stand_too_short_to_take_the_median_of_is_told():
    r = placed(op_rig())
    r.tick(20)
    rev = status(r)["placement"]["rev"]
    push(r, 0.3, 0.5)
    assert forks(r)["reason"] == "not_still"
    r.tick(20)
    assert forks(r)["reason"] == "stand_short"
    assert status(r)["placement"]["rev"] == rev and status(r)["placement"]["pallet"] is None
    assert forks(stood(r))["t"] == "ack"


def test_the_places_before_a_push_are_not_in_the_median():
    r = stood(placed(op_rig()))
    push(r, 0.3, 1.0)
    stood(r, FORKS_STAND_S + 1.0)
    rear = r.loop.rear_in_map()
    assert forks(r)["pose"] == pytest.approx(centre(r, rear), abs=1e-3)


def test_without_the_trucks_place_there_is_nothing_to_register(monkeypatch):
    r = stood(placed(op_rig()))
    monkeypatch.setattr(r.loop, "rear_in_map", lambda: None)
    assert forks(r)["reason"] == "relocalize_required"


def test_a_pallet_the_list_still_has_on_the_forks_is_set_down_by_the_field_recovery_first():
    r = stood(placed(op_rig()))
    r.core.targets.carried(PID)
    assert forks(r)["reason"] == "pallet_not_registered"


def test_the_drop_has_no_forks():
    r = stood(placed(op_rig()))
    reply = ask(r, "place", item="drop", id=DROP, forks={"depth_m": 0.1})[0]
    assert reply["reason"] == "invalid"


# --- kept -----------------------------------------------------------------------------------------------------------
def test_it_comes_back_after_a_restart_and_not_on_another_map(tmp_path):
    """Teleop in between, or a restart: the next operating run reads the file of the map it runs on."""
    r = stood(placed(op_rig(), writer=PlacementWriter(tmp_path, "map-1")))
    pose = forks(r)["pose"]
    assert r.loop.placement.close()
    saved, warning = read_placements(tmp_path, "map-1")
    assert warning is None
    r2 = placed(op_rig(), saved=saved)
    r2.loop.placement.restore(r2.loop)
    st = status(r2)
    assert st["placement"]["pallet"]["pose"] == pytest.approx(pose) and st["placement"]["pallet"]["restored"]
    assert read_placements(tmp_path, "map-2")[0] == {}  # a map made again has another id: nothing is placed on it


# --- the truck pushed back by hand ---------------------------------------------------------------------------------
@pytest.mark.parametrize("speed", [0.1, 0.3, 0.6])
def test_the_truck_pushed_back_by_hand_locks_nothing_and_keeps_the_registration(speed):
    r = stood(placed(op_rig(reloc=True, imu=True)))
    pose, before = forks(r)["pose"], r.loop.rear_in_map()
    warned = len(r.loop.warnings)
    push(r, -speed, 2.0 / speed)
    stood(r)
    st = status(r)
    back = r.loop.rear_in_map()
    assert back is not None and math.hypot(back[0] - before[0], back[1] - before[1]) == pytest.approx(2.0, abs=0.05)
    assert r.core.relocalize_generation() is None and r.loop.odom_continuous
    assert [w["kind"] for w in r.loop.warnings[warned:]] == []
    assert st["placement"]["pallet"]["pose"] == pytest.approx(pose)
    assert r.loop.still_since_ns is not None and forks(r)["t"] == "ack"
