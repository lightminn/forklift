"""P0-4 4a: the Isaac actuation extracted from drive() makes the same robot calls (sim-to-real plan)."""

import ast
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "sim" / "isaac"))
from isaac_plant import IsaacPlant  # noqa: E402

WHEELS, STEERS, LIFT = [3, 4, 5, 6], [1, 2], [7]


class Robot:
    def __init__(self):
        self.calls = []

    def apply_action(self, action):
        self.calls.append(("apply_action", action))

    def get_articulation_controller(self):
        self.calls.append(("get_articulation_controller", None))
        return "controller"


def action(**kw):
    return SimpleNamespace(**kw)


def same(a, b):
    assert set(vars(a)) == set(vars(b))
    for k in vars(a):
        x, y = getattr(a, k), getattr(b, k)
        if isinstance(x, np.ndarray) or isinstance(y, np.ndarray):
            assert isinstance(x, np.ndarray) and isinstance(y, np.ndarray) and x.dtype == y.dtype
            assert np.array_equal(x, y)
        else:
            assert x == y


def test_each_method_makes_the_call_drive_made():
    r = Robot()
    p = IsaacPlant(r, action, WHEELS, STEERS, LIFT)
    rates, steering = np.array([1.0, 2.0, 3.0, 4.0]), np.array([0.1, 0.2])
    p.zero_wheels()
    p.hold_lift(0.12)
    p.drive_wheels(rates, None)
    p.drive_wheels(rates, np.array([5.0, 6.0, 7.0, 8.0]))
    p.steer(steering)
    assert p.controller() == "controller"
    expected = [
        action(joint_velocities=np.zeros(len(WHEELS)), joint_indices=WHEELS),
        action(joint_positions=np.array([0.12]), joint_indices=LIFT),
        action(joint_velocities=rates, joint_positions=None, joint_indices=WHEELS),
        action(joint_velocities=rates, joint_positions=np.array([5.0, 6.0, 7.0, 8.0]), joint_indices=WHEELS),
        action(joint_positions=steering, joint_indices=STEERS),
    ]
    applied = [a for name, a in r.calls if name == "apply_action"]
    assert len(applied) == len(expected)
    for got, want in zip(applied, expected, strict=True):
        same(got, want)
    assert [name for name, _ in r.calls] == ["apply_action"] * 5 + ["get_articulation_controller"]
    assert applied[2].joint_velocities is rates and applied[4].joint_positions is steering  # passed through as is


def test_rebinding_the_robot_redirects_the_calls():
    a, b = Robot(), Robot()
    p = IsaacPlant(a, action, WHEELS, STEERS, LIFT)
    p.robot = b
    p.zero_wheels()
    assert a.calls == [] and len(b.calls) == 1


def test_drive_makes_no_direct_actuation_or_gain_call():
    """Every actuation in drive() goes through the plant (4a); the steering probe outside drive() is not part of it."""
    tree = ast.parse((ROOT / "sim" / "isaac" / "run_transport.py").read_text())
    drive = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == "drive")
    direct = [n.lineno for n in ast.walk(drive)
              if isinstance(n, ast.Attribute) and n.attr in ("apply_action", "get_articulation_controller")
              and isinstance(n.value, ast.Name) and n.value.id == "robot"]
    assert direct == []
    plant_made = [n.lineno for n in ast.walk(drive) if isinstance(n, ast.Call)
                  and isinstance(n.func, ast.Name) and n.func.id == "IsaacPlant"]
    assert len(plant_made) == 1


def test_the_shared_contract_on_the_isaac_plant():
    from forklift_core.control.path_tracking import AckermannGeometry
    from forklift_core.plant.kinematics import AckermannKinematics
    from forklift_core.plant.port import PlantCommand, PortResult

    r = Robot()
    p = IsaacPlant(r, action, WHEELS, STEERS, LIFT)
    kin = AckermannKinematics(AckermannGeometry(0.66, 0.53, 0.125, 0.26, 8.0), 1.0)
    d = kin.command(0.3, 0.1)
    cmd = PlantCommand(0, 0, 0, 0, d, tuple(d.steering_rad), 0.05, "target")
    assert p.command(cmd) == PortResult("queued")
    applied = [a for _, a in r.calls]
    assert np.array_equal(applied[0].joint_velocities, np.asarray(d.wheel_rates_rad_s))
    assert np.array_equal(applied[1].joint_positions, np.asarray(d.steering_rad))
    assert np.array_equal(applied[2].joint_positions, np.array([0.05]))
    keep = PlantCommand(0, 0, 0, 0, d, tuple(d.steering_rad), 0.05, "keep")
    r.calls.clear()
    p.command(keep)
    assert len(r.calls) == 2  # no lift target under keep


class JointRobot(Robot):
    def __init__(self, q, qd=None):
        super().__init__()
        self.q, self.qd = q, qd

    def get_joint_positions(self):
        self.calls.append(("get_joint_positions", None))
        return self.q

    def get_joint_velocities(self):
        self.calls.append(("get_joint_velocities", None))
        return self.qd


def test_a_sample_is_one_joint_read_with_todays_indexing():
    """P0-4 4b: steering and lift come from the one read, as drive() indexed them (q[steers], q[lift_index[0]])."""
    q = np.arange(8, dtype=np.float32) / 10
    r = JointRobot(q, qd=np.ones(8))
    p = IsaacPlant(r, action, WHEELS, STEERS, LIFT)
    s = p.sample(1.5)
    assert r.calls == [("get_joint_positions", None)]
    assert np.array_equal(s.steering, q[STEERS]) and s.steering.dtype == q.dtype
    assert s.lift_m == q[LIFT[0]] and type(s.lift_m) is type(q[LIFT[0]])
    assert s.raw_joints is q and s.sample_time_s == 1.5 and s.wheel_counts is None
    assert np.array_equal(p.joint_velocities(), np.ones(8)) and r.calls[-1] == ("get_joint_velocities", None)


def test_a_steering_play_moves_the_joints_only_past_it_and_the_sample_reads_the_motor_side():
    """docs/plans/2026-12-10-sim-real-defects.md: the command is the motor side, the joint target the wheel side."""
    from forklift_core.plant.sim_defects import SteeringPlay

    class Joints(Robot):
        def __init__(self):
            super().__init__()
            self.q = np.zeros(8)

        def apply_action(self, a):
            super().apply_action(a)
            if getattr(a, "joint_indices", None) == STEERS:
                self.q[STEERS] = a.joint_positions  # the joints reach their targets

        def get_joint_positions(self):
            return self.q.copy()

    r = Joints()
    p = IsaacPlant(r, action, WHEELS, STEERS, LIFT, play=SteeringPlay(0.1))
    p.steer(np.array([0.0, 0.0]))
    p.steer(np.array([0.04, 0.04]))
    assert np.allclose(r.q[STEERS], 0.0)  # inside the play: the wheels stand
    assert np.allclose(p.sample().steering, 0.04) and np.allclose(p.steering_offset(), 0.04)
    p.steer(np.array([0.2, 0.2]))
    assert np.allclose(r.q[STEERS], 0.15) and np.allclose(p.sample().steering, 0.2)
    assert np.allclose(IsaacPlant(r, action, WHEELS, STEERS, LIFT).steering_offset(), 0.0)  # no play: nothing added
