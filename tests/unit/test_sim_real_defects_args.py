"""The runner's real-truck defect options (docs/plans/2026-12-10-sim-real-defects.md): off by default, the counted
wheel defects only with a team-spec encoder model, values bounded."""
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "sim/isaac"))


def _args(*extra):
    import run_transport

    argv = sys.argv
    sys.argv = ["run_transport.py", "--base-scene", "scene.usda", "--output", "out", "--seed", "0",
                "--forklift-urdf", str(ROOT / "sim/models/dls08_measured/forklift.urdf"),
                "--pallet-urdf", str(ROOT / "sim/models/epal6_pallet/pallet.urdf"),
                "--pallet-geometry", str(ROOT / "config/pallet_geometry_epal6.yaml"),
                "--settings", str(ROOT / "config/isaac_transport_measured.yaml"), "--record-slam", *extra]
    try:
        return run_transport.arguments()
    finally:
        sys.argv = argv


def test_every_defect_is_off_by_default():
    a = _args()
    assert a.steer_backlash_rad is None and a.wheel_slip_seed is None and a.wheel_radius_error is None
    assert a.wheel_spin_seed is None


def test_the_defects_parse_with_a_team_spec_encoder():
    a = _args("--encoder-model", "team_spec_quantized", "--steer-backlash-rad", "0.117", "--wheel-slip-seed", "98",
              "--wheel-radius-error", "0.01")
    assert (a.steer_backlash_rad, a.wheel_slip_seed, a.wheel_radius_error) == (0.117, 98, 0.01)
    assert _args("--steer-backlash-rad", "0.117").steer_backlash_rad == 0.117  # the play is the plant's: any encoder


@pytest.mark.parametrize("extra, message", [
    (("--wheel-slip-seed", "1"), "--wheel-slip-seed changes what the encoders count"),
    (("--wheel-radius-error", "0.01"), "--wheel-radius-error changes what the encoders count"),
    (("--wheel-spin-seed", "3"), "--wheel-spin-seed changes what the encoders count"),
    (("--encoder-model", "team_spec_quantized", "--wheel-radius-error", "0.2"), "within +-0.1"),
    (("--steer-backlash-rad", "-0.1"), "--steer-backlash-rad must be in [0, 0.5]"),
    (("--steer-backlash-rad", "nan"), "--steer-backlash-rad must be in [0, 0.5]"),
])
def test_out_of_range_or_unbound_defects_are_refused(extra, message, capsys):
    with pytest.raises(SystemExit):
        _args(*extra)
    assert message in capsys.readouterr().err
