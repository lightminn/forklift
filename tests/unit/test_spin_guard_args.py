"""The runner's spin guard option (docs/plans/2026-12-10-insert-depth-lidar-check.md 3b): off by default, needs the
SLAM link, refused with a boundary record, registered in the near-field contract, wired at both send points."""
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


SLAM = ("--use-perception", "--planning-target", "perception", "--pallet-prior",
        str(ROOT / "config/pallet_prior_epal6.yaml"), "--slam-feedback", "/tmp/slam.sock", "--recognition", "far")


def test_the_spin_guard_is_off_by_default_and_on_with_the_slam_link():
    assert _args().spin_guard == "off"
    assert _args(*SLAM, "--spin-guard", "on").spin_guard == "on"


@pytest.mark.parametrize("extra", [("--spin-guard", "on"),
                                   (*SLAM, "--spin-guard", "on", "--record-boundary")])
def test_the_spin_guard_is_refused_without_the_link_or_with_a_boundary_record(extra, capsys):
    with pytest.raises(SystemExit):
        _args(*extra)
    assert "--spin-guard on needs --slam-feedback" in capsys.readouterr().err


def test_the_near_field_contract_knows_the_spin_guard_off():
    import near_tracking

    assert near_tracking.POST_MEASUREMENT_ARGUMENTS["spin_guard"] == "off"


def test_both_send_points_carry_the_prior_and_report_the_scan_sent():
    import run_transport

    source = Path(run_transport.__file__).read_text()
    assert source.count("prior_from_base=prior_") == 2  # the live async link and the lockstep exchange
    enqueue, exchange = source.index('slam["async_link"].enqueue('), source.index('reply = slam["link"].exchange(')
    sent_calls = [i for i in range(len(source)) if source.startswith("guard_sent()", i)]
    assert any(enqueue < i < exchange for i in sent_calls) and any(i > exchange for i in sent_calls)
    assert 'state["spin_guard"] = slam["spin_guard"].record()' in source
