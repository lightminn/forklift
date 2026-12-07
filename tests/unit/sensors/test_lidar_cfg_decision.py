"""U3e-2 (Codex round 2 P2-3): an engineering timing bound needs a decision id that is not blank."""

from pathlib import Path

import pytest
import yaml

from forklift_core.sensors.lidar_cfg import APPLIES_KEYS, lidar_config_from

REPO = Path(__file__).resolve().parents[3]


def engineering(decision):
    d = yaml.safe_load((REPO / "config/real/lidar.yaml").read_text())
    d["timing"].update(first_beam_err_s=0.002, basis="engineering", decision_id=decision, basis_doc="docs/bound.md",
                       applies_to={k: "x" for k in APPLIES_KEYS})
    return d


@pytest.mark.parametrize("blank", ["", "  ", "\t"])
def test_a_blank_decision_is_none(blank):
    with pytest.raises(ValueError, match="decision_id"):
        lidar_config_from(engineering(blank))


def _with_usb(usb):
    d = engineering("D-1")
    d["scan_mode"] = "Sensitivity"  # the facts below are the Ultra capsule's (0x84): the mode they were taken in
    d["timing"]["applies_to"] = {"image_id": "sha256:" + "a" * 64, "usb": usb, "host": "jetson", "ans_type": 132,
                                 "sample_period_us": 31.25, "baudrate": 256000}
    return d


@pytest.mark.parametrize("usb", ["10c4:ea60:0001", "10c4:ea60:path=platform-3610000.usb-usb-0:2.1:1.0",
                                 "1a86:7523:path=pci-0000:00:14.0-usb-0:1:1.0"])
def test_the_usb_fact_is_a_serial_or_a_port_path(usb):
    """④a Task 2: an adapter without a serial (or with a duplicated one, named by its by-path link) is told by its
    udev ID_PATH; the bound's usb fact takes either form."""
    assert dict(lidar_config_from(_with_usb(usb)).applies_to)["usb"] == usb


@pytest.mark.parametrize("usb", ["x", "10c4:ea60:", "10C4:ea60:0001", "10c4:ea60:a b", "10c4:ea60:path=",
                                 "10c4:ea60:path=a/b", "10c4:ea60:0001:extra/"])
def test_a_malformed_usb_fact_is_refused(usb):
    with pytest.raises(ValueError, match="applies_to.usb"):
        lidar_config_from(_with_usb(usb))
