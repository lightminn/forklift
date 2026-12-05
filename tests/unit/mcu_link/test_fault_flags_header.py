"""The fault bits and the teleop part-fault set on both sides of the link: ``FaultFlag`` / ``PART_FAULTS`` against
``firmware/core/include/fw/drive.h`` (docs/plans/2026-12-04-teleop-degraded-parts.md 1.2: defined once in mcu_link,
checked against the C header)."""

import re
from pathlib import Path

from forklift_core.mcu_link.messages import PART_FAULTS, FaultFlag

HEADER = Path(__file__).resolve().parents[3] / "firmware" / "core" / "include" / "fw" / "drive.h"
_SHIFT = re.compile(r"#define\s+DRIVE_FAULT_(\w+?)(\((\w+)\))?\s+\(1u\s*<<\s*\(?\s*(\d+)\s*(\+\s*\(\w+\))?\)?\)")
_CH = "LRMH"


def _header_bits() -> dict[str, int]:
    bits = {}
    for m in _SHIFT.finditer(HEADER.read_text()):
        name, param, base = m.group(1), m.group(3), int(m.group(4))
        if param is None:
            bits[name] = 1 << base
        elif name == "DRIVER" or name == "OVERCURRENT":
            for ch in range(4):
                bits[f"{name}_{_CH[ch]}" if name == "OVERCURRENT" else f"DRIVER_FAULT_{_CH[ch]}"] = 1 << (base + ch)
        else:  # ENCODER_STUCK(w) etc.: w = 0 L, 1 R
            for w in range(2):
                bits[f"{name}_{_CH[w]}"] = 1 << (base + w)
    return bits


def test_every_fault_bit_matches_the_header():
    bits = _header_bits()
    assert set(bits) == {f.name for f in FaultFlag}
    for f in FaultFlag:
        assert bits[f.name] == int(f), f.name


def test_the_part_faults_match_the_header():
    text = HEADER.read_text()
    m = re.search(r"#define\s+DRIVE_PART_FAULTS\s+\(([^)]*\([^)]*\)[^\n]*)\n", text)
    assert m, "DRIVE_PART_FAULTS missing from drive.h"
    names = re.findall(r"DRIVE_FAULT_(\w+?)(?:\((\d)\))?(?=[\s|)])", m.group(1))
    value = 0
    for name, w in names:
        value |= _header_bits()[name if w == "" else f"{name}_{_CH[int(w)]}"]
    assert value == int(PART_FAULTS)
