"""The fault bits and the teleop part-fault set on both sides of the link: ``FaultFlag`` / ``PART_FAULTS`` against
``firmware/core/include/fw/drive.h`` (docs/plans/2026-12-04-teleop-degraded-parts.md 1.2: defined once in mcu_link,
checked against the C header)."""

import re
from pathlib import Path

from forklift_core.mcu_link.messages import FW_STOP_FAULTS, PART_FAULTS, FaultFlag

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


def _macro_value(name: str, text: str) -> int:
    """A DRIVE_* set macro's value: its DRIVE_FAULT_* bits and the DRIVE_* sets it names, expanded (a macro continued
    over lines with a backslash read as one line)."""
    text = re.sub(r"\\\s*\n", " ", text)
    m = re.search(rf"#define\s+{name}\s+\((.*)\)\s*$", text, re.M)
    assert m, f"{name} missing from drive.h"
    value = 0
    for token in (t.strip() for t in m.group(1).split("|")):
        f = re.fullmatch(r"DRIVE_FAULT_(\w+?)(?:\((\d)\))?", token)
        if f:
            base = "DRIVER_FAULT" if f.group(1) == "DRIVER" else f.group(1)  # FaultFlag names DRIVER(c) DRIVER_FAULT_c
            value |= _header_bits()[f.group(1) if f.group(2) is None else f"{base}_{_CH[int(f.group(2))]}"]
        else:
            value |= _macro_value(token, text)
    return value


def test_the_part_faults_match_the_header():
    assert _macro_value("DRIVE_PART_FAULTS", HEADER.read_text()) == int(PART_FAULTS)


def test_the_mt_part_faults_are_the_encoder_ones():
    """Hardware-day review item 8: the MT diagnosis set stays the encoder gap and jumps; the KTH bits are part faults
    but not MT diagnosis, and no range bit is a part fault."""
    text = HEADER.read_text()
    assert _macro_value("DRIVE_MT_PART_FAULTS", text) == int(FaultFlag.ENCODER_GAP | FaultFlag.ENCODER_JUMP_L
                                                              | FaultFlag.ENCODER_JUMP_R)
    assert not PART_FAULTS & (FaultFlag.STEER_OUT_OF_RANGE | FaultFlag.LIFT_OUT_OF_RANGE)

def test_the_firmware_stops_are_the_hosts_stop_set():
    """plan 2026-12-11-fw-minimal-stops: the five conditions the STM stops the truck for by itself, the same bits on
    both sides of the link -- the host reads every other bit as a part cut, not a stop."""
    assert _macro_value("DRIVE_STOP_FAULTS", HEADER.read_text()) == int(FW_STOP_FAULTS)
