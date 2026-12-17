"""The contract document's fixed vectors are the bytes the codec tests use (mcu-link contract 6 and 8.6): a version
bump that re-made the code vectors but left the document's would show here (Codex lift r19 P2)."""

import re
from pathlib import Path

import pytest

import test_bench_messages as bench
import test_messages as ops
from forklift_core.mcu_link.messages import LinkDecoder

CONTRACT = Path(__file__).resolve().parents[3] / "docs" / "interfaces" / "2026-10-22-mcu-link-contract.md"


def _vectors(heading: str, stop: str) -> dict[str, str]:
    text = CONTRACT.read_text(encoding="utf-8")
    start = text.index(heading)
    section = text[start:text.index(stop, start + len(heading))]
    found = {}
    for m in re.finditer(r"^- `([a-z_]+_[0-9a-f]{4})`.*?`([0-9a-f]{16,})`", section, re.M | re.S):
        found[m.group(1)] = m.group(2)
    return found


OPERATING = _vectors("## 6. 고정 시험 벡터", "## 7.")
BENCH = _vectors("### 8.6 고정 시험 벡터", "### 8.7")


def test_every_vector_of_the_document_is_found():
    assert set(OPERATING) == {"arm_1234", "arm_flags_1235", "drive_0007", "drive_lift_lower_000b", "drive_lift_raise_000c",
                              "clear_0008", "disarm_0009", "commission_000a", "state_0102", "state_0103", "state_0104", "state_0105",
                              "state_0106", "state_0107"}
    assert len(BENCH) == 10


@pytest.mark.parametrize("name", sorted(OPERATING))
def test_operating_vectors_match_the_code(name):
    assert OPERATING[name] == getattr(ops, name.upper())
    assert len(LinkDecoder().feed(bytes.fromhex(OPERATING[name]), received_ns=0)) == 1


@pytest.mark.parametrize("name", sorted(BENCH))
def test_bench_vectors_match_the_code(name):
    assert BENCH[name] == getattr(bench, name.upper())
