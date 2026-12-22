"""The mock day's person answers the truck from where the forks really are (tests/integration/mock_day/person.py)."""

import sys
from pathlib import Path

import pytest

pytest.importorskip("websockets")
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "integration" / "mock_day"))
import person  # noqa: E402


@pytest.mark.parametrize("op, lift, verdict", [
    ({"kind": "lifted"}, 0.10, "confirm"), ({"kind": "lifted"}, 0.0, "reject"),
    ({"kind": "settled"}, 0.0, "confirm"), ({"kind": "settled"}, 0.122, "reject"),
    ({"kind": "settled", "drop_surface_m": 0.10}, 0.10, "confirm"),
    ({"kind": "settled", "drop_surface_m": 0.10}, 0.15, "reject"),
    ({"kind": "lifted", "pick_surface_m": 0.10}, 0.105, "reject"), ({"kind": "withdrawn"}, 0.122, "confirm")])
def test_the_person_looks_at_the_forks(tmp_path, op, lift, verdict):
    """Lead 2026-12-23 (HIL 1166799): a pallet 12 cm up was confirmed as down."""
    (tmp_path / "truth_now").write_bytes(person.TRUTH.pack(1.0, 2.0, 3.0, 0.5, 0.0, lift, 0.1))
    assert person.Person(None, tmp_path, {"events": []}).looks(op) == verdict
