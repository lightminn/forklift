"""Transport plan PR-a 5 (docs/plans/2026-12-03-real-full-pipeline.md): the SLAM hold's limit extended over the extract,
bound to one hold of one mission."""

import pytest

from forklift_core.live import real_autonomy as ra
from forklift_core.live.real_hold import EXTRACT_MARGIN_M, HoldAllowance, extract_limit


def test_the_extract_limit_extends_only_past_the_base_and_by_the_extract_and_its_margin():
    assert EXTRACT_MARGIN_M == 0.05
    assert extract_limit(1.34, 0.65) == pytest.approx(1.34 + 0.65 + 0.05)  # 2.04: past the base
    assert extract_limit(0.30, 0.65) == ra.HOLD_MAX_M  # the base's rest covers the extract: never below it
    assert extract_limit(0.79, 0.65, base_m=1.5) == 1.5


def test_an_allowance_is_granted_once_per_hold_and_read_for_that_hold_only():
    a = HoldAllowance(ra.HOLD_MAX_M)
    key = ("m1", (0.0, 0.0, 0.0))
    assert a.limit(key) == 1.5 and a.limit(None) == 1.5
    assert a.grant(key, 1.34, 0.65) == pytest.approx(2.04)
    assert a.grant(key, 1.40, 0.65) is None  # once: h0 is the extract entry's, not a later tick's
    assert a.limit(key) == pytest.approx(2.04)
    assert a.limit(("m2", (0.0, 0.0, 0.0))) == 1.5 and a.limit(("m1", (1.0, 0.0, 0.0))) == 1.5  # another mission/hold
    assert 1.34 + 0.75 > a.limit(key)  # 0.75 m past the entry is past the allowance (hold_too_long)
    a.discard()
    assert a.limit(key) == 1.5
    assert a.grant(key, 1.34, 0.65) is None  # a discarded hold is not granted again
