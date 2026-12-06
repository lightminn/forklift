"""Bundle 5b plan 1-2: the patched node's scan_sdk_info names the start's range format (``ranges``: "nr1" -- NaN is an
unsampled slot, +inf a beam with no return; "nan0" -- every zero is NaN). The adapter binds it to that start, a start
whose format changes loses nr1 for good, and the host marks +inf as no-return only on an nr1 frame."""

import math
import sys
from pathlib import Path

import numpy as np
import pytest

from forklift_core.sensors import scan_feed as sf

sys.path.insert(0, str(Path(__file__).resolve().parent))
from test_scan_feed import MS, OFF, head, settled  # noqa: E402
from test_sdk_first_sample import LAUNCH, RUN, SDK_INFO, START_A, START_B, info, v2_id  # noqa: E402
from test_sdk_first_sample import _adapter  # noqa: E402


def stream():
    return _adapter().SdkStream(RUN, LAUNCH)


def sdk_info_of(st, t, start=START_A):
    out, why = st.on_scan(t, 0.098, t + 200 * MS, OFF, frame_id=v2_id(start))
    assert why is None
    return out["sdk"]["source"].get("sdk_info")


# ------------------------------------------------------------------ the adapter

def test_an_nr1_info_is_carried_on_its_starts_frames():
    st = stream()
    assert st.on_info(info(ranges="nr1")) is None
    assert sdk_info_of(st, 10**9) == {**SDK_INFO, "ranges": "nr1"}


def test_an_info_without_ranges_is_carried_as_before():
    st = stream()
    assert st.on_info(info()) is None
    assert sdk_info_of(st, 10**9) == SDK_INFO


def test_a_nan0_info_is_carried():
    st = stream()
    assert st.on_info(info(ranges="nan0")) is None
    assert sdk_info_of(st, 10**9)["ranges"] == "nan0"


def test_an_unknown_ranges_value_keeps_the_timing_facts_and_no_format():
    st = stream()
    assert st.on_info(info(ranges="nr9")) == "ranges_unknown"
    assert st.dropped["info_ranges_unknown"] == 1
    assert sdk_info_of(st, 10**9) == SDK_INFO
    assert st.on_info(info(ranges="nr1")) == "ranges_conflict"  # the start never takes a format afterwards


def test_an_unknown_ranges_value_after_nr1_loses_nr1_for_the_start():
    """Codex 5b impl r1 P2-2: an unknown format on the same live start is not a malformed message the start's
    earlier nr1 outlives."""
    st = stream()
    assert st.on_info(info(ranges="nr1")) is None
    assert st.on_info(info(ranges="nr9")) == "ranges_unknown"
    assert "ranges" not in sdk_info_of(st, 10**9)
    assert st.on_info(info(ranges=7)) == "ranges_unknown"  # not a string either


def test_an_unknown_ranges_value_of_another_run_changes_nothing():
    st = stream()
    assert st.on_info(info(ranges="nr1")) is None
    assert st.on_info(info(ranges="nr9", run="f" * 16)) == "other_run"
    assert sdk_info_of(st, 10**9)["ranges"] == "nr1"


def test_a_ranges_conflict_loses_nr1_for_the_rest_of_the_start_and_keeps_the_timing_facts():
    st = stream()
    assert st.on_info(info(ranges="nr1")) is None
    assert st.on_info(info(ranges="nan0")) == "ranges_conflict"
    assert sdk_info_of(st, 10**9) == SDK_INFO  # timing facts kept: no qualification latch, no ranges
    assert st.on_info(info(ranges="nr1")) == "ranges_conflict"  # a late nr1 never brings it back
    assert sdk_info_of(st, 10**9 + 100 * MS) == SDK_INFO
    assert st.dropped["info_ranges_conflict"] == 2


def test_an_info_without_ranges_after_nr1_is_a_conflict_too():
    st = stream()
    assert st.on_info(info(ranges="nr1")) is None
    assert st.on_info(info()) == "ranges_conflict"
    assert "ranges" not in sdk_info_of(st, 10**9)


def test_a_timing_change_on_the_same_start_is_judged_as_before():
    st = stream()
    assert st.on_info(info(ranges="nr1")) is None
    assert st.on_info(info(ranges="nr1", baudrate=115200)) is None  # the last info of a start wins, as before
    assert sdk_info_of(st, 10**9)["baudrate"] == 115200


def test_the_conflict_belongs_to_its_start_only():
    st = stream()
    assert st.on_info(info(ranges="nr1")) is None
    assert st.on_info(info(ranges="nan0")) == "ranges_conflict"
    assert st.on_info(info(start=START_B, ranges="nr1")) is None
    assert sdk_info_of(st, 10**9, START_B)["ranges"] == "nr1"


# ------------------------------------------------------------------ the host

SRC = {"run": RUN, "start": START_A, **LAUNCH}


def v2_frame(k, ranges, sdk_info):
    h = head(k, n=len(ranges), stamp_kind="sdk_first_sample_rx", gen=5, source={**SRC, "sdk_info": sdk_info})
    return sf.encode_frame(h, np.asarray(ranges, dtype=np.float32), None)


def judged(ranges, sdk_info):
    feed = sf.ScanFeed()
    for k in range(sf.ESTABLISH_COUNT):
        scan, why = feed.judge(v2_frame(k, ranges, sdk_info), 0)
    assert why is None
    return scan


def test_an_nr1_frame_marks_its_infinite_beams_as_no_return_and_keeps_nan_ranges():
    s = judged([2.0, np.inf, np.nan, 13.0, 0.1, np.inf], {**SDK_INFO, "ranges": "nr1"})
    assert list(s.no_return) == [False, True, False, False, False, True]
    assert np.isnan(s.ranges[1]) and np.isnan(s.ranges[5])  # SLAM and the survey see what they saw before


def test_a_frame_without_nr1_has_no_no_return_mask():
    assert judged([2.0, np.inf], SDK_INFO).no_return is None
    assert judged([2.0, np.inf], {**SDK_INFO, "ranges": "nan0"}).no_return is None


def test_an_old_frame_has_no_no_return_mask():
    feed = sf.ScanFeed()
    for scan, why in settled(feed, ranges=[2.0, np.inf] * 4):
        pass
    assert why is None and scan.no_return is None


def test_a_bad_ranges_value_in_the_frame_is_bad_meta():
    feed = sf.ScanFeed()
    _scan, why = feed.judge(v2_frame(0, [2.0, np.inf], {**SDK_INFO, "ranges": "nr9"}), 0)
    assert why == "bad_meta"
