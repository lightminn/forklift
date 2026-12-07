"""The hardware day's colour delay tool (docs/plans/2026-12-07-teleop-video-mode.md design 8): the flip number's
encoding and decoding, the first sight of each change, every frame's bound from the device timestamps, and the
summary written."""

import importlib.util
import json
import math
from pathlib import Path

import numpy as np
import pytest

REPO = Path(__file__).resolve().parents[3]
_spec = importlib.util.spec_from_file_location("colour_delay", REPO / "tools" / "hwday" / "colour_delay.py")
cd = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(cd)

MS = 1_000_000
B = cd.BLOCKS


# --- the number on the screen ------------------------------------------------------------------------------------
def test_the_number_is_a_gray_code_one_block_per_change():
    seq = [cd.number(k) for k in range(2 * cd.CYCLE)]
    assert len(set(seq[:cd.CYCLE])) == cd.CYCLE and seq[cd.CYCLE:] == seq[:cd.CYCLE]
    assert cd.CYCLE * cd.PERIOD_S >= 120  # repeats only after two minutes (Codex impl r2 P1-2)
    for a, b in zip(seq, seq[1:]):
        assert bin(a ^ b).count("1") == 1  # a frame caught mid-change reads the old or the new number, never a third


def test_bits_and_back():
    for n in range(cd.CYCLE):
        assert cd.from_bits(cd.bits(n)) == n


def synthetic(n, *, h=60, w=20 * B, mid_bit=None):
    """A camera frame of the screen: the blocks side by side, white for a set bit (RGB); ``mid_bit`` grey."""
    img = np.full((h, w, 3), 10, np.uint8)
    for i, on in enumerate(cd.bits(n)):
        x0 = i * w // B
        level = 128 if i == mid_bit else (240 if on else 10)
        img[10:h - 10, x0 + 4:x0 + w // B - 4] = level
    return img


def masks():
    return cd.masks_from(synthetic(cd.CYCLE - 1), synthetic(0),
                         [synthetic(cd.from_bits([j == i for j in range(B)])) for i in range(B)])


def test_a_frame_decodes_to_its_number():
    m = masks()
    for n in (0, 1, 5, 77, 128, 255):
        assert cd.decode(synthetic(n), m) == n


def test_a_block_between_black_and_white_is_unreadable():
    assert cd.decode(synthetic(5, mid_bit=2), masks()) is None


def test_masks_need_every_block_seen():
    with pytest.raises(ValueError):
        cd.masks_from(synthetic(cd.CYCLE - 1), synthetic(0), [synthetic(0)] * B)  # no block lit alone


# --- first sight -------------------------------------------------------------------------------------------------
def changes(n, period=500 * MS, t0=1_000 * MS):
    return [(t0 + k * period, cd.number(k)) for k in range(n)]


def shown(t, n, k=2):
    """``k`` camera frames (33 ms apart) showing ``n`` from ``t``."""
    return [(t + j * 33 * MS, n) for j in range(k)]


def test_the_first_frame_of_a_run_showing_a_number_gives_its_delay():
    ch = changes(4)
    frames = (shown(ch[0][0] + 30 * MS, ch[0][1], 3) + shown(ch[1][0] + 10 * MS, ch[0][1], 1)  # still the old one
              + shown(ch[1][0] + 45 * MS, ch[1][1]) + shown(ch[2][0] + 70 * MS, ch[2][1])
              + shown(ch[3][0] + 80 * MS, ch[3][1]))
    r = cd.pair(ch, frames)
    assert r["delays_ns"] == [30 * MS, 45 * MS, 70 * MS, 80 * MS] and r["missed"] == []


def test_one_misread_frame_never_makes_a_short_delay():
    ch = changes(2)
    frames = (shown(ch[0][0] + 30 * MS, ch[0][1]) + [(ch[1][0] + 5 * MS, ch[1][1])]  # a misread
              + shown(ch[1][0] + 40 * MS, ch[0][1], 1) + shown(ch[1][0] + 90 * MS, ch[1][1]))
    assert cd.pair(ch, frames)["delays_ns"] == [30 * MS, 90 * MS]


def test_unreadable_frames_break_a_run():
    """Codex impl r2 P1-1: a misread, then unreadable frames, then the real change -- the misread starts nothing."""
    ch = changes(2)
    frames = (shown(ch[0][0] + 30 * MS, ch[0][1]) + [(ch[1][0] + 5 * MS, ch[1][1])]
              + [(ch[1][0] + (40 + 33 * j) * MS, None) for j in range(8)] + shown(ch[1][0] + 320 * MS, ch[1][1]))
    assert cd.pair(ch, frames)["delays_ns"] == [30 * MS, 320 * MS]


def test_a_late_frame_of_an_older_number_is_never_paired_with_a_newer_change():
    ch = changes(4)
    frames = shown(ch[0][0] + 1050 * MS, ch[0][1]) + shown(ch[3][0] + 20 * MS, ch[3][1])
    r = cd.pair(ch, frames)
    assert r["delays_ns"] == [1050 * MS, 20 * MS] and r["missed"] == [1, 2]


def test_a_frame_before_its_change_is_not_that_changes():
    """The same number a cycle later: a frame of the earlier showing is not the later change's."""
    ch = changes(cd.CYCLE + 2)
    frames = shown(ch[0][0] + 20 * MS, ch[0][1]) + shown(ch[cd.CYCLE][0] - 80 * MS, ch[0][1])
    r = cd.pair(ch, frames)
    assert r["delays_ns"] == [20 * MS] and cd.CYCLE in r["missed"]


def test_unreadable_frames_are_counted_not_paired():
    ch = changes(2)
    frames = [(ch[0][0] + 10 * MS, None)] + shown(ch[0][0] + 40 * MS, ch[0][1]) + [(ch[1][0] + 5 * MS, None)]
    r = cd.pair(ch, frames)
    assert r["unreadable"] == 2 and r["delays_ns"] == [40 * MS] and r["missed"] == [1]


# --- every frame ---------------------------------------------------------------------------------------------------
D = 123_456 * MS  # the device clock's offset from the host's


def camera(n_changes=40, latency=40 * MS, late=None, screen=10 * MS):
    """A 30 fps camera over ``n_changes`` changes: each frame shows the number on screen when it was captured,
    arrives ``latency`` later (``late``: {frame index: its own latency}), stamped ``ts`` = capture + D."""
    ch = changes(n_changes)
    end = ch[-1][0] + 600 * MS
    frames, cap, j = [], ch[0][0] - 100 * MS, 0
    while cap < end:
        on = [k for k, (c, _n) in enumerate(ch) if c + screen <= cap]
        n = ch[on[-1]][1] if on else None
        lat = (late or {}).get(j, latency)
        frames.append((cap + lat, n, cap + D))
        cap += 33 * MS
        j += 1
    return ch, frames


def bounds(ch, frames):
    r = cd.pair(ch, frames)
    return r, cd.frame_bounds(ch, r["frames"], r["first"])


def test_every_frames_bound_covers_its_true_delay():
    ch, frames = camera()
    _r, fb = bounds(ch, frames)
    assert fb["uncovered"] == 0 and fb["mispaired"] == 0 and fb["why"] is None
    assert min(fb["bounds_ns"]) >= 40 * MS  # never below the true 40 ms
    assert max(fb["bounds_ns"]) <= 40 * MS + 33 * MS + 10 * MS + int(cd.EXPOSURE_S * 1e9)


def test_a_late_frame_after_the_first_sight_is_in_the_bound():
    """Codex impl r2 P1-3: the first sight came at 40 ms, a later frame of the same showing 300 ms late."""
    ch, frames = camera(late={200: 300 * MS})
    r, fb = bounds(ch, frames)
    assert max(r["delays_ns"]) < 150 * MS  # first sight alone would pass
    assert max(fb["bounds_ns"]) >= 300 * MS
    s = cd.summary(r["delays_ns"], missed=r["missed"], unreadable=r["unreadable"], changes=len(ch),
                   profile_sha256=None, frames=fb)
    assert s["pass"] is False and s["delay_bound_s"] >= 0.30


def test_a_mispaired_first_sight_is_no_measurement():
    """Codex impl r2 P1-2: a frame 8 s late taken as a later change's first sight shows as an offset far below."""
    ch, frames = camera()
    r = cd.pair(ch, frames)
    _k, i = r["first"][20]
    f = r["frames"][i]
    r["frames"][i] = (f[0], f[1], f[2] - 8_000 * MS)  # its timestamp says it was taken 8 s earlier
    fb = cd.frame_bounds(ch, r["frames"], r["first"])
    assert fb["mispaired"] >= 1
    s = cd.summary(r["delays_ns"], missed=r["missed"], unreadable=r["unreadable"], changes=len(ch),
                   profile_sha256=None, frames=fb)
    assert s["pass"] is False and "mis-paired" in s["why"]


def test_two_misread_frames_before_a_change_do_not_lower_the_bound():
    """Codex impl r3 P1-2: the two frames just before change 20 misread as its number -- a first sight up to 32 ms
    early, not far enough below the others to count as mis-paired. A true 270 ms delay must not pass."""
    ch, frames = camera(latency=270 * MS)
    c, n = ch[20]
    before = [j for j, f in enumerate(frames) if f[2] - D < c][-2:]
    for j in before:
        f = frames[j]
        frames[j] = (f[0], n, f[2])
    r, fb = bounds(ch, frames)
    assert fb["mispaired"] == 0  # the misread pair is inside the mis-pair margin
    assert min(fb["bounds_ns"]) >= 270 * MS  # the median stays a bound: every frame's true 270 ms is covered
    s = cd.summary(r["delays_ns"], missed=r["missed"], unreadable=r["unreadable"], changes=len(ch),
                   profile_sha256=None, frames=fb)
    assert s["pass"] is False and s["delay_bound_s"] >= 0.27


@pytest.mark.parametrize("ppm", [100, -100])
def test_clock_drift_over_the_window_stays_inside_the_bound(ppm):
    """Codex impl r3 P2-1: 100 ppm of drift moved a 250.5 ms delay to 249.5 ms. The tightest case: every first sight
    began exposing exactly one exposure before its change (its offset is D itself), one more frame per change."""
    lat, exp = 250_500_000, int(cd.EXPOSURE_S * 1e9)
    ch = changes(40)
    t0 = ch[0][0]

    def stamp(cap):
        return cap + D + (cap - t0) * ppm // 1_000_000

    frames, first = [], []
    for k, (c, n) in enumerate(ch):
        first.append((k, len(frames)))
        frames.append((c - exp + lat, n, stamp(c - exp)))
        frames.append((c + 250 * MS + lat, n, stamp(c + 250 * MS)))
    fb = cd.frame_bounds(ch, frames, first)
    assert fb["why"] is None and fb["uncovered"] == 0 and min(fb["bounds_ns"]) >= lat


def test_a_frame_stamped_in_the_hosts_clock_has_no_device_timestamp():
    """Codex impl r3 P1-1: librealsense stamps a frame with the host's arrival time when the metadata is missing;
    that is no capture time, so the frame counts as without a device timestamp."""
    col = cd.Collector()
    col.masks = masks()
    px = synthetic(5)
    col.tap(10 * MS, px, 1, 500.0, "system_time")
    col.tap(20 * MS, px, 2, 510.0, "global_time")
    col.tap(30 * MS, px, 3, 520.0, "hardware_clock")
    assert [f[2] for f in col.frames] == [None, None, 520 * MS]


def test_frames_without_a_device_timestamp_are_no_measurement():
    ch, frames = camera()
    r = cd.pair(ch, [(t, n) for t, n, _ts in frames])
    fb = cd.frame_bounds(ch, r["frames"], r["first"])
    assert fb["why"] and fb["bounds_ns"] == []


# --- the summary -------------------------------------------------------------------------------------------------
def good_frames(max_ns=50 * MS):
    return {"bounds_ns": [30 * MS, max_ns], "uncovered": 0, "mispaired": 0, "why": None}


def test_the_summary_rounds_the_larger_max_up_to_10_ms_and_judges_it():
    s = cd.summary([31 * MS, 45 * MS, 101 * MS], missed=[], unreadable=0, changes=3, profile_sha256="ab" * 32,
                   frames=good_frames(80 * MS))
    assert s["first_sight"]["max_s"] == pytest.approx(0.101) and s["delay_bound_s"] == pytest.approx(0.11)
    assert s["first_sight"]["p50_s"] == pytest.approx(0.045) and s["pass"] is True and s["profile_sha256"] == "ab" * 32
    s2 = cd.summary([31 * MS], missed=[], unreadable=0, changes=1, profile_sha256=None, frames=good_frames(120 * MS))
    assert s2["delay_bound_s"] == pytest.approx(0.12)  # the every-frame max is the larger
    assert cd.summary([260 * MS], missed=[], unreadable=0, changes=1, profile_sha256=None,
                      frames=good_frames())["pass"] is False


def test_too_few_pairs_do_not_pass():
    s = cd.summary([50 * MS] * 10, missed=list(range(90)), unreadable=0, changes=100, profile_sha256=None,
                   frames=good_frames())
    assert s["pass"] is False and "paired" in s["why"]


def test_an_unapprovable_fingerprint_does_not_pass():
    """Codex impl r2 P2-5: the bridge keeps video off for it, so the tool does not call it a pass."""
    s = cd.summary([50 * MS], missed=[], unreadable=0, changes=1, profile_sha256="ab" * 32, frames=good_frames(),
                   approvable=False)
    assert s["pass"] is False and "approvable" in s["why"]


def test_without_the_every_frame_step_there_is_no_pass():
    s = cd.summary([50 * MS], missed=[], unreadable=0, changes=1, profile_sha256=None)
    assert s["pass"] is False


def test_no_pairs_is_no_bound():
    s = cd.summary([], missed=[0, 1], unreadable=0, changes=2, profile_sha256=None)
    assert s["delay_bound_s"] is None and s["pass"] is False and s["missed"] == 2


def test_the_summary_is_written_as_json(tmp_path):
    s = cd.summary([50 * MS], missed=[], unreadable=1, changes=1, profile_sha256="cd" * 32, frames=good_frames())
    out = cd.write(s, tmp_path / "colour_delay.json")
    doc = json.loads(out.read_text())
    assert doc["profile_sha256"] == "cd" * 32 and doc["unreadable"] == 1
    assert not math.isnan(doc["every_frame"]["p99_s"])
