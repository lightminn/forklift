"""The hardware day's colour delay tool (docs/plans/2026-12-07-teleop-video-mode.md design 8): the flip number's
encoding and decoding, the pairing of each change with the first frame showing it, and the summary written."""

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


# --- the number on the screen ------------------------------------------------------------------------------------
def test_the_number_is_a_gray_code_one_block_per_change():
    seq = [cd.number(k) for k in range(32)]
    assert len(set(seq[:16])) == 16 and seq[16:] == seq[:16]  # repeats every 16 changes (8 s)
    for a, b in zip(seq, seq[1:]):
        assert bin(a ^ b).count("1") == 1  # a frame caught mid-change reads the old or the new number, never a third


def test_bits_and_back():
    for n in range(16):
        assert cd.from_bits(cd.bits(n)) == n


def synthetic(n, *, h=60, w=80, mid_bit=None):
    """A camera frame of the screen: four blocks side by side, white for a set bit (RGB); ``mid_bit`` grey."""
    img = np.full((h, w, 3), 10, np.uint8)
    for i, on in enumerate(cd.bits(n)):
        x0 = i * w // 4
        level = 128 if i == mid_bit else (240 if on else 10)
        img[10:h - 10, x0 + 4:x0 + w // 4 - 4] = level
    return img


def masks():
    return cd.masks_from(synthetic(15), synthetic(0), [synthetic(cd.from_bits([j == i for j in range(4)]))
                                                       for i in range(4)])


def test_a_frame_decodes_to_its_number():
    m = masks()
    for n in range(16):
        assert cd.decode(synthetic(n), m) == n


def test_a_block_between_black_and_white_is_unreadable():
    assert cd.decode(synthetic(5, mid_bit=2), masks()) is None


def test_masks_need_every_block_seen():
    with pytest.raises(ValueError):
        cd.masks_from(synthetic(15), synthetic(0), [synthetic(0)] * 4)  # no block lit alone


# --- pairing -----------------------------------------------------------------------------------------------------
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
    """Codex impl r1 P1-2: a lone frame decoding to the new number before it is really shown is not its start."""
    ch = changes(2)
    frames = (shown(ch[0][0] + 30 * MS, ch[0][1]) + [(ch[1][0] + 5 * MS, ch[1][1])]  # a misread
              + shown(ch[1][0] + 40 * MS, ch[0][1], 1) + shown(ch[1][0] + 90 * MS, ch[1][1]))
    assert cd.pair(ch, frames)["delays_ns"] == [30 * MS, 90 * MS]


def test_a_late_frame_of_an_older_number_is_never_paired_with_a_newer_change():
    ch = changes(4)
    # change 0's number shows only 1.05 s late (after changes 1 and 2), never change 1's or 2's
    frames = shown(ch[0][0] + 1050 * MS, ch[0][1]) + shown(ch[3][0] + 20 * MS, ch[3][1])
    r = cd.pair(ch, frames)
    assert r["delays_ns"] == [1050 * MS, 20 * MS]
    assert r["missed"] == [1, 2]


def test_a_frame_before_its_change_is_not_that_changes():
    """The same number 16 changes later: a frame of the earlier showing is not the later change's."""
    ch = changes(18)
    frames = shown(ch[0][0] + 20 * MS, ch[0][1]) + shown(ch[16][0] - 40 * MS, ch[0][1])
    r = cd.pair(ch, frames)
    assert r["delays_ns"] == [20 * MS] and 16 in r["missed"]


def test_unreadable_frames_are_counted_not_paired():
    ch = changes(2)
    frames = [(ch[0][0] + 10 * MS, None)] + shown(ch[0][0] + 40 * MS, ch[0][1]) + [(ch[1][0] + 5 * MS, None)]
    r = cd.pair(ch, frames)
    assert r["unreadable"] == 2 and r["delays_ns"] == [40 * MS] and r["missed"] == [1]


# --- the summary -------------------------------------------------------------------------------------------------
def test_the_summary_rounds_the_max_up_to_10_ms_and_judges_it():
    s = cd.summary([31 * MS, 45 * MS, 101 * MS], missed=[], unreadable=0, changes=3, profile_sha256="ab" * 32)
    assert s["max_s"] == pytest.approx(0.101) and s["delay_bound_s"] == pytest.approx(0.11)
    assert s["p50_s"] == pytest.approx(0.045) and s["pass"] is True and s["profile_sha256"] == "ab" * 32
    assert cd.summary([260 * MS], missed=[], unreadable=0, changes=1, profile_sha256=None)["pass"] is False
    exact = cd.summary([120 * MS], missed=[], unreadable=0, changes=1, profile_sha256=None)
    assert exact["delay_bound_s"] == pytest.approx(0.12)


def test_too_few_pairs_do_not_pass():
    """Codex impl r1 P2-1: a camera lost mid-run leaves a few pairs, not the run's bound."""
    s = cd.summary([50 * MS] * 10, missed=list(range(90)), unreadable=0, changes=100, profile_sha256=None)
    assert s["pass"] is False and "paired" in s["why"] and s["delay_bound_s"] == pytest.approx(0.05)


def test_no_pairs_is_no_bound():
    s = cd.summary([], missed=[0, 1], unreadable=0, changes=2, profile_sha256=None)
    assert s["delay_bound_s"] is None and s["pass"] is False and s["missed"] == 2


def test_the_summary_is_written_as_json(tmp_path):
    s = cd.summary([50 * MS], missed=[], unreadable=1, changes=1, profile_sha256="cd" * 32)
    out = cd.write(s, tmp_path / "colour_delay.json")
    doc = json.loads(out.read_text())
    assert doc["profile_sha256"] == "cd" * 32 and doc["unreadable"] == 1 and not math.isnan(doc["p99_s"])
