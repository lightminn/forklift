"""The console's note for a clock rate found out of range (lead 2026-12-08): the 12-08 RATE_OUT came from the Jetson's
own CLOCK_MONOTONIC being slewed by systemd-timesyncd in the minutes after its first sync, not from the MCU's HSE. The
note names that and its remedy (restart the console a few minutes later, report a repeat); the verdict is unchanged."""
from types import SimpleNamespace

import teleop_bridge as tb
from forklift_core.live import real_teleop as rt


def _notes(verdict: str, *, state=object()) -> list[str]:
    rate = rt.RateGuard()
    rate.verdict = verdict
    fake = SimpleNamespace(_started_ns=0, _last_rx_ns=0, core=SimpleNamespace(rate=rate, watch=None),
                           host=SimpleNamespace(state=state), start_notes=[], goto_strict=False, display_off={},
                           site_note=None, degrade=False, explore_unseen_shown=False, survey_by_hand=False,
                           no_lidar_notes=lambda: [], profile=None)
    return tb.Bridge.notes(fake, 1_000_000)


def test_rate_out_note_names_the_jetson_clock_and_the_restart():
    notes = _notes(rt.RATE_OUT)
    assert tb.RATE_OUT_NOTE in notes
    assert "Jetson 시계" in tb.RATE_OUT_NOTE and "재시작" in tb.RATE_OUT_NOTE and "보고" in tb.RATE_OUT_NOTE
    assert not any("HSE" in n for n in notes)


def test_no_rate_out_note_while_checking_or_verified():
    assert tb.RATE_OUT_NOTE not in _notes(rt.RATE_UNVERIFIED)
    assert any("MCU 시계 확인 중" in n for n in _notes(rt.RATE_UNVERIFIED))
    assert tb.RATE_OUT_NOTE not in _notes(rt.RATE_VERIFIED)
