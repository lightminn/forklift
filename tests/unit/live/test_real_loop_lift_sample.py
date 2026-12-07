"""Refusal bundle 4 item 3 (docs/plans/2026-12-07-refusal-bundle-4.md, Codex r5 P2-1 and P3): the loop's
``lift_sample()`` -- the newest STATE's lift, receipt, delay bound and freshness, and the extremes of every STATE received
within the core's LIFT_SAMPLE_GAP_S up to it (one read carries several STATEs); no delay estimator is never a stand."""

import math
from types import SimpleNamespace

from forklift_core.live.real_loop import RealLoop
from forklift_core.mission.core import MissionCore

MS = 1_000_000


def loop(lifts_at, *, estimator=True, now_ms=None, delay_s=0.01):
    """A loop holding STATEs ``(receipt ms, lift m)``, each with ``delay_s`` as its bound."""
    samples = [SimpleNamespace(host_ns=int(ms * MS), state=SimpleNamespace(lift_m=lift, boot_id=1, mcu_time_us=i))
               for i, (ms, lift) in enumerate(lifts_at)]
    now_ns = int((lifts_at[-1][0] if now_ms is None else now_ms) * MS)
    return SimpleNamespace(samples=samples, delay_bound=object() if estimator else None,
                           _sample_delay={(1, i): (None, delay_s) for i in range(len(samples))},
                           _t=lambda ns: ns / 1e9, clock=lambda: now_ns,
                           host=SimpleNamespace(cfg=SimpleNamespace(state_max_age_s=0.05)),
                           core=SimpleNamespace(LIFT_SAMPLE_GAP_S=MissionCore.LIFT_SAMPLE_GAP_S))


def test_the_extremes_cover_every_state_of_the_last_gap():
    lp = loop([(900, 0.090), (1000, 0.075), (1000, 0.071), (1010, 0.070)])
    v, rx, delay, fresh, lo, hi = RealLoop.lift_sample(lp)
    assert v == 0.070 and rx == 1.010 and delay == 0.01 and fresh
    assert (lo, hi) == (0.070, 0.075)  # 900 ms is more than 0.1 s before the newest


def test_an_old_newest_state_is_not_fresh():
    v, rx, delay, fresh, lo, hi = RealLoop.lift_sample(loop([(1000, 0.07)], now_ms=1050))
    assert delay == 0.01 and not fresh  # 50 ms + 10 ms bound > 50 ms


def test_no_delay_estimator_is_never_a_stand_but_the_height_is_fresh():
    v, rx, delay, fresh, lo, hi = RealLoop.lift_sample(loop([(1000, 0.07)], estimator=False))
    assert delay is None  # Codex r5 P3: a rig without the estimator is not delay 0 -- never a residual stand
    assert fresh  # Codex r6 P2: the target height still counts on the receipt age
    assert not RealLoop.lift_sample(loop([(1000, 0.07)], estimator=False, now_ms=1060))[3]


def test_a_missing_lift_in_the_window_is_not_fresh():
    v, rx, delay, fresh, lo, hi = RealLoop.lift_sample(loop([(990, None), (1000, 0.07)]))
    assert not fresh and math.isnan(lo)


def test_no_state_yet():
    lp = loop([(1000, 0.07)])
    lp.samples = []
    v, rx, delay, fresh, lo, hi = RealLoop.lift_sample(lp)
    assert math.isnan(v) and rx is None and delay is None and not fresh


def test_the_session_result_carries_the_accepted_height():
    from forklift_core.live.real_loop import RealSession

    rows = {"lift_target_residual": [{"measured_m": 0.07, "target_m": 0.10}],
            "lift_accepted": {"measured_m": 0.07, "target_m": 0.10}}
    cmds = SimpleNamespace(mission_id="m1", mission=None, status="done", end_reason="s10_lifted", end_logged_for="m1",
                           close_open=lambda t: None, take_clock=lambda: None)
    core = SimpleNamespace(commands=cmds, ms=SimpleNamespace(), abandon_jobs=lambda t: None,
                           end_reset=lambda t, release_allowed: {"state": dict(rows)})
    session = RealSession(core, SimpleNamespace())
    entry = session.end_mission(1.0, lift_m=None, release_allowed=True)
    assert entry["lift_accepted"] == rows["lift_accepted"]  # Codex r5 P2-3: which height the operator accepted
    assert entry["lift_target_residual"] == rows["lift_target_residual"]
