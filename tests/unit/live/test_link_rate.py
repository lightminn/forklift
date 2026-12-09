"""The MCU clock-rate guard on the autonomy and observe links (docs/plans/2026-12-10-rate-guard-autonomy-observe.md):
``LinkRate`` feeds a link's DelayBound anchors to a RateGuard, narrows the strict bound's drift allowance once the rate
is verified, and gives the readiness reason."""

import json
from types import SimpleNamespace

from forklift_core.hostclock import RATE_RHO_MAX
from forklift_core.live.link_rate import LinkRate
from forklift_core.live.real_teleop import DRIFT_PREMISE, RATE_OUT, RATE_UNVERIFIED, RATE_VERIFIED, DelayBound
from forklift_core.plant.bringup import Sample

MS = 1_000_000
S = 1_000_000_000


def feed(lr, db, *, seconds, mcu_rate=1.0, boot=7, t0=0, seq0=1000, every=None):
    """Writes every 100 ms (the session check pair first), STATEs every 20 ms received 3 ms after their measurement;
    host stamps are their own RAW twins (a strict bound). Returns the instants ``on_sample`` answered true at."""
    pairs = db.raw_of.__self__ if db.raw_of is not None else None
    a, b = seq0, seq0 + 4000
    db.expect_step(a, b)
    writes, seq_next, t_write, hits = [], a, t0, []
    for k in range(int(seconds * 50)):
        t = t0 + k * 20 * MS
        while t_write <= t:
            if pairs is not None:
                pairs[t_write] = t_write
            db.written(seq_next, t_write)
            writes.append((t_write + 2 * MS, seq_next))
            seq_next = b if seq_next == a else seq_next + 1
            t_write += 100 * MS
        handled = [q for th, q in writes if th <= t]
        state = SimpleNamespace(last_rx_seq=handled[-1] if handled else 0,
                                mcu_time_us=int((t - t0) * mcu_rate) // 1000 + 1_000_000 + t0 // 1000, boot_id=boot)
        rx = t + 3 * MS
        if pairs is not None:
            pairs[rx] = rx
        db.add(Sample(rx, state))
        if lr.on_sample():
            hits.append(t)
        if every is not None:
            every(t)
    return hits


def strict():
    pairs = {}
    return DelayBound(raw_of=pairs.get)


def test_a_true_rate_verifies_and_narrows_the_strict_drift_allowance():
    db = strict()
    lr = LinkRate(db, RATE_RHO_MAX)
    assert lr.reason() is None and lr.waiting() and db.drift_max == RATE_RHO_MAX  # unverified: the ARM waits
    feed(lr, db, seconds=60)  # round trips up to ~25 ms: about b / rho of baseline
    assert lr.guard.verdict == RATE_VERIFIED and lr.reason() is None and not lr.waiting()
    assert DRIFT_PREMISE <= db.drift_max < RATE_RHO_MAX


def test_a_one_percent_fast_mcu_is_out_of_range_once():
    db = strict()
    lr = LinkRate(db, RATE_RHO_MAX)
    hits = feed(lr, db, seconds=10, mcu_rate=1.01)
    assert lr.guard.verdict == RATE_OUT and lr.reason() == "clock_rate" and not lr.waiting()
    assert len(hits) == 1  # the edge: the loop latches once, at the STATE that showed it
    assert db.drift_max == RATE_RHO_MAX  # never narrowed on a rate that did not verify


def test_out_of_range_after_a_verified_rate_takes_the_narrowed_allowance_back():
    db = strict()
    lr = LinkRate(db, 0.05)  # a quick verification (the HIL rho), then the MCU runs 10 % fast
    feed(lr, db, seconds=5)
    assert lr.guard.verdict == RATE_VERIFIED
    hits = feed(lr, db, seconds=5, mcu_rate=1.1, t0=5 * S, seq0=9000)
    assert lr.guard.verdict == RATE_OUT and len(hits) == 1
    assert db.drift_max == db.base_drift


def test_a_new_boot_starts_over():
    db = strict()
    lr = LinkRate(db, 0.05)
    feed(lr, db, seconds=5)
    assert lr.guard.verdict == RATE_VERIFIED
    db.restart_check()  # the loop's resession on the new boot
    lr.reset()
    assert lr.guard.verdict == RATE_UNVERIFIED and db.drift_max == db.base_drift
    assert lr.reason() is None and lr.waiting()


def test_a_non_strict_bound_keeps_its_premise_and_gives_no_reason():
    """A MONOTONIC-only bound is a unit assembly's (every production transport is strict since #890)."""
    db = DelayBound()
    lr = LinkRate(db, RATE_RHO_MAX)
    hits = feed(lr, db, seconds=10, mcu_rate=1.01)
    assert lr.reason() is None and not lr.waiting() and hits == []
    assert db.drift_max == DRIFT_PREMISE


def test_the_view_crosses_the_wire():
    """An unbounded upper end is null: console.wire.encode drops a message holding inf (Codex plan r1 P2-5)."""
    from console.wire import encode

    db = strict()
    lr = LinkRate(db, RATE_RHO_MAX)
    assert lr.view()["verdict"] == RATE_UNVERIFIED and lr.view()["range"] is None
    lr.guard.range = (0.4, float("inf"))
    v = lr.view()
    assert v["range"] == [0.4, None]
    assert encode({"t": "real_status", "rate": v}) is not None
    json.dumps(v, allow_nan=False)


def test_a_reconnect_on_the_same_boot_does_not_reuse_the_old_connections_anchor():
    """Codex impl r1 P2-2: restart_check keeps the bound's last anchor; the reset marks it used, so the new connection
    builds its own baseline -- one fresh anchor 70 s later (past b / rho) does not verify the rate at once."""
    db = strict()
    lr = LinkRate(db, RATE_RHO_MAX)
    feed(lr, db, seconds=60)
    assert lr.guard.verdict == RATE_VERIFIED
    db.restart_check()
    lr.reset()
    assert lr.guard.verdict == RATE_UNVERIFIED and db.drift_max == db.base_drift
    feed(lr, db, seconds=0.5, t0=130 * S, seq0=20000)  # a 70 s outage, then a short new session on the same boot
    assert lr.guard.verdict == RATE_UNVERIFIED and lr.waiting()
