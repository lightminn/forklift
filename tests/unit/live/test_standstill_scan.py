"""PR-c2 C-hw (transport plan PR-c, Cx4-P2-2; replaces the hardware day's row 14c): at the ``lifted`` and ``settled``
confirmations the run records one scan -- the newest whose whole beam span lies inside the still span up to the
confirmation -- with its raw beams, the lift samples over that span and the settings in effect. No such scan is a row
with the reason; the transport goes on either way."""

import numpy as np

from forklift_core.live.real_layer import RealScan
from forklift_core.live.standstill_scan import StandstillScans


def scan(first, last, n=4):
    a = np.linspace(-1.0, 1.0, n)
    return RealScan(sensor="lidar", first_s=first, last_s=last, angles_rad=a, ranges_m=np.full(n, 2.0),
                    valid=np.ones(n, bool), self_hit=np.zeros(n, bool), limit_m=np.full(n, 3.0))


SETTINGS = {"layer_sha256": "aa", "lidar_sha256": "bb"}


def test_the_newest_scan_inside_the_still_span_is_recorded_with_its_beams_and_lift():
    s = StandstillScans(SETTINGS)
    for sc in (scan(9.0, 9.1), scan(10.0, 10.1), scan(10.2, 10.3), scan(10.6, 10.7)):
        s.offer(sc)
    lift = [(9.95, 0.10), (10.05, 0.101), (10.25, 0.1005), (10.65, 0.2)]
    row = s.confirm("lifted", 4, t_s=10.5, still_since_s=9.95, lift_samples=lift)
    assert row["t"] == "standstill_scan" and row["kind"] == "lifted" and row["serial"] == 4
    assert (row["first_s"], row["last_s"]) == (10.2, 10.3)  # the newest fully inside [9.95, 10.5]
    assert row["ranges_m"] == [2.0] * 4 and row["valid"] == [True] * 4 and row["limit_m"] == [3.0] * 4
    assert row["self_hit"] == [False] * 4 and len(row["angles_rad"]) == 4
    assert row["lift"] == [[10.25, 0.1005]]  # the lift samples over the scan's span
    assert row["still_since_s"] == 9.95 and row["settings"] == SETTINGS and "reason" not in row


def test_no_scan_inside_the_still_span_is_a_row_with_the_reason():
    s = StandstillScans(SETTINGS)
    s.offer(scan(9.9, 10.05))  # starts before the still span
    row = s.confirm("settled", 7, t_s=10.5, still_since_s=10.0, lift_samples=[])
    assert row == {"t": "standstill_scan", "kind": "settled", "serial": 7, "time_s": 10.5, "still_since_s": 10.0,
                   "reason": "no_scan_inside_still_span", "settings": SETTINGS}


def test_not_still_at_the_confirmation_is_a_row_with_the_reason():
    s = StandstillScans(SETTINGS)
    s.offer(scan(10.0, 10.1))
    row = s.confirm("lifted", 1, t_s=10.5, still_since_s=None, lift_samples=[])
    assert row["reason"] == "not_still" and "ranges_m" not in row


def test_the_ring_keeps_only_the_newest_scans():
    s = StandstillScans(SETTINGS, keep=2)
    for k in range(5):
        s.offer(scan(10.0 + k * 0.1, 10.05 + k * 0.1))
    row = s.confirm("lifted", 1, t_s=11.0, still_since_s=10.0, lift_samples=[])
    assert row["first_s"] == 10.4
    assert len(s.scans) == 2


# --- on the fake truck: the full transport records one at lifted and one at settled --------------------------------
def test_the_full_transport_records_a_standstill_scan_at_lifted_and_at_settled():
    from real_loop_rig import Rig
    from test_real_loop_full_transport import run_until

    r = Rig(frames=True, operator="confirm_all", full_transport=True)
    r.start()
    r.loop.standstill = StandstillScans(SETTINGS)
    r.events = []
    r.loop.events = r.events.append
    feed = r.loop.scan_feed

    def offer(now_ns):  # a revolution ending 20 ms before each tick (the layer's own feed, if any, goes on)
        t = r.loop._t(now_ns)  # noqa: SLF001
        r.loop.standstill.offer(scan(t - 0.12, t - 0.02))
        if feed is not None:
            feed(now_ns)

    r.loop.scan_feed = offer
    r.submit()
    run_until(r, lambda rec: r.core.ms.phase == "complete")
    rows = [e for e in r.events if e.get("t") == "standstill_scan"]
    assert [x["kind"] for x in rows] == ["lifted", "settled"], rows
    for x in rows:
        assert "reason" not in x, x  # a scan inside the still span was found
        assert x["still_since_s"] <= x["first_s"] < x["last_s"] <= x["time_s"]


def test_s10_records_its_lifted_confirmation_before_the_end_resets_the_core():
    # Codex PR-c2 impl round 1 P2-7: S10 ends on the tick its lifted confirmation is taken; the collection then resets
    # the core's operator_checks, so the row is taken before the collection
    from real_loop_rig import Rig
    from test_real_loop_full_transport import run_until

    r = Rig(frames=True, operator="confirm_all")
    r.start()
    r.loop.standstill = StandstillScans(SETTINGS)
    r.events = []
    r.loop.events = r.events.append
    r.submit()
    run_until(r, lambda rec: bool(r.loop.session.results))  # S10 ends at s10_lifted
    rows = [e for e in r.events if e.get("t") == "standstill_scan"]
    assert [x["kind"] for x in rows] == ["lifted"], rows
