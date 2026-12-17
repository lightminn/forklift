"""The autonomy record's board rows: what a gap between them is read by (lead 2026-12-17, ws1 job 29835)."""

from forklift_core.live import real_autonomy as ra

from real_loop_rig import Rig


def test_a_board_row_carries_the_board_s_time_the_receipt_and_both_wheel_counts():
    r = Rig(frames=True)
    r.start()
    r.submit()
    seen = []
    r.loop.events = seen.append
    for _ in range(6000):
        r.tick()
        rows = [e for e in seen if e.get("t") == "state"]
        if r.permit.state == ra.DRIVING and rows and rows[-1]["wheel_l"] != rows[0]["wheel_l"]:
            break
    else:
        raise AssertionError(f"the wheels never turned in the record: {r.permit.state}")
    assert all(type(e[k]) is int for e in rows for k in ("mcu_us", "rx_ns", "wheel_l", "wheel_r"))
    assert rows[-1]["wheel_r"] != rows[0]["wheel_r"]
