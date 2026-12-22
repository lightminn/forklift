"""A person's STOP against C's relook move on the operating run, the board model driving."""

import json
import time

import pytest

pytest.importorskip("websockets")

from relook_hil import relooking  # noqa: E402
from test_real_run_hil import mcu_model  # noqa: E402,F401
from test_real_run_operating import _motion_bytes  # noqa: E402


@pytest.mark.parametrize("when", ["waiting", "driving"])
def test_a_stop_cancels_the_relooks_own_move_and_nothing_drives_after_it(when, mcu_model, tmp_path):
    """STOP in the 5 s before the move, or once the truck backs: the move is cancelled, the record goes to the person,
    and no moving byte follows -- not after a rearm either."""
    with relooking(mcu_model, tmp_path, c_read_min_m=9.0) as r:
        r.b_driven()
        r.look()
        r.until(lambda: any(e["state"] == "waiting" for e in r.relook_rows()), 60)
        if when == "driving":
            x0 = _x(r)
            r.until(lambda: _x(r) < x0 - 0.02, 60, step=0.05)  # it backs by itself: 2 cm on the way
        assert r.c.ask("stop")["t"] == "ack"
        t_stop = time.monotonic_ns()
        end = r.ended(30)
        print("RELOOK", json.dumps(r.relook_rows()))
        assert end["state"] == "person", end
        if when == "waiting":
            assert end["why"] == "stopped" and not any(e["state"] == "submitted" for e in r.relook_rows())
        else:
            assert end["why"].startswith("move_ended:"), end
        time.sleep(1.0)  # the DISARM is out
        x1 = _x(r)
        r.asked("rearm")
        time.sleep(7.0)  # longer than the 5 s wait
        assert abs(_x(r) - x1) < 0.005
        assert r.relook_rows()[-1]["state"] == "person"
        assert _motion_bytes(r.run.writes(), since_ns=t_stop + 1_000_000_000) == 0


def _x(r):
    return [t for t in r.rows("tick") if t.get("odom")][-1]["odom"][0]
