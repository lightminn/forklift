"""A person's STOP against C's relook move on the operating run, the board model driving."""

import json
import os
import signal
import time

import pytest

pytest.importorskip("websockets")

from relook_hil import relooking  # noqa: E402
from test_real_run_hil import first_stop, its_disarm, mcu_model  # noqa: E402,F401


@pytest.mark.parametrize("when", ["waiting", "driving"])
def test_a_stop_cancels_the_relooks_own_move_and_nothing_drives_after_it(when, mcu_model, tmp_path):
    """STOP in the 5 s before the move, or once the truck moves: the move is cancelled, the record goes to the person,
    and no moving byte follows -- not after a rearm either."""
    with relooking(mcu_model, tmp_path, c_sure_m=0.0) as r:
        r.b_driven()
        r.look()
        r.until(lambda: any(e["state"] == "waiting" for e in r.relook_rows()), 60)
        if when == "driving":
            x0 = _x(r)
            r.until(lambda: _x(r) > x0 + 0.02, 60, step=0.05)  # it drives by itself: 2 cm on the way
        t_ask = time.monotonic_ns()
        assert r.c.ask("stop")["t"] == "ack"
        t_ack = time.monotonic_ns()
        end = r.ended(30)
        print("RELOOK", json.dumps(r.relook_rows()))
        assert end["state"] == "person", end
        if when == "waiting":
            assert end["why"] == "stopped" and not any(e["state"] == "submitted" for e in r.relook_rows())
        else:
            assert end["why"] in ("move_ended:real:stop", "move_ended:real:first_byte:emergency_event"), end
        time.sleep(1.0)  # the DISARM is out
        x1 = _x(r)
        r.asked("rearm")
        time.sleep(7.0)  # longer than the 5 s wait
        assert abs(_x(r) - x1) < 0.005
        assert r.relook_rows()[-1]["state"] == "person"
        assert not r.drives_after(t_ack), "a moving DRIVE after the STOP was taken"
        if when == "driving":
            rows = r.run.rows()
            stop = first_stop(rows, "stop|emergency", t_ask)  # this STOP's own decision and its DISARM on the wire
            dis = its_disarm(rows, stop, time.monotonic_ns())
            print("STOP", {k: stop[k] for k in ("reason", "cause_why")}, "ask->ack ms", (t_ack - t_ask) / 1e6,
                  "ask->DISARM ms", (dis["written_ns"] - t_ask) / 1e6)
            assert dis["written_ns"] - t_ask < 500_000_000


def test_the_relooks_own_move_goes_on_after_the_board_let_go_for_a_moment(mcu_model, tmp_path):
    """The program stands still for 0.3 s in the move to read, longer than the board's command lives: the board lets go, the
    truck arms anew by itself and the same move is driven to its end; nobody is called."""
    with relooking(mcu_model, tmp_path, c_sure_m=0.0) as r:
        r.b_driven()
        r.look()
        r.until(lambda: any(e["state"] == "waiting" for e in r.relook_rows()), 60)
        x0 = _x(r)
        r.until(lambda: _x(r) > x0 + 0.03, 60, step=0.05)
        assert not any(e["state"] == "moved" for e in r.relook_rows())
        before = len(_let_go(r))
        os.kill(r.run.proc.pid, signal.SIGSTOP)
        time.sleep(0.3)
        os.kill(r.run.proc.pid, signal.SIGCONT)
        r.until(lambda: any(e["state"] in ("moved", "person") for e in r.relook_rows()), 60)
        rows = r.relook_rows()
        let_go = _let_go(r)[before:]
        print("RELOOK", json.dumps(rows), let_go, _x(r) - x0)
        moved = next((e for e in rows if e["state"] in ("moved", "person")))
        assert moved["state"] == "moved" and len(let_go) == 1, (moved, let_go)
        assert abs(_x(r) - x0 - moved["step_m"]) < 0.03


def _let_go(r):
    return [e["why"] for e in r.rows("warning") if e.get("kind") == "board_let_go"]


def _x(r):
    return [t for t in r.rows("tick") if t.get("odom")][-1]["odom"][0]
