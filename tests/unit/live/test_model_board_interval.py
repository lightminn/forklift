"""The model board's uneven STATEs do not end a goto drive after one was skipped; two in a row still do
(tests/integration/model_board.py)."""

import sys
from dataclasses import replace

import pytest
import yaml

from forklift_core.mcu_link.messages import encode
from test_teleop_bridge_cycle import PARAMS, REPO
from test_wheel_assist import LoadedMcu, goto, roll

sys.path.insert(0, str(REPO / "tests" / "integration"))
import model_board  # noqa: E402

# us from the newest STATE back to the two before it, one skipped between them: all six of the record
N113 = [(8438, 29541), (9487, 29276), (9503, 29391), (8442, 29121), (8440, 25868), (9749, 29354)]


def cycle_after(r, gaps_us):
    """One bridge cycle that reads STATEs measured ``gaps_us`` apart, the first that long after the last one read."""
    feed = r.host.on_bytes
    for gap in gaps_us:
        r.now += gap * 1000
        r.mcu.advance(gap)
        feed(encode(r.mcu.state(), 1), r.now)
    r.host.tick(r.now)
    r._pump()
    r.echo()
    r.teleop(speed_ratio=0.1 / r.arbiter.config.teleop_limits.direct_forward_mps)
    rec = r.bridge.cycle(r.now)
    r.recs.append(rec)
    return rec


def driving(params):
    r = goto(LoadedMcu())
    r.bridge.params = params
    roll(r, 0.1)
    return r


@pytest.mark.parametrize(("near", "far"), N113)
def test_one_skipped_state_of_the_model_board_does_not_end_the_drive(near, far):
    rec = cycle_after(driving(model_board.params(PARAMS)), (far - near, near))
    assert rec.get("stop") is None and rec["speed"] is not None and rec["mode"] == "TELEOP"
    # under the truck's own numbers it did
    rec = cycle_after(driving(PARAMS), (far - near, near))
    assert (rec["stop"], rec["mode"]) == ("speed_invalid", "STOPPED")


@pytest.mark.parametrize("params", [PARAMS, model_board.params(PARAMS)], ids=["truck", "model"])
def test_two_skipped_in_a_row_still_end_it(params):
    rec = cycle_after(driving(params), (30_000,))
    assert (rec["stop"], rec["mode"]) == ("speed_invalid", "STOPPED")


def test_the_trucks_own_interval_is_as_it_was():
    es = yaml.safe_load((REPO / "config/real/teleop_bridge.yaml").read_text(encoding="utf-8"))["encoder_speed"]
    assert (es["dt_min_s"], es["dt_max_s"]) == (0.01, 0.025) == (PARAMS.dt_min_s, PARAMS.dt_max_s)
    assert replace(model_board.params(PARAMS), dt_min_s=0.01) == PARAMS  # nothing else moves in the model's either
