"""The model board's uneven STATEs do not end a goto drive after one was skipped; two in a row make it stand, disarmed, until it is armed again
(tests/integration/model_board.py)."""

import os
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
    assert (rec.get("stop"), rec["pause"], rec["mode"]) == (None, "speed_invalid", "TELEOP")


@pytest.mark.parametrize("params", [PARAMS, model_board.params(PARAMS)], ids=["truck", "model"])
def test_two_skipped_in_a_row_make_it_stand_and_it_goes_on_when_armed_again(params):
    rec = cycle_after(driving(params), (30_000,))
    assert (rec.get("stop"), rec["pause"], rec["mode"]) == (None, "speed_invalid", "TELEOP")


def test_the_mock_days_bridge_takes_it_in_its_own_process(tmp_path):
    """logins.py runs the CLI as __main__: what the script then loads is the model's (Codex r1 P2)."""
    import subprocess

    world = tmp_path / "day" / "world"
    world.mkdir(parents=True)
    (world / "bench.json").write_text("{}")
    script = tmp_path / "bridge.py"
    script.write_text("from pathlib import Path\nfrom forklift_core.live import real_teleop as rt\n"
                      "from forklift_core.plant.real_vehicle import load_real_vehicle\n"
                      f"C = Path({str(REPO / 'config/real')!r})\n"
                      "print(rt.load_bridge_params(C / 'teleop_bridge.yaml', load_real_vehicle(C / 'vehicle.yaml')).dt_min_s)\n")
    r = subprocess.run([sys.executable, str(REPO / "tests/integration/mock_day/logins.py"), str(script), "--device",
                        "/dev/pts/0", "--bench", "b.json"], capture_output=True, text=True, timeout=60,
                       env={**os.environ, "PYTHONPATH": str(REPO / "src"), "MOCK_DAY_BENCH": str(world / "bench.json")})
    assert r.returncode == 0 and r.stdout.split()[-1] == "0.008", (r.stdout, r.stderr)
    assert "dt_min_s" in (world / "waived.jsonl").read_text()


def test_the_trucks_own_interval_is_as_it_was():
    es = yaml.safe_load((REPO / "config/real/teleop_bridge.yaml").read_text(encoding="utf-8"))["encoder_speed"]
    assert (es["dt_min_s"], es["dt_max_s"]) == (0.01, 0.025) == (PARAMS.dt_min_s, PARAMS.dt_max_s)
    assert replace(model_board.params(PARAMS), dt_min_s=0.01) == PARAMS  # nothing else moves in the model's either
