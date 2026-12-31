"""docs/plans/2026-12-29-truck-errors-hil.md: the two rounds of 2026-12-28's night (run_20261228_231039_4982) on the operating HIL
run, with the truck's own errors: the pallet, where it was picked on the map and where it was put down stand as they did from where
each round began. A round that ends prints ROUND; bench/rounds.py's table is made from its record.

FK_SEEDS (how many), FK_SEED0 (the first), FK_OFF (which errors are left out: slam, noise, late, lidar, wheels, looks; "all"; "whole", the usual: the camera reads
the whole pallet, as main does; without it as the truck did that night)."""

import json
import math
import os

import pytest
import yaml

pytest.importorskip("websockets")

import truck_errors as te  # noqa: E402
from forklift_core.live.real_loop import GO_STOPS  # noqa: E402
from relook_hil import relooking  # noqa: E402
from test_real_run_hil import mcu_model  # noqa: E402,F401

R = math.radians
# rear axle at the start, the pallet as the last reads had it, as the operator had put it on the map, and where it was put down; map
ROUNDS = {"first": ((-2.2332, -3.3202, 0.36411), (2.7355, -0.5731, R(-2.8)), (2.7174, -0.5851, R(-2.0)), (7.1471, -1.0403, R(-4.0))),
          "second": ((-2.2233, -3.3521, 0.35766), (7.1908, -1.0692, R(-3.4)), (7.1471, -1.0403, R(-4.0)), (2.7174, -0.5851, R(-2.0)))}
# the LiDAR stood at 178.8 deg (config/real/lidar.yaml said 180.0 that night): what is told less what is
LIDAR_DEG = 178.8 - yaml.safe_load((te.REPO / "config/real/lidar.yaml").read_text())["mount"]["yaw_deg"]
# the drive wheels' dry friction as the truck's records have it: a stand left at 0.04-0.08 of duty
# (docs/validation/2026-12-22-low-speed-start/README.md), and from the asks of the operating
# runs of 2026-12-28 to 12-30 (docs/plans/2026-12-31-cusp-ends.md): rolling, 4 cm/s asked is next to none, 5 is 5 (0.45 rad/s)
WHEELS = os.environ.get("FK_WHEELS", "0.06:0.08:0.03:0.45")
# the camera's gyro turns with the truck (its bias in rad/s); FK_GYRO=0: it says 0 on and on, and the heading is the wheels'
GYRO = None if os.environ.get("FK_GYRO", "1") == "0" else (0.002, 0.0)
# the camera while the forks go in: "look" (recorded, and what the run makes of it), "side" or "both" steered by (fake_recognition.DeckAsTheTrucks)
DECK = os.environ.get("FK_DECK", "look")
SEEDS = range(int(os.environ.get("FK_SEED0", "0")), int(os.environ.get("FK_SEED0", "0")) + int(os.environ.get("FK_SEEDS", "1")))


@pytest.mark.slow
@pytest.mark.parametrize("seed", SEEDS)
@pytest.mark.parametrize("which", list(ROUNDS))
def test_a_round_of_that_night(mcu_model, tmp_path, which, seed):  # noqa: F811
    start, stood, picked, drop = ROUNDS[which]
    stood, picked, drop = (te.comp(te.inv(start), q) for q in (stood, picked, drop))
    off = set(os.environ.get("FK_OFF", "whole").split(","))
    slam = None if off & {"slam", "all"} else {"lidar_yaw_deg": 0.0 if "lidar" in off else LIDAR_DEG, "noise": "noise" not in off,
                                              "late": "late" not in off, "wheels": "wheels" not in off}
    truck = {"seed": seed, "slam": slam, "looks": False if off & {"looks", "all"} else os.environ.get("FK_LOOKS") or ("whole" if "whole" in off else True)}
    with relooking(mcu_model, tmp_path, linked=True, whole=True, duration_s=1800, pallet=stood, bounds=(-2.0, 12.5, -5.0, 5.0),
                   placed=(0.0, 0.0, 0.0), truck=truck, wheels=WHEELS,
                   gyro=GYRO, deck=DECK) as r:
        r.picked = list(picked)
        end, took = r.one_press(1700, drop=list(drop), person_s=5.0, went_on=(*GO_STOPS, "blade_way_blocked", "insert_aside"))
    print("ROUND", json.dumps({"which": which, "seed": seed, "off": sorted(off), "reason": end["reason"], "took_s": round(took, 1),
                               "called_for": r.called_for, "record": str(tmp_path / "run/run.jsonl")}))
    assert end["reason"] == "complete" and not r.called_for, (end, r.called_for)
