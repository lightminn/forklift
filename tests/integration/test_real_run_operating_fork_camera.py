"""The forks' height by the camera on them in the operating run (docs/plans/2026-12-30-fork-height-used.md): a pallet from the floor onto a 10 cm
stand and back, the lift 12 % faster or slower than its table, with the camera and without (the file ~/hwday_looks/fork_camera_off). Judged on
the model board's own fork height. CPU: 4 CPUs or more."""

from __future__ import annotations

import sys
from pathlib import Path

import pytest

pytest.importorskip("websockets")

sys.path.insert(0, str(Path(__file__).resolve().parent))
from test_real_run_hil import mcu_model  # noqa: E402,F401 -- the module's fixture
from test_real_run_operating_raised_drop import DROP_M, onto_the_stand_and_back  # noqa: E402


@pytest.mark.parametrize("camera", ["on", "off"])
@pytest.mark.parametrize("speed", [1.0, 1.12, 0.88])
def test_onto_a_stand_and_back_with_the_forks_height_by_the_camera(mcu_model, tmp_path, speed, camera):  # noqa: F811
    span, up, down = onto_the_stand_and_back(mcu_model, tmp_path, "truck_drawn", speed=speed, camera=camera)
    print("FORK_CAMERA", {"speed": speed, "camera": camera, "up": {k: v for k, v in span["up"].items() if k in ("transport", "lower", "withdraw")},
                          "in_at": span["down"]["insert"], "carried_down": span["down"]["transport"],
                          "ticks": {k: (len(up.get(k, ())), len(down.get(k, ()))) for k in ("lift", "lower", "raise_pick", "settle")}})
    assert max(up["return_home"]) < 0.012 and max(down["return_home"]) < 0.012 and max(down["withdraw"]) < 0.012, span
    if camera == "off":
        return  # whole, as before: how near is the count's
    # never on the stand: the model's stops there, so any touch reads as its height
    assert min(up["lower"]) > DROP_M + 0.0005 and all(0.0 < h - DROP_M < 0.0125 for h in up["withdraw"]), span
    assert all(0.0 < h - DROP_M < 0.0125 for h in down["insert"]), span  # between the pallet's lower boards and its deck
