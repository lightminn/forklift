"""Transport plan PR-b 1 (Codex PR-b round 3 P1-2): a final goal missed on the real transport core stops the wheels on
the tick it is seen as a step -- the e-stop's -- not through the braking slew's last steps (the real loop's
``test_real_loop_endpoint`` checks the tick is marked; this the assembled command on it)."""

from types import SimpleNamespace

import numpy as np
from test_core_scene_replan import DT, make


def test_the_tick_marked_by_a_final_goal_miss_assembles_wheels_zero_and_the_next_does_not():
    core, ms, state, calls, rear, held = make()
    core.options.obstacle_act = True
    stopping = SimpleNamespace(decel_mps2=0.5)  # the obstacle layer's slew (the real run always has the layer)
    core.obstacle = {"layer": SimpleNamespace(permission=SimpleNamespace(config=SimpleNamespace(stopping=stopping)),
                                              known_enabled=False)}
    core.options.command_accel_mps2 = 0.5
    core.settings = {"steering_command_rate_rad_s": 1.0}
    core.hooks.steering_position = lambda: np.zeros(2)
    steering = np.array([0.0, 0.0])
    core.endpoint_stop_t = 0.3
    state["command_speed"] = -0.1
    out = core.assemble_command(0.3, DT, -0.1, 0.0, 0.0, steering, False, False, False, False, False)
    assert out.drive.speed_mps == 0.0
    state["command_speed"] = -0.1
    other = core.assemble_command(0.3 + DT, DT, -0.1, 0.0, 0.0, steering, False, False, False, False, False)
    assert other.drive.speed_mps != 0.0  # the braking slew as before on a tick not marked
