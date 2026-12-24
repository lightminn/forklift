"""The bridge's configuration against the model board (``mcu_model``), for the HILs only.

The real board measures every 10.000 ms (23536 STATEs of the truck, 2026-12-22). The model board runs on the host's
clock and wakes when the host lets it: its STATEs are 8.4-10.6 ms apart. After one cycle it skipped, the second STATE
stood 8.4-9.7 ms after its predecessor -- under ``dt_min_s`` -- and 26-29.5 ms after the one before -- over ``dt_max_s``:
no interval, and the goto drive ended "speed_invalid" where the truck's would not have (UBAI n113, 2026-12-23). Only the
lower end moves, and only here; ``config/real/teleop_bridge.yaml`` stays 10 ms."""

from dataclasses import replace

DT_MIN_S = 0.008


def params(p):
    return replace(p, dt_min_s=DT_MIN_S)


def config(load):
    """``load``: the CLI's ``teleop_bridge.load_config_once``."""
    one = load()
    return replace(one, params=params(one.params))
