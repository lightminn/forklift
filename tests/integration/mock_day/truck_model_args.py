"""TEST ONLY: the model MCU's arguments that make the mock truck the measured one, for mock_day.sbatch and mock_ops.sbatch
when MOCK_ARGS is not given: the loose steering link of config/real/steer_link.yaml, and the drive wheels' dry friction --
LEFT:RIGHT duties a standing wheel needs (0.06:0.09, inside the 2026-12-21/22 records' spread), the model's own drag
0.03, and 0.15 rad/s under which a rolling wheel stands (the truck's stop dead from 20-40 mm/s; without it the model
crept on for seconds after a stop). The two wheels turn and stand as one, as on the floor: apart, the left one alone counted
at every start and stop, up to 24 mm (2.4 deg) the truck's true pose never made, and a pallet was lined up to eight times
over (2026-12-24; the truck's own drives to line up: 5 to 23 mm, 0.2 to 1.7 deg off). STATE has the truck's own words (its
image of 2026-12-23): no e-stop input with the waiver (estop_unwired), and the battery's reading. MOCK_ARGS="" runs the exact
model as before."""
import os
import sys
from pathlib import Path

from forklift_core.plant import steer_link

WHEEL_FRICTION = "0.06:0.09:0.03:0.15"
BATTERY_ADC = "22536"  # the median of 60,000 STATEs, 2026-12-23
# The truck's own board is never late (300 min of STATEs, 2026-12-22 to 24); a busy host's model was, by 29-33 ms. No more
# than half a DRIVE's 100 ms: a command that came while the model was late waits until it has caught up.
CATCH_UP_MS = "50"


def lift_args() -> list:
    """``MOCK_LIFT=timed``: the truck's lift as relook_hil has it -- no encoder that reads, the open-loop press at the
    speeds of config/real/lift_timed.yaml, the motor wired the other way."""
    if os.environ.get("MOCK_LIFT", "") != "timed":
        return []
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    import relook_hil

    return list(relook_hil.TRUCK_LIFT)


def product() -> str:
    """The board's USB product string (a pty has none), as the truck's own image d0440c8b5 has it: the e-stop waiver,
    without which nothing arms on a STATE that says estop_unwired; ``ol=1`` with the lift going up and down without its
    sensor -- without it the run knows no fork height and never counts as standing (ws1 32364)."""
    timed = os.environ.get("MOCK_LIFT") == "timed"
    return "forklift-mcu normal OPEN 0123456789ab rec=1f4207f4 waiver=17b73d71" + (" ol=1" if timed else "")


def main() -> None:
    args = ["--steer-link", steer_link.load(use="loose").model_arg(), "--wheel-friction", WHEEL_FRICTION,
            "--wheel-together", "1", "--wheel-give", "1.0", "--estop-waived", "1", "--battery-adc", BATTERY_ADC,
            "--catch-up-ms", CATCH_UP_MS, *lift_args()]
    print(" ".join(f"--model-arg={a}" for a in args))


if __name__ == "__main__":
    main()
