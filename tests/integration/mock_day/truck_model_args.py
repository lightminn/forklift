"""TEST ONLY: the model MCU's arguments that make the mock truck the measured one, for mock_day.sbatch and mock_ops.sbatch
when MOCK_ARGS is not given: the loose steering link of config/real/steer_link.yaml, and the drive wheels' dry friction --
LEFT:RIGHT duties a standing wheel needs (0.06:0.09, inside the 2026-12-21/22 records' spread), the model's own drag
0.03, and 0.15 rad/s under which a rolling wheel stands (the truck's stop dead from 20-40 mm/s; without it the model
crept on for seconds after a stop), and the board's own words in STATE: no e-stop input with the waiver (estop_unwired)
and the battery's reading, as the truck's image of 2026-12-23. MOCK_ARGS="" runs the exact model as before."""
import os
import sys
from pathlib import Path

from forklift_core.plant import steer_link

WHEEL_FRICTION = "0.06:0.09:0.03:0.15"
BATTERY_ADC = "22536"  # the median of 60,000 STATEs, 2026-12-23


def lift_args() -> list:
    """``MOCK_LIFT=timed``: the truck's lift as relook_hil has it -- no encoder that reads, the open-loop press at the
    speeds of config/real/lift_timed.yaml, the motor wired the other way."""
    if os.environ.get("MOCK_LIFT", "") != "timed":
        return []
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    import relook_hil

    return list(relook_hil.TRUCK_LIFT)


def main() -> None:
    args = ["--steer-link", steer_link.load(use="loose").model_arg(), "--wheel-friction", WHEEL_FRICTION,
            "--estop-waived", "1", "--battery-adc", BATTERY_ADC, *lift_args()]
    print(" ".join(f"--model-arg={a}" for a in args))


if __name__ == "__main__":
    main()
