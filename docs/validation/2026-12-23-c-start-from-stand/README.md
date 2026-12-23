# How far off the camera reads the pallet at C, and C's HIL (2026-12-23)

For `docs/plans/2026-12-23-c-start-from-stand.md`.

## The camera against the tape

D435i captures of 2026-10-16 (`docs/validation/2026-12-17-pallet-pick-range/report.json.xz`; looked for within
+-0.60 m and +-45 deg). Along: positive is read farther than it stands.

| lens to face | along | aside | yaw |
|---:|---:|---:|---:|
| 0.5 m | +2.1 cm | <= 0.9 cm | <= 2.0 deg |
| 1.0 m | +3.0 .. +3.7 cm | <= 0.55 cm | -1.8 .. +1.5 deg |
| 1.5 m | +6.8 .. +7.6 cm | not used here | to -9.6 deg |

C's own terms are +-20 mm aside, +-25 mm along and +-2.0 deg. Aside and yaw are inside them where C reads (up to 1.1 m).
**Along is not, at 1.0 m**, and on the unsafe side: the face stands nearer than it is read. So the approach uses the
value at the distance, `READ_FAR_M` = 22 mm at 0.5 m, 37 mm at 1.0 m, 77 mm at 1.5 m, straight lines between.

The truck's sure reads (2026-12-21 and 2026-12-22) are at 0.46-0.64 m and within 1 deg of square: repeats within 0.7 mm
along and 0.4 deg. A ruler gave gaps of 120 and 90 mm where the camera and the wheel counts gave 119 and 91 mm.

**There is no truck or camera record of a pallet turned 20-30 deg at C's distance.** What the turn adds is looked at in
synthetic scenes only (`c_read_error.py`; the renderer's noise, not the camera's bias). By the time C reads, B has put
the truck square to the pallet, so the turn left at C's read is small.

STUDY

## The HIL

`tests/integration/test_real_run_operating_c_insert.py`: the operating run on the MCU model with the truck's loose
steering, steered through the measured table; B, C, the insert and the lift in one run. The camera's readings are made
up, and the pose is the run's own (the model's wheel counts do not slip), so these figures hold no camera or slip error.

HIL
