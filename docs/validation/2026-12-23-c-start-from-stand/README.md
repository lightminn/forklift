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

Ten scenes a cell; "read" is a face C gives, "sure" one of high confidence. The most off, of those read:

| lens to face | turn | read | sure | aside | along | yaw |
|---:|---:|---:|---:|---:|---:|---:|
| 0.6 m | 0 deg | 10 | 10 | 0.5 mm | 0.0 mm | 0.0 deg |
| 0.6 m | 10 deg | 10 | 10 | 0.8 mm | 0.1 mm | 0.0 deg |
| 0.6 m | 20 deg | 10 | 10 | 0.9 mm | 0.1 mm | 0.0 deg |
| 0.6 m | 30 deg | 5 | 0 | 9.2 mm | 0.0 mm | 0.0 deg |
| 0.8 m | 0 deg | 10 | 10 | 0.7 mm | 0.2 mm | 0.1 deg |
| 0.8 m | 10 deg | 10 | 10 | 0.8 mm | 0.2 mm | 0.0 deg |
| 0.8 m | 20 deg | 10 | 10 | 1.2 mm | 0.1 mm | 0.1 deg |
| 0.8 m | 30 deg | 8 | 4 | 9.8 mm | 0.1 mm | 0.0 deg |
| 1.0 m | 0 deg | 10 | 10 | 0.7 mm | 0.5 mm | 0.2 deg |
| 1.0 m | 10 deg | 10 | 10 | 0.9 mm | 0.3 mm | 0.1 deg |
| 1.0 m | 20 deg | 10 | 10 | 1.3 mm | 0.2 mm | 0.1 deg |
| 1.0 m | 30 deg | 10 | 10 | 1.0 mm | 0.2 mm | 0.1 deg |
| 1.1 m | 0 deg | 10 | 0 | 1.2 mm | 0.9 mm | 0.2 deg |
| 1.1 m | 10 deg | 10 | 4 | 1.2 mm | 0.6 mm | 0.3 deg |
| 1.1 m | 20 deg | 10 | 2 | 1.4 mm | 0.9 mm | 0.4 deg |
| 1.1 m | 30 deg | 10 | 1 | 1.2 mm | 0.5 mm | 0.3 deg |

So the turn adds nothing along, and at most 10 mm aside (30 deg and near, where half the scenes are not read or not sure).
What the approach has to allow is the camera's own bias in the first table. In these scenes C reads at 1.0 m every time;
the truck did in 0-2 of 30 frames. They do not show that the truck will read there.

## The HIL

`tests/integration/test_real_run_operating_c_insert.py`: the operating run on the MCU model with the truck's loose
steering, steered through the measured table; B, C, the insert and the lift in one run. The camera's readings are made
up, and the pose is the run's own (the model's wheel counts do not slip), so these figures hold no camera or slip error.

The pallet square to the truck's start:

| run | lift begun | ended `s10_lifted` | aside at the lift | turned |
|---|---:|---:|---:|---:|
| laptop | 53.6 s | 64.0 s | 0.3 mm | 0.02 deg |
| UBAI n113 | 55.8 s | 66.4 s | 0.3 mm | 0.02 deg |

Times are from the run's start. The forks stood 0.239 m before the face when the insert began: 0.10 m clearance, 0.087 m
stop arc and 0.052 m of the outline's front.

The pallet turned 25 deg to the truck's start (UBAI n115, twice; the first run's truck finished, its test then read B's
result for C's and was mended):

| B's way | B's time | lift begun | ended `s10_lifted` | aside at the lift | turned |
|---:|---:|---:|---:|---:|---:|
| 9.4 m, eight gear changes | 314 s | 383.9 s | 394.3 s | 0.2 mm | 0.02 deg |
| 9.4 m, eight gear changes | | 382.7 s | 393.2 s | 0.2 mm | 0.02 deg |

B's way is slow, 3 cm/s: about 17 % of its control ticks stand for ground the LiDAR has not seen yet (`hold:unknown`).
The model's wheels do not slip, so the SLAM had nothing to correct here; what B and C do with a drifting wheel place is
in the unit tests (`test_real_loop_b_mission.py`).
