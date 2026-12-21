# Effective wheel radius from two taped straight runs (S8, truck, 2026-12-21)

**Result: 0.127 m on both sides** (chassis model: 0.125 m), good to about 1 % as one value for driving (two runs do not prove 1 % for either wheel alone). Set in `config/real/vehicle.yaml`.

| Run | Tape | Read at | Turns L / R | Heading change (gyro) | Radius by the taped point | Radius at the axle's middle |
|---|---|---|---|---|---|---|
| 1, S8 record, 19:24 | 3.545 m | right rear wheel | 4.5085 / 4.4473 | −3.33° | 0.1269 m | 0.1266 m |
| 2, straight 1, 17:15 | 2.410 m | rear-axle mark | 3.0238 / 3.0018 | −1.32° | 0.1273 m | 0.1273 m |
| Mean | | | | | 0.1271 m (0.3 % apart) | 0.1269 m (0.6 % apart) |

Counts per wheel turn: 409600 (gear ratio 100, PR #1038).

## Method

- The user read the tape from the truck's first stand to its last, not between the script's two markers. `tools/real_calibrate.py wheel-radius` wants three runs taped between markers, so it was not used. The radius was worked out by hand with the script below.
- Each run holds a roll-in of about 0.5 m in which the script brings the steering to 0°. The straight line between the ends is 0.02 % shorter than the way in run 1 and 0.003 % in run 2, so the roll-in and the turn do not matter.
- 1 cm on the tape is 0.28 % (run 1) or 0.41 % (run 2).

## What is not settled

- **Left against right.** Both runs turned right with the steering sensor at about 0°, because the steering linkage is loose. In run 1 the left wheel turned 1.4 % further, and the heading change explains 0.9 % of it. The remaining 0.5 % is not used: both sides carry the same value. Two straight runs after the linkage is repaired check it again.
- **Where the tape was read in run 2.** The lead reported a mark at the rear axle. Its sideways place on the axle was not recorded, and the script takes the middle. Read at either wheel instead, the axle value lies between 0.1270 and 0.1276 m.
- Two runs are too few to give a spread. Run 2's tape was read before the gear ratio was settled, and the same reading was used to choose it.

## Records

- Small excerpts and the script: `docs/validation/assets/2026-12-21-wheel-radius/` (`PYTHONPATH=src python docs/validation/assets/2026-12-21-wheel-radius/wheel_radius_whole.py` prints the table).
- Run 1 in full: `s8_2026-12-21_1.jsonl` (sha256 `e2407c6ceeb9…`), its IMU record sha256 `d022b4a1e1fc…`, both on the Jetson and in the laptop's `data/jetson_check/2026-12-21/s8/`.
- Run 2 in full: `data/jetson_check/2026-12-21/steer_yaw-mainb/`.
