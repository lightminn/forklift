# Heading while driving by hand without a map (2026-12-24)

The console's scans of a hand drive lay fanned out. Without a drive map or a `--survey-explore` session the bridge turned its
pose by the motor-side steering angle, as if the steering link had no play. It now turns by the mean of the loose link's table
(`config/real/steer_link.yaml`) and the rear wheels' difference (`ScanPermit.set_turn`). Where the two are apart by more than
0.4 1/m over about the last 0.2 m, as only a slipping or miscounting wheel does, and where one wheel is out, the table alone
turns it. The scan permit's margins stay as they were. Its scans are placed on the corrected
pose, so its judgement moves with it: a warning in the usual hand drive, a stop only with `--obstacle-stop`. A table that cannot be read is a
warning (`turn_table` row, a line on stderr) and the pose turns as before.

The recorded STATEs were run through the bridge's own `ScanPermit`, before and after:

| record | rolled | turned (all turns added) | largest heading error before | after |
|---|---|---|---|---|
| mock day 2026-12-24 (against the model's truth) | 16.9 m | 387 deg | 177.8 deg | 5.0 deg |
| truck 12-22 `steer_yaw-loop1` (against the gyro) | 14.0 m | 100 deg | 17.5 deg | 3.5 deg |
| truck 12-22 `steer_yaw-loop2` | 42.7 m | 144 deg | 39.1 deg | 5.9 deg |
| truck 12-22 `steer_yaw-loop3` | 61.2 m | 162 deg | 39.1 deg | 8.7 deg |
| truck 12-21 `steer_yaw-mainc` | 26.8 m | 258 deg | 42.7 deg | 6.6 deg |

- "Rolled" and "turned" are those of the rolls the gyro could judge; the truck's errors are added up roll by roll.
- The table was fitted on 12-21 `mainb`, `mainc` and 12-22 `loop3`, so only `loop1` and `loop2` are independent of it.
- 12-21 `mainb` is not in the table: every method, the wheels alone too, is about 50 deg off the gyro in one roll. Why is not known.
- The gate (0.4 1/m) was chosen on these records: 0.15 and 0.25 gave the same or up to 1.7 deg more.
- One source alone: the table up to 9.4 deg, the wheels up to 28.4 deg on the truck (one wheel slipped or miscounted in `mainc`).
- Cost: 0.07 to 0.11 ms a STATE on the laptop. Not measured on the Jetson.
- Not driven on the truck with this change.
- A survey driven by hand (`--survey` without `--survey-explore`) turns by the same calculation since the change after this one, live and in its
  map build. Its record's header carries the table (`steer_link`) and `turn_wheels: true`; the build and the console give the same pose on the
  same STATEs (`test_hand_turn.py`). Records made before carry neither and are built by the motor's angle as before. An exploring survey
  keeps the table alone.

## The map of a real hand survey, built both ways

The hand survey of 2026-12-22 (one record, 51 m, 120 scans kept) was mapped twice on ws1 by `real_survey_build.sbatch` (jobs 32416, 32417) at `da548a2ad`, with the
vehicle settings the record was made under. "Before": the record as it is. "After": the same record with `steer_link` and
`turn_wheels` in its header, as the console writes them now. The finished map's own poses are the reference here; nothing
was measured with a tape.

| | before | after |
|---|---|---|
| heading, wheels against the map, per scan kept: median / 90 % / largest | 2.2 / 10.2 / 16.2 deg | 0.6 / 2.0 / 10.2 deg |
| heading off at the end | 48.7 deg | 18.3 deg |
| place off at the end | 14.3 m | 1.5 m |
| the map's thick wall cells (a wall drawn twice reads thicker) | 593 | 480 |

Both maps are of the same room: laid on each other their walls differ by 0 cm in the middle, 7 cm at 95 %. The scan matching had
already put right what the wheels had wrong, in this room and at this speed. What changes is how much it has to put right,
which matters where the scans say little (a corridor, a bare hall). One record; that case has not been tried.
