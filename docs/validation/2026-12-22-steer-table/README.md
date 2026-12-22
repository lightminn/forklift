# The steering table of 2026-12-21 and 12-22 (`config/real/steer_link.yaml`)

- What: the play operator's two branches, one fit (`tools/hwday/steer_loop.py`, written by `tools/steer_link_table.py`) over
  the 21 rolls of 2026-12-21 and the rolling sweep of 2026-12-22. It leaves 0.46° rms at the wheel; the same motor angle come
  to from the same side repeats within 0.47° (one sigma) over both days. Straight on, come to from the left: +1.18° of the
  motor (+1.185° in the table before it). The play belongs to the truck and stays (user, 2026-12-22): it is measured and
  compensated.
- Against drives it was not fitted on, `on_goto.py`: the heading each table says a leg of a drive over the map turned, minus
  the matched map poses' (the drives ran on the table before; no gyro in the record).

  | record (`data/jetson_check/2026-12-22/`) | legs | table before, rms | this table, rms |
  |---|---|---|---|
  | `goto_run6` (12.4 m, arrived) | 5 | 2.8° | 1.7° |
  | `goto_run3` | 3 | 2.0° | 2.3° |
  | `goto_run5` | 1 | 1.7° | 0.0° |
  | all | 9 | 2.5° | 1.8° |

  Legs of 1.0–2.5 m: 2° of heading over 2.5 m is about 0.5° of the wheel. The two tables are close to each other. On these
  nine legs taken together this one is no worse, by `goto_run6`; on `goto_run3` it is worse on all three. They say nothing yet of
  a drive steered by it. The wheels' own counts give 0.6° there.
- Not known: how the drive over the map goes with this table on the truck (one drive is planned), and whether the steering
  set standing, not rolling, lands on the same branch (`drive_run.py stand`, not run yet).
- Run again: `git show 47c28793d:config/real/steer_link.yaml > OLD.yaml`, then
  `python docs/validation/2026-12-22-steer-table/on_goto.py data/jetson_check/2026-12-22/goto_run6 OLD.yaml config/real/steer_link.yaml`.
