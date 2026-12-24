# The operating run starts where the truck stands

Lead's request, 2026-12-25. Until now the operating run came up at the survey's start wherever the truck was: someone had
to drive it back there first, or the run stood without its place on the map.

## What it does

1. **It looks.** After the first STATE and before its loop is made, the run takes a few standing scans and matches them with
   the whole registered map (`survey.goto.localize_map`, the search driving to a spot uses, with the same settings).
2. **One place fits**: the run starts there. Within 10 cm / 5 deg of the survey's start, that start is kept as it is written.
3. **More than one fits as well** (a symmetric room): the place the driving page left decides, and only while the board's
   wheel counts say that the truck has not rolled since (same boot, each wheel under 2 cm). Else the person is asked.
4. **None fits**, or the search was not gone through to its end: the person is asked.
5. **The person picks** on the map. The pick is written down, the run starts anew and begins there. A press of [시작] goes on
   through the restart to the mission; nothing is pressed twice.

The place that is handed over is a candidate and never more. If the truck has not rolled and yet the scans fit elsewhere
better, one of the two is wrong, so the person is asked too.

The job ends **where its [시작] was pressed**, as the round tool's does. The insertion that the same press covers does not move
that place to the approach's stand.

## Parts

| part | where |
|---|---|
| the search, the rules, the file `last_place.json` | `src/forklift_core/live/start_place.py` |
| the step in the run's start-up, the end's writing | `tools/real_autonomy.py` (`_start_place`, `_leave_place`) |
| the driving page's end writes where it knew the truck to stand | `tools/teleop_bridge.py` (`leave_place`) |
| status `start_choice` `{id, candidates, why, said}`, request `start_place` `{id, pose}` | `real_loop.py`, `arbiter.py` |
| the card and the order of the requests | `console/web/js/operate.js` |

`last_place.json` in the bundle root: the map's id, the rear axle's pose, the board's boot id and wheel counts, who left it
(`teleop`, `operating`, `person`). Another map's is not read. A person's pick that no scan fits is taken for one start and
then forgotten.

The odometry of such a run begins at the found place and not at zero, so its frame is the map's and the obstacle grid stays the
field's own size. HIL runs and replays begin at zero as before.

While the place is the person's to say, a scan confirmation and a declaration of the start are both refused: neither can put
the truck at a place nobody has seen it at.

## Left as it was

- The start's own confirmation by the SLAM's scans, and the person's word when they do not fit (#1206).
- `start_rear` and `wait_pose` in the registration: the first is one of the places tried, the second serves the reference plan
  and the time budget.
- `tools/gate_replay.py` reads a recorded odometry as starting at zero; a replay of an operating record made after this needs
  the record's `start_place` row.
