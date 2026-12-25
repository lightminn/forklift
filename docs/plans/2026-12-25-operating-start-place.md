# The operating run starts where the truck stands

Lead's request, 2026-12-25. Until now the operating run came up at the survey's start wherever the truck was: someone had
to drive it back there first, or the run stood without its place on the map.

## What it does

1. **It looks.** After the first STATE and before its loop is made, the run takes a few standing scans and matches them with
   the whole registered map (`survey.goto.localize_map`, the search driving to a spot uses, with the same settings).
2. **One place fits**: the run starts there. Within 10 cm / 5 deg of the survey's start, that start is kept as it is written.
3. **Another place fits too**, however much worse: the place the driving page left decides, and only while the board's wheel
   counts say that the truck has not rolled since (same boot, each wheel under 2 cm). Else the person is asked -- also when one
   of the places is the survey's start: that the map was begun there says nothing of where the truck is now (lead 2026-12-25).
   A place that fits worse counts because the room may have changed at the truck's own one. In a bare rectangular room the
   place half a turn round nearly always fits at 0.84-0.93 of the best, so there the person is asked; for the 24 standing
   looks taken in the user's room on 2026-12-22 no other place fitted at all.
4. **None fits**, or the search was not gone through to its end: the person is asked. A place that was handed over and still
   fits is taken even when the time ran out. A search that was told to stop names no place.
5. **The person picks** on the map. The pick is written down, the run starts anew and begins there. A press of [시작] goes on
   through the restart to the mission; nothing is pressed twice.

The place that is handed over is a candidate and never more. If the truck has not rolled and yet the scans fit elsewhere
better, one of the two is wrong, so the person is asked too.

The job ends **where its [시작] was pressed**, as the round tool's does. The insertion that the same press covers does not move
that place to the approach's stand.

A start pressed within 15 cm and 5 deg of the last job's own start keeps that one (`home_pressed`). Each way back ends 3-4 cm
short, always the same way: three jobs in a row in the mock (ws1 33000) ended 3.4, 7.4 and 10.8 cm from the first start, 0.8,
1.6 and 2.2 deg. A person who moves the truck by less than that is taken back to the earlier place (lead 2026-12-25).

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
- `tools/gate_replay.py` begins the tape's truth at the record's `start_place` row; a record without one begins at zero.
- An insertion pressed by itself after a drive to the pallet's stand returns to where that drive was pressed.

## Known limits

- A truck lifted by hand, without a wheel turning, onto another place that fits its scans just as well is taken to stand where
  it was left.
