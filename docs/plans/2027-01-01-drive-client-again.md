# The drive client started again by the console

The console starts `tools/goto_drive.py` once: it finds the truck on the map and drives it to a spot. When it ended while the console ran (its connection closed, an error), nothing started it again. A loaded truck then stood until somebody started the console anew, and the round's tool said "outside the drivable area", from the client's last word.

Seen in a simulated round (one of 38) whose client had ended by the test's own time limit; the truck's client has none. Not seen on the truck.

## What happens now

- `teleop_bridge.GotoChild` starts it again after 2 s; 4, 8, 16, 30 s when each ends within a minute; for as long as the console runs. Each start keeps its own report (`goto_drive.json`, `goto_drive_2.json`, ...).
- The page and the round's tool say that it is being started again, how often it ended and why.
- The new one begins at the place the last one kept (`goto_here.json`, written once a second while the truck moves), carried by the wheels since (`goto_drive.resume_here`). Its first look asks there first, then the whole map, then what holds there with less of the look on the walls (`look_low`), as a client that had driven the whole time. For another console, or encoders begun anew: the seeds as before.
- Ended on the way: the truck stands disarmed, the goal stays, and the new client takes it for the same goal and the spot already agreed to (`agreed_spot`). Nobody presses anything.
- A place the operator said is wrong, or one of several, is not begun at.
- The scans' own connection closed alone is opened again by the client.

## The rule that still ends it

| | |
|---|---|
| Harm it keeps off | a truck that sets off by itself long after everybody took the drive for over |
| What is there already | the truck stands disarmed; the page's watch (`WATCH_AUTO_S`) |
| Value and its ground | `GONE_S` 60 s. No measured ground: another client is there in some 10 s in the simulation, the third try in 30 |
| Back in time | the same goal goes on by itself |
| For good | after 60 s the goal ends with a STOP, as it did at once before |
| What it costs | nothing over before: the STOP comes later |
| Tests | `test_goto_session.py`: `..._followed_by_another_to_the_same_goal` (short), `..._ends_the_handover` (long) |

A STOP somebody pressed ends the goal as ever.

## Tests

- Unit: `test_goto_child.py`, `test_goto_session.py`, `test_goto_drive.py`, `page.test.mjs`.
- Simulated round with the client killed twice, loaded: standing before the carry, and 0.5 m on the way (`test_the_drive_client_gone_with_the_pallet_on_ends_no_round`).
- Not run on the truck.
