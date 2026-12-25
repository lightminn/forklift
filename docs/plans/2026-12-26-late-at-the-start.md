# A moment lost while a start is under way

Asked by the lead (2026-12-26): put one short lateness into every stage of a camera job, on purpose, and repair every cell that
ends the job or calls a person although nothing is wrong.

## 1. The table

`press_rig` runs a whole camera job (approach, read, insert, lift, carry, lower, withdraw, home) in the unit rig. One lateness
was put at one tick of it: 23 kinds and lengths, two ways to stand before the pallet, 168 to 174 ticks each (all ticks around a
change of stage, a few inside a stage): 8,016 runs, and 1,336 more for an occupied or unknown cell seen for a moment.

| lateness | jobs that ended or called a person |
| --- | --- |
| the scan late (`scan_stale`), the evidence read late (`evidence_slow`), a wait, a lost STATE word, a frame missing | 0 |
| an occupied or unknown cell for a moment | 0 of 1,336 |
| a tick 40-300 ms late, or the board silent for 2 or 8 ticks, between asking the first ARM and its answer | all: `arm_failed` |
| 100 ms and more, or 8 silent ticks, from there to the first move's proof | all: `authorization_revoked` |
| 8 silent ticks while the camera's frames are gathered or judged | all: a person called, `stop_ended` or `stop_changed` |

Both starts are affected: the approach's and the insert's. From the first move's proof on the same losses already stand the truck
and go on (2026-12-24).

## 2. Change

1. `AutoPermit.tick`: an ARM not taken asks `may_rearm` as a lost authority does. `RealLoop._may_rearm` no longer refuses before
   the first move's proof.
2. What was lost in the first ARM's exchange or before that proof (`_starts_over`) is not armed anew where it stands: the checks
   made for that ARM and that move are of the stand before it. The board is told to disarm, and once it says so, stands still and
   every earlier command is settled (`rearm_refusal`, as for any new ARM), the permit goes back to off (`back_to_start`) and the
   mission waits for its first ARM again, by the path every start takes: readiness, still wheels, the tilt's baseline, the
   registration and the camera's identity at the ARM and at the first moving frame. `_start_failed`'s 30 s limit holds.
3. A look of the loop's own that ended with its stand while the truck has not left the place (the handoff is kept) is asked for
   again once the truck stands (`_relook_broken_off`), for 30 s from the first such end.

Unchanged: a STOP, a fault, an over-current, a new boot, the board armed by another end the mission as before. A truck found
moved is refused by the registration's own check at the new ARM. Ten such losses within a minute with no ground gained keep the
mission for a person, whose press starts it again.

## 3. The page

A press on [시작] whose request the vehicle refuses for 5 s, and a pallet the vehicle has not registered for 8 s though the way
was found, are told on the card with what to press, instead of a card that only waits.

## 4. Review record

