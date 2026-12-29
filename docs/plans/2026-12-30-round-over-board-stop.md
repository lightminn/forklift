# The round goes on after the board's link was gone (2026-12-30)

A mock round ended at `lift` with `차가 알린 사건: mcu_stopping`: the bridge stood for 132 ms right after the arming, the board stopped for want of
commands, and a second event (`arm_failed`) came beside the first. Lead: a short disturbance ends no round; the stage goes on by itself, the lift
from where the camera has the forks. Overcurrent, e-stop and a driver's fault end it with their reason as before.

## Each stage

The round tool begins a stage again when its program ends with code 4 (`steer_lift_run.Passing`), for five minutes of the same trouble. "Ended" is
code 1: a person presses [이어 가기].

| Stage | Before | Now |
|---|---|---|
| any, right after arming | two events at once ended it | the state that follows decides: STOPPED or a person's fault ends it, all else is begun again |
| any, before arming | `no_feedback`, a refusal of a moment, the connection lost or not made: ended | waited for (8 s), then begun again |
| any | `duty_over_cap`, which the console only warns of, ended it | said, driven on |
| any, long | five minutes from the first trouble of the stage, however far apart | a try that ran for over 90 s begins the count anew |
| ready, wheels | begun again | the same |
| goto, carry, home (map drive) | the goto client holds and goes on | the same |
| raise | by time and the camera, begun again | the same |
| near, in | begun again from the wheels' counts | the same |
| lift, clear (press) | the record had a hole over 0.3 s: ended | lift off the floor: by the camera what is left; else what the record tells and 0.15 s, the board's own deadline |
| down | the current had risen, the record or the press broken off: ended | begun again from the height by the camera, or as counted. Standing on something the current rises again at once and that ends it as before |
| lift, clear, onto a platform | no word of the board yet in the record: ended | begun again until there is |

Left as they are, a person's: STOPPED; the lease taken by somebody; somebody drove between two programs; the whole way down driven with no held
current and nothing seen; the board began anew with the blades over a platform and its counts gone.

## The stopping rule's seven answers (five minutes of the same trouble)

Harm: none by itself, the truck stands disarmed; it only tells a person that it will not pass. Below it: the board's deadline stops the truck.
Value: as before (no measured ground, temporary). Short: begun again within seconds. Long: ends with the reason and [이어 가기]. Lost: none in the
runs below. Tests: `test_the_boards_link_gone_in_each_stage_ends_no_round` (short), `test_a_stage_a_passing_trouble_ended_is_begun_again_for_five_minutes` (long).

## Checked

Mock truck, the link gone both ways 14 times in a floor round and 9 times in a platform round, in every stage: arming, driving, the lift
pressed. Each for 0.3, 1 and 12 s. Before the change none of the six rounds was finished; with it all six, nothing pressed. The pallet was
carried at 9.9 to 10.4 cm (10 asked for).
