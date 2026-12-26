# A moment lost while a start is under way

Asked by the lead (2026-12-26): put one short lateness into every stage of a camera job, on purpose, and repair every cell that
ends the job or calls a person although nothing is wrong.

## 1. The table

`press_rig` runs a whole camera job (approach, read, insert, lift, carry, lower, withdraw, home) in the unit rig. One lateness
was put at one tick of it: 24 kinds and lengths at 334 places (the pallet straight ahead, and 5 cm aside and turned 3 degrees;
every tick around a change of stage, a few inside each), 8,016 runs. The 1,336 of them with a cell seen occupied or unknown for
a moment were run again once the rig's layer had a snapshot to show; those runs are the ones counted.

| lateness | runs that ended or called a person |
| --- | --- |
| the scan late, the evidence read late, a wait, a STATE word lost, a camera, pocket or scan frame missing | 0 |
| a cell seen occupied or unknown for a moment | 0 |
| a tick 40, 100, 160 or 300 ms late between asking the first ARM and its answer | 32, `arm_failed` |
| the board silent for 2 or 8 ticks there | 30, `arm_failed` |
| a tick 100, 160 or 300 ms late from there to the first move's proof | 27, `authorization_revoked` |
| the board silent for 8 ticks there | 8, `authorization_revoked` |
| the board silent for 8 ticks while the camera's frames are gathered or judged | 19, a person called (`stop_ended`, `stop_changed`) |

Both starts are affected: the approach's and the insert's. From the first move's proof on the same losses already stand the truck
and go on (2026-12-24).

The same 8,016 runs with this change (together with the search at a stand): none ended and none called a person.

After a job ended by one lateness (on main), [start] pressed again:

| ended | [start] again |
| --- | --- |
| on the approach, or in the insert before its first move | starts |
| on the way home | starts |
| insert, lift, extract, transport, withdraw | the card [forks clear, start]; followed in the rig up to the search for its place |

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

What the first try saw still counts, so the second is no way around a stop:

- A stop fault or an emergency stop shown by any STATE while the board was armed ends the mission, a clear in the same read or not.
- One ARM of this program is one generation, counted from where it was asked. One more is another program's: the mission ends.
- The operator's look at the start covers the first try too: the lift or the truck moved since (each STATE is compared, 1 cm or
  0.5 degrees), or the first moving frame's own watch left its baseline, ends it. So does a tilt seen up to the loss.
- An ARM the board refuses for its own state (latched, emergency stop, driver, sensor, wrong build) ends the mission as before.

All tries of one start share the 30 s from its first loss. A person's press on a kept mission gives it 30 s anew. Ten losses within
a minute with no ground gained keep the mission for a person, whose press starts it again. A STOP and a new boot end it as before.

## 3. The page

After [시작] the card tells within seconds what the start waits for and what to press, instead of only waiting: a request the
vehicle refuses for 5 s; and, the way found for 8 s, a pallet the vehicle has not registered, its own place not confirmed yet, or
no place to stand before the pallet. A fault is told before a look that broke off.

## 4. Review record

Codex, once (2026-12-26): four P1 (another program's ARM taken for the start's, a fault cleared within one read, a lift moved and
back, a tilt during the ARM) and six P2 (the limit begun anew by each ARM, the person's wait spending it, the re-arm on the way
narrowed, the look's limit not read while it waits, two cards). All taken; each has a test.

## 5. Changed expectations

Eight tests of the live loop held the old rule, "a loss in the start ends the mission". What they guard is asserted as before:
the exchange is given up within its 0.3 s, no ARM and no DRIVE goes out.

| test | before | now |
| --- | --- | --- |
| `test_real_loop_6a_settle` (5): an ARM kept back, sent back or without its delay bound; the zero after it too late | latched, the mission over | the exchange over, the mission's start made again |
| `test_real_loop_s10::test_an_operating_transport_writes_no_arm...` | latched after one try | ten tries, then kept for a person; still nothing written but DISARM |
| `test_real_loop_c_relook::test_a_late_tick_before_its_first_drive...` | a person called | the move starts again and the pallet is read |
| `test_real_loop_b_mission::test_a_first_drive_still_open...` | not armed anew | the start made again; a lost operator still not waited for |

A job ended while its first way was planned (`prepare:correction`, main 3e84fb098): the same request asked again runs to its end
in the rig. Since `2026-12-26-search-at-a-stand.md` it no longer ends there.
