# A start refused for a moment is asked again

## What happened

Mock with the truck records' errors, three trips with one pallet (`there_and_back_and_there`, seed 0, main `08563a150`): the third trip
took 515 s against 150 s. The truck stood in front of the pallet for 317 s while the stand-in for the person pressed 41 times:

1. The camera had read the pallet and the way in was asked for. The map's answer was late for 0.2 s (`not_ready:slam:stale`). That
   reason was not among those waited for, so the person was called at once.
2. The pallet was registered as read by then. A look after the press needed a small move first, and a move is asked for with the
   approach's own registration, which that read had replaced: `submit:registration_changed`, three presses long.
3. From 30 s after the refused start on, every move was refused before it was asked: the clock of that start (`asked_ns`) was still
   running (`submit:not_ready:wait`, 38 presses). It ended only when a look happened to need no move.

## What it does now

- `not_ready:` for the map, the scan, the layer or the link is asked again for up to 30 s, as a late snapshot was already. The check
  itself is unchanged: nothing drives until it passes. After 30 s the person is told the reason.
- An answered submit ends its own clock.
- A look that needs a move after the pallet was registered as read: the joined start comes up again from where it stands, with a new
  registration, instead of calling the person (`not_read_again`) or asking for what cannot be had.

- A press ("look again and go in") carries nothing over from before the person was called: the clock, number and confirmation of what was
  asked then are dropped. A small move refused for 30 s left its clock behind just as the start had (found by the sweep below; the press
  after it was refused before it was asked).
- The look a person pressed for is asked again when its frames or its stand break off, as the loop's own look was.
- A way taken and ended before the run had made its record (the obstacle layer missing just then) calls the person; the truck stood there
  without a word, because the look before it had been dealt with.
- The page asks for the look again when it is refused for a moment only (`not_still`, `slam_stale`, `recognition_busy`, `armed`, the
  control just lost); the press used to be over with the first refusal. It ends when the stand is gone.
- A small move that the arbiter does not take for one sample (`not_stopped`) is asked again, as one refused by the check.
- "Let go of the stop and start", pressed in front of the pallet, looks again and goes on. The page waited there for a registration that
  the run does not make while it keeps that stand.
- "Go on" is said of the stand it was pressed at. Refused because the truck had moved since (`stale_wait`), the page sent the number of
  the new question by itself, and the word for the first stand drove the truck from the second. Now the person is asked again; a wait
  that changed its number with the truck standing is still answered by the same press.

## Every press, gone through

What each request is judged by, on the server and on the page:

| Press | Judged by | From before the press |
|---|---|---|
| look again and go in (`recognize`) | lease, stand, map, the approach's stand | the joined start's record, its reads counted: fixed here |
| start (`operator_start`, `mission_submit`) | the list, registration and stand of now, sent anew by the page | the stand kept in front of the pallet: fixed here |
| place / move the pallet or the drop (`place`) | the placement of now | nothing |
| let go of a stop (`rearm`), clear a fault | the board of now | nothing |
| go on (`mission_resume`) | the number of the question open at the press | the other way round: fixed here |
| yes / no (`operator_answer`) | the number of the question open now | nothing; one closed meanwhile is refused and the page shows the next |
| where the truck stands (`relocalize_*`, `start_place`) | the generation of now | nothing |
| forks empty (`recovery`) | the record open now | nothing |

## The one limit added

A look that cannot be asked for because the stand does not settle was waited for without end and without a word.

| | |
|---|---|
| Harm prevented | the truck stands and nobody is told why |
| Already there | nothing for this wait; the same 30 s for a look that breaks off |
| Value | `RELOOK_HANDOFF_S`, the 30 s of the other waits here; no measurement of its own |
| Back in time | the look goes on by itself |
| Lasting | the person is told the reason; one press goes on |
| Lost | nothing drives in that time either way |
| Tests | `test_a_stand_that_does_not_settle_is_told`, 3 s and lasting |

No rule that ended a start is new; two that did are gone.

## Tests

`test_real_loop_one_press.py`, each in one line from the approach to the end of the job:

- late for 0.05, 1 and 25 s (goes in by itself), for 40 s (the person, with the reason), and a press after it with the pallet out of
  line or not read;
- the sweep: the person called at nine points of the joined start (not read; a small move asked for, under way or over; registering;
  confirming; the way in asked for; the way asked for or just taken), nobody there for 35 s, then one press with the pallet read,
  needing a move first, or out of line: 27 of 27 complete;
- the way in ended before the arming, then a press.

`operate.test.mjs`: the look refused for a moment, for good, and with its stand gone; a stop let go of in front of the pallet; "go on"
with the truck moved since and with it standing.

## Left as it is

A start's preparation still ends on a map late just then (the person is called, one press goes on); a lease lost for a moment ends a
small move under way; "the truck stands here" refused for a moment has to be pressed again.
