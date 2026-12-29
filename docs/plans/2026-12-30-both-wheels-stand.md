# Both wheels stand under their request: stand, arm anew, go on

The lead, 2026-12-29: two wheels that do not turn together are likelier held up (something on the floor, friction) than broken. The mission
is not to end on it: the truck stands, arms anew and goes on, and a person is called when it comes again and again. One wheel that does not
turn, and an overcurrent, stay as they are. No firmware change.

## What happened

- Mock: both wheels at a duty above 0.10 without turning for 0.2 s raise the board's `ENCODER_STUCK` flags; the run took them for a broken
  odometry (`odometry_break:wheel_stuck_x`) or its own wheel watch ended the mission (`watch:watch_wheel`).
- Truck, 2026-12-28: the flag was never raised. The duty was above 0.10 at a start 256 times of 7,306.

## What it does now

- The board's stuck flags that begin while **both** wheels are asked to turn and neither has turned 2 mm in 0.2 s, and the wheel watch's
  trip in the same state, are a stand of both wheels (`wheels_stand`), not a break: the counts went on and nothing moved. The board tells
  the flags for one second after it let go; they belong to that stand until they are gone.
- Not where a motor's current says that it turns (2 to 28 A per duty: the truck's motors drew 5-20 turning, 22 with much friction, 35-36
  stood): then its encoder stopped, the truck moves and nobody counts it. That ends the mission as before. With no current told, or none
  drawn, the counts alone say it.
- The truck lets go as it does for a slow program, arms anew and drives on by itself. The page says why it stands.
- The third such stand at one place (driven on by less than 2 cm) calls a person, with the mission kept; "go on" continues it.
- A flag that comes with one wheel alone, any overcurrent, a driver fault and a STOP are judged first and end the mission as before.

## The rule's seven columns

| | |
|---|---|
| Harm prevented | wheels pushed on and on against something: the motors warm, the forks push what holds them |
| Already there | the board's current limit and its stuck flag (it drives open loop after it); the wheel watch, which ended the mission |
| Where the values come from | 0.2 s is the board's own `enc_stuck_ms`; 2 mm is the wheel start's own "turned", a stopped wheel rocks 0.4 mm; 2 cm and three stands: no evidence, provisional (the lead: "start with three") |
| Exceeded for a moment | under 0.2 s: nothing at all. Longer: one stand of a second or two, then on by itself |
| Lasting | after the third stand a person is called; the mission is kept without a limit |
| What it costs | 2026-12-28: 0 stands in eight runs. A break of both encoders at once ends the mission as before, by the currents |
| Tests | `test_real_loop_wheels_stand.py`: held 0.04, 0.15 s (no stand); 0.5, 1, 2 s on the approach, the carry and the way home (goes on, completes); held for good (person after three, then on); one wheel; overcurrent; an encoder that stopped on one side or both; no current told; a cycle 60, 200, 350 ms late in the same moment; a gap of the board's cycle after it |

## Expectations changed

| Test | Before | Now |
|---|---|---|
| `test_real_loop_wheel_start.py::test_without_it_the_wheel_watch_ends_a_normal_start` | `emergency`, `watch:watch_wheel` | renamed `test_without_it_a_normal_start_never_gets_away`: three stands, then a person, the mission kept |

## Review (Codex, one round)

| Found | Done |
|---|---|
| P1: one encoder broken beside a wheel held for a moment was taken for a stand of both, and driven on | the motors' currents are asked |
| P1: "go on" pressed at an earlier wait was sent again at the third stand | the page asks again there |
| P2: a command that ran out in the same moment ended the mission | the arming anew under way serves for both |
| P2: a gap of the board's cycle in the second after it ended the mission as a broken odometry | judged with the stand's own flags taken out |
| P2: the replays counted a run that went on as one with a broken odometry | the `state` rows say which flags were a stand's (`stood`) |

## Not run

Not on the truck. The first drive's rows to look at: `wheels_stand`.
