# The measured steering play in the full autonomous run (2026-12-22)

The bridge, the goto and the autonomous survey steer through the measured play table (`config/real/steer_link.yaml`).
The full autonomous run (`real_run` / `real_loop`) still takes the motor's angle for the wheels': about half the asked
left curvature. This plan puts the table there. The play is not repaired (user, 2026-12-22); it is compensated.

Basis: two independent designs judged and joined by the lead's worker, then Codex's adversarial review of the result.
The design file is kept locally (`data/jetson_check/2026-12-22/`); what is decided stands here.

## Decided (lead, 2026-12-22)

| | |
|---|---|
| last straight, first run | follows the SLAM through the table; a held motor angle is PR 6, after the HIL and the first record |
| curvature limits | planner, travel and preview 0.300 (`reach_curvature` at 30 deg; 0.252 tried first), tracker 0.3616 |
| motor angle | new targets within +-30 deg for now |
| PR 6 after three failed tries | warns and follows the SLAM |

No missing accuracy or evidence stops a start: it is warned and recorded. The basic stops stay as they are.

## What the table gives

| motor | up 1/m | down 1/m | with 15 % and 1 deg |
|---:|---:|---:|---|
| -30 deg | -0.643 | -0.634 | -0.787 .. -0.501 |
| -9 deg | -0.215 | -0.090 | -0.275 .. -0.050 |
| +28.2 deg | +0.362 | +0.362 | +0.278 .. +0.448 |
| +30 deg | +0.388 | +0.388 | +0.300 .. +0.478 |

0.3616 is asked at +28.2 deg or -16.5 / -19.9 deg, so +-30 deg does not cut it. A truck weaker than the table gives
0.278 there: the tracker works that off as path error, `SteerPush` cannot (it only closes the motor's own error).

## The pull requests

**1. The model; no existing entry turns it on.** `plant/link_play.py` `LinkPlay` in the place of `RealKinematics.play`.

- It **holds** a `LinkOdometry`; it does not inherit from it: that class keeps the wheel's angle in an attribute named
  `wheel`, and the kinematics call `play.wheel(q)` (Codex P1-1).
- One state. `motor_target`, `command_wheel` and `wheel_range` read it and change nothing. `undo` takes the last q back
  with the wheel.
- Outside: steering-map angles in rad, + left. Inside: the table's wheel angles, `tan(w) / L`, as the goto, the survey
  and the MCU model read them. The table file's numbers are not converted again.
- Before the first reading the middle of the band at the q asked about, not at 0. After a gap the wheel is kept and
  `side_known` is false until the motor has turned past the band; the control goes on, the permit's width reads it.
- `contact_known`, which the callers read as "use the estimate", is always true: else the first reading at -9 deg would give
  the permit and the wheel speeds the motor's -0.241 1/m for the table's -0.152 (Codex r2 P1-A). The fixed model's
  standing presteer and settling in do nothing here.
- Past +30.9 and -31.5 deg the end slopes cross (at +35.7 deg, where the motor has been, by 0.04 deg; at -35 by 0.7). The
  shared `SteerLink.step` then takes the down branch, inside the table's own uncertainty: it is left as it is, so that the
  goto, the survey and the bridge do not change (Codex impl r1).
- `wheel_range` gives every wheel the history allows, so a standing steer is not called done on the estimate alone.
- An angle outside the steering map, or not finite, is invalid as today: never a straight wheel (P1-4). Its own test: an
  unreadable angle asked through the table comes out invalid, not 0 (lead, 2026-12-22).
- `core._real_play_applies`: true for a table (`getattr(play, "everywhere", False)`) except during a scene replan, which
  the real loop does not reach. `core.real_play_gate`: false for a table before it reads `segment` or `condition`.
  `real_loop._presteer_would_trip` skips `comp` for a table only.
- Replay gate once (29 x 0 expected): the calls and requests with the play off.

**2a. Assembly and record.** `--steer-link PATH` (none by default until 2026-12-23; since then the operating run takes
`config/real/steer_link.yaml`, or goes on without it and warns when there is none; `none` turns it off), read once, hashed, in the header; the limits; the table
before `play_compensation` when both are given, with a warning. Each cycle records q, the wheel's estimate, `side_known`,
the asked curvature, the motor target before and after the push, and what was sent with its number and time: today's
record holds no steering angle beside the counts, so the first run could not be worked out again. Without a table no new
key. Three places refuse or misread a table today (Codex r2): `real_autonomy` wants the four curvature limits equal
(`curvature_caps_differ`; with a table: the three planning limits equal, the tracker's not below them), `real_run` reads
`play.comp`, and `planning_margin_ratio` would try 0.269 first where 0.252 is meant (0.84 with a table). An operating run is not replayed from its record; the header is for the reading.

**2b. What the first A run shares with B and C** (moved up from 5):

- The permit's one arc stays; its outline width comes from how far `wheel_curvature_band` reaches from the estimate at
  the worst motor angle, not from 15 % at full lock. By the existing rule `(s^2/2 + R s) dk` that is 31 mm from the middle
  of the band (worst at -30 deg; 26 at -9) and 39 mm with the side unknown (at -9), against the file's 10 and the design's 18.
  These are the empty truck at 0.15 m/s within +-30 deg; with the HIL's load 37 and 46, and at 0.18 m/s 46 and 54 with the
  side unknown (Codex r2 P1-B). So the width is worked out for the speed the permit is asked at, the outline it is asked
  with and the measured angle's whole range, not fixed at one number. Wider, warned,
  never refused. If narrow places cost too much on the HIL, the width of the cycle's own angle is the next step.
  As built: worked out for each ask -- both branches at the motor's measured angle, at every angle a DRIVE that may still
  act sent it to, at what this tick turns it to (0.02 rad at most, toward the path's request) and between them, each by the table's uncertainty; the history does
  not take a branch out, since the floor may push a standing wheel across the play. The widening grows from 0 where the truck stands to its whole at the arc's end,
  and is the stop arc's alone: the path check keeps its outline. At 0.12 m/s it is about 10 mm going straight, 27 to
  32 mm in a right turn (0.15 m/s: 13, 34 to 40), empty; an angle not read counts as any within +-30 deg.
- The yaw and speed bounds of the scan placement: the real yaw limit is 0.081 rad/s at 0.15 m/s and the strong side of the
  band gives 0.079 at -19.9 deg before the encoders' own error. How often scans are dropped is counted on the HIL.
- `turn_bound` is given a motor angle by the bridge and a wheel angle by `odom_history`: the table is applied once.

**3a. Standing until the motor is there.** Not a new stage: the standing steer the loop already has for a leg's start
(`_cusp_presteer_judge` / `_backoff_steer`, docs/plans/2026-12-19-cusp-presteer.md) confirms the stop, hands the wait's
watch over, turns with zero-wheel DRIVEs and the lift held, tells the stall monitor before `follow()` (`note_stand`),
follows the tracker's target, and warns and drives after its limit. With the table given it is on by itself, whatever
`--cusp-presteer` says; without the table, and for the blocked escape's own stage, nothing changes. With the table:

- **One motor error for all of it**: `motor_target(angle(curvature), q) - q`, for beginning and ending alike (the wheel's
  range is within 2.9 deg of straight while the motor still has 4.2 deg to go; Codex P2-3). A reading no steering has is no
  error of 0: the refusal as before.
- **Phases**: `approach` too, beside `transport` and `return_home`. Not the insert, where a standing steer between the
  pocket's sides is untried.
- **When it stands**: more than 6 deg off at a valid request, (a) the first one of a new leg, as today, before the stop is
  confirmed: the stage confirms it before it turns, and a leg change goes over sooner than the 0.2 s of standing readings
  (Codex r2 P2-11); (b) at a start again inside the leg, from a confirmed stand: a correction held back while standing, or
  a target turned round between `steered` and the first move, was missed (P2-10). Never while it rolls inside a leg, where
  every correction would stop the truck, and not between B's or C's first moving DRIVE and its proof. After its limit not
  again on this path until the wheels have rolled.
- **When it is done**: within `creep_threshold_rad` (0.05), on a tick with a valid request.
- **How long**: over once the motor itself has turned less than 0.5 deg in the last 3 s of steering DRIVEs written, whatever
  the target did (P2-7), and at most 10 s of the stage in all since the wheels last
  rolled on this path, however often it was installed: each success after a correction started a new 10 s, and the
  blocked time towards a replan was forgotten meanwhile (Codex r2 P2-12). Waits for an obstacle are not counted in it. The warning says which, and how much is left:
  from one end to the other (45 to 48 deg) at the 0.06 rad/s a snapshot's waits leave, 10 to 14 deg are (P2-8; a HIL case).
- **After it no more hand-overs**: with the table the watch knows what the DRIVEs asked (2a), so neither `_presteer_after`
  nor the limit's hand-over is used: over 0.57 deg short and a snapshot wait now and then, they sent zero-wheel frames
  for good (P2-1, P2-2; the first left open on 2026-12-19 because the option was off).
- **The approach's own no-progress clocks** (60 s for 5 cm, the tracking time limit) do not count the stand (P2-6). The
  run's and the sensors' limits do.
- **What is driven after it**: the wheels' start, 0.09 m/s until both turn, then the creep, not 0.015 from the first tick
  (P2-4; its 0.09 has its own reasons, docs/validation/2026-12-22-low-speed-start/README.md).
- **Not solved, counted on PR 4's HIL** (P2-9): a correction taken once the wheels roll, or an S curve, turns the target
  over 6 deg mid-leg, and the truck creeps on with the old steering: the time over 6 deg, the way rolled in it and rolled
  the wrong way, and the forks' side error at the insert.

**3b. The push, sent.** Once a cycle, after every `_redrive`, on `RealDrive.steering_rad` alone; wheel speeds and
curvature keep the unpushed angle, and the sent and the slewed angle are kept apart. No new push on the `hand` frame, a
steering hold, an invalid reading or while the axis watch is handed over: the watch trips at 1.15 deg (P1-3). A hold keeps
an angle past 30 deg as it is; the +-30 deg cut is for new targets. The axis watch and its limit do not change. **The permit is asked with the push in it** (Codex
on 3a, P1-1): the addition is worked out before the permission without keeping it, `steer_reach()` takes the angle that
will be sent, and it is kept once, as the DRIVE goes: up to 4 deg are left on the first moving tick (20 deg/s back). What is short is
judged on the motor's final target, as the goto does, not on the slewed angle: every wait puts that one back to the angle
read, so a motor stuck 4 deg short was a new move each time and never pushed (test, 2026-12-22). At most 6 deg, within +-30;
a new leg begins without; none standing between the pocket's sides. The permit's arc and the wheels' speeds stay the
table's at the angle read and at the angle without the push; the push only widens what the permit covers (lead, 2026-12-22).

**4. HIL.** The MCU model with its `--steer-link`, friction with and without, the table 15 % weak and strong and 1 deg off.
The scans and the forks'
error come from a pose integrated from the MCU model's own wheel, as `tests/integration/mock_day/world.py` does: today's HIL
draws the scans from the loop's odometry, so a wrong estimate would move the world with it (Codex r2 P1-D). The run counts only when `docking_follows_slam()` was active in the last straight. Judged: fork side error at the insert,
standing time, share in creep, dropped scans, watch trips, reversals per metre, and the cycles the permit holds with the
wider outline against today's, counted for the aisle and for the last straight before the pallet (lead, 2026-12-22), and
how far the steering really moves during the waits, against the watch's 0.02 rad (lead, 2026-12-22). The model's wheels share one speed and its
current is 0, so the per-wheel stall and current tests stay separate. The launcher line for the truck comes after this.

**5. B and C bounds from the table.** B's stopping model took AUTO's curvature range through the steering map (0.589 1/m);
with the table the motor goes to +-30 deg for the same commands and the strong side turns to 0.787. C's envelope took the map
and the full play either way at the sent and read motor angles, wider than the table everywhere (0.35 against 0.21 at -5 deg):
an insert could be refused for a turn the wheels cannot make. Both now ask the table's band (`LinkPlay.curvature_band`, that is
`wheel_curvature_band`: both sides of the play, 15 % and 1 deg) over the same motor angles widened by the axis' response alone;
B's over the motor's whole range and where it was read, C's with the middle too: a disarm lets the axis go, and it turned back
from 36 to 20 deg while the truck rolled out. Measured over the way to a stop, 159,535 readings of the truck, the motor went at
most 0.31 deg past the known angles away from the middle, 0 after a disarm; 0.02 rad is 1.15 deg
(docs/validation/2026-12-22-steer-short, `past_known.py`). Without a trusted angle: the whole map, as before. The truck's own way
was inside B's old reach all along (at 0.06 m/s with the truck's stopping values 6.1 cm at most against 15.6, now 18.3; without
the 5 cm margin still 1.64 s against 1.79 s for a travel s), because the reach is `s (1 + r kappa)` in every direction. The approach, the transport and the
return ask the permit, which takes the band since 2b, over `steer_reach` without the 0.02 rad and without the way back to the
middle. Left open there (Codex): to either side the motor went up to 0.82 deg outside the known angles while armed, about 4 mm
at the stop arc's end, and 2.7 deg after a disarm at 0.17 m/s with the axis pushed against its end; the outline's room to the
side is 10 mm. It changes the permit of every phase, so it gets its own change and HIL. The goto's permit is asked the same way.
Since then the operating permit's band is `steer_reach` widened by the same 0.02 rad within the motor's range (`past`). It covers
the 0.82 deg. It does **not** cover the 2.7 deg after a disarm, and is not made wider for it (lead, 2026-12-23). The goto's
permit is as before.

On the HIL B and C's relook moves are driven with the table (`test_real_run_operating_bc_table.py`). C's insert is not: with or
without the table C's plan is refused `invalid_start` from B's stand. The region C registers reaches 0.63 m before the pallet's
face there and the planner keeps 0.10 m more, but the fork tips stand 0.52-0.57 m before it. Farther back the region grows (0.83
m at the 1.1 m the lens reads C from at most, the tips at 0.72 m), so no stand C is read from can start it. Not of this change.

**6. The held straight**, off by default.

## Tests the first run needs

First reading at -9 deg, a gap, an old state and a change of side; a start at +35.7 deg back into +-30; +-0.3616 with a
weak and a strong table; the motor 5 deg short (it drives, but creep makes 0.06 m/s 0.015: the time counts), over 6 deg
short, and closing slowly for 3 s; a push left when a snapshot wait or the `hand` frame begins; scans placed with and
without the table; the permit's width loaded and empty.

## Beside this plan

In front of an obstacle a standing truck's reverse start can be held by the forward permit, because the encoders' speed
bound allows both directions. The goto's stalls on the HIL, with either table, look like this; the reason is being recorded. `MissionCore._direction_limits` has the same
rule, so the operating run can meet it where the obstacle is in the forward stop arc (not where only the path ends). The
console's session has the bridge's fix; the core gets its own test and change.

## Review

- Codex, adversarial (2026-12-22): four P1 and the P2s above, all taken except one half of P1-4: `finalize` was read as
  keeping the speed when the curvature is unknown, but it returns 0 (`kinematics.py`, the `k is None` branch). The table's
  numbers, the name clash and the 26 and 39 mm were worked out again here before they were taken (the worst from the middle is 31).
- Codex on 3a's design (2026-12-22): using the leg start's stage is agreed; changing only its error was not enough. One P1
  (for 3b) and ten P2, all taken above, P2-9 as something to count. P2-5 was the wheels' start's own, fixed in #1088: a
  tracker's residual 1e-17 m/s at a leg's end was raised to 0.09 m/s of the old leg's way.
- Codex on 3a's design, second look (2026-12-22): P2-11 and P2-12, both taken above; the rest agreed.
- Codex on 3a's code (2026-12-22): five P2. Taken: a motor that breaks loose after the last DRIVE's reading; the roll counted
  from where the last stand to steer ended; a start the blocked escape owns gets no stand of the table's; the approach's clocks told before
  `follow` reads them. Not taken, pinned by a test: a motor that backs away under steering DRIVEs is not
  watched until a wait begins, which is held at the angle read (going back to it is what was asked); so once in a stand it
  may go back over what the stand had steered, and 0.02 rad past the wait's angle; the second time it is stopped.
- Codex r2 (2026-12-22): PR 1 may start, with `contact_known` settled as above; three P1 and two P2 for PRs 2a, 2b, 3a and 4,
  written into them. It agreed on `finalize`.
- Codex on PR 1's code, r1 (2026-12-22): two P2, both taken (`wheel_range`; the change to the shared step taken back), one
  P3 (an old invalid reading's undo). It also notes that a lift without an explicit hold steers the wheels to straight
  through the table (motor about +3.2 deg from 0), as it steers the motor to 0 today: watched on PR 4's HIL.
- Codex on PR 1's code, r2 (2026-12-22): no new P1 or P2.
- Codex on PR 2a's code, r1 (2026-12-22): three P2, all taken -- the wait's axis watch would have stopped a normal start
  (straight asked from about 0 deg sends the motor over the play, past the watch's 1.15 deg on the first DRIVE's STATE); a
  table with an infinite point passed and only failed near it; no test failed when the path was not handed on. Two of the
  P3s taken (what a warned entry is said to apply, what a frame's record is compared with).
- r2: the first answer to the watch, a frame of zero wheels that ends it before the move, was wrong three ways -- a wait on
  every other tick never drove (reproduced), a lift stage was not covered, and B/C's first move could lose its proof. In
  its place, with the table, the watch takes what a DRIVE asked of the motor as no move of its own; nothing is sent that
  was not sent before.
- r3 and r4: two P1 each on that, all taken: counted when written it excused a move under a hold still acting; it stayed
  open through the next wait; a next hold took over a move the other way; an earlier DRIVE's angle stayed for the next one.
  As built, the motor may be from where it had come to, to what the frame the STATE names asks, closing behind it, 0.02 rad
  past either end stops the truck; a hold after a DRIVE asks its own angle only as far as that DRIVE let the motor go.
- r5: one P1, one P2, both taken. A DRIVE of zero wheels that keeps the steering (the backoff's hand-over) carried the last
  hold's reading as if it asked it, so a wait and such a DRIVE in turn followed a creeping motor: a frame now says whether
  its tick steered, and one that did not counts as a hold. And with the STATEs lost as the wait begins, the first one names
  the hold while the motor was still on its way to the last DRIVE's angle: the DRIVEs acting then count until that STATE.
- r6: three P2, taken: a DRIVE written but not confirmed as the wait begins excuses nothing; a target the table answers with
  the reading itself asks nothing; the zero-wheel DRIVE that steers is tested through the loop. Its P1 is not this table's:
  a DRIVE confirmed by two STATEs ends the watch and the next hold starts it anew where the motor then is, so waits and
  hand-over DRIVEs in turn follow a creeping motor (0.08 rad in 40 STATEs, no stop, without the table too). Fixed in 3a
  (lead, 2026-12-22), which works on the same stage: the hand-over has to end the watch before the standing steer may
  begin. As built, on its own branch, with
  or without a table: beside the watch as it was, the
  same account of what the DRIVEs asked (`_axis_span`) is kept over the whole stand, from the first wait until a rolling
  DRIVE, a new arming or DISARMED, and 0.02 rad past it stops the run while a wait is watched. Two simpler forms, the
  watch's reference carried over and one range for the stand, stopped motors on their way to where they were asked or
  excused an old request for good (Codex, the fix's r1-r2). The lift's reference still starts anew.
  **It has to be in main before the operation first carries on the truck.** The goto, drive_run and pallet_go drive
  through the teleop bridge, which has neither this wait nor this watch.
- r7: one P2, taken: a DRIVE that keeps the steering used up what the DRIVEs before let the motor do, and the hold taken
  after it was not the reference again.
- r8 and r9: one P2 each on that, both taken: the frames written before the wait's first hold keep it open, confirmed by
  then or not, and one written during the watch does not.
- Left as it is (r10, which counts it a P2; the lead decided on 2026-12-22 to leave it): the wait's first hold lost, and the motor creeping by
  itself after a DRIVE that keeps the steering, written before the wait, was taken: the stop comes at 0.028 rad instead of
  0.020 in its example. It still comes. Closing the range at that DRIVE would stop a normal wait whose hold was written
  before the DRIVE was taken (r9's case the other way round).
- Left as it is (r4 P2): what the motor did under the hold since the last STATE received -- 10 ms, up to 50 with STATEs
  lost -- is judged with the DRIVE that STATE names first. It is excused only toward the angle the DRIVE asks, where the
  motor is sent anyway; judging it by the hold would stop a normal start when a STATE is lost.
- Codex on PR 2b's code, r1 (2026-12-22): one P1 and one P2, both taken. The band was narrowed by the history (with the
  motor held at -9 deg a wheel pushed across the play turns -0.275 1/m at the strong end, the band ended at -0.130), and
  it was read at the measured angle alone while the motor was still turning to the last one sent. It agreed with the
  widening's formula, the reverse and loaded outlines, the path check as it is and the calls without a table. For the
  HIL: a scan between STATEs 30 ms apart is still refused at 0.12 m/s, and any at 0.15.
- r2: that P1 closed; two P2, both taken. The last DRIVE written is not the only one that may still act: every angle of the
  book's (the one the MCU confirmed and those out) counts, and what this tick may still turn, 0.02 rad either way of the
  last one, since the permit is asked before the steering is slewed.
- 2b r3: no new P1; one P2, taken. The tick's turn counted either way kept a truck standing beside an unknown cell although
  its straight request turned nothing: it now counts only toward the motor angle the path's request gives.
