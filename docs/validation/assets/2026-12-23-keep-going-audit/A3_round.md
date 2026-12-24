# A3 - the pallet round (pallet_round and its stages) and goto_drive

Read-only audit of demo/fast b5f953710. Nothing was run; every line below comes from reading.
Paths: `PR` tools/hwday/pallet_round.py, `PG` pallet_go.py, `PP` pallet_put.py, `PL` pallet_look.py, `PC` pallet_cam.py,
`DR` drive_run.py, `IR` insert_run.py, `SL` steer_lift_run.py (all tools/hwday/), `PA` src/forklift_core/survey/pallet_align.py,
`GD` tools/goto_drive.py, `GS` src/forklift_core/live/goto_session.py, `SG` src/forklift_core/survey/goto.py,
`LF` src/forklift_core/survey/live_fix.py, `TD` tools/survey_tour.py (TourDriver), `RT` src/forklift_core/live/real_teleop.py, `TB` tools/teleop_bridge.py.

## 0. How a failure travels through the round

- Every stage (go, align, lift, put, down, home) is a child script. Its exit code is all the round sees (DR:883-886).
- Code 3 (`Again`, and its kinds `Over`, `Off`, `Stood`): repeated from where the truck stands, 5 times at most, 1 s apart (PR:35, :174).
- **Any other code (`End` = 1, `NoLook` = 1, `NoWay` = 1, any unexpected exception = 1): the round prints "... 에서 섰습니다 ... next" and exits (PR:179-181).** The state is kept, so `next` resumes at that stage, but a person has to type it. In lift, put and down the pallet is on the forks (raised, or half raised or lowered) all that time.
- Inside align a leg's `Again` is caught (look again / back out), a leg's `End` is not.
- The tests fix this as wanted: `test_only_an_end_of_the_legs_own_is_begun_again_five_times_at_most` (unit, pallet_round).
- **Trap for the fix:** a bridge STOP (loop_slow, wheel_stalled, watch trip, mcu_*, goto_watch_lost) latches STOPPED until a person clears it; DR:863 then refuses every retry. So a repeat in the round only helps where the bridge itself did not latch. Both layers have to change for those causes.

Round effect column: `R` = the round repeats or goes on by itself. `P` = ends until a person types next, pallet not on the forks. `P*` = same, and it can happen with the pallet on the forks. `W` = waits for a person, then goes on.
"Blip" = does a disturbance that is over by itself at once still end the job?
Certainty: C = CONFIRMED, U = UNSURE.

## 1. The round (pallet_round.py)

| # | where / constant | trigger, how long | what happens | blip ends it? | basis | other layer | verdict and smallest change | likely / harm if changed | tests short + long | |
|---|---|---|---|---|---|---|---|---|---|---|
| R1 | PR:174, :179-181; AGAIN_CODE=3 | a stage ends with any code but 0 or 3 | round ends, P* | yes, whatever the cause | none found; test says "the legs' own" | each stage checks state, STOP and lease again at its start | **RETRY**: repeat code 1 as well as 3; only STOP, lease taken over, Ctrl+C, bad arguments and "seen twice" get their own code for a person | high (every row P* below goes through here) / a stage begun again from where it stands, which `next` does today | repeat of 3: yes; code 1 repeated: no | C |
| R2 | PR:35 AGAIN=5 | five repeats of the same stage used up | round ends, P* | no | user 2026-12-23 (comment), docstring still says twice | - | **LOOSEN**: count only repeats without progress (pose or height unchanged) | low / longer trying | yes (6 times 3) | C |
| R3 | PR:110-122, :161-164; 20 s | console port does not answer for 20 s before a stage | returns 1, P* | no if back in 20 s | none found | the bridge stops the truck itself | **AUTO-RESUME**: keep asking, print once every 20 s | medium (bridge restart loads a map) / none, nothing moves | long: yes (`test_no_console_moves_nothing`), short: no | C |
| R4 | PR:144-148 | home.json missing for the last stage | returns 1, P | - | - | - | **WARN-ONLY**: say so and end the round as done | low / none | yes | C |
| R5 | PR:211-216 | bad arguments | refused at start | - | - | - | KEEP (nothing to run) | low | yes | C |
| R6 | PR:125-129; 3 s | count before the first stage | waits 3 s | no | person near the truck | - | KEEP (people) | - | yes | C |

## 2. The common watch of every stage (steer_lift_run.py `check`, every 0.01-0.05 s)

These hold in all stages: standing, during looks, while the lift moves, and (SL:147-150) also while the goto client drives.

| # | where / constant | trigger, how long | what happens | blip ends it? | basis | other layer | verdict and smallest change | likely / harm if changed | tests short + long | |
|---|---|---|---|---|---|---|---|---|---|---|
| W1 | SL:31, :149; STATE_OLD_S 0.7 | no state message for 0.7 s | End, P*. During the map drive the script's exit closes its page: bridge STOP goto_page_gone (GS:363-368), then a person must also clear STOP | yes: 0.7 s of a busy Jetson or websocket ends the round | none found | rolling: DR:237 already ends at 0.30 s with Again; board stops by itself when commands stop; bridge has its own deadlines | **AUTO-RESUME**: command 0 and wait up to about 10 s for the next state, then go on; End only for a closed socket that cannot be reopened | medium-high (camera and reading processes share the Jetson) / none, truck stands meanwhile | rolling, old state: yes; 0.7 s standing or on the map: no | C |
| W2 | SL:27-28, :163-165 END_EVENTS, `duty_over_cap` | the bridge's "board duty over what was sent" warning, sent once per arming | End, P* | yes | bridge says "warned, not stopped" (TB:1014-1016, RT:1909-1929) | board current limits | **WARN-ONLY**: take it out of END_EVENTS (print it, as steering_stuck in DR:100-103) | low-medium / none, bridge judged it harmless | no | C |
| W3 | same, `device_busy` | the USB port was held by another program at one opening; the bridge tries again by itself | End, P* | yes | bridge: "the opening retried" (TB:1060-1065) | no link means no state and no drive | **WARN-ONLY**: same change | low / none | no | C |
| W4 | same, `loop_slow`, `clock_rate`, `mcu_stopping`, `watch_stop`, `arm_failed` | each comes with a STOP the bridge has already latched; arm_failed: one arming that timed out | End, P*, STOP must be cleared by a person | yes | RT:1841-1846 (now 5 cycles over 80 ms in 1 s, user 2026-12-23) | the board stops alone on lost commands | **AUTO-RESUME** together with the bridge (own-cause STOPs to clear themselves when the cause is gone); arm_failed: Again | medium / wheels start again after a transient; STOP by a person must stay | no | C for the script, U for which bridge STOPs may clear themselves (other area) |
| W5 | same, `steering_stuck` in stages that do not use drive_run's check | warning, not a stop | End in plain steer_lift runs; the round uses drive_run's check, which only tells it | no | lead 2026-12-07 | - | already softened | - | yes | C |
| W6 | SL:160-162 | a new fault name in `why.faults`. The bridge fills it only when the board is in FAULT / ESTOP or it stopped for an `mcu_*` reason (src/forklift_core/live/stop_why.py:221-244), so a sensor bit alone while driving does not come here | End, P* | no (a bit alone); the FAULT itself needs a clear | firmware decision: only five stops | the board has stopped already | KEEP (overcurrent, driver, E-stop, steering end); the script only names a stop that was made below it | medium-low / - | no | C |
| W7 | SL:156-157 | not armed, arm generation changed or stop_latch set (board COMMAND_TIMEOUT, bridge disarm) | End, P* | yes | none found | the truck already stands | **RETRY**: raise Again unless the mode is STOPPED; the stage arms anew | medium (loaded link, DISARM after a late cycle) / arms again by itself after a disarm that no person asked for | no | C |
| W8 | SL:154-155 | mode left TELEOP or control generation changed | End, P* | - | operator STOP and mode change | - | KEEP (operator STOP / takeover); see W4 for the bridge's own STOPs | medium | yes (HIL test_stop at 4 places) | C |
| W9 | SL:158-159 | lease held by somebody else | End, P* | - | takeover | - | KEEP (operator takeover) | low | yes (HIL lease taken) | C |
| W10 | SL:147-148 | console socket closed | End, P* | yes | command link | board and bridge stop the truck | **AUTO-RESUME**: Again, with R3 waiting for the console | medium-low / none, everything is set up anew | HIL "next after the console was started again" (by hand) | C |
| W11 | SL:166-167; one state | steering part not ok or angle missing | End, P* | yes | none found | firmware steering stop; bridge steer part | **RETRY**: hold 0 for up to 2 s, then Again | low-medium (SPI/KTH read errors seen 2026-12-07) / truck stands meanwhile | no | C |
| W12 | SL:120-131; wait_s 3 | a request not answered in 3 s | End, P* | yes if the bridge is busy 3 s | none found | - | **RETRY**: Again | low-medium / none | no | C |
| W13 | SL:195-202; 8 s | TELEOP refused: `not_stopped` waited 8 s, every other reason at once | End, P* | partly | - | - | **RETRY**: wait 8 s for no_feedback / pacing too, then Again (GD:1082-1099 does so) | low-medium / none | no | C |
| W14 | SL:205-210, :223-224; 3 s, 60 s | arm refused, or not armed in 3 s; board arming over 60 s | End, P* | yes | - | bridge's arm conditions | **RETRY**: Again (arm conditions are judged anew) | low-medium / none | no | C |
| W15 | SL:330-334; 3 s | lift not offered for 3 s | End, P* | no under 3 s | - | - | **RETRY**: Again | low / none | no | C |
| W16 | DR:838-850; 8 s | no welcome or state in 8 s, or not a teleop console | End, P* | no under 8 s | - | - | **RETRY**: Again | low-medium after a restart / none | no | C |
| W17 | DR:853-854; one state | wheel encoders read "missing" at the start of any stage, lift and lowering too | End, P* | yes | none found | DR:107 while driving | **AUTO-RESUME**: wait 5 s for it; lift and lowering need no wheels: warn | low-medium / none | no | C |
| W18 | DR:860-861 | lease held at start | End, P* (PG:238 waits up to 120 s before it in the map stages) | yes if a page gives it back a second later | - | - | **AUTO-RESUME**: wait as PG `person` does | low-medium / none | HIL lease tests | C |
| W19 | DR:863-864 | mode STOPPED at start | End, P* | - | STOP latch | - | KEEP (operator STOP) | - | yes | C |
| W20 | DR:867-868, PG:439, :449, SL:527 | control generation changed between the first state and the lease | End, P* | yes: any harmless mode change of those milliseconds | "a STOP came between" | STOPPED is visible in the mode anyway | **RETRY**: End only when the mode is STOPPED, else Again | low / none, a STOP shows as STOPPED | yes (HIL CAME_BETWEEN) | C |

## 3. Driving a leg (drive_run.py, insert_run.py, pallet_go `Leg`)

| # | where / constant | trigger, how long | what happens | blip ends it? | basis | other layer | verdict and smallest change | likely / harm if changed | tests short + long | |
|---|---|---|---|---|---|---|---|---|---|---|
| D1 | DR:107-110; one state | a wheel encoder "missing" for any reason but `diag` | End, P* | yes | "diag" is held for one arming | bridge parts and still-wheel stop | **RETRY**: Again for every reason (a missing one at the next start is W17) | medium-low / truck stands, tries anew | yes for diag (`..._begun_again_the_others_are_not`) | C |
| D2 | DR:111-113; OVERSPEED 0.25 (0.33 on the follow leg), one evaluation over 0.3 s | counted speed above | End, P* | yes: one count jump or a late state pair | none found; follow command max 0.30, so 10 % room | bridge's own overspeed (RT:1835) | **RETRY**: speed 0 and Again | medium (breaking loose at a raised command after a push) / none, truck stops the same | no | C |
| D3 | DR:237-238; ROLL_STATE_OLD 0.30 s | rolling with a state older than 0.30 s | Again, R | stops, goes on | commands' own life | bridge, board | already softened | - | yes | C |
| D4 | DR:247-250, PG:116 | leg longer than its cap (way or time) | Again; look again, R | no | caps from the plan | - | already softened | - | yes | C |
| D5 | DR:251-252; 0.20 m + 10 % in Leg | the two wheels' counts differ by more than the steering explains | End, P* | no (grows with way) | none found for 0.20 | bridge parts (suspect) | **RETRY**: Again, pose from the next look | low / one more look with a wheel slipping | HIL one wheel first: yes; End itself: no | C |
| D6 | DR:278-292; KEPT_S 0.6, KEPT_MAX 3 | the bridge itself held the rolling truck | waits, goes on; over 3 without 0.10 m: Again, R | no | 2026-12-23 | - | already softened | - | yes | C |
| D7 | DR:300-307, :311-312, PG:140-166 | wheels do not begin to turn or stop counting | pushes, then Again (clear of the pallet) or Stood (back out and look again), R | no | runs of 12-22/12-23 | bridge still-wheel stop (wheel_stalled, latches: other area) | already softened (the lived case) | - | yes, short and long | C |
| D8 | PG:159-166 `out` | wheels stand a second time while backing out of the pallet | End, P* (blades in the pallet) | no | "two times is a person's" (HIL `wheels_that_stand_twice_on_the_way_out`) | bridge current watch | **RETRY**: in again 3-5 cm, straighten, out again, twice more before the person | low-medium (in `down` stage with the pallet on the floor) / may drag a pallet a few cm; toy load | yes | C |
| D9 | DR:309-310 | one wheel counts, the other not, for over the crawl way | End, P* | no (0.05-0.15 m) | "not begun again by itself" | bridge parts | **RETRY**: once as Again (it is the same break-loose play as in HIL one-wheel-first), then the person | low-medium / a little turn on the spot | yes | C |
| D10 | DR:313-314; one state | while rolling a wheel's part is not `ok` (suspect) | End, P* | yes | none found | bridge unmeasured-speed cap | **RETRY**: slow to 0 and Again | medium-low / none | partly (slow down case) | C |
| D11 | DR:489-490; 2.5 s | command 0 but wheels roll on over 2.5 s | End, P* | no | - | board | KEEP (runaway, real clearance) | low | yes | C |
| D12 | DR:495-496; 0.01 m | a wheel moved over 1 cm while the steering is set standing | End, P* | yes: the steering push itself turns the wheels | none found | next look re-measures | **RETRY**: Again / look anew (PG:641-646 already does this for the goes) | medium-low / none | no | C |
| D13 | IR:40, :62-63; 2.5 deg, one sample | angle left the set one while rolling | Off = Again; in align look again or back out, R | leg yes, round no | play about 2 deg | - | softened; one sample could be 0.2 s | medium / none | HIL steering jumps: yes | C |
| D14 | IR:41, :92-94; 4.0 A for 0.15 s | one drive motor over 4.0 A | End, P* (going in: forks part way in the pallet) | no under 0.15 s | that day's runs: median 1, max 3.7 A, so 8 % room | board's overcurrent, bridge current watch | **RETRY**: raise Stood while going in (comes out, looks anew), Again elsewhere; the stop itself stays | medium (heavier floor or load, break-loose duty) / backs off what it touched, which is the wanted thing | HIL block on the way in: yes; short: no | C |
| D15 | IR:46, :95-96; LATE_S 1.0 | no current row in teleop.jsonl for 1.0 s | End, P* | yes: one slow disk write or busy recorder | none found | board overcurrent runs without it | **WARN-ONLY**: go on slowly and say it; D14 is judged when rows come again | medium (SD/NVMe flush, long record) / the host's contact check is blind for that time, board's stays | no | C (recorder's own flush seen in record_writer.py only in part) |
| D16 | DR `obstacle told only`, DR:855 unobserved told | - | told, goes on, R | no | user holds STOP | - | already softened | - | - | C |

## 4. pallet_go: over the map, the looks, in, up

| # | where / constant | trigger, how long | what happens | blip ends it? | basis | other layer | verdict and smallest change | likely / harm if changed | tests short + long | |
|---|---|---|---|---|---|---|---|---|---|---|
| G1 | PG:211-214; 5 s | live.jpg older than 5 s when a stage starts | End, P | yes: a camera reopening takes 5 + 2 + up to 20 s | none found | the look asks again anyway | **AUTO-RESUME**: wait up to 60 s, restart pallet_cam if its process is gone | medium / none | long: yes, short: no | C |
| G2 | PG:334-336; ASK_S 120 | a look asked for is not answered in 120 s | End, P | lived: the camera reopened and forgot the question (C1) | none found | - | **RETRY**: write ask.json again after 15 s without an answer, up to 5 times, then Again | medium-high / none, truck stands | HIL long: yes, asking again: no | C |
| G3 | PG:346-347 NoLook | the reading itself failed (exception, broken pool) | End, P | yes: one failed look | `test_a_look_that_failed_ends_it` | - | **RETRY**: look again 3 times, then Again | medium-low / none | short: yes, and it ends (test_looks_that_fail) | C |
| G4 | PG:582-583; 4 mm (ir.STOOD) | a wheel turned over 4 mm during a look | End, P | yes: play letting go after a stop | none found | next look | **RETRY**: drop the look and look again | medium-low / none | relook only | C |
| G5 | PA:203-214; missed > 4 (6 when read before) | the pallet not read in 5 looks | end not_read. Again only if read in this process and the tips are outside, else End, P (PG:974-978) | yes: people or light in front for 5 looks (about 15-40 s) | user's round ended so | - | **RETRY**: always Again, and shift the angle or go back 0.5 m between tries; after a repeat `loop.read` starts at False, so the second try is the strict one | medium-high (lived) / truck moves up to 0.3 m more | yes (HIL never-read, taken-away) | C |
| G6 | PG:736-737, :749-751 | opening_blocked / blade_way / m_eff_negative seen twice in a run; the count is never set back | End, P | yes: two single bad looks minutes apart | "seen twice before it is a person's" | WayIn watch, D14 | **RETRY**: set `blocked` to 0 on a clean look; on the second wait 5 s and look 3 times more, then Again | medium / nothing driven in while a look says blocked | unit: yes (twice) ; apart: no | C |
| G7 | PA:221-235; ROUNDS 8, NO_PATHS 2 | gap too small after 8 tries / no path to the stand 3 times | Again, R | no | - | - | already softened | - | yes | C |
| G8 | PA:129-151 WayIn | blade predicted under 8 mm from the leg | stops, backs out, looks again, R | leg yes | records 12-21/22 | - | KEEP (real clearance; already repeats) | - | yes | C |
| G9 | PA:154-169 + PG:653-670 WayOut "person"; 20 mm worse, 3 mm / 6 mm | gap from counts closing while backing out | up to 3 legs, then End with the blades in, P* | one evaluation stops the leg | records | D14, D7 | **RETRY**: go in again 3 cm, set the steering to the angle that opens the gap and back out; End only after 3 such | medium-low / scrape of a blade at 0.1 m/s | yes (unit, HIL) | C |
| G10 | PG:627-639, PA PAST_TRIES 3 `play` | steering play not pushed out in 3 tries | in align: looks again up to 8, then End "play", P. In `down` / home backing: PP5 | no | 12-22 (play) | - | **RETRY**: Again for `play` as for `rounds` | medium-low / none | yes | C |
| G11 | PG:974-978 `short:*` | the last leg in ended short of the depth | End, P (tips in) | - | - | - | **RETRY**: back out and look again (as Stood) | low / none | partly (deep: yes) | C |
| G12 | PG:672-680; x_min + 0.25 (-3.95 m) | no room behind for the step back | End, P | no | floor's edge | map | KEEP (real clearance to the wall); a forward or turning step could be tried | low | no | C |
| G13 | PG:238-253, WAIT_S 120 | lease held or goto client not ready (place not known, wheels not turned since the bridge began, two places alike, client busy) for 120 s | End, P* | no under 120 s | none found | - | **AUTO-RESUME**: no end; keep waiting, say every 30 s what is missing | medium (bridge just restarted; localization) / none, truck stands | yes (HIL scans gone short and for good) | C |
| G14 | PG:284-302 | drop place: no answer in 120 s, no_spot, no_path, or moved over 0.5 m | End before anything moves, P; "timeout" only warned | no | "asked before anything moves" | - | **WARN-ONLY** for no_path (people standing there now); KEEP asking for a moved spot | medium / the pallet may be picked and then wait | yes | C |
| G15 | PG:305-317; 3 s | the lease given back does not show within 3 s | End, P | yes over 3 s | none found | - | **RETRY**: ask again; Again | low / none | no | C |
| G16 | PG:401-405; 120 s | goto client gives no snap for 120 s (dead, or belief None) | End, P* | no | - | - | **RETRY**: send the goal again; see T1 for a dead client | medium-low / none | no | C |
| G17 | PG:459-460 NoWay | snap says no_path, no_spot **or "timeout"** (8 s of planning) | End, P*; only home backs 0.30 m and asks again (PP:147-155) | yes: one busy planner, one person in the way | plan_timeout is repeated elsewhere (PG GOTO_AGAIN) | - | **RETRY**: timeout and no_path: 2 s wait, 3 times, then the home rule (back 0.30 m) for `put` as well | medium-high for `put` (loaded outline, narrow) / 0.3 m back with a pallet on | HIL "loaded truck with no way ... backed by a person" | C |
| G18 | PG:465-466; SPOT | snapped spot not one it can align from | End, P | no | align's reach | here_already | **RETRY**: ask for the next BEFORE distance (0.8 / 1.3 m) | low-medium / none | yes | C |
| G19 | PG:485-486; 900 s | goto longer than 900 s | End, P* | no | whole deadline | - | KEEP as a whole deadline, but Again | low | no | C |
| G20 | PG:503-513; 180 s | STOP during the map drive not cleared in 180 s | W, then End, P* | no | user | - | KEEP (operator STOP); **no time limit** would cost nothing | medium | yes (HIL and unit) | C |
| G21 | PG:514-520; LOST 2 times | place lost or two alike | R twice, then W 120 s | no | - | G13 | already softened, ends through G13 | medium | yes | C |
| G22 | PG:521-532, GOTO_AGAIN, GOTO_TRIES 2 | goto ends no_path, way_blocked, no_belief, teleop_refused, arm_refused, disarmed, encoders_restarted, feedback_missing, tracker_failed, steer_timeout, teleop_not_entered: at once. goal_missed, stalled, state_stale, plan_timeout, not_standing, fix_not_sent: after 2 repeats | End, P* (put: pallet up; "near enough" is off there) | yes: e.g. a person in the way for the planner's moment, one refused arm | list by hand, none found | each goal checks everything anew | **RETRY**: all reasons but STOP: wait 5 s and go again, then Again so the round's 5 count too | high (way_blocked and no_path in a hall with people; disarmed) / drives the same goal again under the same permit | repeat yes; other reasons end: `test_only_an_arrival_goes_on` | C |
| G23 | PG:363-387, :593-594, :641-646 | already there; forks up; moved during steering | goes on or looks again, R | no | - | - | already softened | - | yes | C |
| G24 | PG:217-223; 21.9 cm | lift time table not measured or height above the lift's end | refused at start | - | 12-21 measurement | - | KEEP (mechanical end) | low | yes | C |
| G25 | PG:870-879; insert - 0.055 | forks not deep enough / tips over 5 cm past the back | End before lifting, P* | no | 12-22: pallet tipped at 0.05 short | - | **RETRY**: exit code that makes the round do `align` again (too shallow); past the back: KEEP | low-medium / none | yes | C |
| G26 | PG:883-888, :949-954 | raise was cut and nothing tells how long the lift drove; no pose or boot id | End, P* | - | avoid lifting into the end | lift time cap | KEEP (lift end; person lowers) | low | yes | C |
| G27 | PG:895-907 | press never began | pressed again, 3, R | no | - | - | already softened | - | yes | C |
| G28 | PG:912-921; 3 cuts, only `state_delay_over_budget` | press in the raise cut by the bridge | goes on for that one reason, else End half up, P* | yes for other passing reasons (disarm, release, state age) | 12-23 record | time left is kept (`left_s`) | **RETRY**: Again for every cut whose driven time is known, except STOP and overcurrent | medium / forks go on up by the rest of the known time | yes (three reasons) | C |

## 5. pallet_put: with the pallet on the forks

| # | where / constant | trigger, how long | what happens | blip ends it? | basis | other layer | verdict and smallest change | likely / harm if changed | tests short + long | |
|---|---|---|---|---|---|---|---|---|---|---|
| P1 | PP:87-88 | drop spot moved by more than 0.5 m since it was pressed | End, P* | no | SNAP_CONFIRM 0.5 (user's place) | asked before the round too (G14) | **LOOSEN**: with the pallet up take the snapped place up to 1.0 m and say it | low / put down up to 1 m off | yes | C |
| P2 | PP:147-155 | no way home | backs 0.30 m, 3 times, then End, P | no | 12-22 | - | already softened | - | yes | C |
| P3 | PP:166-168 | play not pushed out before backing for home | End, P | no | - | - | **RETRY**: Again | low-medium / none | no | C |
| P4 | PP:417-419 | play not pushed out in 3 tries before lowering | End, P* (pallet still up) | no | - | lowering needs no steering | **WARN-ONLY**: lower anyway, then try the way out again | medium-low / way out may turn the pallet a little, watched by G9 | yes (`a_steering_that_never_came_straight_ends_it_with_the_pallet_still_up`) | C |
| P5 | PP:273-275, :299-300, :326-327; LATE_S 0.5, FIRST_ROW_S 1.0 | no lift current row for 0.5 s while pressing (1.0 s before) | End, half lowered, P* | yes: one 0.5 s recorder gap | cannot tell the floor without it | time cap (whole), board overcurrent | **AUTO-RESUME**: release, wait for rows, press the rest (height is kept) | medium / none, lift stands meanwhile | yes, both end it | C |
| P6 | PP:306-317; 3 cuts, one reason | press in the lowering cut | as G28; a press that never began is **not** repeated here though it is in the raise | yes | G27 | height kept | **RETRY**: same as raise; Again for known driven time | medium / none | yes | C |
| P7 | PP:328-330; HELD 3000 mA for 150 ms | whole time pressed and no floor current seen | End, P* (pallet probably on the floor) | no | 12-21: 0.6 A down, 5.4 A on the floor | board overcurrent | **RETRY**: press 0.5 s more up to 3 times, then treat as down with a warning | medium (rows lost at the floor, a lighter load) / motor on the floor for 0.5 s | HIL floor never felt: yes | C |
| P8 | PP:331-332; ROOM_ABOVE 12.5 mm | floor current came with the counted height still above 12.5 mm | End "stuck", P* (pallet on the floor in most cases) | - | room = pocket play; but the height is time x speed with SPEED_ERROR 15 %, so 15 mm of error at 10 cm (config/real/lift_timed.yaml; loaded speeds are null) | WayOut watch | **LOOSEN**: compare with 12.5 mm + error_m; over that press once more, then ask | medium-high / backs out with a pallet hung up to 1 cm higher, WayOut and D14 watch it | yes (held with the pallet up) | C |
| P9 | PP:360-361 | not clear of the pallet after backing (G9) | End, P* | - | - | - | **RETRY**: see G9 | medium-low | yes | C |
| P10 | PP:369-373, :415 | not far enough back; no record of the pick | Again / warned, R | no | - | - | already softened | - | yes | C |

## 6. pallet_cam and pallet_look

| # | where / constant | trigger, how long | what happens | blip ends it? | basis | other layer | verdict and smallest change | likely / harm if changed | tests short + long | |
|---|---|---|---|---|---|---|---|---|---|---|
| C1 | PC:299-309, :338 | no frame for 5 s: camera is opened again, the open question is dropped (ask.json is gone already) | pallet_go waits 120 s and ends (G2), P | yes (lived) | none found | - | **RETRY**: keep `asked` over the reopening and start its frames anew | medium-high / none | reopening: yes, with a question open: no | C |
| C2 | PC:37 REOPENS 3 in all, :301-303 | the 4th drop in the process's life | camera process dies; every later stage ends at G1, P | each is a blip, the sum ends it | none found | opened() tries itself | **LOOSEN**: set the count to 0 after 60 s of frames; keep trying | medium over a day / none | yes up to the first | C |
| C3 | PC:261, :293; --max-s 3600 | one hour since start | process ends, G1 | - | none found | - | **REMOVE** (or 24 h) | medium-high on a demonstration day / none (disk is C4) | no | C |
| C4 | PC:293 `writer.is_alive()` | the frame writer died (disk full, one write error) | recognition ends too, G1 | yes | - | - | **WARN-ONLY**: go on without storing frames | low / raw frames of that time are lost, looks are kept | no | C |
| C5 | PC:144-151, :188-189 | a reading worker was killed (memory) | pool is broken: every look fails from then on (G3) | yes, for good | - | - | **RETRY**: make the pool anew after a failed look | low-medium (Jetson memory) / none | no | C |
| C6 | PC:209-225, :320, :328-331 | camera does not open; a frame missing; queue full | 4 x 4 tries; dropped, R | no | - | - | already softened | - | yes | C |
| L1 | PL:170-190; 2 agreeing sure of 8 | too few agreeing reads | not_read, goes to G5 | no | - | KIND rule at 50 % softens it | already softened | - | yes | C |
| L2 | PL:210-215, :225-229 | openings blocked in most frames / m_eff < 0 / a thing on the blades' way | G6 | no (most of 8 frames) | - | - | KEEP (real clearance: it is seen as an obstacle), the after-effect is G6 | medium | yes | U (perception/blade_way.py and bundled_decision.mostly_blocked not read) |

## 7. goto_drive, its driver and the session around it

| # | where / constant | trigger, how long | what happens | blip ends it? | basis | other layer | verdict and smallest change | likely / harm if changed | tests short + long | |
|---|---|---|---|---|---|---|---|---|---|---|
| T1 | TB:1970-1982, :2525 | the goto client process dies (one unhandled exception, killed for memory) | never started again: no map drive until the bridge is restarted; round ends at G13 / G16, P* | yes | none found | goto_client_gone stops the truck | **AUTO-RESUME**: poll it, start it again after 2 s (it begins from goto_here.json) | low-medium / none | no | C (searched every use of goto_child) |
| T2 | GS:28 WATCH_LOST_S 1.0; :362-369 | the pressing page's watch message is over 1.0 s old, or its socket went | STOP latched, person clears it, W 180 s then P* | yes: pallet_go sends every 0.25 s from the same loop that writes files and reads states | "a page must watch" (drive-to-spot plan) | permit by LiDAR, commands' own life | **AUTO-RESUME**: speed 0 while it is old, go on when it is back; STOP after 10 s | medium-high (busy Jetson, Wi-Fi page) / truck stands instead of a latched STOP | `test_the_watch_lost_or_the_page_gone_stops_the_truck` (long); coming back: no | C |
| T3 | GD:1022-1026; 3 refused looks, 5 m | scans do not fit the map 3 stands in a row | failed "lost", R twice (G21), then W | no | 12-22 | - | already softened; looks on for ever (GD:982-986) | medium | yes | C |
| T4 | GD:1147-1158 | two places fit | person picks, W 120 s (G13) | - | 12-22 | - | KEEP (wrong place would drive through walls; the permit still sees) | low | yes | C |
| T5 | GD:1162-1164 | no belief when a goal starts | failed no_belief; not in GOTO_AGAIN, P* | yes: encoders restarted a moment before | none found | looks for ever | **AUTO-RESUME**: wait for the next accepted look (60 s) instead of failing | low-medium / none | no | C |
| T6 | GD:1165-1181; plan_s 8 | no path / 8 s used, tried also without the bars | goal fails; no_path not in GOTO_AGAIN, P* | yes: a person in the way when it plans | plan_s: none found | permit while driving | **AUTO-RESUME**: stand and plan again every 5 s for 2 min, saying "길 기다리는 중" | medium-high / none | yes (no_way_left forgotten once) | C |
| T7 | GD:1209-1216; 0.25 s, 10 s | no new state | speed 0 and goes on by itself; at 10 s STOP latched and failed | no under 10 s | Codex BC r3 | bridge, board | short: softened. 10 s: **AUTO-RESUME**, end the goal without the latched STOP (nothing is commanded) | low / none | yes long, short yes | C |
| T8 | GD:1251-1257, :1349; BLOCKED_LEGS_MAX 6, 5 s | way held by an obstacle: 6 legs in one goal in all | failed way_blocked; not in GOTO_AGAIN, P* | no, but six passing people on one drive add up | none found | permit | **AUTO-RESUME**: count only since the last 0.5 m of progress, then wait and plan again as T6 | medium / none | yes (again and again ends; progress in between: no) | C |
| T9 | GD:1349-1351; LEG_FAILS_MAX 3 | 3 legs in a row under 0.10 m | failed with the leg's name (disarmed, tracker_failed, steer_timeout, ... not repeated by PG), P* | no | none found | - | **LOOSEN** through G22 | medium / none | yes | C |
| T10 | GD:1349; GOAL_STANDS_MAX 3 | 3 stands at the goal the look puts elsewhere | goal_missed, R 2 | no | lead 2026-12-22 | - | already softened (go: near enough goes on) | - | yes | C |
| T11 | GD:1082-1099; 30 s | TELEOP refused (30 s for not_stopped, no_feedback, pacing; others at once); **arm refused once** | teleop_refused / arm_refused; not repeated, P* | arm: yes | none found | bridge's arm rules | **RETRY**: ask to arm again for the same 30 s | medium / none | no | C |
| T12 | GD:1343-1345; 15 s | not standing in 15 s after a leg | not_standing, R 2 | no | - | - | already softened | low | no | C |
| T13 | GD:1140-1142; 10 s | bridge does not take the look's fix in 10 s | fix_not_sent, R 2 | no | - | - | already softened | low | yes | C |
| T14 | GD:1221-1223 | encoders began again on the way | leg ends, looks on the whole map, R (3 without progress: T9) | leg | - | - | already softened | low | yes | C |
| T15 | TD disarmed: 5 requests in 30 s | board or bridge disarmed | arms again by itself, then "disarmed" (T9/G22) | no | - | - | already softened | medium | U | U (its tests not listed) |
| T16 | TD stall_s 30; GD look_m 2.5 / look_deg 35 | leg does not move for 30 s; time to look | planned anew; stands to look | no | - | - | already softened | - | yes | C |
| T17 | TD tracker_failed; 0.5 m off the path | off the path | leg ends, planned anew, R | no | - | - | already softened | low | U | C |
| T18 | LF ANSWER 3 s, DEAD 15 s, READY 60 s | the matching process is slow or dead | matching on the way is off for the rest of the session; truck stands for a look every 2.5 m | no for 3 s; yes for the process | - | standing looks | **AUTO-RESUME**: start the process again (slower, not a stop) | low-medium / none | yes (stands again) | C |
| T19 | SG:SNAP_BUDGET 8 s, SNAP_EXTRA 0.10 m on clearance 0.10 | goal needs 0.20 m free to be snapped; 8 s of search | no_spot / no_path / timeout, G17 | budget: yes | none found for 0.10 extra | permit | **LOOSEN**: try again without the extra 0.10 before saying no; timeout is G17 | medium for the drop place / 0.10 m clearance is still held | partly | C |
| T20 | GS handoff_ok | goal without a known place, outside the zone, unmeasured wheels, STOP since | not handed over; PG waits (G13) | no | - | - | KEEP (wrong place, operator STOP); "wheels measured" needs a push by hand after each bridge start: waits, W | medium after each restart | yes | C |
| T21 | goto_permit_fallback.yaml unseen_blocks false | cells no beam saw | do not hold the truck | no | lead 2026-12-22 | - | already softened | - | yes | C |
| T22 | permit: seen obstacle | the LiDAR sees something in the arc | stands, 5 s, plans round it, R | no | - | - | KEEP (real clearance) | - | yes (HIL) | C |

## 8. Read, not part of the running round

- relook.py (MOVES 2, ANSWER_S 60, needs a person at :143), insert_run's own gates (:99-205) and drive_run's own runs (sweep, stand, s8, k): only by hand. The round does not call them.
- judge.py: offline PASS/FAIL. Its STALL limit (no gap over 40 ms) is stricter than the bridge's new 80 ms: a good run is written down as FAIL. WARN-ONLY, not counted.
- lift_ratio.py, tools/hwday/lift_timed.py: calculators over records, only skimmed; the round uses src/forklift_core/plant/lift_timed.py (read whole).
- own_cores.py: no stops.

## 9. Already softened stops not in the tables above

Whole-map search when the first look fails; reverse discouraged after unseen backing; steering as it stands after 3 s; arrival within the promise; blocked bars dropped when no way is left; drop-ahead timeout goes on; round.json / on_forks.json / where.json keep pose, height and left time over a restart; lens and floor differences only told; rough reads go on to the stand; count only once.

## 10. Tests, in one line

Long disturbances are mostly tested, and many tests fix "it ends for a person" as the wanted result (test_looks_that_fail, test_looks_never_read, test_only_an_arrival_goes_on_to_the_align, test_a_record_that_stops_ends_the_press..., test_a_steering_that_never_came_straight_ends_it_with_the_pallet_still_up, `..._the_others_are_not`). Those must change with the rule. Missing: a short gap of states (0.7-3 s) while standing or on the map drive, a warning event during a stage, a disarm in a stage, a recorder gap that ends, a camera reopening with a question open, a goto client that dies.

## 11. Not read

perception/blade_way.py and bundled_decision.mostly_blocked, planner internals, live_console_probe's waits, the firmware, and the bridge outside the lines cited (its own STOPs are another area). lift_ratio.py and hwday/lift_timed.py only in part.

## 12. Counts (110 rows)

RETRY 39, AUTO-RESUME 15, WARN-ONLY 7, LOOSEN 6, REMOVE 1, KEEP 17, already softened 25 (rows only; section 9 lists about ten more). 108 CONFIRMED, 2 UNSURE (L2, T15), W4 UNSURE for its bridge half.
