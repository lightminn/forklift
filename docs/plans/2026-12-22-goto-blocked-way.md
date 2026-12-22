# goto: a way the permit blocked is not planned again (2026-12-22)

## What happens

HIL reproduction (UBAI 1165597 / 1165627, one run a gap): a corner stands beside and ahead of the nose, the goal is 1 m
behind. At a gap of 0.50 m the plan starts forward, the permit goes to 0 ("occupied") after 0.10 m, the leg stalls 30 s,
and the two next plans start forward again: failed. At 0.60 m the same three stalls, then a plan that happens to start
in reverse: arrived after 285 s (0.42 m: 144 s).

## Why

The plan and the permit keep different room from the same corner. Measured at the 0.50 m stop with the layer itself:

| | room kept |
|---|---|
| permit | the scan's points widened by 0.22 m ahead and 0.235 m beside (range noise, odometry age, cells) |
| plan | 0.10 m from the map's walls (`clearance_m`) |

The corner is 0.33 m ahead of the outline and 0.075 m beside it: the plan passes it, the permit has about 0.1 m left.
Map and scan agree on where the corner is (one simulated room). What the steering play's band adds was not measured.

## Choices

- (a) Plan with the permit's room (0.25 m): four of five stopped poses then start in reverse; at 0.33 m the start itself
  is refused (`invalid_start`), and narrow ways close. Not taken.
- (b) Remember where the permit blocked which way, and plan no motion through there that way. Taken: it works whatever
  makes the two differ.
- The permit's own room is not changed.

## Design

1. `plan_hybrid_astar(..., barred=())`: ways not to take, each (x_m, y_m, yaw_rad, gear). `_sample_arc`, which every motion of
   the search, the turn cycles and the goal's connection goes through, refuses an arc in that gear that starts or has a
   sample within `BARRED_M` = 0.15 m and `BARRED_RAD` = 10 deg of the pose. An argument, not a setting: the settings' records
   and the rule for backing on unseen cells stay as they are. Empty: the search as before.
2. `goto_drive.blocked_way`: a leg that ended `stalled` was held by something seen in its own way when the permit at the
   stall names the gear the leg was sent in (a truck told to stand is answered for ahead all the same), `occupied`, under 0.05 m/s. Not when it names the other way (the forward
   side's bound on a leg that backs: fixed apart), and not for backing on unseen cells (`backing_refused_unseen`).
3. The bar stands at the pose the next look gives, not at the one the leg believed it stopped at.
4. The bars last for the goal: leaving out the next start alone would let a plan back off 0.5 m and come forward again.
5. No plan with the bars: they are forgotten and it is planned once more (lead: it may have been a person who walked on).
6. `BLOCKED_LEGS_MAX` = 6 legs of one goal held that way end it. That and three in a row without progress
   end as `way_blocked`, after the look that says whether the truck has arrived all the same.
7. A leg held that way for `BLOCKED_STALL_S` = 5 s without a break and without moving 1 cm (its encoders) ends then instead of after `--stall-s` (30 s): 30 s looks like
   a fault to the user, and who walks by is gone in 5 s (lead 2026-12-22, a chosen value, not a measured one). Only where a
   way round is still to be tried: a leg driven because there was none waits its 30 s, and the early end does not count
   towards the three in a row -- a person standing in a corridor gets the time they had. The 30 s stays for every other
   reason. In the recorded stalls the permit read `occupied` at 0-0.019 m/s without a break.
8. Each leg's record keeps its bar (`blocked_way`).

What it does not keep: a goal reached today only because the same way was tried again and opened now takes the way round
first; more than six holds at different places end a goal that might have gone on.

## Checks

- Unit: the planner from the 0.50 m stop, past it, through turn cycles and the goal's shot; the client's bars, their
  forgetting, the limit, the two rules side by side. On the recorded stalls the rule reads forward for the two
  forward stalls and the first leg of the three older failures, nothing for the cut reverses.
- HIL: 0.42, 0.50 and 0.60 m facing back, five runs each, before and after, with the time; 0.33-0.39 m with the
  reverse start's fix; the goto HIL as it is.
- Replay gate (29 records): the planner is the mission's too. 646ae7323: 29 of 29 the same (ws1 31407).

Measured on the HIL (UBAI 1165788-1165792 and 1165834, 646ae7323; before: the same tree with af0190708's client). The gap
is the corner's distance ahead of the outline less how far forward the truck stood when it was asked.

| real gap | after | before | legs |
|---|---|---|---|
| 0.12-0.24 m | 0 of 5 | not run | backing asked each time, held each time |
| 0.26-0.40 m | 22 of 22, 114-131 s | not run | the first leg backs off and is driven: no bar used |
| 0.43-0.59 m | 10 of 10, 160-197 s | 0 of 10 | forward held 5 s, the bar, then backing |

Two more runs (1165788, about 0.10-0.11 m by the wheels) hold no goal record: the goal was taken and the page closed 0.4 s
later; why is not known, and they are in no row. Below about 0.24 m nothing is changed (lead, 2026-12-22: turning on the
way out may take the corner further in): the page says so and the truck is driven off by hand.

## Review

- Codex on the design (2026-12-22), no P1, five P2, all taken: the gear and the limit read from the leg's own ask (2);
  apart from the unseen rule, by an argument instead of a setting (1); the bar at the looked-at pose and the arc's start
  checked (1, 3); the end through the arrival look, and what is not kept said (5, 6); no change of the settings' record (1).
- Codex on the code, r1 (fe68cd526), no P1, four P2, all taken: a stand the client itself kept through a gap of states no longer
  reads as a held way; the HIL run asks that the way was held and the next leg began the other way; tests that catch the
  turn cycles without the bars and bars that are not forgotten (both changes tried: the tests fail); the last leg's bar
  recorded.
- Codex on the code, r2 (21d814552), no P1, four P2, all taken: a leg creeping on under the permit is not standing (`HeldStand`
  reads the encoders' path, not the speed); a leg whose own 30 s ran out on the same tick counts as a try; tests for the
  backing leg, the opening between two holds and the last of the four searches (each of its mutations tried: all fail).
