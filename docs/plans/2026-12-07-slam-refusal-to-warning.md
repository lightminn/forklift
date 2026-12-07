# Refusal bundle 1: SLAM quality and reconnect -- warn and continue, wait, retry (2026-12-07)

Owner: real-survey-map session (SLAM area), handed over from the transport pipeline by the lead on 2026-12-07.
Sources: the pipeline's refusal table (main 4843e700, 2026-12-05) and the confirmed decisions of 2026-12-05 (lead,
Codex-checked). User principle (2026-12-05): short of a criterion, try to the end; only the protections that stop the
truck stay. A warning is one screen line plus one record row, with no new confirmation step.

Lead decision for this bundle (2026-12-05, "A 조건"): SLAM lost / warming_up / hold_too_long / not_localized become a
warning only with a valid substitute pose and obstacle evidence in the same frame; `slam:stale`'s latch becomes a wait;
a SLAM socket failure is handled; `seed_moved` stays a refusal and is retried. Refined by the lead on 2026-12-07 after
Codex plan rounds 1-3 (section 5): no hold extension, `not_localized` and the ARM freshness latch kept, a stale wait of
at most 5 s while driving, a link failure ends the run (the next run brings a new bridge), `seed_moved` retried by the
operator's new declaration. What remains is warnings, one wait and a classified end.

Code read on main 34fbe2a2. Order with the pipeline (agreed 2026-12-07): the pipeline's PR-c2 merges first; code for
this bundle starts on top of it. PR-c2 touches `RealLoop.cycle`, `_end_still`, `_feed_depth`, `start_warnings`,
`transport_mode` and `tools/real_autonomy.py`'s session and cleanup; it does not touch the SLAM branch, `real_slam_source`
or the core.

## 1. What the code does today

| Point | Where | Today |
|---|---|---|
| readiness `slam:mode_<m>` | `live/real_autonomy.py` `auto_ready_refusal` | submit needs `tracking`, drive `tracking`/`holding`; else a latch |
| readiness `slam:stale` | same | newest pose-computing reply older than 0.5 s: a latch (it does not start with `wait:`) |
| readiness `slam:hold_too_long` | same; `real_loop` `_ready`, `_control_and_output`, end-release, gate continuation | hold travel over `hold_limit_now()` (1.5 m): latch, `require_relocalization("hold_too_long")` when outputs are closed or a release is deferred; a C mission ends `hold_expired_before_insert` |
| tracker's own stale / hold raise | `localization/slam_pose.py` `SlamTracker.map_from_base` | `LocalizationStale` (age, or hold travel over its limit) unless `closed=True`; in `slam_rear` it is an exception -> the emergency branch |
| ARM freshness | `real_loop` gate, `arm_slam_stale` | an alarm (latch) at the ARM write, whatever is bypassed (lead #623 decision 1) |
| seed `not_localized` | `real_loop._close_generation` -> `manual_only` | the session's starts are blocked to its end unless the operator turns on the slam bypass |
| known-pallet start | `mission/core.py` `known_pallet_refusal` | `slam_not_tracking` (a hold included) -> `prepare:known:slam_not_tracking` |
| seed void `seed_moved` | `real_slam_source._input_broken` -> `real_loop` attempt | the declaration ends `relocalize_voided:seed:seed_moved`; the operator declares again |
| SLAM link failure | `real_slam_source._fatal` -> `_SlamGuard` mark -> `fatal_source` | the emergency branch, the run ends |

Facts that shape the design:

- The real path has **no `lost` mode**: the run's `SlamView.mode` is the tracker's (`warming_up`, `tracking`,
  `holding`). A lost SLAM shows as stale replies or a source fatal. `slam:mode_lost` is kept in the rule for a source
  that reports it, but nothing produces it today.
- `warming_up` occurs at the session start (before the bridge's 7th start scan) and inside a relocalization
  generation (until a confirmation or declaration closes it).
- The bridge (`ros2/.../real_slam_bridge.py`) serves **one connection** and ends when it closes; the launcher
  (`live/real_slam_launch.py`, `tools/real_slam_bridge.py`) starts one bridge per run. A reconnect therefore needs a
  new bridge, not only a new socket.
- The operator's slam bypass already does what a warned SLAM fallback needs: readiness skips the SLAM branch, the
  `manual_only` latch stops blocking, the speed cap is 0.06 m/s (`DECLARED_SPEED_MPS`).

## 2. Design (v5)

Round 1 showed that the decision's condition -- an accepted substitute pose plus continuous odometry plus obstacle
evidence in the same frame -- holds in fewer places than the table assumed, and that a branch-wide SLAM waiver would
also waive freshness and hold ownership. v2 waives **single causes** only, keeps every limit finite, and leaves alone
the cases where the condition cannot hold.

### 2.1 Causes that stay as they are

- `slam:mode_warming_up` and `prepare:known:slam_not_tracking` inside a relocalization generation: warm-up may keep a
  previously accepted correction for a while, but the tracker replaces `applied` with each processed reply while warming
  up (`slam_pose.py:249`), so there is no enduring binding of the control pose to an accepted correction; the open
  generation blocks AUTO independently (`real_auto_refusal`) and the follower's warm-up gate holds it (`core.py:7384`).
  Unchanged; the console already says a declaration or confirmation is needed.
- `slam:mode_lost`: nothing produces it on the real path. Unchanged.
- Scope exclusions: `known_pallet_refusal` under a hold and `slam:mode_holding` at submit (a new mission inside an old
  hold is not in the decision). Unchanged; tests pin that neither `manual_only` nor the known-pallet path opens a
  mission under an old hold.

### 2.2 `not_localized`: kept, with a warning line (lead decision 2026-12-07 ③)

For that instance and epoch the declared start installs a synthetic correction with no processed-reply freshness,
the source stops feeding the instance after `not_localized` (`real_slam_source.py:598`), and the ARM write needs a
fresh processed reply whatever is bypassed (lead #623 decision 1, `real_loop.py:5405`). The lead keeps `manual_only`
and #623 decision 1. `_close_generation` sets the latch after closing the generation, so a further declaration in the
same session is `no_relocalization` and the latch stays for the session: the warning line (`slam_not_localized`, with
the seed id and attempt) carries the console's existing hint -- end the session, place the truck and start again --
not "declare again".

### 2.3 `hold_too_long`: latch kept, warning row added (lead decision ①)

No extension: the frozen pallet rectangle and C's `face_odom` rest on in-hold odometry with no measured error bound,
which is the physical-collision side; the extract allowance (PR-a 5) already covers the normal cycle. The latch, the
re-registration and C's in-place retry stay exactly as they are. Added: one warning (screen line and record row) per
hold key, written on **every** expiry path before its stop or generation change -- the readiness `slam:hold_too_long`,
the pose read's `LocalizationStale ... while holding` (`slam_rear`), the closed-output check that opens the generation,
the deferred-release check, the B/C write and recognition-identity checks (`rec_write:hold_expired`), C's
`c_transition_check()` and the collection's `_release_allowed()` -- each writing `_c_hold_mark()` first where it applies, the value rows keeping the limit actually used and the allowance as
saved before a stop callback discarded it, deduplicated by the hold key (not the mission id,
so the collection keeps it to one row per hold), with the hold key, travel, the limit in force and the extract allowance as it was
before the stop decision discards it.

### 2.4 `slam:stale` while driving: a wheels-zero wait of at most 5 s on the existing wait path (lead decision ④)

v3's separate stop-only path is dropped (round 3: a stop-only layer request could later be installed as a driving
result under the same key, and a wait first met at the write boundary had no defined start). v4 uses the existing wait
path with the pose the stopped truck really has.

- Eligible: stage drive, permit `READY` or `DRIVING`, a mission active, SLAM not bypassed, the tracker past warm-up with
  a correction, a processed reply seen in this epoch, the newest older than 0.5 s, and the wait's absolute deadline not
  passed. Not eligible -> the `slam:stale` latch as today (a missing processed reply in the epoch included).
- Pose while waiting: only that tracker call gets `closed=True` (the loop's `outputs_closed` is not changed, so the
  extract allowance is not discarded); with eligibility it suppresses only the age -- a correction exists, so no raw
  odometry is returned -- and the loop compares the travel that call charged with `hold_limit_now()` itself (over it:
  the `_c_hold_mark()` first where C's in-place retry needs it, then the `hold_too_long` latch). The pose (last applied
  correction + continuous odometry) feeds this tick's layer requests and the obstacle side only.
- Mission frozen while waiting: the tracker block (`follow`, cusp/stall, `command`, `arrive`) is skipped as it is for
  a plan wait, so no new hold is opened on a stale correction, no arrival, segment advance or phase change is decided,
  and the path tracker's state is untouched; output is the wait frame (wheels 0, lift held). At the wait's end the next
  tick runs the block with a fresh correction.
- Plans while waiting: `job_hold` gets an `adopt` argument (default true); the wait passes false, so its watches
  (moving during planning, the grid, withdraw and stop-replan deadlines) still run but no plan is submitted (no
  `_grid_try()` on this tick's `rear`) and an arrived answer is neither adopted nor dropped; at the wait's end the existing adoption path judges it, and an answer from another correction generation is
  dropped and asked again (the planning phase's rule, `real_loop.py:4414`, applied here too). Holds are not released
  while waiting: the open wait is passed to `core.release_gate()` too (deferred end release, in-mission scheduled
  release, stop-replan release), which then releases nothing while the release watchdog and the travel expiry keep
  running; `_release_allowed()` refuses as well.
- Ending the wait: a processed reply of this epoch that passes the source's filter and that the tracker took into
  `received` (under a hold `received` moves while `applied` stays), with the host's receipt instant before the
  deadline -- not `_fresh_ns`, which is the first beam's evidence time.
- Readiness returns `wait:slam_stale` (a wait: the existing wait frame, wheels 0, lift held, no latch). Independent
  latches rank ahead of it: the SLAM branch checks hold ownership and travel before freshness, and the snapshot's latch
  reasons come before the wait.
- The wait's start is recorded wherever the stale state is first met -- the tick's readiness, `_send_refusal` or the
  write-boundary judgement in `_transmit` (its observed instant `ns0`, not the frame's judged future instant `ns`) --
  as one absolute deadline (first stale instant + 5 s), checked at every tick head whether or not a frame is sent.
  The timer belongs to the mission id and the SLAM epoch it started in: a mission end, leaving `READY`/`DRIVING`
  (STOP, DISARM, an independent latch) or an epoch change discards it, so it can only end a run whose wait is still
  open. Only a processed
  reply received and adopted before that deadline ends the wait; a reply arriving after it does not undo the latch.
- Past the deadline: the wait stays an output-closed wait (nothing that moves is sent; it does not fall back to the
  plain `slam:stale` path, whose `slam_rear()` raises before charging travel). The tick first does the travel read
  (`closed=True`) and its hold check (`_c_hold_mark()`, `hold_too_long`); the terminal cause is decided after the tick has judged a
  STOP or DISARM already received, an authority loss and the independent latches (any of them ends the wait first and
  discards the timer), and only then the loop sets `fatal_source = "slam_stale_timeout"` once (first cause wins, so a
  later `link_stuck` does not replace it) and the run ends as a link failure (2.6); the emergency branch stops the permit and the
  mission. `stop_reason()` keeps its order (signal, device loss, revocation, model exit before `source_fatal:`), so
  the classified SLAM cause is carried separately: the loop's `slam_end` (cause, class, line) is written into the final
  record (PR-c2's `real_final`) whatever end reason won.
- A moving frame half written when the wait begins: its continuation is refused and the link reset kept.
- PR-c2's ordering in `cycle` is untouched (no early return, no skipped step).
- ARM: `arm_slam_stale` stays a latch; the retry is the operator's re-ARM (`rearm`: STOPPED -> PAUSED, the latch
  cleared; if the latch ended the adopted mission, the start is confirmed and submitted again). Written on the console
  line.

### 2.5 `seed_moved`: refusal kept, the operator's new declaration is the retry (lead decision 2026-12-07)

The void stays. Two lines, one record row each:

- `seed_moved` (the source's void): "the truck moved, the declaration is void: stop, check it is on the taped start,
  declare again" -- the declaration matches the odometry of that instant to the taped pose, so the place is re-checked.
- `relocalize_moved` (the loop's stand interval changed, which a stale STATE or lost stand evidence also causes): "the
  stand check was interrupted, the declaration is void: check the truck stands on the taped start, declare again".

No automatic re-issue (a safe one would have to carry the first attempt's still snapshot into the source's seed watch);
the operator's next declaration is the retry, possible once the previous seed has reached an end state (a void
decided locally when nothing was sent, or the bridge's reply); the existing `seed_in_progress` guard covers both.

### 2.6 SLAM link failure: the run ends cleanly, the next run brings a new bridge (lead decision 2026-12-07)

The operating loop sends only AUTO output to the MCU (`teleop_direct=False`, `real_run.py:333`; `drive=None` to the
arbiter, `real_loop.py:4910`); teleop is a separate tool that takes the device. Keeping the run alive to teleop the
truck back would need a teleop path inside the operating loop. The lead chose the simple form: on a SLAM link failure
the run ends as today (the emergency branch: stop, record, the socket closed by the run's closers, after which the
one-session bridge ends by itself and its launcher cleans it up), and the end carries a classified reason and one
screen line:

| Cause (from the source's fatal text) | End reason | Screen line |
|---|---|---|
| the bridge closed the connection, a socket I/O error, a frame not written whole, no reply within `REPLY_WAIT_S`, no end state within `SEED_WAIT_S`, a cancel not sent, no void after a cancel | `slam_link_lost:<cause>` | "SLAM 연결 끊김 -- 원격조종으로 시작점에 옮긴 뒤 자율을 다시 시작" |
| `slam_stale_timeout` (2.4) | `slam_stale_timeout` | the same line |
| oversized or malformed inbound frames, a receive-buffer overrun, a frame written over another, every `protocol:*`, `slam_laser_unchecked`, `bridge fault`, `bridge failed scan`, the illegal-seed-state fatal, `start_check_generation_changed`, the HIL-check refusals | `slam_integrity:<cause>` | "SLAM 브리지 오류 -- 기록을 확인한 뒤 다시 시작" |

Both classes end the run; the class only chooses the line and the record field. Classification reads the original
exception (`SlamSourceFatal` and its text, followed through a scan-side wrapper's cause), not the wrapped string; an
unclassified SLAM exception gets "SLAM 오류 -- 기록을 확인한 뒤 다시 시작"; a LiDAR error keeps its existing reason.
The teleop line is shown only with evidence the runner passes into the final record: the device released
(`claim_released`, PR-c2), the MCU's DISARM confirmed at the end, and no field recovery open: `core.field_recovery is None`, this claim's insert record absent or `closed`, no
restored open recovery record, and `cargo.safety_fields()` with `fork_in_pocket.value` and `load.loaded` both
explicitly `False` (`relation` alone is `free` before the operator confirms the forks are out). Missing any of them, the line is the recovery one ("포크 상태 확인 --
기록의 복구 절차를 따른 뒤 다시 시작"). The source checks deadlines before it
dispatches decoded frames, so an integrity fault in the same poll as a timeout can be labelled as the timeout; since
the outcome is the same, this is accepted and noted rather than reordered.

## 3. PR

One PR: 2.2 and 2.3 warning rows, 2.4 stale wait, 2.5 warning line, 2.6 classified end reason and line. Gates:
replay gate (the loop and the readiness are runner-adjacent) + operating HIL + changed files on ws1 + the full pytest
once. Tests first: each warning row (every hold expiry path once per key); stale wait eligibility (READY/DRIVING only,
no reply in the epoch -> latch), wheels-zero wait frame, ranking behind independent latches, deadline from the first
meeting at readiness / `_send_refusal` / `_transmit`, a reply after the deadline not undoing the latch, hold travel
charged while waiting, a half-written moving frame refused; the classification table; the seed_moved line in both
orders.

## 4. Open points for review

1. `SLAM_STALE_WAIT_S` = 5 s (lead).
2. Whether the closed-output pose read is valid for the stale wait given the eligibility (a correction exists, hold
   travel checked by the loop).

## 5. Self-review

- Codex plan round 1 (request changes, 6 P1, 2+ P2): A did not bind the correction in use (warming_up applies
  unaccepted replies) -> 2.1 leaves warming_up alone; frame match does not bound dead reckoning -> 2.3 finite E with a
  residual-risk note; a branch-wide waiver also waived freshness and ownership -> single-cause waivers; `inf` broke
  B/C checks and re-registration -> `hold_limit_now()` stays nominal; `closed=True` hid faults -> 2.4 stop-only path
  before the pose read; reconnect lacked a stopped lifecycle and a full source swap -> 2.6; P2 typed causes and an
  executor-owned stale deadline -> 2.6 / 2.4; seed retry only on the same placement -> 2.5; `not_localized`
  unreachable under the ARM rule -> 2.2 (lead decision).
- Codex plan round 2 (request changes, 5 P1, 4 P2): a finite E has no safety basis; active-mission releases could free
  an extended hold; hold travel must be charged and judged before the pose read and at each write; the stop-only path
  needs explicit dispatch (`_wait_frame` + `_transmit`) and layer servicing; the reconnect generation's lock blocks the
  teleop needed to reach the tape. P2: ARM retry semantics, seed retry keyed to one placement and verdict, the full
  typed-cause table and worker handoff, PR-c2 ordering.
- Lead decisions 2026-12-07 on the four points raised from round 2: ① no hold extension, latch kept, a warning line
  (the frozen rectangle on unbounded odometry is the collision side); ② teleop allowed under the `slam_reconnect`
  generation only, after a confirmed DISARM and settled motion, AUTO inhibited, the mission ended, the run kept, the
  operator declaring at the taped start; ③ `not_localized` kept with a warning line, #623 decision 1 not lifted;
  ④ ARM freshness latch kept (re-ARM is the retry), a stale wait while driving of at most 5 s, then the latch and a
  replacement cause. Codex's position on ① (no basis for E) and the lead's decision agree; on ②-④ Codex asked for a
  decision or a defined sequence, which these supply. v3 (sections 2.2-2.6) carries all of it.
- Codex plan round 3 (new thread, request changes, 6 P1, 4 P2): the teleop exception could not move the truck inside
  the operating loop (AUTO output only) and the parked new source could not be woken through the existing guards ->
  lead decision: a link failure ends the run, the next run launches a new bridge (2.6); deadline-first polling can mask
  an integrity fault -> accepted as a labelling limit, both classes end the run; a stop-only layer request could be
  installed as a driving result -> v4 drops the stop-only path and waits on the existing path with the real standing
  pose (2.4); the wait's start and deadline at the write boundary -> one absolute deadline from the first meeting
  (2.4); a retry tolerance that moves with each attempt -> lead decision: no automatic retry, a warning line (2.5);
  P2: the `not_localized` hint must say restart the session (2.2); the hold warning on every expiry path (2.3); the
  scan intake keeping a SLAM exception and the hold released before collection belonged to the dropped replacement.
- Codex plan round 4 (request changes, 3 P1, 4 P2): mission judgements on the waiting pose -> argued: it is the
  hold's own construction (last correction + continuous odometry) for a truck commanded to stand; plan adoption and
  hold release are held until the wait ends (2.4); the stale timeout must end the run -> `fatal_source` set once,
  read by `stop_reason()` and carried to `real_final` (2.4); the teleop line must respect the device and fork state ->
  shown only with `claim_released` and no open recovery (2.6); P2: `closed=True` on the tracker call only, the wait's
  end proven by receipt not `_fresh_ns`, `ns0` at the write boundary (2.4); more hold expiry points and a per-hold key
  (2.3); `relocalize_moved` is an interrupted stand, not a proven move (2.5); classification from the original
  exception (2.6).
- Codex plan round 5 (request changes, 1 P1, 4 P2): a stale tick could open a new hold on an old correction and
  arrival/segment state could advance -> the tracker block is skipped while waiting (mission frozen, wait frame only,
  2.4); the timer bound to mission and epoch (2.4); plan adoption held inside `job_hold` with its watches running
  (2.4); `_c_hold_mark` before the new travel latch and the saved allowance in the value row (2.3/2.4); the SLAM cause
  carried apart from `stop_reason()`'s order, the teleop line only with released device, confirmed DISARM and no open
  recovery (2.4/2.6).
- Codex plan round 6 (request changes, 1 P1, 3 P2, 1 P3): `release_gate()` could release a hold during the
  wait -> the open wait passed to it, releases refused, watchdog and travel kept (2.4); `adopt=False` also stops plan
  submission (2.4); the timeout's terminal cause decided after STOP/DISARM/authority/latches of the same tick (2.4); a
  closed insert record is not an open recovery (2.6); P3: re-declaration possible after the previous seed's end (2.5).
- Codex plan round 7 (1 P1, 1 P2, 1 P3): an open field recovery without an insert record -> the teleop line also
  needs `core.field_recovery is None` and forks out (2.6); past the deadline the travel read and hold check come
  before the terminal cause, without the raising `slam_rear()` (2.4); P3: re-declaration after an end state, the
  existing `seed_in_progress` guard (2.5).
- Codex plan round 8 (no P1, 1 P2): the forks-out test reads `fork_in_pocket` and `load.loaded` explicitly False, not
  `relation` (2.6).
- Codex plan round 9: no new P1/P2 (converged).
