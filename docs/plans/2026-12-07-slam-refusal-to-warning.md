# Refusal bundle 1: SLAM quality and reconnect -- warn and continue, wait, retry (2026-12-07)

Owner: real-survey-map session (SLAM area), handed over from the transport pipeline by the lead on 2026-12-07.
Sources: the pipeline's refusal table (main 4843e700, 2026-12-05) and the confirmed decisions of 2026-12-05 (lead,
Codex-checked). User principle (2026-12-05): short of a criterion, try to the end; only the protections that stop the
truck stay. A warning is one screen line plus one record row, with no new confirmation step.

Lead decision for this bundle (2026-12-05, "A 조건"): SLAM lost / warming_up / hold_too_long / not_localized become a
warning **only when there is a valid substitute pose (a declared pose plus continuous odometry) and obstacle evidence
in the same frame**; `slam:stale`'s latch becomes a wait; a SLAM socket `source_fatal` reconnects; `seed_moved` stays a
refusal and is retried.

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

## 2. Design (v2, after Codex plan round 1)

Round 1 showed that the decision's condition -- an accepted substitute pose plus continuous odometry plus obstacle
evidence in the same frame -- holds in fewer places than the table assumed, and that a branch-wide SLAM waiver would
also waive freshness and hold ownership. v2 waives **single causes** only, keeps every limit finite, and leaves alone
the cases where the condition cannot hold.

### 2.1 Causes that stay as they are (the condition cannot hold)

- `slam:mode_warming_up` and `prepare:known:slam_not_tracking` inside a relocalization generation: the tracker replaces
  `applied` with each processed reply while warming up (`slam_pose.py:249`), so the control pose follows replies nobody
  accepted; the core's relocalization lock blocks AUTO anyway (`core.py:7384`) and `release_gate` holds the follower.
  There is no accepted substitute pose, so the decision's condition is never met. Unchanged; the console already says
  a declaration or confirmation is needed.
- `slam:mode_lost`: nothing produces it on the real path. Unchanged.
- `known_pallet_refusal` under a hold, and `slam:mode_holding` at submit: a new mission inside an old hold is not in the
  decision. Unchanged (tests pin that neither `manual_only` nor the known-pallet path opens a mission under an old hold).

### 2.2 `not_localized`: a decision for the lead, not implemented here

The declared start installs a synthetic correction with no processed-reply freshness, the source stops feeding the
instance after `not_localized` (`real_slam_source.py:598`), and the ARM write needs a fresh processed reply whatever is
bypassed (lead #623 decision 1, `real_loop.py:5405`). So a `not_localized` session cannot start motion today, with or
without the operator's slam bypass, and a warning alone would change nothing. Driving on the declared pose plus
odometry for the whole session (no SLAM correction at all; the layer still places obstacles in the odometry frame;
map-fixed targets carry the odometry drift) needs #623 decision 1 lifted for that case. That is put to the lead as a
separate decision; this bundle adds only the warning line and leaves `manual_only` as it is.

### 2.3 `hold_too_long`: the runtime hold decision waived up to a finite extension

- Waived: the drive-stage readiness `slam:hold_too_long` and the gate's continuation latch on it, nothing else.
- Kept: the hold's ownership (`hold_not_this_missions`), freshness (`slam:stale`), the B/C recognition write checks and
  C's pre-insert transition check (they enforce the nominal limit even under the operator's bypass), the extract
  allowance (PR-a 5) as it is, every physical check (P5b, pocket contact, the layer).
- Condition, every tick and again at each DRIVE write: the hold is this mission's; odometry continuous with `odom_gen`
  equal to its value at the hold's start; the snapshot check unbypassed passes (fresh scan, installed correction equal
  to the applied one -- under a hold the applied correction does not move, so the layer and the control pose share
  it); and the hold's travel at most **E = 2 x `hold_limit_now()`** (finite, 3.0 m nominal). Past E the old latch.
- The tracker's own raise reads E while the waiver holds (`tracker.hold_limit_m` is set each tick from the loop,
  `real_run.py:1717`); `hold_limit_now()` itself stays the nominal value for planning, the records and the B/C checks.
- Re-registration: the mission's end with outputs closed still finds travel over the nominal limit and opens
  `require_relocalization("hold_too_long")` as today (`real_loop.py:4262`), and a deferred release still refuses to
  apply the received correction (`real_loop.py:4378`); the waiver never releases the hold.
- Error bound: the extension doubles the dead-reckoning exposure of in-hold odometry geometry (the frozen pallet
  rectangle, C's `face_odom`); it is accepted as the decision's degraded accuracy, at 0.06 m/s, with the warning
  carrying the travel. Recorded as a residual risk.
- Warning: `slam_hold_extended` once at the start (travel, nominal limit, E), `slam_hold_extended_end:<why>`.
- Speed: 0.06 m/s cap while the waiver holds (as the slam bypass), under any lower existing limit.

### 2.4 `slam:stale` mid-drive becomes a stop-only wait

- Stage drive, permit armed, a mission active, SLAM not bypassed, the newest processed reply older than 0.5 s: the tick
  takes a **stop-only path** decided after receive and odometry and **before** the pose-dependent control step: no
  `slam_rear` read, no pose history, depth feed, layer tick with a pose, or release handling on that tick; the wait
  frame (wheels 0, lift held) is written; STOP, DISARM, the watchdogs and every independent alarm run as usual.
  A refused continuation keeps the link-reset protection.
- Executor-owned deadline `SLAM_STALE_WAIT_S` (proposed 5 s, from the first stale tick): past it the old latch
  (`slam:stale`), and on the real path it is also a link failure for 2.6.
- The ARM-time check `arm_slam_stale` stays a latch: making the ARM a wait needs a permit transition (today every
  `arm_wait:*` latches and the host's arming exchange can expire). The operator's re-ARM is the retry; the console line
  names the cause. Submit-stage stale stays a refusal.

### 2.5 `seed_moved`: refusal kept, retried only on the same placement

The void stays. A retry re-issues the declaration only when all hold: the source is quiescent (the void seen, no seed
in flight); the truck is still again and its odometry is within the seed's still tolerance of the declaration's own
snapshot (the same physical placement -- `_declare_apply` computes the taped-start correction from the odometry now,
so a retry from elsewhere would put the taped pose in the wrong place); the same lease and control generation, no
DISARM taken, permit OFF/LATCHED, the generation unchanged. It is scheduled by whichever comes last of the void and the
stillness, and covers the loop's own `relocalize_moved` refusal arriving before the source's void (either order). At
most 3 per generation (`relocalize_retry:seed_moved n/3`); otherwise the operator places and declares as today.

### 2.6 SLAM link failure: the run survives, the bridge is replaced at a stop

- Typed causes. **Link** (replace): EOF / the bridge closed the connection, a socket I/O error, a frame not written
  whole, the executor's stale deadline (2.4). **Integrity** (fatal as today): oversized or malformed inbound frames
  (labelled `link:` by `RealSlamLink`), every `protocol:*`, `slam_laser_unchecked`, `bridge fault` / `bridge failed
  scan`, the local illegal-seed-state fatal, `start_check_generation_changed`, the HIL-check refusals. A missing end
  state or void is link only because the replacement always retires the old bridge and transaction first.
- Stop first: a link failure takes the stop path (DISARM, permit LATCHED, the active mission ended `slam_link_lost`,
  or the field recovery as for any stop with the forks engaged), not the emergency branch's run end.
- Replacement off the 20 ms loop: a worker retires the old launch (`real_slam_launch.close`), starts a new one (fresh
  socket path, its own record, the host lock), connects and builds a new `RealSlamSource`. The loop swaps every
  producer at one tick boundary -- reply polling, scan offers (`slam_feed`), relocalize/seed calls, the odometry
  listener, the closers -- aligns the new source with a new loop epoch before accepting its replies, and opens
  `require_relocalization("slam_reconnect")`.
- Recovery is the existing one: the operator brings the truck to the taped start (teleop) and declares or confirms.
  In-place recovery mid-transport is out of scope.
- At most 3 replacements per run, each within `RECONNECT_WAIT_S` (proposed 60 s, kept apart from the proof that
  localization is ready, which is the generation's own); past either, the run ends as today.
- Needs the run to own the launcher (open point 5, Codex: the run owns it): wiring in `tools/real_autonomy.py` with the
  pipeline after PR-c2.

## 3. PRs

| PR | Contents | Gates |
|---|---|---|
| 1a | 2.3 hold extension, 2.4 stop-only stale wait, 2.5 seed_moved retry, 2.2 warning line | replay gate + operating HIL + changed files on ws1 + full pytest once |
| 1b | 2.6 link replacement (typed causes, stop path, worker, swap, generation) with the pipeline's run-owned launcher | same + a HIL case with the bridge killed mid-run |

Tests first: hold extension with each condition failing, past E, B/C checks unchanged, re-registration at the end; stale
at the first byte, while arming, on a half-written moving frame, past the deadline; three seed_moved retries, a retry
refused after a move, both orders; link vs integrity causes, swap of every producer, a fourth failure fatal.

## 4. Open points for review

1. E = 2 x nominal as the hold extension (finite), at 0.06 m/s.
2. `SLAM_STALE_WAIT_S` = 5 s, then the latch and a link failure.
3. `arm_slam_stale` kept as a latch (re-ARM is the retry).
4. `not_localized` left to the lead (2.2).
5. The link replacement ends the mission and recovers at the taped start.

## 5. Self-review

- Codex plan round 1 (request changes, 6 P1, 2+ P2): A did not bind the correction in use (warming_up applies
  unaccepted replies) -> 2.1 leaves warming_up alone; frame match does not bound dead reckoning -> 2.3 finite E with a
  residual-risk note; a branch-wide waiver also waived freshness and ownership -> single-cause waivers; `inf` broke
  B/C checks and re-registration -> `hold_limit_now()` stays nominal; `closed=True` hid faults -> 2.4 stop-only path
  before the pose read; reconnect lacked a stopped lifecycle and a full source swap -> 2.6; P2 typed causes and an
  executor-owned stale deadline -> 2.6 / 2.4; seed retry only on the same placement -> 2.5; `not_localized`
  unreachable under the ARM rule -> 2.2 (lead decision).
