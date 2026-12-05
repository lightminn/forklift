# Recognition: attempt instead of refusal (PR bundle 3)

Date: 2026-12-05. Owner: 실차-인식. Sources: the user's decision of 2026-12-05 (try the scenario to the end; accuracy or
quality below the bar is a warning and a record, only the stopping protections stay), the refusal table of main
4843e700 (rows A, C), and the lead's narrowed decisions after Codex (2026-12-05). The lead's decisions are: several
candidates are chosen by the operator; a provisional spec does not block observation or registration, but the pick
geometry keeps its measured, conservative check; outside-range and face-direction stay pick gates and are warnings only
in the observation; a moved correction holds the pick only when the candidate's identity changes or an opening is
blocked; B/C open only after the recognition wiring (PR #758, the feed). ⑩b-2 and ⑩b-3 follow this principle.

## 1. What changes

Scope (Codex round 3): **B observation and B registration only.** No drive path exists yet. C's fallback and every
insertion gate go to ⑩b-3 with the rules in "Handed on" below; `c_decide`, the worker's C branch and C's through
evidence (`opening_not_through`, `b_openings_unverified`) are not changed here.

| Today (10b-1, ⑩a) | After |
|---|---|
| `range_stage`: no cluster meets the vote share, or every entry is dropped, or an oversize object reaches the range -> `none` / `b_distance_out` / `b_unresolved`, no candidate | **Strict pass:** first and unchanged; its `confirmed_shape` and the scorers' shape evidence stay exactly as today (Codex round 3 P2-6). **Low-confidence pass:** runs only if the strict pass gives nothing. It takes every entry with a finite pose (all identities, inside or outside the range, any distance) and clusters them by the same position / yaw bounds. One vote per frame per cluster: of a frame's entries in one cluster, the one with the fewest reasons is kept, a `confirmed_shape` one first. A cluster with confirmed votes takes its pose from those votes alone (Codex round 2 P2-1). **Shape evidence:** an entry whose only reason is `spec_provisional` counts as shape evidence here, flagged `spec_provisional`. **Ranking:** ① shape evidence, ② pallet-centre distance to the range centre, ③ votes, ④ a stable order. **Output:** status `low_confidence`. Each cluster carries `flags`, the union of its entries' missed accuracy rules (`unconfirmed`, `opening_unobserved`, `distance`, `vote_short`, `frames_short`, `spec_provisional`), and per-vote counts of `outside_recognition_range` / `face_direction` for the record. The range and face gates are judged on the cluster's representative pose under the current correction, not on single votes (Codex round 4 P2-3). **Fit failures:** a read whose fit fails (`fit.ok` false, `deck_scale` included) or has no finite pose is counted per reason where the reader sees it, and never votes for a pose or becomes a candidate. One that still has a finite face pose and depth evidence (e.g. `deck_span_long`) is kept as an evidence-only entry for the blocked check below (Codex round 6 P1-2). Objects the proposer skips without a reason stay uncounted, as today (Codex round 5 P2-4). `oversize` objects are counted and recorded with their outline, never made into candidates. `none` only when no frame has any entry. **Members:** a candidate's members are every entry its clustering took in, before the per-frame dedup and the confirmed-only pose. Every other entry, evidence-only ones included, within the position / yaw bounds of any member counts as a member too. Members serve the blocked check only. **Blocked evidence, both passes (Codex round 4 P1-1, round 5 P1):** a candidate with any member whose registration blockage (below) is set is flagged `opening_blocked` with the count, in the strict pass as well. The check is bound to the members, not to a search around the representative pose. The blocked returns' positions are handed to ⑩b-3 together with their odom transform in `moved()`; this bundle stores only the flag and the count. |
| `several` -> every candidate `candidate_not_registrable` | **Ranking:** clusters are ranked by pallet-centre distance to the range centre under the commit's correction. **Operator choice:** the registrable row ranked first is `suggested` and highlighted, never registered by itself. A non-registrable row is never suggested, even when it ranks first, and with no registrable row nothing is highlighted (Codex round 4 P3); the operator presses the row they mean, and the request names the `candidate_id` shown. **Not registrable:** a row flagged `outside_recognition_range`, `face_direction` or `opening_blocked` is shown and recorded, but its press is refused (the pick gates). The rank and highlight mean the same thing in both passes: the order of the registrable rows (Codex round 3 P3). |
| The cluster yaw median is taken relative to the range yaw: votes at +179 deg and -179 deg give 0 deg | The median is taken relative to the cluster's first vote, then carried back (Codex round 1 P2-2). |
| `frames_short`: fewer than N frames by the deadline -> nothing | **At the deadline:** the collector makes one ring call over the fixed span from the request to the deadline. A new `FrameRing.window(..., n, min_n=1)` picks the longest consecutive run up to `n` (the latest among equals) and its token under one lock and one queue drain (Codex round 3 P2-1, round 4 P2-1, round 5 P2-3). A full window found at the deadline is a normal result. **Frozen counts:** `wanted` and `got` are frozen on the observation. `got` is the denominator of the observation's own judgement; afterwards the frozen result is only projected, never re-voted, and keeps `frames_short` (Codex round 2 P2-2, round 7 P3). **Output:** the candidates are `low_confidence` with flag `frames_short`. No valid frame: `frames_short` as today. A token lost after the window: `camera_changed` as today, kept apart from `frames_short`. |
| `judge_evidence`: if/elif; an unobserved pocket returns `opening_unobserved` and hides a blocked other pocket | **`judge_evidence` unchanged:** its reasons, the strict pass, `confirmed_shape` and the scorers stay exactly as today (Codex round 5 P2-2, round 6 P2-2). **A separate registration blockage** is computed from the same evidence for every read with evidence, independently of any unobserved reason (Codex round 2 P1-1, round 6 P1-1). The dense-cluster rule (`lane_blocked_cluster` returns in one 2 x 2 cm block of a lane) applies in every opening, however few rays it returned. The share rules apply only with enough samples: the opening share where that opening has `opening_min_pixels` rays, the lane share in bins with `lane_bin_min_px` rays (Codex round 4 P2-4, round 6 P2-2). So one stray return cannot refuse a registration, and a real dense blockage is never hidden by a dropout elsewhere. |
| `commit_check`: `correction_moved` (drift over 10 mm / 0.5 deg) and `range_changed` (the re-run under the commit's correction gives another conclusion) drop the result | **Identity:** a candidate's identity is its member set from the observation's own judgement, frozen with it. A correction is a rigid map transform: it cannot change which odom entries cluster together, so nothing is re-clustered (Codex round 3 P2-2, round 4 P2-2, round 5 P2-1). The identity changes only with a new observation, which is the kept refusal `observed_again`. Freezing points the operator's press at the candidate of that observation. It does not follow a pallet that is moved or swapped after the observation: that stays with the site's existing control and with C's link to the B candidate in ⑩b-3 (Codex round 6). **Re-check:** each candidate's pose (`face_odom`, the pose its own pass decided) is frozen with it. At the commit and at every registration check, that same pose is projected with the current correction, and its range / face gates are judged on the projection; the display and the registration use the same projected pose (Codex round 6 P2-1). A lost gate holds only that row, with the gate's reason. **Drift and rank:** drift alone and new ranks are warnings; the candidate ID and its register serial stay. `range_changed` (another conclusion of a full re-run) is no longer computed: a candidate that only now enters the range is found by observing again. |
| Registration and its validity (`currency`, `candidate_why`, `registration_why`): `range_changed`, `outside_recognition_range`, `face_direction` and `correction_moved` refuse or void | **Kept as pick gates, refusing as today:** `outside_recognition_range` and `face_direction` (on the projected frozen pose), and `opening_blocked` (the registration blockage of any member). **Warnings:** drift (`correction_moved`), `spec_provisional`, `opening_unobserved`, `frames_short` and the low-confidence flags are warnings on the candidate row and the registration (`warnings: [...]`); the registration stays valid and confirmable. |
| The loop's `approved = not operating`: an operating run observes only, and `recognition_cases_approved()` (always False) is never read on that path | **B registration:** the loop takes `approved` from the recognition `Setup` being given, so a run whose feed is on (#758) registers B; a run without the feed has no recognition path at all (Codex round 3 P2-3). **Warning:** `evidence_pending` (10b-4's evidence not yet in) is shown in the status and the run log. `recognition_cases_approved()` stays False: it gates the later B/C missions, whose submit is refused as `recognition_mission_not_ready` until ⑩b-2/3. |

Rejection reasons and warnings travel as separate values everywhere (the commit, the registration, the validity), so
an accuracy warning never lets an integrity refusal or a pick gate through. For example, a drift warning on a tick whose
range revision moved still drops the result as `range_revision_changed`.

Kept as refusals (integrity, not accuracy): `camera_changed`, `stop_changed`, `relocalized`, `mount_changed`,
`range_revision_changed`, `observed_again`, `registration_changed`, `candidate_unknown` / `candidate_expired`,
`candidate_pallet_mismatch`, the lease and field-recovery discards, `cases_bad` (record format). These stay too:

- The pick gates above.
- The submit of a B/C registration stays refused as `recognition_mission_not_ready`: the B approach-only mission and
  the C missions do not exist until ⑩b-2/3.
- `worker_failed`, `stop_ended`, and `frames_short` with no frame: there is no input to try with.

Handed to ⑩b-2 / ⑩b-3 (no drive path exists in this bundle):

- **Pick geometry:** deck depth, entry height and leg spacing keep their measured, conservative check (lead). A
  provisional value there keeps the pick refused as today; observation and registration do not.
- **C fallback:** C relaxes vote and spread shortfalls into warnings only when its candidate links uniquely to the B
  candidate it continues. It holds the pick when two objects compete, whether inside the C window or outside it but
  within the map range (Codex round 3 P1-1). The C result carries its spread, and the fork error budget grows to cover
  it (Codex round 2 P1-3).
- **Through evidence:** B's distance and return-count shortfalls stay warnings up to the approach. The insertion is
  bound to evidence covering both forks' actual travel; a C view that cannot see a board behind the face does not
  stand in for B's through evidence (Codex round 3 P1-3, the 170 mm counter-example of the synthetic design).
- **Blocked and oversize:** a blocked opening or an observed oversize outline inside the forks' or the body's actual
  travel stops the send. Ones outside that travel are recorded (Codex round 3 P1-2).
- **Pose and drift:** the registered pose and the confirmed region stay fixed for one register serial. Each gate
  checks its start, path and confirmed region with the correction of its own moment. Drift alone keeps the
  confirmation; a lost clearance stops the send (Codex round 3 P2-5). The drift goes into ⑩b-3's fork clearance
  instead of the old 10 mm assumption.
- **B clearance:** B's plan adoption and first drive check take the chosen candidate's footprint projected with the
  current correction, beside the taped range's (Codex round 2 P1-2).

## 2. Recording

- **Every result:** `warnings` (list) beside its status in `real_status.recognition.observe`.
- **Every observation end:** one `recognition_observed` event with:
  - `observe_id`, pallet, range revision, frames got / wanted, status;
  - every cluster (pose, votes, flags, rank, suggested, registrable, blocked count);
  - the per-reason counts of the frames' reads, including the ones without a pose and the oversize outlines;
  - the warnings.
- **Every candidate row:**
  - `confidence` (`high` / `low`), `flags`, `warnings`;
  - `suggested`, and `registrable` (false for a pick gate).
- **A registration:** the reply and `real_status.recognition.registration` carry `confidence`, `flags` and `warnings`.
  The loop emits one `recognition_registered` event with:
  - `observe_id`, `register_serial`, stage, candidate and pose;
  - the chosen cluster's rank, votes and per-reason counts (Codex round 2 P2-4);
  - confidence, flags, warnings and the drift values.
- **The console:**
  - each warning shows as text on the row and on the registration line;
  - rows are grouped under their pallet ID, and a non-registrable row shows why;
  - no new check, button or confirmation.

## 3. Tests first

- **`test_bundled_decision`:**
  - strict results and `confirmed_shape` unchanged on the existing scenes and negatives;
  - unconfirmed / outside / face direction / distance / vote short / spec-only -> `low_confidence` with those flags;
  - no entry -> `none`; oversize only -> no candidate, outline counted;
  - several ranked by range-centre distance;
  - a frame's confirmed and unconfirmed entries in one cluster: the confirmed kept;
  - a blocked entry outvoted by confirmed ones still flags the cluster, in the low-confidence pass and when the strict
    vote passes: one confirmed vote at 0 mm, eight at -40 mm and a blocked one at +40 mm (pose at -40 mm, the blocked
    member 80 mm away) is refused at registration;
  - a cluster straddling the range edge: representative pose inside (registrable, the outside votes counted) and
    outside (refused);
  - a failed fit (`deck_scale` included) is only counted, never a candidate; a `deck_span_long` read with a finite
    pose and a dense blockage, through the real `read_frame`, still flags the strict candidate of the other nine frames;
  - nine frames as the denominator.
- **`test_bundled_recognition`:**
  - `judge_evidence` reasons unchanged on the existing scenes and negatives;
  - registration blockage: an unobserved left pocket with a dense blockage in the right one is set;
  - six returns in one opening with four of them in one 2 x 2 cm block is set;
  - both openings well observed but one lane with a dropout, the other lane densely blocked, is set;
  - a lane bin with one of four expected rays, that one blocked (today's `opening_blocked` reason), is not set.
- **`test_recognition_worker`:**
  - `low_confidence` makes candidates with flags;
  - commit_check: drift alone is a warning; members are not re-clustered;
  - a correction that moves one candidate's frozen pose out of the range holds only that row;
  - the pose does not move without a correction (five confirmed votes at 1.995 m, five weaker ones at 2.035 m:
    still 1.995 m);
  - two strict candidates with a weak entry between them keep both IDs through a commit and a registration;
  - new ranks keep the IDs;
  - a nine-frame result projected after a correction change without a re-vote, keeping `frames_short`.
- **Collector with a real `FrameRing`:**
  - the first tick after the deadline takes a full window when the last frame came just before it;
  - two runs of different length (the longest is taken, the latest among equals) in one call;
  - a frame received before the deadline whose copy completes during the call is seen consistently;
  - a new `frame_gen` after a receive gap;
  - the camera lost between the window and the apply: `camera_changed`, not `frames_short`.
- **`test_real_loop_recognition`:**
  - several: registrable by ID, none registered without a press;
  - outside range / face direction / blocked: shown but refused at registration;
  - correction moved kept with a warning; a lost range gate on the projected frozen pose holds;
  - a failed re-observation with warnings: the earlier ID and confirmation still void;
  - an operating run with a `Setup` registers B with `evidence_pending`, and its B/C submit is still refused;
  - the integrity refusals unchanged;
  - the registration event carries the chosen cluster's rank and counts.
- **Assembly:** the operating run through `make_real_sources` / `assemble_run` with the feed: B registers. Without the
  feed: no recognition path.
- **Console (`realrecognition.js`, `realpanel_dom.js`):**
  - warnings, confidence, suggested and registrable in the rows (a row redraws when only its warnings change);
  - rows grouped by pallet;
  - observe texts for the new statuses;
  - the fixed `identity: "confirmed_shape"` replaced by the candidate's real evidence.
- **Mixed scenes:**
  - a wall cluster with more votes than a confirmed pallet just outside the range: the pallet ranks first but is
    neither registrable nor suggested, and with no registrable row nothing is suggested;
  - a ±179 deg cluster;
  - a drift warning with a range-revision change in the same tick: still dropped;
  - an A registration at the same pose and a late B submit: still refused.

## 4. Self-review

- **Codex round 1 (plan):** P1 3, P2 6, P3 1.
  - Taken: the ranking (shape evidence, then tape distance, then votes), tape centre for `several`, the yaw median,
    separate reasons and warnings, `frames_short` with partial frames, the observation event and the serial-linked
    record, the opening scope, the console rows.
  - Handed to ⑩b-2/3: drift into the fork clearance, the chosen footprint in B's clearance, C's blocked opening as a
    stop.
- **Codex round 2:** P1 3, P2 4, P3 1.
  - Taken: independent pocket judgement keeping the blocked position, the C spread on the result, the confirmed vote
    kept in a cluster, the actual frame count as the common denominator, `c_low_confidence` through the worker, the
    chosen cluster's evidence on the registration event, the console grouped by pallet.
  - Handed on: the B footprint under the current correction (⑩b-2), and the C budget growing over the spread (⑩b-3).
  - Narrowed by the lead after this round: C's range / direction misses stay gates, not warnings.
- **Codex round 3 (new thread):** P1 3, P2 6, P3 1.
  - Scope cut to B: C's fallback with a unique B link (P1-1), the through evidence (P1-3) and the per-gate correction
    times (P2-5) are handed to ⑩b-3.
  - Taken: blocked evidence kept at cluster level with positions and oversize outlines recorded (P1-2), the deadline
    window from the ring (P2-1), per-candidate matching (P2-2), B registration from the `Setup` with
    `recognition_cases_approved()` left for the missions (P2-3), pose-less reads counted (P2-4), strict shape evidence
    unchanged (P2-6), the meaning of rank and highlight (P3).
- **Codex round 4:** P1 1, P2 4 (+ round 3 P2-4 partly open), P3 1. All taken:
  - blocked evidence matched to each face over every entry in both passes (P1-1), positions with their odom
    transform handed to ⑩b-3;
  - the deadline query from `wanted`, longest run first, a lost token as `camera_changed` (P2-1);
  - matching over the full cluster set (P2-2);
  - the range and face gates on the representative pose (P2-3);
  - per-opening sample minimums with the dense-cluster rule kept (P2-4);
  - `deck_scale` with a finite pose as a flagged entry (round 3 P2-4; reversed in round 5);
  - `suggested` only on registrable rows (P3).
- **Codex round 5:** P1 1, P2 4, P3 1. Answered by simplifying rather than adding rules:
  - identity is the frozen member set and a correction never re-clusters (P2-1, closing the earlier matching
    findings);
  - blocked evidence bound to the members (P1);
  - `judge_evidence` keeps today's rules and only stops hiding observed openings (P2-2);
  - one ring call for the deadline window (P2-3);
  - fit failures counted, never candidates (P2-4);
  - the event field narrowed to the count (P3).
- **Codex round 6:** P1 2, P2 2. All taken:
  - `judge_evidence` kept whole, with a separate registration blockage (dense always, shares with minimum samples)
    (P1-1, P2-2);
  - failed fits with a finite pose kept as evidence-only members (P1-2);
  - the frozen `face_odom` projected rather than re-estimated (P2-1);
  - the freezing's scope stated (a moved pallet stays with site control and ⑩b-3).
- **The lead's narrowed decisions (2026-12-05):** applied in §1. Operator choice by ID with a suggested row. Pick gates
  kept for outside-range / face-direction. Hold only on an identity change or a blocked opening. Pick geometry
  measured. B registration opened after #758; B/C missions after ⑩b-2/3.
