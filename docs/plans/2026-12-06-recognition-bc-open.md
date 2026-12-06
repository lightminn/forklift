# ⑩b-2/3 — open B, C and C_reverse missions on the real truck (2026-12-06, 21st edition)

## Purpose

Lead assignment 2026-12-06: make B (approach only), C (insert) and C_reverse submittable and attemptable on the real
truck. The recognition feed (#758) and the attempt bundle (#763) are now in.

## Sources

- Design: `docs/design/2026-12-04-real-recognition-bc.md`, 11th edition (sections 4.2–4.5, 5.1–5.3, 9).
- Wiring plan: `docs/plans/2026-12-04-p8b-real-b-wiring.md`, section 2.3.

## Base

This plan maps the design onto main f1503d45 *after* the pipeline's PR-a (`feat/real-transport-pra`), which merges
first.

## Rule applied

User rule 2026-12-05: a nominal or evidence shortfall gives a warning and a record, and the scenario goes on. Only the
stopping protections refuse.

The lead's list of what stays: fork gap, physical judgements, the `c_region` restart and the operator's ID choice.

## Edition 2 changes

Codex round 1 (P1 ×6, P2 ×7, P3 ×2) changed edition 2:
- per-write checks without a P4 claim;
- operator binding independent of bypasses;
- a continuous range hull;
- a C approach grid that keeps the target;
- depth bounds before adoption;
- C opened only together with its physical gates.

## 0. What the code has today (f1503d45)

### Approach-only missions

Nothing plans or ends an approach-only mission:
- `plan_transport` plans every stage and fails as a whole (`pallet_mission.py` 1878–2150).
- `real_option_refusal` needs `mission_stages == S10A_STAGES` and a speed for each (`real_autonomy.py` 508–520).
- `_install_mission_plan` reads `paths["transport"]` unconditionally (`core.py` 4809).
- The real loop ignores `arrive().stop` (`real_loop.py` 2871–2875). It ends missions only through
  `commands.terminate`.
- The planned normal end of an operating mission is `recovery_required / s10_lifted`.

### Start pose

One tape start (`start_rear`, `START_TOL_M` 0.10 m / 5°) is judged at:
- the submit (`_operating_submit_refusal` 2590, before the list, plus `placement_refusal` per pallet 2604);
- the preparation (`not_at_start` 2718);
- the ARM send (3474);
- the first moving DRIVE's first byte and continuations (`_off_start(self._rear_now)`, 3537–3539).

### Case A checks

`_case_a_started` at adoption (`real_run.py` 1339) refuses:
- a missing approach or insert path;
- any reverse;
- a path outside the 0.10 m corridor from `start_rear` to the rear-axle position of the insert end
  (`check_pallet_pose` minus the insert offset; `real_case_a.py` 46–75).

### Docking

- The known-pallet path waits for a D5 first frame (`core.py` 2013–2075).
- The bypass occupancy exemption opens only under `d5_bypassed`.
- The docking grid is used on the approach's final straight whenever a mission has a target (`real_assembly.py`
  228–244, `pallet_mission.py` 1993–2042).
- The real preparation grid already suppresses returns around the registered pallet (`real_layer.py` 591–609).
- `pocket_check` is in `REQUIRED_ON`.

### Fork trial

- `fork_trial.lateral_fits` and `max_reach_m` are not called on the real path.
- `config/real/bundled_pallet_measurements.yaml` has `fork_trial: null` (measurement ⑨-2).
- The reason strings `insert_start_misaligned`, `insert_fit_bound` and `past_forward_limit` exist only in documents
  and tools.

### P4 and the handoff

- Real runs open the transport without a claim (`tools/real_autonomy.py` 296), so `ownership` is None.
- Nothing writes `b_handoff.json` or sets `send_verify`.
- The gate refuses a verify hook without a claim (`send:verify_without_claim`, `real_loop.py` 3648–3652).

### Operator start

The operator start is skipped entirely while `operator_start` is bypassed (`real_loop.py` 2728).

### Recognition C

- The worker's C branch exists (`Handoff`, `c_decide`, C `commit_check`).
- `Recognition.request` and `register` refuse C (`recognition_stage_not_ready`).
- `submit_refusal` and the loop's second defence refuse B and C (`recognition_mission_not_ready`).
- `recognition_cases_approved()` is False.

## 1. Decisions

### 1. Approval becomes a warning

- `recognition_mission_not_ready` and the second defence go away.
- `recognition_cases_approved()` stays as a record check, but its False adds the warning `evidence_pending` to the
  submit and the mission record instead of closing anything.
- The section 6 evidence (recognition record item, C4/C9 `approved_cases`) is what later clears that warning (⑩b-4).

### 2. Handoff without P4 is in memory; the per-write checks run either way

- **Without a claim.** The handoff lives in the loop with the warning `handoff_not_durable`. A restart loses it, and
  the operator starts again from B.
  - **This amends design 4.5's durable-only rule** for runs without P4. A same-process handoff is allowed; the stand
    continuity (`stand_since_ns`, an unbroken stop window from the B end through the rearm, any wait and C's first
    drive) is what proves the pose, never an endpoint comparison alone.
- **With a claim.** The row is written with `write_beside` and the gates read the durable copy (design 4.5).
- **The per-write identity checks run with or without a claim** (Codex P1-1).
  - The autonomy gate gets a loop-side hook, `_recognition_write_check(frame)`. It is called inside `check()` for
    every ARM and first-moving-DRIVE piece (first and continuation) of a B/C mission, after the existing verdict
    passed. It is not tied to P4.
  - It refuses as an alarm when any of these fails:
    - camera token valid: a non-blocking read of an immutable `(token, valid_until_ns, invalid)` tuple that the
      ring publishes, never the ring lock;
    - `handoff_gen` current (C);
    - `reloc_key` and mount unchanged;
    - the first-drive watch (odometry, lift and STATE continuity within the stop window's tolerance; reason
      `stop_ended`);
    - the SLAM hold still valid, independent of the `slam` bypass (`hold_expired`);
    - the frozen face's range and direction verdict (`b_gate` / C range check) re-judged with the current correction
      (`range_changed`).
  - **Order inside the hook.** Geometry first, then the camera token **last**: the lock-free loss state is re-read
    after the geometry, and the token's `valid_until_ns` is judged against the latest permitted write time of that
    piece, not the hook's start. `final_check` does not read the token, so the hook has to (Codex round 6 P1-2).
    - for C with a claim, also `GuardResult.beside` under the same lock.
  - A pass re-runs `final_check` on a fresh clock, as the P4 verify does.
  - The refusal latch `_handoff_refusal` keeps every later ARM/DRIVE of that mission refused until DISARM is
    confirmed (wiring plan 2.3).
  - No second moving frame goes before the first one is applied, judged as follows:
    - a mission-scoped first-DRIVE acknowledgement is kept: the sequence the STATE names as applied (`OutputBook`
      exact confirmation), with the MCU boot and the arm generation;
    - a fresh STATE measured after that arrives before the frame's expiry;
    - the STATEs in between are continuous and within the displacement tolerance;
    - the write completing alone does not count, since it already sets `_moved_for` (`real_loop.py` 3740–3744).

    - **The watch is frozen at the first byte** (Codex round 7 P2-1). An in-flight nonzero DRIVE closes the ordinary
      `_still()` window before the MCU can acknowledge, so the baseline pose and lift are frozen then. That sequence
      is tracked through its continuations, and later STATEs are judged against the frozen baseline, not the live
      stand window.

    No such STATE before the expiry gives `stop_ended`. If a zero-wheel HOLD or a safety stop supersedes the first
    DRIVE before the proof arrives, the start attempt ends (`first_drive_unproven`, a mission end, no retry inside the
    mission). Command settle after an expiry or replacement does not count (Codex round 6 P2-1). A truncated frame is
    discarded by the transport's existing poison, and DISARM is never blocked.
  - A partly written first frame is not completed after a refusal.
- **At submit and preparation** the section 4.3 checks are explicit: stop window, range, mount, reloc, token.

### 3. Policy names warn; physical checks stay

- `b_reverse`, the `C_reverse` approval name and the missing C5 union-corridor evidence become warnings
  (`b_reverse`, `case_reverse_unapproved`, `c5_unverified`).
- What still protects a reverse or any motion is unchanged: the drive permission's stop arc, new occupancy, unknown
  cells (`drive_permission.py` 984–1006, `real_layer.py` 488–512), fork clearance and zone control. The planner's grid
  alone does not justify a reverse, because it does not treat unknown cells as obstacles.

### 4. Operator choice is bound per mission

Codex P1-2.
- A B or C submit needs the operator start whether or not `operator_start` is bypassed. An earlier or pending bypass
  does not skip it.
- The confirmation binds `register_serial`, pallet, registration revision, stop window, lease and `reloc_key`.
- B consumes scope `approach`, C scope `insert`. A B confirmation never starts a C.
- A C confirmation also carries the `c_region` shown on screen, frozen into the mission.

### 5. Still refusals or stops

- **Pre-insert geometry:** fork clearance against the range hull (`b_fork_clearance`), and the C approach clearance
  on the grown footprint.
- **Transition and insert:** `lateral_fits` at the approach → insert transition (`insert_start_misaligned`), at the
  first insert write and on every insert piece (`insert_fit_bound`), and `insert_yaw_bound`.
- **Depth:**
  - `past_forward_limit` and `depth_unknown` are judged before adoption, at the transition and at the first insert
    write, from the **independent** reach calculation. The nominal model's output is not used, because it leaves the
    reach unset when support fails.
  - `short_of_lift_minimum` is judged at the settled pre-lift check. A predicted shortfall is the warning
    `support_short_predicted` (Codex round 6 P2-4).
- **Fork trial:** a measured fork trial that says the blades do not fit refuses. A null trial uses the nominal fork
  geometry with `fork_trial_nominal` and the 0.06 m/s insert cap (7a).
- **Hold:** valid at the transition, at the first insert write and during the insert (`hold_expired_before_insert`).
- **Region and identity:** `c_region_exceeded` ends the mission and sends the operator back to B; also
  `parent_invalid`, the camera token, `reloc_key`, the mount and `stop_ended`.

### 6. Warnings and records

- **11th edition list:** `d7_budget`, `hold_budget` (predicted), `correction_moved` for B and C, `parent_moved`,
  `path_end_latency_bound`, `b_too_close`.
- **Added by this plan:** `evidence_pending`, `handoff_not_durable`, `b_reverse`, `case_reverse_unapproved`,
  `c5_unverified`.
- **Each warning feeds the physical judgement where it has a value** (Codex P2-4):
  - **`correction_moved`.** It no longer refuses the C commit (11th edition 4.3). Its per-component drift goes into
    the `fork_trial` lateral, along and yaw terms and into `max_reach_m`.
  - **Actual hold exceedance stops a B/C mission.** This amends design 5.3: the substitute-pose continuation of the
    approach is not built here, which is the simpler, stopping side. A valid hold stays mandatory for insertion.
    - The existing `_ready` check sits inside `if "slam" not in bypass` (`real_autonomy.py` 639, 669–680; PR-a
      685–696), so for B/C missions the hold validity is judged **outside the `slam` bypass**.
    - It is judged in control (wheels zero, mission ended `hold_expired`).
    - It is also judged in the shared transmit judgement for **every** moving DRIVE piece of a B/C mission, later
      frames and continuations included, not only the ARM and first frame of decision 2 (`real_loop.py` 3430–3433,
      3486–3487; Codex round 4).
    - `hold_budget` is the predicted warning only (Codex round 3 P1-1).
  - **`path_end_latency_bound`.** Recorded only when the confirmed path's end limit alone is short. A short stop arc
    moves the approach end back and re-checks. Occupied or unknown cells follow the existing stop.

### 7. Operation, entry points and visibility

- **Operator and zone.** An operator on site watches the zone with the stop at hand from the B observation through the
  C insertion (design 4.2 zone control). B and C each take their own operator confirmation (decision 4). Any intrusion
  or loss of supervision restarts from B.
- **Entry points.**
  - #763 already lets recognize and register run with `evidence_pending`.
  - ⑩b-3a opens C recognize and register the same way, keeping the identity and physical registration gates.
  - Each PR tests its entry points with the approval evidence absent.
- **Visibility.** Every new warning and refusal of this plan gets a console text (`realrecognition.js` `WARN_TEXT`,
  `profile.js`) and the recovery action ("B부터", "재위치추정 뒤 B"). It is shown on the live panel and kept in the
  mission record. There is no approval gate for advisory warnings.

### 7a. Unmeasured inputs: nominal values with a warning (lead 2026-12-06)

This follows the user's 2026-12-05 decision for unmeasured LiDAR mount and chassis dimensions: use the nominal value,
warn, and proceed.

- **Camera mount.**
  - With `mount.base_from_optical: null`, recognition no longer stays off. It uses the model's nominal mount: the
    measured-chassis carriage mount `carriage_low_measured`, base_link (0.619, 0, 0.27) m with a 0.10 rad down tilt,
    from the near-field mount study (`sim/isaac/perception_adapter.py` 78). It is valid at lift 0.
  - The mount is copied into `config/real/depth.yaml` as `mount.nominal` with that provenance.
  - Every observation, registration and mission record carries the warning `mount_unmeasured`, and the console shows
    it with the action "카메라 마운트 측정".
  - `mount_from_depth()` takes the nominal only when the measured one is null. A measured mount always wins.
- **Fork trial.**
  - With `fork_trial: null`, C is not refused. The lateral fit is `fork_trial.nominal_result`: the blades in use
    (the fork configuration the mission declares) against the 42 face's four pocket walls, the deck centred on the
    pallet's centre line; `m_eff` is the smallest blade-to-wall gap and `lateral_fits` is asked as with a trial, the
    insertion's maximum reach standing in for the depth line.
  - The run gets the warning `fork_trial_nominal`, and the insert speed is capped at 0.06 m/s, as with the
    pocket-evidence shortfall decision.
  - **Pocket walls** (lead 2026-12-06, user decision (b)): until the team tapes item 11 (a), the walls are the estimate
    computed by `tools/bundled_pallet_model.py` `estimated_walls_cm` (provenance `estimate`, basis and photo in
    `ESTIMATE_BASIS`): the 2026-10-16 tape legs (19 cm apart, 4.5 cm at the top, the widest) centred on the deck width
    in use, [4.25, 18.75, 23.25, 37.75] cm on the photo's 42 cm (a measured deck moves them with it). The fit uses the
    corridor of the front row's walls, their mirror (the two 42 faces are not told apart) and the tape leg grid for
    the rows behind in both orientations (`fork_trial.nominal_corridor_m`), all with the widest taped leg width; with
    blades at +-0.095 m that is 45 mm a side. Only the fork trial covers the full depth of both faces, so a run without
    it is always `fork_trial_nominal`. **Accepted risk (user principle 2026-12-05):** the grid assumes the moulded leg
    rows are aligned; an inner row shifted on its own is not bounded before the trial, and the 0.06 m/s cap limits
    the contact, not the clearance. An estimated
    wall adds the warning `fork_fit_estimated` (same 0.06 m/s cap). Measured walls replace it without that warning.
  - A gap at or below zero (`m_eff_negative`: the forks set for another pallet, e.g. the EPAL spacing 0.3725 m into
    the outer legs) refuses whatever the walls' provenance -- a physical judgement on the taped legs. A measured
    `fork_trial` whose fit says the blades do not fit still refuses too.
  - **Fork configuration** (lead 2026-12-06): the real forks are adjusted by hand (centre spacing 55-380 mm, intake
    record 7); `dls08_measured`'s 0.3725 m is the Isaac EPAL 6 setting, not the real truck's. Until row 6b is taped
    the blades are `fork_trial.NOMINAL_REAL_FORK` (+-0.095 m, width 0.055 m, top 0.0525 m, the fork trial design's
    configuration for the 42 face) with the warning `fork_config_unmeasured` (same 0.06 m/s cap). The hardware day
    sets the forks to 19 cm and tapes row 6b (`docs/plans/2026-12-03-real-full-pipeline.md` 5.1 row 6b).
  - The lowest pocket ceiling (item 11 (b)) cannot be read from the photos (ribs under the deck are hidden); the
    vertical check keeps the estimated entry height (6.5 cm) until it is measured.
- **Full transport.** Operating C stops at the lift for now. When the pipeline's PR-c turns on operating full
  transport, B and C open with it through the same option. No separate gate for B/C.

### 8. Error inputs, frames and units

- **Error inputs.** Each C physical input has a named producer:
  - `e_along`, `e_lat` and the stop error: `config/real/s10a.yaml` budget and the vehicle config;
  - `recognition_c`: `recognition_bundled.yaml`;
  - drift: the measured projection difference (4.3);
  - relative yaw: the measured relative pose;
  - the blades and usable depth: `bundled_pallet_measurements.yaml`.

  An unmeasured mount or fork trial uses the nominal value with its warning (7a). Any other missing or invalid
  value refuses the action it guards (`depth_unknown`), never a silent default. The pocket walls use their
  labelled estimate (`fork_fit_estimated`, 7a).
  The reverse travel's odometry error is included in the along term.
- **Frames.**
  - Recognition gives the front face in `base_link`. The registration and planner use the pallet centre in the map
    (face + `deck_depth_m / 2` along the insertion, the #739 convention).
  - C's fit and insert end use the face in odometry, relative to the truck.
  - `b_face_base` is converted to odometry at the arrival tick and carried by odometry to the settled pose.
  - A map-only correction at the hold release does not touch it.
  - If the odometry between is not continuous, the handoff is discarded.
  - Yaw is in radians everywhere except the `fork_trial` degree arguments, converted at the call.
  - The conversions are owned by `real_recognition` (face → registration) and the C gate module (face → odometry
    relative).

## 2. PR split

Each PR touches the mission core and runner, so each needs the runs29 replay gate. That gate is labelled as the
shared simulator boundary regression, with recognition off. The operating behaviour of A and the B/C entry points are
checked separately in the operating rig and HIL.

Isaac smoke, if needed, is submitted without asking; the job number goes to the lead.

### ⑩b-2 — B approach-only mission and handoff (opens B on the real truck)

- **Kind per request.**
  - At submit, each request resolves its kind (A / B / C) from the pallet's registration origin before any start
    check.
  - The kind and `mission_start_rear` are frozen into `FrozenSubmit` and carried to the preparation, the ARM and the
    first moving DRIVE:
    - A: the tape start, in the map;
    - B: `b_observe_rear`, in the map, with `START_TOL`;
    - C: the handoff's `end_odom_rear`, compared **in odometry** against the current odometry rear with `D5_STILL`
      at every gate, so a correction change does not move it (Codex round 2 new P2-1).
  - The preparation's first tick freezes the kind before its start check. Today `not_at_start` (2717) runs before
    `freeze_submit` (2747); the order is swapped for a recognition origin.
  - `placement_refusal` and `_case_a_started` run for A only. A stays byte for byte.
  - The run-option check (`real_option_refusal`) stays the run's. A per-submit stage check accepts `("approach",)`
    for B.
  - B's stages and geometry are installed at adoption, after the baseline restore.
- **Plan the approach only.**
  - A new planner job, `plan_approach`, runs the approach search plus the straight of `plan_transport` and nothing
    after it.
  - `approach_gap_m = c_stop_distance_m − lens_to_fork_tip_m`.
  - The straight is `min(alignment_straight_m, d_now − c_stop_distance_m − 0.10)`, floored at `b_min_straight_m`
    (0.30 m). A shorter result is planned at the floor with the warning `b_too_close`, and its reverse is warned as
    `b_reverse`.
  - **This amends design 4.4's forward-only B.** It only happens below d_now 1.20 m, which a valid B start never
    reaches. The reverse still runs under the drive permission's stop arc, and zone control covers the swept area.
  - `known_pallet_request` takes the job by kind. `_install_mission_plan` installs `("approach",)` for B without
    reading transport.
- **Range hull** (Codex P1-3).
  - The target obstacle for B is a conservative hull of the pallet footprint over the continuous range. In the range
    frame it is the Minkowski sum of the position box with the footprint swept over the yaw interval.
  - The sweep samples every 1° and adds the chord sagitta `r·(1 − cos(Δψ/2))` of the farthest corner.
  - The same hull is used for the whole approach's collision check and for the end-point fork clearance of both blades
    (`b_fork_clearance`: tip-to-hull < `stop_error_m + 0.05` refuses adoption).
  - No D5 first frame, exemption or docking grid in B. B takes the no-D5 branch explicitly (`pocket_check` is not
    asked for B), and A's `REQUIRED_ON` is unchanged.
  - **Physical containment rests on the placement, not on the candidate or the LiDAR.**
    - The pallet is placed by the operator inside the range marked on the floor: the ⑧ `recognition_range`, taped
      like A's placement. The operator's B confirmation states it.
    - The hull is drawn from that placement range, so a detector bias does not move it.
    - **Map-to-truck error enters the clearance** (Codex round 7 P1). The hull is a map-frame bound tested against
      the estimated truck pose, so the B fork clearance and the swept-path clearance add up these errors:
      - the tape placement tolerance;
      - the localization error bound, `slam_pose_error_m` / `_rad`. #700 measured it in simulation only, so on the
        real truck it is a planning value with the warning `slam_bound_unqualified` until a site measurement exists;
      - the B cross-track bound over the **whole path**, not the arrival tolerance (below);
      - the braking (stop arc) error.

      A missing value refuses adoption (`clearance_unknown`).
    - **B path-following stop** (Codex round 8 P1-2, round 9 P1-3).
      - The mission tracker tolerates up to 0.35 m of cross-track error before declaring off-path (`core.py` 4768,
        `path_tracking.py` 571). That bound is for the rear axle only.
      - B uses its own bounds: cross-track `b_cross_track_max_m` (provisional 0.10 m) and heading relative to the
        local path `b_heading_max_rad` (provisional 5°). Beyond either, the mission stops with `b_off_path`.
      - The swept clearance check over the planned path grows both blades' footprints by the cross-track bound and the
        outer blade corner swung by the heading bound.
      - Both blades are then **swept through the full stop**, as `DrivePermission` sweeps its footprint
        (`drive_permission.py` 874). The sweep covers the outstanding DRIVE lifetime and the STATE age at nonzero
        steering, then the deceleration along the curved arc.
      - A scalar braking distance is not used, because a blade corner travels farther than the rear axle on a curve
        (Codex round 10 P1-2).
      - So a blade cannot enter the hull mid-curve or while braking, even with the rear axle on path.
    - **B speed cap = A's supervised cap.** While the localization bound is unqualified, B's commands are capped at
      command output by the same effective cap as A's `d5_pocket` bypass (0.06 m/s default, `real_loop.py` 1238).
      The cap limits the command; it does not bound the motion.
    - **The sweep uses the conservative possible-motion bound, not the cap** (Codex round 11 P1).
      - The real loop's `_possible_motion()` (`core.py` 7383) includes the encoder speed bound and the outputs that can
        still act. The confirmed sweep is drawn with that bound.
      - During execution, each moving write (first piece and continuations) runs **one conservative sweep** for
        the exact frame being written, against the hull **and** the operator-confirmed area. It covers the
        steering transition the MCU slews independently of the wheel speed (`firmware/core/src/drive.c` 2602;
        Codex round 13 P1):
        - speed: the larger of `_possible_motion()`'s residual bound and the candidate frame's speed;
        - steering: every angle in the interval spanned by:
          - the measured steering;
          - the candidate frame's target;
          - **every steering target written in this mission**, kept as the minimum and maximum.
          - **seeded at ARM with the mechanical steering limits.** The MCU latches `steer_ref` from its own
            steering measurement at ARM (`drive.c` 566, 1116) and slews only the reference (`drive.c` 2620). The
            physical angle follows through a PI loop with no enforced rate, and the host never sees the latched value.
            No qualified bound on the ARM-time angle exists, so the seed is the full mechanical range, plus the arming
            zero's target (Codex rounds 16–18).
            - At B's 0.06 m/s cap the stopping distance is a few centimetres, so the full-range sweep adds little.
            - A STATE field for the latched reference would narrow this later. That is a protocol change, outside
              this plan.

          The MCU's internal `steer_ref` can still be travelling back from a superseded target that `OutputBook`
          dropped on the replacement's acknowledgement (`drive.c` 2620, `output_book.py` 62). STATE reports only the
          measured angle, so no sample proves the reference settled; three in-tolerance samples span 20 ms, in which
          the reference moves only about 0.01 rad at 0.5 rad/s (`board_config.c` 67). The extremes are therefore kept
          until DISARM is confirmed, and never cleared earlier (Codex round 14 P1, round 15). A B mission is short and
          slow, so this conservative interval costs little.
        - both blades swept through the full stop at that speed over that steering interval.

        `_possible_motion()` alone does not hold the candidate frame (`real_loop.py` 3343).
      - If the sweep intersects the hull or leaves the confirmed area, that DRIVE is not sent, the wheels go to zero
        and the mission ends (`b_sweep_bound`; Codex round 12).
      - **On a refused continuation** the mission reason stays `b_sweep_bound` ahead of `link_stuck`, as the transmit
        gate keeps the ownership and verify-hook causes (`real_loop.py` 3688). The transport resync and DISARM run as
        today (Codex round 13 P2).
    - **Localization follows A's existing practice.** No site-qualified SLAM pose error exists for any real mission:
      `config/real/depth.yaml` `pocket.error.slam_m: null`, and A's D5 runs only under the operator-confirmed
      `d5_pocket` bypass.
      - B uses the same footing. The planning value goes into the clearance with the warning
        `slam_bound_unqualified`.
      - The operator's B confirmation shows the hull, the stand point and the swept area. That geometry is frozen
        with the confirmation (decision 4).
      - `slam_bound_unqualified` is shown as a warning on that **existing** start-confirmation screen. It adds no
        button, step or re-entry (lead 2026-12-06).
      - **Before confirmation.** The confirmation shows a conservative envelope computed without the planner: the
        `b_observe_rear` start tolerance to the stand point, grown by the B bounds.
      - **At adoption.** The adopted plan's stand and swept area must lie inside the confirmed geometry.
      - **If it does not** (`b_plan_changed`; Codex round 10 P2-2, round 11 P2):
        - the mission ends without ARM;
        - the console shows the adopted plan as a versioned no-ARM preview (plan hash);
        - the operator's next confirmation binds that preview hash, and the next submit's adoption is accepted when it
          lies inside the envelope or that confirmed preview.
      - The operator on site with the stop (decision 7) is the remaining physical layer, as for A today.
      - A live depth guard is not added: the camera mount is unmeasured (`mount.base_from_optical: null`) and it would
        be a new subsystem outside the design (Codex round 9 P1-1/P1-2/P2 concern that guard). When the site
        measurement of `slam_m` exists, the warning clears.
    - B has no exemption, so the pallet's scan returns stay in the live drive permission. That is extra protection
      only: a 2D scan plane can pass over structure at fork height (`obstacle_grid.py` 622), so it is not the hard
      bound (Codex round 6 P1-1).
- **Normal end** (Codex P2-2).
  - B skips the insert run-time check.
  - On the arrival tick, `core.arrive` (approach-only) transitions to `approach_stopped`. The loop then:
    - takes a stop decision in the same tick, so no new motion is output and a pending moving frame's continuation
      is refused;
    - terminates `done / approach_only_done` once;
    - takes the existing collect → latch → DISARM, with the hold release where the existing collect does it. That
      release may come before the latch (`real_loop.py` 3155–3173).
  - `b_face_base` is taken on the arrival tick and kept in the same `base_link` frame as the settled `end_odom_rear`.
    It is dropped if pose or odometry continuity breaks before the handoff.
- **Handoff** (Codex P2-3).
  - The first tick with **both** `_disarm_confirmed()` and the hold released, in either order, and the stand open
    builds the row
    `{run_id, pallet_id, b_register_serial, b_candidate_id, end_odom_rear, b_face_base, b_openings_through,
    stand_since_ns, reloc_key, odom_gen, handoff_gen, t}`.
  - With a claim, the row is published only after the P4 writer's success notice whose `handoff_gen` is still
    current. Without a claim, it is published in memory with `handoff_not_durable`.
  - Invalidation bumps `handoff_gen` and clears the copy in that tick, then writes `{"cleared": true}` when a claim
    exists. Triggers: an A registration, a field recovery, a new B registration, a link loss.
  - A B that ended through `relocalize` (hold exceeded) leaves no handoff. The operator gets a warning, relocalizes
    and observes B again.
- **Consumption.**
  - A C submit binds the C registration it consumes to its mission id.
  - Once a C mission has a complete first moving frame, that B handoff is consumed. A later C needs a new B.
- **Opening B.**
  - `submit_refusal` no longer returns `recognition_mission_not_ready` for B. The second defence becomes
    stage-specific (C is still closed in ⑩b-2).
  - `evidence_pending` is added.
  - The operator binding follows decision 4.
  - The per-write check follows decision 2.

### ⑩b-3a — C observe, register and no-drive preparation (C submit still closed)

- **C recognize.** Opens only on a valid handoff:
  - same `reloc_key` and `odom_gen`;
  - the stand unbroken since `stand_since_ns`;
  - odometry within `D5_STILL` of `end_odom_rear`;
  - no other registration since;
  - B had `b_openings_through`.

  A move gives the warning `parent_moved`, clears the handoff and sends the operator back to B.
- **C observation details.**
  - The window is centred on B's registered face, in the map at the freeze's correction like B's range stage. The
    handoff freezes B's `face_odom` with its serial and generation at publication (`b_face_odom`), so every C
    replacement uses the same anchor (Codex 10b-3a impl round 1 P2-4, plan check P2). `b_face_base` stays in the
    record.
  - Statuses are `c_result | c_unresolved | c_ambiguous`.
  - **Chosen cluster and members:** the votes are the window's confirmed faces, or without one the fallback pool
    below; the members are every finite read (evidence-only included) within `c_cluster` of any vote of the chosen
    cluster.
  - **Identity (refuses, `c_ambiguous`):** every other finite non-evidence-only read, whatever its identity or
    reasons, is a rival, kept one read at a time with its frame (no group median, so order and duplicates do not
    matter). Of the rivals in the window or with their pallet centre in the placement range, two from different frames
    within `c_cluster` of each other refuse; any other is the warning `c_competitor_seen`. The reads are frozen in odom
    and projected again with the current correction at commit and register, the one verdict giving the refusal and
    the warning (round 1 P1-2; plan check P1-1, P1-2; impl round 2 P1, P2-2). Same-face fits of one frame are one face;
    two different faces of one frame in the window past `c_ambiguous_share` also refuse (impl round 2 P2-3). A result
    whose handoff is gone at the commit ends `parent_invalid` (impl round 2 P2-1).
  - **Fallback (warns):** without a confirmed face in the window the vote pool is every finite non-evidence-only read
    in it without an observed physical contradiction (`material_fill`, `seen_through`, `exterior`, `floor_mismatch`,
    `opening_blocked`), the fewest reasons first; `c_unconfirmed` with their reasons (provisional geometry, missing
    evidence, `c_too_far`). A vote share under `c_vote_share` is `c_low_votes`, a spread past the limits
    `c_spread_wide`, a window cut at the deadline `frames_short` (the frames got are the denominator; none is still
    `frames_short`). Any of them makes the candidate `low` confidence; the spread is carried for 3a-ii's budget
    (round 1 P2-1; plan check P1-3). Nothing left in the window is `c_unresolved`.
  - **Blockage (refuses, physical):** a blocked member is `opening_blocked` at the row and at register, as B's
    `b_gate` (round 1 P1-1; plan check P1-3).
  - **Drift (warns):** C's projection drift is `correction_moved` as a warning in the result, the row and the ACK, as
    B's; the chosen face's range re-check and the rivals' stay refusals (round 1 P2-2).
  - **Handoff lifetime:** the handoff's `stand_since_ns` is the loop's MCU stand (no SLAM term). At publication a
    handoff span starts at `end_odom_rear` and every STATE notes into it as the observation span does (`_span_note`,
    `_span_out`: past `D5_STILL_M / 2` or `D5_STILL_RAD / 2`, a bad sample, the lift range). Before the recognition
    tick, every C request and every register, the loop drops the handoff (`parent_moved`) once the stand differs or
    the span went out, an out-and-back included. A SLAM freshness loss keeps it; the C observation itself still needs
    a current stop, and so fresh SLAM. The request keeps its own 10 mm comparison (round 1 P2-3; plan check P2).
  - The range re-check is done on the chosen face only.
- **C register.**
  - Stage C, with `parent_serial` = the handoff's B serial and scope `insert`.
  - The handoff and the B serial are checked again at register.
  - Replacing a C is allowed when it is not submitted yet, or when its mission ended before its first moving frame
    was complete (design 4.5; Codex round 2 new P2-2). Both cases check the same parent, `handoff_gen` and unbroken
    stand.
- **Live fork fit (10b-3a-ii).** `build_setup` gives `Setup.fork_fit`: `fork_trial.nominal_result` of
  `NOMINAL_REAL_FORK` against the walls `fork_trial.estimated_walls_m` computes from the live spec's legs (the model
  tool's `estimated_walls_cm` calls the same function), provenance `estimate` until 9-2 brings measured walls. Its
  `fit_warnings` ride the C registration. A fit whose blades miss the walls refuses the C register (`m_eff_negative`).
- **Nominal budget (`c_region.c_budget`).** Recognition = the vote spread or the decision's spread limits, whichever is
  wider, carried into the chosen face's axes; drift = the face's signed displacement between the observation's
  correction and the register's, projected onto the registered face's axes before the magnitudes (Codex 3a-ii impl
  round 1 P2); tracker = the approach tracker's arrival tolerances (8 mm, 0.02 rad)
  and B's stop error. At the front-face plane, budget = recognition lateral + drift lateral + tracker lateral +
  `d_start` x tan(tracker yaw), `d_start` = axle to tip + approach gap + the along errors (Codex 3a-ii plan P2: the
  rear axle's yaw carried to the face); the depth-line yaw = tracker + recognition + drift yaw; the reach is
  `max_reach_m` with those; `lateral_fits` false or any term missing is the warning `d7_budget` with its terms, never
  a refusal.
- **`c_region` (frozen at the register, `real_loop._c_region_of`).**
  - Pose part: the outline's corners for every face pose within the recognition term plus the drift floored at the
    design's allowance (10 mm, 0.5°), the yaw pivoting on the face (Codex 3a-ii plan P2), enclosed in the registered
    axes.
  - Raster part: `c_region.raster_margin_m` (reading the grid's own `_reach_offsets`) -- the largest placement
    radius at the oldest kept age of any *measured* hit the grid's bound is consistent with (displaced `x` while
    `x <= r(min(rho + x, max_mark_m + LiDAR offset), min(range + x, max_mark_m))`: a longer read past an A2 step has
    a step larger radius, `max_mark_m` caps the measured range and rear distance but not a nearer point's
    displacement, and the radius is found to 1e-9 m and resolved against the top of the quarter-cell level it may
    straddle, as the grid's own quantizer rounds it, so its level is not rounded up -- in `_marks`' own float
    arithmetic, the floats just above the level top checked before snapping to it, and the rear distance given
    1e-9 m for `_marks` computing it from map coordinates, so a tie within that counts on the level above; Codex
    3a-ii impl rounds 1-7 P2), plus the farthest corner of the cells
    `_mark_disks` marks; rho = the handoff rear to the outline's far corner + the
    operating speed cap x `occupied_max_age_s`, range = rho + the LiDAR offset (Codex 3a-ii plan rounds 1-2 P2).
  - Frozen with `register_serial`: the rectangle, the pose part, the pose error, the allowance, the correction,
    the raster margin and what it was sized for (`sized_for`). For a C registration the loop's registration region
    *is* `c_region` -- drawn, confirmed, bound (`operator_start.binding.region`) and acknowledged as one rectangle,
    never `d5_region(pose)`. No layer grid, no deck width: `c_region_unknown`.
  - The same preflight (`m_eff_negative`, `c_region_unknown`, the loop's region check) on the candidate row, the
    observation record and the registration, the loop's check run again before the targets move (Codex 3a-ii impl
    round 1 P2).
  - Shown: `real_status.register_region` (`kind: c_region`) and `real_status.c_confirm` (region, budget, warnings).
- **No C planner here; C submit still refused** (Codex 3a-ii plan check). The C planning branch (handoff start,
  alignment straight, pushed-back approach end, blade corners, the C grid) is all 10b-3b's, so running the A planner
  for C would test a path 3b replaces. A C submit is refused `c_mission_not_open` at the arbiter (`cancelled /
  c_mission_not_open` for one already accepted) until ⑩b-3b. No drive path exists between the two PRs (Codex P1-6).

### ⑩b-3b — C mission with its physical gates (opens C and C_reverse)

- **Mission.**
  - It is the known-pallet mission, operating = stop at lift (`recovery_required / s10_lifted`).
  - PR-a's full transport is HIL-only and is not opened on the real truck here (Codex P2-6).
  - Start reference: the handoff.
  - Alignment straight: `c_alignment_straight_m`, 0.50 m.
  - The approach end is pushed back by `max(0.10, recognition_c.along + drift.along + e_along + stop_error)`.
  - Adoption checks both blade corners at the final planned pose against the grown footprint.
  - **Path-end slack.** The production path passes the path-end slack only when a D5 pocket check exists
    (`core.py` 2123). B and C get the same preparation and runtime path-end rules through their own branch, so they
    do not hold short at a standstill (the 11 mm case, `core.py` 7405). Arrival is tested through the normal operating
    loop, not only a rig call (Codex round 6 P2-3).
  - A reverse warns `case_reverse_unapproved`.
  - `hold_budget` is predicted and warned. The straight is shortened toward 0.30 m first when the insert would pass
    the hold.
- **Grid** (Codex P1-4).
  - The whole C approach, search and final straight, is checked on a grid that keeps the target's returns plus the
    grown footprint: face error + `e_lat` + yaw + stop margin. It does not use the existing docking grid or the D5
    exemption.
  - Insert and extract get their own stage grids.
  - Zone control (design 4.2) applies from the B observation on.
- **Transition.**
  - **Definitions.**
    - The footprint is the pallet's (registered outline).
    - `c_region` is bound to `register_serial` and to the grid rules at registration.
    - Its margin is derived from the production rasterizer itself. The pallet outline at the worst-case pose error and
      the oldest scan that can still contribute an occupied mark goes through the rasterizer's range and yaw
      inflation and radius rounding. "Oldest" here is up to `occupied_max_age_s`, not the live freshness check's
      newest scan (Codex round 7 P2-2). The
      region must contain every cell the rasterizer would mark, under the exemption's all-four-corners rule
      (`obstacle_grid.py` 780, `real_layer.py` 81; Codex round 6 P2-2).
  - **The check.** At the approach end, still in `approach`, two comparisons (Codex 3a-ii plan round 2 P2): the
    registration-to-current correction moves the face by no more than the frozen `allowance` per component, and the
    current projected footprint grown by its pose uncertainty and the raster margin the snapshot's contributing
    scans need now (their rear poses and ages at rasterization, not the freshness check's newest scan) lies inside
    the frozen `c_region`. A needed margin past `sized_for` is outside too. This judges the footprint itself, not the
    exemption key match of `real_layer.py` 470–486.
  - Right before the first insert byte, the check is repeated together with the scan age and the exemption
    snapshot's generation.
  - **If the footprint is outside before the transition:** the mission ends `cancelled / c_region_exceeded` with cargo
    still free, and the operator goes back to B.
  - **If it is inside:** the transition happens, the wheels stay at zero, and the loop waits for the new path and the
    exemption snapshot. The same check runs again right before the first real insert write.
  - **Failing the second check** (after the transition) refuses the insert write and takes the existing path for an
    insert-phase end: `recovery_required / c_region_exceeded`, with the field recovery, the operator's check and the
    P4 record handling as today.
    - A zero-byte shortcut back to free cargo is not built. The arrival does not prove the approach commands settled,
      and `cargo.observe()` sets `pocket_entered` after the transition even on zero-wheel frames (Codex round 3 P1-2,
      P2-3: `path_tracking.py` 697–705, `cargo.py` 91–123, `real_loop.py` 609–656).
    - After the recovery the operator goes back to B.
  - The exemption is cleared on leaving insert and on every end.
- **Depth and fit** (Codex P1-5).
  - Two separate inputs (Codex 3b plan round 5 P3): `max_reach_m` is the action's physical reach bound (along =
    recognition + drift + stop tolerance + the measured terms, the yaw bound and the front-face lateral offset bound),
    which `judge()` compares with the usable depth (a measured trial's depth line less its set-back and ruler error,
    `fork_trial.py` 267); a measured trial's `depth_line_m` is a different value, the yaw term of `lateral_fits()`
    (`fork_trial.py` 388).
  - **Two fit judgements (Codex 3b plan round 4 P2).** The `FitResult` built with the nominal odometry terms (and a
    nominal depth) is the **warning** judgement: its `not_ready` (`depth_short`, `depth_line_short`) and a
    `lateral_fits` False give `d7_budget` / `depth_estimated`, never a refusal. The **physical** judgement, from
    adoption to every insert write, is a second `FitResult` whose reach and depth line come from measured terms only:
    a measured trial's own depth line when there is a trial; without one, the physical reach bound of that action
    (the measured relative pose plus the stopping envelope above), not the deck-depth proxy of `nominal_fork_fit`.
    Only that result's `not_ready` and `lateral_fits` refuse. A boundary test changes only a nominal value (e.g. gap
    45 mm, face offset 40.5 mm, 1° yaw, depth line 300 mm vs a physical reach 180 mm) and sees only the warning change.
  - `past_forward_limit` and `depth_unknown` refuse the adoption. The same values are checked again at the
    transition and right before the first insert write.
  - A predicted minimum support below the lift floor gives the warning `support_short_predicted`.
    `short_of_lift_minimum` is computed at the settled pre-lift check from the settled depth and recorded before the
    first lift command, as a warning (lead 2026-12-06, as A).
  - `lateral_fits` is checked at both yaw ends at the transition, at the first insert write and on every insert piece,
    partial writes included.
  - The lift is entered after the settled stop's minimum-support record.
- **Insert end.**
  - C runs A's D5 path (superseded: see "C runs A's D5 path with `c_region`" below).
  - The end keeps the command-settle and stand wait of `_real_insert_end` and adds the gates on the pose relative to
    `face_odom`.
  - Arrival yaw (design 11판 5.3): the approach tracker's yaw tolerance on the real truck is min(0.02 rad, room) with
    room = D7's `arrival_yaw_room_rad` - `e_rel` (C subtracts the odometry term, not `slam_heading_deg`), only when
    `e_rel` is measured. With a nominal `e_rel` the tolerance stays 0.02 rad and the nominal room is a warning
    (`d7_budget`, `c_odom_terms_nominal`): a nominal value never narrows the arrival so far that the tracker ends the
    mission before the physical transition check (round 3 P2-3, `path_tracking.py` 598). A room that is None or <= 0
    gives `d7_budget` and the default 0.02 rad.
- **Opening C.** C and C_reverse submits open, with `evidence_pending`.

#### 3b slices and rules (lead instruction 2026-12-06)

- **Switch (agreed with the pipeline 2026-12-06).** No new switch and no kind branch. C follows
  `MissionOptions.s10_stop_at_lift` exactly as A does: operating runs end `recovery_required / s10_lifted`; the HIL
  `--full-transport` (`RunPaths.full_transport`) runs on past the lift. PR-c removes `real_run.py`'s
  `real_full_transport_before_pr_c` refusal for an explicit `--full-transport` on the operating client, and A, B and C
  get it together; this PR leaves `real_run.py` / `real_autonomy.py` alone. C's insert end is A's chain: the insert
  tracker's path end, `_real_insert_end`'s settle and stand, `insertion_measured`, `lift`, and the lift taken from that
  standing pose. A physical-limit early insert end (P5b-2 `insert_end_here`) and its `extract` handoff are PR-c 7's,
  for A and C together.
- **Refuse or warn (user principle 2026-12-05; lead: physical gates stay).** Refusals are the physical ones only:
  - `m_eff_negative` / `fork_trial_not_ready` (as in 3a-ii);
  - `c_fork_clearance`: a blade corner at the planned approach end within the grown footprint plus margin (contact);
  - `past_forward_limit` (the independent `max_reach_m` past the usable depth: the carriage meets the pallet);
  - `depth_unknown` only when not even a nominal depth exists (lead 2026-12-06): a missing measured depth takes the
    pallet's nominal depth (the spec's, e.g. the bundled pallet's estimated 30 cm outline, through the rule
    min(depth x 0.6, carriage limit - 16 mm)) with the warning `depth_estimated` and the 0.06 m/s insert cap;
  - measured `lateral_fits` at the transition (`insert_start_misaligned`), at the first insert write and on every
    insert write (`insert_fit_bound`), and `insert_yaw_bound`;
  - `c_region_exceeded` (before the transition: `cancelled`, cargo free; after it: `recovery_required`);
  Lead 2026-12-06: `short_of_lift_minimum` is a **warning** at the settled pre-lift check and the lift goes on, as
  the pipeline's P5b 19판 already decided for A (a shallow lift warns; no tilt detection is a stated operating risk) --
  A and C must not differ. Everything nominal or predicted is a warning and the mission goes on: `d7_budget`,
  `hold_budget`, `case_reverse_unapproved`, `support_short_predicted`, `short_of_lift_minimum`, `depth_estimated`,
  `path_end_latency_bound`, and `c_odom_terms_nominal` (below).
- **Hold expired before the insert (lead 2026-12-06): stop, relocalize, retry the same C.** No insert byte is
  written; how the mission ends depends on the phase ("Hold expiry" below). After the relocalization, when the
  odometry generation is unchanged, the same C registration is re-bound to the new relocalization key (its anchor is
  `face_odom`; its map pose re-projected with the new correction; `c_region` stays frozen) and the operator may submit
  the same C again, at most `C_HOLD_RETRIES` = 2 times per registration (slice 3b-3); the transition's `c_region`
  check judges the re-projected footprint as for any C. Past the cap, or with the odometry generation changed, the
  registration is invalid and the operator goes back to B.
- **Unmeasured odometry terms.** `e_rel` (odometry yaw over the C route), `Δψ_cmd` (yaw in a command's life), `e_lat`
  and `e_along` (odometry lateral and along error) have no measurement yet. Each takes a stated nominal value
  (`e_rel` 1.0°, `Δψ_cmd` 0.005 rad, `e_lat` 10 mm, `e_along` 10 mm; module constants beside `c_region.py`'s tracker
  terms) and the mission carries `c_odom_terms_nominal`; a measured value replaces it when the approval evidence has
  one. They are never a refusal by themselves.
- **C runs A's D5 path with `c_region` (Codex 3b plan round 1; lead: "the same structure as today's operating run").**
  This replaces the separate C insert-protection branch above. C is A's known-pallet mission on the registered C pose:
  the first-frame stand, `pocket["check"]`, the D5 stages, the residual-output check of `_permission_needed`, the
  pocket stop and the path-end slack are A's code. What differs (Codex 3b plan round 2):
  - **The check.** C's D5 check is always the bypass form with the frozen `c_region` as its region (the rectangle the
    C confirmation bound, 3a-ii), whether or not a depth source exists: C does not run the depth pocket check in this
    plan (its internal region is not `c_region`). The C confirmation is the operator's acknowledgement of that
    region, so no separate bypass toggle is needed and C never waits for a first depth frame (P2-4). The loop decides
    a C mission's bypass from the consumed C confirmation and the mission ID (not the session toggle, which
    `_apply_bypass` rewrites every tick) and feeds it to the check's creation, to `_speed_cap`'s D5-bypass output cap
    (0.06 m/s) and to the record (round 3 P2-2); a test starts C with the session toggle off and an insert speed
    above 0.06 m/s set, and sees the sends capped.
  - **When the exemption opens (P1-1).** At the first-frame stand the check is registered **without** setting the
    layer exemption: the C approach, straight included, runs on the full grid. The exemption opens at the transition
    after the `c_region` check passes, with the wheels held at zero until the snapshot with the new exemption serial
    is installed; it is cleared on leaving insert and on every end (the two clears keyed on `pocket["check"]` cover
    it). A test puts new occupancy inside `c_region` on the stop arc after the check is registered and before the
    transition: the truck stops.
  - **Grids (P2-2, P2-3).** The layer job of a C mission also returns the raw `GridSnapshot` with its scans' bound
    (`sized_for` below); each stage's planning occupancy is converted from it after that stage's exemption. The
    approach search and straight use the raw raster with
    `c_region` as `pickup_obstacle`; the insert uses the same raster with `exempt_region(c_region)` (the runtime rule,
    rasterized first, all four corners); extract and every later pre-plan use the planning snapshot whose hits are
    suppressed by the outline under the pose error (`pose_rect`: the lifted target's returns only, so a separate
    object 0.10 m beside the pallet inside the `c_region` band stays). `plan_transport` takes these per stage
    (new argument `stage_occupancy`, a dict of stage name to grid; None keeps today's behaviour for A and B).
    Adoption needs the whole plan, as A. The approach gap is max(physical gap, grid gap: the raster margin plus the
    stop arc), moved back and re-planned when either is short (design 11판 5.3).
  - **`sized_for` (P2-3; round 3 P2-1).** The layer job of a C mission returns the raw `GridSnapshot` itself (not an
    occupancy: `exempt_region` needs its `state` and `free_stamp`) and the bound of the scans placed in it: the
    largest rear-to-far-corner distance of their rear poses as the worker projects them with the snapshot's
    correction, and their largest age. The approach grid, the insert grid (`exempt_region(c_region)` on that same
    snapshot) and the `sized_for` check all come from that one result; a scan whose pose the worker cannot give makes
    the check fail (`c_region_unknown`), never a guess.
- **Refusal inputs (Codex round 1 P2-5, round 2 P2-5).** The fork fit is an accepted input whether measured or
  nominal (lead: a nominal fit runs with `fork_trial_nominal`, and nominal blades missing the walls still refuse
  `m_eff_negative`, as 3a-ii). The unmeasured **odometry** terms (`e_rel`, `Δψ_cmd`, `e_lat`, `e_along`) and a nominal
  depth widen only the warning budget: `lateral_fits` and `insert_yaw_bound` refuse on the measured relative pose
  plus the stopping envelope of the residual output and the candidate DRIVE from the measurement to the command's
  expiry and stop -- the blade corners' lateral move and the yaw change over the mechanical steering range, built as
  B's transmit sweep is (`real_loop.py` ~1815, the candidate's booked speed included; round 3 P1) -- and, with a
  measured usable depth, the reach over that envelope; the yaw interval is widened only by measured terms; the same
  call with the nominal odometry terms gives `d7_budget`. Tests at the first byte and at a later piece: the current
  pose passes but the candidate's stopping envelope crosses the gap, and the piece is not sent. `past_forward_limit` refuses only against a measured usable depth
  and warns (`depth_estimated`) against the nominal one. Nominal `e_along` moves the planned approach end (a
  geometry input, never a refusal); a test changes it and sees only the end move.
- **Insert end (Codex round 1 P3).** C keeps `_real_insert_end`'s settle and stand; after it, a pose off the path end
  with every physical gate passing is the warning `insert_end_off_target` with the error recorded, not
  `pose_out_of_range` (A is unchanged).
- **Start guards (Codex round 1 P2-1).** `_operating_submit_refusal`'s tape-start and placement checks and
  `_case_a_started` apply to A only; C's four start gates (submit, preparation, ARM, first moving DRIVE) use the
  handoff with `D5_STILL_M` / `D5_STILL_RAD` (B keeps `START_TOL`). These are `real_run.py` hooks next to the
  pipeline's switch lines, which stay untouched.
- **Hold expiry (Codex round 2 P1-2, P2-1).** The hold is judged at the transition **before** `transition("insert")`
  (cargo still free): an expired hold ends `cancelled / hold_expired_before_insert` with a relocalization required.
  After the transition (cargo `constrained`, `pocket_entered` possible, a P4 record open) an expiry before the first
  insert byte takes the existing field-recovery path (`recovery_required`), never a zero-byte shortcut to free cargo;
  a hold exceedance raised inside `slam_rear()` is classified onto the same two paths by phase. The same-C retry the
  lead asked for is slice **3b-3**: a retry record binding the registration serial, `face_odom`, the new settled stand
  pose, a new C confirmation and the count (at most 2); the four start gates read it instead of the old handoff; a
  test moves the truck beyond `D5_STILL` from the old handoff and retries. Until 3b-3 the operator goes back to B.
- **3b-1 (core and planner; the C submit stays refused, rig tests only).**
  1. `mission_kind` "C" (and C_reverse) in `start_known_pallet_mission`; a `c_mission_request` asking
     `plan_transport` with the C geometry: the registered spec's deck depth and width, `alignment_straight_m` 0.50 m
     (0.30 m floor when the hold would pass, then `hold_budget`), `approach_gap_m` = the final gap rule of "Grids"
     above: max(physical gap = max(0.10, recognition along + drift along + `e_along` + stop error), grid gap = raster
     margin + stop arc). A plan that fails only because of the nominal `e_along` is planned again with the measured
     terms alone and carries `c_odom_terms_nominal` (Codex round 3 P2-3); a test sets `e_along` at that boundary.
  2. Grids: the per-stage grids of "Grids" above through `plan_transport`'s new `stage_occupancy` (None keeps A
     and B as today). The extract regression keeps a separate object outside `pose_rect` and inside the `c_region`
     band.
  3. Adoption (`_c_adoption_refusal`): `c_fork_clearance`, the independent `FitResult` reach (`past_forward_limit`,
     `depth_unknown` only without a nominal depth), and the warnings `depth_estimated`, `hold_budget`, `case_reverse_unapproved`, `support_short_predicted`,
     `c_odom_terms_nominal`, `d7_budget` (arrival yaw room missing: default 0.02 rad).
  4. Runtime: A's D5 path with `c_region` as the check's region (above); `_real_insert_end` adds C's relative-pose
     gates and the `insert_end_off_target` warning.
- **3b-2 (loop gates and opening).**
  1. The transition check at the approach end (still `approach`): `c_region` (allowance per component and the
     footprint plus the contributing scans' raster margin inside the frozen rectangle, `sized_for` respected), the
     measured `lateral_fits` at both ends of the yaw interval, a valid hold.
  2. The first insert write: the same plus the scan age and the exemption snapshot's generation.
  3. Every insert write: `lateral_fits` and `|ψ_rel|` within the depth bound's body yaw.
  4. The settled pre-lift check: the minimum support (`short_of_lift_minimum` warns; the lift goes on as A's).
  5. The hold judged before the transition (`cancelled`) and the field-recovery path after it.
  6. The C and C_reverse submits open (`freeze_submit` kind C with the handoff start, `known_request`'s C branch),
     with `evidence_pending` and the console's C warnings.
  7. HIL (Codex round 1 P2-6): a test-only recognition fixture in `RunSources.recognition`, the production submit,
     preparation and send paths; the same C ends `s10_lifted` by default and reaches `extract` with
     `--full-transport`.
  8. The C insert write check is bound to the mission and phase and runs on every insert piece (not
     `_recognition_write_check`'s early return after the first approach DRIVE); a test with a zero request, 0.04 m/s
     measured and an unfinished DRIVE piece puts new occupancy in and sees the piece not finished (Codex round 1 P1).
  As built (3b-2 commits 8e466828..33a01b38; Codex impl review converged in round 3, one disagreement decided by
  the user, below):
  - The stopping envelope of an insert piece: travel = v·latency + v²/2a; the permission's 0.05 m margin enters the
    along reach only (it is distance left in the permission, not extra steering). The curvature is the larger end of
    the steering span: the measured angle and the target of every booked frame not yet expired (this piece's
    included), widened by `STEER_RESPONSE_NOMINAL_RAD` = 0.02 rad (the unmeasured axis response) with the warning
    `steer_response_nominal`, inside the mechanical range; the mechanical maximum only without a measured angle. The
    insert stays under the 0.06 m/s cap.
  - `fit_check` takes the face offset at the measured yaw; the along error is turned sideways at the largest relative
    yaw the stop pose can have, and the envelope's turn swings the crossing over the reach plus the along error.
  - The first insert piece's region approval holds once a byte of it is out (a zero-byte write is judged again).
  - R3 also at the transition (`past_forward_limit`, cancelled). R4 is noted at the transition and every piece with
    the newest lift sample on its acquisition age (`lift_sample_unusable`); it never refuses until a measured pocket
    entry and blade top exist (⑨-2).
  - Item 7 is on the loop rig, not the `real_autonomy.py --hil` subprocess: the HIL sources have no depth frames and C
    needs the B handoff observation and registration first, so a subprocess fixture would need a test-only injection
    path in product code. The rig carries the loop's own submit, preparation and send paths with a recognition
    `Setup` fixture: operating C ends `recovery_required / s10_lifted` on the `lifted` answer; `full_transport`
    takes the same C to `extract`.
  - The console shows `c_mission_warnings` (adoption, transition, insert end) on the recognition line, never blocking.
  - Open: a send-path hold expiry (`real:send:slam:hold_too_long`) is not yet classified `hold_expired_before_insert`
    for C (3b-3, R7).
- **3b-3 (hold-expiry retry, lead 2026-12-06).** The retry record and its start gates above; the registration
  re-bound to the new relocalization key when the odometry generation is unchanged. As built (Codex plan review
  round 1 taken in):
  1. **Classify the end by a mark.** Four checks put the same mark on the running C while its cargo is free:
     - the transition check;
     - the recognition write gate (`rec_write:hold_expired`);
     - the readiness (`...slam:hold_too_long`);
     - the SLAM pose read (`LocalizationStale ... while holding`, raised inside `slam_rear()`).

     A `cancelled` end of that mission carries `hold_expired_before_insert` only when the latch reason it ends on
     is the hold itself, with any prefix (`first_byte:`). Another stop taken after the hold was read (a console
     DISARM, an IMU trip) ends as that stop. A half-written piece refused on the readiness hold latches that reason
     ahead of `link_stuck`.

     The latch reason stays in the cause, and the DISARM and the end stay immediate. The end's release asks for the
     relocalization by this mission's mark, not by the end string. An immediate cancel keeps the last end's string.
  2. **A pending record at the end.** `Recognition.c_retry` holds a pending record when all of these hold:
     - the frozen submit is C;
     - the cargo is free, no pocket was entered and there is no field recovery;
     - the registration serial matches.

     The record carries the root and current serial, the count (at most `C_HOLD_RETRIES` = 2, per root), the
     odometry generation and the exact relocalization generation the end opened (`reloc_open_gen`). Past the cap
     there is no record, and the console's line says `exhausted`.

     The record is issued (`standing`, with its stand pose and a still span) once the DISARM is confirmed and the MCU
     measures a stand. This is not `_still()`, since a hold expiry has no fresh SLAM.
  3. **Relocalize where it stands; bind; re-register.**
     - `relocalize_confirm` closes that generation (and only that one) without the tape-start gap. The new SLAM
       reply, the layer and the stand are judged as for any confirmation, and a wrong fix is caught by the frozen
       `c_region` at the retry's transition.
     - A tape declaration still closes it, but drops the record (`declared`): the operator goes back to B.
     - When `reloc_open_gen` closes, the record binds it (`bound`), and the same C is registered from its
       `face_odom` under the correction now, with a new targets revision and serial; the root serial keeps the
       lineage and the count.
     - The confirmed and exempted `rect` is the root's, and so is the region's `correction`, the reference of the
       transition's allowance. The planner's `pose_rect` is drawn again under the new correction.
     - Only the fork fit's `m_eff_negative` refuses. The existing C confirmation is given again on the new serial.
  4. **Guard.** From the end on, the record drops on:
     - an odometry break;
     - a field recovery;
     - another generation in place of the end's, or a second one after binding;
     - once issued, a STATE off its still span (every STATE, as the B handoff's) or the pose off its stand. This
       last check runs until the retry's first moving DRIVE.

     Any mission's end takes the record with it, and a new A/B/C registration ends it.
  5. **Validity.** `registration_why` accepts a C registration carrying `c_retry` only while the live record is
     bound to its serial. `currency` then skips the observation stop and compares the record's bound key.
  6. **Start gates.** `_c_start_rear()` is the record's stand under the applied correction for a live retry.
     After the submit, `_mission_start()` projects the C's odometry stand (handoff or record) with the correction of
     each gate, so a correction moved under a standing truck does not read as `not_at_start`.
  7. **Console.**
     - `real_status.c_retry` holds the live record, or why the last one ended, and the cap.
     - The recognition line says the step or "B 부터 다시" from that state, not from the end's reason.
     - The console takes the bound retry's registration into `panel.registered` (no register ack comes) when it
       holds none or an older one of that pallet in the session; the existing confirmation and submit name it.
  8. **Tests** (`tests/unit/live/test_real_loop_c_retry.py`):
     - The transition expiry, then the stand, the relocalization in place, the re-registration and the retry
       inserting.
     - A submit before the relocalization is refused.
     - The write gate, the readiness and the pose read each end the same way, with the record waiting for the stand.
     - Each drop: a move, a STATE off the span, an odometry break, a superseded generation, a second relocalization.
     - Past the cap.
     - An expiry inside the insert (field recovery, no record).
     - The rectangle kept with the outline redrawn.
- **Gates for all three.** The mission core is touched: runs29 replay gate and the operating HIL on each PR's final tree,
  ws1 full pytest once.

#### Unwritten premises (Codex independent new-thread review, 2026-12-06)

- **R1 -- the region is unwatched during the insert (accepted, as A's bypass).** From the opening of the exemption to
  the insert end, `exempt_region(c_region)` frees every cell of the region whatever entered it, and the bypass check's
  `limit` always passes, so a newcomer inside `c_region` after the transition is not seen by the LiDAR. This is the
  same exposure A's D5 bypass already carries over its confirmed rectangle (U3b-2): the operator's confirmation and
  site watch are the protection, the 0.06 m/s bypass cap limits a contact. Until the transition the full grid watches
  the region (the stop-arc test). Stated as an operating risk in the record and the console, not a refusal.
- **R2 -- the stand is proved before the region check and the opening.** The tracker's `arrived` does not stop an
  applied DRIVE before its MCU expiry. A C arrival therefore holds the wheels at zero until `_still()` (the earlier
  commands settled, a stand measured on samples after every movable frame's MCU deadline); only then the `c_region`
  check, the hold check and `transition("insert")` run. A `cancelled` end before the transition (cargo free) is
  taken from that proven stand. Test: a DRIVE still inside its validity at `arrived` -- no check, no transition until
  the stand is proved.
- **R3 -- the along reach is checked on every insert write.** With a measured usable depth, `past_forward_limit` is
  judged at the transition, the first write and on every insert piece (partial writes included) over the same
  stopping envelope as `lateral_fits`. The envelope is B's transmit sweep model (`_b_stop_model`: the link latency
  and validity cap, the smaller of the configured and the operating permission's deceleration, its margin) -- the
  model the operating permission itself trusts; it is not a measured braking distance, and a measured one replaces
  it when the evidence has one. Test: the first piece passes, a later piece at higher measured speed reaches past the
  usable depth and is not sent.
- **R4 -- the vertical fit.** `nominal_fork_fit` is planar. The floor pick commands the lift to 0 in approach and
  insert (`core.lift_and_timers`). C judges, at the transition and on every insert write, the **measured** fork top
  -- never the commanded lift (Codex re-review P1: command 0, measured +2 mm): the newest lift sample no older than
  the host's `state_max_age_s` (as `_hold_sample()` reads it, by its acquisition time) plus the blades' top.
  **Refusal only on measured inputs** (re-review 4 P2): `insert_fork_height` needs a measured pocket entry height
  **and** a measured blade top (row 6b taped; `NOMINAL_REAL_FORK`'s 52.5 mm is nominal) and the measured sample;
  a fork top above the entry then refuses (direct evidence), and one within an assumed lift-reading bound below it
  (3 mm, the port's still band -- not a verified position error, re-review 3 P1) warns `fork_height_margin_assumed`.
  With the entry (6.5 cm) or the blade top nominal the comparison only warns `pocket_height_estimated`. **No usable
  lift sample** (re-review 4 P2: the link may stay fresh on arrival time while `_hold_sample()` refuses the sample):
  with the warn-only comparison (today's real case) the write goes on with the warning `lift_sample_unusable`; with
  a measured entry and top a frame not yet started is not sent (`wait:lift_sample`, wheels 0) and, past 2 s of
  work time, the mission ends by its phase (re-review 5 P2): before the transition `cancelled /
  lift_sample_unusable` (cargo free, no P4 record), after it `recovery_required / lift_sample_unusable` with the
  durable record (R5's path). A frame with bytes already out never waits: its later piece refused takes the
  existing immediate path (`link_stuck`, the link reset), as any refused piece. Tests with the link fresh: warn-only
  goes on; measured, before and after the transition; a sample unusable only at a later piece of a started frame. Never an old bound reused. There is no lift wait (re-review P2: the wait frame holds the
  measured lift, so a wait would not clear itself).
- **R5 -- C's own ends come after the P4 record; the window itself is A's contract, unchanged.** The insert record
  opens at the tick head after the transition and no insert motion goes out before it is durable
  (`_record_refusal`). C's post-transition gates (second `c_region` check, the fit, reach and vertical checks) are
  judged only once `_record_refusal` passes, so a C refusal after the transition always has a durable record to
  pair; the transition tick writes nothing and judges nothing that ends the mission. What remains is the window A's
  insert already has: `transition("insert")` constrains the cargo before the record is durable, so a common
  emergency end there, or a failed record open (`recovery_record_failed`), ends `recovery_required` with no record,
  and `recovery done` refuses `record_unpaired` (P4b-2's fail-closed rule: never closed blind; the way out is P4's
  for A). C takes that contract as it is -- zero insert bytes, cargo `constrained`, a field recovery without a
  record -- and this PR does not change the order of A's transition and record (A and C must not differ; a change
  is P4's, for both). The fail-closed guarantee holds for the session's `recovery done` only: a record open that
  failed before its rename leaves the previous `closed` record on disk, and a restart restores a field recovery only
  from an `open` one (`recovery_record.py` 346, 722; `real_loop.py` 632) -- the restart boundary of A's P4 window,
  stated here and left to P4 for A and C together (re-review 3). Tests: the second check failing with the record
  still pending -- the write waits, then the end pairs the record; a failed record open on C --
  `recovery_required`, `record_unpaired` on `recovery done`, as A.
- **R6 -- C's insert depth starts at the real gap.** `cargo.on_insert_start` starts the depth at the constant
  -`APPROACH_GAP_M` (0.10 m). C's gap is the gap rule's (up to 0.16 m and more), so the support depth would be
  over-recorded by the difference. For C the start depth is the fork tips' along distance to `face_odom` at the
  transition pose (negative before the face), and the settled support record before the first lift uses the same
  relative pose. Test: a 0.16 m gap, a straight insert -- the recorded depth matches the relative pose, not +60 mm.
- **R7 -- what the 3b-3 retry may restore.** The retry exists only for `hold_expired_before_insert` (cargo free, no
  field recovery, no P4 record). It does not reuse the B handoff (gone once the truck left its stand,
  `_handoff_guard` `parent_moved`): the retry record is the new parent -- registration serial, `face_odom`, the new
  proven stand and its span, the relocalization key it was rebound to (once), the count. Its own guard drops it on
  an odometry generation change, a field recovery, a move out of its span, or a second relocalization. After any
  field recovery (`recovery_required`, target released by `field_recovery_apply`) there is no C retry: the operator
  goes back to B. Where it plugs in (re-review P2): `registration_why()` and `currency()` accept, for that serial
  only, a live retry record in place of the handoff and the original candidate's stand span and relocalization key;
  the target pose is re-projected from `face_odom` with the new correction and registered again (a new targets
  revision, the same serial's `c_region` frozen), and the retry's C confirmation binds that serial, the new revision
  and the retry record's stand; the four start gates read the retry record's stand. A hold exceedance raised inside
  `slam_rear()` while the approach stands (before the transition) is caught on the C path: wheels to zero at once,
  the stand proved, the end classified `cancelled / hold_expired_before_insert` (cargo free). The same expiry found
  on the send paths -- readiness `slam:hold_too_long` (`real_autonomy.py` 685) and the recognition write check
  `rec_write:hold_expired` (`real_loop.py` 1873) -- keeps their immediate stop and, for a C mission before the
  transition, records the same `hold_expired_before_insert` reason (re-review 3 P2), so where it is found does not
  decide whether the C may be retried. Order (re-review 4 P2): on those emergency paths the DISARM and the end are
  immediate as today (`latch()` sends the DISARM, then ends); the **retry eligibility** (the retry record) is issued
  only after `_still()` proves the stand afterwards, never at the end itself -- the normal arrival path of R2 proves
  the stand before its end. A test for each of the three places checks the reason, the immediate DISARM and that no
  retry record exists until the stand is proved.
- **R8 -- the C data come from the result for the current insert path.** `c_raw` is set with the C mission's layer
  context (its mission generation) before the mission's first request; the gates read `installed_c_raw()` and the
  driving check only when `installing(ignore_correction=False)` is False (the installed key equals the current key:
  mission, path, exemption serial, correction, load -- the correction bypass never relaxes it). An installed result without `c_raw` there is `c_region_unknown` (wait, then
  the stand path), never read as clear. Test: an approach-era job finishing after the transition is not installed
  for the insert (old exemption serial and path) and the wheels stay at zero.
- **R9 -- C goes through the operating hooks, A's confirmation unchanged.** `build_bypass_pocket_check` with
  `confirmed_region` compares A's band with the confirmed rectangle (`d5_region_mismatch`); C's confirmed region is
  `c_region` itself, so C takes its own branch (the binding's mission ID and `register_serial` must match the
  mission's; the region applied is the frozen `c_region`), and A's branch is untouched. The 3b-2 tests run C on the
  rig with the operating hooks (`confirmed_region`, `_case_a_started` skipped for C only) up to the first insert
  write, and an A run in the same rig keeps its band check and its exemption timing (first frame).

## 3. Tests (written first, per PR)

### ⑩b-2: B from the operating entry to a rearmable handoff

- **Operating rig: start and kind.**
  - Kind resolution at submit; A unchanged at all four gates.
  - B accepted at `b_observe_rear` and refused 0.11 m off at each gate.
  - `placement_refusal` and `_case_a_started` not called for B.
- **Operating rig: operator binding.**
  - A B submit needs `approach` with `operator_start` bypassed, pending bypass or none.
  - A same-pose re-registration needs a new confirmation.
- **Operating rig: planning.**
  - `plan_approach`: a transport failure no longer refuses B.
  - Straights 0.60 m at 1.50 and 0.80 m at 2.00, neither reversing.
  - Planner unit tests below the operating B floor of 1.50 m:
    - 1.35 m gives 0.45 m;
    - a synthetic 1.15 m gives 0.30 m with `b_too_close` and `b_reverse`.
  - B's no-D5 approach reaches its end within the path-end stop limit through the operating loop, with the path-end
    slack wired for B.
- **Operating rig: range hull.**
  - The hull covers a mid-yaw corner that the corner-pose union misses (the counterexample).
  - `b_fork_clearance` refused.
  - No D5 or docking grid for B.
- **Operating rig: end.**
  - Pending moving frame on the end tick: no continuation.
  - `done / approach_only_done` collected once, then latch and fake DISARM confirmation.
  - Hold release both immediate (before the latch) and deferred (after DISARM): in each case no handoff until both
    conditions hold.
  - Deferred or failed release; relocalize end gives no handoff.
- **Operating rig: handoff.**
  - With a fake claim: zero-byte retry, partial write, and a late write completion after invalidation does not
    reopen.
  - Without a claim: memory copy with `handoff_not_durable`.
  - Invalidation by an A registration and by a new B.
- **Operating rig: per-write check, with and without a claim.**
  - Token invalidated between queue and write.
  - First ARM with zero bytes, then the token goes invalid, then no write.
  - Partial first DRIVE then refusal, then latch, then end.
  - No second moving frame before the first is applied.
  - `stop_ended` on odometry, lift or STATE gap.
- **Frames.** A rotated map correction, a negative yaw and degree/radian inputs through face → registration.
- **Handoff after arrival.**
  - A small roll after arrival is carried to the settled pose.
  - A map-only correction jump at the ordinary hold release, with continuous odometry and the same `reloc_key`, keeps
    the handoff (the face is carried in odometry).
  - A real odometry continuity break discards it (Codex round 6 P2-5).
- **Range.** A correction change that moves the frozen face out of range between confirmation and the first DRIVE
  refuses with `range_changed`.
- **Console.** Each new warning and refusal has a text and an action.
- **First DRIVE.**
  - A HOLD supersedes the first DRIVE before its STATE proof, so the mission ends with `first_drive_unproven`.
  - A healthy first DRIVE split across two ticks passes on the frozen watch.
- **Clearance.**
  - A pallet at the tape boundary under a biased but valid hold (the localization error at its bound) keeps the fork
    clearance.
  - A missing `slam_pose_error_m` gives `clearance_unknown`. The real run warns `slam_bound_unqualified`.
  - A mid-path deviation past `b_cross_track_max_m` with a safe endpoint stops with `b_off_path`.
  - A heading error past `b_heading_max_rad` with the rear axle on path stops with `b_off_path`.
  - The swept clearance grows by the blade swing and the outstanding steering arc; a path whose blade corner enters
    the hull mid-curve is not adopted.
  - A blade corner that clears through command expiry but enters the hull during the curved deceleration: the path is
    not adopted.
  - B commands are capped at A's supervised cap at command output.
  - An adopted plan outside the confirmed swept area gives `b_plan_changed` and no ARM. The retry runs end to end:
    preview → reconfirmation of that hash → resubmit → adoption → ARM.
  - A capped command with a higher encoder speed bound: the sweep uses the possible-motion bound. A possible-motion
    sweep that reaches the hull during execution gives `b_sweep_bound`.
  - A first DRIVE whose own stopping arc intersects the hull while the stationary sweep clears: not sent,
    `b_sweep_bound`.
  - A sweep that leaves the confirmed area while still clearing the pallet: `b_sweep_bound`.
  - A slower turning command issued while faster straight motion persists: the transition is inside the one sweep,
    and an intersecting case is refused.
  - A steering reversal acknowledged while the axis is still catching up to the superseded target: the old target
    stays in the interval until DISARM is confirmed, even after three in-tolerance measured samples.
  - A nonzero steering angle at ARM that changes before the first motion command: the ARM-time angle stays in the
    interval.
  - The steering interval of a B mission covers the mechanical limits from ARM. A path whose full-range stopping
    sweep at the cap reaches the hull or leaves the confirmed area is refused (`b_sweep_bound`). A normal B with
    centimetre-scale braking still adopts.
  - A later DRIVE split across ticks with a sweep failure before its continuation: the mission reason is
    `b_sweep_bound`, not `link_stuck`; resync and DISARM still run.
  - With the mount unmeasured, recognition runs on the nominal mount and the console shows `mount_unmeasured`.
- **Token.** It is lost while the range is re-judged in the hook, so the piece is refused.
- **Operating rig: hold.** With `slam` bypassed, the hold is exceeded after the first-move check. No new moving DRIVE
  goes out and the remaining continuation is refused (Codex round 4 new P2).
- **Operating HIL.** B approach-only end and handoff through the production ring and the fake D435i owner.

### ⑩b-3a

- **Recognize.** C recognize refused without a handoff (`parent_invalid`), and after a B without
  `b_openings_through`.
- **Moves after the handoff.**
  - The 10 mm handoff comparison, isolated: 12 mm gives `parent_moved` and sends the operator back to B; 6 mm keeps
    it.
  - In the operating rig, both of these clear the handoff:
    - a real MCU stand break;
    - a recognition-window displacement past `_span_out` (`> D5_STILL_M / 2`: 5 mm keeps it, 6 mm breaks it) that
      then returns to the base pose.
  - C's start compared in odometry is unchanged under a non-identity correction and under a correction change during
    the preparation.
- **Register.**
  - The window is centred on `b_face_base`.
  - Register carries `parent_serial`, and C replacement works only before the first moving frame is complete.
  - A drift gives a `correction_moved` warning and that drift enters the budget.
  - `c_region` is frozen and shown: the one rectangle in `register_region`, `c_confirm`, the binding and the ACK,
    unchanged under a later correction, replaced with its own serial by a C replacement; a test where
    `d5_region(pose)` differs.
  - The raster margin holds every cell the production `_marks` / `_mark_disks` mark for outline hits pushed out by
    the worst range and odometry errors, across the A2 bound's steps.
  - The budget: the face-plane tracker term, a warning past `m_eff`, a missing term warned with its name.
  - `m_eff_negative` and `c_region_unknown` refuse before the targets move; the C submit is still
    `c_mission_not_open`.

### ⑩b-3b

- **Physical cases, design 9 numbers.**
  - Target 180 mm, along error 34 mm, usable depth 225 mm: maximum 214 mm passes.
    - Adoption warns `support_short_predicted`.
    - The insertion runs to the settled check.
    - Minimum support 146 < 150: the warning `short_of_lift_minimum` and the lift goes on (as A, P5b 19판).
  - Independent reach 214 mm, line 229 mm: no `depth_line_short`.
  - No measured depth: the nominal depth with `depth_estimated` and the 0.06 m/s cap; no nominal depth either:
    `depth_unknown`.
  - Hold expired at the transition: no insert byte, `cancelled / hold_expired_before_insert`, cargo free,
    relocalization required. Expired after the transition with a P4 record open, before the first byte:
    `recovery_required` through the field recovery. 3b-3: the same C submitted again from a stand beyond `D5_STILL`
    of the old handoff and inserting; a third expiry, or a changed odometry generation, sends the operator back to B.
  - A 1° body yaw at a 220 mm line refuses.
  - Yaw 0.02 → 0.04 rad during the insert stops with `insert_yaw_bound`.
- **Gates.**
  - Both yaw ends at the transition.
  - Depth re-checked at the first insert write.
- **Grid.**
  - A path with a safe end whose middle touches the grown footprint is not adopted.
  - A separate object in front of the pallet stays in the C approach grid.
- **`c_region`.**
  - A rotated pallet with hits near cell corners, at the oldest accepted scan age, still inserts normally (the margin
    from the rasterizer).
  - A snapshot holding both a fresh scan and a retained older pallet return stays inside `c_region`.
  - A snapshot delay holds the wheels at zero.
  - New occupancy outside `c_region` gives no first insert byte.
  - Leaving the region before the transition gives `cancelled / c_region_exceeded` with cargo free, then back to B.
  - Leaving it after the transition gives `recovery_required / c_region_exceeded`, then field recovery, then B.
- **Hold.** With `slam` bypassed, an injected hold exceedance still sends no moving frame (C approach and insert).
- **End and lift.**
  - Insert end on the relative pose.
  - The insert ends only at the insert tracker's path end through `_real_insert_end`'s settle and stand, and the lift
    is taken from that standing pose (agreed with the pipeline for PR-c's extract handoff check).
  - Lift only after the settled minimum support.
  - The operating C ends `s10_lifted`; the HIL `--full-transport` C goes on past the lift (no kind branch: the same
    `s10_stop_at_lift` as A).
- **Warnings that do not stop.** Unmeasured odometry terms give `c_odom_terms_nominal` with the nominal values and
  the mission runs; a reverse gives `case_reverse_unapproved`; a predicted hold overrun after the 0.30 m floor gives
  `hold_budget`; none of them refuses.
- **Fork trial input.**
  - Tests use a fixture `fork_trial`.
  - A `null` trial gives the nominal fit with `fork_trial_nominal` and an insert speed ≤ 0.06 m/s.
  - A measured non-fitting trial refuses.
  - Estimated pocket walls give `fork_fit_estimated` with the same cap; measured walls drop it; blades set for
    another pallet (`m_eff_negative`) refuse.
- **Mount.** A null measured mount runs recognition on the nominal mount with `mount_unmeasured`; a measured mount
  overrides it.
- **Operating HIL.** A normal C insert and lift through the production ring with fixture physical inputs. Also a
  depth-gap token refusal, and a reverse cusp with unknown space behind it stopping on the drive permission.
- **C past the lift in HIL** (superseded by 3b-2 item 7, Codex 3b plan round 1 P2-6): a test-only recognition
  fixture in `RunSources.recognition`; the default run ends `s10_lifted`, `--full-transport` reaches `extract`.

### Replay gate

runs29 for each PR (shared simulator boundary).

## 4. Order and overlap

- **PR-a merges first.** This plan, its reviews and the tests come first; the implementation starts on main after
  PR-a.
- **Re-align with the pipeline before editing these:**
  - `real_loop.py` around the first-drive gate and the transmit gate;
  - `real_run.prepare_run` option assembly (`full_transport`, `stop_at_lift`);
  - the `tools/real_autonomy.py` parser;
  - PR-a's HIL end rule (`done`).

## 5. Self-review

| Review | Finding | Handling |
|---|---|---|
| Raw recalculation (Claude) | `max_reach_m` with yaw 0 gives 180 + 34 = 214 and 180 − 34 = 146, matching design 9. The plan's B-straight floor case at 1.40 m was wrong (0.50 m ≥ 0.30). | Floor case moved to a synthetic 1.15 m planner unit test. |
| Codex round 1 P1-1 | Without a claim the per-write camera and stop protections are lost. | Decision 2: the loop-side write check runs with or without a claim. |
| Codex round 1 P1-2 | A bypass skips the operator choice. | Decision 4. |
| Codex round 1 P1-3 | The corner-pose union misses mid-yaw corners. | Continuous hull. |
| Codex round 1 P1-4 | The C approach grid drops the target. | Target-keeping grid; `c_region` only after the transition. |
| Codex round 1 P1-5 | Depth judged only before the lift. | Depth gates at adoption, transition and first insert write. |
| Codex round 1 P1-6 | Drive path between 3a and 3b. | 3a keeps C submit closed. |
| Codex round 1 P2-1 to P2-7 | A-only checks; B end tick; handoff publish rule; warning-to-physical links; C D5 branch; PR-a HIL `done`; test staging. | Folded in above. |
| Codex round 1 P3-1, P3-2 | Section 0 facts; scope of the reverse warning. | Corrected. |
| Codex round 2 | 5 of 13 resolved, 8 partly; new P2: C start frame, C replacement before submit, test bounds, B → C → transport HIL feed. | First applied after the MCU's STATE; `c_region` before the transition and at the first write; freeze before the start check; handoff needs both DISARM and hold release; consumption binding; hold exceedance stops; `no_insert_byte` end; tests and HIL scope. |
| Codex round 3 | 10 of 12 resolved; new P1: hold check inside the `slam` bypass, `no_insert_byte` not physical proof; P2: zero-byte cancel leaves the P4 record, 5 mm boundary. | B/C hold judged outside the bypass in control and per write; after-transition failure takes the existing recovery; boundary and release-order tests. |
| Codex round 4 | 4 of 5 resolved; the hold per-write check covered only the first frame; B hold test sat in 3b. | Hold judged on every B/C moving piece; B hold test moved to ⑩b-2. |
| Codex round 6 | P1: the LiDAR is not a hard pallet bound; token stale after the range check. P2: first-DRIVE proof; `c_region` margin; B/C path-end slack; decision 5 inconsistent; hold-release jump. | Placement range as the hard bound; token last at the latest write time; mission-scoped acknowledgement and `first_drive_unproven`; margin from the rasterizer; path-end rules for B/C; decision 5 fixed; a map-only jump keeps the handoff. |
| Codex round 7 | 4 of 7 resolved; P1: map-to-truck error in the hull clearance; P2: first-DRIVE watch at the first byte; raster margin over retained scans. | Clearance adds tape, localization, tracking and braking errors (`clearance_unknown`); watch frozen at the first byte; margin up to `occupied_max_age_s`; tests. |
| Codex round 8 | Round 7 P2s resolved; P1: #700 is simulation only; P1: the arrival tolerance does not bound the swept path. | Localization bound as a planning value with `slam_bound_unqualified` on real; B cross-track stop `b_off_path` used in the swept check; live D435i fork-corridor face-distance stop (`b_face_too_close`, `b_depth_stale`) as the physical bound. |
| Codex round 9 | The live depth stop needs a stopping envelope, valid coverage and a new consumer; the cross-track stop bounds the rear axle only. | Live depth stop dropped (new subsystem, mount unmeasured). B heading bound with blade swing and steering arc in the swept clearance; speed cap with the stopping model as the braking term; localization on A's existing footing (warning + operator confirmation + operator with the stop). |
| Codex round 10 | Localization P1 closed (A runs on the same footing). P1: mount prerequisite; curved braking. P2: speed parity with A; bind B's displayed geometry. | 7a mount prerequisite + console reason; blades swept through the full stop; B cap = A's 0.06 m/s at command output; frozen B geometry, `b_plan_changed`. |
| Codex round 11 | Round 10 resolved; P1: the command cap does not bound the motion; P2: how to reconfirm after `b_plan_changed`. | Sweep with `_possible_motion()` and a per-tick check (`b_sweep_bound`); conservative envelope before confirmation; versioned no-ARM preview for reconfirmation; retry test. |
| Codex round 12 | Round 11 resolved; P1: the candidate DRIVE is not in `_possible_motion()`; P2: the live sweep must also stay inside the confirmed area. | Each moving write sweeps the residual motion and the candidate DRIVE against the hull and the confirmed area; tests. |
| Codex round 13 | Round 12 resolved; P1: two sweeps miss the steering transition; P2: a continuation refusal is reported as `link_stuck`. | One sweep per piece at the larger speed over the whole steering interval; `b_sweep_bound` kept ahead of `link_stuck`; tests. |
| Codex round 14 | Round 13 resolved; P1: leftover steering from a superseded target. | A loop-side steering-target history since the axis last settled is part of the interval; test. |
| Codex round 15 | Settle by three samples cannot bound `steer_ref`. | Steering-target extremes kept through confirmed DISARM. |
| Codex round 16 | Round 14/15 resolved; P2: seed the steering interval at ARM. | Extremes seeded from the STATEs around the ARM write and the arming zero's target; test. |
| Codex round 17 | P2: the ARM-time angle can fall between reports. | Seed widened by slew rate × the largest STATE gap; mechanical limits after a continuity break; tests. |
| Codex round 18 | The slew limit is on `steer_ref`, not on the physical angle; round 17 P2 remains. | Seed = mechanical steering limits (no qualified bound); the cost is small at the 0.06 m/s cap; test that a normal B still adopts. |
| Lead 2026-12-06 | `slam_bound_unqualified` only as a warning on the existing screen; unmeasured mount and fork trial use nominal values with warnings (user decision 2026-12-05); full transport follows PR-c. | 7a rewritten: nominal mount, nominal fork fit with `fork_trial_nominal` and a 0.06 m/s insert cap, measured misfit still refuses; pocket walls open (asked); B/C open with PR-c. |
| Independent review ③ (fresh Codex thread; agy Gemini quota exhausted, 58 h) | 15 unstated premises: zone supervision, error-input owners, blade corners and the stop envelope, `c_region` definition, containment beyond the candidate, reverse and C5, command-to-STATE proof, face frame after arrival, memory handoff vs the design, frames and units, range verdict at write, entry points, early support refusal, hold expiry vs the design, warning visibility. | Decisions 7–8 added; per-write range verdict; command-settle proof; explicit design amendments (4.4 forward-only, 4.5 durable-only, 5.3 substitute pose); `support_short_predicted` as a warning with the hard check at the settled pre-lift; blade-corner and `DrivePermission` checks; `c_region` definition; tests. |
| Lead 2026-12-06 (pocket walls) | User decision (b): photo/estimate walls first, replaced by the team's tape values; C inserts on the estimate with `fork_fit_estimated` and the 0.06 m/s cap. | 7a: estimated walls in `ESTIMATES_CM` with basis and photo, `nominal_result` / `fit_warnings`, `m_eff_negative` still refuses; ceiling (11 b) not readable from the photos. |
| Codex 3a-ii plan check | Defer the planner to 3b. P2: the budget lacks the rear-axle yaw carried to the face; the region's yaw pivots on the face and the spread is in B's window axes; reserve the correction allowance; the raster margin must include the hit's own displacement and use the production radius; one rectangle for C everywhere. | Planner deferred; `d_start` x tan(tracker yaw); face-pivot corner bound in the face's axes; 10 mm / 0.5° floor frozen; `raster_margin_m` from the grid code; `c_region` as the registration region. |
| Codex 3a-ii plan round 2 | P2: the radius is taken at the measured hit (A2 step); the scan-pose bound needs an enforced speed, not the insertion cap; containment alone does not enforce the allowance. | Radius at rho + r, range + r until it settles, tested through `_marks` across the steps; rho with the operating cap and `sized_for` checked in 3b against the snapshot's own scans; 3b's check compares the correction against the frozen allowance separately. |
| Codex 3a-ii impl round 1 | P2: C rows shown registrable that the server refuses; drift in the observation's axes, the region in the registration's; the fixed point from the truth stops short of an A2 step. P3: tests bypass the setup wiring. | `Recognition.c_why` (+ the loop's `_c_region_why` as `c_preflight`) on the row, the record and the register; signed drift on the registered axes (80 mm / 10° → 13.9 mm test); the largest consistent read searched up to `max_mark_m` (2.83 m / 2.92 m test, `_marks` with the longest read); `build_setup`'s fit asserted, one C registration on the real layer's grid. |
| Codex 3a-ii impl round 2 | P2: capping the displacement search at `max_mark_m - range` misses a nearer point read at the marking range. | The cap moved to the range the bound is taken at; the search runs to `r_top / (1 - 2 sin(psi/2))`; a direct test past the cap and a `_marks` test with the cap between the near face and the far corner. |
| Codex 3a-ii impl round 3 | P2: a heading bound near 60° makes the search (and the offset table) kilometres wide; the 1 mm search can round a quarter-cell level up and clear the next cell. | The measured rear distance capped at `max_mark_m` + the largest LiDAR offset (`lidar_m`), which bounds the search; the largest consistent radius found by interval refinement to 1e-9 m; tests: 59.9° finite, 62.4 mm stays at the 62.5 mm level and the next cell stays OCCUPIED. |
| Codex 3a-ii impl round 4 | P2: a maximum exactly on a level boundary comes back 1e-9 m over and rounds a level up. P3: the age-table test hit the negative-distance check. | The last unresolved interval settles on the boundary under it when the radius there is not above it and rises less than the distance over the rest; 62.5 mm exact tie tested at several grid alignments; the age test uses an age past the table. |
| Codex 3a-ii impl round 5 | P2: the snapped boundary `3 x 0.0125` is 0.037500000000000006, which the quantizer puts on the next level. | `level_top(n, q)`: the largest float `ceil(r / q)` keeps on level n; 37.5 mm (just under and the exact top) tested at six alignments, failing on the old snap. |
| Codex 3a-ii impl round 6 | P2: the endpoint check does not prove the floats above the level top inconsistent; one ULP above 150 mm stays consistent and marks 162.5 mm. | `radii` in `_marks`' order (`e + bound + 2 rho sin(psi/2)`); the 64 floats above the top checked one by one before snapping; a searched case (150 mm, rho 0.93 m) where the top and its successor are both consistent keeps level 13, level 12 without the check. |
| Codex 3a-ii impl round 7 | P2: `_marks` computes the rear distance from map coordinates (2.0200000000000005 m for a 2.0 m return 20 mm ahead), over the helper's 2.02 m cap, and its radius rounds a level up. | `ROUNDOFF_M` = 1e-9 m added to the rear distance (map coordinates of 100 m give ~1e-13 m); stated rule: a radius tied with a level top within it counts on the level above (the round 4-5 exact-tie cases now take the level above; the just-under cases stay); a translated-pose regression through `_marks`, level 5 without the allowance. |
| Lead 2026-12-06 (3b) | Classification of five more gates. | `c_fork_clearance`, `past_forward_limit` refuse; `short_of_lift_minimum` warns as A (P5b 19판; Codex noted the 150 mm floor is a conservative proxy, not a proven tip); `depth_unknown` only without a nominal depth (`depth_estimated` + 0.06 m/s); hold expiry: stop, relocalize, same C at most twice. |
| Codex 3b plan round 1 | P1: C without `pocket["check"]` skips the residual-output check; P2: A-only start guards; the planning grid already suppresses the target; per-stage grids; approach gap lacks raster and stop margins; nominal odometry values decide refusals; C full-transport HIL input; P3: 11판 contract changes, `pose_out_of_range`. | C runs A's D5 path with `c_region` as the check's region and A's grid split (no new planner argument); refusals on measured values only, nominal terms warn; gap = max(physical, grid) re-planned; A-only start guards, C handoff with `D5_STILL`; HIL recognition fixture; a per-piece C insert write check; `insert_end_off_target` warning. |
| Codex 3b plan round 2 | P1: the exemption opened at the first-frame stand clears new occupancy on the C approach; a hold expiry after the transition cannot end with cargo free; P2: the retry needs its own start record; the C band leaks into extract; hit suppression vs raster exemption differ; depth-check coverage and the bypass toggle; the send window's motion; P3: stale lines, arrival yaw room. | Check registered at the stand, exemption opened at the transition after the `c_region` check with a zero-speed wait; hold judged before the transition (`cancelled`), after it the field recovery; retry moved to 3b-3 with its own record; per-stage grids (raw raster / raster with `exempt_region(c_region)` / `pose_rect`-suppressed for extract on); C always the bypass form with `c_region`, set by the C mission itself; `_possible_motion()` in the refusal; stale lines fixed, min(0.02, room - `e_rel`). |
| Codex 3b plan round 3 | P1: `_possible_motion()` and the current yaw do not bound the send window (the candidate DRIVE and steering); P2: the tick pose history is no `sized_for` bound and occupancy loses what `exempt_region` needs; the C bypass is rewritten every tick and misses the 0.06 m/s cap; a nominal `e_rel` narrows the arrival into a tracker end; P3: stale 3b-1 items. | Stopping envelope of residual + candidate output as B's transmit sweep, in `lateral_fits`, `insert_yaw_bound` and the reach; the C layer job returns the raw `GridSnapshot` and its placed scans' pose/age bound; C bypass from the consumed C confirmation and mission ID, fed to the check, `_speed_cap` and the record; arrival narrowed only by a measured `e_rel`, a nominal-only planning failure re-planned on measured terms; 3b-1 items point at the per-stage grids and the final gap rule. |
| Codex 3b plan round 4 | P2: the nominal `FitResult` (`e_along`, deck-depth proxy) still refuses through `not_ready` / `lateral_fits`; P3: two grid return contracts. | Two fit judgements: the nominal one warns only; the physical one (measured trial depth line, or the action's physical reach bound) alone refuses; boundary test; the layer job returns the raw `GridSnapshot` and each stage converts after its exemption. |
| Codex 3b plan round 5 | New P1/P2: none; P3: state reach and depth line as separate inputs. | Reach = the action's physical bound against the usable depth; a trial's depth line = the yaw term of `lateral_fits`. |
| Codex independent new thread (unwritten premises) | P1: newcomer in the exempted region; residual DRIVE after `arrived`; along reach only at the first write; no vertical fit; a C end before the P4 record. P2: support depth from the constant gap; what the retry restores; `c_raw` not bound to the install key; HIL skips the operating hooks. | R1 accepted as A's bypass risk (stated); R2 stand proved before the check; R3 reach on every write; R4 lift wait + entry height (measured refuses, estimated warns); R5 C gates after the durable record; R6 start depth from `face_odom`; R7 retry record as parent, none after field recovery; R8 read only on a full key match; R9 C builder branch, operating-hook rig. |
| Codex independent thread, re-review | R1-R3, R6, R8, R9 closed; P1 R4 judged on the commanded lift; P2 R4 wait does not clear itself; P1 R5 a common end or a failed record open before the record; P2 R7 retry not wired into the confirmation path, `slam_rear()` hold raise. | R4 measured fork top + lift bound, no wait; R5 states A's P4 window as C's contract unchanged (a change is P4's for A and C), tests the failed open on C; R7 retry record plugged into `registration_why`/`currency`, re-registration and confirmation, the `slam_rear()` raise classified; R8 `ignore_correction=False`. |
| Codex independent thread, re-review 3 | R5 scope (A's P4 window, P4's for A and C) accepted, R8 closed; P1 R4 the 3 mm is not a verified lift error; P2 R4 no sample since the last write; P2 R7 the send paths' hold reasons lose the retry. | R4 refusal on the measured sample + top against a measured entry, the 3 mm band an assumption that warns, the newest sample within `state_max_age_s` else no send; R5 restart boundary stated; R7 readiness and write-check hold expiry classified `hold_expired_before_insert` before the transition, a test per place. |
| Codex independent thread, re-review 4 | New P1: none. P2: R4 refusal could rest on the nominal blade top; R4 no usable lift sample while the link stays fresh; R7 the emergency paths end before the stand proof. | R4 refusal needs measured entry and blade top, else warn; no sample: warn-only case goes on with `lift_sample_unusable`, measured case waits then ends after 2 s; R7 end immediate, retry record issued only after `_still()`, tested per place. |
| Codex independent thread, re-review 5 | New P1: none. P2: the lift-sample timeout before the transition; a started frame cannot wait. | Ends by phase (`cancelled` before, `recovery_required` with the record after); the 2 s wait only for an unstarted frame, a started one takes the immediate path; tests for each. |
| Codex independent thread, re-review 6 | New P1/P2: none. | -- |
| Codex 3b-2 impl round 1 | P1: the envelope's curvature from the measured steering and the command misses a still valid earlier DRIVE, the axis moving after the STATE and its overshoot; `fit_check` turns the along error sideways at the current yaw only (44.70 vs 45.25 mm). P2: the first piece's region approval set before a byte went out; R3/R4 missing at the transition; item 7 rig without the real layer. P3: R1's field watch unstated. Agreed: (a) margin along only, item 7 on the rig. | Steering span over every target in force ± a nominal response error; budget at the stop pose's yaw and the plane's far side; approval bound to `_bytes_out`; R3 at the transition, R4 noted with `lift_sample_unusable`; item 7 and R5 tests on the real layer; C confirmation line and `bypassed` carry `d5_pocket`. |
| Codex 3b-2 impl round 2 | P1: a nominal 0.02 rad does not bound the real axis, and the host's command rate does not bound it either; a contact check needs a verified (S4) bound. P2: R4 on the receipt age; R9 with a depth source and item 8 on an unfinished piece untested. | Host rate cut removed; R4 on the acquisition age; rig wires `c_confirmed_region` as `real_run`; unfinished-piece continuation test with a control. |
| Codex 3b-2 impl round 3 | New P1/P2: none; the steering P1 stays as a disagreement for the lead. | **Disagreement, decided by the user (2026-12-06, through the lead): (가) the nominal ±0.02 rad with `steer_response_nominal`, replaced by the measured axis response after S4; the 0.06 m/s insert cap stays.** Implementation's case: lead rule 7a (an unmeasured input takes a stated nominal and warns, as `depth_unknown` → nominal depth), and the mechanical maximum refuses the first insert piece from a centred stand (0.016 rad over 44 mm, 26 mm of swing at 1.59 m), so C could not insert before S4. Codex's case: an axis response outside ±0.02 rad leaves the envelope, so a piece that can touch the pocket may pass; opening it before S4 is accepting that residual contact risk at low speed under field watch. |
| Codex 3b-3 plan round 1 | No P1. P2: the relocalization does not close mid-field (tape-start gap; operating ignores the bypass); the classification misses the `slam_rear()` raise, the `first_byte:` prefix and a later `link_stuck`, and the release reads the hold again; "differs from the end's generation" is not one relocalization, and the pending state needs the guards too; the stand check per STATE until the first DRIVE; the copied `pose_rect` is the old map's; the console never learns the automatic registration. P3: R7's "same serial" (a new serial is the contract); the retry text from the state, not the reason. | One mark from the four checks classifies the end, the release relocalizes by the reason; the end's exact generation closes in place (no tape gap) and binds; the pending record is guarded from the end; a still span per STATE until the first moving DRIVE; `pose_rect` drawn again, `rect` kept; `real_status.c_retry` and the console's take-over; new serial with the root serial as lineage; the line from the retry state. |
| Codex 3b-3 impl round 2 | No P1. P2: a tape declaration closing the generation re-registers on the tape seed; an immediate cancel of the retry keeps the last end string and makes another retry; a hold mark outlives the stop actually adopted (a console DISARM); the frozen map start after the submit refuses a standing C when the correction moves; the region's `correction` copied as the new one zeroes the allowance's drift. P3: the readiness test called the mark directly; no 1 -> 2 -> exhausted chain. | Bound only on that generation's confirmation, a declaration drops it; the end needs this mission's mark and a hold latch reason (readiness hold ahead of `link_stuck`); `_mission_start()` projects C's odometry stand per gate; the region's `correction` kept; tests for each, the readiness through the real evidence, and the chain. |
| Codex 3b-3 impl round 3 | **New P1/P2: none** (all five round-2 P2s closed, reproduced on the rig: the A end reason on a readiness hold of a half frame becomes `real:first_byte:send:slam:hold_too_long`, still a latch). P3: an immediate cancel leaves the last end's reason on the result (pre-existing, `commands.py` `_cancel`; the retry no longer reads it); the 2 cm test did not prove the retry's own first DRIVE. | The test now expires the first C on the approach and asserts the retry mission's first moving DRIVE (a mutant with the frozen map start fails it). The immediate cancel's stale reason is left to the core as a pre-existing display issue, recorded here. |
