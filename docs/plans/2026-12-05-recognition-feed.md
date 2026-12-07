# Recognition feed on the real run (prerequisite of PR bundle 3)

Date: 2026-12-05. Owner: 실차-인식. Assigned by the lead after the pipeline's Codex review of the refusal table
(main 4843e700): the real assembly gives `RealLoop` no recognition and its sources no depth, so the B/C recognition
judgements are reached only by rigs, HIL and replay. This plan connects the D435i owner's frame ring to the loop's
recognition on the operating real run. Bundle 3 (`2026-12-05-recognition-attempt.md`) follows it.

## 0. What exists (main 4843e700)

- `tools/real_autonomy.py` holds the D435i owner when `--imu-device` is given (5b-2b); with `camera_owner.yaml` the
  owner builds `FrameRing` (`owner.ring`, 5b-1). The ring keeps a stream only with an approved delay bound
  (`depth_bound_ns`), else every frame is `diagnostic` and `window()` gives nothing.
- `RealLoop(recognition=Setup)` (10b-1) runs the whole still-observation path; `real_run.assemble` passes nothing.
- `Setup` needs `ring`, `ranges` (`recognition_range(pid) -> (Range, revision, b_observe_rear)`), `spec` + hash,
  `decision` + config hash, `rear_offset_m`, `mount_now`, `params`, a worker.
- The worker's `read` takes perception scenes (`SceneInput`: metric depth, `PinholeIntrinsics`, `base_from_optical`);
  the ring gives `z16`, `depth_scale`, `intrinsics` dicts. No adapter exists.
- `depth.yaml mount.base_from_optical` is null until `tools/real_calibrate.py camera-mount` (B6).
- ⑧'s `site.yaml recognition_range` (pipeline) does not exist; the S10-A config has the approved pallet placement
  (`check_pallet_pose`).
- The real D5 depth pocket check stays on its bypass (7e-2b on hold, lead 2026-11-26). This plan does not open it.

## 1. Changes

New module `src/forklift_core/live/real_recognition_feed.py` (this line's file):
1. `RingAdapter(ring, clock)`: the 10b-1 ring protocol over the real `FrameRing` (Codex feed round 1 P1-1).
   `window(t0, t1, n)` -> `ring.window(t0, t1, n, clock())` with provisional frames allowed (item 7), wrapped as a
   `Window` whose `t_first_ns` / `t_last_ns` are the first frame's `t0_ns` and the last frame's `t1_ns`, the token,
   the ring's `mount_record` and the frames; `token_valid` -> `still_valid`; `commit_if_valid` passes through and marks
   the call (`_in_commit`), so a `token_valid` from inside the commit answers True without taking the ring's lock again
   -- the outer call has just checked the same token under that lock (round 1 P1-3: `_register_locked` ->
   `candidate_why` -> `token_valid` re-entered the non-reentrant lock and would deadlock the loop once registration
   opens).
2. `scene_from_frame(frame, base_from_optical)`: one ring frame -> `SceneInput` (z16 x depth_scale, 0 -> NaN,
   intrinsics from the frame). `depth.yaml mount.base_from_optical` is already base_link <- optical (4x4, at the
   lift's lower stop) and is used as it is -- no `OPTICAL_TO_BODY`, no rear offset (the worker applies that); base_link
   is the URDF's, `base_z_m` above the floor (`tools/real_calibrate.py run_check`), and the perception scenes take z
   from the floor, so `base_z_m` (read from the chassis URDF as `chassis_frame` does) is added to z. A frame with
   non-zero distortion coefficients is read as a pinhole and its largest pixel shift (`real_depth.distortion_shift_px`)
   recorded as the warning `distortion_px` (round 1 P2-5).
3. `rides_lift: true`: the observation's lift height above the reading the mount was measured at is added to z
   (round 1 P2-1: a wrong height moves the floor out of the 30 mm floor band and the candidate vanishes). The adapter's
   `window` reads `lift_now()` (the loop's `_measured_lift`, the STATE lift) on the tick it assembles the window -- the
   still window holds the lift constant, not at the bottom -- and stamps it on every frame it returns (`lift_m`, kept
   with the frames in the frozen record and read by the worker from them; no `View` / `Frozen` change). The reference
   is the STATE reading where camera-mount measured the camera: `depth.yaml mount.lift_at_measure: lower_stop`, turned
   into `-backoff / counts_per_m` at the feed's start from the measured `turns_per_m`
   (docs/plans/2026-12-07-camera-mount-lower-stop.md), applied only to a homed STATE. Otherwise the reference is
   taken as 0 and warned: `lift_reference: not_homed` (the v4 abs_axis lift, before L2's homing),
   `lower_stop_unscaled` (homed, but `turns_per_m` not measured), `unrecorded` (no `lift_at_measure` in the file)
   (round 2 P2-1). No
   reading while `rides_lift` is true -> the window is not given, the observation ends `frames_short` with
   `lift_unknown` in the warnings.
4. The mount: the identity (`mount.record` sha12, what the ring stamps and `mount_now()` returns, compared as today)
   and the transform (frozen at assembly with it) are separate values; the worker's `read` gets the transform from the
   assembly's snapshot, never from `mount_now()` (round 1 P2-1). Unmeasured mount (`base_from_optical: null`):
   recognition stays off for the run, `mount_unmeasured` in the run log; a mount record whose serial is not the opened
   camera's: `mount_other_device` (round 2 P2-2, as C7 compares).
5. `PlacementRanges`: built once at assembly from the parsed inputs (round 1 P2-3): the range centre and yaw =
   `check_pallet_pose` (the S10-A approved placement; the bundled pallet's 42 cm entry face), half widths from
   `decision.range_half_*`; `b_observe_rear` = the centre moved back along the insertion yaw by
   `spec.deck_depth_m / 2 + b_observe_distance_m` (the lens), then by the camera's base_link xy rotated by the yaw and
   by the rear -> base_link offset, each once (round 1 P2-2). It is a guide: `request()` does not compare it with the
   truck, the worker checks the measured lens -> face distance (bundle 3 makes that a warning). `revision` = an int
   from the sha256 of (map id, pallet id, the computed range, `b_observe_rear`) -- `Frozen` takes `int(revision)`.
6. `make_setup(...)`: the spec from `bundled_pallet_measurements.yaml` (provisional fields as they are; bundle 3), the
   decision and params from `recognition_bundled.yaml`, `n_b` / `n_c` from the decision's `n_b_frames` /
   `n_c_frames` (not `Setup`'s defaults), refused at assembly when above the ring's capacity (round 1 P2-5); a config
   that does not parse -> `recognition_off:<reason>` and the run goes on. The thread `Worker` is registered on
   `sources.closers` right after it is made, ahead of the camera's closer; a join that times out goes to
   `workers_late` (round 1 P2-4).

Ring (pipeline's files, done here by agreement, section 3):
7. Unapproved delay bound: today every frame is `diagnostic` and `window()` gives nothing (round 1 P2/P1-2: with the
   shipped configs not one frame arrives). With no approved bound the stream uses `depth.yaml
   provisional_delay_bound_s` (colour: none -> unpaired) and keeps the frames marked `provisional`; `window(...,
   provisional_ok=False)` keeps today's answer for every other caller and the recognition adapter passes True. The
   recognition result carries the warning `ring_bound_provisional` with the bound used, in `real_status` and the run
   log. The ring's other judgements (gaps, clock anomalies, loss, camera generation) apply unchanged, except that a
   delay spread past the provisional bound (a guess) cuts the generation instead of ending the ring, and the largest
   excess is recorded with the warning (round 2 P2-3). Distortion that cannot be evaluated (a non-Brown model) is a
   warning with the model's name (round 2 P2-4). The warnings reach `real_status.recognition.warnings` through
   `Setup.warnings` and the run log's `recognition_feed` event at assembly; per-observation warnings in the observation
   result come with bundle 3's result record. The IMU timing approval / C7 path is not touched.

Pipeline files (agreed, section 3):
8. `real_run.RunSources.recognition` (a `Setup` or None) and `RealLoop(recognition=sources.recognition)`.
9. `make_real_sources(..., owner=None)`: an owner with a ring -> `make_setup`; no owner or no ring -> nothing loaded or
   started, `recognition_off:no_ring` in the run log.
10. `tools/real_autonomy.py`: `owner=held.owner_hold.owner` when the owner is held (step 5b, before `make_real_sources`),
    else None.

`approved` stays `not operating` in this PR: opening B/C registration on the operating run is bundle 3, after this
wiring (lead 2026-12-05).

## 2. Tests first

- `RingAdapter` on the real `FrameRing` (fake owner only): a window's times and token; `token_valid` inside
  `commit_if_valid` does not deadlock (a thread with a timeout); provisional frames given to the adapter, not to a
  default `window()`.
- `scene_from_frame`: a z16 frame of known geometry with a known mount gives the floor at z = 0 and the face where it
  was put; 0 -> NaN; non-zero distortion read with the warning; `rides_lift` adds the lift.
- `PlacementRanges`: centre, yaw, half widths, `b_observe_rear` against a hand calculation; the revision changes with
  the mount, the deck depth and the placement; an int.
- End to end: `make_real_sources` with a fake owner and a real `FrameRing` fed rendered bundled frames (a test spec
  with measured fields, round 1 P3) -> `recognize` -> a candidate in `real_status` (HIL-style loop, observe-only on
  operating); with the shipped spec the frames reach the worker and an observation result comes back. No owner -> no
  worker thread, `recognition_off:no_ring`. Worker closed by the closers.
- Existing `test_real_run*`, `test_frame_ring*`, `test_d435i_owner*` unchanged.

## 3. Coordination with the pipeline

Agreed with 실차-전체-파이프라인 (2026-12-05): this PR goes first and the pipeline rebases. Its next PR (④a, scan
receiver) does not touch `RunSources` / `make_real_sources`; the transport-mission wiring overlaps only on the
`RealLoop(...)` call. Items 4-6 and the ring's provisional-bound option (`frame_ring.py`, `d435i_owner.py`) are done
here. The option must not touch the IMU timing approval / C7 path (5b-2b). The owner is held in step 5b
(`tools/real_autonomy.py` ~387), before `make_real_sources` (~492).

## 4. Self-review

- Codex round 1 (plan, new thread): P1 3 (the ring's real API differs from the 10b-1 protocol; with the shipped
  configs no frame is kept, so the provisional path is part of this PR; `register` re-enters the ring's lock), P2 5
  (mount identity vs transform and the lift height; `b_observe_rear` and the placement as a guide; an int revision over
  the computed inputs; the worker's closer and the no-owner path; frame counts from the decision and distortion as a
  warning), P3 1 (a measured test spec). All taken: items 1-7, 9 and section 2.
- Codex round 2: no new P1; P2 4 (the lift reference and passing the frozen height to the worker; the mount against
  the opened camera's serial; a spread past the provisional bound must not end the ring; the distortion exception and
  where the warnings go), P3 1 (C's stop distance in the revision). Taken: items 3, 4, 5, 7; the lift reference stays a
  warning until the calibration tool records it (follow-up).
- Codex implementation round 3: no new P1; P2 6 (another token inside a commit waited on the ring lock; the
  provisional ring changed every owner's diagnostic counts, so only the operating run's owner turns it on; the optional
  feed's failures and imports could refuse the run, and its setup sat outside the closers' scope; the config hash and
  the base height re-read files prep had judged; an all-zero mount projected onto a rotation; the warnings never reached
  the run log), P3 2 (one `sys.path` place; an operating-path test). All taken except the `sys.path` note (conditional,
  kept).
- Codex implementation round 4: no new P1; P2 2 (an earlier observation's frame warnings on a later one without
  frames; import failures outside the handled scope), P3 1 (the loop test on the operating run). All taken.
- Codex implementation round 5: no new P1/P2. P3 1 left as a follow-up: an observation that ends (`stop_ended`)
  before its first window still shows the previous one's `lift_unknown`; candidates are not affected.
