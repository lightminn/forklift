# camera-mount: the lift reference of a riding camera (2026-12-07)

Lead order 2026-12-07 ② (after the real D435i offline run, #787), approved direction (c). Small PR, no hand work.

## Problem

The recognition feed places a camera that rides the lift at `mount + (STATE lift − lift reference)`. The reference
was meant to be `depth.yaml mount.lift_at_measure_m`, which nothing wrote, so every observation warned
`lift_reference: unrecorded` and took the reference as 0.

- **When camera-mount runs.** It already accepts a riding camera only at the lift's lower mechanical stop
  (`--lift-at-bottom`, `lift_not_at_bottom`). On the hardware day it runs in row 0, before S1. There is no MCU link
  then, so no STATE lift is read at measurement time.
- **Why the reading at the stop is not 0.** The homed origin is not the stop. The firmware takes the settled count
  after the homing backoff above the floor stop (lift plan 2.3: `origin` = the settled count; the bench `HomeSettings`
  backoff is 0.5 motor turns = 2048 counts). The STATE reading at the stop is therefore `−backoff / counts_per_m`.
- **Why no number is written at measurement time.** `counts_per_m` comes from `turns_per_m`, which is measured in S3,
  after row 0. With the provisional 4.0 turns/m the stop would read −0.125 m, which is far from real.

## Change

1. `camera-mount` writes `mount.lift_at_measure: lower_stop` for a riding camera, and `null` for a fixed one.
   `invalidate-mount` clears it. `depth.yaml` carries the key with a comment.
2. When the feed starts, `real_recognition_feed.lower_stop_reading_m(vehicle.lift)` gives
   `−HomeSettings().backoff_counts / lift.counts_per_m`. It does so only when `turns_per_m` is measured, and returns
   None otherwise.
   - `mount_from_depth(..., lower_stop_m=)` uses that value as `Mount.lift_ref_m` when the record says `lower_stop`.
   - Any other value of the key is refused (`lift_reference_unknown`), and recognition turns off.
3. Warnings, one line each, and the run goes on:
   - `lift_reference: lower_stop_unscaled`: measured at the stop, but `turns_per_m` is not measured yet. The
     reference is taken as 0.
   - `lift_reference: unrecorded`: a record from before this change.

## What stays

- **Settle overshoot.** The settle may overshoot the backoff by a few counts (sub-millimetre at a realistic scale).
  C11-a measures origin repeatability, so this is not corrected here.
- **The nominal mount.** It is the model's mount at lift 0, has no record, and keeps its own `mount_unmeasured`
  warning. It is unchanged.

## Tests

- `tests/unit/tools/test_real_calibrate.py`: the key is written by camera-mount and cleared by invalidate-mount.
- `tests/unit/live/test_real_recognition_feed.py`:
  - the frame height is `lift − (−backoff)`;
  - an unscaled lift warns;
  - an old record warns;
  - an unknown key is refused;
  - `lower_stop_reading_m` returns None while the scale is unmeasured.
