# The load's pose on the forks after the real C's insert (2026-12-23, cut down 2026-12-24)

When the real C ends its insert, how far aside and how turned the load lies on the forks is known from C's reading and the
wheels since. The first version of this plan (dd14bfa7b) reckoned the load's outline and the drop place with it. Two
independent reviews refused that version and the lead agreed on 2026-12-24 to do only the two steps below.

## 1. What is done

1. **The value is recorded, nothing reads it.** `state["c_mission"]["insert_end_fit"]["load_rel"]`: the pallet's centre from
   the rear axle at the insert's settled end, `inv(rear_odom) o pallet_centre(face_odom, deck_depth)`, both in odometry.
2. **A run that carries on may go straight in as well** (`docs/plans/2026-12-23-c-near-read.md` 5) where the load will lie on
   the nominal seat: within 20 mm along and across and 0.02 rad (`cargo.on_the_seat`), the limit a load carried on after a
   cancel is delivered under. Off it (`load_off_seat`) the way in is C's own as before, never a refusal. For the bundled
   pallet the room beside the blades (20 mm) and the insert's own checks are met by less than that already.

The outline, the permission and the drop place stay reckoned with the nominal seat, so the pallet may be put down up to
20 mm and 0.02 rad off the destination by this alone.

## 2. What waits for truck records

Moving the drop by the recorded value, and an outline that follows it. The correction would be 20 mm at most, and the reading's
scatter (10 / 15 mm, 1.5 deg in `recognition_bundled.yaml`) and the odometry since (nominally 10 mm, 1 deg) are as large;
neither is measured on the truck, nor whether the pallet moves while the forks go in and lift it. Whoever takes it up starts from
these findings:

- `other_pallets.load_part` has its own centred rectangle: the outline alone does not reach the check against other pallets.
- `RealLayer.footprints` gives one shape both for what is checked and for what is exempt as the truck itself: a wider
  outline exempts more cells.
- The extract leg is driven as planned before the insert: it has to be judged again from the real stand and the new outline.
- The transport is asked again anyway before it starts (`live_leg`), so no threshold of its own is needed for that.
- `fork_trial.insert_gap_m` takes the crossing at the face plane, not the centre's offset.
- The value has to live as long as the cargo's state does (a loaded start keeps it, `none` and `unknown` clear it).
- A HIL that ends within 20 mm and 1 deg passes without the correction as well: it needs a case that fails without it.

## 3. Reviews of the first version

| Reviewer | Result |
|---|---|
| Codex, against the code | 3 P1 (other pallets, the exempt shape, the extract leg), 4 P2 |
| agy (Gemini Neon High), unwritten premises | not as written: the error is as large as the correction, the pallet may move on the forks |
| Own check of the figures | the scatter and odometry terms above; the 22-37 mm reading error of `READ_FAR_M` is along the way in, not aside |
