# The load's pose on the forks, kept from C's reading (2026-12-23)

Lead, 2026-12-23: when the real C ends its insert, keep how far aside and how turned the load lies; a run that carries on
reckons the load's outline and the drop place with it, and may then go straight in too. No value, or one not believed: as
today.

## 1. Today

- `MissionCore._pallet_at` composes the truck with `obstacle["pallet_rel"]`, else with the nominal seat
  (`inserted_offset_m` ahead, centred, square). `pallet_rel` is written by `known_transition`, which the real truck never
  runs (`RealLayer.known_enabled = False`): on the truck it is always the nominal seat.
- `SyntheticMissionGeometry.loaded_footprint` is the pallet's nominal rectangle at that seat. The transport search, the
  delivery straight, the drive permission (`RealLayer.loaded`) and the docking all read it.
- The rear axle's drop pose is the destination back by `inserted_offset_m` along its own heading (`site_poses`): a load
  20 mm aside on the forks is put down 20 mm aside, one turned 2 deg is put down turned 2 deg.

## 2. The value

At `insert -> lift`, on the real truck, for a C mission: `rel = inv(rear_odom_now) o pallet_odom`, the pallet as C's
registration read it and the wheels since -- both in odometry, no SLAM correction in between. Kept in `MissionCore.load_rel`
with its parts (`aside_m`, `turned_rad`, `along_m` past the nominal seat, the travel since the reading, the registration's
serial), written to the record (`{"t": "load_pose", ...}`) and to the mission's state. Cleared where the cargo's load
becomes `none` or `unknown`, and at a new mission without a load.

Believed only when
- the registration is this mission's own C and the odometry has not been replaced since (`odom_gen`);
- both blades fit their openings there: `fork_trial.insert_gap_m(rel) >= 0`. The forks are in, so a pose in which they
  would stand in a block is a wrong pose;
- it lies at most `LOAD_ALONG_MAX_M` = 0.05 m from the depth the insert was planned to.
Not believed: the nominal seat, a warning `load_pose_not_kept` with the reason, the run goes on.

## 3. What reads it

One place each, so that the nominal seat gives today's numbers bit for bit:
- `_pallet_at`: `load_rel` before the nominal seat (`source: "c_reading"`), so the outline before the lower and the
  put-down pallet of the return follow.
- The loaded outline: the smallest `Footprint` (symmetric about the axis) that covers the pallet at `rel`:
  half width `|aside| + W/2 cos + D/2 |sin|`, front `x + D/2 cos + W/2 |sin|`, never less than the unloaded one's.
  `SyntheticMissionGeometry` gets `load_rel` (default None, left out of a record while None).
- The drop: `site_poses` of a *destination* gives the axle poses for the pallet itself to end on the destination:
  `destination o inv(rel)`, predelivery and withdrawn along the axle's own line. The pickup's poses are unchanged.

## 4. When the route is planned

C's mission plans its whole way before the insert. The straight way in knows its offset then (the pallet as registered
against the stand on its own axis), so the plan is asked with that `rel`. At the insert's end the kept value replaces it:
- the permission's outline from that tick on;
- the plan stays when the drop it leads to is within `DROP_KEEP_M` = 0.02 m and 1 deg of the kept value's (the seat
  tolerance of `cargo.deliverable_as_carried`); past it the transport is asked again after the extract, where the release's
  replan already asks one, with the kept value.

## 5. Order

- PR 1: sections 2 and 3, the record, the plan asked again (4). C's own plan (not straight in) uses it as well.
- PR 2: `_c_straight_in` no longer asks for `s10_stop_at_lift`; its plan is asked with the offset it takes.

Not in it: the known-pallet layer on the truck; a reading of the load after the lift (the camera is 374 mm behind the tips
and sees the load's face only as a wall); a pallet that slides on the forks while driven.

## 6. Done when

- Unit: the nominal seat gives today's plan, outline and drop exactly; 20 mm / 2 deg puts the pallet itself on the
  destination; each reason for not believing; the permission's outline after the lift.
- HIL: a full transport with the pallet 15 mm aside and 1 deg turned, straight in, ends with the pallet within 20 mm and
  1 deg of the destination by the bench's truth, and the same run without the value for comparison.

## 7. Reviews
