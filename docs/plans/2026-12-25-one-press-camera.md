# Operating mode: one start, read by the camera (2026-12-25)

The operating mode had the camera's way in already: a far look (B), a drive to the pallet's front, a near look (C), then the insert, the
carry and the drop. Each step took its own presses, so the first-start sheet put the camera aside (`d5_pocket`) and trusted the place
drawn on the map. This joins the steps under one [시작].

## The way

1. **The place on the map is the first registration.** Placing the pallet registers a B candidate from its map pose (`from_map`, no
   votes). It takes the truck to the pallet's front and nothing else. It is made again by itself when the stand, the position or a stop
   ends it, while no mission runs. An observation the operator asks for themselves takes its place as before.
2. **One confirmation covers the whole job.** `b_confirm.goes_on` is shown with the relook's moves; `operator_start` carries
   `goes_on: true` with `relook: true`. Without `--c-relook on` neither is offered and the run works as it did. The launchers pass
   `--c-relook on`.
3. **At the front the loop looks by itself.** The C search window around a map-registered pallet is ±0.30 m and ±20° (a B registration's
   stays as it was). The pose the insert uses is the C read alone, never the map's.
4. **It goes in on a read** by the usual requests: rearm, register the candidate, operator start, submit. Each is judged as a person's
   would be. A refusal that passes by itself (`GO_WAITS`) is asked again for 30 s.
5. **Not read:** once more from the same stand, then the two straight moves (0.10 m, 0.20 m the other way) with a look after each.
6. **Still not read:** the reason on the page, state `person`. The run stays up. With the pallet put right, one press looks again and goes
   on (`recognize` with `goes_on`). The vehicle does not go on by itself after this: hands may still be at the pallet.
7. A redrawn way to the front (`b_plan_changed`) is taken again for up to 120 s without a press.

STOP, the emergency stop, a lost lease, a new relocalization and an odometry break end the joined start, as they end any start.

`place` with `camera: false` ("카메라 없이 시작"), forks already in, or typed gaps keep the old way from the map's pose alone, with the
`d5_pocket` bypass that way needs. A pallet above the floor also keeps it.

## The camera while driving

The operating run reads frames only for a look it was asked for: the three reading processes get nothing else, and only those windows are
recorded. The stream itself stays open the whole run (640 × 480 at 15 Hz, one copy into a 2 s ring), so the cycle with the camera on is
measured on the truck, standing, before the first drive.

## Checks

- Loop, placement and page: `tests/unit/live/test_real_loop_one_press.py`, `console/web/test/placement.test.mjs`.
- Whole job on the bench with one start (`tests/integration/test_real_run_operating_one_press.py`): the place on the map right, and off by
  (−5 cm, +5 cm, +3°), (+5 cm, −5 cm, −3°), (0, +5 cm, −3°), (0, −5 cm, +3°). The sideways and turned errors at the lift are recorded.
- The bench's camera readings are made from the simulated pallet, so the bench says nothing about the camera's own mount. That was
  compared on the truck's recorded depth frames ([record](../validation/2026-12-25-operating-near-read.md)).
