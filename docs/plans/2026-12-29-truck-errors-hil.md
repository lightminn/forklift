# The truck's errors in the mock

The mock operating run (HIL) stands on a model whose wheels, LiDAR and camera do not err. The truck's evening of 2026-12-28 took
618 and 918 s for its two rounds, the mock 347 and 354 s. This puts the truck's own errors into the mock, each by a seed and each to
be left out alone (`FK_OFF`), and drives those two rounds again: `tests/integration/test_truck_night_hil.py`.

| Error | In the mock | Where from |
|---|---|---|
| The wheels' heading while turning | true pose = the model's, turned 0.035 of the turn, 0.52 degrees a metre backwards, and a wandering of 0.30 degrees a 0.25 m, a third of it kept | one run, 2026-12-28 23:10 (one evening's value) |
| SLAM's answer | 0.20 to 0.36 s old, its noise by the self-match | the same run |
| The LiDAR's mounting | 1.2 degrees on the old configuration, 0 on the candidate | the wall fit of 2026-12-28 |
| The camera | a look's votes, place and seconds drawn from the 36 looks at the truck's own distances; with `FK_OFF=whole` the new reading's error, one for a stand and a little a look | `docs/validation/assets/2026-12-29-truck-errors/` |
| The drive wheels at a creep | dry friction 0.06 and 0.08 of duty, stopping dead under 0.2 rad/s | `docs/validation/2026-12-22-low-speed-start/README.md`, the hand survey of 2026-12-23 |
| The person | is there and answers a call after 5 s | assumed |

Not in it: the steering's play and lag beyond the board model's, a pallet that slips as it is put down, gaps of the link, late IMU
samples, the Jetson's own load. The mock stays easier than the truck; each table of its results says so.

What the rounds are judged by: within about half as much again of the truck's refusals, looks and stands (lead, 2026-12-29). Then it is
used, not refined.
