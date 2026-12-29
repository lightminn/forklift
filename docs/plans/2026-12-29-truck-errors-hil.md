# The truck's errors in the mock

The mock operating run (HIL) stands on a model whose wheels, LiDAR and camera do not err. The truck's evening of 2026-12-28 took
618 and 918 s for its two rounds, the mock 347 and 354 s. This puts the truck's own errors into the mock, each by a seed and each to
be left out alone (`FK_OFF`), and drives those two rounds again: `tests/integration/test_truck_night_hil.py`.

| Error | In the mock | Where from |
|---|---|---|
| The wheels' heading while turning | true pose = the model's, turned 0.035 of the turn, 0.52 degrees a metre backwards, and a wandering a 0.25 m, a third of it kept: 0.18 degrees where the wheels turned the truck less than 0.1 degrees over the 0.25 m before, 0.27 to 0.3 degrees, else 0.30 | one run, 2026-12-28 23:10: its gyro against its wheels over 118 pieces of 0.25 m (24 of them straight, 13 between, 81 turning). `FK_WANDER=all`: 0.30 everywhere, as it was first |
| The deck read as the forks go in | its middle, 14.75 cm behind the face: one of the seven ways in of that day drawn by the seed, its difference from the map a centimetre of way, and 1.2 mm from one read to the next; its turn 1 degree to one side; none from 20 cm in on | the seven ways in read again, `deck_mid_20261228.json`. A constant offset of the camera from the forks cannot be told from the records: `FK_DECK_OFF_MM` (supposed) |
| SLAM's answer | 0.20 to 0.36 s old, its noise by the self-match | the same run |
| The LiDAR's mounting | 1.2 degrees on the old configuration, 0 on the candidate | the wall fit of 2026-12-28 |
| The camera | a look's votes, place and seconds drawn from the 36 looks at the truck's own distances; with `FK_OFF=whole` the new reading's error, one for a stand and a little a look | `docs/validation/assets/2026-12-29-truck-errors/` |
| The drive wheels at a creep | dry friction 0.06 and 0.08 of duty, stopping dead under 0.2 rad/s | `docs/validation/2026-12-22-low-speed-start/README.md`, the hand survey of 2026-12-23 |
| The person | is there and answers a call after 5 s | assumed |

Read out of the same day's records and not put in yet (`ticks_link_stops_20261228.json` there):

| | 20:52 | 21:19 | 23:10 (the control on its own cores) |
|---|---|---|---|
| A tick while driving, ms: middle, 1 in 100, longest | 40, 60, 80 | 40, 60, 65 | 20, 40, 61 |
| Of them over 60 ms | 178 of 26,566 | 87 of 12,548 | 5 of 35,485 |
| Between two STATEs, ms: 1 in 100, 1 in 1000, longest | 45, 61, 164 | 41, 60, 156 | 41, 59, 124 |
| An IMU sample's lateness, ms: 1 in 100, longest | not recorded | not recorded | 39, 41 |

Stops after a permit let go (16, from 0.03 to 0.13 m/s): 0 to 9 mm, 0.10 to 0.24 s. The stop model asks 53 mm from 0.125 m/s.

From the days before, where they are written: the steering's play and its table, 0.46 degrees rms at the wheel, over the legs of a drive
1.8 degrees rms of heading (`docs/validation/2026-12-22-steer-table/README.md`); the wheels' place, 0.55 m and 9 degrees off after
8 m on 2026-12-22 (`docs/plans/2026-12-23-c-start-from-stand.md`); the LiDAR's and the board's own values
(`docs/validation/2026-12-24-mock-against-truck.md`).

Not in it: the steering's play and lag beyond the board model's, a pallet that slips as it is put down, the trailer, gaps of the link, late IMU
samples, the Jetson's own load. The mock stays easier than the truck; each table of its results says so.

What the rounds are judged by: within about half as much again of the truck's refusals, looks and stands (lead, 2026-12-29). Then it is
used, not refined.

## The scenes

`tests/integration/test_truck_scenarios_hil.py`: the assignment's four cases (straight, aside, too near, too near with something behind)
and what a room does to them -- walls 30 cm from the drop or the start, a pallet 10 to 20 cm and 10 to 15 degrees off its place on the
map, one pushed 3 cm after the look, a person before the truck for 12 s or two minutes, the operator's page gone for 40 s, something
before the pocket for three looks, one pallet there and back and there again, the narrow aisle from 2.3 m. The distances come from no record; they are
chosen. Both files are `slow`: they run where they are named. By default the camera reads the whole pallet and its gyro turns with the
truck (`FK_GYRO=0`: it says 0 on and on and the truck goes by its wheels). Each scene's row says how long the way went by each.

Each row tells the narrowest room between a blade and a leg (`fork_room_mm`; 46 mm in the middle), beside whether the job was finished.

Round 3 (2026-12-29, two seeds, by the wheels: the scenes' gyro was not joined yet): 41 jobs of 41 ended complete, nobody called, 146 to 319 s,
the longest stand 45 s (the first way beside a wall). In 3 of the 41 a blade went through a leg; the first count did not look for it.
What was done about that: `2026-12-29-lines-up-again.md`, and the gyro through the insert in `2026-12-29-gyro-held-heading.md`.
