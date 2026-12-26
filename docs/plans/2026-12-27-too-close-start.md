# A start too close to the pallet (the brief's cases C and D)

Lead 2026-12-27: on by default once the mock and the HIL pass.

**Before.** The way to the camera's stand keeps the truck off the pallet's rectangle grown by the error of the place it was
put (0.12 m, 15 degrees) and by the stop's reach. With the fork tips nearer than about 0.58 m to the pallet's face the truck
stands inside that already, and the search ended at once: `approach:invalid_start`. The operating mode could not begin.

**Now** (`real_b_back_off_m` 1.20, 0 = as before). Only where the search ends so:

1. The truck goes straight back until it is out, and the way is searched from there (`b_approach._backs_off`). Straight back
   the outline passes over the floor it stands on and what is behind it; what is behind is checked as on every way, and the
   LiDAR's permission and the stopping checks are unchanged. A pallet behind the truck is not backed into.
2. With something behind, the last straight to the stand may be shorter (0.15, 0.05 m instead of 0.30).
3. With too little room to come out, it goes as far as there is; the rectangle's near side and the stand come as much nearer
   (`clip_m`), never nearer than the pallet as it was put, grown by the stop's reach.

The adoption, the answer to a stop's replan and the check before each write leave out the pallet for that straight alone
(`b_approach.leaving`), and only while the wheels turn backwards. It is driven at the low speed. The warning is `b_backs_off`.
The lookahead does not turn the wheels before the end of that straight (`straight_first_m`), and once the truck has come that
far no correction brings the exemption back. A stop's replan keeps the stand and near side the installed way has.

**Mocks** (the operating mode, the truck's own model slowed as the Jetson; tips to face / aside; put down and home in cm):

| start | result |
|---|---|
| 5 cm | done, 527 s, home 3.6 |
| 20 cm | done, 528 s, home 4.0 |
| 20 cm / 45 cm | done, 498 s |
| 40 cm / 45 cm | done, home 2.3 |
| tips 8 cm in the pocket | done, 470 s, home 4.0 |
| D: 20 cm, something 0.30 to 0.75 or 2.0 and 2.5 m behind | refused before it moves: the place on the map is 5 cm and 3 degrees off, the stand is on that place's axis, and no way comes up to it in the room. The next change reads the pallet from as far back as there is room and asks again (`2026-12-27-too-close-read-first.md`) |

One pallet carried four times between two places (second and fourth back, before the third turned 8 degrees by hand): four of four
done in 395, 327, 365, 287 s; put down 2.8, 4.3, 2.5, 4.4 cm and at most 0.25 degrees off, home 2.2, 2.7, 2.8, 3.1 cm: no growth.
