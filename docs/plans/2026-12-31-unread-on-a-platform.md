# A pallet on a platform that is not read is gone to once more too

`2026-12-30-unread-goes-back-once.md` left out a pallet on a platform: after five looks that read nothing the round ended there for a person, the forks up.

- `pallet_go.py`: the truck backs straight to where the forks were raised, and on until no blade is within 8 cm of a platform drawn on the map, by the newest
  place the map gives it (while it gives none: by the pallet's place). Where there is no room for that it ends for a person as before, the forks up.
- `pallet_round.py`: the forks go down as the stage `ready`, then `goto`, `raise` and `in` are done again. Cut anywhere, or begun again by a person, the round
  knows the forks are still to come down. Once in a call, as on the floor.
- `pallet_ready.py`: it lets them down without a look: before a platform the camera may take its top for the floor.
- Found on the way: the console link cut for a moment in a drive over the map ended the round. The check of the wheels took the lease of the round's own drive,
  kept by the console, for somebody else's.

## Review (Codex, two rounds)

- First: the forks let down inside the align left the round believing they were up (P1); in an aisle they could come down over a corner of the platform (P1);
  a backing leg that ended short called a person (P2). This form comes of these.
- Second: the place read again after each leg, legs without a limit while they get on, and the HIL looks at both blades and at how low they came between.
- Not taken: the 5 cm back that `ready` rolls on a console started anew, against a wall close behind in an aisle: it is what every round begins with.
- Left, older: a loaded drive whose goal was changed to fit, cut by the link, is not taken up again (`pallet_put.py`); a press down goes on while the current's
  record is late (`pallet_ready.lower`).

## Checked

- `test_a_pallet_on_a_platform_not_read_is_gone_to_once_more_with_the_forks_down`: read at the second time, the round ends at home, 41 s of it spent on the second time
  (`in` that read nothing 19 s, forks down 6 s, goto 4 s, raise 11 s). Never read: it ends for a person before the platform, the forks up.
- The other tests of that run of `test_pallet_round_hil.py`, 12 cases in all, passed.
- Not tried on the truck.
