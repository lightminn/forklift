# In an aisle the usual search gets time enough

2026-12-31. `planning/spot_turn.py` (`search`), `tools/goto_drive.py` (`NARROW_FIRST`).

## What happened

Mock aisle of 1.98 m: after the put the way home was not found in 120 s, three times over from the same place, and the round ended there. Searched for
again from that place on UBAI, each of the three steps of clearance has a way: the usual search finds it in 3.9 to 5.4 s. Of the 60 s of one asking it had
been given 1.5, 2.4 and 6.0 at most, a tenth of each step's share, and turning on the spot, tried next, used up the rest without finding one.

## The change

In an aisle or trailer goal's own steps the usual search has half of the step's share, 10 s at most, before the others. Elsewhere, a tenth as before. A place that
has only a turn on the spot waits up to 10 s longer for it in each step. Nothing about the distances kept is changed.

The client may look for a place for 120 s and the round's tool waited 120 s for its answer: it gave up just before and asked the same again. It waits 150 s now,
for the front of a pallet and for the place to put.
