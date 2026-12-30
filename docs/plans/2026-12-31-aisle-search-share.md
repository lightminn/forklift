# In an aisle the usual search gets time enough

2026-12-31. `planning/spot_turn.py` (`search`), `tools/goto_drive.py` (`NARROW_MORE`).

## What happened

Mock aisle of 1.98 m: after the put the way home was not found in 120 s, three times over from the same place, and the round ended there. Searched for
again from that place on UBAI, each of the three steps of clearance has a way: the usual search finds it in 3.9 to 5.4 s. Of the 60 s of one asking it had
been given 1.5, 2.4 and 6.0 at most, a tenth of each step's share, and turning on the spot, tried next, used up the rest without finding one.

## The change

In each of an aisle goal's three steps the usual search has its tenth, then the ways of one curve are tried as before, a second or two; where those have none the usual search
has half of what is left of the step, 10 s at most, before the longer joins. Elsewhere, trailers and the operating mode too, as before. Nothing about the distances kept is changed.

The client may look for a place for 120 s and the round's tool waited 120 s for its answer: it gave up just before and asked the same again. It waits 135 s now,
for the front of a pallet and for the place to put.

## Mock

Ten rounds across the aisle, marks 3 deg off, before (`e283af384`, whose aisles are main's) and after (`a35f3d763`):

| | Before | After |
|---|---|---|
| Finished | 9 of 10 | 10 of 10 |
| The one that did not (gap 1.98 m, left) | given up after 976 s | 330 s |
| The same gap, right | 383 s | 329 s |
| The eight others, longest change | | +6 s, -12 s |

With the longer time given before the quick turns the ten finished as well, and the six aisles of 1.98 and 2.12 m that only a turn leads through took 17 to 24 s longer. None touched anything.

## Review (Codex q110: no P1, four P2, all taken)

- Given 1.15 s in all, a turn on the spot found before was not found any more. The joins by one curve were tried, and tried again in vain at the head of the longer search:
  now once. The operating mode's leg search goes the same way and gets its time back too.
- A turning search that ran out of time was told as `no_path` where the usual search had ended with a no: the round then ended before it began, where "out of time" is looked for again
  after the pick. Out of time in any of them is told as that.
- A wait of 150 s left two askings in the 300 s without progress instead of three: 135 s.
- The test of the wait passed only after another file's import.
