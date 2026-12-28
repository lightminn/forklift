# Backing the forks out before ground nobody has seen

## What happened

Mock, 1.98 m aisle with the pallet's returns in the scan (`block-1.98-seen`): the truck stood about 20 minutes with the
pallet on its forks and said nothing. One cell held it: `unknown`, at the far edge of the carried pallet, which hides the
floor there from the LiDAR. The truck was leaving that cell, not driving to it. Two rules let it stand silently:

1. `extract` and `withdraw` are not `acting` phases of the drive permission, yet the measured motion's hold stops the wheels
   there too. The stand was counted only in `acting` phases, so the page was told nothing and `progress_stalled` was not
   recorded either (its watch began again every tick).
2. Nothing looks for another way there, and nobody was asked. Before 2026-12-28 a 30 s limit ended the mission instead.

## What it does now

- **The way in is a way out.** The layer keeps the last 1.2 m the truck drove, with the outline it had. While the forks come
  out, cells nobody has seen under those outlines or under the present one pass (`real_layer.on_way_in`). Cells seen
  occupied still stop the truck, there as anywhere. Unseen cells beyond the way in hold as before.
- **Held even so for 5 s**, it goes 10 cm further once by itself at the stage's own speed, to see from there.
- **Standing again**, it asks: "차 뒤로 1 m 안에 사람이나 물건이 없나요?" [예] opens the rest of the way (what is seen still
  stops it). [아니오] leaves it standing and the question stays. The mission does not end on it, however long it takes.
- Any moment the cells are seen empty it goes on by itself, answered or not. If something is seen there while the question is
  open, the question goes, and a new one comes only if the ground is unseen again: an old answer opens nothing. A [예] that did
  not free the truck within 5 s is asked about again.
- The ten seconds a withdrawal has from its check to its first drive do not count this stand (they ended the mission before
  the question came).
- The page says from the fifth second why it stands and what helps, for unseen and for occupied cells.
- `progress_stalled` is recorded each minute, and `way_out_unseen` when it moves and when it asks.

The 1.2 m, the 10 cm and the 5 s are not measured values. A way out is 0.55 m at most today, so 1.2 m covers it; 10 cm is less than the
stopping distance the layer keeps clear anyway; 5 s is the time after which the page tells of a stand.

## Review

Codex, once (2026-12-29): one P1 (the ten seconds before a withdrawal's first drive) and four P2 (the stop past the way's end stayed
closed after a [예]; a question hid the [이어 가기] button; an answer from before something was seen there; a stand the
stop detector doubts now and then, or held by the last cap alone, was not told). All taken, each with a test. The HIL's
stand-in for a person answers every question [예], so a run that needed `way_clear` is not counted as going by itself.

## The rule that still stops: an unseen cell behind, off the way in

| | |
|---|---|
| Danger | Somebody steps in behind the truck where the LiDAR is covered, and it backs into them |
| Already there | The LiDAR at 1.05 m sees a standing person; what it sees stops the truck. Nothing else covers a covered LiDAR |
| Value | none of its own: any cell not seen under the outline, as everywhere else |
| Over it for a moment | goes on with the next scan's map; nothing is left behind (`test_a_short_unseen_stand_leaves_nothing_behind`, 0.1, 1 and 4.8 s) |
| It lasts | one 10 cm move, then the person is asked; no end (`test_the_question_waits_for_an_hour_and_a_no_asks_again`) |
| Lost | the mock's case: about 20 minutes, then a person |
| Tests | `test_core_way_out.py`, `test_real_layer_way_out.py`, `test_operating_aisle_hil.py` (`-seen`) |

What the change gives up: a thing that came onto the way in after the truck passed **and** that the LiDAR cannot see is not
waited for. The truck was there seconds before, and backs at 0.06 m/s.
