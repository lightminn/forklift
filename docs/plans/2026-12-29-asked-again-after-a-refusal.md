# A start refused for a moment is asked again

## What happened

Mock with the truck records' errors, three trips with one pallet (`there_and_back_and_there`, seed 0, main `08563a150`): the third trip
took 515 s against 150 s. The truck stood in front of the pallet for 317 s while the stand-in for the person pressed 41 times:

1. The camera had read the pallet and the way in was asked for. The map's answer was late for 0.2 s (`not_ready:slam:stale`). That
   reason was not among those waited for, so the person was called at once.
2. The pallet was registered as read by then. A look after the press needed a small move first, and a move is asked for with the
   approach's own registration, which that read had replaced: `submit:registration_changed`, three presses long.
3. From 30 s after the refused start on, every move was refused before it was asked: the clock of that start (`asked_ns`) was still
   running (`submit:not_ready:wait`, 38 presses). It ended only when a look happened to need no move.

## What it does now

- `not_ready:` for the map, the scan, the layer or the link is asked again for up to 30 s, as a late snapshot was already. The check
  itself is unchanged: nothing drives until it passes. After 30 s the person is told the reason.
- An answered submit ends its own clock.
- A look that needs a move after the pallet was registered as read: the joined start comes up again from where it stands, with a new
  registration, instead of calling the person (`not_read_again`) or asking for what cannot be had.

No new rule stops anything; two that ended the start are gone.

## Tests

`test_real_loop_one_press.py`: late for 0.05, 1 and 25 s (goes in by itself), for 40 s (the person, with the reason), and a press after it
with the pallet out of line or not read.
