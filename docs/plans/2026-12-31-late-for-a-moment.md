# Late for a moment is no end (2026-12-31)

Three ways a round ended, or pressed on, for something that was only late. Found by Codex in the code while the four early ends were mended
(`2026-12-31-platform-measuring-goes-on.md`, `2026-12-31-unread-on-a-platform.md`); each was reproduced in a test before it was changed.

| What was late | Before | Now |
|---|---|---|
| the drive program's renewal of its lease, over 1 s | the console ended the goal as "driving"; the round ended with code 1 | the truck stands, disarmed; the goal is kept and the same program takes the lease again and goes on (`goto_session.step`, event `client_late`) |
| the round's link, in a loaded drive whose goal had been changed (straight for want of room, or moved to the platform as seen) | the drive was not known as its own; the lease was waited for 120 s and the round ended | the goal's place, angle and what had moved it are noted as it is set (`drive_to` in `on_forks.json`), and that drive is watched on |
| the lift's current record, while the empty forks go down | pressed on unseen to the end of the press, up to 2.5 s; more than five gaps ended the stage | the press ends 0.5 s after the last row; nothing is pressed until rows come again. None for 5 s, or more than five gaps: the rest by the time alone, and the camera looks after it |

- Found by Codex in the first form of this, each reproduced: the goal offered again was not taken where its page had come back on a new connection (it stood
  for good); a client late after it had said "arrived" drove once more; late rows that came between two presses were thrown away, and the motor was
  pressed on the floor again; a changed goal was not known where the console begun again had not told the platforms yet.
- In the second round: a loaded drive picked up again whose platforms were never told before it arrived was put down as on the floor (they are noted with the
  goal now; told as none, they are none); with no place to stand as the platform was seen, how far there is still to go was worked out from where the truck had
  stood before the try; the lease kept 10 s for a client that had arrived already held up the stage that comes next.
- Older, mended with it: with no room to stand as the pallet lies on the forks, the straight goal was asked for with the lease of the first one still held, and
  waited 120 s for itself to give it back. The 300 s a drive may get no nearer were counted from before its first try.
- A person who sends the truck elsewhere while a drive waits to be tried again ends the round, as while it is watched; asked right before the goal is set.
- A drive that ended in any other way than arrived is now tried again by `pallet_go.watched` as a failed one is (for 300 s without coming nearer).
- Still ends the goal: a STOP, the goto client gone (its connection lost), another screen taking the truck after the 10 s it is kept for the late one.
- Left: the time before the console shows a press is not counted in it (with the record and the state late together, up to 0.4 s more on a held motor).
- `RECORD_S = 5.0` has no measured ground (temporary). `pallet_put.lower`, the loaded lowering, had its watch on already.
