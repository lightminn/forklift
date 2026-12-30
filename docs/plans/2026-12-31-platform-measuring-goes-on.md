# Measuring a platform goes on where it ended

Three ends that left the work undone though it could go on. No limit of the truck's is changed.

| Ended by | Before | Now |
|---|---|---|
| The camera's measuring sees no platform in its first eight frames | "not seen", at once | It looks again until its 25 s are over, and the page says what is not seen yet (front, left, right, nothing) |
| The place on the map moved 2 cm between the look and its answer | The measurement was thrown away | Kept while the wheels stood (2000 counts, 4 mm); made anew, up to three times, where they turned |
| The console link cut for 0.7 s or more while the truck goes round a platform | The scan ended, all it had seen lost | It waits for the console and goes on from where the truck stands, with what it has seen; it ends after 5 min without a new look or stand |

- **The camera's measuring does not move the truck by itself.** Where nothing is seen it is not known where the board is (the lidar passes over it), and the
  person pressed a button at which the truck stands. The page names what is missing and points to the button that goes round the platform.
- A STOP, somebody else's lease and a stop by the person end a scan as before.

## Checked

- `tests/integration/test_platform_scan_hil.py`: `two_widths_cut_twice` cuts the link for 4 s while the truck drives and once more later. The same rectangle as without
  the cuts (overlap 0.93 to 0.94 in five runs, no side unseen, nothing touched), in 88 to 101 s.
- The first run of that case stood for 126 s: the check of the wheels waited for a lease that the scan's own drive held. It is asked under the scan's name now.
- Cut for over 10 s in a drive with the console still running, the drive waits for [이어 가기] as any drive over the map does; the scan's card shows it.
- Codex, two rounds. Taken: the counts (20 were 0.04 mm, less than a wheel shows standing), the words that sent the truck to the platform picked before,
  [이어 가기] on the card (for its own drive alone), a kept drive taken back when the scan is stopped after a cut, tried until the console is back, no place taken
  while the map names several, by the end of a drive neither.
  Not taken: a scan that goes on once a STOP is cleared and the lease given back does what every drive of these tools does.
  Left: a goto client whose own lease runs out ends the scan (and a round) with code 1; that is older and shared with the round.
- Not tried on the truck.
