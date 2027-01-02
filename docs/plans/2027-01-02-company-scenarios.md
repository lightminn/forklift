# The company's five scenarios, run in the mock

2027-01-02. `tests/integration/test_company_scenarios_hil.py`, on a map surveyed and bent as the truck's own, things come and gone since. At the
company's sizes times 0.521. Mock only; the truck has run none of it.

| Scenario | What |
|---|---|
| `aisle` | out of a rack's bay with a pallet on either side, 1.98 m before the block opposite, into another bay, and back |
| `stations` | from a stand to a stand: 10, 18, 19.5 cm both, and 10 to 22 cm |
| `row` | three one behind the other, all to the other lane |
| `scattered` | three, up to 10 deg askew, all side by side into the other zone |
| `trailer` | two columns in 1.35 m: the outer two taken out past the others, and two put in |

## What was changed for them

- **Other pallets** (`--other X,Y,YAW`, the map frame): the LiDAR passes over a pallet on the floor and no map has it. Before, 36 of the runs that
  were done had touched a neighbour. The truck goes round each told one, judged by its own shape and not by one box, and straight in and out beside them.
  One that stands where the truck is to put its own keeps its room: another place is found beside it. The hub and the page do not tell them yet.
- **A pallet 7 to 12 cm before or beside another** is read by itself.
- **Out from between a trailer's walls** the straight way is asked by the truck's own width where the usual one has none: the drawn wall lay within it.
- **A place in a trailer** is looked for in 2 cm steps, not 10: the gap that fits is 2 cm wide.
- **After a look on the way** the rest of the same plan is driven while the truck stands on it (5 cm, 3 deg). Each new plan had led it back; one aisle run
  took 34 legs and 900 s.
- **A truck that drove on is not taken to the hall's other end** for a look that fits a little better there.
- **A short way on** (4 m since it was last held) the place the wheels came to is kept with 0.55 of the look on the walls, within 10 cm and 2 deg of
  where the encoders came to: three runs stood at the right place for five minutes, until a person was called. It spoke in 4 of the 72 runs below, all
  of them done.

## What does not go

- Lifting one up from above 19.9 cm, or putting one down above 22.2 cm: the forks go no higher. The company's 36.5 cm (scaled) is out of reach.
- In the trailer 6 cm are left between the truck's body and the wall. Where it stands 1 to 3 cm nearer, or askew, the drive permission holds it,
  and nothing was changed there.
- Two loads side by side in the trailer are 6.5 cm apart: put 4 to 5 cm off each, they touch.
- The operating mode was run in an aisle of 2.60 m. At 2.35 m it was not done within 25 minutes in any of four.

## Results

The round (`tools/hwday/pallet_round.py`), seeds 401 to 412, 72 runs on UBAI. Done: every round of it ended at the start, nothing touched, put within 15 cm. Before: the
same rooms with the bundle's code (7e5fbb35a). Time: all rounds of a run, its median.

| Scenario | Before | Now | Touched | A person called | Time | Put off, median and most |
|---|---|---|---|---|---|---|
| `aisle`, there and back | 0 of 12 | 11 of 12 | 1 | 0 | 860 s | 2.1, 5.0 cm |
| `stations` 10, 18, 19.5 cm | 8 of 12 | 12 of 12 | 0 | 0 | 289, 298, 309 s | 2.5 to 4.2, 14.2 cm |
| `row`, all three | 0 of 12 | 12 of 12 | 0 | 0 | 507 s | 2.2, 4.3 cm |
| `scattered`, all three | 0 of 12 | 12 of 12 | 0 | 0 | 562 s | 2.8, 7.8 cm |
| `trailer`, two out | 0 of 12 | 9 of 12 | 0 | 3 | 493 s | 2.4, 7.9 cm |
| `trailer`, two in | 4 of 12 at the most | 5 of 12 | 2 | 5 | 445 s | 2.2, 4.7 cm |

`stations` from 10 to 22 cm: 6 of 6 (seeds 401 to 406), 296 s, put 2.8 cm off. New rooms 413 to 418 (and 404 again for the aisle and the trailer), before the last rule about the truck's place: `aisle` 5 of 6, `row` 6 of 6, `scattered` 5 of 6, `stations` 11 of 12, `trailer`
out 5 of 6, in 4 of 6.

Of the 12 rooms two were put in by 7: twice the load touched the one beside or behind it. Of the other five, three were held by the wall or the one drive in
ended there, one had no way home from beside it, and one did not know its place at the start (a bare yard), which a person shows once.

The operating mode, told that three pallets are on the site (`on_site` in `config/real/pallet_kinds.yaml` is 1): `row` and `scattered` 4 of 4 each, 188 to 262 s a pallet;
`aisle` at 2.60 m 4 of 4, 359 to 594 s. Nothing touched, nobody called, put within 3.5 cm.

Unit tests: 5187 passed, one put right after. Replay gate on ws1: 29 of 29.

## Review

Codex q141: a way cut where its bend changes ended the drive's program, the gear before and after a cusp could be taken for one another, a pallet standing where the
truck was to go fell out of the map. Codex q142: weak looks one after the other could walk off, a place found far off that fits half again as well was
passed over, the nearer of two weak places was let go for the better. All changed, with tests.
