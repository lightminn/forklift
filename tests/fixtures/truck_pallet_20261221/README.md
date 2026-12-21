# Truck day 2026-12-21: the bundled pallet's depth, five stands, four frames each

`frames.npz`: D435i depth (640 × 480, uint16 counts, 0 = no return), rows 200–479 only, no colour. Read it with `tools/recognition_margin.py load()`.

| Stand | What it is |
|---|---|
| `look1` | the filmed run's first look |
| `look2` | after the first move forward |
| `after` | the pallet put down and the forks out |
| `fail` | the look before filming that today's rules refused |
| `test` | an earlier test at about the same place |

- `picked`: the frame numbers within the archived 15-frame sets (`margin/wnd/set_<stand>.npy` of `gdrive:forklift-archive/truck-pallet-20261221/`, also on ws1 under `artifacts/20261221_truck_pallet/`).
- The pockets were empty (user). The pallet's place was **not** measured by hand: these frames test that the same thing is read the same way, not how accurate a reading is. One pallet, one floor, one light.
