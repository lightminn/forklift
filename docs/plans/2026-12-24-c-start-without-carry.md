# C starts without searching the carry (2026-12-24)

The real C asked `plan_transport` for the whole mission before its first drive. On the mocks nearly all of that wait was
the transport's search: the approach, the insert and the extract take under 1 s together, the transport 4 to 52 s, and a
start 5 um away can be the difference (`transport_search`, 25 deg pallet, 2026-12-24 bench records). What it found was
never driven: a run that stops at the lift has no carry, and one that carries on plans the transport and the return again
from where the truck stands, on the live grid (`MissionCore.live_leg`).

## What changes

1. `plan_transport(search_later_legs=False)`: the approach, insert and extract as before; the transport and the return are
   straight lines with the status `not_searched`, the withdraw the drop's own straight. C asks with it. Nothing may drive a
   `not_searched` transport or return: `live_leg` stands until its own plan is taken (it needs `grid_planning` and the real
   transport core, which the real run has; without them C searches as before). The withdraw is judged before the lowering and before it starts,
   as it was.
2. On the real transport core a live leg with no way found is asked again every second with no fifth-try end: the truck
   stands with the load, the run goes on. From the fifth try the operator sees `leg_search_goes_on` (phase, tries, the
   search's status). STOP and the other ends stay as they are. The simulation runner keeps its five tries.

## What this gives up

A drop place that cannot be reached is no longer found out before the start by this plan. The map screen's own check
(`placement_check`) still says so when the place is picked; after that the truck finds out with the pallet lifted, stands and
keeps looking.

## Not done

The search still runs with the truck standing after the extract, as it did. Asking it while the forks go in would save that
stand too.
