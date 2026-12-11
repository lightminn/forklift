# Mission planner curvature ladder (2026-12-11)

Status: plan rev 3, implementing (Codex review 3: no P1, two P2 taken in; Codex plan review 1: P1 CPU entry points, P2 recovery records / D7 scope, Q1-Q3 answered; review 2: P1 base config, P2 deterministic deadline / final path source / Riibotics groups). Lead instruction 2026-12-11 after #915.

## 1. Why

A played survey tour now plans at `PLAY_REACH_RATIO` 0.84 of the play-scaled curvature (#915, plan
2026-12-10-sim-real-defects 3.4b): at the play-scaled limit the tracker had nothing left to correct with, and at 0.84
tracker failures fell 8 -> 2 and 8 -> 1. The runner's mission planner kept the plain play scale because at 0.84 of it
(0.1917 1/m) the CPU set lost plans (UBAI 20261211T085953Z against 20261210T004014Z): measured-basis A-D 6/6 -> 3/6
(C, D, B0 no_path), factory 25/25 -> 24/25 (seed 13: approach coarse no_path, fine lattice expansion_limit 30000, the
ladder then past the 20 s budget -> timeout), Riibotics 136 cases unchanged.

Lead: plan at the margin first and fall back to the full play-scaled limit when the margin finds no path -- narrow
cases such as C and D at the limit, open ones with the margin; look at the seed-13 timeout in the same ladder.

## 2. Design (rev 1, after Codex plan review 1)

D1. Carrier: `PlannerConfig.margin_ratio: float | None = None`, `metadata={"record_omit_default": True}` (the
`short_cusp_arc_m` pattern; `planner_config_record()` omits it too), so h-0 runs record and call exactly as before. The
runner sets it to `PLAY_REACH_RATIO` only with `--steer-half-play-rad h > 0` (a defect-run option; operating default
h 0) on the base `planner_config` (Codex review 2 P1: the observation and approach legs take that one, and the factory
`travel_config` -- None outside the factory -- is derived from it by `replace()`, so it carries the ratio too, as does
the plan worker). The CPU factory sweep uses the same config for observation, approach and travel.

D2. The rung, in `pallet_mission._search` before everything else when `config.margin_ratio` is set: one
`plan_hybrid_astar` attempt on the search's first config with `curvature_limit_inv_m` x `margin_ratio` and
`margin_ratio=None` (no boxed / fine / analytic / extended / tail retries at the margin -- the fine lattice stays the
full limit's: seed 13 needed it at 0.2283, 25,472 expansions, 9.87 s). Success -> that path. Anything else -> the
existing ladder at the full limit, unchanged, from its start.
- Budgeted search (`SearchBudget`): the rung's own deadline = min(now + 1/4 of the remaining budget, now + 5 s, the
  shared deadline); success judged by the clock on return (a search can return a kept path after its deadline: past the
  rung's deadline counts as not planned at the margin). The budget's deadline is the same for the whole search, so the
  rung's time is counted.
- A shared deadline passed by the caller: the rung's deadline is min(1/4 of what is left, 5 s, that deadline).
  The shared deadline is checked again before the fallback and on the fallback's return (Codex review 3 P2): today only
  a `SearchBudget` search is cut on return, so with a rung spending time first, a live replan's fallback that returns
  a path after the shared deadline would be installed -- with a margin ratio set, past it the result is `timeout`.
- No deadline (release replans): the rung is bounded by the config's `max_expansions`, no wall share.
- Deterministic mode (Codex review 2 P2): the rung also takes determinism's absolute cap as its deadline (taken at the
  search's start when the caller gave none) and the clock is checked on return, so a run past the cap still ends with
  `DeterministicBroken`; the rung's switch itself is the expansion cap, not the clock.

D3. Records: the rung is recorded as `margin_attempt` (curvature, status, expansions, wall time, adopted) on the result,
not as a `search_attempts` row -- `boxed_start()` reads every row, and a margin failure must not hide a boxed start from
the reverse recovery. Two things are recorded per leg (Codex review 2 P2): whether the search adopted the margin, and
the final path's source (`margin` / `limit` / `other`) after `_append_straight()`, exit prefixes and the return
turnaround that can replace a direct path -- `margin_attempt` is carried through those joins, and a replaced path
reports the replacement's source.

D4. Scope: every leg search through `_search` (observation, transport, loaded transport, return). Excluded at first:
the D7 curved re-approach (box / length / dry-run judgement after `_search`; it passes its config with
`margin_ratio=None`), near `redraw_docking()` (straight), LiDAR `dock()` (scan matching). `--loaded-curvature-rule` is
already refused with h > 0. The tracker cap is unchanged.

## 3. Checks

- Unit: rung first, adopted on success; no_path / expansion_limit / timeout / late return fall back to the unchanged
  ladder with the shared deadline kept; `boxed_start` unaffected by a margin failure; h 0 (None) makes the identical
  `plan_hybrid_astar` calls and records (no `margin_ratio` key).
- CPU entry points that run the ladder (Codex P1): `bay_planning_sweep.py` and `riibotics_scenario_paths.py` get
  `--margin-ratio` feeding the planner config of `plan_transport()`; `chassis_ad_cases.py` gets a ladder mode through
  `_search` (its `--kappa` calls `plan_hybrid_astar` directly). Runs at the play-scaled limit with
  `--margin-ratio 0.84`, against the kept 0.2283 (control) and 0.1917 records. Riibotics (Codex review 2 P2): its
  batch mixes two curvature groups (0.2283 and 0.2834, `--kappa-scale` applied to each case's own curvature) -- each
  group is compared with its own control, case by case; its time limit is per case process. Factory: each search's
  20 s budget is judged on its own (seed 13 must plan). Pass: per case no plan lost against the control, every factory
  search within its budget, and the margin actually adopted on representative open legs -- at least A and B of A-D and
  a majority of factory transport legs plan at the margin with the final path's source `margin` (a pass where every
  leg fell back to the limit is not a pass).
- Runner wiring without Isaac (Codex review 3 P2; `tests/unit/test_sim_real_defects_args.py`): with h 0.0585 the base
  planner config and the factory travel config carry 0.84, with h 0 neither has the field set, and the D7 curved
  re-approach's search runs with `margin_ratio=None`.
- runs29 replay gate (run_transport and planning touched): h-0 compatibility. Isaac smoke not required (the path is
  option-only); an Isaac played-mission pair only if the lead wants the tracking effect measured.

## 4. Questions for review

Q1. Does carrying the margin through the planner setup (vs a PlannerConfig field) keep h-0 runs' recorded boundary
calls identical? Which is the least invasive carrier?
Q2. Is "one attempt at the margin, then the full ladder" right, or should the margin get the fine lattice too (C and
D are narrow and fail at 0.1917 even with the full ladder; seed 13 needed the fine lattice at 0.2283)?
Q3. The budget share for the rung (1/4?) against the 20 s ladder budget and the deterministic (budget-free) mode.

## 5. CPU result (UBAI run 20261211T111929Z, code at 254ce80da; the later commits change only deterministic / worker / record handling)

Controls: the play-scaled single-curvature runs of UBAI 20261210T004014Z (`factory_play`, `riib_play`, `ad_play`) and
the 0.1917 runs of 20261211T085953Z.

| Set | Control 0.2283 | Single 0.1917 | Ladder 0.2283 + margin 0.84 | Planned at the margin |
|---|---|---|---|---|
| A-D, measured basis, planner M | 6/6 | 3/6 (C, D, B0 no_path) | 6/6 | A, B, C0; C, D, B0 fell back to the limit |
| Factory, 25 seeds | 25/25 | 24/25 (seed 13 timeout) | 25/25; longest search 11.3 s (budget 20 s), seed 13 13.0 s whole mission | transport 25/25, return 25/25, approach 17/25, observation 5/25 legs |
| Riibotics, 0.2283 group (136 cases) | 14 success | -- | identical outcome in every case | 66 planned stages: 47 margin, 19 limit (both groups) |
| Riibotics, 0.2834 group (68 cases) | 8 success | -- | identical outcome in every case | (above) |

Planning time: Riibotics total wall 9822 s against 8756 s (median case 2.8 s against 1.7 s, the rung's failed
attempt first); factory per-search wall all within the 20 s budget. No case lost a plan; the narrow cases (C, D, B0, the
observation legs) keep the full limit, the open legs take the margin -- the lead's "narrow at the limit, open with room".
