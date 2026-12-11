# Bench duty in the normal (operating) image, protections on

Status: design for review (2026-12-12). Item ② of `docs/plans/2026-12-10-console-hub.md` ("Order for ② and ③").
Lead instruction 2026-12-12: ② stays inside `docs/plans/2026-12-11-fw-minimal-stops.md` (#916) -- the five stops stay
exactly as they are during a bench run, and nothing else judges or stops. Small PRs, Codex 1-3 rounds each, the
non-bench image table on board-file PRs.

## 0. Why and scope

Today a bench run (BENCH_SET / BENCH_ARM / BENCH_STATE, mcu-link contract 8) needs the bench image
(`FW_BUILD=commission FW_MOTOR_OUTPUT=1 FW_BENCH=1`, product suffix `lim=lr1 bench16`). Moving between the bench and
the truck means a reflash. The hub (PR-1a..3) now switches teleop / bench / operating on one board; ② lets its bench
mode talk to the image that is already on the truck.

In scope: the open normal image accepts bench runs; the bench console and the hub's bench mode accept that image.
Out of scope: the bench image itself (unchanged, still built and still accepted), the HIL and fw-single images, any new
check, ③ (flashing).

## 1. The rule

A bench run in the normal image is **the bench image's run**, with three differences:

1. **The five stops stay as the normal image has them** (command expiry, overcurrent / driver fault, steering past its
   end, e-stop input, cycle overrun). Every BENCH_SET field that would turn one of them off is refused with
   `bad_value`:
   - bypass `steer_range` (bit 0) -- row 5's stop;
   - bypass `driver_fault` (bit 5) -- a driver's nFAULT must latch FAULT as in the normal image;
   - bypass `kth_invalid` (bit 2) **on M** -- without the steering KTH there is no range to judge, so it would turn
     row 5 off; on H it stays allowed (the lift range is not one of the five);
   - `drv_cfg != 0` -- the normal image's drivers keep its own CONFIG1 (0: TSD and OCP latch) and the board's CONFIG3.
     In the normal image `drv_cfg 0` means "the image's own configuration", not the bench image's `CONFIG1_BENCH`
     (TSD retry) / `CONFIG3_BENCH` (17 V/us). No driver re-initialisation happens for a BENCH_SET.
2. **Everything else that is not one of the five behaves as the normal image does**, never as the bench image's
   commissioning build would make it:
   - a wheel's encoder gap / jump / stuck / polarity is reported (rows 14-16), never FAULT -- the bench image latches
     FAULT on a wheel gap or jump through the commissioning path (drive.c `wheel_enc_update` → `enter_fault`);
   - CLEAR has no sensor condition (row 18);
   - the remaining bypass bits stay allowed as they are in the bench image (`lift_range`, `kth_invalid` on H,
     `progress_watch`, `kth_zero`, `wheel_jump`): each turns off a run-level check of the bench function, not one of
     the five.
3. **What makes it a bench run stays the bench image's**, because it is the bench function itself, not a truck stop:
   the BENCH_SET checks (boot id, echo, TTL, run id, the source/axis pairs), the run's own duty and time limits and its
   end (`hold_commission` and its `cm_hold_until` STOPPING wait), the run's distance / hold / progress logic, the
   current limit of a duty run (bench16), the BENCH_ARM's sensor conditions (KTH valid for a KTH distance or hold run,
   a based wheel for an MT run), and the commissioning arm's current-sense condition (`sensors_valid` → `adc_valid`).

   The current-sense condition is an arm refusal, not a stop. It is kept because the overcurrent stop is one of the
   five and needs the current sense; in the normal image's own arming the sense being invalid pauses the overcurrent
   watch (row 13), which a bench run on a stand should not inherit. **Open point Q2.**

## 2. Firmware core (②-1)

`drive_config` already has `bench_build` and `commission_build`. New meaning:

- `bench_build && commission_build` -- the bench image (unchanged).
- `bench_build && !commission_build && !outputs_locked && !hil_plant && !single_axis` -- **the normal image with the
  bench extension** (`NBENCH(c)`). `drive_config_valid` accepts it; any other combination with `bench_build` stays
  refused.

Runtime: `d->bench_arming` is set when a BENCH_ARM is accepted and cleared at every exit from ARMED (DISARM, FAULT,
ESTOP, expiry → STOPPING → DISARMED). `cm_mode(d) = c->commission_build || (NBENCH(c) && d->bench_arming)` replaces
`c->commission_build` at the sites where the commissioning output path is meant (§2.1). The other sites keep reading the
build flag, so the normal image's own rules hold during a bench run (§2.2).

### 2.1 Sites that read `cm_mode` (the commissioning output path, needed for a run)

| drive.c site (main 29624c113) | What it does | In a normal-image bench arming |
|---|---|---|
| `commission_check` (2061) | COMMISSION accepted only in a commissioning build | accepted only while `bench_arming`; refused `wrong_build` otherwise |
| `drive_check` (2033) | DRIVE refused in a commissioning build | DRIVE refused while `bench_arming` (`wrong_build`) |
| `drive_finish` (2997) | the closed-loop wheel / steering / lift outputs vs the commissioning output | commissioning output while `bench_arming` |
| `commission_over_limit` (1338) | the run's time limit | the run's own limit (as the bench image) |
| `arm_check` (1857) | `cm_hold_until` STOPPING wait | applies (the run's end) |
| `driving_sensor_bits` (1115) | the commissioning axis's sensor bits | the run axis's, as the bench image -- then filtered by §1.1 (no `kth_invalid` on M) |
| `judge_driving_faults` (1243) | normal: parts cut / steering range stop; commissioning: per-axis checks of the output's axis | commissioning branch for the run axis, **with the steering range stop always on** (no bypass reaches it) |

### 2.2 Sites that keep the build flag (the normal image's own rule during a bench run)

| Site | Normal image rule kept |
|---|---|
| `wheel_enc_update` → `wheel_losses` vs `enter_fault` (1038) | reported, never FAULT |
| `clear_sensors_ok` (694) | no sensor condition |
| `refresh_flags` reported parts (1312) | the wheel reports |
| `arm_check` e-stop rule (1872) | the waiver image arms; the commissioning hand-on-switch exception never applies |
| `parts_begin` (1889) | runs for a normal ARM; a BENCH_ARM skips it (its run axis decides) |
| `sensors_valid` (672) for a normal ARM | unchanged; a BENCH_ARM uses the commissioning form (§1.3, Q2) |
| STATE flags (3194) | `COMMISSION_BUILD` never set: the real executor's connect refusal reads the build, and the board's build is normal |
| driver CONFIG1 / CONFIG3 (431, 441) | the normal image's |

### 2.3 Wire

- BENCH_STATE pairs: **Q1.** Recommended: the normal image sends the pair after STATE only while the connection has
  a bench session -- from an accepted BENCH_SET on this connection until the connection changes (`conn_gen`). The
  operating and teleop hosts never send BENCH_SET, so their stream is unchanged byte for byte. The bench console
  today requires a pair before any run (`not_ready` → `no_pair_after_the_connection_boundary`); in the normal image it
  waits for the first pair after its first BENCH_SET instead (§4). Alternative: always send pairs (the host decoder
  already pairs or drops them; `mcu_host.on_bytes`), which changes every operating record and doubles the link bytes.
- The connection boundary (`link_conn`, contract 8.4) is needed for the session above and for the bench run's own
  end at a reconnect: the normal image's board compiles it in (§3).

### 2.4 Lift multi-turn

The bench image never compiles the multi-turn lift (`board_config.c` `#error`). A normal image with
`FW_LIFT_MULTITURN` (not built yet: vehicle.yaml's lift is not measured) refuses a bench run on H (`bad_value`) in ②;
L, R and M runs are allowed. A design for H bench runs on a multi-turn image waits until that image exists.

### 2.5 Host model and tests

`firmware/tools/mcu_model.c` gains a normal-bench configuration (the host core is already compiled with
`FW_CORE_BENCH`). Core tests (C): each refused field, each kept stop firing during a bench run (overcurrent, driver
nFAULT, steering past its end on M, expiry, e-stop, overrun), the wheel loss reported not FAULT, a normal ARM after a
bench arming behaving as before, DRIVE refused during a bench arming and COMMISSION refused outside one, no pair
without a session.

## 3. Board and identity (②-2)

- The open normal build compiles the bench extension (`FW_CORE_BENCH`) and the board parts the bench image already
  has under `FW_BENCH_IMAGE`: the wheel read report, the PWM report, the connection generation (`link_conn`). A new
  board define (`FW_BENCH_PARTS`) is set for both images; `FW_BENCH_IMAGE` stays the bench image's own.
- USB product string: the normal identity `forklift-mcu normal OPEN <describe> rec=<8> waiver=<8>` gains the last
  token `nbench1` (the normal image's bench wire generation; the wire contract it speaks is bench16's). The host's
  parsers are position-free (`build_policy.estop_waived` counts one `waiver=` token, `image_commit` reads token 3,
  `teleop_lift.multiturn_board` looks for its token). The 126-character check includes the new token.
- The non-bench image table (normal before/after, commission, hil, fw-single, bench) in the PR.

## 4. Host (②-3)

- `bench_limits`: `NORMAL_BENCH_SUFFIX = ("nbench1",)`; `bench_image(product)` stays the bench image's; a new
  `normal_bench_image(product)` (first three tokens `forklift-mcu normal OPEN`, one `waiver=`, the last token
  `nbench1`).
- `mcu_host.bench_refusal`: on a normal-bench image, `COMMISSION_BUILD` must be **off** in the connection's first and
  latest STATE (the reverse of the bench image's check), outputs open, no HIL plant.
- `bench_console`: offers only the bypass bits and `drv_cfg` the normal image accepts (the defaults in
  `AUTO_BYPASS` lose `steer_range` and `driver_fault`, M's `kth_invalid` is not added); readiness waits for the first
  pair after its first BENCH_SET (Q1); the page says which image it is on.
- The hub's bench mode needs nothing new (it starts `bench_console.py` on the board it holds).
- HIL test: the hub with the model in normal-bench configuration: teleop → bench run on L → operating, one board.

## 5. Order

②-1 core + model + C tests (this design in the PR) → ②-2 board + identity + image table → ②-3 host + HIL. Each one
PR, Codex 1-3 rounds. ②-1 changes no image (the board does not set `bench_build` for the normal build until ②-2).

## 6. Questions for the reviewer / lead

- **Q1** pairs only in a bench session (recommended) or always.
- **Q2** the BENCH_ARM keeps the commissioning arm's current-sense condition (recommended: keep; an arm refusal that
  keeps the overcurrent stop effective, not a new stop).
- **Q3** `lift_range` stays allowed in the normal image (recommended: yes -- the lift range is not one of the five, and
  the 12-03 lift homing procedure drives past it on the stand).
- **Q4** `drv_cfg` refused rather than applied and restored (recommended: refused -- applying it would add a driver
  re-initialisation path to the operating image).
