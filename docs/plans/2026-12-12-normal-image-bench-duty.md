# Bench duty in the normal (operating) image, protections on

Status: design v2, **paused** (2026-12-12, lead): ③a (flash from the hub) goes first; whether ② is still needed is the user's call after ③a merges (with ③a the bench image can be flashed and reverted from the console without removing the STM). v2's Codex round 2 was cancelled unread. Item ② of `docs/plans/2026-12-10-console-hub.md` ("Order for ② and ③").
Lead instruction 2026-12-12: ② stays inside `docs/plans/2026-12-11-fw-minimal-stops.md` (#916). During a bench run the
five stops stay exactly as the normal image has them, and nothing else judges or stops. Small PRs, Codex 1-3 rounds
each, and the non-bench image table on board-file PRs.

v1 reused the bench image's commissioning path inside the normal image. Review showed that this changes the operating
image even when no BENCH_SET is ever sent, and adds stops outside the five (§7). v2 is a separate, narrow path.

## 0. Why and scope

Today a bench run (BENCH_SET / BENCH_ARM / BENCH_STATE, mcu-link contract 8) needs the bench image
(`FW_BUILD=commission FW_BENCH=1`, product suffix `lim=lr1 bench16`), so moving between the bench and the truck means a
reflash. The hub switches teleop / bench / operating on one board. ② lets its bench mode talk to the image that is
already on the truck.

In scope: **duty runs** on the open normal USB image:
- mode `duty`;
- source `none` (any axis) or `kth` (M, H, with or without a distance stop);
- the run's own duty, time and current limits.

Refused there for now (`bad_value`): hold runs (`BENCH_HOLD`) and MT-source runs. Both depend on the bench image's own
wheel sampler and PWM report (`bench_read_wheels`, `bench_pwm_view`). Bringing those into the normal image would
change its wheel input with no bench run. They can be a later PR if the bench needs them on the truck image.

Unchanged: the bench image (still built, still accepted), the HIL, fw-single and commission images, ③ (flashing).

## 1. Invariants

- **I1. No BENCH frame, no change.** With no bench frame received since boot, the normal image with the extension
  behaves exactly as without it: same STATE bytes, same arming, same wheel samples, same driver configuration, same
  USB reconnect behaviour. Only code size differs.
  - Mechanism: `BENCH(c)` keeps meaning the bench image only (`bench_build && commission_build`), so none of its ~30
    sites (`bench_read_wheels`, the driver CONFIG1/3 choice, `handle_arm`'s `WRONG_BUILD`, `bench_apply_link_change`,
    `LINK_DISARM`, `bench_kth_update`, `bench_pwm_view`, `send_state`'s pair, …) fires in the normal image.
  - A new config field `nbench` (`drive_config_valid`: only with `!commission_build && !outputs_locked && !hil_plant &&
    !single_axis`) enables the narrow path below. Every new branch is keyed on `NB(c) && <runtime state>`.
- **I2. The five stops are the normal image's own, on every axis**, in a bench arming as in a plain one:
  - command expiry: COMMISSION carries `valid_after_echo_ms` and the same deadline as DRIVE;
  - overcurrent: the same watch; the current sense invalid pauses it as in row 13;
  - a driver's nFAULT / SPI fault latches;
  - steering past its end: row 5, judged on every axis's run, with the ARM-time inward recovery;
  - e-stop input and cycle overrun.
- **I3. Nothing outside the five stops.** A sensor loss, a lift past its range or a wheel encoder anomaly is handled
  as in the normal image: the axis is cut, the outward output is clamped, or the event is reported. If that stops the
  run axis's output, the run ends with its result (`bench_end`) and the board stays ARMED or goes DISARMED as the run
  end does in the bench image. No FAULT.
- **I4. Nothing stays after the run.** The bench run state (`nb_arming`, the run fields, the KTH counters' run
  reference) ends with the arming. The driver configuration is never touched. The next plain ARM starts from
  `parts_begin` as always. The last result stays readable in BENCH_STATE until the next BENCH_ARM, as in the bench
  image.

## 2. Firmware core (②-1)

### 2.1 Session and pairs

- **Bench session** = a bench frame (BENCH_OPEN, BENCH_SET, BENCH_ARM, COMMISSION) received within the last
  `NB_SESSION_MS = 2000` ms. While the session is open, `send_state` sends the BENCH_STATE pair as the bench image
  does (one write, `tx_seq += 2`). Otherwise it sends STATE alone. Closing the console stops the pairs within 2 s.
  The hub's switch to teleop or operating takes longer than that (child stop + start).
- **BENCH_OPEN** (new type `0x09`, body: `boot_id`) opens or keeps the session and does nothing else. The console sends
  it at connect and every second. This gives the console a pair before its first SET, including on a board that
  starts in FAULT or ESTOP, where it needs a pair to CLEAR (Codex v1 P2-4). It also lets the console read the last
  result after a reopen.
- No connection-generation tracking in the normal image. A run interrupted by a reconnect ends by command expiry,
  which is one of the five. The bench image's `link_conn` path flushes RX and resets `rx_errors`; it stays the bench
  image's (Codex v1 P1-3).
- A plain ARM, DRIVE, DISARM or CLEAR is handled exactly as without a session.

### 2.2 BENCH_SET / BENCH_ARM in the normal image

- **BENCH_SET**: the bench image's `bench_set_check`, plus the following `bad_value` refusals:
  - `mode != duty`, `source == mt`;
  - bypass `steer_range` (bit 0), `driver_fault` (bit 5), `wheel_jump` (bit 6, MT only);
  - `kth_invalid` (bit 2) on M;
  - `drv_cfg != 0`.

  It stores the SET and starts **no** driver initialisation (`handle_bench_set`'s CONFIG1/3 branch is BENCH-only).
- **BENCH_ARM**: the normal `arm_check`, so the e-stop waiver rule, the latches and the mode rules are the plain ARM's.
  It also needs:
  - the SET match (connection-free: the boot id, run id and TTL);
  - the KTH conditions of a KTH distance run, as in the bench image;
  - `adc_valid` (Q2, an arm refusal only).

  On accept, `arm_accept` + `parts_begin` (steering recovery, axis cuts, wheels closed loop), then `nb_arming = true`
  and the run fields as `handle_bench_arm` sets them.
- **COMMISSION** is accepted only while `nb_arming` and ARMED, for the run axis only.
  - Otherwise: `not_armed`, keeping the current reject contract and BENCH_STATE.blocked (Codex v1 P2-1); `bad_value`
    for another axis.
  - Its duty is limited by the run's `duty_max_e4` and `current_limit_ma`.
  - It does not judge the sensor or range before acting. The judgement is §2.3's, so an inward steering command
    during recovery is accepted (Codex v1 P1-1).
- **DRIVE** while `nb_arming`: `wrong_build`.
- Plain ARM / DEGRADE ARM: unchanged.

### 2.3 Judgement and output during a bench arming

`judge_driving_faults` runs its **normal branch unchanged**:
- steering past its end is FAULT on every axis's run, except during the inward recovery;
- axes without a KTH are cut;
- the lift outside its range only stops pushing out;
- the current sense invalid pauses the overcurrent watch;
- wheel encoder anomalies are reported, and the wheel goes open loop;
- overcurrent and overrun latch.

`drive_finish`, `nb_arming` branch:
- every axis outputs 0 except the run axis, which outputs the last COMMISSION duty;
- that duty goes through the normal image's clamps, the same calls as the plain path:
  - M: zero while M is cut, and outward duty zero during recovery;
  - H: zero while cut, unless `kth_invalid` on H for a source-none run; outward duty zero past the range, unless
    `lift_range`;
- the run's time limit (`run_time_ms` on the axis) ends the run (`bench_end`, outputs 0, result) — not FAULT;
- the KTH distance stop, the progress watch (`progress_watch` bypass) and `kth_zero` use the bench image's KTH counter
  (`bench_kth_update`), run only while `nb_arming`. These are the bench function's own run ends.

When `nb_arming` ends (DISARM, expiry → STOPPING → DISARMED, FAULT, ESTOP), the outputs are the normal image's
stopping path. `nb_arming` clears when the mode leaves ARMED/STOPPING. STOPPING drives zero in both paths (Codex v1
P2-1). A run whose output ended (time, distance, axis cut) stays ARMED at zero until the host DISARMs, as in the bench
image.

### 2.4 Lift multi-turn

A normal image with `FW_LIFT_MULTITURN` refuses a run on H (`bad_value`). L, R and M are allowed. No such image is
built yet: vehicle.yaml's lift is not measured.

### 2.5 Model and tests

`mcu_model.c` gets a `--nbench` option. Core C tests:
- I1: STATE bytes, arming, wheels and driver writes identical with and without `nbench` over a scripted session with
  no bench frame;
- each refusal in §2.2;
- each of the five stops during a bench run on each axis, including the steering stop on an L run and the inward
  recovery on an M run;
- each non-five event ending the run without FAULT: M cut, H cut, lift range, ADC invalid mid-run (overcurrent paused,
  no FAULT), wheel gap reported;
- pairs only inside a session, and gone 2 s after the last bench frame;
- a plain ARM and drive after a bench run identical to one before it.

## 3. Board and identity (②-2)

- The open normal USB build compiles the core with `FW_CORE_BENCH` and sets `c.nbench = true`. No board part of the
  bench image (`FW_BENCH_IMAGE`: wheel report, PWM report, `link_conn`) is added.
- USB product string: the last token `nbench1` after `waiver=`, included in the 126-character check together with
  `lift=mt`. Parsers are position-free (`estop_waived`, `image_commit`, `multiturn_board`). Exact-string checks see a
  new string, as any new commit does:
  - C12 / C2 / C3 records are per image and are made again for the new image;
  - `test_firmware_cross.py:517`'s `waiver=<hash> link=usb` regex is updated;
  - `2_enumerate.sh` compares against the build's own `BUILD.txt`.
- The non-bench image table (normal before/after, commission, hil, fw-single, bench) goes in the PR.

## 4. Host (②-3)

- `bench_limits.normal_bench_image(product)`:
  - `forklift-mcu normal OPEN`;
  - one `waiver=`;
  - the token `nbench1`.
- Per-image defaults, so the bench16 console and CLI keep theirs (Codex v1 P2-3): `AUTO_BYPASS` without `steer_range`,
  `driver_fault`, `wheel_jump` or M's `kth_invalid`; `drv_cfg = 0`; hold and MT sources not offered.
- `mcu_host`: `bench_refusal` accepts a normal-bench image with `COMMISSION_BUILD` off. `build_refusal`'s commission
  check is waived for a bench host on that image only (the real and teleop executors are unchanged).
- `bench_console`: sends BENCH_OPEN at connect and every second on a normal-bench image. Readiness, `_recover` and
  `frame_allowed` wait for the pair that BENCH_OPEN brings. The page shows the image.
- HIL: the hub with the model in `--nbench`: teleop → bench duty run on L → operating. In the model, the bench session
  ends by its 2 s timeout, not by a connection change.

## 5. Order

1. ②-1: core + model + C tests + BENCH_OPEN in `messages.py`. It changes no image: the board does not set `nbench`
   until ②-2.
2. ②-2: board + identity + image table.
3. ②-3: host + HIL.

Each is one PR with Codex 1-3 rounds.

## 6. Questions

- **Q1** (settled with review): pairs only in a session. The session is timed by bench frames, with BENCH_OPEN as its
  keepalive.
- **Q2** (settled): `adc_valid` at BENCH_ARM only. Mid-run loss pauses the overcurrent watch as row 13.
- **Q3** (settled): `lift_range` and `kth_invalid` on H stay allowed. They are not among the five.
- **Q4** (settled): `drv_cfg != 0` refused.
- **Q5** (new): hold and MT runs are left out of ② (§0). Raise it if the bench needs them on the truck image.

## 7. Review of v1

Reviewers: Codex (adversarial, v1 r1), agy Gemini 4 Neon (unwritten premises), own recheck against drive.c.

| Finding | Source | v2 |
|---|---|---|
| Steering stop only on M runs; recovery lost; inward commands refused | Codex P1-1, agy 6 | normal judgement on every run; `parts_begin` at BENCH_ARM; COMMISSION does not pre-judge range (§2.2-2.3) |
| Commissioning path adds FAULT for ADC, KTH invalid, H range, MT gap/jump | Codex P1-2, own check | normal branch of `judge_driving_faults`; run ends, no FAULT (I3) |
| `BENCH()` sites change normal ARM, DISARM, reconnect, wheels, driver config with no BENCH_SET | Codex P1-3, P1-4, P2-2, agy 1, 5, 7 | `BENCH()` stays bench-image only; new `NB()` sites only (I1); no board bench parts |
| One flag for output path and the next ARM's wait | Codex P2-1, agy 2 | `nb_arming` until leaving ARMED/STOPPING; STOPPING drives zero; no `cm_hold` wait in the normal image (the run's end needs none: outputs already 0) |
| Host `build_refusal`, `drv_cfg=8`, shared `AUTO_BYPASS` | Codex P2-3 | per-image defaults; bench-host exception only (§4) |
| First SET / FAULT at connect / reopen need a pair | Codex P2-4, agy 3 | BENCH_OPEN + timed session; no `conn_gen` (§2.1) |
| `nbench1` changes exact-string records and one regex | Codex P2-5, agy 11 | listed in §3 |
| Board model has no `link_conn`; one-board reconnect untested | Codex P3, agy 12 | not needed in v2; the session is timed |
| Bench state left after the run | agy 4, 10 | I4; BENCH_SET refused unless DISARMED (bench image's rule) |
| COMMISSION expiry same as DRIVE | agy 9 | I2; the shared deadline |
