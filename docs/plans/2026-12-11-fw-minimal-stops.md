# Firmware stops only for five things (2026-12-11)

User decision 2026-12-11 (relayed by the lead): the STM firmware drives what the Jetson commands. It stops the truck by itself only for five conditions:
1. command lost (COMMAND_TIMEOUT);
2. overcurrent or driver fault (OVERCURRENT, DRIVER, DRIVER_NOT_READY);
3. steering past its end (STEER_OUT_OF_RANGE, mechanism protection);
4. e-stop input (ESTOP_INPUT);
5. control-cycle overrun (CYCLE_OVERRUN).

Every other check turns off only the function it affects and reports the reason in STATE, or moves to the Jetson. No whole-board lock may remain; for example, a missing lift sensor must not block CLEAR. Findings that ask to "stop more for safety" beyond these five are not taken (memory `fw-minimal-self-judgement`).

Step 1 of the lead's order is this table. It goes to the lead before any code.

## 0. Scope

**In scope: the normal image only.** That is the operating and teleop firmware the truck runs (`commission_build` false). Every change below is gated on `!commission_build`.

**Out of scope (recommended, Q4): the commission and bench images.** They are bench measurement tools, not what the truck runs. Their stops are the end of a measurement the bench console asked for:
- the run time;
- distance;
- no progress;
- KTH loss on the measured axis;
- the commission time limit and its re-ARM hold.

The commissioning and bench tools are built on these semantics:
- `tools/bringup.py` `limit_disarm` / `hold_disarm`;
- `tools/rearm_hold_check.py`;
- `bench_session`;
- their integration tests.

The bench image also has the most per-request validity checks (BENCH_SET/ARM run id, TTL, reference sample, selected axis). Changing it would double the work and gain nothing on the truck. `COMMISSION_TIME_LIMIT` exists only in these images, so in the normal image it needs no change.

## 1. Inventory of the normal image (read from main 6e1add755)

### 1a. Stops, faults and output cuts

| # | Condition (where) | Now (normal image) | Change to | Why |
|---|---|---|---|---|
| 1 | Command expiry (`drive_begin`, ARMED): no fresh DRIVE before its deadline. An ARM with no DRIVE expires the same way | STOPPING for `stop_grace_ms`, then DISARMED; bit cleared by the next ARM | **Keep** | ① |
| 2 | Driver nFAULT low (drivers ready) | FAULT, outputs off; CLEAR re-inits the drivers | **Keep** | ② |
| 2b | Driver not ready at boot: SPI timeout, init answer/readback failure, nFAULT still low after init | BOOT retries; ARM refused `DRIVER_NOT_READY` (row 20) | **Keep** | ② |
| 3 | After ready: SPI answer timeout or STATUS poll error → FAULT `DRIVER(ch)`. First init failure right after a CLEAR → FAULT `DRIVER_NOT_READY` | As stated | **Keep** | ② |
| 4 | \|I\| > `overcurrent_a[ch]` for `overcurrent_hold_ms` (driving, ADC valid) | FAULT `OVERCURRENT(ch)` | **Keep** | ② |
| 5 | Steering KTH valid and outside `[min_joint, max_joint]` while driving | Plain ARM: FAULT. DEGRADE arming: the steering is cut instead (a DEGRADE ARM from DISARMED is accepted with the steering outside, steering cut). CLEAR refused while a valid steering reads outside (latched or not), or, if invalid, while its range bit is latched; the same rule applies to the lift. Plain ARM refused while outside. A DEGRADE ARM from FAULT only when the latch is `PART_FAULTS` alone, drivers are ready, and no latched KTH-invalid comes with a current range excess | **Keep the stop** (FAULT, plain and DEGRADE alike): a valid steering sample outside its range while driving, except during the ARM-time recovery below. This holds also for a steering that is cut because its KTH dropped and then comes back valid outside. **Inward recovery, Q1** — see the rule below the table | ③ stays a stop. Blocking CLEAR until someone pushes the steering by hand is the kind of whole-board lock to remove |
| 6 | E-stop input; no e-stop pin without the waiver | ESTOP mode, latched. While active: ARM refused `LATCHED` (ESTOP mode), CLEAR refused `ESTOP_ACTIVE`. No pin and no waiver: ARM refused `ESTOP_UNWIRED` | **Keep** | ④ |
| 7 | `overrun_limit` consecutive late ticks (driving) | FAULT `CYCLE_OVERRUN` | **Keep** | ⑤ |
| 8 | IWDG reset; NMI/HardFault/unexpected IRQ handler sets DRVOFF | Reset or outputs off | **Keep** | Crash form of ⑤ |
| 9 | Boot failures: clock codes 2–6; debug IWDG 11, RNG 7, config 8, app init 9, LPTIM ARROK 10; USB PLL failure silences the link only | Never drives | **Keep** | The board cannot run; not a judgement on a running truck |
| 10 | Steering KTH invalid: CRC, stale, far 0x0000 (`abs_axis.c`) | Plain: FAULT; ARM refused. DEGRADE: steering cut for the arming | **Steering cut for the arming in any ARM**: driver off, steering command ignored, bit `STEER_SENSOR_INVALID` raised while cut. A cut steering is not range-judged, since the motor no longer pushes it. Wheels keep driving | Per-part degrade, as DEGRADE does today |
| 11 | Lift KTH invalid. Multi-turn: count invalid, gap/step/zero loss (`kth_turns.c`), or a boot that was not a power-on (no origin) | Plain: FAULT; ARM refused. DEGRADE: lift cut; L1 lowering press allowed | **Lift cut for the arming in any ARM**, bit raised while cut. L1 press allowed on a multi-turn image whose lift is cut by its sensor (not by `LIFT_OFF`), as now but without needing the DEGRADE flag. Its ends are unchanged: cap; bottom position or current; count standing still over a window, which needs a usable count | The 12-08 case |
| 12 | Lift KTH valid and outside its range (single-turn `min/max_joint`; multi-turn `travel_m` ± 5 mm) | Plain: FAULT; ARM and CLEAR refused. DEGRADE: lift cut | **No fault, no cut.** Lift duty that pushes further out is zeroed and inward commands are followed. The multi-turn PI already does this from the `travel_m` end (L2a-1). The change: no FAULT beyond the ±5 mm margin, and the same direction limit on single-turn. Bit `LIFT_OUT_OF_RANGE` live while outside | No kept protection covers the lift; the outward cut is "that function off" |
| 13 | Current sense invalid: ADC not fresh `adc_invalid_limit` ticks | FAULT in plain and DEGRADE; ARM and CLEAR refused | **No fault, no refusal.** The overcurrent check (row 4) pauses while invalid; the driver chip's own OCP via nFAULT (row 2) still acts. The lowering press loses its bottom-current end. Bit live. STATE keeps the last current; the host must not judge it (section 2) | Lead's list. ② stays covered by the chip |
| 14 | Wheel MT jump: step past `enc_jump_rad_s` | Plain: FAULT in every mode, DISARMED included. DEGRADE: report | **That wheel open loop** for the rest of the arming in a plain ARM; the other wheel stays closed loop. DEGRADE keeps both wheels feed-forward as now (the old teleop's duty cap relies on it). In DISARMED: report only | Per-part degrade |
| 15 | Wheel stuck / polarity episodes (plain ARM, outputs acting) | FAULT | **That wheel open loop** for the arming | The 12-08 polarity reading dropped control |
| 16 | Wheel MT gap (normal image): the tick came later than `enc_gap_max_us` after the last core update, so the 16-bit step may have folded. Both wheels. A failed LPTIM read is not flagged to the core: the HAL passes the previous value | FAULT, every mode (DEGRADE: report). First cycle: step dropped silently | **Report only**: the step is dropped and the count re-based (as now). The stuck/polarity episodes restart, so a dropped step is never read as "stuck" (as the bench image's `restart_wheel_watch`). Both wheels stay closed loop. It is a late tick, not a broken encoder; ⑤ covers repeated late ticks | Not a part failure |

**Lifetime of the wheel bits (rows 14–16).** A wheel's bit is raised while that wheel is open loop in this arming. It also stays up for a fixed `DRIVE_PART_REPORT_HOLD_MS` (1 s) after its last occurrence, in any mode, so at least one STATE carries it. It is no longer held until the next ARM. That way a single gap in DISARMED does not keep the host's `counts_ok` / `HandoverGate` refusing the next ARM.

**Row 5's recovery rule (Q1).**
- While a valid, driven steering reads outside its range, steering duty that pushes it further out is zeroed. The steering target is already clipped to the range, so the first DRIVE after an ARM (wheels 0) moves the steering back to the end. That is the recovery itself.
- Recovery is set at an ARM whose steering sample is valid and outside. While it lasts, being outside is not a fault. It ends at the first valid sample inside; from then on, the normal rule applies.
- Any other valid sample outside while driving latches FAULT. That covers a steering that was invalid at the ARM, or that was cut mid-arming, and then reads valid outside.
- CLEAR no longer looks at the steering. A plain ARM is accepted while it is outside.
- The alternative keeps today's refusal: someone pushes the steering back by hand.

**Kept command limits and output shaping (not stops).**
- Clipping: wheel speed to `max_wheel_rad_s`; steering and lift targets to their ranges.
- Slew limits.
- The steering end-hold: steering duty drops to a hold duty when its position stops moving at a stall.
- TIM1 waits for PWM 0 on a reversal.
- Locked/HIL images never drive the real outputs.

### 1b. Refusals (`reject_reason`), normal image

| # | Refusal | Now | Change to | Why |
|---|---|---|---|---|
| 17 | `SENSOR_INVALID` on ARM: steering or lift invalid or out of range, or current sense invalid | Plain ARM refused. DEGRADE needs only the current sense | **Gone.** Rows 5 and 10–13 decide per part. The DEGRADE flag stays: both wheels feed-forward (row 14), `STEER_OFF`/`LIFT_OFF` remain the Jetson's own cut requests | The lock the user named |
| 18 | `SENSOR_INVALID` on CLEAR (row 5's steering and lift cases, current sense) | Refused | **Gone.** CLEAR needs the boot id and the e-stop released. As now, a CLEAR outside FAULT/ESTOP gets no answer | Same |
| 19 | `LATCHED`: ARM in FAULT/ESTOP; DEGRADE's FAULT exception for `PART_FAULTS` | Refused until CLEAR | **Keep.** Only rows 2–5 and 7 now enter FAULT. The `PART_FAULTS` exception stays for compatibility; it never triggers on the new image | ②③⑤ |
| 20 | `DRIVER_NOT_READY` (BOOT, row 2b) | Refused | **Keep** | ② |
| 21 | Protocol: `BOOT_MISMATCH`, `ARM_GEN_MISMATCH`, `STALE_ECHO`, `STALE_SEQ`, `NOT_ARMED`, `NOT_DISARMED`, `STOPPING`, `WRONG_BUILD`, `BAD_VALUE`. Frame errors (CRC, COBS, length, version, type) count in `rx_errors` without a reject and do not extend a deadline | Refused; the truck is not moved | **Keep** | The freshness half of ① and plain validity. They never stop a moving truck |
| 22 | `ZERO_FIRST`: first DRIVE after ARM with non-zero **wheel** targets (steering and lift in a 0-speed DRIVE are taken) | Refused | **Keep** (Q2) | Not a stop: the truck is standing |
| 23 | `BAD_VALUE` for the L1 lowering flag outside "multi-turn, lift cut by sensor, DEGRADE" | Refused | **Allowed without DEGRADE**, otherwise as now: refused with `LIFT_HOLD`, `LIFT_OFF`, non-zero wheel targets, or on a single-turn image | Follows row 11 |

### 1c. Host (Jetson) checks the lead named

These are already Jetson judgements, not firmware.

| # | Check | Now | Change to | Why |
|---|---|---|---|---|
| 24 | Board `vehicle_calibration` ≠ this yaml's (C1, when the yaml's lift is multi-turn or undetermined) | The autonomy/observe run does not start | **Warning + record; the run starts** ("보정값 불일치: 승강 높이 신뢰 낮음"), both for a known mismatch and for an id that cannot be determined. The image-kind check (`lift=mt` tag vs yaml) stays a refusal: a single-turn image refuses the lowering flag and with it the whole DRIVE | `real-attempt-over-refusal` |
| 25 | Teleop L1 lowering sent only if the board's calibration matches | Not sent on mismatch | **Sent with a warning** on a `lift=mt` image; never on a single-turn image | Same, without the BAD_VALUE trap |
| 26 | Clock rate (`RateGuard`). Out of range: autonomy run latches stopped. Unverified: autonomy cancels the submit after 90 s; teleop holds its ARM until verified | — | **Unchanged in this work (Q3).** `RATE_OUT` means the ±1000 ppm bound itself does not hold. Continuing would need a new basis for the delay bound and command expiry, which is a separate design | Codex r1 #12 |

## 2. Host side (needed on the same truck day)

The firmware reports a part as off; the Jetson decides. Each new behaviour is keyed on what STATE shows, so it is a no-op with an old image:
- **Current sense invalid**: `SafetyWatch` ignores current while `CURRENT_SENSE_INVALID` is set and resets its timers. This applies in teleop and in autonomy, so a stale last value cannot stop the truck. The console shows "전류 측정 무효 — 칩 과전류 보호만".
- **Wheel stuck/polarity**: added to odometry's `ENCODER_CUT`, like gap/jump today. Autonomy then takes its existing `odometry_break` stop, a Jetson stop with its reason shown. Teleop shows "왼쪽 바퀴 엔코더 이상 — 개루프".
- **Steering cut / lift cut in autonomy**: the existing paths decide; lift is required for submission. Odometry treats `STEER_SENSOR_INVALID` as a steering break, like a NaN angle, because a cut steering may report a finite angle again while still cut (`gate_replay` already reads it so). These are Jetson stops with the reason shown first. Per-phase lift need is later work.
- **Teleop command-expiry brake** (`_video_brake_step`): only the five stop-class bits abort the brake; a newly raised part bit (e.g. current sense) must not send a DISARM in the middle of `stop_grace_ms`.
- **Rows 24–25** (calibration warning, L1 on a `lift=mt` image) go in this PR.
- **Console**: the part-off lines (`stop_why`, `parts.js`) for bits raised while ARMED in a plain arming, as DEGRADE shows them today.
- **Old host paths that keep stopping on a new image**: `--no-degrade`, survey and profile treat a steering NaN or wheel bits as a stop. That is a Jetson stop, so acceptable. `PART_FAULTS` (firmware) and `~STOP_FAULTS` (host) are not redefined, so an old image's DEGRADE exception keeps working.

## 3. Compatibility and order

- **Wire format**: unchanged. Semantics change on the normal image only: FAULT is entered by rows 2–5 and 7. Rows 10–16 bits are part reports.
- **Order**: PR-A is host (section 2, tolerant of both images). PR-B is firmware (rows 5, 10–18, 23), its C tests, mcu_model (wraps the core) and the HIL Python tests that expected FAULT/refusal, plus the mcu-link contract text and the non-bench 8-image size/objdump table. With host first, main never pairs the new mcu_model with a host that cannot read it.
- **Truck day**: flash the new normal image after both are merged. One line in `docs/plans/2026-12-08-real-hwday-operating-lines.md`. Check:
  - With the lift KTH absent (as on 12-08) or unplugged, a plain ARM is accepted from DISARMED. Wheels and steering answer teleop; the console shows the lift cut.
  - CLEAR acceptance is not checked on the truck (no simple way to make a real latch); the C tests and the HIL test do it. They latch a real FAULT (overcurrent), then CLEAR with the lift KTH or the ADC invalid, and judge acceptance and the re-init to DISARMED from STATE, not from the `CLEAR_FAULTS handled` log line.

## 4. Questions for the lead

- **Q1 (row 5)**: steering outside its end. Recommended: CLEAR and ARM allowed, outward duty zeroed, fault only on a new crossing. The alternative is today's refusal with a hand push.
- **Q2 (row 22)**: keep `ZERO_FIRST` (recommended).
- **Q3 (row 26)**: leave the clock-rate guard as it is in this work (recommended, needs its own design), or open a separate item.
- **Q4 (section 0)**: commission and bench images stay as they are (recommended).

## 5. Self-review

Codex plan review r1 (2026-12-11): one P1 and 13 P2, all taken.

| Finding | Taken as |
|---|---|
| P1: steering recovery could miss a stop; the first DRIVE becomes a steering return | Row 5 rule: crossing-based, cut steering not judged, first DRIVE's clip is the recovery |
| P2: Now columns missed DEGRADE / commission / CLEAR details | Rows 5, 10–13, 17–18 rewritten |
| P2: axis cut lifetime, L1 conditions, missing KTH losses and lift origin | Rows 10, 11, 23 |
| P2: plain vs DEGRADE wheels | Row 14 |
| P2: gap is a late tick in the normal image | Row 16 |
| P2: host judges stale current | Section 2 |
| P2: bench end paths | Out of scope (Q4) |
| P2: bench/commission refusals | Out of scope (Q4) |
| P2: missing output limits | Rows 8–9 and the kept-limits list |
| P2: old-host paths and masks | Section 2 last item; truck-day CLEAR check |
| P2: autonomy between PRs | Host first; section 2 |
| P2: clock-rate assumption wrong | Row 26 unchanged (Q3) |
| P2: single-turn lowering trap | Rows 24–25 |
| P2: bringup / bench tools | Out of scope (Q4) |
| P3: function names, codes, ZERO_FIRST detail | Fixed |

Codex plan review r2: one P1 and 8 P2, all taken. Plan reviews end here (cap 1–2); the implementation reviews follow.

| Finding | Taken as |
|---|---|
| P1: a steering cut mid-arming that comes back valid outside was not judged | Row 5: any valid sample outside while driving faults, except the ARM-time recovery |
| P2: "until next ARM" bits block the autonomy re-arm | Wheel-bit lifetime rule (1 s hold or open loop in this arming) |
| P2: a gap could become "stuck" | Row 16 restarts the episodes |
| P2: a cut steering with a finite angle | Section 2 odometry item |
| P2: the teleop brake aborts on any new bit | Section 2 brake item |
| P2: rows 24–25 had no PR | Section 2 |
| P2: Now errors (DEGRADE from DISARMED, ESTOP order, lift CLEAR rule) | Rows 5, 6, 18 |
| P2: driver boot path | Rows 2b, 3, 20 |
| P2: CLEAR regression needs a real latch | Section 3 truck-day item and tests |
| P3: multi-turn margin wording | Row 12 |
