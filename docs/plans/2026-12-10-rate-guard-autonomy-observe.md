# MCU clock-rate guard on the autonomy and observe links (2026-12-10)

Follow-up to [host clock MONOTONIC_RAW](2026-12-08-host-clock-monotonic-raw.md) (#890, D6 follow-up; lead 2026-12-10).

## Problem

The teleop bridge checks the MCU clock rate online (`RateGuard`, D5 3.11) and arms only on a verified rate. The
autonomy run (`real_loop.RealLoop` via `real_run.assemble_run`) and the observe run (`tools/real_observe.py`) have a
`DelayBound` but no `RateGuard`:

- Before #890 their delay bound assumed premise A3 (100 ppm) without checking it.
- Since #890 their strict RAW bound assumes `RATE_RHO_MAX` = 1000 ppm, also without checking it.
- An MCU running on the HSI fallback (about 1 % off) would give delay bounds that do not hold. The bound feeds STATE
  freshness, DRIVE expiry and the odometry ages.

This was pre-existing; Codex accepted deferring it from #890.

## Decisions

D1. **RealLoop owns a `RateGuard(RATE_RHO_MAX)`** (`loop.rate`), fed exactly as the teleop core feeds its own.
  - In `_on_state`, after `delay_bound.add(sample)`, a new `delay_bound.last_anchor` goes to `rate.add`.
  - It resets with the delay bound's `restart_check` (the resession on a new boot) and on its own boot change.
  - A same-boot device loss does not reset it. The MCU clock runs on, and RealLoop's anchors already survive a reopen
    (a device loss latches the permit anyway).
  - Not in RealLoop when `delay_bound` is None: the CPU rigs pass None.

D2. **The drift allowance follows the guard only on a strict (RAW) link.**
  - Verified: `delay_bound.drift_max = rate.drift_allowance(DRIFT_PREMISE)`. Otherwise `base_drift` (1000 ppm), the
    teleop rule.
  - On a MONOTONIC link (`raw_of` None, unit rigs) the premise 100 ppm stays as today, so those bounds and records do
    not change.

D3. **Readiness reads the verdict through `Evidence.link_reason`.** Its comment already lists "clock rate" among the
  common MCU checks.
  - `assemble_run`'s `link_reason` returns `clock_rate` when the verdict is out of range, after `stale` and
    `build:*`. It surfaces as `link:clock_rate`: a submit is refused (`not_ready:link:clock_rate`), a drive latches.
  - **An unverified rate is not a refusal (lead 2026-12-10, user policy 2026-12-05 "try to the end"; the 12-08
    remark on making the operator press again).** The submit is taken; the mission's ARM waits while
    `LinkRate.waiting()` (a strict link, verdict neither verified nor out of range), and goes by itself once
    verified. `real_status["rate"]` carries `holding_arm_s` and `hold_limit_s`; the console shows "보드 시계 확인 중 ·
    n s" at the top of the real panel. Past `RATE_HOLD_S` = 90 s (b/ρ is 10–40 s on the real link) the mission ends
    `cancelled` / `clock_rate_unverified`. An out-of-range verdict is still a latch, never a wait.
  - The hold is bound to the mission from its first tick until its ARM is asked; another brief wait does not restart
    it, and the deadline is judged before a verdict may release it (Codex impl r2 P2-3). While it holds, the work
    clocks stand still through one wait that the ARM's exchange then continues (r2 P2-1: the approach's tracking
    limit started at the plan's adoption), and the host's lift ramp does not step (r2 P2-2).
  - A verdict only goes back to unverified on a new boot, which already latches. So in practice the drive-stage latch
    is `out_of_range` found mid-run, the D5 3.11 "authorization taken away".
  - A rig's own `link_reason` lambda is untouched.
  - The rate reasons apply on a strict (RAW-twinned) bound only. Every production transport is strict since #890
    (operating `LoopTtyTransport` → `PairClock()`; HIL and replay → `PairClock(raw=mono_ns)`). The operating run
    (`Client.REAL`) refuses to assemble on a non-strict bound (`link_clock_not_raw`). A non-strict bound is
    therefore a unit assembly (`test_real_run.py` submits within 1 s of virtual time), which keeps today's behaviour
    (Codex plan r1 P2-4).
  - **Immediate revocation (Codex plan r1 P2-2).** `link_reason` is read only when a submit, ARM or DRIVE is judged,
    so an `out_of_range` first found during `STOP_PENDING` (the S10 stop DRIVE already out, nothing new to judge)
    would not latch. RealLoop therefore checks right after the tick's receive and before `permit.tick()`: a verdict
    that has just become `out_of_range` while the permit is `ARMING` / `READY` / `DRIVING` / `STOP_PENDING` calls
    `permit.latch(now, "link:clock_rate")`. That is the teleop core's D5 3.11 stop + disarm.

D4. **Status and console.**
  - `real_status` gains `"rate": {"verdict", "range", "progress_s"}`. `range` is `[lo, hi]` with an unbounded `hi`
    sent as `null`: `console.wire.encode()` drops a message holding `inf` (Codex plan r1 P2-5). Tested through
    `console/live`'s WebSocket, not the monitor gateway.
  - `console/web/js/profile.js` gets one refusal line, `not_ready:link:clock_rate` (out of range; restart the executor,
    and if it repeats check the board clock). `realpanel.js clockRateNotice` puts the check (with the held ARM's
    seconds) or the out-of-range stop at the top of the real panel (`#rp-clock`).
  - The run record gets one row per verdict change (`{"t": "rate", "verdict", "range"}`).

D5. **Observe records and warns; it never refuses.** observe drives nothing: it sends DISARM only.
  - `real_observe` keeps a `RateGuard` on its `DelayBound`, with the D2 drift rule.
  - It writes a header-time-stamped row on every verdict change.
  - When out of range it prints one warning and goes on (user policy 2026-12-05: accuracy shortfalls are warned and
    recorded, not refused).
  - Flagging a survey bundle built from an unverified or out-of-range record is left for later (the record row is enough
    to find one).

D5b. **The 4b approval reads the verdict (Codex plan r1 P1).** `tools/hwday/inside_free_4b.py` pairs scans with
  lift samples using observe's `delay_bound_s` and sizes the height error from them. A 1 % fast MCU under a 1000 ppm
  allowance makes those intervals about 18 ms short over 2 s, which could approve `inside_free_observed` on samples
  that do not cover the scan. So:
  - The shot is unusable when its record is not whole: the `.ok` must name these bytes and the last row must be a
    complete end (Codex plan r2 P1: a cut record could hide a later `out_of_range`). It is also unusable when the rate
    ever reached `out_of_range`, or when the verdict standing at any STATE of the chosen shot (the latest rate row
    received before it) is not `verified` on that STATE's boot (Codex impl r1 P1: a later boot's or connection's
    verdict says nothing of the shot). The reasons are
    `observe_record_incomplete`, `rate_out_of_range` and `rate_unverified` (`record_trust` in the tool). `approve`
    judges the shot again from the same bytes, so it refuses as `shot_not_usable`.
  - `capture --seconds` default 10 → 40 s, so an ordinary capture verifies. The real link's bound is about 10–20 ms;
    verification takes about b/ρ, i.e. 10–20 s.
  This is a refusal because 4b approves a measured setting; observe itself still only warns.

D6. **Truck-day check.** Order sheet ①a (#891) covers teleop only. After this PR, the autonomy console's first run of
  the day shows the verdict in `real_status`; no extra truck-day step.

## Tests (first)

- RealLoop (unit, a strict `DelayBound` on a fake STATE feed):
  - an MCU at rate 1 verifies after the baseline;
  - a 1 % fast MCU goes out of range and the drive-stage readiness latches `link:clock_rate`;
  - unverified takes the submit and holds its ARM until verified, then arms by itself; a verdict that never comes ends
    the mission `clock_rate_unverified` (rig, `RATE_HOLD_S` patched);
  - an out-of-range edge found in a receive that then raises still latches `link:clock_rate` first (impl r1 P2-3);
  - a new boot resets;
  - on a non-strict bound `drift_max` stays 100 ppm.
- `assemble_run` evidence: `link_reason` order (stale → build → clock rate).
- HIL (`test_real_run_hil*.py`, operating, bundle 2, imu, slam). Codex reproduced the wait with the operating
  ρ = 1e-3: a 10/20/30/40 ms round-trip bound verifies after 11/21/31/41 s. That breaks tests that must be driving
  by 16 s of model time (the STATE cut test). Hence (Codex plan r1 P2-3):
  - `assemble_run(rate_rho=None → real_run.RUN_RATE_RHO = 0.001)`. The HIL CLI takes `--hil-rate-rho` (default
    0.05, as the teleop HIL tests use, but a replay keeps 0.001), and the operating run's HIL-argument refusal list
    refuses it.
  - A quick ρ never widens the bound: once verified, the drift allowance is `min(base 1000 ppm, measured deviation)`
    (Codex plan r2 P2-2: at ρ 0.05 the bound grew from 44 to 68 ms, past the 56.275 ms budget).
  - The operating pty child (`tests/integration/real_operating_child.py`) passes `PairClock(raw=mono_ns)` and the same
    ρ through its in-process hooks. Today it gets the default `PairClock()`, a real RAW against the model's MONOTONIC.
  - The submitting helpers wait for `status["rate"]["verdict"] == "verified"`. Each test is checked to still reach
    its own D5/IMU/STATE-cut verdict.
  - One HIL test submits before verification, sees the refusal, then submits again and runs.
  - One HIL test at the operating ρ checks only that verification completes (≤ 60 s).
- observe: a fast fake MCU writes the `out_of_range` row and the warning; the run goes on.
- RealLoop (rig): the out-of-range transition is injected at the very tick (Codex plan r2 P2-3; a 1 % drift is not
  detected within the 100 ms stop ACK window) while driving, in STOP_PENDING (latched as `link:clock_rate`, not
  `s10_stopped`) and with the permit OFF (nothing to latch).
- 4b: a record without `verified` and one with `out_of_range` are refused; a verified one approves as before.
- Mutation checks: without the D3 line the 1 % test passes a submit; without D1's reset a reboot keeps the old verdict.

## Out of scope

- A per-boot re-verification window after out of range (it changes the D5 3.11 latch; own decision).
- The clock-source STATE flag and the HSE wait (firmware; postponed with #890).

## Self-review

- Codex plan round 1 (fresh thread): 1 P1 (4b approval on unchecked bounds → D5b) and 4 P2 (STOP_PENDING revocation;
  HIL wait → `--hil-rate-rho`; unit assemblies on non-strict bounds → strict-only, operating refuses non-strict;
  `inf` range breaks the wire → `null`). It agreed with D1's feeding point and reset policy, and with rearm needing no
  check of its own (the next submit and ARM read readiness).
- Codex plan round 2: 1 P1 (4b must check the record is whole) and 2 P2 (the quick HIL ρ widened the drift allowance
  past the budget, so it is now capped at base and replay keeps 0.001; the STOP_PENDING test must inject the
  transition at that tick). All were taken.
- Lead 2026-12-10: an unverified rate holds the submitted mission's ARM instead of refusing the submit (D3, D4).
- Codex implementation round 1: 1 P1 and 3 P2, all taken. P1: the 4b trust binds the shot's STATEs to the verdict
  standing on their boot. P2-2: `LinkRate.reset` marks the bound's kept anchor used, so a same-boot reconnect builds a
  new baseline. P2-3: the failed-receive path latches the out-of-range edge before `permit.tick`. P2-4: a replay on
  any bound other than 0.001 is marked `not_for_judgement` (`rate_rho_relaxed`) in its head.
- Codex implementation round 2: 3 P2, all taken (the hold was work time; the lift ramp stepped under it; its deadline
  could restart or be skipped).
