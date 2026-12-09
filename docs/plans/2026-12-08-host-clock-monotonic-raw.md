# Host link clock on CLOCK_MONOTONIC_RAW (plan only, after the hardware day)

Status: **A implemented as design v3** (lead 2026-12-09: after L2a). The B part (the console advice, the lead morning's
clock wait and the one-day timesyncd stop) is merged; the implementation design is "A: implementation design
(2026-12-09)" below, with the v3 changes after Codex round 2 in its last subsection.

## What happened (2026-12-08)

- Record `~/teleop_runs/teleop_20261208_214213_2138/teleop.jsonl` on the Jetson (boot 1260066154, reset POWER), started
  172 s after the Jetson booted. RateGuard (D5 3.11) went `out_of_range` at 9.5 s and held it for the 714 s session.
- The branch that fired is "the whole range outside 1 ± 0.001" (cumulative range [0.997442, 0.998844]), not the empty
  intersection.
- The anchors' bounds are sound by construction (DelayBound: the anchor STATE is measured in the cycle after the
  acknowledging one; b = receipt − write, write stamped before the first byte). With b ≈ 18 ms alone the true offset
  rose ≥ 221 ms over 10→36 s and fell ≥ 161 ms over 36→73 s: a real host/MCU rate difference of ≥ 0.86 % one way and
  ≥ 0.43 % the other. The 20 s lower envelope of (receipt − MCU time) is a saw-tooth of a few hundred ms for about
  300 s, then a few hundred ppm.
- The two 12-07 records (same board, started 3.5–4.7 h after the Jetson booted) show the envelope at −0.1 ms per 20 s
  and `verified`.
- The MCU time is TIM2 (`firmware/boards/weact_h743/src/timebase.c`). The bridge hands `time.monotonic_ns`
  (CLOCK_MONOTONIC) to the link and the Bridge (`tools/teleop_bridge.py` `main`). CLOCK_MONOTONIC takes the kernel
  PLL's phase correction; CLOCK_MONOTONIC_RAW does not.
- Reproduced on the Jetson the same night: after `systemctl restart systemd-timesyncd`, MONOTONIC/RAW ran about
  −1000 ppm and decayed over tens of seconds, reversing to +246 ppm at the next poll (a 22 ms correction). timesyncd
  passes `constant = log2(poll_s) − 4`; with ADJ_NANO the kernel applies offset/2^(2+constant) per second, so at a
  32 s poll a 150 ms correction is about 1.9 % in its first second (Codex review 2026-12-08, systemd v255/v257
  `timesyncd-manager.c`, Linux `kernel/time/ntp.c`). The ±500 ppm limit covers the frequency term and `adjtime`, not
  this phase term. The Jetson's RTC does not keep time without power, so every power-up starts with a large first
  correction over the network.

## A: the change to make later

(2026-12-08 wording, kept as the record; superseded by the v2 implementation design below, which moves only the
link's clock model and leaves the consumers in this table on MONOTONIC.)

Use CLOCK_MONOTONIC_RAW for the link and the control loop, keep CLOCK_MONOTONIC at the sensor and survey boundaries,
and convert at those boundaries. Codex's list of the places that must move together (2026-12-08):

| Where | Why |
|---|---|
| Link send/receive stamps, `run()`'s `cycle(now_ns)`, `open_first()`, the closing DISARM pump and `Bridge.close()` (`tools/teleop_bridge.py`), the MCU host's STATE freshness and DRIVE expiry (`src/forklift_core/plant/mcu_host.py`) | one clock for every comparison against a STATE's receipt; RateGuard alone on RAW would vouch for a DelayBound still on MONOTONIC |
| LiDAR drive permit (`tools/bridge_scan.py`: STATE history `host_ns − delay` interpolated against scans' `stamp_mono_ns`; scan age) and `src/forklift_core/sensors/scan_feed.py` | scans stamped on MONOTONIC by the adapter |
| Video teleop and profiles (`tools/d435i_owner.py`, `tools/teleop_camera.py`, `src/forklift_core/safety/arbiter.py` video expiry, `--profile` Enter in `src/forklift_core/plant/markers.py`) | camera and key stamps on MONOTONIC |
| Survey and map build (`src/forklift_core/live/survey_record.py`, `survey_build.py`), `tools/teleop_slam.py` LiveSlam, `real_slam_source.py`, the ROS `/clock` of `real_slam_bridge.py` | button, STATE and scan times meet in the survey windows and pose interpolation |

At a boundary convert **both ends of a STATE's measurable interval** conservatively; one offset taken at boot brings
the slew back as conversion error.

Tests first: a host clock slewed 1 % for 60 s against a steady MCU stays `verified` on RAW; a 0.9 % fast MCU is still
`out_of_range`; the LiDAR permit and the survey windows see the same poses as today with no slew.

## A: implementation design (2026-12-09, v2 after Codex and agy round 1)

v1 moved every host stamp of the real stack to RAW and converted the scan service's MONOTONIC stamps on receipt.
Round 1 (Codex P1: the conversion error, up to 0.1255 x a scan's ~0.15-0.25 s age, would have to be carried through the
autonomy layer, SLAM, the survey windows and the teleop expiry; P2s on observe/L4 records, direct SLAM sockets and
display freshness; agy: unstated premises on container time namespaces, ROS nodes reading MONOTONIC, stale processes)
showed that the error lives wherever a stamp crosses from one clock to the other, and v1 had that crossing at every
scan. v2 puts the crossing where the stamps are a few milliseconds apart: **inside the link**.

### D1. Only the link's clock model moves to RAW

The rate and delay arithmetic -- `DelayBound` (anchor offsets `receipt - MCU time` and their differences over up to
`anchor_max_age_s` = 2 s), `RateGuard` (anchor pairs over the boot's baseline) -- is the only place where host time is
divided by or differenced against MCU time over seconds; a slewed host clock is wrong there by the whole slew (1 % over
2 s = 20 ms in a delay bound, an `out_of_range` rate). Everything else in the stack compares host stamps with host
stamps (scans, camera, IMU, SLAM, survey, records, the console) and stays on CLOCK_MONOTONIC unchanged.

- `src/forklift_core/hostclock.py`: `pair_ns() -> (mono_ns, raw_ns)`, MONOTONIC and RAW read back to back.
- The link stamps every receipt and every frame write with `pair_ns()` where it stamps MONOTONIC today: the received
  message keeps `host_ns` (MONOTONIC, as now) and gains `raw_ns`; the write stamp handed to `DelayBound.written` gains
  its RAW twin. That covers the teleop bridge's link, `real_mcu_link` (including `ObserveTtyLink._done`, Codex r1),
  real autonomy and `real_loop`, and the bench tools that feed a `DelayBound`.
- `DelayBound` and `RateGuard` compute on the RAW stamps only: anchors, offsets, the rate range, the drift allowance.

### D2. The one conversion: the delay bound leaves the link as a MONOTONIC duration

A consumer uses a STATE's delay bound `b` as "measured within `[receipt - b, receipt]`" on the host clock it has,
MONOTONIC. `b` is a RAW duration ending at the receipt, at most a few tens of ms. Over a RAW interval `d` the
MONOTONIC clock advances at most `d x (1 + SLEW_MAX)`, so the bound handed out is

    delay_s = b_raw x (1 + SLEW_MAX),   SLEW_MAX = 0.1255

(kernel `ntp.c`: phase chunk at most `MAXPHASE >> (SHIFT_PLL + constant)` = 0.5 s >> 2 per second at constant 0, plus
the 500 ppm frequency limit; timesyncd at its default 32 s poll stays under 0.0505, Codex r1 checked the source). The
receipt instant itself needs no conversion: it is read on both clocks. At a typical 18 ms bound the factor adds 2.3 ms;
it is a fixed worst case because a correction can begin at any second boundary.

- The budgets stay stated for the RAW bound: where the bounds come converted, the budget is used as
  `hostclock.mono_budget_s(b) = b x (1 + SLEW_MAX)` for both the gate and the timing width, so `delay_s <= b x
  (1 + S)` is exactly `b_raw <= b` (a 28 ms bound is not pushed over the 30 ms budget) and the width covers every bound
  the gate passes (+3.8 ms at 30 ms; about 1 mm at the 0.3 m/s table speed). Teleop: `ScanPermit(delay_scale=1 + S)`
  (gate, width, command cap); autonomy: `assemble_run` takes `mono_budget_s(RUN_STATE_DELAY_S)` = 56.275 ms for
  `RealLoop.state_delay_s` (odometry inclusion, `place_scan`) and the layer table; observe: the same for LiveSlam.

### D3. Records

Records keep MONOTONIC stamps and the converted bound (`delay_bound_s`); no RAW stamp is written. The observe record's
header names `link_clock: monotonic_raw`, and the survey builder reads such a record's bounds against
`mono_budget_s(RUN_STATE_DELAY_S)`; a record without it (all records before this change) is read as before. The delay
terms carry `clock: raw | host`. Legacy stored bounds are never recomputed.

### D4. Not affected

The scan service, the SLAM bridge and its `/clock`, the camera/IMU owner, the survey and observe records, markers,
the console's ages: all stay on MONOTONIC, with no conversion and no cross-process change.

### D5. Tests first

- `DelayBound` + `RateGuard` over a 60 s run where MONOTONIC is slewed 1 % (and a -1000 ppm then +246 ppm reversal, the
  12-08 shape) against a steady MCU: `verified` and bounds that hold when fed RAW; `out_of_range` when fed the slewed
  MONOTONIC as both clocks (today's failure reproduced); a 0.9 % fast MCU is `out_of_range` on RAW.
- The converted `delay_s` contains the true MONOTONIC measurement time under a 12.55 % slew; the budget gate reads
  `b_raw`.
- Wiring: the teleop bridge, real autonomy, `real_loop`, observe and bench links put `raw_ns` on receipts and writes and
  `DelayBound` reads only those (a fake pair clock whose RAW and MONOTONIC differ by seconds catches a mix-up).
- Without a RAW lookup (records, the unit fakes) `DelayBound` behaves exactly as before; the existing suites pin that.

### D6. v3: changes after Codex round 2 (as implemented)

- **The pair is one clock, not a second argument.** `hostclock.PairClock` is the link's clock: each call reads
  MONOTONIC then RAW, returns MONOTONIC and keeps the RAW twin in a bounded table (`raw_of(stamp)`); the link, the
  Bridge (teleop) and `LoopTtyTransport` (autonomy, its default clock) and observe's `ReconnectingLink` use it, and
  `DelayBound(raw_of=clock.raw_of)` replaces each stamp by its twin. MONOTONIC first and RAW after a read returns, and
  the write pair taken before the first byte, make both ends conservative, so no pair-gap term (round 2 P2).
- **Strict mode.** With `raw_of`, a stamp without a twin is not used: no write stored, no anchor, no bound. Teleop no
  longer feeds abandoned frames to `frame_written` (their stamp is the abandonment); `RealLoop` no longer falls back
  from the first-byte stamp to the write completion when the delay bound is strict (round 2 P2).
- **Drift allowance on RAW.** RAW has no NTP frequency trim, so the relative rate includes the Jetson crystal: a strict
  bound's default allowance is `RATE_RHO_MAX` = 1000 ppm, the rate guard's own bound; teleop narrows it to the measured
  range (at least premise A3's 100 ppm) only once the rate is verified. Autonomy and observe have no rate guard and stay
  at 1000 ppm (round 2 P1; at most 2 ms more over a 2 s old anchor).
- **DRIVE validity crossing.** `valid_after_echo_ms` gives the MCU milliseconds a MONOTONIC span surely covers,
  `floor(span x (1 - RATE_RHO_MAX) / (1 + SLEW_MAX))` (150 ms -> 133 ms), so the board never runs past the host's
  expiry under a fast-slewed host clock and a fast MCU (round 2 P1).
- **Physical ages.** `encoder_speed(elapsed_scale=1 / (1 - S))` on the strict links: the receipt age feeding the
  acceleration and steering envelopes is an upper bound on real time under a slow-slewed clock (round 2 P1).
  `LiftSample.age_scale = (1 + S) / (1 - RATE_RHO_MAX)` turns the MCU's `lift_count_age_us` into a MONOTONIC length for
  the inside-free interval; shot records keep the factor (round 2 P2).
- **Implementation review round 1** (Codex):
  - The 4b approval tool reads the observe header's `link_clock`, as the run does (`LiftSample.raw_link`). The shared
    `height_bands` turns the MONOTONIC span into real time for the lift's travel.
  - The teleop survey and record headers name `link_clock`. Teleop live SLAM's `OdomSteps` takes the widened budget.
  - The autonomy ARM / arming-zero echo gate ends the board's window at the MONOTONIC lower bound of its MCU length
    (`mono_floor_ns`, with the zero's converted validity).
  - Bench console and bringup end their first-response wait at the upper bound (`mono_ceil_ns`).
  - The `--bench` / HIL model paths, whose MCU clock follows MONOTONIC (`mcu_model.c`), take MONOTONIC as the twin
    (`PairClock(raw=mono_ns)`): the strict path is unchanged and a slewing host does not latch the rate guard.
  - `mono_budget_s` rounds like `delay_s`.
- **DRIVE lives** (Codex implementation rounds 3-4, ws1 run 1):
  - The teleop decision life is stated on the board's clock: 100 MCU ms, as before this change. D5 section 10
    requires that a 30-80 ms bridge stall keeps the arm. The host's life is `mono_ceil_ns(100)` ≈ 112.7 ms, which
    `valid_after_echo_ms` turns back into 100 MCU ms. The stop-reach envelope takes the board's real-time bound
    (`OUT_LIFE_REAL_S` = 100 ms / 0.999).
  - The operator's command deadline and the lease stay host-clock contracts and shrink the safe way.
  - Autonomy's `DRIVE_LIFE_S` stays 100 ms of host time (88 MCU ms on the board). Its loop runs at 20 ms and has no
    stall-hold condition.
  - The escape's time end checks the board's earliest run-out on a DRIVE cut at the deadline (newest STATE's receipt
    less its delay bound, plus `mono_floor_ns` of the validity it would get). If that run-out comes before the next
    decision plus 5 ms, the escape ends now. "Next decision" means the later of the last real gap and a D5 stall of
    80 ms, so one late decision near the end still finds the board holding. The escape ends about 0.1 s before its
    4 s. The operator's command deadline and the lease cut every teleop DRIVE the same way and are renewed each cycle,
    so their lapse stopping the board is the general teleop rule; it is not specific to the escape (Codex round 5).
    The check applies only when the escape's cut is shorter than the decision's own life. When the life binds, the
    board holds the DRIVE as it holds any teleop DRIVE (Codex round 6).
  - The bench console and bring-up give a frame a life of their cap in MCU time, `mono_ceil_ns(cap)` on the host,
    the same rule as the teleop DRIVE. Without it, bring-up's tx_cut worst case (validity = cap on a fresh STATE)
    could not be met, because the board held 133 of its 150 ms (ws1 job 26642). The cap is the board's own limit.
    The board still never outlives the host's expiry.
  - Known trade-off of honouring the operator's deadline (Codex round 6). Suppose a command has only a few ms left
    because the console went about 1 s without a refresh (the command age limit is 1 s). A refresh that lands in the
    last ~12 % of that remainder can arrive after the board already stopped, because the board's validity is
    shortened by × 0.999 / 1.1255 so that it never outlives the deadline. The alternative is a board that may run past
    the operator's deadline under a slewed host clock, which is the round-2 P1 this change fixes. Before this change
    the echo age (5-10 ms) produced the same case. At the console's 50 Hz the window is never reached. Codex round 7
    accepted this as a trade-off. A possible later refinement: while the lease has life left, send a zero instead of a
    nonzero DRIVE that only a few ms of command remain for. The board then stays armed without driving past the old
    deadline. The end's zero then reaches the board while the last nonzero DRIVE still
    holds, rather than the board's own STOPPING stopping the session. This was already possible before this change:
    the board counts validity from the echo's acquisition, not the receipt.
- **Kept as a follow-up, not this PR** (Codex implementation round 1 P1, pre-existing): autonomy and observe have no
  rate guard. An MCU on its HSI fallback (the firmware does not report it) breaks any fixed drift allowance. Before
  this change they assumed 100 ppm unchecked; now they assume 1000 ppm, which is wider but still unchecked. The fix is
  a `RateGuard` in the autonomy loop and observe, gating as teleop does. It changes the arm sequence, so it gets its
  own PR.
- **Not changed** (round 2 P3): the offline clock maps (`bringup clock`, `m_entry`) stay on MONOTONIC and slew-sensitive;
  timesyncd's Frequency is the kernel trim and does not establish the relative rate.

One PR. Residual risk, written down: RAW is the crystal's own rate with no NTP frequency trim, so the RateGuard now
sees the Jetson crystal's error plus the MCU's (Jetson typically within tens of ppm; read `timedatectl
timesync-status`'s Frequency on the hardware day and add it to the field sheet's ① if it is near 1000 ppm).

## Not chosen

- RateGuard restarting on an empty intersection (the lead's first direction): it does not touch this case, and turning
  "outside" into a restart cannot tell a slewed host from a 0.9 % fast MCU.
- A re-verification window inside a boot (drop the latch, prove ±1000 ppm again on a fresh baseline before the next
  arm): Codex holds it would not disarm the guard, but it changes D5 3.11's latch and needs its own decision.
- v1 (every real-stack stamp on RAW, scans converted on receipt): the conversion error of a whole scan age would have
  to be carried by every scan consumer (Codex r1 P1); a later option, if ever needed, is native RAW stamps at
  acquisition in the scan image.
- The scan adapter on RAW too (the pair becomes system - RAW): that pair drifts with every slew and the frequency
  term, so `ESTABLISH_TOL_NS` (1 ms over ten scans) and `JUMP_NS` would refuse scans during a correction; and the SDK
  stamps would still be MONOTONIC inside the scan image.
- `timedatectl set-ntp false`: the Jetson's clock falls back to 1970 without power and the records' wall times break
  (lead 2026-12-08).
