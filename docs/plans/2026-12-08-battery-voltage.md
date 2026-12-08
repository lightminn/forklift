# Battery voltage on the real truck (2026-12-08)

Lead assignment 2026-12-08 (night), after a user confirmation: on main board V1.0 the battery divider `ADC_BAT = VCC/11`
(schematic sheet 3) reaches the MCU at **PC5 (`ADC12_INP8`)**. Sheet 2 shows PC5 unconnected, so the team wired this
link themselves. The asks:

1. The firmware reads PC5 slowly and averages it, without disturbing the current sense, and puts the result in STATE.
2. The host shows the battery voltage on the console screen and writes it to the records. The battery's
   specification is not known, so there is **no low-voltage warning**: the value is shown only.
3. The 1/11 divider and the ADC reference are board constants, with provenance `measured: false`.

Base: written on `lead/truck-night-clear` 46747aa3d, the image burned that night (steering ±45°, steer_pi 5/1.0,
overcurrent 10 A, the CLEAR fix). That branch reached main through #869 (45e6d01df), and this work was merged onto main
after it. The lead burns the new image.

## 1. The link: STATE grows a two-byte tail, version stays 4

v4 STATE has no spare field: every byte has a meaning, and all eight `flags` bits are used. Two ways were weighed.

| | A: version 5 | B: version 4, STATE 109 or 111 bytes |
|---|---|---|
| New host with tonight's board (v4, 109 bytes) | link dead: the version is refused | works; battery shown as none |
| Old host with the new board | link dead: the version is refused | link dead: every STATE dropped as a length error |
| Precedent | v3 → v4 (the lift tail) | `ARM` 12/13 bytes (teleop degraded parts 1.1) |
| Order on the day | host and board must change together | sync the host first, then burn |

**B is proposed.** The new host reads both boards, so the only rule is "sync the host before burning". With A, a
`jetson_sync` before the burn would cut tonight's board off. The contract owner (콘솔-실차자율) was asked on 2026-12-08,
and the answer is recorded in section 6.

- `STATE` is 109 bytes (no battery) or 111 bytes: the same 109 bytes followed by `battery_adc` u16.
- `battery_adc` is the averaged PC5 reading in **16-bit ADC counts** (0–65535, unsigned). It is 0 when there is no
  average yet (the first window after boot), when ADC2 failed to start, and on images without the input (HIL and plant
  models). The host shows 0 as "no value". A real 0 V at PC5 is also read as no value; with a battery connected that
  means the link is cut, which the operator sees the same way.
- The firmware always sends 111 bytes. The host decoder takes 109 (`battery_adc` = None) or 111. Any other length is a
  length error, as before.
- The body limit grows from 115 to 117 bytes on both sides (`LINK_BODY_MAX`, `framing.BODY_MAX`), and
  `LINK_WIRE_MAX` follows. The bench pair (`STATE` + `BENCH_STATE`) grows by two bytes. The bench generation token does
  not change, because the bench host decodes `STATE` with the same decoder.
- Fixed vectors: the existing `state_*` vectors keep their 109 bytes as the 109-byte form. One new vector,
  `state_0107` (`state_0104` plus `battery_adc` 0x5A5A), pins the 111-byte form. The firmware encodes it, and the host
  decodes both forms.
- The contract gets 3.3 (the field), section 6 (the vector) and section 7 (a version-4 amendment line).

## 2. Firmware

- **ADC2, not ADC1.** ADC1 runs the four IPROPI channels as an injected sequence started at the end of each 1 ms tick,
  and the injected sequence is already at its maximum length of 4. PC5 is `ADC12_INP8`, so ADC2 channel 8 reads it
  without touching ADC1's sequence, timing or calibration. ADC2 shares ADC12's clock and `ADC12_COMMON` (already set to
  independent mode by ADC1's start; `DUAL` = 0).
- **One regular conversion every 10 ticks, never overlapping ADC1.**
  - At the head of every 10th tick, right after ADC1's injected results are taken, `adc_bat_start()` sets `ADSTART`
    if no conversion is running.
  - At the tick end, before ADC1 starts, `adc_bat_finish()` waits for a running battery conversion for at most
    100 µs, then aborts it with `ADSTP` (ES0392 2.9.7: overlapping conversions on rev Y/W can lose accuracy). ADC1
    starts only once ADC2 is confirmed idle. If `ADSTART` does not clear even after the abort, the battery is switched
    off for good (value 0), and ADC1 is not started. `ADSTART` is read on every tick, with the battery on or off, so
    ADC1 resumes only on a tick that sees ADC2 idle. A stuck ADC2 leaves the currents stale, which the core judges.
  - `adc_bat_take()` reads `DR` at the next tick head if `EOC` is set.
  - Sample time is 810.5 cycles: the divider's source impedance is unknown, so a long sample is the safe side. One
    conversion takes about 26 µs at 32 MHz, or 52 µs on rev V's 16 MHz.
- **Average:** the mean of 16 consecutive readings, so a new value roughly every 160 ms, held until the next window
  completes. The average is board code. The core only copies the latest value into STATE.
- **Failure:** if ADC2 does not calibrate or enable within the same timeouts as ADC1, the battery value stays 0, and
  nothing else changes. The battery value takes no part in ARM, CLEAR or fault decisions.
- **Plumbing:**
  - `drive_inputs` gets `battery_adc` (u16, 0 = none), set by `board_hal.c` from the board's average;
  - `drive.c` copies it into `link_state.battery_adc`;
  - the HIL board, `mcu_model` and the plant set 0.
- **Bench image:** it gets the same input and field, since it is the same board.
- Pure parts (the averaging window and the register values) go in `adc_enc_cfg.h` or a small header, and are
  host-tested like the ADC1 values.

## 3. Host

- `McuState.battery_adc: int | None = None` (range 0–65535). `encode` writes 111 bytes when it is not None and
  109 bytes when it is None, so the models and tests can produce either form.
- **New config `config/real/battery.yaml`:**
  - `divider_ratio: 11` (schematic V1.0 sheet 3, `ADC_BAT = VCC/11`);
  - `adc_vref_v: 3.3` (VREF+ = VDDA, WeAct R9, the value the firmware already uses for IPROPI);
  - `adc_full_scale: 65535`;
  - provenance `{source: schematic_v1_sheet3_and_weact_r9, measured: false, until: a multimeter reading}`.
  - It is a new file **outside every binding** (not `vehicle.yaml`, `lidar.yaml` or the stop files), so adding or
    correcting it invalidates no survey bundle, `s5_safety`, `stop_model` or calibration ID.
  - `forklift_core.mcu_link.battery.volts(raw, cfg)` gives `raw / full_scale × vref × ratio`, or None for None or 0.
- **Console (teleop bridge):** the state message gains `battery: {"v": float | None, "measured": false}`. `ui.js` shows
  it in the readout panel as "배터리 23.4 V (추정 환산)", or "—" when there is no value. There is no colour and no
  threshold.
- **Records:**
  - the teleop and bring-up record rows come from `asdict(McuState)`, so `battery_adc` appears in every state row,
    and `sample_from_row` reads old rows without it as None;
  - the autonomy loop's per-STATE event (`real_loop` `{"t": "state", ...}`) gains `battery_adc`.
  - Volts are not written into the records: the raw value plus the config file reproduce them, and a corrected
    divider does not leave wrong numbers behind.
- **Not in this PR:** the battery value on the autonomy run's console. That console is built from the live runtime's
  state message, which belongs to 콘솔-실차자율. The field it needs (`McuState.battery_adc` and the converter) lands
  here, and the display is one line on its side.

## 4. Tests first

- Host (`tests/unit/mcu_link`):
  - 109- and 111-byte STATE decode;
  - 110 and 113 bytes refused;
  - a 117-byte body passes the framing, 118 does not;
  - vector `state_0107`;
  - encode round trip both ways;
  - `volts()` at 0, None, a mid value and full scale.
- Record rows: an old row without `battery_adc` reads back as None; a new row carries it.
- Console: the state message carries `battery.v` and `measured: false`; None shows "—".
- Firmware (`firmware/core/test`):
  - `test_link` encodes STATE at 111 bytes and matches `state_0107`;
  - `test_drive` copies `battery_adc` from inputs to STATE and treats 0 as none;
  - a host test of the board averaging (16 readings, the hold, the first window giving 0).
- Board build: all images build. The non-bench image table (size and objdump) against 46747aa3d goes in the PR. Every
  image changes by design (the STATE tail and the ADC2 code), and the table says so per image.
- The `teleop_nondegrade_frames.txt` golden is re-recorded, since STATE frames grow by two bytes.

## 5. Order on the day

1. Merge, then `sync_main` and `jetson_sync`, with the truck stopped.
2. **Restart the teleop bridge.** A running bridge keeps its old decoder and drops every 111-byte STATE. Then
   check that the bridge receives tonight's board (109-byte STATEs, battery shown as "—").
3. The lead burns the new image. The battery value appears.
4. Check it once against a multimeter on the battery terminals. A difference beyond about 3 % means correcting
   `divider_ratio` or `adc_vref_v` in `battery.yaml` and setting `measured: true` with the reading. No reflash is
   needed, but the bridge needs a restart to load the new values.
   - `battery.yaml` is a tracked `config/real` file, so it is inside the `jsync` hash. A correction made on the Jetson
     goes back through a commit and a merge before the next sync, otherwise the overwrite guard stops that sync.
   - A malformed file only blanks the volts: the loader turns every fault into one error, and the bridge starts
     without the scale.

## 6. Decisions and review

- Contract choice (B): **agreed by 콘솔-실차자율 on 2026-12-08**, with two conditions:
  1. the contract's STATE table and vectors get a 111-byte example (`state_0107`), and a 109-byte STATE decodes to
     `battery_adc` None, not 0;
  2. the record and replay tools (the teleop record, replay, `mcu_model`) are checked with grep for any place that
     assumes 109 bytes, and fixed in the same PR.

  The order on the day is host first, then burn.
- Codex review r1 (on the implementation, 074e40876): no P1, three P2, two P3.
  - P2: ES0392 2.9.7 says that on rev Y/W, conversions overlapping on several ADCs can lose accuracy even in independent
    mode. The battery conversion now starts at the tick head, right after ADC1's results are taken. At the tick end,
    before ADC1 starts, a battery conversion still running is waited for (at most 100 µs) and then aborted, so the two
    never overlap. ADC1's start moves at most about 52 µs later, once every 10 ticks. Section 2 is written that way
    now.
  - P2: the day's order lacked a bridge restart between the sync and the burn. Added in section 5.
  - P2: a malformed `battery.yaml` (bad YAML, `.inf`, a string provenance) raised past the bridge's handler. The loader
    now turns every fault into a `ValueError`, and tests cover each case.
  - P3: the teleop record header now carries `battery`: the file's hash and the scale used.
  - r2 (new thread, 2eb1f65ab): no P1, three P2, all taken.
    - The abort timeout path could still start ADC1 with ADC2 running. ADC1 now starts only once ADC2 is confirmed
      idle, as in section 2.
    - `!!bool maybe` (a YAML constructor `KeyError`) and an integer too large for a float (`OverflowError`) escaped
      the loader. Every content fault is now one `ValueError`.
    - A huge `divider_ratio` passes the finite check and makes the volts `inf`, which drops the whole console
      message. A conversion that is not finite now shows no volts.
  - r3 (8de08572c): no P1, one P2, taken. After switching the battery off, the next tick skipped the `ADSTART` check
    and started ADC1. `ADSTART` is now read on every tick, as in section 2.
  - P3, not taken: `link_tool` does not round-trip the battery tail. The C and Python sides are each pinned to vector
    `state_0107`.
