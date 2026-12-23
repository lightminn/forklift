# A1 firmware: every fault, latch, refusal, limit, timeout and output cut

Tree: demo/fast b5f953710. `drive.c` is identical to the one in the image flashed on 2026-12-23 (8916aceda5a9, normal, open, waived).
Short names: `drive.c` = `firmware/core/src/drive.c`; `cfg` = `firmware/boards/weact_h743/src/board_config.c`; board files are under `firmware/boards/weact_h743/src/`.

## How to read it

- **Whole-truck latch**: any FAULT cuts all four channels at once (DRVOFF, the truck coasts) and stays until CLEAR_FAULTS and then a new ARM. The board never clears itself. The host sends CLEAR only on the operator's screen button (`tools/teleop_bridge.py:737`), and autonomy refuses a rearm with any fault bit but COMMAND_TIMEOUT and an estimated lift's (`src/forklift_core/live/real_autonomy.py:473-478`). So every FAULT waits for a person.
- **ARM only**: STOPPING 300 ms at wheel target 0, then DISARMED; the next ARM clears the bit.
- **Function only**: the truck stays armed.
- The five = command timeout, overcurrent/driver, steering out of range, E-stop, cycle overrun.

## What the truck records say (read 2026-12-23, laptop copies only)

Teleop records of 2026-12-08, -21, -22 and two of 2026-12-23: 1,786,219 STATE rows, 726,506 of them ARMED. Some files are longer copies of the same recording, so rows are not unique events. Not covered: records left on the Jetson, and any run after the 8916aceda image unless it is in those files.

- FAULT 0, ESTOP 0, reject_reason always NONE, driver_status always 0xC0, steering CRC errors 0. No encoder or steering bit was ever set.
- COMMAND_TIMEOUT: one expiry seen happening (boot time 287.91 s, `2026-12-22/steer_yaw-loop1..3`, ARMED to STOPPING); one more record starts with the bit already set (`2026-12-22/current_trip`). Cause not looked up.
- cycle_overruns: 7 on one boot (11536128), 0 on the others, none counted while armed.
- **Wheel current passes 10 A for 1-2 consecutive STATE rows (10 ms apart) right after the duty goes to 0**: 12-15.7 A (15,675 mA appears repeatedly, so probably the top of the scale) after 0.8 duty, 10-12 A after 0.39-0.7. The limit is >10 A for 20 ms. It never tripped here.

## A. Can end the arming of the whole truck

| # | Rule, place, value | Trigger and duration | Result | One of the five? | Short blip ends the run? | Basis; other cover | Verdict and smallest change | Likelihood; worst harm if changed | Tests short AND long | Sure? |
|---|---|---|---|---|---|---|---|---|---|---|
| 1 | Command expiry `drive.c:1759-1771`; `cfg:44` 150 ms, actual DRIVE life set by the host (100 MCU ms teleop, 88 autonomy) | no fresh DRIVE for one tick past the deadline | ARM only | yes | YES: a stall just past 88-100 ms ends the arming even if commands return at once | plan 3.4; host also stops | **AUTO-RESUME.** Keep the stop. While stopping for expiry alone, a fresh DRIVE of the same boot and arm_gen, zero first, returns to ARMED | medium: 1 seen in the records. Harm: motion resumes, only on a fresh echo-checked command | long: `freshness_and_deadline`, `expiry_wins_over_a_late_drive`, `stopping_keeps_outputs_on`; short resume: no | board CONFIRMED; host rearm partly read |
| 2 | ARM's own expiry `drive.c:2020-2021`, echo + 150 ms | ARM not followed by a zero DRIVE | ARM only | no (borrowed from the first) | yes, the arming fails | none for this use; nothing moves before a zero DRIVE | **LOOSEN** to about 1 s for the ARM's deadline only | low-medium (slow bridge cycle at arming). Harm: outputs on at zero for longer | `arm_alone_expires` long only | CONFIRMED |
| 3 | ARM refused STOPPING `drive.c:1882-1883`, 300 ms (`cfg:45`) | ARM during the stopping time | refused, retry works | no | no | plan, S5 pending | **KEEP** (moot with 1) | low | `arm_rejection_order` | CONFIRMED |
| 4 | nFAULT low `drive.c:1788-1818`, pins `board_hal.c:40` | ONE 1 ms sample | whole-truck latch | yes (driver) | YES | none for one sample. The chip cuts its own output. nFAULT also means overtemperature, undervoltage, SPI error (`drv8244.h:15-21`) | **LOOSEN** (USER DECISION, driver fault is on the must-stay list): confirm over about 3 samples; re-init by itself for non-overcurrent causes, latch overcurrent or repeats | low-medium: 0 in the records, but the steering driver latched on overtemperature on the bench 11-27 and 11-30, and steering now runs to duty 1.0. Harm: a failing driver is retried | `driver_fault_and_reinit`: one tick latches, and long; "blip survives": no | firmware CONFIRMED; datasheet recovery UNSURE |
| 5 | SPI status poll: no answer in 3 ms `drive.c:556-570` (`cfg:48`); invalid answer `drive.c:602-604` | ONE lost or bad frame; about 200 frames/s | whole-truck latch | counted as driver, but it is a communication error | YES | 3 ms = design, at least 2 periods. nFAULT covers real driver faults independently | **RETRY**: poll again; fault after about 10 bad polls in a row on one channel | low: 0 in the records. Harm: a dead chip noticed about 200 ms later | long only: `spi_refusal_and_timeout` (20 ticks) | CONFIRMED |
| 6 | Driver init fails once after a CLEAR `drive.c:466-477, 512-529`; retry 100 ms (`cfg:46`) | first init attempt after CLEAR | latches again although the 100 ms retries go on | driver | yes: another CLEAR needed | none; the power-on path retries forever | **AUTO-RESUME**: stay in BOOT and retry, as at power-on | low (hot driver). Harm: none, outputs stay off until ready and a new ARM | `driver_fault_and_reinit` | CONFIRMED |
| 7 | Overcurrent `drive.c:1312-1324`; `cfg:98` 10 A all channels, `cfg:117` 20 ms | >10 A for 20 ms | whole-truck latch | yes | a blip under 20 ms: no | 10 A: user 2026-12-08 (5 A tripped every floor start), S3 pending. 20 ms: none found | **KEEP** (must-stay). For the user: an ordinary release from high duty already gives 12-15.7 A for 10-20 ms. Ramping the duty to 0 on an ordinary release would avoid that without touching the limit. Also: a lift overcurrent cuts the whole truck, not the lift alone | medium: hand driving now reaches duty 1.0, and the records stop at 0.8. Harm of a ramp: slightly longer stop | `overcurrent` 19 ms stays, 20 ms faults: both | CONFIRMED; effect of 1.0 duty is inferred |
| 8 | Steering out of range `drive.c:1027-1039, 1292`; +-0.7854 rad | ONE valid sample | whole-truck latch | yes | YES | range from the steering map; the mechanism ends at +-30.3 deg (0.53 rad), so only a misread or slipped magnet gets there | **LOOSEN**: keep the stop, need about 5 samples in a row (5 ms) | low: 0 in the records. Harm: 5 ms later | `current_sense_and_sensor_faults` and `fault_on_the_last_stopping_cycle_latches` assert the one-sample fault | CONFIRMED |
| 9 | E-stop input `drive.c:1820-1828`; ARM refusals `:1908`, `:1915` | input active | whole-truck latch | yes | yes, intended | not wired on V1.0 (`cfg:162`, `board_hal.c:42`), waiver build | **KEEP** (must-stay) | none on this board | `estop_latch_and_clear` | CONFIRMED |
| 10 | Cycle overrun `app.c:115` (>2 ms), `drive.c:1325-1328`, `cfg:50` 5 in a row | about 10 ms of late cycles | whole-truck latch | yes | no: fewer than 5 pass | "board choice" | **KEEP** | low: 7 single counts on one boot, not armed | `overruns`, `overruns_and_watchdog`: both | CONFIRMED |
| 11 | DISARM `drive.c:2790-2809` | operator or host asks | ARM only | operator stop | n/a | contract | **KEEP** (must-stay) | n/a | yes | CONFIRMED |
| 12 | Watchdog 47.6-53.8 ms `iwdg.c:10`, kick `app.c:187`; `safe_stop` on NMI/HardFault/stray IRQ `vectors.c:21-41`; clock loss `clock.c:128` | firmware hung or crashed | reset, new boot_id, new ARM | crash form of overrun | n/a | design | **KEEP** | low | `overruns_and_watchdog` | CONFIRMED |

## B. Switches a function off, but often for the rest of the arming

| # | Rule, place, value | Trigger and duration | Result | Short blip ends the run? | Basis; other cover | Verdict and smallest change | Likelihood; worst harm if changed | Tests short AND long | Sure? |
|---|---|---|---|---|---|---|---|---|---|
| 13 | Steering sensor cut `drive.c:1290`, `abs_axis.c:77-83`, `cfg:81` 3 samples | 3 ms of bad readings | steering off for the REST of the arming; wheels keep driving; the host sees STEER_SENSOR_INVALID | YES in effect: the truck cannot steer until a new ARM | 3: none found | **AUTO-RESUME** after about 20 ms of good in-range readings, starting from the measured angle. An operator's STEER_OFF stays | low-medium (connector): 0 CRC errors in the records. Harm: steering re-engages at its present angle | under 3 samples: `crc_and_freshness_streaks`; `degrade_axis_cut_is_sticky` asserts the stickiness | board CONFIRMED; host reaction UNSURE |
| 14 | Wheel "stuck" `drive.c:1227-1236`, open loop `:998-1004`; `cfg:204-206` duty 0.1, 200 ms, 50 counts | a wheel under duty that does not turn for 200 ms | that wheel open loop for the REST of the arming | YES in effect: feed-forward duty about 0.047 is below the 0.076-0.109 needed to start (`docs/validation/2026-12-22-low-speed-start/README.md`), so it does not start again | none found | **AUTO-RESUME** to closed loop when counts move; also raise to about 1 s | medium with a loaded pallet or a block; 0 in the records. Harm: a dead encoder is driven about 1 s longer | `v2_stuck`, `wheel_open_loop_for_the_arming`; recovery: no | board CONFIRMED; host (`real_loop.py:3663`) partly read |
| 15 | Wheel wrong-way `drive.c:1241-1266`; `cfg:207-210` 0.1, 50 ms, 0.5 rad/s, 1000 ms | speed rising against the duty | same open loop | yes in effect | none found | **AUTO-RESUME** after about 1 s of the right sign | low. Harm: a truly reversed encoder runs away again until detected | `v2_polarity` | CONFIRMED |
| 16 | Wheel count jump `drive.c:1070-1072, 1016-1017`; `cfg:203` 17.01 rad/s | ONE sample | same open loop, flag held | yes in effect | bench 12-02 x1.25 | **AUTO-RESUME** after about 200 ms of good steps | low: 0 in the records. Harm: position off by that jump (as now) | `v2_gap_and_jump` | CONFIRMED |
| 17 | Wheel report hold `drive.h:86` 1000 ms, gap `drive.c:1054-1061` (about 14 ms) | one gap event | report only, but kept up 1 s; host skips speed on it (`real_teleop.py:264, 624`) | a 14 ms gap becomes 1 s of "no speed" on the host | none found | **LOOSEN** the hold to a few STATE periods (about 50 ms) | low. Harm: a console misses a short event | `gap_restarts_the_episodes` | host effect UNSURE |
| 18 | Closed-loop wheel duty cap 0.3 `cfg:58`, applied `drive.c:3054-3057` | load needs more than 0.3 | wheel stands; host stall watch then ends the leg | n/a | "deliberately low starting values", S4 pending. Overcurrent covers it | **LOOSEN** to 1.0 (user 2026-12-21: no arbitrary duty caps). Open loop already has 1.0 | medium when loaded. Harm: integrator pushes harder at a block, up to 10 A | cap only | CONFIRMED |
| 19 | Steering end-stall `drive.c:2997-3028`; `cfg:63-66` 300 ms, <0.005 rad at >=0.8 duty, then 0.3 | steering does not move | 0.3 duty until it moves or the target changes | no, but floor friction can hold it there | lead 12-09 | **RETRY**: full duty again every about 2 s | low-medium standing under load. Harm: brief stall heating | `steer_end_stall_holds_a_lower_duty` | CONFIRMED |
| 20 | Lift sensor cut `drive.c:1291`, `cfg:83-89` | 3 ms of bad readings | height control off; press still works | no: this is the normal state of this truck | none found | **KEEP** | none now | `degrade_axis_cut_is_sticky` | CONFIRMED |
| 21 | Press refused drops the whole DRIVE (BAD_VALUE) `drive.c:2084-2094` | lift press while the lift reads valid, wheels not 0, etc. | frame refused; if repeated, row 1 follows | YES if it lasts about 100 ms | contract | **LOOSEN**: ignore the press, obey the rest, report | low: host pre-checks. Harm: none, the fork stays | `the_press_is_refused_where_it_may_not_move` asserts it | CONFIRMED |
| 22 | Press cap 3 s `drive.c:931-934`, `cfg:145-148` | press held 3 s | fork stops until a DRIVE without the bit | n/a | provisional | **LOOSEN** to the 10 s the validator allows, or by lift height | medium for a full lift. Harm: motor pushes at the end stop longer (overcurrent only above 10 A) | `the_raise_ends_at_its_cap_and_without_commands` | cap CONFIRMED; lift time UNSURE |
| 23 | Bottom detection `drive.c:935-943`, 0.3 A for 100 ms | current while lowering at the board's own duty | lowering ends early | 100 ms is enough | provisional | **LOOSEN** once the running current is measured | low. Harm: pushes at the bottom up to the cap | `the_current_ends_a_lowering_only` | CONFIRMED |

## C. Refusals, clips, start-up, build

| # | Rule and place | Result | Verdict | Note and tests |
|---|---|---|---|---|
| 24 | Current sense invalid, 5 ticks `drive.c:1123-1128` | overcurrent watch pauses, resumes on the first good sample | **KEEP** | already soft; `current_sense_and_sensor_faults` |
| 25 | Lift at its range end `drive.c:3084-3093` | outward duty 0 only | **KEEP** | already soft; `lift_past_its_end_holds` |
| 26 | ARM refusals `drive.c:1852-1924`: flags, boot, echo older than 150 ms, build, not ready, not disarmed, latched | refused, retry works | **KEEP** | standing still, protocol identity; no sensor condition left. `arm_rejection_order`, `arming_whatever_the_sensors_read` |
| 27 | DRIVE refusals `drive.c:2044-2067`: boot, not armed, arm_gen, echo, seq, zero first | that frame only | **KEEP** | small extra: a non-finite value for an axis already cut (`:2085, :2096`) need not refuse the rest. `seq_rules` |
| 28 | CLEAR refusals `drive.c:2363-2391`: boot, active e-stop; silent outside FAULT/ESTOP | refused | **KEEP** | sensor conditions already removed. `clear_takes_a_cut_kth` |
| 29 | Clips and slews: steering 3.0 rad/s, lift 0.02 m/s, wheel 8.0 rad/s, duty slew 2.0/s (`cfg:90-94, 196`, `drive.c:2839-2849`), reversal waits for PWM 0 (`motor_out_tim1.c:136-150`) | value limited | **KEEP** | no stop |
| 30 | Boot failures `clock.c:36,46,101,111,118,125`, `main.c:63,72,76,81`, `rng.c:16-19`, `encoder.c:26` | watchdog reset, tries again | **KEEP** | already retries by itself |
| 31 | USB start fails once `link_usb.c:62-64, 74-76, 354` | link silent until a power cycle | **RETRY** | start again every second or let the watchdog reset. Low. Harm: none, outputs are off. No test |
| 32 | SPI unit stuck busy: `drv_spi.c:45` (`g_busy`), `kth_spi.c:58` (`g_stage`); `spi_common.h:60-82` has no timeout or re-init | one lost end-of-transfer interrupt: driver FAULT that CLEAR cannot fix, or steering cut for good | **RETRY** | reset the SPI unit after a few ms busy. Low, 0 in the records. No test found |
| 33 | STATE dropped when the send ring is full `app.c:73-77`; bad received frames dropped `link.c:558-582` | counted, go on | **KEEP** | already soft |
| 34 | Multi-turn lift, NOT compiled now `drive.c:867-881` | any reset but power-on, or one count loss, makes the lift invalid until a power cycle | **AUTO-RESUME** | re-anchor or re-home before it is enabled. Function only. `variants/test_drive_lift_mt.c` not read |
| 35 | Commission and bench images only: `drive.c:1154-1190, 1377-1399, 1565-1706, 1900-1902, 2106-2211, 2396-2663`, `bench_hold.c:357-361` | run ends | **KEEP** | measuring tools, left alone by the plan's Q4; not on the truck's image |
| 36 | Build gates: `CMakeLists.txt`, `check_protection_record.cmake`, `drive_config_valid` `drive.c:57-199` | no image | **KEEP** | never act on a running truck |

HOME: the firmware has no homing command yet, so there is no HOME refusal.

## Count (36 rows)

KEEP 17 · LOOSEN 8 · AUTO-RESUME 7 · RETRY 4 · WARN-ONLY 0 · REMOVE 0

Whole-truck latch needing CLEAR and ARM: rows 4-10 (6 is the repeat latch after a CLEAR). ARM only: 1, 2, 11, 12. Function off for the rest of the arming: 13-16, 20.

All whole-truck stops in the operating image belong to the user's five. Row 5 does so only by name.

## Already softened well (15)

Lift sensor loss no longer faults; steering sensor loss no longer faults; lift range end; current-sense loss; wheel gap; no sensor condition on ARM; none on CLEAR; steering outside its range at the ARM may recover; driver init at power-on retries forever; fewer than 3 bad steering samples are held; a refused DRIVE costs one frame; COMMAND_TIMEOUT is cleared by the next ARM; clock falls back to the internal source; a torn encoder read keeps the last value; battery reading failure only blanks the reading.

## Not read

`bench_pwm.c`, `bench_kth.c`, `motor_pins.h`, `clock_config.h`, `motor_out_locked.c`, `board_hal_hil.c`, `usb_descriptors.c`, `tools/link_tool.c`, `tools/compare_images.sh`, `firmware/plant/*`, most test bodies (test names checked, selected bodies read), the DRV8244 datasheet. Partly read: `bench_hold.c`, `wheel_enc.c`, `tools/mcu_model.c`, `adc_enc_cfg.h`, CMake files, and the host files named above.
