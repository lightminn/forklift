/* Drive core: safety state machine, command freshness/expiry and the four motor channels.
   Design: docs/design/2026-10-22-mcu-firmware-core.md sections 3-6; wire values follow the
   mcu-link/1 contract. Pure: time and inputs come in as arguments. */
#ifndef FW_DRIVE_H
#define FW_DRIVE_H

#include <stdbool.h>
#include <stdint.h>

#include "fw/abs_axis.h"
#include "fw/drv8244.h"
#include "fw/bench_hold.h"
#include "fw/bench_kth.h"
#include "fw/kth_turns.h"
#include "fw/link.h"
#include "fw/pi.h"
#include "fw/wheel_enc.h"

enum { DRIVE_CH_L, DRIVE_CH_R, DRIVE_CH_M, DRIVE_CH_H, DRIVE_CH_COUNT };

/* Modes (STATE.mode). */
#define DRIVE_MODE_BOOT 0u
#define DRIVE_MODE_DISARMED 1u
#define DRIVE_MODE_ARMED 2u
#define DRIVE_MODE_STOPPING 3u
#define DRIVE_MODE_FAULT 4u
#define DRIVE_MODE_ESTOP 5u

/* Reject reasons (STATE.reject_reason). */
#define DRIVE_REJECT_NONE 0u
#define DRIVE_REJECT_BAD_VALUE 1u
#define DRIVE_REJECT_NOT_ARMED 2u
#define DRIVE_REJECT_LATCHED 3u
#define DRIVE_REJECT_ESTOP_ACTIVE 4u
#define DRIVE_REJECT_DRIVER_NOT_READY 5u
#define DRIVE_REJECT_STALE_SEQ 6u
#define DRIVE_REJECT_ZERO_FIRST 7u
#define DRIVE_REJECT_BOOT_MISMATCH 8u
#define DRIVE_REJECT_ARM_GEN_MISMATCH 9u
#define DRIVE_REJECT_STALE_ECHO 10u
#define DRIVE_REJECT_STOPPING 11u
#define DRIVE_REJECT_NOT_DISARMED 12u
#define DRIVE_REJECT_SENSOR_INVALID 13u
#define DRIVE_REJECT_WRONG_BUILD 14u   /* v2: COMMISSION in a normal build, DRIVE in commission */
#define DRIVE_REJECT_ESTOP_UNWIRED 15u /* v2: no e-stop pin and the outputs are not locked */

/* Fault bits (STATE.fault_flags). */
#define DRIVE_FAULT_ESTOP_INPUT (1u << 0)
#define DRIVE_FAULT_COMMAND_TIMEOUT (1u << 1)
#define DRIVE_FAULT_DRIVER(ch) (1u << (2 + (ch)))
#define DRIVE_FAULT_STEER_SENSOR_INVALID (1u << 6)
#define DRIVE_FAULT_LIFT_SENSOR_INVALID (1u << 7)
#define DRIVE_FAULT_OVERCURRENT(ch) (1u << (8 + (ch)))
#define DRIVE_FAULT_DRIVER_NOT_READY (1u << 12)
#define DRIVE_FAULT_STEER_OUT_OF_RANGE (1u << 13)
#define DRIVE_FAULT_LIFT_OUT_OF_RANGE (1u << 14)
#define DRIVE_FAULT_CYCLE_OVERRUN (1u << 15)
#define DRIVE_FAULT_CURRENT_SENSE_INVALID (1u << 16)
#define DRIVE_FAULT_ENCODER_GAP (1u << 17)                 /* v2, both wheels */
#define DRIVE_FAULT_ENCODER_STUCK(w) (1u << (18 + (w)))    /* v2, w = 0 L, 1 R */
#define DRIVE_FAULT_ENCODER_POLARITY(w) (1u << (20 + (w))) /* v2 */
#define DRIVE_FAULT_ENCODER_JUMP(w) (1u << (22 + (w)))     /* v2 */
#define DRIVE_FAULT_COMMISSION_TIME_LIMIT (1u << 24)       /* v2 */
/* Teleop degraded parts (plan 2026-12-04-teleop-degraded-parts 1.2, lead condition (c)): the latched bits a DEGRADE
   ARM may take a FAULT with (mcu_link PART_FAULTS) -- the MT gap (both wheels) and jumps, and (hardware-day review item
   8, lead 2026-12-08) a steering or lift KTH that went invalid while armed: the DEGRADE ARM cuts an axis whose KTH is
   still invalid (degrade_begin), as a KTH lost in a DEGRADE arming does. The range bits stay refusals, and a plain ARM
   still takes no FAULT at all. DRIVE_MT_PART_FAULTS: the MT ones, which become the arming's diagnosis. */
#define DRIVE_MT_PART_FAULTS (DRIVE_FAULT_ENCODER_GAP | DRIVE_FAULT_ENCODER_JUMP(0) | DRIVE_FAULT_ENCODER_JUMP(1))
#define DRIVE_PART_FAULTS (DRIVE_MT_PART_FAULTS | DRIVE_FAULT_STEER_SENSOR_INVALID | DRIVE_FAULT_LIFT_SENSOR_INVALID)
/* The five protections (user 2026-12-11, docs/plans/2026-12-11-fw-minimal-stops.md): in a normal build only these put
   the board in FAULT (or ESTOP / the command expiry's STOPPING). Every other bit reports a part switched off: an axis
   cut (KTH invalid), a wheel open loop (MT jump, stuck, wrong way), the lift's outward drive held at its end, the
   overcurrent watch paused (current sense invalid). Commission and bench builds keep their own rules. */
#define DRIVE_STOP_FAULTS                                                                                    \
    (DRIVE_FAULT_ESTOP_INPUT | DRIVE_FAULT_COMMAND_TIMEOUT | DRIVE_FAULT_DRIVER(0) | DRIVE_FAULT_DRIVER(1) | \
     DRIVE_FAULT_DRIVER(2) | DRIVE_FAULT_DRIVER(3) | DRIVE_FAULT_OVERCURRENT(0) | DRIVE_FAULT_OVERCURRENT(1) | \
     DRIVE_FAULT_OVERCURRENT(2) | DRIVE_FAULT_OVERCURRENT(3) | DRIVE_FAULT_DRIVER_NOT_READY |                \
     DRIVE_FAULT_STEER_OUT_OF_RANGE | DRIVE_FAULT_CYCLE_OVERRUN)
/* The wheel reports of a normal build: raised while the wheel they put open loop stays so in this arming, and for
   DRIVE_PART_REPORT_HOLD_MS after their last occurrence in any mode (so a STATE carries a single one), never latched */
#define DRIVE_WHEEL_REPORT_BITS                                                                                \
    (DRIVE_FAULT_ENCODER_GAP | DRIVE_FAULT_ENCODER_STUCK(0) | DRIVE_FAULT_ENCODER_STUCK(1) |                  \
     DRIVE_FAULT_ENCODER_POLARITY(0) | DRIVE_FAULT_ENCODER_POLARITY(1) | DRIVE_FAULT_ENCODER_JUMP(0) |         \
     DRIVE_FAULT_ENCODER_JUMP(1))
#define DRIVE_PART_REPORT_HOLD_MS 1000u
#define DRIVE_REPORT_BIT0 17 /* DRIVE_FAULT_ENCODER_GAP: the wheel reports are bits 17..23 */
#define DRIVE_REPORT_COUNT 7

/* Bench extension (contract section 8, bench console plan A1): the checks a BENCH_SET may turn off for one
   run. The stopping side (overcurrent, current sense, driver SPI faults, STOP/DISARM, command expiry, IWDG,
   cycle overrun) has no bit. bench11's driver_fault bit only decides whether a driver's own nFAULT (the chip has
   already cut its outputs) latches FAULT (user 2026-11-30). */
#define DRIVE_BENCH_STEER_RANGE (1u << 0) /* M: the steering joint range (KTH validity stays) */
#define DRIVE_BENCH_LIFT_RANGE (1u << 1)  /* H: the lift joint range (KTH validity stays) */
/* bench9 (plan 4.6 A2): M or H, the run axis's KTH validity -- a source-none duty run only (nothing measured by
   the KTH starts with it); the range stays the range bits' (an invalid axis has no range to judge) */
#define DRIVE_BENCH_KTH_INVALID (1u << 2)
/* bench10 (user 2026-11-30): the progress watch -- a hold or a distance run never ends no_progress (the stall watch
   and the wrong-way stop); any axis, any source. What stays: kth_lost, kth_zero_suspect, the distance, the time limit
   and the whole stopping side */
#define DRIVE_BENCH_PROGRESS_WATCH (1u << 3)
/* bench10 (user 2026-11-30): a KTH 0x0000 frame is read as the value 0 like any other (no tentative count, no
   kth_zero_suspect, no first-sample or recovery exception); a real loss -- no countable frame for BENCH_KTH_GAP_US or a
   step past the speed bound -- still loses the count. Taken from the SET before the ARM too (the ARM's first sample) */
#define DRIVE_BENCH_KTH_ZERO (1u << 4)
/* bench11 (user 2026-11-30): a driver's nFAULT is reported, never latched into FAULT, from this run's ARM until the
   next one -- with CONFIG1.TSD_RETRY the chip cuts its own outputs while it is hot and re-enables them once cooled, so
   nobody has to clear a fault. A driver's SPI fault (no valid answer) still latches */
#define DRIVE_BENCH_DRIVER_FAULT (1u << 5)
/* bench15 (lead 2026-12-02): the run wheel's MT step is never judged a jump -- the plausibility bound
   (enc_jump_rad_s, then 12 rad/s at the wheel = about 153 motor rev/s; vehicle.yaml's measured 21.3 since) drops
   every step past it -- the count was seen to freeze from duty 0.74, read as this bound (no per-tick record); the
   MT6701 is rated to 30,000 rpm and the 16-bit step unwraps to 32767 counts a tick. A gap still counts, and the
   other images keep the bound */
#define DRIVE_BENCH_WHEEL_JUMP (1u << 6)
/* with it, a read later than this is a gap: 32767 counts fold in 16 ms at the MT6701's rated 500 rev/s (4096/rev) */
#define DRIVE_BENCH_WHEEL_FOLD_US 8000u
#define DRIVE_BENCH_KNOWN                                                                                \
    (DRIVE_BENCH_STEER_RANGE | DRIVE_BENCH_LIFT_RANGE | DRIVE_BENCH_KTH_INVALID | DRIVE_BENCH_PROGRESS_WATCH | \
     DRIVE_BENCH_KTH_ZERO | DRIVE_BENCH_DRIVER_FAULT | DRIVE_BENCH_WHEEL_JUMP)
/* bench14 (user 2026-11-30): BENCH_SET.drv_cfg, the drivers' own fault handling for one run, written to CONFIG1 and
   read back before the ARM. 0 is bench11-13's: an overheat retries by itself, an overcurrent latches (the chip's
   reset). A latched driver on the run axis ends the run (DRIVE_BENCH_STOP_TSD_LATCHED / _OCP_LATCHED) */
#define DRIVE_BENCH_DRV_TSD_LATCH 0x01u /* CONFIG1.TSD_RETRY 0: an overheat cuts the driver until a clear */
#define DRIVE_BENCH_DRV_OCP_RETRY 0x02u /* CONFIG1.OCP_RETRY 1: an overcurrent retries by itself */
/* bits 3..2: the output slew rate (CONFIG3.S_SR, written and read back like CONFIG1) -- 0 the bench image's 17 V/us
   (bench13), 1 the reset 1.2 V/us, 2 6.7 V/us, 3 11.4 V/us (SLVSG24C 7.5.6) */
#define DRIVE_BENCH_DRV_SLEW_SHIFT 2u
#define DRIVE_BENCH_DRV_SLEW_MASK 0x0Cu
#define DRIVE_BENCH_DRV_KNOWN (DRIVE_BENCH_DRV_TSD_LATCH | DRIVE_BENCH_DRV_OCP_RETRY | DRIVE_BENCH_DRV_SLEW_MASK)
#define DRIVE_BENCH_MODE_DUTY 1u
#define DRIVE_BENCH_MODE_HOLD 2u /* bench7 (plan 4.3 A1b-2): source kth, axis M or H, no stop_counts */
#define DRIVE_BENCH_SOURCE_NONE 0u
#define DRIVE_BENCH_SOURCE_KTH 1u /* bench6: the run axis's KTH travel count (M, H) */
#define DRIVE_BENCH_SOURCE_MT 2u  /* bench8 (plan 4.5 A1c): the run wheel's incremental count (L, R), relative */
/* BENCH_STATE.count_state */
#define DRIVE_BENCH_COUNT_NONE_YET 0u
#define DRIVE_BENCH_COUNT_VALID 1u
#define DRIVE_BENCH_COUNT_LOST 2u
/* BENCH_STATE.distance_confirm */
#define DRIVE_BENCH_CONFIRM_NONE 0u /* none, or waiting (with distance_provisional) */
#define DRIVE_BENCH_CONFIRM_REACHED 1u
#define DRIVE_BENCH_CONFIRM_HELD 2u
/* bench16: BENCH_STATE.drive bit 6 -- the run's current limit (a hold's or a duty run's) held the run axis's output
   below what was asked on the last tick (the host's speed loop stops its integral on it) */
#define DRIVE_BENCH_DRIVE_ILIM 0x40u
/* BENCH_STATE.run_flags (bench6, plan 4.2 A1b-1 decision 5) */
#define DRIVE_BENCH_FLAG_UNCLEAN 0x01u    /* this run: not valid at its drive start, or lost since the ARM */
#define DRIVE_BENCH_FLAG_RES_UNCLEAN 0x02u /* the result: the above, fixed at the end */
#define DRIVE_BENCH_FLAG_RES_LOSS 0x04u    /* the result: the provisional confirmation ended by a loss */
#define DRIVE_BENCH_FLAG_RES_TENTATIVE 0x08u /* the result: the last counted frame at the end was 0x0000 */
#define DRIVE_BENCH_FLAG_RES_NO_REF 0x10u    /* the result: no fresh non-zero frame at the drive start */
#define DRIVE_BENCH_FLAG_RES_HOLD 0x20u      /* bench7: the result run was a hold run */
#define DRIVE_BENCH_FLAG_RES_DISTANCE 0x40u  /* bench7: the result run was a distance run */
/* bench9 (plan 4.6 decision 3): the KTH-invalid bypass applied and the run axis's absolute axis was invalid on some
   tick from the first accepted non-zero to the tick the result was fixed; clear = none seen there, not proven valid */
#define DRIVE_BENCH_FLAG_RES_KTH_INVALID_SEEN 0x80u
#define DRIVE_BENCH_ZERO_RUN_US 4000u     /* driven 0x0000-only time before kth_zero_suspect */
#define DRIVE_BENCH_WATCH_US 300000u      /* driven time without progress */
#define DRIVE_BENCH_PROGRESS_COUNTS 2     /* R */
#define DRIVE_BENCH_REVERSE_COUNTS 128    /* the wrong way from the push start */
/* BENCH_STATE.drive bits 0-1. */
#define DRIVE_BENCH_RUN_NONE 0u    /* no run consumed since boot */
#define DRIVE_BENCH_RUN_PREP 1u    /* armed, no accepted non-zero COMMISSION yet */
#define DRIVE_BENCH_RUN_DRIVING 2u /* from the first accepted non-zero COMMISSION */
#define DRIVE_BENCH_RUN_ENDED 3u
/* BENCH_STATE.stop_reason: the first cause that ended a run that drove. */
#define DRIVE_BENCH_STOP_NONE 0u
#define DRIVE_BENCH_STOP_END_ZERO 1u
#define DRIVE_BENCH_STOP_COMMAND_TIMEOUT 2u
#define DRIVE_BENCH_STOP_TIME_LIMIT 3u
#define DRIVE_BENCH_STOP_DISARM 4u
#define DRIVE_BENCH_STOP_FAULT 5u
#define DRIVE_BENCH_STOP_ESTOP 6u
#define DRIVE_BENCH_STOP_LINK_BOUNDARY 7u
#define DRIVE_BENCH_STOP_DISTANCE_REACHED 8u
#define DRIVE_BENCH_STOP_DISTANCE_PROVISIONAL 9u
#define DRIVE_BENCH_STOP_NO_PROGRESS 10u
#define DRIVE_BENCH_STOP_KTH_ZERO_SUSPECT 11u
#define DRIVE_BENCH_STOP_KTH_LOST 12u
#define DRIVE_BENCH_STOP_TSD_LATCHED 13u /* bench14: the run axis's driver latched an overheat */
#define DRIVE_BENCH_STOP_OCP_LATCHED 14u /* bench14: the run axis's driver latched an overcurrent */
#define DRIVE_BENCH_SET_TTL_MS 1000u /* an unconsumed BENCH_SET expires */

/* STATE.flags bits. */
#define DRIVE_STATE_LIMITED 0x01u
#define DRIVE_STATE_COMMAND_FRESH 0x02u
#define DRIVE_STATE_ZERO_SEEN 0x04u
#define DRIVE_STATE_DRIVERS_READY 0x08u
#define DRIVE_STATE_COMMISSION_BUILD 0x10u /* v2 */
#define DRIVE_STATE_HIL_PLANT 0x20u        /* v2 */
#define DRIVE_STATE_OUTPUTS_LOCKED 0x40u   /* v2 */
#define DRIVE_STATE_ESTOP_UNWIRED 0x80u    /* v2 */

/* STATE.reset_cause (v2). */
#define DRIVE_RESET_POWER 0u
#define DRIVE_RESET_PIN 1u
#define DRIVE_RESET_IWDG 2u
#define DRIVE_RESET_SOFTWARE 3u
#define DRIVE_RESET_OTHER 4u

/* An image with the multi-turn lift also has the open-loop press; the operating images have it without (board CMake). */
#if defined(FW_CORE_LIFT_MULTITURN) && !defined(FW_CORE_LIFT_OPEN)
#define FW_CORE_LIFT_OPEN 1
#endif

/* Every hardware value is required; there are no defaults (CONTRIBUTING 6). */
#if defined(FW_CORE_LIFT_MULTITURN)
/* Lift L2a-1 (docs/plans/2026-12-08-lift-l2a-multiturn-control.md 2.2-2.3), compiled only into an image whose
   vehicle.yaml lift has turns_per_m, count_sign, duty_sign and travel_m measured, the HIL image and the host model:
   the lift's metres = (reported - origin) x count_sign / counts_per_m on a power-on boot without a loss. */
typedef struct {
    float counts_per_m; /* 4096 x turns_per_m */
    int8_t count_sign;  /* +1: the count rises as the forks rise */
    float min_m, max_m; /* travel_m: DRIVE targets are clipped to it; the range fault is 5 mm outside */
} lift_axis_config;
#endif

#if defined(FW_CORE_LIFT_OPEN)
/* Lift L2a-2 (plan 3): a DEGRADE arming whose lift the sensor cut lowers the forks open loop while the operator holds
   L1 (DRIVE flags LINK_DRIVE_FLAG_LIFT_LOWER; since 2026-12-11 in any arming), one press at most press_max_ms, stopped
   at the bottom by the H current (>= bottom_a for bottom_ms) or, while the count is valid, by a count that stands (|change| <= stall_counts over
   stall_window_ms, judged from stall_after_ms into the press). Since the lift-by-drive-time plan (2026-12-17) also on
   a single-turn image (FW_CORE_LIFT_OPEN, duty 0: off), and raising (LINK_DRIVE_FLAG_LIFT_RAISE) by the same press:
   the same cap and deadline, but no bottom current -- a loaded raise passes that level. A DRIVE may give the press's
   duty in lift_m (what moves the forks is only known on the truck): up to duty_max, and then no bottom current
   either -- another duty has another running current, and the host ends that press. */
typedef struct {
    float duty;               /* the logical down duty's size (before duty_sign) when the DRIVE gives none */
    uint32_t press_max_ms;    /* one press's cap, <= 10 s */
    float bottom_a;           /* the H current that says the forks sit on the stop */
    uint32_t bottom_ms;       /* ... held this long */
    uint32_t stall_after_ms;  /* the count's judgement starts this far into a press (the motor's start) */
    uint32_t stall_window_ms; /* the count must move more than stall_counts over each such window */
    uint32_t stall_counts;
    float raise_duty;         /* the same for up; 0: no raising */
    float duty_max;           /* the largest duty of a press, the DRIVE's clipped to it; <= 1 */
    int8_t sign;              /* on top of duty_sign[H], which a single-turn image leaves at +1 */
} lift_lower_config;
#endif

typedef struct {
    uint32_t period_us;          /* control period */
    uint32_t command_timeout_ms; /* upper bound on any command's validity, <= 65535 */
    uint32_t stop_grace_ms;      /* controlled stop before outputs go to their safe state; longer while wheel_regen holds a duty */
    uint32_t driver_retry_ms;    /* wait before retrying a failed driver initialisation */
    uint32_t driver_wake_us;     /* DRV8244 tREADY before the first SPI frame */
    uint32_t spi_timeout_us;     /* lost-transaction detection, >= 2 * period_us */
    uint32_t status_poll_ms;     /* FAULT_SUMMARY poll interval per channel once ready */
    uint16_t overrun_limit;      /* consecutive late cycles that fault while driving */
    uint16_t adc_invalid_limit;  /* consecutive stale current samples -> invalid */
    wheel_enc_config wheel[2];   /* L, R */
    pi_config wheel_pi, steer_pi, lift_pi;
    abs_axis_config steer, lift; /* steering in rad, lift in m */
    kth_turns_config lift_turns;  /* v4: the lift's multi-turn counter (lift multi-turn plan 2.1, FW_LIFT_*) */
#if defined(FW_CORE_LIFT_MULTITURN)
    lift_axis_config lift_axis; /* lift L2a-1: the lift's position from the multi-turn count (FW_LIFT_*) */
#endif
#if defined(FW_CORE_LIFT_OPEN)
    lift_lower_config lift_lower; /* lift L2a-2: a cut lift's open-loop lowering and raising */
#endif
    uint32_t vehicle_calibration; /* v4: the short calibration id STATE carries (FW_VEHICLE_CALIBRATION_ID_U32) */
    float steer_rate_max;        /* rad/s */
    float lift_rate_max;         /* m/s */
    float max_wheel_rad_s;       /* DRIVE wheel targets are clipped to this */
    float open_loop_wheel_rad_s; /* a DEGRADE arming's own clip instead (its wheels run open loop, duty = kff x target):
                                    1 / kff gives the full duty; 0: max_wheel_rad_s there too */
    float steer_command_margin;  /* rad: DRIVE steering targets are clipped this far inside steer.min/max_joint, so a
                                    target never sits on the limit STEER_OUT_OF_RANGE latches past (FW_STEER_COMMAND_
                                    MARGIN_RAD; 0: at the limits). The fault boundary stays min/max_joint. */
    int8_t duty_sign[DRIVE_CH_COUNT];
    bool safe_brake[DRIVE_CH_COUNT]; /* idle output: true = brake (DRVOFF low, EN 0) */
    uint8_t drv_config3, drv_config4;
    float ipropi_ohm, ipropi_gain, adc_vref_v;
    uint32_t adc_full_scale;
    float overcurrent_a[DRIVE_CH_COUNT];
    uint32_t overcurrent_hold_ms;
    /* The steering pushed into a mechanical end (lead 2026-12-09): a steering PI output of at least steer_stall_duty
       under which the axis has not moved steer_stall_move_rad the way it pushes for steer_stall_ms is cut to
       steer_hold_duty (same sign) until the axis moves that way, the output drops below steer_stall_duty or turns
       round. 0 ms: off. Protects the motor at the ends the teleop's steering map reaches on purpose. */
    uint32_t steer_stall_ms;
    float steer_stall_duty, steer_hold_duty, steer_stall_move_rad;

    /* v2 build identity: compile-time constants of the board build, never changed by a
       message (design 2026-11-11-mcu-link-v2-firmware-core section 2). */
    bool commission_build;       /* FW_COMMISSION: COMMISSION only, DRIVE -> wrong_build */
    bool hil_plant;              /* FW_HIL_PLANT: an in-MCU model fills the inputs */
    bool outputs_locked;         /* the board never drives the motor outputs */
    bool estop_wired;            /* an e-stop input pin exists */
    /* V1.0 e-stop waiver (plan 2026-11-18): an open normal build without a pin may arm, behind a
       committed user record checked at build time. STATE still reports estop_unwired. */
    bool estop_waived;
    /* Per axis (L, R, M, H), commission builds only (design 2026-11-25-bench-commission-limits
       1.1): the |duty_e4| a COMMISSION may ask for, (0, 10000], and the continuous non-zero
       output time of an interval on that axis, (0, validator ms ceiling]. */
    uint16_t commission_duty_max_e4[DRIVE_CH_COUNT];
    uint32_t commission_time_ms[DRIVE_CH_COUNT];
    /* Single-axis commissioning (partial-parts plan 2026-11-25 PR-B, image fw-single): open
       commissioning builds only. The first accepted COMMISSION of an arming fixes its axis until
       DISARM; every other channel's DRVOFF stays high in every mode; the axis that drove last keeps
       its safe output after DISARM, and another axis may be picked only after an applied tick with
       all four DRVOFF high; M and H drive without their KTH (their bits are STATE only). Compiled
       only with FW_CORE_SINGLE_AXIS (the fw-single image and the host tests), so the other images
       keep their bytes. */
#if defined(FW_CORE_SINGLE_AXIS)
    bool commission_single_axis;
#endif
    /* Bench image (contract 8, plan A1): an open commissioning build that takes BENCH_SET/BENCH_ARM instead of
       ARM, one run per arming. Compiled only with FW_CORE_BENCH (the bench image and the host tests), so the
       other images keep their bytes. */
#if defined(FW_CORE_BENCH)
    bool bench_build;
#endif
    float wheel_duty_slew_per_s; /* how fast a wheel's duty may grow while the outputs are on */
    float wheel_duty_fall_per_s; /* how fast an open-loop wheel's duty may fall (user 2026-12-24): cut at once, the motor's
                                    back-EMF brakes at up to 25 A and the overcurrent latched on letting go at full duty */
    /* Above wheel_regen_from_rad_s a wheel's duty does not fall below this x its rate (the truck, 2026-12-24): under
       its back-EMF the motor works as a boost converter into a supply the battery's diode closes, up to
       back-EMF / duty -- so the supply stays under (V s/rad) / this. 0: off */
    float wheel_regen_floor_per_rad_s;
    float wheel_regen_from_rad_s;
    /* Encoder fault detection (plan 3.3); board values wait for S3/S4 measurements. */
    uint32_t enc_gap_max_us;          /* longest gap between two wheel reads */
    float enc_phys_max_rad_s;         /* physical wheel maximum (not the command limit) */
    float enc_jump_rad_s;             /* a step implying a faster wheel is impossible */
    float enc_stuck_duty;             /* |applied duty| that must move the wheel ... */
    uint32_t enc_stuck_ms;            /* ... within this time ... */
    uint32_t enc_stuck_counts;        /* ... by at least this many counts */
    float enc_polarity_duty;          /* |applied duty| at which a wrong-way rise counts */
    uint32_t enc_polarity_ms;         /* how long the wrong way must last */
    float enc_polarity_rise_rad_s;    /* how much |rate| must grow the wrong way ... */
    uint32_t enc_polarity_persist_ms; /* ... or how long any wrong-way episode may last */
} drive_config;

typedef struct {
    uint32_t now_us; /* HAL clock, wraps; the core widens it to 64 bits */
    uint16_t wheel_hw[2];
    uint16_t abs_frame[2]; /* steering, lift */
    bool abs_fresh[2];
    uint32_t abs_time_us[2]; /* HAL clock when each fresh frame was acquired (SPI completion), never after now_us */
    uint32_t adc_raw[DRIVE_CH_COUNT];
    bool adc_fresh;
    uint16_t battery_adc; /* battery plan 2: the board's PC5 average in 16-bit counts, 0 = none (STATE only) */
    bool nfault_low[DRIVE_CH_COUNT];
    bool estop_active;
    bool cycle_overrun; /* this cycle started late (set by the app) */
    /* each fresh KTH frame's bundle start, a lower bound of its acquisition (bench7; every image since the lift's v4
       age, lift multi-turn plan 2.2): without it (known false) the core takes abs_time_us */
    uint32_t abs_start_us[2];
    bool abs_start_known[2];
#if defined(FW_CORE_BENCH)
    /* bench7 (plan 4.3 A1b-2 decision 6): the motor output HAL's report at read_inputs (fw/bench_pwm.h). Without it
       (pwm_report false) the core takes its own last duty as written at its tick time. */
    bool pwm_report;
    int16_t applied_e4[DRIVE_CH_COUNT]; /* active now, physical sign x compare value (0 when cut) */
    bool applied_any[DRIVE_CH_COUNT];   /* a non-zero may have been active since the last read */
    uint32_t applied_window_us;         /* HAL clock from the last read to this one */
    bool run_valid[DRIVE_CH_COUNT];     /* the written values form one sign's unbroken non-zero run */
    uint32_t run_since_us[DRIVE_CH_COUNT]; /* HAL clock after that run's first write */
    int8_t run_sign[DRIVE_CH_COUNT];       /* physical */
    /* bench8 (plan 4.5 A1c decision 4): the wheel reads' report. Without it (wheel_report false) every read counts
       as a success taken at now_us. */
    bool wheel_report;
    bool wheel_fresh[2];       /* the stable read succeeded (else wheel_hw is the previous value) */
    uint32_t wheel_start_us[2]; /* HAL clock just before that wheel's read: its sample time */
#endif
} drive_inputs;

typedef struct {
    float duty[DRIVE_CH_COUNT]; /* -1..1, sign already applied */
    bool drvoff[DRIVE_CH_COUNT];
} drive_outputs;

typedef struct drive {
    /* Public, read-only for callers. */
    uint8_t mode, reject_reason;
    uint16_t arm_gen, last_rx_seq;
    uint32_t boot_id;
    uint8_t reset_cause;  /* STATE.reset_cause (v2) */
    uint64_t time_us;     /* MCU time, 64-bit (STATE.mcu_time_us) */
    uint32_t fault_flags; /* latched bits | live status bits */
    uint8_t driver_status[DRIVE_CH_COUNT];
    bool drivers_ready;
    float current_a[DRIVE_CH_COUNT];
    drive_outputs out;

    /* Internal. */
    const drive_config *cfg;
    uint32_t last_now32;
    uint32_t latched;
    bool estop_now;
    wheel_enc wheel[2];
    abs_axis steer, lift;
    lift_turns lturns; /* v4: observation only in L1; control on abs_axis (plan 2.5) -- or, with
                          FW_CORE_LIFT_MULTITURN, the lift's position, validity and range (L2a-1) */
#if defined(FW_CORE_LIFT_MULTITURN)
    float lift_mt_m; /* the last valid multi-turn position, held in lift.position while invalid */
#endif
#if defined(FW_CORE_LIFT_OPEN)
    /* L2a-2: a cut lift's open-loop press (plan 3), down or up */
    bool lift_off_asked;      /* this DEGRADE ARM switched the lift off (LINK_ARM_LIFT_OFF): no lowering */
    int8_t lower_req;         /* the last accepted DRIVE's press: -1 lower, +1 raise, 0 none */
    int8_t lower_on;          /* the press in force, taken from lower_req once a tick */
    float lower_duty;         /* the duty that DRIVE gave (0: none, the board's own) */
    bool lower_stopped;       /* this press ended (cap, bottom): H off until a DRIVE without the bit */
    uint64_t lower_since_us;  /* this press's first tick */
    bool lower_i_on;          /* the H current is at the bottom level, since lower_i_since_us */
    uint64_t lower_i_since_us;
    bool lower_ref_set;       /* the count's reference for the stall window */
    uint32_t lower_ref_cnt;
    uint64_t lower_ref_us;
#endif
    bool adc_fresh_now; /* this tick's ADC sample was fresh (STATE lift_status current_fresh) */
    uint16_t battery_adc; /* battery plan 2: the last board average, reported only -- no decision reads it */
    uint16_t adc_bad_streak;
    bool adc_valid;
    bool over_active[DRIVE_CH_COUNT];
    uint64_t over_since_us[DRIVE_CH_COUNT];
    uint16_t overrun_streak;
    float wheel_target[2], steer_target, lift_target, steer_ref, lift_ref;
    pi_state wheel_pi[2], steer_pi, lift_pi;
    bool has_deadline;
    uint64_t deadline_us, stop_until_us;
    bool zero_seen, have_drive_seq, limited;
    uint16_t last_drive_seq;
    float wheel_duty[2]; /* applied wheel duty, control coordinates, after the slew limit */
    /* Teleop degraded parts (plan 2026-12-04-teleop-degraded-parts 1.2-1.3): set by an ARM with LINK_ARM_DEGRADE
       and kept for that arming only (ARMED -> STOPPING), cleared when it ends. The wheels run open loop, an axis
       without its KTH (or switched off by the operator) is cut until the arming ends, and the MT gaps and jumps
       seen in it are reported, not latched. */
    bool degrade;
    bool steer_cut, lift_cut;
    /* the steering end-stall hold (steer_stall_ms): the watched direction, the position the stall time is measured
       from, the furthest position reached that way (motion past it releases the hold), the MCU time the stall time
       began, and whether the hold duty is in force */
    int8_t steer_stall_sign;
    float steer_stall_pos, steer_stall_peak;
    uint64_t steer_stall_t0_us;
    bool steer_held;
    uint32_t mt_diag; /* DRIVE_FAULT_ENCODER_GAP / _JUMP(w) seen in this arming (and carried in by its ARM) */
    /* plan 2026-12-11-fw-minimal-stops, normal builds: per arming, a wheel run open loop since an MT jump, stuck or
       wrong-way reading and the bits that put it there; the steering found valid outside its range at the ARM (no
       range fault until it is back inside); and each wheel report's hold (bits 17..23) */
    bool wheel_ol[2];
    float wheel_regen[2]; /* the duty wheel_regen_floor_per_rad_s holds a falling wheel at; 0: it does not */
    uint32_t wheel_ol_bits[2];
    bool steer_recover;
    uint64_t report_until_us[DRIVE_REPORT_COUNT];
    /* COMMISSION (commission builds). */
    uint8_t cm_axis;
    float cm_duty; /* control coordinates */
    bool cm_on;
    uint8_t cm_on_axis; /* the axis of the open output interval, fixed at its first non-zero
                           output and released with cm_on (never the last command's cm_axis) */
    uint64_t cm_on_since_us;
#if defined(FW_CORE_SINGLE_AXIS)
    uint8_t sa_last_axis; /* single-axis build: the axis an arming last fixed (kept across DISARM) */
#endif
#if defined(FW_CORE_BENCH)
    /* Bench image: the pending BENCH_SET (until a BENCH_ARM consumes it), the consumed run and its result. */
    bool bset_valid;
    link_bench_set bset;
    uint64_t bset_at_us;
    uint8_t bset_gen; /* the connection generation it arrived on */
    bool run_active;  /* from the BENCH_ARM until the mode leaves ARMED/STOPPING */
    uint32_t run_id, run_bypass;
    uint8_t run_axis, run_mode, run_source, run_drive;
    uint16_t run_duty_max_e4[DRIVE_CH_COUNT];
    uint32_t run_time_ms[DRIVE_CH_COUNT];
    uint32_t res_run_id; /* 0: no run has driven since boot */
    uint8_t res_stop, res_axis, res_source;
    uint16_t res_blocked; /* drive requests refused after the run ended (saturating) */
    uint8_t conn_gen;     /* link connection changes seen (mod 256) */
    /* bench6 (plan 4.2 A1b-1): the KTH travel counters (0 M, 1 H), this tick's result bits, the zero-suspect waits */
    bench_kth kth[2];
    uint8_t kth_bits[2];
    bool kth_zs_wait[2];
    uint32_t kth_zr_seen[2]; /* the absolute axis's zero_rejects already turned into a zero-suspect wait */
    uint64_t bench_last_us; /* the previous tick's time: the driven-time increments */
    /* the run */
    uint32_t run_losses0; /* the axis's loss count at the ARM */
    bool run_unclean, run_no_ref, run_ev;
    uint64_t run_ev_t; /* the last trusted sample's acquisition time since the ARM */
    int32_t run_stop;
    int8_t run_sign, run_dir;
    uint32_t run_ref, w_base;
    uint64_t w_timer_us, zr_us;
    bool w_trusted; /* a trusted sample since the watch last reset */
    /* the result's distance fields */
    uint32_t res_ref, res_cut, res_losses;
    int32_t res_stop_counts;
    uint8_t res_confirm, res_flags;
    uint16_t res_end_age;
    uint64_t boundary_us; /* after every STATE sent before the last one: bench commands echo a later STATE */
    uint32_t cm_on_limit_ms; /* the open output interval's time limit, fixed when it opened (a run's own) */
    /* bench7 (plan 4.3 A1b-2): the hold run, this tick's frames' acquisition lower bounds, the result's bypass */
    bench_hold hold;
    bool hold_started; /* the run's first BENCH_HOLD accepted: target and entries are this run's */
    uint64_t kth_lo[2];
    bool kth_lo_known[2];
    uint32_t res_bypass;
    uint32_t bench_drv_live; /* bench11: driver nFAULT bits reported, not latched, under DRIVE_BENCH_DRIVER_FAULT */
    bool bench_drv_report;   /* bench11: the last BENCH_ARM carried DRIVE_BENCH_DRIVER_FAULT (kept until the next) */
    uint8_t drv_config1_want; /* bench14: the CONFIG1 the next driver initialisation writes */
    uint8_t drv_config1_now;  /* bench14: the CONFIG1 the drivers were last initialised with (0: none yet) */
    uint8_t drv_config3_want; /* bench14: the CONFIG3 (slew) the next driver initialisation writes */
    uint8_t drv_config3_now;  /* bench14: the CONFIG3 the drivers were last initialised with */
    uint8_t run_drv_cfg;      /* bench14: this run's BENCH_SET.drv_cfg */
    uint16_t run_ilim_ma;     /* bench16: this duty run's current limit (0: none) */
    bench_ilim run_ilim;      /* bench16: its state, zeroed at the ARM */
    float run_ilim_applied;   /* bench16: the run axis's output last applied (the first cut's base) */
    bool run_ilim_clamped;    /* bench16: the last tick's output was held below the request by the limit */
    uint32_t nfault_now;      /* bench14: the drivers' nFAULT bits of the last tick (DRIVE_FAULT_DRIVER) */
    bool run_kinv_seen; /* bench9: the KTH-invalid bypass applied while the run axis was invalid (decision 3) */
    /* the motor output report of this tick, widened (decision 6); without a HAL report the core's own writes */
    int16_t pwm_applied[DRIVE_CH_COUNT];
    bool pwm_any[DRIVE_CH_COUNT];
    uint64_t pwm_window_us, pwm_last_us;
    bool pwm_have_last, pwm_reported;
    bool pwm_run_valid[DRIVE_CH_COUNT];
    uint64_t pwm_run_since[DRIVE_CH_COUNT];
    int8_t pwm_run_sign[DRIVE_CH_COUNT]; /* physical */
    bool fb_run_valid[DRIVE_CH_COUNT];   /* the fallback's runs of the core's own written duty */
    uint64_t fb_run_since[DRIVE_CH_COUNT];
    int8_t fb_run_sign[DRIVE_CH_COUNT];
    bool lc_pending, lc_settled; /* a link change noted for the next drive_begin */
    uint32_t lc_since32;         /* HAL clock when it began */
    /* bench8 (plan 4.5 A1c): the MT views of the wheels (bench_kth fields: have, lost, losses, cum, trust_cum,
       trust_t; last_zero is never set), this tick's accepted sample bits and sample times, the wheels' loss state */
    bench_kth mt[2];
    uint8_t mt_bits[2];
    uint64_t mt_lo[2];
    bool mt_lo_known[2];
    bool wheel_based[2]; /* the wheel's accumulator has a base taken on a successful read */
    bool wheel_grace[2]; /* the late first sample's step may still be dropped without a loss (decision 4 (a)) */
    uint64_t first_tick_us;
    bool first_tick_seen;
    bool wheels_done;    /* this tick's wheel samples are processed (cleared at drive_finish) */
    bool res_pre_wheel;  /* the result was fixed this tick before the wheel samples (late attribution, decision 10) */
    bool w_base_set;     /* an MT distance run's watch base is set on this output interval (decision 7) */
    uint64_t w_base_since;
    bool mt_fresh[2];    /* this tick's read of the wheel succeeded */
    uint64_t tick_dt_us; /* this tick's length (the encoder watch's pause, decision 4) */
#endif
    uint64_t cm_hold_until_us; /* after the time limit: no ARM before this (zero output) */
    /* Encoder fault detection episodes. */
    bool first_cycle; /* no gap judgement before the first drive_begin */
    bool stuck_active[2], pol_active[2], pol_base_set[2];
    uint64_t stuck_t0_us[2], pol_t0_us[2], pol_tb_us[2];
    uint32_t pol_t0_hal[2]; /* HAL clock at the episode start */
    uint32_t stuck_c0[2];
    float pol_r0[2];
    /* Driver initialisation and SPI. */
    drv8244_init ini;
    uint8_t init_ch;
    uint16_t init_sdo;
    bool init_after_clear, retry_waiting;
    uint64_t retry_at_us;
    bool spi_pending, spi_inflight;
    uint32_t spi_tag; /* last started transaction; answers with another tag are dropped */
    uint8_t spi_ch;
    uint16_t spi_frame;
    uint64_t spi_since_us; /* pending or in flight since */
    uint8_t poll_ch;
    uint64_t next_poll_us;
} drive;

bool drive_config_valid(const drive_config *c);

/* false for an invalid config, boot_id 0 or a reset_cause outside DRIVE_RESET_*. */
bool drive_init(drive *d, const drive_config *c, const drive_inputs *first, uint32_t boot_id,
                uint8_t reset_cause);

/* Sensors, expiry (before any message), e-stop and faults for this cycle. */
void drive_begin(drive *d, const drive_inputs *in);

/* One received message, at the time given to drive_begin. */
void drive_handle(drive *d, const link_msg *m);

/* Controllers and outputs for this cycle (also left in d->out). */
void drive_finish(drive *d, drive_outputs *out);

/* One SPI transaction at a time: the frame to start (repeated until started) and its tag.
   The HAL hands the tag back with the answer; an answer with another tag (a transaction
   that was given up or belongs to an abandoned sequence) is dropped. */
bool drive_spi_next(drive *d, uint8_t *ch, uint16_t *frame, uint32_t *tag);
void drive_spi_started(drive *d);
void drive_spi_result(drive *d, uint8_t ch, uint16_t sdo, uint32_t tag);

/* Fills everything but rx_errors and cycle_overruns (owned by the app). */
void drive_fill_state(const drive *d, link_state *s);

#if defined(FW_CORE_BENCH)
/* A link connection change (bench image, contract 8.4), noted before drive_begin, which applies it with the
   tick's own time: one that began (since_hal_us) while armed ends the arming through STOPPING unless the command
   deadline or the output interval's time limit had passed before it began (then that is the first cause); once
   settled, the pending BENCH_SET is dropped and bench commands must echo a STATE sent from this tick on. No
   effect on other builds. */
void drive_note_link_change(drive *d, uint32_t since_hal_us, bool settled);

/* Fills everything but pair_seq and dropped_pairs (owned by the app). */
void drive_fill_bench_state(const drive *d, link_bench_state *s);
#endif

#endif
