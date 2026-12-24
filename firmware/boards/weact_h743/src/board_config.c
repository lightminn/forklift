/* The WeAct H743 board's drive_config (board design 3.7). Vehicle values come from the header
   tools/real_vehicle_header.py generates from config/real/vehicle.yaml (never written twice);
   every other value carries its source. "S<n> 실측 대기" = provisional until that bring-up step
   measures it (plan 5) -- none of these is a measured robot value. */
#include <string.h>

#include "board/board_config.h"
#ifdef FW_VEHICLE_HEADER_PATH
#include FW_VEHICLE_HEADER_PATH /* the generated header by its absolute path (the board build) */
#else
#include "vehicle_config.h"
#endif

#if defined(FW_BUILD_commission)
#define BOARD_COMMISSION true
#else
#define BOARD_COMMISSION false
#endif
#if defined(FW_BUILD_hil)
#define BOARD_HIL true
#else
#define BOARD_HIL false
#endif

#define PI_F 3.14159265358979323846f

/* Lift L2a-1: the board build's configure-time gate and the generated header read the same rule (FW_LIFT_MULTITURN:
   turns_per_m, count_sign, duty_sign and travel_m all measured); the bench image never takes the multi-turn lift. */
#if defined(FW_LIFT_MT_GATE)
#if defined(FW_BENCH_IMAGE)
#if FW_LIFT_MT_GATE
#error "the bench image never compiles the multi-turn lift in"
#endif
#elif FW_LIFT_MT_GATE != FW_LIFT_MULTITURN
#error "the configure-time lift gate and the vehicle header disagree on FW_LIFT_MULTITURN: reconfigure"
#endif
#endif

static drive_config make(void)
{
    drive_config c;
    memset(&c, 0, sizeof c);
    c.period_us = 1000;         /* plan 3.3: 1 kHz */
    c.command_timeout_ms = 150; /* plan 3.4: the longest command validity */
    c.stop_grace_ms = 300;      /* plan 3.4: <= 300 ms; S5 실측 대기 */
    c.driver_retry_ms = 100;    /* board choice */
    c.driver_wake_us = 1000;    /* DRV8244 tREADY max 1 ms (SLVSG24C) */
    c.spi_timeout_us = 3000;    /* >= 2 periods (core design 3) */
    c.status_poll_ms = 20;      /* each channel's FAULT_SUMMARY every 20 ms */
    c.overrun_limit = 5;        /* board choice */
    c.adc_invalid_limit = 5;    /* board choice */
    c.wheel[0] =
        (wheel_enc_config){.counts_per_rev = FW_WHEEL_COUNTS_PER_REV_L, .window = 5, .sign = FW_WHEEL_COUNT_SIGN_L};
    c.wheel[1] =
        (wheel_enc_config){.counts_per_rev = FW_WHEEL_COUNTS_PER_REV_R, .window = 5, .sign = FW_WHEEL_COUNT_SIGN_R};
    /* Gains: deliberately low starting values (core design 7); S4 실측 대기. */
    c.wheel_pi = (pi_config){
        .kp = 0.02f, .ki = 0.1f, .kff = FW_WHEEL_KFF_DUTY_PER_RAD_S, .out_max = 0.3f};
    /* 2026-12-23 (user: the steering is too slow, up to duty 1.0): 5 -> 8 per rad, full duty from 7 degrees off */
    c.steer_pi = (pi_config){.kp = 8.0f, .out_max = 1.0f};
    /* the end-stall hold (lead 2026-12-09): >= 0.8 duty and under 0.005 rad (~3 KTH counts) the way it pushes for
       0.3 s -> 0.3 duty; the teleop's steering map reaches past the mechanical ends on purpose */
    c.steer_stall_ms = 300u;
    c.steer_stall_duty = 0.8f;
    c.steer_hold_duty = 0.3f;
    c.steer_stall_move_rad = 0.005f;
    c.lift_pi = (pi_config){.kp = 2.0f, .out_max = 0.2f};
    /* KTH7801 axes: the CRC bit order is chosen on first hardware (S2). Raw 0 may lie inside a range (the core rejects
       a 0x0000 that is not next to 0, abs_axis.h).
       Steering (measured 2026-12-08, docs/validation/2026-12-08-steering-zero-range.md): the mechanism's ends read raw
       187 (left, +duty) and 3593 (right) at 690 counts apart, so joint zero is their middle, raw 3938, and the raw
       count rises to the left (+q = left = positive curvature). The joint range stays the steering map's (vehicle.yaml),
       inside the measured 345 counts each side less 3 degrees. */
    c.steer = (abs_axis_config){.crc = KTH_CRC_G704_BYTES,
                                .zero_offset_rad = 3938.0f * 6.28318530717958647692f / 4096.0f, /* raw 3938, 6.040816 rad, in
                                                     abs_axis.c's own float expression: raw 3938 reads exactly 0 */
                                .sign = 1,
                                .sensor_per_joint = 1.0f,
                                .min_joint = FW_STEER_MIN_RAD,
                                .max_joint = FW_STEER_MAX_RAD,
                                .invalid_limit = 3};
    /* Lift: the measurement scheme is undecided (plan 3.5); empty forks, less than one turn. */
    c.lift = (abs_axis_config){.crc = KTH_CRC_G704_BYTES,
                               .zero_offset_rad = PI_F,
                               .sign = 1,
                               .sensor_per_joint = 10.0f,
                               .min_joint = -0.01f,
                               .max_joint = 0.25f,
                               .invalid_limit = 3};
    c.steer_rate_max = 3.0f; /* rad/s: over what the motor gives (2026-12-23: 0.5 kept the duty under 0.6) */
    c.lift_rate_max = 0.02f; /* m/s, S4 실측 대기 */
    c.max_wheel_rad_s = FW_MAX_WHEEL_RAD_S;
    c.open_loop_wheel_rad_s = 1.0f / FW_WHEEL_KFF_DUTY_PER_RAD_S; /* DEGRADE by hand: up to the full duty (user 2026-12-23) */
    c.steer_command_margin = FW_STEER_COMMAND_MARGIN_RAD; /* the host's command clip (vehicle.yaml) */
    for (int ch = 0; ch < DRIVE_CH_COUNT; ch++) {
        c.duty_sign[ch] = 1;        /* H: S3 실측 대기; M measured below; L, R below */
        c.safe_brake[ch] = false;   /* idle = cut; S4/S5 decide per axis */
        c.overcurrent_a[ch] = 10.0f; /* the 10 A stall figure (user 2026-12-08: 5 A tripped every floor start); S3 실측 대기 */
    }
    c.duty_sign[DRIVE_CH_M] = 1; /* measured 2026-12-08: a positive duty steers left, raising q */
    /* the wheels' duty_sign from vehicle.yaml (the host's teleop polarity check reads the same values) */
    c.duty_sign[DRIVE_CH_L] = FW_WHEEL_DUTY_SIGN_L;
    c.duty_sign[DRIVE_CH_R] = FW_WHEEL_DUTY_SIGN_R;
    /* DRV8244 CONFIG3: TOFF 01b, S_SR 010b = 6.7 V/us, S_MODE 00b (PH/EN) -- the bench runs' slew since bench14
       (bench_limits.SLEW_DEFAULT; 1.2 V/us heated the drivers, 17 V/us made the KTH angle jump at 2 A,
       hold_M_20261130_231907). One value for all four drivers, steering and lift included. The reset 0x40 (1.2 V/us)
       takes about 8 us over 10-90 % of a 12 V edge, longer than the on-time of a low duty at 20 kHz (duty 0.106 =
       5.3 us): the open-loop wheel never started on the teleop session of 2026-12-07, where bench runs started the
       same motor at duty 0.05-0.07. At 6.7 V/us the edge is about 1.4 us (lead approval 2026-12-07). */
    c.drv_config3 = 0x48;
    /* CONFIG4 as the core tests; S2 확인 */
    c.drv_config4 = 0x04;
    c.ipropi_ohm = 1000.0f;   /* schematic V1.0 R5/R6/R15/R12 */
    c.ipropi_gain = 4750.0f;  /* SLVSG24C typical, VQFN-HR */
    c.adc_vref_v = 3.3f;      /* VREF+ = VDDA (WeAct R9) */
    c.adc_full_scale = 65535; /* 16-bit ADC */
    c.overcurrent_hold_ms = 20;
    /* lift multi-turn plan 2.1/2.7: the counter's bounds from vehicle.yaml lift; the late-consumption bound is
       its own 3 ms (plan 2.4), whatever the gap */
    c.lift_turns = (kth_turns_config){.step_per_ms = FW_LIFT_STEP_PER_MS, .gap_us = FW_LIFT_GAP_US,
                                      .zero_near = FW_LIFT_ZERO_NEAR, .late_us = 3000u,
                                      .bundle_max_us = FW_LIFT_BUNDLE_MAX_US};
    c.vehicle_calibration = FW_VEHICLE_CALIBRATION_ID_U32; /* mcu-link v4 STATE */
#if defined(FW_CORE_LIFT_MULTITURN)
    /* Lift L2a-1 (plan 2.2-2.3): the measured lift -- metres from the multi-turn count, the duty cap of vehicle.yaml
       (at most 0.2), and on an operating (DRIVE) build the measured output sign; a commission build keeps H's raw
       duty sign, as its tools and records read it (Codex L2a impl r1 P2-4) */
    c.lift_axis = (lift_axis_config){.counts_per_m = FW_LIFT_COUNTS_PER_M,
                                     .count_sign = FW_LIFT_COUNT_SIGN,
                                     .min_m = FW_LIFT_MIN_M,
                                     .max_m = FW_LIFT_MAX_M};
    if (!BOARD_COMMISSION) {
        c.duty_sign[DRIVE_CH_H] = FW_LIFT_DUTY_SIGN;
    }
    if ((float)FW_LIFT_MAX_DUTY / 10000.0f < c.lift_pi.out_max) {
        c.lift_pi.out_max = (float)FW_LIFT_MAX_DUTY / 10000.0f;
    }
#endif
#if defined(FW_CORE_LIFT_OPEN)
    /* Lift L2a-2 (plan 3): DEGRADE L1 lowering of a lift its sensor cut -- 0.06 duty (a board constant), one press at
       most 3 s, stopped on the homing's bottom current (FW_LIFT_HOME_BOTTOM_MA_MIN, provisional) held 100 ms or on a
       valid count that moves at most 8 over 200 ms from 300 ms into the press. Raising (plan 2026-12-17): 0.15 duty
       unless the DRIVE gives its own, up to 1.0 (user 2026-12-21: this motor ran straight off the battery; a stall
       at 0.8 or more may pull the battery to the input protection's 10.41 V), the same 3 s, no current stop */
    c.lift_lower = (lift_lower_config){.duty = 0.06f, .press_max_ms = 3000u,
                                       .bottom_a = (float)FW_LIFT_HOME_BOTTOM_MA_MIN / 1000.0f, .bottom_ms = 100u,
                                       .stall_after_ms = 300u, .stall_window_ms = 200u, .stall_counts = 8u,
                                       .raise_duty = 0.15f, .duty_max = 1.0f, .sign = 1};
#if !defined(FW_CORE_LIFT_MULTITURN)
    c.lift_lower.sign = FW_LIFT_DUTY_SIGN; /* duty_sign[H] stays +1 on this image: the sign goes to the press alone */
#endif
#endif
    /* Build identity (board design 2.2). Outputs locked: IPROPI reaches the ADC pins without
       protection on schematic V1.0 (plan 5 precondition); opening them is the user's decision. */
    c.commission_build = BOARD_COMMISSION;
    c.hil_plant = BOARD_HIL; /* board design 9: the vehicle model fills the inputs */
#if defined(FW_MOTOR_OUTPUT_OPEN)
    c.outputs_locked = false; /* behind the protection record gate (motor output design 2) */
#else
    c.outputs_locked = true;
#endif
    c.estop_wired = false;          /* no e-stop net on schematic V1.0 */
#if defined(FW_ESTOP_WAIVED)
    c.estop_waived = true; /* behind the e-stop waiver record gate (plan 2026-11-18) */
#else
    c.estop_waived = false;
#endif
    /* Commissioning limits per axis (plan 3.4; design 2026-11-25-bench-commission-limits 1.1).
       Every build starts at 0.15 / 2 s. Only the open commissioning build (on the stand, behind
       the protection record gate) raises the wheels to duty 1.0 and the validator's ms
       ceiling, so the bring-up tool's arguments set how hard and how long; steering and lift
       stay at 0.15 / 2 s. The locked commissioning build keeps 2 s on the wheels for
       rearm_hold_check. */
    for (int ch = 0; ch < DRIVE_CH_COUNT; ch++) {
        c.commission_duty_max_e4[ch] = 1500;
        c.commission_time_ms[ch] = 2000;
    }
#if defined(FW_BUILD_commission) && defined(FW_MOTOR_OUTPUT_OPEN)
    c.commission_duty_max_e4[DRIVE_CH_L] = c.commission_duty_max_e4[DRIVE_CH_R] = 10000;
    c.commission_time_ms[DRIVE_CH_L] = c.commission_time_ms[DRIVE_CH_R] = 0x7FFFFFFFu / 1000u;
#endif
    /* fw-single (partial-parts plan 2026-11-25 PR-B): one axis per arming, the rest cut; M and H
       keep 0.15 / 2 s and drive without their KTH. The build refuses it on any other kind. */
#if defined(FW_COMMISSION_SINGLE)
    c.commission_single_axis = true;
#elif defined(FW_CORE_SINGLE_AXIS)
    c.commission_single_axis = false;
#endif
    /* The bench image (bench console plan A1): BENCH_SET/BENCH_ARM, one run per arming; the run's limits
       default to the ones above. */
#if defined(FW_BENCH_IMAGE)
    c.bench_build = true;
#elif defined(FW_CORE_BENCH)
    c.bench_build = false;
#endif
    c.wheel_duty_slew_per_s = 2.0f; /* S1/S3 실측 대기 */
    /* The truck's records of 2026-12-23: let go at duty 0.8 the brake current was 15.7 A (the ADC's end) and over 10 A
       for 10-20 ms, 25 A at 1.0 by the motor's constants; at 5.0/s it stays under 6 A and full duty is down in 0.2 s,
       inside stop_grace_ms (docs/validation/2026-12-24-duty-fall-ramp.md) */
    c.wheel_duty_fall_per_s = 5.0f;
    /* Let go at 12.3 rad/s the supply rose past 15 V and the Jetson lost its 19 V (2026-12-24): the motor's 0.91 V s/rad
       over 0.06 keeps it near 15 V, under the 19.5 V cut-off. Up to 3 rad/s (0.4 m/s) the winding takes the energy
       itself (docs/validation/2026-12-24-release-supply-voltage.md) */
    c.wheel_regen_floor_per_rad_s = 0.06f;
    c.wheel_regen_from_rad_s = 3.0f;
    /* Encoder fault detection (plan 3.3). The jump bound and the physical maximum are vehicle.yaml's
       encoder_jump_limit (2026-12-02 bench: L duty 1.0 unloaded, 13 V equivalent x 1.25); the gap limit
       is derived so the largest real step inside it stays unambiguous: 0.014 s x 17.01 rad/s x 409600 / 2pi
       = 15525 <= 16383 (the 15 rad/s / 20 ms pair was under the measured 15.7 rad/s). */
    c.enc_gap_max_us = FW_ENC_GAP_MAX_US;
    c.enc_phys_max_rad_s = FW_ENC_JUMP_RAD_S;
    c.enc_jump_rad_s = FW_ENC_JUMP_RAD_S;
    c.enc_stuck_duty = 0.1f;
    c.enc_stuck_ms = 200;
    c.enc_stuck_counts = 50;
    c.enc_polarity_duty = 0.1f;
    c.enc_polarity_ms = 50;
    c.enc_polarity_rise_rad_s = 0.5f;
    c.enc_polarity_persist_ms = 1000;
    return c;
}

const drive_config *board_drive_config(void)
{
    static drive_config cfg;
    static bool made;
    if (!made) {
        cfg = make();
        made = true;
    }
    return &cfg;
}
