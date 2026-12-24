/* The configuration the board actually runs (needs the vehicle header, so built only with
   FW_PYTHON). */
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#include "board/board_config.h"
#include "fw/link.h"
#ifdef FW_VEHICLE_HEADER_PATH
#include FW_VEHICLE_HEADER_PATH
#else
#include "vehicle_config.h"
#endif
#include "fw_test.h"

/* STATE.flags the core reports for this configuration (printed for the host-side policy test,
   tests/integration/test_firmware_host.py). */
static uint8_t state_flags(const drive_config *c)
{
    static drive d;
    drive_inputs first;
    memset(&first, 0, sizeof first);
    CHECK(drive_init(&d, c, &first, 1u, 0u));
    link_state s;
    memset(&s, 0, sizeof s);
    drive_fill_state(&d, &s);
    return s.flags;
}

int main(void)
{
    const drive_config *c = board_drive_config();
    CHECK(drive_config_valid(c));
    CHECK(board_config_valid(c));
    /* The encoder bound is vehicle.yaml's (2026-12-02 bench; its measured basis is checked on the yaml side,
       tests/unit/plant/test_real_vehicle.py), above the command limit; the gap keeps it unfolded. */
    CHECK(c->enc_jump_rad_s == FW_ENC_JUMP_RAD_S && c->enc_phys_max_rad_s == FW_ENC_JUMP_RAD_S);
    CHECK(c->enc_jump_rad_s > FW_MAX_WHEEL_RAD_S);
    /* a DEGRADE arming by hand reaches the full duty; the closed loop keeps the vehicle's limit */
    CHECK(c->max_wheel_rad_s == FW_MAX_WHEEL_RAD_S);
    CHECK(fabsf(c->open_loop_wheel_rad_s * c->wheel_pi.kff - 1.0f) < 1e-6f);
    CHECK(c->open_loop_wheel_rad_s < c->enc_jump_rad_s);
    CHECK(c->enc_gap_max_us == FW_ENC_GAP_MAX_US && c->enc_gap_max_us >= 2u * c->period_us);
    /* lift multi-turn plan 2.1/2.7: the counter's bounds are vehicle.yaml lift's, inside half a turn less the zero
       band in one gap (step bound and the motor's top speed), the late bound its own 3 ms; STATE's short id */
    CHECK(c->lift_turns.step_per_ms == FW_LIFT_STEP_PER_MS && c->lift_turns.gap_us == FW_LIFT_GAP_US);
    CHECK(c->lift_turns.zero_near == FW_LIFT_ZERO_NEAR && c->lift_turns.late_us == 3000u);
    CHECK(c->lift_turns.bundle_max_us == FW_LIFT_BUNDLE_MAX_US && 2u * FW_LIFT_BUNDLE_MAX_US < 1000u);
    CHECK((uint64_t)FW_LIFT_STEP_PER_MS * FW_LIFT_GAP_US <= (uint64_t)(2048u - FW_LIFT_ZERO_NEAR) * 1000u);
    CHECK((double)FW_LIFT_MAX_MOTOR_RPS * 4096.0 * FW_LIFT_GAP_US / 1e6 <= 2048.0 - FW_LIFT_ZERO_NEAR);
    CHECK(c->vehicle_calibration == FW_VEHICLE_CALIBRATION_ID_U32);
    /* the steering command clip's margin is vehicle.yaml steering_control.command_margin_rad (the host's clip) */
    CHECK(c->steer_command_margin == FW_STEER_COMMAND_MARGIN_RAD && c->steer_command_margin > 0.0f);
    CHECK(c->steer.min_joint == FW_STEER_MIN_RAD && c->steer.max_joint == FW_STEER_MAX_RAD);
    /* IPROPI on the ADC pins is unprotected on schematic V1.0: outputs stay locked by default
       (plan 5 precondition, lead decision Q6); only the gated commissioning build opens them
       (motor output design 2). */
#if defined(FW_ESTOP_WAIVED)
    /* V1.0 e-stop waiver (plan 2026-11-18): the open normal build, behind both records. */
    CHECK(!c->outputs_locked && !c->commission_build && c->estop_waived);
#elif defined(FW_MOTOR_OUTPUT_OPEN)
    CHECK(!c->outputs_locked && c->commission_build && !c->estop_waived);
#else
    CHECK(c->outputs_locked && !c->estop_waived);
#endif
#if defined(FW_BUILD_hil)
    CHECK(c->hil_plant && !c->commission_build); /* board design 9 */
#elif defined(FW_BUILD_commission)
    CHECK(c->commission_build && !c->hil_plant);
#else
    CHECK(!c->hil_plant && !c->commission_build);
#endif
    CHECK(!c->estop_wired); /* no e-stop net on schematic V1.0 */
#if defined(FW_COMMISSION_SINGLE)
    CHECK(c->commission_single_axis); /* fw-single (partial-parts plan 2026-11-25) */
#if !defined(FW_CORE_SINGLE_AXIS)
#error "FW_COMMISSION_SINGLE needs the core's FW_CORE_SINGLE_AXIS"
#endif
#else
    CHECK(!c->commission_single_axis);
#endif
#if defined(FW_BENCH_IMAGE)
    CHECK(c->bench_build); /* the bench image (bench console plan A1) */
#else
    CHECK(!c->bench_build);
#endif
    {
        /* The core refuses the bench image on anything but an open commissioning build. */
        drive_config bench = *c;
        bench.bench_build = true;
        bench.commission_single_axis = false;
        CHECK(drive_config_valid(&bench) ==
              (bench.commission_build && !bench.outputs_locked && !bench.hil_plant));
    }
    /* The core refuses single-axis on anything but an open commissioning build. */
    drive_config sa = *c;
    sa.commission_single_axis = true;
    sa.bench_build = false; /* fw-single and the bench image are two images */
    CHECK(drive_config_valid(&sa) == (sa.commission_build && !sa.outputs_locked && !sa.hil_plant));
    /* Every locked build reports outputs_locked (bit6), the IWDG stall test build included (lead
       condition 2026-11-12): the real executor then refuses teleop and autonomy. The output
       build clears it and is refused as a commissioning build instead. */
    uint8_t flags = state_flags(c);
#if defined(FW_MOTOR_OUTPUT_OPEN)
    CHECK((flags & DRIVE_STATE_OUTPUTS_LOCKED) == 0u);
#else
    CHECK((flags & DRIVE_STATE_OUTPUTS_LOCKED) != 0u);
#endif
    printf("STATE flags 0x%02x\n", flags);
    /* Commissioning limits (design 2026-11-25-bench-commission-limits 1.1): only the open
       commissioning build raises the wheels; steering and lift stay at 0.15 / 2 s. */
    for (int ch = 0; ch < DRIVE_CH_COUNT; ch++) {
        bool wheel = ch == DRIVE_CH_L || ch == DRIVE_CH_R;
#if defined(FW_BUILD_commission) && defined(FW_MOTOR_OUTPUT_OPEN)
        CHECK_EQ_U(c->commission_duty_max_e4[ch], wheel ? 10000u : 1500u);
        CHECK_EQ_U(c->commission_time_ms[ch], wheel ? 0x7FFFFFFFu / 1000u : 2000u);
#else
        (void)wheel;
        CHECK_EQ_U(c->commission_duty_max_e4[ch], 1500u);
        CHECK_EQ_U(c->commission_time_ms[ch], 2000u);
#endif
    }
    printf("commission limits e4 %u %u %u %u ms %lu %lu %lu %lu\n", c->commission_duty_max_e4[0],
           c->commission_duty_max_e4[1], c->commission_duty_max_e4[2], c->commission_duty_max_e4[3],
           (unsigned long)c->commission_time_ms[0], (unsigned long)c->commission_time_ms[1],
           (unsigned long)c->commission_time_ms[2], (unsigned long)c->commission_time_ms[3]);
    /* The steering's measured ends (2026-12-08): raw 187 (left) and 3593 (right) read +-345 counts of joint, the
       middle 3938 reads 0, a positive duty raises q (left); raw 0 is 158 counts left of zero, outside the map's range */
    {
        const uint16_t raws[4] = {187u, 3593u, 3938u, 0u};
        const double want[4] = {345.0, -345.0, 0.0, 158.0};
        for (int i = 0; i < 4; i++) {
            abs_axis a;
            abs_axis_init(&a);
            uint16_t r = raws[i] == 0u ? 1u : raws[i]; /* raw 0 next to a trusted 1 */
            abs_axis_update(&a, &c->steer, (uint16_t)((r << 4) | crc4_kth7801(r, c->steer.crc)), true);
            if (raws[i] == 0u) {
                abs_axis_update(&a, &c->steer, 0x0000u, true);
            }
            CHECK(a.valid);
            CHECK_NEAR(a.position, want[i] * 6.283185307179586 / 4096.0, 2e-4);
        }
#if defined(FW_CORE_LIFT_OPEN)
        /* user 2026-12-21: no duty limit on the lift press; its default duties and the 3 s cap stay */
        CHECK(c->lift_lower.duty_max == 1.0f && c->lift_lower.raise_duty == 0.15f && c->lift_lower.duty == 0.06f);
        CHECK_EQ_U(c->lift_lower.press_max_ms, 3000u);
#endif
        CHECK_EQ_I(c->duty_sign[DRIVE_CH_M], 1);
        /* 2026-12-08 on the floor (user): R is the reversed rear motor; the steering PI raised from kp 1.0 / 0.2,
           2026-12-23 from 5 with the reference's rate from 0.5 rad/s: the motor is the limit */
        CHECK_EQ_I(c->duty_sign[DRIVE_CH_L], 1);
        CHECK_EQ_I(c->duty_sign[DRIVE_CH_R], -1);
        CHECK(c->steer_pi.kp == 8.0f && c->steer_pi.ki == 0.0f && c->steer_pi.out_max == 1.0f);
        CHECK(c->steer_rate_max == 3.0f);
        CHECK(c->wheel_duty_slew_per_s == 2.0f && c->wheel_duty_fall_per_s == 5.0f);
        CHECK(1000.0f / c->wheel_duty_fall_per_s < (float)c->stop_grace_ms); /* full duty is down before the grace ends */
        for (int ch = 0; ch < DRIVE_CH_COUNT; ch++) {
            CHECK(c->overcurrent_a[ch] == 10.0f); /* the 10 A stall figure: 5 A tripped every floor start (2026-12-08) */
        }
    }
    /* Raw zero inside the steering range is a valid configuration (2026-12-08: the magnet cannot be refitted and the
       steering's raw angle crosses 0; the core tells a stuck-low MISO apart, test_abs_axis). */
    drive_config zero_inside = *c;
    zero_inside.steer.zero_offset_rad = 0.0f;
    CHECK(drive_config_valid(&zero_inside));
    CHECK(board_config_valid(&zero_inside));
    /* Outputs open only in a commissioning configuration (motor output design 2) or a normal one
       with the user's e-stop waiver (plan 2026-11-18). */
    drive_config open = *c;
    open.outputs_locked = false;
    open.commission_build = false;
    open.hil_plant = false;
    open.estop_waived = false;
    open.commission_single_axis = false; /* a normal build: single-axis is not for it */
    open.bench_build = false;            /* nor the bench extension */
    CHECK(!board_config_valid(&open));
    open.estop_waived = true;
    CHECK(board_config_valid(&open));
    open.estop_waived = false;
    open.commission_build = true;
    CHECK(board_config_valid(&open));
    return FW_TEST_RESULT();
}
