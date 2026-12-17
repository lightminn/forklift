/* Lift by drive time (docs/plans/2026-12-17-lift-by-drive-time.md 2): the core as an operating image without a
   measured lift compiles it (FW_CORE_LIFT_OPEN, no FW_CORE_LIFT_MULTITURN). No lift KTH at all: the lift is cut at ARM
   and DRIVE's bits raise and lower it open loop. test_drive.c's world, its own tests not run here. */
#if !defined(FW_CORE_LIFT_OPEN) || defined(FW_CORE_LIFT_MULTITURN)
#error "this test must be built with FW_CORE_LIFT_OPEN alone"
#endif

#define FW_TEST_DRIVE_NO_MAIN
#pragma GCC diagnostic ignored "-Wunused-function"
#pragma GCC diagnostic ignored "-Wmissing-field-initializers" /* test_drive.c's own configs, not run here */
#include "../test_drive.c"

#define LOWER LINK_DRIVE_FLAG_LIFT_LOWER
#define RAISE LINK_DRIVE_FLAG_LIFT_RAISE

/* a boot whose lift KTH never answers, armed plainly: the lift is cut */
static void no_kth_world(int sign)
{
    reset_world(0);
    cfg.lift_lower.sign = (int8_t)sign;
    in.abs_fresh[1] = false;
    CHECK(drive_init(&d, &cfg, &in, BOOT_ID, DRIVE_RESET_POWER));
    for (int i = 0; i < 200 && d.mode == DRIVE_MODE_BOOT; i++) {
        tick();
    }
    CHECK_EQ_U(d.mode, DRIVE_MODE_DISARMED);
    dg_seq = 100;
    send(arm_msg(dg_seq++, d.boot_id, echo_now()));
    CHECK_EQ_U(d.reject_reason, DRIVE_REJECT_NONE);
    CHECK(d.lift_cut && !d.lift.valid);
    send(drive_msg(dg_seq++, 0, 0, 0, 150, echo_now()));
    CHECK_EQ_U(d.mode, DRIVE_MODE_ARMED);
}

static link_msg press_msg(uint8_t flags)
{
    link_msg m = drive_msg(dg_seq++, 0, 0, 0, 150, echo_now());
    m.u.drive.flags = flags;
    return m;
}

static void press_run(int n, uint8_t flags)
{
    for (int i = 0; i < n; i++) {
        if (i % 20 == 0) {
            send(press_msg(flags));
        } else {
            tick();
        }
    }
}

static bool h_at(float duty)
{
    return !out.drvoff[DRIVE_CH_H] && fabsf(out.duty[DRIVE_CH_H] - duty) < 1e-6f;
}

static bool h_off(void)
{
    return out.drvoff[DRIVE_CH_H] && out.duty[DRIVE_CH_H] == 0.0f;
}

static void the_press_moves_the_lift_both_ways(void)
{
    for (int sign = 1; sign >= -1; sign -= 2) {
        no_kth_world(sign);
        CHECK(h_off());
        press_run(200, RAISE);
        CHECK_EQ_U(d.reject_reason, DRIVE_REJECT_NONE);
        CHECK(h_at((float)sign * cfg.lift_lower.raise_duty));
        press_run(1, 0); /* released: off in that tick */
        CHECK(h_off());
        press_run(200, LOWER);
        CHECK(h_at(-(float)sign * cfg.lift_lower.duty));
        press_run(200, RAISE); /* straight to the other way: a new press */
        CHECK(h_at((float)sign * cfg.lift_lower.raise_duty));
        CHECK_EQ_U(d.mode, DRIVE_MODE_ARMED);
    }
}

static void the_raise_ends_at_its_cap_and_without_commands(void)
{
    no_kth_world(1);
    press_run((int)cfg.lift_lower.press_max_ms - 20, RAISE);
    CHECK(h_at(cfg.lift_lower.raise_duty));
    press_run(40, RAISE);
    CHECK(h_off());
    press_run(500, RAISE);
    CHECK(h_off()); /* held on: still off */
    press_run(20, 0);
    press_run(40, RAISE);
    CHECK(h_at(cfg.lift_lower.raise_duty)); /* a new press */
    ticks(160); /* no fresh DRIVE */
    CHECK(h_off());
    CHECK(d.mode != DRIVE_MODE_ARMED);
}

static void the_current_ends_a_lowering_only(void)
{
    no_kth_world(1);
    in.adc_raw[DRIVE_CH_H] = adc_for(0.8);
    press_run(1000, RAISE);
    CHECK(h_at(cfg.lift_lower.raise_duty));
    press_run(1, 0);
    press_run((int)cfg.lift_lower.bottom_ms + 20, LOWER);
    CHECK(h_off());
    CHECK_EQ_U(d.mode, DRIVE_MODE_ARMED);
}

static void a_reading_that_comes_back_does_not_stop_the_press(void)
{
    /* the cut lasts the arming, and a single-turn angle says nothing about the height: a reading back in range, at an
       end of it or standing still must not hold the forks (Codex lift-by-time r1 P1-7) */
    const double at[3] = {0.1, 0.29, -0.009};
    for (int i = 0; i < 3; i++) {
        no_kth_world(1);
        in.abs_fresh[1] = true;
        set_lift(at[i]);
        ticks(5);
        CHECK(d.lift.valid && d.lift_cut);
        press_run(1000, RAISE);
        CHECK_EQ_U(d.reject_reason, DRIVE_REJECT_NONE);
        CHECK(h_at(cfg.lift_lower.raise_duty));
        press_run(1, 0);
        press_run(1000, LOWER);
        CHECK(h_at(-cfg.lift_lower.duty));
    }
}

static void a_release_and_a_press_in_one_tick_are_one_press(void)
{
    /* several frames are taken in one tick and the output is made once: a release the output never saw does not start
       the cap or the bottom current over (Codex lift-by-time r2 P1-1) */
    for (int way = 0; way < 2; way++) {
        uint8_t flag = way == 0 ? RAISE : LOWER;
        no_kth_world(1);
        for (int k = 0; k < 2; k++) {
            press_run(2000, flag);
            CHECK_EQ_I(h_off(), k == 1);
            link_msg two[2] = {press_msg(0), press_msg(flag)};
            tick_msgs(two, 2);
            CHECK_EQ_U(d.reject_reason, DRIVE_REJECT_NONE);
        }
        CHECK(h_off());
        press_run(1, 0); /* a release the output did see */
        press_run(100, flag);
        CHECK(!h_off());
    }
}

static void a_rearm_in_one_tick_does_not_start_the_press_over(void)
{
    /* DISARM, ARM, the zero DRIVE and the press again in one tick: the output never went off (Codex r3 P1) */
    no_kth_world(1);
    int driven = 0;
    for (int k = 0; k < 3; k++) {
        for (int i = 0; i < 2000; i++) {
            if (i % 20 == 0) {
                send(press_msg(RAISE));
            } else {
                tick();
            }
            driven += h_off() ? 0 : 1;
        }
        link_msg m[4] = {simple(LINK_DISARM, dg_seq++), arm_msg(dg_seq++, d.boot_id, echo_now())};
        for (int i = 2; i < 4; i++) {
            m[i] = press_msg(i == 2 ? 0 : RAISE);
            m[i].u.drive.arm_gen = (uint16_t)(d.arm_gen + 1u);
        }
        tick_msgs(m, 4);
        CHECK_EQ_U(d.reject_reason, DRIVE_REJECT_NONE);
        CHECK_EQ_U(d.mode, DRIVE_MODE_ARMED);
    }
    CHECK(driven <= (int)cfg.lift_lower.press_max_ms + 1);
    send(simple(LINK_DISARM, dg_seq++)); /* a DISARM the output did see: the next arming's press is a new one */
    send(arm_msg(dg_seq++, d.boot_id, echo_now()));
    press_run(1, 0);
    press_run(100, RAISE);
    CHECK(h_at(cfg.lift_lower.raise_duty));
}

static void press_duty(int n, uint8_t flags, float duty)
{
    for (int i = 0; i < n; i++) {
        if (i % 20 == 0) {
            link_msg m = press_msg(flags);
            m.u.drive.lift_m = duty;
            send(m);
        } else {
            tick();
        }
    }
}

static void the_drive_may_give_the_press_its_duty(void)
{
    no_kth_world(1);
    press_duty(50, RAISE, 0.3f);
    CHECK_EQ_U(d.reject_reason, DRIVE_REJECT_NONE);
    CHECK(h_at(0.3f) && !d.limited);
    press_duty(50, RAISE, 0.35f); /* the same press, a little more */
    CHECK(h_at(0.35f));
    press_duty(50, RAISE, 0.9f);
    CHECK(h_at(cfg.lift_lower.duty_max) && d.limited);
    press_duty(2900, RAISE, 0.3f); /* its cap counts from the first of them */
    CHECK(h_off());
    press_run(1, 0);
    press_duty(50, RAISE, 0.0f);
    CHECK(h_at(cfg.lift_lower.raise_duty));
    press_run(1, 0);
    in.adc_raw[DRIVE_CH_H] = adc_for(0.8); /* what a harder press draws on its way down */
    press_duty((int)cfg.lift_lower.bottom_ms + 100, LOWER, 0.2f);
    CHECK(h_at(-0.2f));
    press_run(1, 0);
    press_run((int)cfg.lift_lower.bottom_ms + 100, LOWER); /* the board's own duty keeps its bottom stop */
    CHECK(h_off());
    in.adc_raw[DRIVE_CH_H] = adc_for(0.0);
    press_run(1, 0);
    link_msg bad = press_msg(RAISE);
    bad.u.drive.lift_m = -0.1f;
    send(bad);
    CHECK_EQ_U(d.reject_reason, DRIVE_REJECT_BAD_VALUE);
}

static void refused(uint8_t flags)
{
    send(press_msg(flags));
    CHECK_EQ_U(d.reject_reason, DRIVE_REJECT_BAD_VALUE);
    CHECK(h_off());
}

static void the_press_is_refused_where_it_may_not_move(void)
{
    no_kth_world(1);
    refused(RAISE | LOWER);
    refused(RAISE | LINK_DRIVE_FLAG_LIFT_HOLD);
    refused(0x08u);
    link_msg m = press_msg(RAISE);
    m.u.drive.left_wheel_rad_s = 1.0f;
    send(m);
    CHECK_EQ_U(d.reject_reason, DRIVE_REJECT_BAD_VALUE);
    CHECK(h_off());
    /* a lift whose sensor reads */
    reset_world(0);
    set_lift(0.1);
    boot(0);
    arm_and_zero();
    link_msg v = drive_msg(10, 0, 0, 0, 150, echo_now());
    v.u.drive.flags = RAISE;
    send(v);
    CHECK_EQ_U(d.reject_reason, DRIVE_REJECT_BAD_VALUE);
    /* the operator switched the lift off */
    no_kth_world(1);
    send(simple(LINK_DISARM, dg_seq++));
    ticks(5);
    dg_arm(LINK_ARM_DEGRADE | LINK_ARM_LIFT_OFF);
    refused(RAISE);
    /* no duty configured: no press at all */
    reset_world(0);
    cfg.lift_lower = (lift_lower_config){0};
    in.abs_fresh[1] = false;
    CHECK(drive_init(&d, &cfg, &in, BOOT_ID, DRIVE_RESET_POWER));
    for (int i = 0; i < 200 && d.mode == DRIVE_MODE_BOOT; i++) {
        tick();
    }
    dg_arm(LINK_ARM_DEGRADE);
    refused(LOWER);
    refused(RAISE);
}

int main(void)
{
    the_press_moves_the_lift_both_ways();
    the_raise_ends_at_its_cap_and_without_commands();
    the_current_ends_a_lowering_only();
    a_reading_that_comes_back_does_not_stop_the_press();
    a_release_and_a_press_in_one_tick_are_one_press();
    a_rearm_in_one_tick_does_not_start_the_press_over();
    the_drive_may_give_the_press_its_duty();
    the_press_is_refused_where_it_may_not_move();
    return FW_TEST_RESULT();
}
