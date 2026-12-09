/* Lift L2a-1 (docs/plans/2026-12-08-lift-l2a-multiturn-control.md 2.2-2.3, 2.9): the core as an image built with
   FW_CORE_LIFT_MULTITURN compiles it. The lift's position, validity and range come from the multi-turn count
   (lift_turns) instead of the single-turn abs_axis angle: metres = (reported - origin) x count_sign / counts_per_m,
   an origin only on a power-on boot, invalid for the rest of the boot after a loss (0x0000 frames keep L1a's gap
   rule), a 5 mm fault margin around a target clip of [min_m, max_m]. test_drive.c's world, its own tests not run here. */
#if !defined(FW_CORE_LIFT_MULTITURN)
#error "this test must be built with FW_CORE_LIFT_MULTITURN"
#endif

#define FW_TEST_DRIVE_NO_MAIN
#pragma GCC diagnostic ignored "-Wunused-function"
#pragma GCC diagnostic ignored "-Wmissing-field-initializers" /* test_drive.c's own configs, not run here */
#include "../test_drive.c"

#define MT_CPM 65536.0 /* make_config's lift_axis: 16 sensor turns a metre */

static uint16_t mt_raw0; /* the raw angle at the boot's count 0 */
static int mt_sign;      /* +1: the count rises as the forks rise */
static int64_t mt_cnt;   /* the sensor's travel from the boot, counts, in the lift's up direction */
static double mt_acc;    /* the plant's height, counts */
static int mt_dsign = 1; /* the board's H output sign for the next boot (vehicle.yaml lift.duty_sign) */

static void mt_set(int64_t cnt)
{
    mt_cnt = cnt;
    int64_t raw = ((int64_t)mt_raw0 + (int64_t)mt_sign * cnt) % 4096;
    in.abs_frame[1] = kth_raw((uint16_t)(raw < 0 ? raw + 4096 : raw));
}

static void mt_boot_with(uint16_t raw0, int sign, uint8_t reset_cause)
{
    reset_world(0);
    cfg.lift_axis.count_sign = (int8_t)sign;
    cfg.duty_sign[DRIVE_CH_H] = (int8_t)mt_dsign;
    mt_raw0 = raw0;
    mt_sign = sign;
    mt_acc = 0.0;
    mt_set(0);
    CHECK(drive_init(&d, &cfg, &in, BOOT_ID, reset_cause));
    for (int i = 0; i < 200 && d.mode == DRIVE_MODE_BOOT; i++) {
        tick();
    }
    CHECK_EQ_U(d.mode, DRIVE_MODE_DISARMED);
}

static void mt_boot(uint16_t raw0, int sign)
{
    mt_boot_with(raw0, sign, DRIVE_RESET_POWER);
}

/* the forks moved to cnt, at most 300 counts a tick (the step bound is 512 a ms) */
static void mt_move(int64_t to)
{
    while (mt_cnt != to) {
        int64_t step = to - mt_cnt;
        step = step > 300 ? 300 : step < -300 ? -300 : step;
        mt_set(mt_cnt + step);
        tick();
    }
    tick();
    mt_acc = (double)mt_cnt;
}

static double mt_m(int64_t cnt)
{
    return (double)cnt / MT_CPM;
}

static int64_t mt_cnt_of(double m)
{
    return (int64_t)llround(m * MT_CPM);
}

/* n ticks of a plant: the forks rise at 1 m/s per unit of the duty that raises them (applied x duty_sign) */
static void mt_plant(int n, link_msg *m, int every)
{
    for (int i = 0; i < n; i++) {
        if (m != NULL && i % every == 0) {
            m->seq++;
            m->u.drive.echo_mcu_time_us = echo_now();
            send(*m);
        } else {
            tick();
        }
        mt_acc += (double)(out.duty[DRIVE_CH_H] * (float)cfg.duty_sign[DRIVE_CH_H]) * 1.0 * MT_CPM * 0.001;
        mt_set((int64_t)llround(mt_acc));
    }
}

static void lift_m_follows_the_multiturn_count(void)
{
    for (int sign = 1; sign >= -1; sign -= 2) {
        mt_boot(2048, sign);
        CHECK(d.lift.valid && !d.lift.out_of_range);
        CHECK_NEAR(d.lift.position, 0.0, 1e-9);
        int64_t to = 13107; /* 0.2 m: more than three sensor turns, through the raw zero */
        mt_move(to);
        CHECK(d.lift.valid && !d.lift.out_of_range);
        CHECK_NEAR(d.lift.position, mt_m(to), 1e-6);
        link_state s;
        drive_fill_state(&d, &s);
        CHECK_NEAR(s.lift_m, mt_m(to), 1e-6);
        CHECK(s.lift_status & LINK_LIFT_COUNT_VALID);
        CHECK_EQ_I((int32_t)((uint32_t)s.lift_count - (uint32_t)s.lift_origin_count), sign * to);
        mt_move(mt_cnt_of(0.05));
        CHECK_NEAR(d.lift.position, mt_m(mt_cnt_of(0.05)), 1e-6);
    }
}

static void lift_pi_drives_across_a_wrap(void)
{
    for (int dsign = 1; dsign >= -1; dsign -= 2) {
        mt_dsign = dsign; /* the board's output sign follows the measured duty_sign */
        mt_boot(4000, 1);
        mt_dsign = 1;
        arm_and_zero();
        link_msg m = lift_msg(10, 0.05f); /* raw 4000 + 3277: through the raw zero */
        float last = d.lift.position;
        bool down = false;
        for (int k = 0; k < 40; k++) {
            mt_plant(25, &m, 25);
            down = down || d.lift.position < last - 1e-5f;
            last = d.lift.position;
        }
        CHECK(!down);
        CHECK(d.lift.valid);
        CHECK_EQ_U(d.mode, DRIVE_MODE_ARMED);
        CHECK_NEAR(d.lift.position, 0.05, 0.002);
        CHECK_EQ_U(d.lturns.k.losses, 0);
    }
}

static void lift_zero_keeps_the_gap_rule(void)
{
    mt_boot(100, 1);
    mt_move(-90); /* raw 10 */
    float held = d.lift.position;
    in.abs_frame[1] = kth_raw(0); /* a pass through the sensor's zero, inside the gap: tentative, the count held */
    ticks(2);
    CHECK(d.lift.valid);
    CHECK(d.lturns.tentative);
    CHECK_NEAR(d.lift.position, held, 1e-9);
    mt_set(-95); /* raw 5: on again */
    tick();
    CHECK(d.lift.valid && !d.lturns.tentative);
    CHECK_NEAR(d.lift.position, mt_m(-95), 1e-6);
    in.abs_frame[1] = kth_raw(0); /* 0x0000 longer than the gap: a MISO stuck low, or a turn unseen (L1a's rule) */
    ticks(5);
    CHECK_EQ_U(d.lturns.k.losses, 1);
    CHECK(!d.lift.valid);
    link_state s;
    drive_fill_state(&d, &s);
    CHECK(isnan(s.lift_m));
    CHECK_EQ_U(s.lift_status >> LINK_LIFT_CAUSE_SHIFT, KTH_TURNS_CAUSE_ZERO);
    /* raw 4095, one 0x0000, then no frame past the gap, then raw 1: lost (Codex L2a impl r1 P1-2) */
    mt_boot(4095 - 0, 1);
    tick();
    in.abs_frame[1] = kth_raw(0);
    tick();
    in.abs_fresh[1] = false;
    ticks(3);
    in.abs_fresh[1] = true;
    in.abs_frame[1] = kth_raw(1);
    tick();
    CHECK_EQ_U(d.lturns.k.losses, 1);
    CHECK(!d.lift.valid);
    /* armed: a stuck read faults the lift */
    mt_boot(100, 1);
    mt_move(-90);
    arm_and_zero();
    in.abs_frame[1] = kth_raw(0);
    for (int i = 0; i < 10; i++) {
        link_msg m = drive_msg((uint16_t)(10 + i), 0, 0, 0, 150, echo_now());
        send(m);
    }
    CHECK_EQ_U(d.mode, DRIVE_MODE_FAULT);
    CHECK(d.fault_flags & DRIVE_FAULT_LIFT_SENSOR_INVALID);
}

/* In the 5 mm margin above travel_m an ARM and a stop hold where the forks are and never push them further up; a
   DRIVE target is what brings them inside (Codex L2a impl r2 P2-2) */
static void lift_margin_holds_without_pushing_out(void)
{
    mt_boot(2048, 1);
    mt_move(mt_cnt_of(0.254));
    CHECK(d.lift.valid && !d.lift.out_of_range);
    float here = d.lift.position;
    arm_and_zero(); /* its DRIVE holds the lift (lift_hold) */
    CHECK_NEAR(d.lift_target, here, 1e-6);
    CHECK_NEAR(d.lift_ref, here, 1e-6);
    CHECK(out.duty[DRIVE_CH_H] == 0.0f); /* no move at ARM */
    mt_move(mt_cnt_of(0.2525)); /* sagged, still outside: the PI would push up -- held at 0 */
    CHECK(out.duty[DRIVE_CH_H] == 0.0f);
    mt_move(mt_cnt_of(0.25)); /* back at the end: the old hold target outside is not chased (r3 P2-2) */
    CHECK(d.lift_target <= 0.25f + 1e-6f && d.lift_ref <= 0.25f + 1e-6f);
    CHECK(out.duty[DRIVE_CH_H] * (float)mt_dsign <= 0.0f);
    mt_move(mt_cnt_of(0.248)); /* inside: held at the end, not at 0.254 */
    CHECK_NEAR(d.lift_target, 0.25, 1e-6);
    CHECK(out.duty[DRIVE_CH_H] * (float)mt_dsign >= 0.0f);
    ticks(160); /* no fresh DRIVE: STOPPING */
    CHECK(d.mode != DRIVE_MODE_ARMED);
    CHECK(out.duty[DRIVE_CH_H] == 0.0f);
    /* below travel_m: never pushed further down */
    mt_boot(2048, 1);
    mt_move(mt_cnt_of(-0.013));
    CHECK(d.lift.valid && !d.lift.out_of_range);
    arm_and_zero();
    mt_move(mt_cnt_of(-0.0115));
    CHECK(out.duty[DRIVE_CH_H] == 0.0f);
    /* an explicit DRIVE target is clipped to travel_m and moves the forks inward */
    mt_boot(2048, 1);
    mt_move(mt_cnt_of(0.254));
    arm_and_zero();
    link_msg m = drive_msg(3, 0, 0, 0, 150, echo_now());
    m.u.drive.flags = 0;
    m.u.drive.lift_m = 0.30f;
    send(m);
    CHECK_EQ_U(d.reject_reason, DRIVE_REJECT_NONE);
    CHECK_NEAR(d.lift_target, 0.25, 1e-6);
    tick();
    CHECK(out.duty[DRIVE_CH_H] * (float)mt_dsign < 0.0f); /* logical down */
}

static void lift_loss_invalidates_until_power_reset(void)
{
    mt_boot(2048, 1);
    mt_move(1000);
    in.abs_fresh[1] = false; /* no frame for longer than the gap */
    ticks(4);
    CHECK_EQ_U(d.lturns.k.losses, 1);
    CHECK(!d.lift.valid);
    in.abs_fresh[1] = true;
    mt_move(1200); /* the count is back, on its phase only */
    link_state s;
    drive_fill_state(&d, &s);
    CHECK(s.lift_status & LINK_LIFT_COUNT_VALID);
    CHECK(!d.lift.valid);
    CHECK(isnan(s.lift_m));
    send(arm_msg(1, d.boot_id, echo_now()));
    CHECK_EQ_U(d.reject_reason, DRIVE_REJECT_SENSOR_INVALID);
    dg_arm(LINK_ARM_DEGRADE); /* a DEGRADE arming cuts the lift */
    CHECK(d.lift_cut);
    CHECK(out.drvoff[DRIVE_CH_H] && out.duty[DRIVE_CH_H] == 0.0f);
    ticks(500);
    CHECK(!d.lift.valid); /* for the rest of the boot */
    /* a loss while armed (not DEGRADE) faults and latches */
    mt_boot(2048, 1);
    arm_and_zero();
    in.abs_fresh[1] = false;
    ticks(4);
    in.abs_fresh[1] = true;
    CHECK_EQ_U(d.mode, DRIVE_MODE_FAULT);
    CHECK(d.fault_flags & DRIVE_FAULT_LIFT_SENSOR_INVALID);
    ticks(10);
    CHECK(!d.lift.valid);
}

static void lift_non_power_reset_has_no_origin(void)
{
    const uint8_t causes[] = {DRIVE_RESET_PIN, DRIVE_RESET_IWDG, DRIVE_RESET_SOFTWARE, DRIVE_RESET_OTHER};
    for (unsigned i = 0; i < sizeof causes; i++) {
        mt_boot_with(2048, 1, causes[i]);
        mt_move(500);
        CHECK(lift_turns_count_valid(&d.lturns));
        CHECK(!d.lift.valid);
        link_state s;
        drive_fill_state(&d, &s);
        CHECK(isnan(s.lift_m));
        send(arm_msg(1, d.boot_id, echo_now()));
        CHECK_EQ_U(d.reject_reason, DRIVE_REJECT_SENSOR_INVALID);
    }
}

static void lift_range_margin(void)
{
    mt_boot(2048, 1);
    mt_move(mt_cnt_of(0.254));
    CHECK(d.lift.valid && !d.lift.out_of_range);
    mt_move(mt_cnt_of(0.256));
    CHECK(d.lift.valid && d.lift.out_of_range);
    mt_move(mt_cnt_of(-0.014));
    CHECK(!d.lift.out_of_range);
    mt_move(mt_cnt_of(-0.016));
    CHECK(d.lift.out_of_range);
    mt_move(mt_cnt_of(0.1));
    arm_and_zero();
    send(lift_msg(10, 0.29f)); /* inside the abs_axis range (0.3), outside lift_axis: clipped to max_m */
    CHECK_NEAR(d.lift_target, 0.25, 1e-6);
    CHECK(d.limited);
    send(lift_msg(11, -0.05f));
    CHECK_NEAR(d.lift_target, -0.01, 1e-6);
}

static void lift_axis_config_validity(void)
{
    reset_world(0);
    drive_config good = cfg;
    CHECK(drive_init(&d, &good, &in, BOOT_ID, DRIVE_RESET_POWER));
    const float bad_cpm[] = {0.0f, -1.0f, NAN, INFINITY};
    for (unsigned i = 0; i < 4; i++) {
        cfg = good;
        cfg.lift_axis.counts_per_m = bad_cpm[i];
        CHECK(!drive_init(&d, &cfg, &in, BOOT_ID, DRIVE_RESET_POWER));
    }
    const int8_t bad_sign[] = {0, 2, -2};
    for (unsigned i = 0; i < 3; i++) {
        cfg = good;
        cfg.lift_axis.count_sign = bad_sign[i];
        CHECK(!drive_init(&d, &cfg, &in, BOOT_ID, DRIVE_RESET_POWER));
    }
    cfg = good;
    cfg.lift_axis.min_m = 0.25f; /* min >= max */
    CHECK(!drive_init(&d, &cfg, &in, BOOT_ID, DRIVE_RESET_POWER));
    cfg = good;
    cfg.lift_axis.min_m = 0.02f; /* 0 m (the power-on origin) outside the range (Codex L2a impl r4 P2-1) */
    CHECK(!drive_init(&d, &cfg, &in, BOOT_ID, DRIVE_RESET_POWER));
    cfg = good;
    cfg.lift_axis.min_m = -0.30f;
    cfg.lift_axis.max_m = -0.01f;
    CHECK(!drive_init(&d, &cfg, &in, BOOT_ID, DRIVE_RESET_POWER));
    cfg = good;
    cfg.lift_axis.min_m = 0.0f; /* the floor itself is the lower end: allowed */
    CHECK(drive_init(&d, &cfg, &in, BOOT_ID, DRIVE_RESET_POWER));
    cfg = good;
    cfg.lift_axis.max_m = NAN;
    CHECK(!drive_init(&d, &cfg, &in, BOOT_ID, DRIVE_RESET_POWER));
    cfg = good;
    cfg.lift_axis.counts_per_m = 5e9f; /* 0.25 m reaches 2^30 counts */
    CHECK(!drive_init(&d, &cfg, &in, BOOT_ID, DRIVE_RESET_POWER));
    cfg = good;
    cfg.lift_axis = (lift_axis_config){0}; /* off */
    CHECK(drive_init(&d, &cfg, &in, BOOT_ID, DRIVE_RESET_POWER));
    cfg.lift_axis.max_m = 0.25f; /* half a lift_axis: neither off nor valid */
    CHECK(!drive_init(&d, &cfg, &in, BOOT_ID, DRIVE_RESET_POWER));
    cfg = good;
}

/* an all-zero lift_axis: the abs_axis lift as an image without the multi-turn lift has it (the host model's
   default, the bench) */
static void lift_axis_off_keeps_the_abs_lift(void)
{
    reset_world(0);
    cfg.lift_axis = (lift_axis_config){0};
    set_lift(0.1);
    CHECK(drive_init(&d, &cfg, &in, BOOT_ID, DRIVE_RESET_IWDG)); /* no power-on origin needed */
    for (int i = 0; i < 200 && d.mode == DRIVE_MODE_BOOT; i++) {
        tick();
    }
    CHECK(d.lift.valid);
    CHECK_NEAR(d.lift.position, 0.1, 1e-3);
    arm_and_zero();
    send(lift_msg(10, 0.29f)); /* the abs_axis range (0.3) */
    CHECK_NEAR(d.lift_target, 0.29, 1e-6);
}

int main(void)
{
    lift_axis_off_keeps_the_abs_lift();
    lift_m_follows_the_multiturn_count();
    lift_pi_drives_across_a_wrap();
    lift_zero_keeps_the_gap_rule();
    lift_margin_holds_without_pushing_out();
    lift_loss_invalidates_until_power_reset();
    lift_non_power_reset_has_no_origin();
    lift_range_margin();
    lift_axis_config_validity();
    return FW_TEST_RESULT();
}
