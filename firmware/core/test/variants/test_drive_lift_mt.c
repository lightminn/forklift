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
    /* armed: a stuck read cuts the lift (plan 2026-12-11-fw-minimal-stops row 11), the arming goes on */
    mt_boot(100, 1);
    mt_move(-90);
    arm_and_zero();
    in.abs_frame[1] = kth_raw(0);
    for (int i = 0; i < 10; i++) {
        link_msg m = drive_msg((uint16_t)(10 + i), 0, 0, 0, 150, echo_now());
        send(m);
    }
    CHECK_EQ_U(d.mode, DRIVE_MODE_ARMED);
    CHECK(d.lift_cut && out.drvoff[DRIVE_CH_H] && out.duty[DRIVE_CH_H] == 0.0f);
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
    CHECK_EQ_U(d.reject_reason, DRIVE_REJECT_NONE); /* a plain arming cuts the lift too (row 17) */
    CHECK(d.lift_cut);
    send(simple(LINK_DISARM, 2));
    dg_arm(LINK_ARM_DEGRADE); /* and a DEGRADE one */
    CHECK(d.lift_cut);
    CHECK(out.drvoff[DRIVE_CH_H] && out.duty[DRIVE_CH_H] == 0.0f);
    ticks(500);
    CHECK(!d.lift.valid); /* for the rest of the boot */
    /* a loss while armed (not DEGRADE) cuts the lift for the arming, no FAULT (row 11) */
    mt_boot(2048, 1);
    arm_and_zero();
    in.abs_fresh[1] = false;
    ticks(4);
    in.abs_fresh[1] = true;
    CHECK_EQ_U(d.mode, DRIVE_MODE_ARMED);
    CHECK(d.lift_cut && (d.fault_flags & DRIVE_FAULT_LIFT_SENSOR_INVALID));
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
        CHECK_EQ_U(d.reject_reason, DRIVE_REJECT_NONE); /* armed with the lift cut (row 17) */
        CHECK(d.lift_cut);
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

/* ---- L2a-2: DEGRADE L1 open-loop lowering (plan 3) ---- */

#define LOWER LINK_DRIVE_FLAG_LIFT_LOWER

/* a boot whose lift position is lost (a gap loss), armed in DEGRADE: the lift is cut */
static void lower_world(int dsign)
{
    mt_dsign = dsign;
    mt_boot(2048, 1);
    mt_dsign = 1;
    mt_move(3000);
    in.abs_fresh[1] = false; /* longer than the gap: a loss, the position invalid for the boot */
    ticks(4);
    in.abs_fresh[1] = true;
    ticks(5); /* the count is back on its phase */
    CHECK(!d.lift.valid && lift_turns_count_valid(&d.lturns));
    dg_arm(LINK_ARM_DEGRADE);
    CHECK(d.lift_cut);
}

static link_msg lower_msg(uint16_t seq, uint8_t flags)
{
    link_msg m = drive_msg(seq, 0, 0, 0, 150, echo_now());
    m.u.drive.flags = flags;
    return m;
}

/* n ticks with a fresh DRIVE every 20 carrying flags; the forks move down by the applied duty (1 m/s per unit) */
static void lower_run(int n, uint8_t flags, uint16_t *seq, bool plant)
{
    for (int i = 0; i < n; i++) {
        if (i % 20 == 0) {
            send(lower_msg((*seq)++, flags));
        } else {
            tick();
        }
        if (plant) {
            mt_acc += (double)(out.duty[DRIVE_CH_H] * (float)cfg.duty_sign[DRIVE_CH_H]) * MT_CPM * 0.001;
            mt_set((int64_t)llround(mt_acc));
        }
    }
}

static bool h_lowering(void)
{
    float want = -cfg.lift_lower.duty * (float)cfg.duty_sign[DRIVE_CH_H];
    return !out.drvoff[DRIVE_CH_H] && fabsf(out.duty[DRIVE_CH_H] - want) < 1e-6f;
}

static bool h_off(void)
{
    return out.drvoff[DRIVE_CH_H] && out.duty[DRIVE_CH_H] == 0.0f;
}

static void lift_lower_is_refused_outside_a_cut_degrade_lift(void)
{
    /* armed normally with a valid lift */
    mt_boot(2048, 1);
    arm_and_zero();
    send(lower_msg(10, LOWER));
    CHECK_EQ_U(d.reject_reason, DRIVE_REJECT_BAD_VALUE);
    /* DEGRADE with a valid lift: not cut */
    mt_boot(2048, 1);
    dg_arm(LINK_ARM_DEGRADE);
    CHECK(!d.lift_cut);
    send(lower_msg(dg_seq++, LOWER));
    CHECK_EQ_U(d.reject_reason, DRIVE_REJECT_BAD_VALUE);
    /* DEGRADE with the lift switched off by the operator: cut, but not by the sensor */
    mt_boot(2048, 1);
    dg_arm(LINK_ARM_DEGRADE | LINK_ARM_LIFT_OFF);
    CHECK(d.lift_cut);
    send(lower_msg(dg_seq++, LOWER));
    CHECK_EQ_U(d.reject_reason, DRIVE_REJECT_BAD_VALUE);
    /* a cut lift, but the bit with lift_hold */
    lower_world(1);
    send(lower_msg(dg_seq++, LOWER | LINK_DRIVE_FLAG_LIFT_HOLD));
    CHECK_EQ_U(d.reject_reason, DRIVE_REJECT_BAD_VALUE);
    /* an undefined bit */
    send(lower_msg(dg_seq++, 0x08u));
    CHECK_EQ_U(d.reject_reason, DRIVE_REJECT_BAD_VALUE);
    send(lower_msg(dg_seq++, LOWER));
    CHECK_EQ_U(d.reject_reason, DRIVE_REJECT_NONE);
    /* the multi-turn lift off (an all-zero lift_axis, the host model's default): no lowering */
    reset_world(0);
    cfg.lift_axis = (lift_axis_config){0};
    set_lift(0.1);
    CHECK(drive_init(&d, &cfg, &in, BOOT_ID, DRIVE_RESET_POWER));
    for (int i = 0; i < 200 && d.mode == DRIVE_MODE_BOOT; i++) {
        tick();
    }
    dg_arm(LINK_ARM_DEGRADE | LINK_ARM_LIFT_OFF);
    send(lower_msg(dg_seq++, LOWER));
    CHECK_EQ_U(d.reject_reason, DRIVE_REJECT_BAD_VALUE);
}

/* plan 2026-12-11-fw-minimal-stops row 23 (row 11's lift): a plain arming with its lift cut by the sensor lowers on L1
   as a DEGRADE one does -- the open-loop press, only while held */
static void lift_lowers_in_a_plain_arming(void)
{
    mt_boot(2048, 1);
    mt_move(3000);
    in.abs_fresh[1] = false;
    ticks(4);
    in.abs_fresh[1] = true;
    ticks(5);
    CHECK(!d.lift.valid);
    dg_seq = 100;
    send(arm_msg(dg_seq++, d.boot_id, echo_now()));
    CHECK_EQ_U(d.reject_reason, DRIVE_REJECT_NONE);
    CHECK(!d.degrade && d.lift_cut);
    send(drive_msg(dg_seq++, 0, 0, 0, 150, echo_now()));
    uint16_t seq = dg_seq;
    send(lower_msg(seq++, LOWER));
    CHECK_EQ_U(d.reject_reason, DRIVE_REJECT_NONE);
    CHECK(h_lowering());
    lower_run(40, LOWER, &seq, false);
    CHECK(h_lowering());
    send(lower_msg(seq++, 0)); /* released */
    CHECK(h_off());
    CHECK_EQ_U(d.mode, DRIVE_MODE_ARMED);
}

static void lift_lowers_only_while_pressed(void)
{
    for (int dsign = 1; dsign >= -1; dsign -= 2) {
        lower_world(dsign);
        CHECK(h_off());
        uint16_t seq = dg_seq;
        send(lower_msg(seq++, LOWER));
        CHECK_EQ_U(d.reject_reason, DRIVE_REJECT_NONE);
        CHECK(h_lowering()); /* the board's output: logical down x duty_sign */
        lower_run(200, LOWER, &seq, true);
        CHECK(h_lowering());
        CHECK(mt_cnt < 3000 - 500); /* the forks went down */
        send(lower_msg(seq++, 0)); /* released: H 0 in that tick */
        CHECK(h_off());
        lower_run(100, 0, &seq, false);
        CHECK(h_off());
        lower_run(100, LOWER, &seq, true); /* pressed again */
        CHECK(h_lowering());
        /* no fresh DRIVE: the command deadline ends the lowering (STOPPING) */
        ticks(160);
        CHECK(h_off());
        CHECK(d.mode != DRIVE_MODE_ARMED);
        dg_seq = seq;
    }
}

static void lift_lower_press_is_capped(void)
{
    lower_world(1);
    uint16_t seq = dg_seq;
    lower_run((int)cfg.lift_lower.press_max_ms - 20, LOWER, &seq, true);
    CHECK(h_lowering());
    lower_run(40, LOWER, &seq, true);
    CHECK(h_off()); /* the press's cap */
    lower_run(500, LOWER, &seq, true);
    CHECK(h_off()); /* held on: still off */
    lower_run(20, 0, &seq, false); /* released */
    lower_run(40, LOWER, &seq, true);
    CHECK(h_lowering()); /* a new press */
}

static void lift_lower_stops_on_the_bottom_current(void)
{
    lower_world(1);
    uint16_t seq = dg_seq;
    lower_run(100, LOWER, &seq, true);
    in.adc_raw[DRIVE_CH_H] = adc_for(0.25); /* under the bottom current */
    lower_run(200, LOWER, &seq, true);
    CHECK(h_lowering());
    in.adc_raw[DRIVE_CH_H] = adc_for(0.35); /* the forks on the stop */
    lower_run((int)cfg.lift_lower.bottom_ms - 5, LOWER, &seq, true);
    CHECK(h_lowering()); /* not yet for the hold time */
    lower_run(10, LOWER, &seq, true);
    CHECK(h_off());
    in.adc_raw[DRIVE_CH_H] = 0;
    lower_run(100, LOWER, &seq, true);
    CHECK(h_off()); /* until released */
    CHECK_EQ_U(d.mode, DRIVE_MODE_ARMED); /* a stop of this press, not a fault */
}

static void lift_lower_stops_when_the_count_stands(void)
{
    lower_world(1);
    uint16_t seq = dg_seq;
    /* the forks move: no count stop over a second */
    lower_run(1000, LOWER, &seq, true);
    CHECK(h_lowering());
    lower_run(20, 0, &seq, false);
    /* a new press on the stop: the count stands; nothing before stall_after_ms, then a window of stall_window_ms */
    lower_run((int)(cfg.lift_lower.stall_after_ms + cfg.lift_lower.stall_window_ms) - 20, LOWER, &seq, false);
    CHECK(h_lowering());
    lower_run(40, LOWER, &seq, false);
    CHECK(h_off());
    /* the count stands but is not valid (no frame: lost): only the current and the cap stop it */
    lower_world(1);
    seq = dg_seq;
    in.abs_fresh[1] = false;
    ticks(4);
    CHECK(!lift_turns_count_valid(&d.lturns));
    lower_run(1000, LOWER, &seq, false);
    CHECK(h_lowering());
    in.abs_fresh[1] = true;
}

static void lift_lower_refuses_wheel_targets(void)
{
    lower_world(1);
    uint16_t seq = dg_seq;
    link_msg m = lower_msg(seq++, LOWER);
    m.u.drive.left_wheel_rad_s = 2.0f; /* a wheel target with the lowering bit: a bad value, nothing lowers */
    send(m);
    CHECK_EQ_U(d.reject_reason, DRIVE_REJECT_BAD_VALUE);
    ticks(5);
    CHECK(h_off());
    m = lower_msg(seq++, LOWER);
    m.u.drive.right_wheel_rad_s = -0.5f;
    send(m);
    CHECK_EQ_U(d.reject_reason, DRIVE_REJECT_BAD_VALUE);
    lower_run(40, LOWER, &seq, true); /* both at 0: it lowers */
    CHECK(h_lowering());
    CHECK(out.duty[DRIVE_CH_L] == 0.0f && out.duty[DRIVE_CH_R] == 0.0f);
}

static void lift_lower_starts_with_the_wheels_at_zero(void)
{
    /* driving in DEGRADE (open loop, a slow slew), then L1 with zero targets: the press starts once the wheels' ramp is
       down, its time with it -- H never runs beside a wheel (Codex L2a-2 r2 P1-1; a truck still rolling is the host's
       stand check) */
    lower_world(1);
    cfg.wheel_duty_slew_per_s = cfg.wheel_duty_fall_per_s = 5.0f; /* 0.005 per 1 ms cycle */
    uint16_t seq = dg_seq;
    for (int i = 0; i < 200; i++) {
        if (i % 20 == 0) {
            send(drive_msg(seq++, 3.0f, 3.0f, 0, 150, echo_now()));
        } else {
            tick();
        }
    }
    CHECK(d.wheel_duty[0] > 0.0f && d.wheel_duty[1] > 0.0f);
    send(lower_msg(seq++, LOWER));
    CHECK_EQ_U(d.reject_reason, DRIVE_REJECT_NONE);
    int waited = 0;
    while (!h_lowering() && waited < 100) {
        CHECK(d.lower_on == 0);
        tick();
        waited++;
    }
    CHECK(waited > 5 && waited < 100 && d.lower_since_us == d.time_us);
    CHECK(out.duty[DRIVE_CH_L] == 0.0f && out.duty[DRIVE_CH_R] == 0.0f);
    dg_seq = seq;
}

static void lift_lower_never_below_the_bottom(void)
{
    /* a valid count past the 5 mm margin below travel_m: out of range, not cut since plan 2026-12-11-fw-minimal-stops
       row 12 -- it holds and is never pushed further down; L1 is a valid lift's bad value as ever */
    mt_boot(2048, 1);
    mt_move(mt_cnt_of(-0.016));
    CHECK(d.lift.valid && d.lift.out_of_range);
    dg_arm(LINK_ARM_DEGRADE);
    CHECK(!d.lift_cut);
    uint16_t seq = dg_seq;
    send(lower_msg(seq++, LOWER));
    CHECK_EQ_U(d.reject_reason, DRIVE_REJECT_BAD_VALUE);
    lower_run(200, 0, &seq, true);
    CHECK(out.duty[DRIVE_CH_H] * (float)cfg.duty_sign[DRIVE_CH_H] >= 0.0f); /* never down */
    CHECK(d.lift.position >= -0.0161f); /* moved inward at most, never further down */
    CHECK_EQ_U(d.mode, DRIVE_MODE_ARMED);
}

static void lift_lower_config_validity(void)
{
    reset_world(0);
    drive_config good = cfg;
    CHECK(drive_init(&d, &good, &in, BOOT_ID, DRIVE_RESET_POWER));
    cfg = good;
    cfg.lift_lower.duty = 0.0f;
    CHECK(!drive_init(&d, &cfg, &in, BOOT_ID, DRIVE_RESET_POWER));
    cfg = good;
    cfg.lift_lower.duty = cfg.lift_lower.duty_max * 1.01f; /* over the press's own cap */
    CHECK(!drive_init(&d, &cfg, &in, BOOT_ID, DRIVE_RESET_POWER));
    cfg = good;
    cfg.lift_lower.duty = NAN;
    CHECK(!drive_init(&d, &cfg, &in, BOOT_ID, DRIVE_RESET_POWER));
    cfg = good;
    cfg.lift_lower.press_max_ms = 0u;
    CHECK(!drive_init(&d, &cfg, &in, BOOT_ID, DRIVE_RESET_POWER));
    cfg = good;
    cfg.lift_lower.press_max_ms = 10001u;
    CHECK(!drive_init(&d, &cfg, &in, BOOT_ID, DRIVE_RESET_POWER));
    cfg = good;
    cfg.lift_lower.bottom_a = 0.0f;
    CHECK(!drive_init(&d, &cfg, &in, BOOT_ID, DRIVE_RESET_POWER));
    cfg = good;
    cfg.lift_lower.bottom_ms = 0u;
    CHECK(!drive_init(&d, &cfg, &in, BOOT_ID, DRIVE_RESET_POWER));
    cfg = good;
    cfg.lift_lower.stall_window_ms = 0u;
    CHECK(!drive_init(&d, &cfg, &in, BOOT_ID, DRIVE_RESET_POWER));
    cfg = good;
    cfg.lift_axis = (lift_axis_config){0}; /* off: lift_lower is not read */
    cfg.lift_lower = (lift_lower_config){0};
    CHECK(drive_init(&d, &cfg, &in, BOOT_ID, DRIVE_RESET_POWER));
    cfg = good;
    cfg.lift_lower.raise_duty = cfg.lift_lower.duty_max * 1.01f;
    CHECK(!drive_init(&d, &cfg, &in, BOOT_ID, DRIVE_RESET_POWER));
    cfg = good;
    cfg.lift_lower.sign = 0;
    CHECK(!drive_init(&d, &cfg, &in, BOOT_ID, DRIVE_RESET_POWER));
    cfg = good;
}

/* lift by drive time (plan 2026-12-17 2): the raising press, on the multi-turn image */
static void lift_raises_like_it_lowers_but_for_the_current(void)
{
    for (int dsign = 1; dsign >= -1; dsign -= 2) {
        lower_world(dsign);
        uint16_t seq = dg_seq;
        int64_t from = mt_cnt;
        in.adc_raw[DRIVE_CH_H] = adc_for(0.8); /* a loaded raise: over the bottom current, no stop */
        lower_run(1000, LINK_DRIVE_FLAG_LIFT_RAISE, &seq, true);
        CHECK_EQ_U(d.reject_reason, DRIVE_REJECT_NONE);
        CHECK(!out.drvoff[DRIVE_CH_H]);
        CHECK_NEAR(out.duty[DRIVE_CH_H], cfg.lift_lower.raise_duty * (float)cfg.duty_sign[DRIVE_CH_H], 1e-6);
        CHECK(mt_cnt > from + 500);
        in.adc_raw[DRIVE_CH_H] = 0;
        send(lower_msg(seq++, 0));
        CHECK(h_off());
        dg_seq = seq;
    }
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
    lift_lower_is_refused_outside_a_cut_degrade_lift();
    lift_lowers_in_a_plain_arming();
    lift_lowers_only_while_pressed();
    lift_lower_press_is_capped();
    lift_lower_stops_on_the_bottom_current();
    lift_lower_stops_when_the_count_stands();
    lift_lower_refuses_wheel_targets();
    lift_lower_never_below_the_bottom();
    lift_lower_starts_with_the_wheels_at_zero();
    lift_lower_config_validity();
    lift_raises_like_it_lowers_but_for_the_current();
    return FW_TEST_RESULT();
}
