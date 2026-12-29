/* The shared plant model (board design 9), on the host. */
#include <math.h>
#include <string.h>

#include "fw/drv8244.h"
#include "fw_test.h"
#include "plant.h"

static drive_config config(void)
{
    drive_config c;
    memset(&c, 0, sizeof c);
    c.max_wheel_rad_s = 10.0f;
    c.wheel[0].counts_per_rev = 4096;
    c.wheel[1].counts_per_rev = 8192;
    c.steer = (abs_axis_config){.crc = KTH_CRC_G704_BYTES,
                                .zero_offset_rad = 3.14159265f,
                                .sign = 1,
                                .sensor_per_joint = 1.0f,
                                .min_joint = -0.6f,
                                .max_joint = 0.6f,
                                .invalid_limit = 3};
    c.lift = (abs_axis_config){.crc = KTH_CRC_G704_BYTES,
                               .zero_offset_rad = 3.14159265f,
                               .sign = -1,
                               .sensor_per_joint = 10.0f,
                               .min_joint = 0.02f,
                               .max_joint = 0.25f,
                               .invalid_limit = 3};
    return c;
}

/* A frame the plant makes decodes to the joint it was made from, under the board's axis
   configurations (zero offset and sign included). */
static void kth_round_trip(void)
{
    drive_config c = config();
    const double joints[] = {-0.5, -0.1, 0.0, 0.3, 0.55};
    for (unsigned i = 0; i < sizeof joints / sizeof joints[0]; i++) {
        abs_axis a;
        abs_axis_init(&a);
        abs_axis_update(&a, &c.steer, plant_kth_frame(joints[i], &c.steer), true);
        CHECK(a.valid && !a.out_of_range);
        CHECK(fabs((double)a.position - joints[i]) < 2e-3); /* 12-bit sensor step */
    }
    abs_axis a;
    abs_axis_init(&a);
    abs_axis_update(&a, &c.lift, plant_kth_frame(0.1, &c.lift), true);
    CHECK(a.valid && fabs((double)a.position - 0.1) < 2e-4);
}

/* Lift starts at zero held inside its range: the core sees a valid in-range axis at boot. */
static void starts_in_range(void)
{
    drive_config c = config();
    plant p;
    plant_init(&p, &c);
    CHECK(fabs(p.lift_m - (0.02 + 0.0023)) < 1e-6 && p.steer_rad == 0.0);
    drive_inputs in;
    memset(&in, 0, sizeof in);
    plant_inputs(&p, &in);
    abs_axis a;
    abs_axis_init(&a);
    abs_axis_update(&a, &c.lift, in.abs_frame[1], in.abs_fresh[1]);
    CHECK(a.valid && !a.out_of_range);
    for (int ch = 0; ch < DRIVE_CH_COUNT; ch++) {
        CHECK(in.nfault_low[ch]); /* latched until CLR_FLT */
    }
}

static void wheels_follow_duty(void)
{
    drive_config c = config();
    plant p;
    plant_init(&p, &c);
    drive_outputs out;
    memset(&out, 0, sizeof out);
    out.duty[0] = 0.5f;
    out.duty[1] = 0.5f;
    out.drvoff[1] = true; /* off: no drive */
    for (int i = 0; i < 1000; i++) {
        plant_step(&p, &out, 1e-3);
    }
    double want = 10.0 * 1.25 * 0.5;
    CHECK(fabs(p.wheel_rad_s[0] - want) < 0.01 * want);
    CHECK(p.wheel_rad_s[1] == 0.0);
    /* counts = integral of speed: about (1 s - tau) x speed x cpr / 2pi */
    double counts = (1.0 - PLANT_WHEEL_TAU_S) * want * 4096.0 / (2.0 * 3.14159265358979);
    CHECK(fabs(p.wheel_counts[0] - counts) < 0.02 * counts);
    drive_inputs in;
    memset(&in, 0, sizeof in);
    p.enc_flip = 0;
    plant_inputs(&p, &in);
    CHECK_EQ_U(in.wheel_hw[0], (uint16_t)(int64_t)llround(-p.wheel_counts[0]));
}

static void steer_and_lift_integrate(void)
{
    drive_config c = config();
    plant p;
    plant_init(&p, &c);
    drive_outputs out;
    memset(&out, 0, sizeof out);
    out.duty[DRIVE_CH_M] = 0.2f;
    out.duty[DRIVE_CH_H] = 0.5f;
    for (int i = 0; i < 500; i++) {
        plant_step(&p, &out, 1e-3);
    }
    CHECK(fabs(p.steer_rad - 0.2 * PLANT_STEER_RAD_S_PER_DUTY * 0.5) < 1e-6);
    CHECK(fabs(p.lift_m - (0.0223 + 0.5 * PLANT_LIFT_M_S_PER_DUTY * 0.5)) < 1e-6);
}

/* Dry friction in the drive wheels: each stands until its own duty, then runs on what the drag leaves, and stands again. */
static void wheel_friction_holds_a_standing_wheel(void)
{
    drive_config c = config();
    plant p;
    plant_init(&p, &c);
    p.wheel_break[0] = 0.06;
    p.wheel_break[1] = 0.10;
    p.wheel_drag = 0.03;
    drive_outputs out;
    memset(&out, 0, sizeof out);
    const struct {
        float duty;
        double left, right;
    } cases[] = {{0.05f, 0.0, 0.0}, {0.08f, 0.05, 0.0}, {0.12f, 0.09, 0.09}, {0.05f, 0.02, 0.02},
                 {0.02f, 0.0, 0.0}, {0.05f, 0.0, 0.0},  {-0.08f, -0.05, 0.0}};
    for (size_t k = 0; k < sizeof cases / sizeof cases[0]; k++) {
        out.duty[0] = out.duty[1] = cases[k].duty;
        for (int i = 0; i < 1000; i++) {
            plant_step(&p, &out, 1e-3);
        }
        CHECK(fabs(p.wheel_rad_s[0] - p.wheel_full_rad_s * cases[k].left) < 1e-3);
        CHECK(fabs(p.wheel_rad_s[1] - p.wheel_full_rad_s * cases[k].right) < 1e-3);
    }
}

/* The truck's wheels stop dead from a slow roll with duty left under their break (2026-12-23 record): a wheel slower than
   wheel_stands_rad_s stands, one over it rolls on, and duty over the break starts it all the same. */
static void a_slow_wheel_stands_with_duty_left(void)
{
    drive_config c = config();
    plant p;
    plant_init(&p, &c);
    CHECK(p.wheel_stands_rad_s == PLANT_WHEEL_STANDS_RAD_S);
    p.wheel_break[0] = p.wheel_break[1] = 0.06;
    p.wheel_drag = 0.03;
    p.wheel_stands_rad_s = p.wheel_full_rad_s * 0.015;
    drive_outputs out;
    memset(&out, 0, sizeof out);
    const struct {
        float duty;
        double speed;
    } cases[] = {{0.07f, 0.04}, {0.05f, 0.02}, {0.04f, 0.0}, {0.05f, 0.0}, {0.07f, 0.04}};
    for (size_t k = 0; k < sizeof cases / sizeof cases[0]; k++) {
        out.duty[0] = out.duty[1] = cases[k].duty;
        for (int i = 0; i < 1000; i++) {
            plant_step(&p, &out, 1e-3);
        }
        CHECK(fabs(p.wheel_rad_s[0] - p.wheel_full_rad_s * cases[k].speed) < 1e-3);
    }
}

/* Beside a link the encoders follow the wheel angle's path, but a wheel its friction holds counts nothing: the start of
   one wheel must not read as both (the 100 ms start check reads each encoder; Codex 2026-12-23). */
static void a_held_wheel_counts_nothing_beside_a_link(void)
{
    drive_config c = config();
    plant p;
    plant_init(&p, &c);
    p.wheel_break[0] = 0.06;
    p.wheel_break[1] = 0.09;
    p.wheel_drag = 0.03;
    p.link_n[0] = p.link_n[1] = 2;
    for (int b = 0; b < 2; b++) {
        p.link_q[b][0] = -1.0;
        p.link_q[b][1] = 1.0;
        p.link_w[b][0] = -0.5;
        p.link_w[b][1] = 0.5;
    }
    p.link_track_m = 0.5;
    p.link_wheelbase_m = 0.66;
    drive_outputs out;
    memset(&out, 0, sizeof out);
    out.duty[0] = out.duty[1] = 0.07f;
    double at[2] = {p.wheel_counts[0], p.wheel_counts[1]};
    for (int i = 0; i < 200; i++) {
        plant_step(&p, &out, 1e-3);
    }
    CHECK(p.wheel_counts[1] == at[1]);
    CHECK(p.wheel_counts[0] > at[0]);
    out.duty[0] = out.duty[1] = 0.12f; /* both turn: the path's split again */
    for (int i = 0; i < 2000; i++) {
        plant_step(&p, &out, 1e-3);
    }
    double before[2] = {p.wheel_counts[0], p.wheel_counts[1]};
    plant_step(&p, &out, 1e-3);
    double split = tan(p.steer_wheel_rad) / p.link_wheelbase_m * p.link_track_m / 2.0;
    double left = (p.wheel_counts[0] - before[0]) / 4096.0, right = (p.wheel_counts[1] - before[1]) / 8192.0; /* turns */
    CHECK(right > 0.0 && fabs(left * (1.0 + split) - right * (1.0 - split)) < 1e-10);
}

/* Dry friction in the steering drive: duty inside it moves nothing, each way its own, less of it while rolling. */
static void steer_friction_holds_the_motor(void)
{
    drive_config c = config();
    plant p;
    plant_init(&p, &c);
    p.steer_fric[0] = 0.4;
    p.steer_fric[1] = 0.2;
    p.steer_fric_roll = 0.25;
    drive_outputs out;
    memset(&out, 0, sizeof out);
    const struct {
        float duty;
        double roll_rad_s, rate;
    } cases[] = {{0.39f, 0.0, 0.0}, {-0.19f, 0.0, 0.0}, {0.5f, 0.0, 0.1},  {-0.5f, 0.0, -0.3},
                 {0.0f, 0.0, 0.0},  {0.5f, 1.0, 0.4},   {0.09f, 1.0, 0.0}, {-0.5f, 1.0, -0.45}};
    for (size_t k = 0; k < sizeof cases / sizeof cases[0]; k++) {
        double q0 = p.steer_rad;
        p.wheel_rad_s[0] = p.wheel_rad_s[1] = cases[k].roll_rad_s;
        out.duty[DRIVE_CH_M] = cases[k].duty;
        plant_step(&p, &out, 1e-3);
        CHECK(fabs(p.steer_rad - q0 - cases[k].rate * PLANT_STEER_RAD_S_PER_DUTY * 1e-3) < 1e-9);
    }
}

/* On the floor the wheels turn and stand as one, whichever has the more friction. */
static void wheels_together_start_together(void)
{
    drive_config c = config();
    c.duty_sign[0] = c.duty_sign[1] = 1;
    plant p;
    plant_init(&p, &c);
    p.wheel_load = p.wheel_together = true;
    p.wheel_run[0] = 0.05;
    p.wheel_run[1] = 0.01;
    drive_outputs out;
    memset(&out, 0, sizeof out);
    out.duty[0] = out.duty[1] = 0.031f; /* over the right one's alone, not over both */
    for (int k = 0; k < 500; k++) {
        plant_step(&p, &out, 1e-3);
    }
    CHECK(p.wheel_rad_s[0] == 0.0 && p.wheel_rad_s[1] == 0.0);
    out.duty[0] = out.duty[1] = 0.06f;
    for (int k = 0; k < 1000; k++) {
        plant_step(&p, &out, 1e-3);
        CHECK(p.wheel_rad_s[0] == p.wheel_rad_s[1]);
    }
    CHECK(fabs(p.wheel_rad_s[0] - 0.03 / PLANT_WHEEL_BACK_DUTY) < 1e-3);
}

/* So too under dry friction: beside a link the counts then turn as the truck does, from the first tick to the last. */
static void wheels_together_under_dry_friction(void)
{
    drive_config c = config();
    c.duty_sign[0] = 1;
    c.duty_sign[1] = -1; /* wired the other way round */
    plant p;
    plant_init(&p, &c);
    p.wheel_break[0] = 0.06;
    p.wheel_break[1] = 0.09;
    p.wheel_drag = 0.03;
    p.wheel_stands_rad_s = 0.15;
    p.wheel_together = true;
    drive_outputs out;
    memset(&out, 0, sizeof out);
    out.duty[0] = 0.07f; /* over the left one's alone, not over both */
    out.duty[1] = -0.07f;
    for (int k = 0; k < 500; k++) {
        plant_step(&p, &out, 1e-3);
    }
    CHECK(p.wheel_rad_s[0] == 0.0 && p.wheel_rad_s[1] == 0.0 && p.wheel_counts[0] == 0.0);
    CHECK(fabs(p.wheel_amps[0] - 0.07 * PLANT_WHEEL_A_PER_DUTY) < 1e-3 && p.wheel_amps[1] == p.wheel_amps[0]); /* held up */
    for (int way = 1; way >= -1; way -= 2) {
        for (int k = 0; k < 2000; k++) { /* on, then let go: they stand in the same tick */
            out.duty[0] = k < 1000 ? 0.10f * (float)way : 0.0f;
            out.duty[1] = -out.duty[0];
            plant_step(&p, &out, 1e-3);
            CHECK(p.wheel_rad_s[0] == p.wheel_rad_s[1]);
            CHECK(k != 999 || p.wheel_rad_s[0] * way > 0.5);
            CHECK(k != 999 || fabs(p.wheel_amps[0] - 0.03 * PLANT_WHEEL_A_PER_DUTY) < 1e-3); /* the friction's, turning */
        }
        CHECK(p.wheel_rad_s[0] == 0.0);
        CHECK(fabs(p.wheel_counts[0] / p.counts_per_rev[0] - p.wheel_counts[1] / p.counts_per_rev[1]) < 1e-9);
    }
}

/* With some give the wheel pushed the harder counts on past the other, and none of it while they stand: two controllers
   asked for speeds the bend is not exactly then settle a little apart instead of winding up against each other. */
static void wheels_together_with_some_give(void)
{
    for (int give = 0; give < 2; give++) {
        drive_config c = config();
        c.duty_sign[0] = c.duty_sign[1] = 1;
        plant p;
        plant_init(&p, &c);
        p.wheel_break[0] = p.wheel_break[1] = 0.06;
        p.wheel_drag = 0.03;
        p.wheel_stands_rad_s = 0.15;
        p.wheel_together = true;
        p.wheel_give = give ? 0.5 : 0.0;
        drive_outputs out;
        memset(&out, 0, sizeof out);
        out.duty[0] = 0.04f; /* apart, and together under what they stand at */
        out.duty[1] = 0.06f;
        for (int k = 0; k < 500; k++) {
            plant_step(&p, &out, 1e-3);
        }
        CHECK(p.wheel_counts[0] == 0.0 && p.wheel_counts[1] == 0.0);
        double i[2] = {0.0, 0.0}, before[2] = {0.0, 0.0}, want[2] = {0.62, 0.58}, apart = 0.0; /* rad/s: 3 % off straight on */
        for (int k = 0; k < 60000; k++) {
            for (int w = 0; w < 2; w++) {
                double rolled = p.wheel_counts[w] / p.counts_per_rev[w] * 2.0 * 3.14159265358979;
                i[w] += 0.2 * (want[w] - (rolled - before[w]) / 1e-3) * 1e-3;
                before[w] = rolled;
                out.duty[w] = (float)(0.05 + i[w]);
            }
            plant_step(&p, &out, 1e-3);
            apart = fabs(i[0] - i[1]);
        }
        CHECK(give ? apart < 0.05 : apart > 0.3);
    }
}

/* A block a fork met holds only the way on, and is gone once the wheels are well back from it. */
static void a_wall_holds_the_way_on_only(void)
{
    drive_config c = config();
    c.duty_sign[0] = c.duty_sign[1] = 1;
    plant p;
    plant_init(&p, &c);
    p.wheel_load = true;
    p.wheel_run[0] = p.wheel_run[1] = 0.03;
    p.wall_duty = 0.06;
    drive_outputs out;
    memset(&out, 0, sizeof out);
    out.duty[0] = out.duty[1] = 0.08f;
    for (int k = 0; k < 1000; k++) {
        plant_step(&p, &out, 1e-3);
    }
    double at = p.wheel_roll;
    CHECK(p.wheel_rad_s[0] > 0.5);
    plant_meet_wall(&p);
    for (int k = 0; k < 1000; k++) {
        plant_step(&p, &out, 1e-3);
    }
    CHECK(p.wheel_rad_s[0] == 0.0 && p.wheel_rad_s[1] == 0.0 && p.wheel_roll - at < 0.1);
    out.duty[0] = out.duty[1] = -0.08f;
    for (int k = 0; k < 1000; k++) {
        plant_step(&p, &out, 1e-3);
    }
    CHECK(p.wheel_roll < at - 0.4 && p.wall_dir == 0);
    out.duty[0] = out.duty[1] = 0.08f;
    for (int k = 0; k < 2000; k++) {
        plant_step(&p, &out, 1e-3);
    }
    CHECK(p.wheel_roll > at + 0.3);
}

/* The wheels under load: friction takes its duty, a heavier stretch stops them at the duty that turned them, a standing
   wheel needs a little more, and the current is the held motor's then. */
static void wheel_load_stops_and_lets_go(void)
{
    drive_config c = config();
    c.duty_sign[0] = c.duty_sign[1] = 1;
    plant p;
    plant_init(&p, &c);
    p.wheel_load = true;
    p.wheel_run[0] = p.wheel_run[1] = 0.04;
    p.wheel_extra[0] = 0.05;
    p.load_at = 1.0;
    p.load_len = 0.5;
    drive_outputs out;
    memset(&out, 0, sizeof out);
    out.duty[0] = out.duty[1] = -0.08f;
    for (int k = 0; k < 1000; k++) {
        plant_step(&p, &out, 1e-3);
    }
    CHECK(fabs(p.wheel_rad_s[1] + 0.04 / PLANT_WHEEL_BACK_DUTY) < 1e-3);
    for (int k = 0; k < 3000; k++) {
        plant_step(&p, &out, 1e-3);
        if (p.wheel_travel >= p.load_at && p.wheel_travel < p.load_at + 0.05) {
            CHECK(p.wheel_rad_s[0] <= 0.0); /* friction never turns it back */
        }
        if (p.wheel_travel > 1.3 && p.wheel_travel < 1.45) {
            CHECK(p.wheel_rad_s[0] == 0.0 && p.wheel_rad_s[1] < -0.5);
            CHECK(fabs(p.wheel_amps[0] - 0.08 * PLANT_WHEEL_A_PER_DUTY) < 1e-3);
        }
    }
    CHECK(p.wheel_travel > 1.5 && p.wheel_rad_s[0] < -0.5); /* past the stretch it turns again */
    p.wheel_travel = 1.0;
    p.wheel_rad_s[0] = 0.0;
    out.duty[0] = -0.095f; /* over the friction, inside the standing one */
    plant_step(&p, &out, 1e-3);
    CHECK(p.wheel_rad_s[0] == 0.0);
    out.duty[0] = -0.1f;
    plant_step(&p, &out, 1e-3);
    CHECK(p.wheel_rad_s[0] < 0.0);
}

/* Real play PR-2b: a fixed steering dead band between the motor (the KTH axis) and the wheel -- the wheel stays put
   until the motor has taken up the play on that side, then follows it h_up below (turning up) or h_down above. With
   no play the wheel is the motor. */
static void steer_play_dead_band(void)
{
    drive_config c = config();
    plant p;
    plant_init(&p, &c);
    CHECK(p.steer_wheel_rad == p.steer_rad);
    drive_outputs out;
    memset(&out, 0, sizeof out);
    out.duty[DRIVE_CH_M] = 0.2f;
    for (int i = 0; i < 100; i++) {
        plant_step(&p, &out, 1e-3);
    }
    CHECK(p.steer_wheel_rad == p.steer_rad); /* no play: the wheel is the motor */
    plant_init(&p, &c);
    p.steer_play_up = 0.04;
    p.steer_play_down = 0.03;
    double m0 = p.steer_rad;
    for (int i = 0; i < 100; i++) { /* +0.02: inside the up play, the wheel stays */
        plant_step(&p, &out, 1e-3);
    }
    CHECK(fabs(p.steer_wheel_rad - m0) < 1e-12);
    for (int i = 0; i < 400; i++) { /* to +0.10: the wheel follows 0.04 below */
        plant_step(&p, &out, 1e-3);
    }
    CHECK(fabs(p.steer_wheel_rad - (p.steer_rad - 0.04)) < 1e-9);
    double w = p.steer_wheel_rad;
    out.duty[DRIVE_CH_M] = -0.2f;
    for (int i = 0; i < 300; i++) { /* back 0.06: inside the 0.07 band, the wheel stays */
        plant_step(&p, &out, 1e-3);
    }
    CHECK(fabs(p.steer_wheel_rad - w) < 1e-12);
    for (int i = 0; i < 200; i++) { /* back 0.04 more: the wheel follows 0.03 above */
        plant_step(&p, &out, 1e-3);
    }
    CHECK(fabs(p.steer_wheel_rad - (p.steer_rad + 0.03)) < 1e-9);
}

static void drv_spi_registers(void)
{
    drive_config c = config();
    plant p;
    plant_init(&p, &c);
    uint8_t ch;
    uint16_t rx;
    uint32_t tag;
    CHECK(!plant_spi_take(&p, &ch, &rx, &tag));
    CHECK(plant_spi_start(&p, 2, (uint16_t)((0x0Au << 8) | 0x40u), 7)); /* write CONFIG reg */
    CHECK(plant_spi_take(&p, &ch, &rx, &tag));
    CHECK(ch == 2 && tag == 7 && (rx & 0xC000u) == 0xC000u);
    CHECK(plant_spi_start(&p, 2, (uint16_t)(0x4000u | (0x0Au << 8)), 8)); /* read it back */
    CHECK(plant_spi_take(&p, &ch, &rx, &tag));
    CHECK_EQ_U(rx, 0xC040u);
    CHECK(p.nfault_low[2]);
    CHECK(plant_spi_start(&p, 2, (uint16_t)((DRV8244_REG_COMMAND << 8) | 0x80u), 9)); /* CLR_FLT */
    CHECK(!p.nfault_low[2] && p.nfault_low[1]);
}

/* A motor wired reversed (the board's duty_sign -1) turns its wheel against the output: the truck's R since
   2026-12-08. The board writes duty_sign x control, so the wheel follows the control either way. */
static void a_reversed_wheel_turns_against_its_output(void)
{
    for (int rev = 0; rev < 2; rev++) {
        drive_config c = config();
        c.duty_sign[rev] = -1;
        c.duty_sign[1 - rev] = 1;
        plant p;
        plant_init(&p, &c);
        drive_outputs out;
        memset(&out, 0, sizeof out);
        out.duty[0] = 0.5f;
        out.duty[1] = 0.5f;
        for (int i = 0; i < 500; i++) {
            plant_step(&p, &out, 1e-3);
        }
        CHECK(p.wheel_rad_s[rev] < 0.0 && p.wheel_counts[rev] < 0.0);
        CHECK(p.wheel_rad_s[1 - rev] > 0.0 && p.wheel_counts[1 - rev] > 0.0);
    }
}

/* Drive-to-spot PR-A: a loose link as two branches -- the wheel held within [up(motor), down(motor)]; the encoders
   then roll on the wheel's path: the mean wheel speed split by tan(wheel) / base x track / 2. */
static void steer_link_branches_and_rolling(void)
{
    drive_config c = config();
    plant p;
    plant_init(&p, &c);
    p.link_n[0] = p.link_n[1] = 2;
    double uq[2] = {-1.0, 1.0}, uw[2] = {-1.2, 0.8}, dq[2] = {-1.0, 1.0}, dw[2] = {-0.8, 1.2};
    memcpy(p.link_q[0], uq, sizeof uq);
    memcpy(p.link_w[0], uw, sizeof uw);
    memcpy(p.link_q[1], dq, sizeof dq);
    memcpy(p.link_w[1], dw, sizeof dw);
    p.link_track_m = 0.5;
    p.link_wheelbase_m = 0.7;
    CHECK(fabs(plant_link_branch(&p, 0, 0.0) + 0.2) < 1e-12 && fabs(plant_link_branch(&p, 1, 2.0) - 2.2) < 1e-12);
    p.steer_wheel_rad = 0.0; /* between -0.2 and 0.2 at motor 0 */
    drive_outputs out;
    memset(&out, 0, sizeof out);
    out.duty[DRIVE_CH_M] = 0.2f;
    for (int i = 0; i < 500; i++) { /* motor to +0.1: up branch -0.1, the wheel stays at 0 */
        plant_step(&p, &out, 1e-3);
    }
    CHECK(fabs(p.steer_wheel_rad) < 1e-12);
    for (int i = 0; i < 1000; i++) { /* to +0.3: the wheel on the up branch, 0.2 below */
        plant_step(&p, &out, 1e-3);
    }
    CHECK(fabs(p.steer_wheel_rad - (p.steer_rad - 0.2)) < 1e-9);
    double w = p.steer_wheel_rad;
    out.duty[DRIVE_CH_M] = 0.0f;
    out.duty[0] = out.duty[1] = 0.5f;
    double c0 = p.wheel_counts[0], c1 = p.wheel_counts[1];
    for (int i = 0; i < 1000; i++) {
        plant_step(&p, &out, 1e-3);
    }
    double s = tan(w) / 0.7 * 0.5 / 2.0;
    double r0 = (p.wheel_counts[0] - c0) / 4096.0, r1 = (p.wheel_counts[1] - c1) / 8192.0; /* turns */
    CHECK(fabs(r1 / r0 - (1.0 + s) / (1.0 - s)) < 1e-9);
    CHECK(fabs(p.wheel_rad_s[0] - p.wheel_rad_s[1]) < 1e-12); /* the motors' own speeds are unchanged */
    p.link_enc_k_bias = 0.03; /* the encoders' residual: their split leans by 0.03 1/m x track / 2 */
    c0 = p.wheel_counts[0];
    c1 = p.wheel_counts[1];
    for (int i = 0; i < 1000; i++) {
        plant_step(&p, &out, 1e-3);
    }
    s = (tan(w) / 0.7 + 0.03) * 0.5 / 2.0;
    r0 = (p.wheel_counts[0] - c0) / 4096.0;
    r1 = (p.wheel_counts[1] - c1) / 8192.0;
    CHECK(fabs(r1 / r0 - (1.0 + s) / (1.0 - s)) < 1e-9);
}

int main(void)
{
    kth_round_trip();
    starts_in_range();
    wheels_follow_duty();
    a_reversed_wheel_turns_against_its_output();
    steer_and_lift_integrate();
    wheel_friction_holds_a_standing_wheel();
    a_slow_wheel_stands_with_duty_left();
    a_held_wheel_counts_nothing_beside_a_link();
    steer_friction_holds_the_motor();
    wheel_load_stops_and_lets_go();
    a_wall_holds_the_way_on_only();
    wheels_together_start_together();
    wheels_together_under_dry_friction();
    wheels_together_with_some_give();
    steer_play_dead_band();
    steer_link_branches_and_rolling();
    drv_spi_registers();
    return FW_TEST_RESULT();
}
