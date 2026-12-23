#include "fw/app.h"
#include "fw_test.h"

#include <math.h>
#include <string.h>

#define TWO_PI 6.28318530717958647692
#define BOOT_ID 0x5EED0001u

/* ---- synthetic configuration (not hardware values) ---------------------------------- */
static drive_config make_config(void)
{
    drive_config c;
    memset(&c, 0, sizeof c);
    c.period_us = 1000;
    c.command_timeout_ms = 200;
    c.stop_grace_ms = 100;
    c.driver_retry_ms = 50;
    c.driver_wake_us = 1000;
    c.spi_timeout_us = 3000;
    c.status_poll_ms = 10;
    c.overrun_limit = 3;
    c.adc_invalid_limit = 5;
    for (int i = 0; i < 2; i++) {
        c.wheel[i] = (wheel_enc_config){.counts_per_rev = 4096, .window = 20, .sign = 1};
    }
    c.wheel_pi = (pi_config){.kp = 0.1f, .ki = 1.0f, .kff = 0.1f, .out_max = 1.0f};
    c.steer_pi = (pi_config){.kp = 2.0f, .out_max = 0.8f};
    c.lift_pi = (pi_config){.kp = 5.0f, .out_max = 0.8f};
    c.steer = (abs_axis_config){.crc = KTH_CRC_G704_BYTES,
                                .sign = 1,
                                .sensor_per_joint = 1.0f,
                                .min_joint = -0.5f,
                                .max_joint = 0.5f,
                                .invalid_limit = 3};
    c.lift = (abs_axis_config){.crc = KTH_CRC_G704_BYTES,
                               .sign = 1,
                               .sensor_per_joint = 10.0f,
                               .min_joint = -0.01f,
                               .max_joint = 0.3f,
                               .invalid_limit = 3};
    c.steer_rate_max = 1.0f;
    c.lift_rate_max = 0.1f;
    c.max_wheel_rad_s = 10.0f;
    for (int ch = 0; ch < DRIVE_CH_COUNT; ch++) {
        c.duty_sign[ch] = 1;
        c.overcurrent_a[ch] = 5.0f;
    }
    c.drv_config3 = 0x40;
    c.drv_config4 = 0x04;
    c.ipropi_ohm = 1500.0f;
    c.ipropi_gain = 4750.0f;
    c.adc_vref_v = 3.3f;
    c.adc_full_scale = 65535;
    c.overcurrent_hold_ms = 20;
    c.lift_turns = (kth_turns_config){.step_per_ms = 512u, .gap_us = 3000u, .zero_near = 512u, .late_us = 3000u, .bundle_max_us = 200u}; /* v4, provisional */
    /* v2: a normal build with an e-stop pin; slew and encoder limits far from these tests'
       motions unless a test tightens them (synthetic values). */
    c.estop_wired = true;
    c.wheel_duty_slew_per_s = c.wheel_duty_fall_per_s = 1000.0f;
    c.enc_gap_max_us = 20000;
    c.enc_phys_max_rad_s = 50.0f;
    c.enc_jump_rad_s = 100.0f;
    c.enc_stuck_duty = 0.5f;
    c.enc_stuck_ms = 200;
    c.enc_stuck_counts = 4;
    c.enc_polarity_duty = 0.3f;
    c.enc_polarity_ms = 50;
    c.enc_polarity_rise_rad_s = 1.0f;
    c.enc_polarity_persist_ms = 400;
    return c;
}

/* ---- fake board ---------------------------------------------------------------------- */
typedef struct {
    uint32_t now;
    double wheel_rad_s[2], wheel_counts[2]; /* plant: w' = (K * duty - w) / TAU */
    drive_outputs last_out;
    bool outputs_written;
    uint8_t regs[DRIVE_CH_COUNT][0x0E];
    bool nfault_low[DRIVE_CH_COUNT];
    bool spi_busy, spi_done;
    uint8_t spi_ch;
    uint32_t spi_tag;
    uint16_t spi_rx;
    int spi_refusals_left;
    int spi_started;
    int clr_flt_unsafe;
    uint16_t refused_frame;
    int refused_then_started;
    uint8_t to_mcu[4096];
    size_t to_mcu_len, to_mcu_pos;
    link_rx host_rx; /* the host side reading STATE */
    link_state last_state;
    int states;
    bool refuse_every_other;
    int write_calls;
    int kicks;
    /* bench image (contract 8) */
    uint32_t conn_gen, conn_since;
    bool conn_busy;
    uint16_t last_state_seq;
    link_bench_state last_bench;
    int bench_pairs, bench_unpaired;
    size_t write_cap; /* 0: any length; else a write longer than this is refused (a nearly full ring) */
} board;

static board B;
static const double K = 10.0, TAU = 0.05;

/* one count off raw 0: a 0x0000 from boot is a stuck-low MISO to the absolute axis (abs_axis.h) */
static uint16_t kth_zero(void)
{
    return (uint16_t)((1u << 4) | crc4_kth7801(1u, KTH_CRC_G704_BYTES));
}

static uint32_t hal_now(void *ctx)
{
    return ((board *)ctx)->now;
}

static void hal_read(void *ctx, drive_inputs *in)
{
    board *b = ctx;
    for (int i = 0; i < 2; i++) {
        in->wheel_hw[i] = (uint16_t)(int64_t)llround(b->wheel_counts[i]);
    }
    in->abs_frame[0] = in->abs_frame[1] = kth_zero();
    in->abs_fresh[0] = in->abs_fresh[1] = true;
    in->abs_time_us[0] = in->abs_time_us[1] = in->now_us;
    in->adc_fresh = true;
    for (int ch = 0; ch < DRIVE_CH_COUNT; ch++) {
        in->nfault_low[ch] = b->nfault_low[ch];
    }
}

static void hal_write(void *ctx, const drive_outputs *out)
{
    board *b = ctx;
    b->last_out = *out;
    b->outputs_written = true;
}

static size_t hal_link_read(void *ctx, uint8_t *buf, size_t cap)
{
    board *b = ctx;
    size_t n = b->to_mcu_len - b->to_mcu_pos;
    n = n < cap ? n : cap;
    memcpy(buf, b->to_mcu + b->to_mcu_pos, n);
    b->to_mcu_pos += n;
    return n;
}

static bool hal_link_write(void *ctx, const uint8_t *frame, size_t len)
{
    board *b = ctx;
    b->write_calls++;
    if (b->refuse_every_other && (b->write_calls % 2) == 0) {
        return false;
    }
    if (b->write_cap != 0 && len > b->write_cap) {
        return false;
    }
    link_msg m;
    bool state_in_this_write = false;
    for (size_t i = 0; i < len; i++) {
        if (!link_rx_feed(&b->host_rx, frame[i], &m)) {
            continue;
        }
        if (m.type == LINK_STATE) {
            b->last_state = m.u.state;
            b->last_state_seq = m.seq;
            b->states++;
            state_in_this_write = true;
        } else if (m.type == LINK_BENCH_STATE) {
            b->last_bench = m.u.bench_state;
            /* its STATE came in the same write, right before it, with the seq it names */
            if (state_in_this_write && m.u.bench_state.pair_seq == b->last_state_seq &&
                m.seq == (uint16_t)(b->last_state_seq + 1u)) {
                b->bench_pairs++;
            } else {
                b->bench_unpaired++;
            }
        }
    }
    return true;
}

static uint32_t hal_link_conn(void *ctx, bool *busy, uint32_t *since_us)
{
    board *b = ctx;
    *busy = b->conn_busy;
    *since_us = b->conn_since;
    return b->conn_gen;
}

static bool hal_spi_start(void *ctx, uint8_t ch, uint16_t tx, uint32_t tag)
{
    board *b = ctx;
    if (b->spi_refusals_left > 0) {
        b->spi_refusals_left--;
        b->refused_frame = tx;
        return false;
    }
    if (b->refused_frame != 0 && tx == b->refused_frame) {
        b->refused_then_started++;
        b->refused_frame = 0;
    }
    uint8_t addr = (uint8_t)((tx >> 8) & 0x3Fu);
    bool read = (tx & 0x4000u) != 0;
    if (!read && addr < sizeof b->regs[0]) {
        b->regs[ch][addr] = (uint8_t)tx;
        if (addr == DRV8244_REG_COMMAND && (tx & 0x80u)) { /* CLR_FLT */
            if (!b->last_out.drvoff[ch]) {
                b->clr_flt_unsafe++;
            }
            b->nfault_low[ch] = false;
        }
    }
    b->spi_busy = true;
    b->spi_done = true;
    b->spi_ch = ch;
    b->spi_tag = tag;
    b->spi_rx = (uint16_t)(0xC000u | ((read && addr < sizeof b->regs[0]) ? b->regs[ch][addr] : 0));
    b->spi_started++;
    return true;
}

static bool hal_spi_take(void *ctx, uint8_t *ch, uint16_t *rx, uint32_t *tag)
{
    board *b = ctx;
    if (!b->spi_done) {
        return false;
    }
    b->spi_done = b->spi_busy = false;
    *ch = b->spi_ch;
    *rx = b->spi_rx;
    *tag = b->spi_tag;
    return true;
}

static void hal_kick(void *ctx)
{
    ((board *)ctx)->kicks++;
}

static const fw_hal HAL = {
    &B,           hal_now, hal_read, hal_write, hal_link_read, hal_link_write, hal_spi_start,
    hal_spi_take, hal_kick, 0, 0};

static void hal_kick(void *ctx);
static const fw_hal HAL_BENCH = {&B,           hal_now,  hal_read, hal_write,    hal_link_read,
                                 hal_link_write, hal_spi_start, hal_spi_take, hal_kick, 0,
                                 hal_link_conn};

static drive_config CFG;
static fw_app app;

static void step_plant(double dt)
{
    for (int i = 0; i < 2; i++) {
        double duty = B.last_out.drvoff[i] ? 0.0 : B.last_out.duty[i];
        B.wheel_rad_s[i] += (K * duty - B.wheel_rad_s[i]) / TAU * dt;
        B.wheel_counts[i] += B.wheel_rad_s[i] * dt * 4096.0 / TWO_PI;
    }
}

static void run_ms(int ms)
{
    for (int i = 0; i < ms; i++) {
        B.now += 1000;
        step_plant(0.001);
        fw_app_tick(&app);
    }
}

static void host_send(link_msg m)
{
    uint8_t wire[LINK_WIRE_MAX];
    size_t n = link_encode(&m, wire, sizeof wire);
    CHECK(n > 0);
    memcpy(B.to_mcu + B.to_mcu_len, wire, n);
    B.to_mcu_len += n;
}

static void start(void)
{
    memset(&B, 0, sizeof B);
    B.now = 0xFFFF0000u; /* the HAL clock wraps during the run */
    for (int ch = 0; ch < DRIVE_CH_COUNT; ch++) {
        B.nfault_low[ch] = true;
    }
    link_rx_init(&B.host_rx);
    CFG = make_config();
    CHECK(fw_app_init(&app, &HAL, &CFG, 10, BOOT_ID, DRIVE_RESET_IWDG));
}

static uint16_t host_seq = 1;

static void host_arm(void)
{
    link_msg m = {.type = LINK_ARM, .seq = host_seq++};
    m.u.arm =
        (link_arm){.boot_id = B.last_state.boot_id, .echo_mcu_time_us = B.last_state.mcu_time_us};
    host_send(m);
}

static void host_drive(float rate)
{
    link_msg m = {.type = LINK_DRIVE, .seq = host_seq++};
    m.u.drive = (link_drive){.left_wheel_rad_s = rate,
                             .right_wheel_rad_s = rate,
                             .valid_after_echo_ms = 150,
                             .flags = LINK_DRIVE_FLAG_LIFT_HOLD,
                             .arm_gen = B.last_state.arm_gen,
                             .boot_id = B.last_state.boot_id,
                             .echo_mcu_time_us = B.last_state.mcu_time_us};
    host_send(m);
}

/* ---- tests -------------------------------------------------------------------------- */
static void boots_through_spi_with_drvoff_first(void)
{
    start();
    run_ms(100);
    CHECK_EQ_U(app.d.mode, DRIVE_MODE_DISARMED);
    CHECK_EQ_I(B.clr_flt_unsafe, 0);
    CHECK(B.states > 0);
    CHECK_EQ_U(B.last_state.mode, DRIVE_MODE_DISARMED);
}

static void refused_spi_start_is_retried_once(void)
{
    start();
    run_ms(5);
    int started = B.spi_started;
    B.spi_refusals_left = 2;
    run_ms(3);
    CHECK_EQ_I(B.refused_then_started, 1); /* the same frame went out on the third try */
    CHECK_EQ_I(B.spi_started, started + 1);
    run_ms(100);
    CHECK_EQ_U(app.d.mode, DRIVE_MODE_DISARMED);
}

static void closed_loop_speed(void)
{
    start();
    run_ms(100);
    host_arm();
    run_ms(12); /* the host waits for a STATE that shows the new arming */
    CHECK_EQ_U(B.last_state.mode, DRIVE_MODE_ARMED);
    host_drive(0.0f);
    run_ms(2);
    for (int k = 0; k < 20; k++) { /* 1 s, a fresh command every 50 ms */
        host_drive(2.0f);
        run_ms(50);
    }
    CHECK_EQ_U(app.d.mode, DRIVE_MODE_ARMED);
    CHECK_NEAR(B.wheel_rad_s[0], 2.0, 0.2);
    CHECK_NEAR(B.last_state.wheel_rate_left_rad_s, 2.0, 0.2);
    /* Commands stop: STOPPING then outputs cut within 200 + 100 ms (+ one STATE period). */
    run_ms(320);
    CHECK_EQ_U(app.d.mode, DRIVE_MODE_DISARMED);
    for (int ch = 0; ch < DRIVE_CH_COUNT; ch++) {
        CHECK(B.last_out.drvoff[ch]);
    }
}

static void state_rate_and_whole_frame_drops(void)
{
    start();
    run_ms(100);
    int before = B.states;
    run_ms(1000);
    CHECK_EQ_I(B.states - before, 100);
    B.refuse_every_other = true;
    before = B.states;
    run_ms(1000);
    CHECK_EQ_I(B.states - before, 50);
    CHECK_EQ_U(B.host_rx.errors, 0); /* a refused frame never goes out half-written */
}

/* plan 2.6: state_slot numbers the scheduled report period on the absolute grid from boot; a queue failure or a
   tick stall moves it by the slots that passed, seq moves only for frames that went out, one report a slot */
static void state_slot_on_the_absolute_grid(void)
{
    start();
    run_ms(100);
    uint16_t slot = B.last_state.state_slot, seq = B.last_state_seq;
    uint64_t t = B.last_state.mcu_time_us;
    CHECK_EQ_U(t % 10000u, 0u);
    CHECK_EQ_U(slot, (uint16_t)(t / 10000u));
    run_ms(10);
    CHECK_EQ_U(B.last_state.state_slot, (uint16_t)(slot + 1u));
    CHECK_EQ_U(B.last_state_seq, (uint16_t)(seq + 1u));
    /* every other frame refused by the queue: the slot still moves, seq does not */
    B.refuse_every_other = true;
    int before = B.states;
    run_ms(200);
    CHECK_EQ_I(B.states - before, 10);
    slot = B.last_state.state_slot;
    seq = B.last_state_seq;
    run_ms(20);
    CHECK_EQ_U(B.last_state.state_slot, (uint16_t)(slot + 2u));
    CHECK_EQ_U(B.last_state_seq, (uint16_t)(seq + 1u));
    B.refuse_every_other = false;
    run_ms(10);
    /* a 35.5 ms stall: one report for the slot the tick lands in, the next on the next grid boundary */
    slot = B.last_state.state_slot;
    t = B.last_state.mcu_time_us;
    before = B.states;
    B.now += 35500u;
    run_ms(1);
    CHECK_EQ_I(B.states - before, 1);
    uint64_t t_late = B.last_state.mcu_time_us;
    CHECK_EQ_U(B.last_state.state_slot, (uint16_t)(t_late / 10000u));
    CHECK_EQ_U((uint16_t)(B.last_state.state_slot - slot), (uint16_t)((t_late - t) / 10000u));
    uint16_t late_slot = B.last_state.state_slot;
    CHECK_EQ_U(t_late - t, 36500u);
    /* the next boundary is 3.5 ms on, not a whole period after the late report: sent at the tick 0.5 ms past it */
    run_ms(4);
    CHECK_EQ_I(B.states - before, 2);
    CHECK_EQ_U(B.last_state.state_slot, (uint16_t)(late_slot + 1u));
    CHECK_EQ_U(B.last_state.mcu_time_us - (uint64_t)(late_slot + 1u) * 10000u < 1000u, 1u);
    /* one report a slot: 100 in a second */
    before = B.states;
    run_ms(1000);
    CHECK_EQ_I(B.states - before, 100);
    /* the u16 wrap: a long stall to just before slot 65536 */
    t = B.last_state.mcu_time_us;
    uint64_t target = 65535u * 10000u + 2000u;
    B.now += (uint32_t)(target - t);
    run_ms(1);
    CHECK_EQ_U(B.last_state.state_slot, 65535u);
    run_ms(10);
    CHECK_EQ_U(B.last_state.state_slot, 0u);
    CHECK_EQ_U(B.host_rx.errors, 0);
}

static void rx_errors_reported(void)
{
    start();
    run_ms(50);
    const uint8_t junk[] = {0x55, 0x66, 0x77, 0x00};
    memcpy(B.to_mcu + B.to_mcu_len, junk, sizeof junk);
    B.to_mcu_len += sizeof junk;
    run_ms(20);
    CHECK_EQ_U(B.last_state.rx_errors, 1);
}

static void overruns_and_watchdog(void)
{
    start();
    run_ms(100);
    int kicks = B.kicks;
    run_ms(10);
    CHECK_EQ_I(B.kicks - kicks, 10);
    B.now += 3000; /* one late cycle */
    run_ms(1);
    CHECK_EQ_U(app.cycle_overruns, 1);
    host_arm();
    run_ms(12);
    host_drive(0.0f);
    run_ms(1);
    CHECK_EQ_U(app.d.mode, DRIVE_MODE_ARMED);
    for (int i = 0; i < 3; i++) {
        B.now += 3000;
        run_ms(1);
    }
    CHECK_EQ_U(app.d.mode, DRIVE_MODE_FAULT);
    CHECK(app.d.fault_flags & DRIVE_FAULT_CYCLE_OVERRUN);
}

/* ---- bench image (contract 8) ---------------------------------------------------------- */
static void start_bench(void)
{
    memset(&B, 0, sizeof B);
    B.now = 0xFFFF0000u;
    for (int ch = 0; ch < DRIVE_CH_COUNT; ch++) {
        B.nfault_low[ch] = true;
    }
    link_rx_init(&B.host_rx);
    CFG = make_config();
    CFG.estop_wired = false;
    CFG.commission_build = true;
    for (int ch = 0; ch < DRIVE_CH_COUNT; ch++) {
        CFG.commission_duty_max_e4[ch] = 1500;
        CFG.commission_time_ms[ch] = 2000;
    }
    CFG.bench_build = true;
    CHECK(fw_app_init(&app, &HAL_BENCH, &CFG, 10, BOOT_ID, DRIVE_RESET_POWER));
}

static void host_bench_set_arm(uint32_t run_id)
{
    link_msg m = {.type = LINK_BENCH_SET, .seq = host_seq++};
    m.u.bench_set = (link_bench_set){.boot_id = B.last_state.boot_id,
                                     .echo_mcu_time_us = B.last_state.mcu_time_us,
                                     .run_id = run_id,
                                     .mode = DRIVE_BENCH_MODE_DUTY,
                                     .axis = DRIVE_CH_L,
                                     .count_sign = 1,
                                     .duty_max_e4 = {1500, 1500, 1500, 1500},
                                     .time_ms = {2000, 2000, 2000, 2000}};
    host_send(m);
    run_ms(12); /* the SET's acceptance shows in the next STATE */
    link_msg a = {.type = LINK_BENCH_ARM, .seq = host_seq++};
    a.u.bench_arm = (link_bench_arm){.boot_id = B.last_state.boot_id,
                                     .echo_mcu_time_us = B.last_state.mcu_time_us,
                                     .run_id = run_id};
    host_send(a);
}

static void bench_pairs_go_out_together(void)
{
    start_bench();
    run_ms(100);
    int states = B.states, pairs = B.bench_pairs;
    run_ms(1000);
    CHECK_EQ_I(B.states - states, 100);
    CHECK_EQ_I(B.bench_pairs - pairs, 100);
    CHECK_EQ_I(B.bench_unpaired, 0);
    B.refuse_every_other = true; /* a refused write takes the whole pair */
    states = B.states;
    run_ms(1000);
    CHECK_EQ_I(B.states - states, 50);
    CHECK_EQ_I(B.bench_unpaired, 0);
    CHECK_EQ_U(B.host_rx.errors, 0);
    CHECK(B.last_bench.dropped_pairs >= 49 && B.last_bench.dropped_pairs <= 50);
}

static void bench_connection_boundary(void)
{
    start_bench();
    run_ms(100);
    B.conn_busy = true; /* a change in progress: not one byte is read */
    B.conn_since = B.now;
    host_bench_set_arm(5);
    size_t queued = B.to_mcu_len;
    size_t pos = B.to_mcu_pos;
    run_ms(20);
    CHECK_EQ_U(B.to_mcu_pos, pos);
    B.conn_gen++; /* done: the old connection's bytes are dropped */
    B.conn_busy = false;
    run_ms(20);
    CHECK_EQ_U(B.to_mcu_pos, queued);
    CHECK_EQ_U(app.d.mode, DRIVE_MODE_DISARMED);
    CHECK_EQ_U(B.last_bench.conn_gen, 1);
    CHECK_EQ_U(B.last_state.rx_errors, 0); /* dropped, not counted as broken frames */

    host_bench_set_arm(6); /* the new connection arms ... */
    run_ms(12);
    CHECK_EQ_U(app.d.mode, DRIVE_MODE_ARMED);
    CHECK_EQ_U(B.last_bench.run_id, 6);
    B.conn_since = B.now;
    B.conn_gen += 2; /* ... and a later change ends the arming */
    run_ms(1);
    CHECK_EQ_U(app.d.mode, DRIVE_MODE_STOPPING);
    run_ms(150);
    CHECK_EQ_U(app.d.mode, DRIVE_MODE_DISARMED);
    CHECK_EQ_U(B.last_bench.conn_gen, 2);
}

static void host_commission(uint8_t axis, int16_t duty_e4, uint16_t valid)
{
    link_msg m = {.type = LINK_COMMISSION, .seq = host_seq++};
    m.u.commission = (link_commission){.axis = axis,
                                       .duty_e4 = duty_e4,
                                       .valid_after_echo_ms = valid,
                                       .arm_gen = B.last_state.arm_gen,
                                       .boot_id = B.last_state.boot_id,
                                       .echo_mcu_time_us = B.last_state.mcu_time_us};
    host_send(m);
}

/* Codex A1a round 1: a change settled before the deadline is the first cause even when the next tick is past
   the deadline. */
static void bench_boundary_before_expiry(void)
{
    start_bench();
    run_ms(100);
    host_bench_set_arm(9);
    run_ms(12);
    host_commission(DRIVE_CH_L, 0, 150);
    run_ms(12);
    host_commission(DRIVE_CH_L, 1000, 100); /* deadline: its echo (<= 10 ms old) + 100 ms */
    run_ms(5);
    CHECK_EQ_U(B.last_bench.drive & 3u, DRIVE_BENCH_RUN_DRIVING);
    run_ms(80); /* 85 ms after it was sent: still before the deadline (>= 90 ms) */
    CHECK_EQ_U(app.d.mode, DRIVE_MODE_ARMED);
    B.conn_since = B.now; /* it began before the deadline */
    B.conn_gen++; /* the change settles; the next tick (104 ms) is past the deadline (<= 100 ms) */
    B.now += 18000; /* under the encoder gap limit (20 ms) */
    run_ms(1);
    CHECK_EQ_U(app.d.mode, DRIVE_MODE_STOPPING);
    CHECK_EQ_U(app.d.res_stop, DRIVE_BENCH_STOP_LINK_BOUNDARY);
    CHECK((app.d.fault_flags & DRIVE_FAULT_COMMAND_TIMEOUT) == 0);
}

/* Codex A1a round 1: room for a STATE but not for the pair sends neither; seq wraps across a pair. */
/* A change still in progress ends the arming at once, before it settles. */
static void bench_change_in_progress_ends_the_arming(void)
{
    start_bench();
    run_ms(100);
    host_bench_set_arm(4);
    run_ms(12);
    CHECK_EQ_U(app.d.mode, DRIVE_MODE_ARMED);
    B.conn_busy = true;
    B.conn_since = B.now;
    run_ms(1);
    CHECK_EQ_U(app.d.mode, DRIVE_MODE_STOPPING);
    CHECK_EQ_U(app.d.conn_gen, 0); /* not settled yet */
    B.conn_busy = false;
    B.conn_gen++;
    run_ms(1);
    CHECK_EQ_U(app.d.conn_gen, 1);
}

static void bench_pair_room_and_seq_wrap(void)
{
    start_bench();
    run_ms(100);
    int states = B.states;
    uint16_t dropped = B.last_bench.dropped_pairs;
    B.write_cap = LINK_WIRE_MAX; /* a whole STATE fits, the pair does not */
    run_ms(30);
    CHECK_EQ_I(B.states, states);
    B.write_cap = 0;
    run_ms(10);
    CHECK(B.last_bench.dropped_pairs >= (uint16_t)(dropped + 2u));
    app.tx_seq = 0xFFFFu; /* the pair straddles the wrap: STATE 0xFFFF, BENCH_STATE 0x0000 */
    int pairs = B.bench_pairs;
    run_ms(10);
    CHECK_EQ_I(B.bench_pairs, pairs + 1);
    CHECK_EQ_I(B.bench_unpaired, 0);
    CHECK_EQ_U(app.tx_seq, 1);
}

int main(void)
{
    boots_through_spi_with_drvoff_first();
    refused_spi_start_is_retried_once();
    closed_loop_speed();
    state_rate_and_whole_frame_drops();
    state_slot_on_the_absolute_grid();
    rx_errors_reported();
    overruns_and_watchdog();
    bench_pairs_go_out_together();
    bench_connection_boundary();
    bench_boundary_before_expiry();
    bench_pair_room_and_seq_wrap();
    bench_change_in_progress_ends_the_arming();
    return FW_TEST_RESULT();
}
