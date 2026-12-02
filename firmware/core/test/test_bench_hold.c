/* Bench image: a hold run's target, control and watch (fw/bench_hold.h, plan 4.3 A1b-2 decisions 2-7). */
#include "fw/bench_hold.h"
#include "fw/bench_kth.h"
#include "fw/drive.h"
#include "fw_test.h"

#include <math.h>
#include <string.h>

static link_bench_hold cfg_default(void)
{
    link_bench_hold c = {.boot_id = 1,
                         .arm_gen = 1,
                         .valid_after_echo_ms = 100,
                         .run_id = 7,
                         .axis = DRIVE_CH_M,
                         .source = 1,
                         .target_kind = BENCH_HOLD_TARGET_HERE,
                         .cpr = 4096,
                         .kp = 0.5f,
                         .deadband_counts = 12,
                         .duty_max_e4 = 1500,
                         .min_duty_e4 = 1200,
                         .sign = 1};
    return c;
}

static void targets(void)
{
    CHECK_EQ_U(bench_hold_target(BENCH_HOLD_TARGET_HERE, 0, 100, 5000u), 5000u);
    CHECK_EQ_U(bench_hold_target(BENCH_HOLD_TARGET_ZERO, 0, 100, 5000u), 4900u);
    CHECK_EQ_U(bench_hold_target(BENCH_HOLD_TARGET_ZERO, 0, 4000, 5000u), 5096u);
    CHECK_EQ_U(bench_hold_target(BENCH_HOLD_TARGET_ZERO, 0, 2048, 5000u), 5000u - 2048u); /* half a turn: -2048 */
    CHECK_EQ_U(bench_hold_target(BENCH_HOLD_TARGET_ABS, 1, 4095, 0u), 2u);                 /* 4095 -> 1 = +2 */
    CHECK_EQ_U(bench_hold_target(BENCH_HOLD_TARGET_REL, 1, 3, 0x7fffffffu), 0x80000000u);   /* modular */
    CHECK_EQ_U(bench_hold_target(BENCH_HOLD_TARGET_REL, 4096, 3, 10u), 4106u);              /* a full turn stays */
    CHECK_EQ_I(bench_kth_diff(0x80000000u, 0x7fffffffu), 1);
}

static void value_checks(void)
{
    link_bench_hold c = cfg_default();
    CHECK(bench_hold_values_ok(&c, 1500));
    CHECK(!bench_hold_values_ok(&c, 1499)); /* above the axis limit */
    c.min_duty_e4 = 1501;
    CHECK(!bench_hold_values_ok(&c, 2000));
    c = cfg_default();
    c.kp = 0.0f;
    CHECK(!bench_hold_values_ok(&c, 1500));
    c = cfg_default();
    c.ki = 2e38f;
    CHECK(!bench_hold_values_ok(&c, 1500));
    c = cfg_default();
    c.kd = NAN;
    CHECK(!bench_hold_values_ok(&c, 1500));
    c = cfg_default();
    c.cpr = 4095;
    CHECK(!bench_hold_values_ok(&c, 1500));
    c = cfg_default();
    c.deadband_counts = 513;
    CHECK(!bench_hold_values_ok(&c, 1500));
    c = cfg_default();
    c.target_kind = BENCH_HOLD_TARGET_ABS;
    c.target_value = 4096;
    CHECK(!bench_hold_values_ok(&c, 1500));
    c.target_value = 4095;
    CHECK(bench_hold_values_ok(&c, 1500));
    c.target_kind = BENCH_HOLD_TARGET_REL;
    c.target_value = 1 << 30;
    CHECK(!bench_hold_values_ok(&c, 1500));
    c.target_value = -(1 << 30) + 1;
    CHECK(bench_hold_values_ok(&c, 1500));
    c.target_kind = 4;
    CHECK(!bench_hold_values_ok(&c, 1500));
    c = cfg_default();
    c.valid_after_echo_ms = 0;
    CHECK(!bench_hold_values_ok(&c, 1500));
}

static bench_hold h;

static void start_at(link_bench_hold c, uint32_t cum, uint32_t target_offset)
{
    c.target_kind = BENCH_HOLD_TARGET_REL;
    c.target_value = (int32_t)target_offset;
    bench_hold_start(&h, &c, 100, cum, 0, true, 0);
}

/* the deadband first (no minimum duty, no D), then PI - D, the minimum duty toward the error only, the cap last */
static void control_order(void)
{
    link_bench_hold c = cfg_default();
    start_at(c, 0, 12);
    CHECK(bench_hold_control(&h, true, false, 0, 0, 0.001f) == 0.0f); /* e 12 = deadband: 0 (<=) */
    start_at(c, 0, 13);
    CHECK(fabsf(bench_hold_control(&h, true, false, 0, 0, 0.001f) - 0.12f) < 1e-6f); /* raised to the minimum */
    start_at(c, 0, 400);
    CHECK(fabsf(bench_hold_control(&h, true, false, 0, 0, 0.001f) - 0.15f) < 1e-6f); /* capped */
    start_at(c, 0, (uint32_t)-13);
    CHECK(fabsf(bench_hold_control(&h, true, false, 0, 0, 0.001f) + 0.12f) < 1e-6f);
    c.sign = -1;
    start_at(c, 0, 13);
    CHECK(fabsf(bench_hold_control(&h, true, false, 0, 0, 0.001f) + 0.12f) < 1e-6f); /* request space */
    /* a tentative frame (usable false): no output, no state */
    start_at(cfg_default(), 0, 400);
    CHECK(bench_hold_control(&h, false, false, 0, 0, 0.001f) == 0.0f);
    CHECK(h.integ == 0.0f);
}

/* the D term against the minimum duty: a small q opposite to e is not raised (independent review P1-4) */
static void min_duty_only_toward_the_error(void)
{
    link_bench_hold c = cfg_default();
    c.kd = 0.037f;
    start_at(c, 0, 15);
    /* e 13 after 2 counts in 1 ms: D brakes a little harder than P drives -> a small negative q, not raised */
    float d1 = bench_hold_control(&h, true, true, 2, 1000, 0.001f);
    CHECK(d1 < 0.0f && d1 > -0.12f);
    start_at(c, 0, 15);
    /* the same 2 counts over 2 ms: half the rate, P wins -> raised to the minimum toward the error */
    float d2 = bench_hold_control(&h, true, true, 2, 2000, 0.001f);
    CHECK(fabsf(d2 - 0.12f) < 1e-6f);
    /* the rate is per acquisition time: 2 counts over 1 ms vs 2 ms */
    start_at(c, 0, 400);
    (void)bench_hold_control(&h, true, true, 2, 1000, 0.001f);
    float r1 = h.rate;
    start_at(c, 0, 400);
    (void)bench_hold_control(&h, true, true, 2, 2000, 0.001f);
    float r2 = h.rate;
    float raw1 = 2.0f * 6.2831853f / 4096.0f / 0.001f, raw2 = raw1 / 2.0f;
    CHECK(fabsf(r1 - raw1 * (1000.0f / 11000.0f)) < 1e-3f);
    CHECK(fabsf(r2 - raw2 * (2000.0f / 12000.0f)) < 1e-3f);
}

static void control_non_finite_resets(void)
{
    link_bench_hold c = cfg_default();
    c.ki = 1000.0f;
    start_at(c, 0, 400);
    h.integ = INFINITY;
    CHECK(bench_hold_control(&h, true, false, 0, 0, 0.001f) == 0.0f);
    CHECK(h.integ == 0.0f);
}

/* ---- watch -------------------------------------------------------------------------------------------- */
static uint64_t now_us;
static uint64_t run_since;
static bool run_on;
static int8_t run_dir;

/* one tick with a trusted sample a acquired at the tick's start; out: the output was non-zero this window */
static uint8_t wtick(int32_t e, bool out, bool trusted, bool zero_frame)
{
    now_us += 1000;
    bench_hold_tick t;
    memset(&t, 0, sizeof t);
    t.reported = true;
    t.window_us = 1000;
    t.applied_any = out;
    t.last_zero = zero_frame;
    t.cum = h.target - (uint32_t)e;
    t.trusted_new = trusted && !zero_frame;
    t.trust_cum = h.target - (uint32_t)e;
    t.lo_known = true;
    t.lo = now_us;
    t.run_valid = run_on;
    t.run_since = run_since;
    t.run_dir = run_dir;
    bench_hold_count_entry(&h, t.trusted_new, t.trust_cum); /* at consumption, before the watch (drive_begin) */
    return bench_hold_watch(&h, &t);
}

static void wstart(uint32_t err, uint16_t db)
{
    link_bench_hold c = cfg_default();
    c.deadband_counts = db;
    start_at(c, 0, err);
    now_us = 0;
    run_on = false;
}

static void drive_on(int8_t dir)
{
    run_on = true;
    run_since = now_us + 10; /* written just after this tick started */
    run_dir = dir;
}

static int run_until_stop(int32_t (*err)(int), bool (*out)(int), int n, uint8_t *why)
{
    for (int k = 0; k < n; k++) {
        *why = wtick(err(k), out(k), true, false);
        if (*why) {
            return k;
        }
    }
    return -1;
}

static int32_t steady(int k)
{
    return 400 - k;
}
static bool always(int k)
{
    (void)k;
    return true;
}

static void watch_steady_progress(void)
{
    wstart(400, 12);
    drive_on(1);
    uint8_t why;
    CHECK_EQ_I(run_until_stop(steady, always, 380, &why), -1);
}

static void watch_stalled_outside(void)
{
    wstart(30, 12);
    drive_on(1);
    int n = 0;
    uint8_t why = 0;
    while (!why && n < 400) {
        why = wtick(30, true, true, false);
        n++;
    }
    CHECK_EQ_U(why, DRIVE_BENCH_STOP_NO_PROGRESS);
    CHECK(n >= 299 && n <= 301);
}

/* kp 0.001: the request rounds to compare 0, applied_any stays false; outside the deadband the time still runs
   (independent review round 4 P1-3) */
static void watch_rounded_zero_outside(void)
{
    wstart(13, 12);
    int n = 0;
    uint8_t why = 0;
    while (!why && n < 400) {
        why = wtick(13, false, true, false);
        n++;
    }
    CHECK_EQ_U(why, DRIVE_BENCH_STOP_NO_PROGRESS);
    CHECK(n >= 299 && n <= 301);
}

/* inside the deadband with output 0: seconds without a stop (lead's request) */
static void watch_rest_in_band(void)
{
    wstart(5, 12);
    for (int k = 0; k < 3000; k++) {
        CHECK_EQ_U(wtick(5, false, true, false), 0);
    }
}

/* the reported value toggles 99/101 every 4 ms, D reverses each time: no real motion -> 300 ms (8th round P1-1) */
static void watch_noise_with_reversals(void)
{
    wstart(4, 0);
    uint8_t why = 0;
    int k = 0;
    for (; k < 400 && !why; k++) {
        int32_t e = (k / 4) % 2 == 0 ? 4 : 2;
        if (k % 4 == 0) {
            run_on = false; /* the reversal's brake write */
        } else if (k % 4 == 1) {
            drive_on((k / 4) % 2 == 0 ? 1 : -1); /* D reverses the push each flip; e stays positive */
        }
        why = wtick(e, true, true, false);
    }
    CHECK_EQ_U(why, DRIVE_BENCH_STOP_NO_PROGRESS);
    CHECK(k >= 299 && k <= 302);
}

/* the lift sags 12 <-> 13 and comes back fast: the in-band sample resets even when not eligible (8th round P1-2) */
static void watch_fast_sag(void)
{
    wstart(12, 12);
    for (int i = 0; i < 200; i++) {
        CHECK_EQ_U(wtick(13, false, true, false), 0); /* sagged; the output starts after this sample */
        drive_on(1);
        CHECK_EQ_U(wtick(12, true, true, false), 0); /* back already: the run's first sample, not eligible */
        run_on = false;                               /* inside the deadband: output 0 at once */
        for (int j = 0; j < 8; j++) {
            CHECK_EQ_U(wtick(12, false, true, false), 0);
        }
    }
    CHECK_EQ_U(h.entries, 200);
}

/* 6th round: 20 -> 19, braked to 11, disturbed to 15 with output 0, resumed and fixed at 15: no reset */
static void watch_resume_after_brake(void)
{
    wstart(20, 0);
    drive_on(1);
    CHECK_EQ_U(wtick(20, true, true, false), 0);
    CHECK_EQ_U(wtick(19, true, true, false), 0);
    run_on = false;
    CHECK_EQ_U(wtick(11, true, true, false), 0);
    CHECK_EQ_U(wtick(15, false, true, false), 0);
    drive_on(1);
    int n = 0;
    uint8_t why = 0;
    while (!why && n < 400) {
        why = wtick(15, true, true, false);
        n++;
    }
    CHECK_EQ_U(why, DRIVE_BENCH_STOP_NO_PROGRESS);
    CHECK(n <= 300);
}

/* a disturbance away (13 -> 17) then a driven return to 15 counts */
static void watch_disturbance_return(void)
{
    wstart(13, 0);
    drive_on(1);
    CHECK_EQ_U(wtick(13, true, true, false), 0);
    CHECK_EQ_U(wtick(17, true, true, false), 0);
    CHECK_EQ_U(h.r, 17);
    CHECK_EQ_U(wtick(15, true, true, false), 0);
    CHECK(h.timer_us == 0);
}

/* 298 ms, then an output-0 tick enters the deadband, then a sag drives 2 ms: the timer reads 2 ms (13th round) */
static void watch_band_entry_resets(void)
{
    wstart(30, 12);
    drive_on(1);
    for (int k = 0; k < 298; k++) {
        CHECK_EQ_U(wtick(30, true, true, false), 0);
    }
    run_on = false;
    CHECK_EQ_U(wtick(12, false, true, false), 0);
    drive_on(1);
    CHECK_EQ_U(wtick(13, true, true, false), 0);
    CHECK_EQ_U(wtick(13, true, true, false), 0);
    CHECK_EQ_U(h.timer_us, 2000);
}

/* the previous trusted sample before the run: not eligible; 40, two CRC losses, 36 on the new run's first sample */
static void watch_previous_sample_outside_the_run(void)
{
    wstart(40, 0);
    CHECK_EQ_U(wtick(40, true, true, false), 0);
    run_on = false;
    (void)wtick(40, true, false, false); /* frames missing */
    (void)wtick(40, true, false, false);
    drive_on(1);
    CHECK_EQ_U(wtick(36, true, true, false), 0);
    CHECK_EQ_U(h.r, 36);
    CHECK(h.timer_us > 0); /* lowered, not reset */
}

/* the previous sample counted with the run valid but acquired before the run's first write: not eligible */
static void watch_previous_sample_before_the_write(void)
{
    wstart(30, 12);
    drive_on(1);
    CHECK_EQ_U(wtick(30, true, true, false), 0);
    run_since = now_us - 500; /* the same run, its first write after the previous sample's bundle start */
    h.prev_run_since = run_since;
    h.prev_lo = run_since - 1;
    CHECK_EQ_U(wtick(27, true, true, false), 0);
    CHECK(h.timer_us > 0);
    CHECK_EQ_U(h.r, 27);
}

/* a 2-tick correction: run written at +20 us, bundles at +20 and +1020 us -> the second sample is eligible */
static void watch_two_tick_correction(void)
{
    wstart(30, 12);
    now_us = 0;
    run_on = true;
    run_since = 1000 - 20; /* the next tick's bundle starts 20 us after the write */
    run_dir = 1;
    CHECK_EQ_U(wtick(30, true, true, false), 0); /* lo 1000 >= run_since but < run_since + 200 */
    uint64_t before = h.timer_us;
    CHECK(before > 0);
    CHECK_EQ_U(wtick(27, true, true, false), 0); /* eligible: 27 <= 30 - 2 */
    CHECK_EQ_U(h.timer_us, 0);
}

/* the 200 us eligibility on the current sample: the previous one in the same run (+20 us), the current one
   acquired +199 us (lowers only) or +200 us (eligible) after the run's first write (Codex A1b-2a round 1) */
static void watch_eligibility_window(void)
{
    for (int edge = 199; edge <= 200; edge++) {
        wstart(30, 12);
        bench_hold_tick t;
        memset(&t, 0, sizeof t);
        t.reported = true;
        t.window_us = 1000;
        t.applied_any = true;
        t.trusted_new = true;
        t.lo_known = true;
        t.run_valid = true;
        t.run_since = 10000;
        t.run_dir = 1;
        t.trust_cum = h.target - 30u;
        t.cum = t.trust_cum;
        t.lo = 10020; /* the previous sample: in the run, 20 us after its first write */
        bench_hold_count_entry(&h, true, t.trust_cum);
        CHECK_EQ_U(bench_hold_watch(&h, &t), 0);
        t.trust_cum = h.target - 27u;
        t.cum = t.trust_cum;
        t.lo = 10000u + (uint64_t)edge;
        CHECK_EQ_U(bench_hold_watch(&h, &t), 0);
        if (edge == 199) {
            CHECK(h.timer_us == 2000); /* not eligible: r lowered to 27, the time runs on */
            CHECK_EQ_U(h.r, 27);
        } else {
            CHECK(h.timer_us == 0); /* eligible: 27 <= 30 - 2 */
        }
    }
}

/* a 0x0000-only run: withheld output still counts outside the deadband, and the stop is 11 (independent round 2) */
static void watch_zero_frames_outside(void)
{
    wstart(16, 12);
    int n = 0;
    uint8_t why = 0;
    while (!why && n < 400) {
        why = wtick(16, false, false, true);
        n++;
    }
    CHECK_EQ_U(why, DRIVE_BENCH_STOP_KTH_ZERO_SUSPECT);
    CHECK(n >= 299 && n <= 301);
    /* a zero hold resting on raw 0: inside the deadband, no time */
    wstart(0, 12);
    for (int k = 0; k < 2000; k++) {
        CHECK_EQ_U(wtick(0, false, false, true), 0);
    }
}

/* the window adds once when both conditions hold (independent round 3 P2-1) */
static void watch_time_added_once(void)
{
    wstart(30, 12);
    drive_on(1);
    CHECK_EQ_U(wtick(30, true, true, false), 0);
    CHECK_EQ_U(h.timer_us, 1000);
}

/* driven 0x0000 frames over 4 ms -> 11 */
static void watch_driven_zero_run(void)
{
    wstart(30, 12);
    uint8_t why = 0;
    int n = 0;
    while (!why && n < 10) {
        why = wtick(30, true, false, true);
        n++;
    }
    CHECK_EQ_U(why, DRIVE_BENCH_STOP_KTH_ZERO_SUSPECT);
    CHECK_EQ_I(n, 5);
}

/* unreported ticks that added nothing take nothing out of the next report's window: a 0x0000 run with the output
   withheld, three unreported in-band ticks, then a report of a 4 ms window with a non-zero -> 1 + 4 = 5 ms > 4 ->
   11 (Codex A1b-2a round 4); and unreported ticks that did add are taken back out (round 3) */
static void watch_unreported_ticks(void)
{
    wstart(0, 12);
    bench_hold_tick t;
    memset(&t, 0, sizeof t);
    t.last_zero = true;
    t.cum = h.target;
    t.trust_cum = h.target;
    t.reported = true;
    t.window_us = 1000;
    t.applied_any = true;
    CHECK_EQ_U(bench_hold_watch(&h, &t), 0); /* zr 1 ms */
    t.reported = false;
    t.applied_any = false;
    for (int k = 0; k < 3; k++) {
        CHECK_EQ_U(bench_hold_watch(&h, &t), 0); /* nothing added */
    }
    t.reported = true;
    t.applied_any = true;
    t.window_us = 4000;
    CHECK_EQ_U(bench_hold_watch(&h, &t), DRIVE_BENCH_STOP_KTH_ZERO_SUSPECT);
    /* the other way: unreported ticks that did add (outside the deadband) */
    wstart(30, 12);
    memset(&t, 0, sizeof t);
    t.cum = t.trust_cum = h.target - 30u;
    t.applied_any = true;
    t.window_us = 1000;
    t.reported = false;
    (void)bench_hold_watch(&h, &t);
    (void)bench_hold_watch(&h, &t);
    CHECK_EQ_U(h.timer_us, 2000);
    t.reported = true;
    t.window_us = 3000; /* the HAL's window across the two unreported ticks and this one */
    (void)bench_hold_watch(&h, &t);
    CHECK_EQ_U(h.timer_us, 3000);
    /* the same for the driven 0x0000 run: two unreported driven ticks, then a 3 ms report -> 3 ms, not 5 (no 11) */
    wstart(0, 12);
    memset(&t, 0, sizeof t);
    t.last_zero = true;
    t.cum = t.trust_cum = h.target;
    t.applied_any = true;
    t.window_us = 1000;
    t.reported = false;
    CHECK_EQ_U(bench_hold_watch(&h, &t), 0);
    CHECK_EQ_U(bench_hold_watch(&h, &t), 0);
    t.reported = true;
    t.window_us = 3000;
    CHECK_EQ_U(bench_hold_watch(&h, &t), 0);
    CHECK_EQ_U(h.zr_us, 3000);
}

/* deadband entries wrap mod 65536 */
static void watch_entries_wrap(void)
{
    wstart(13, 12);
    h.entries = 0xFFFF;
    h.in_band = false;
    CHECK_EQ_U(wtick(12, false, true, false), 0);
    CHECK_EQ_U(h.entries, 0);
}

/* A1c decision 8 (Codex A1c-1 r1 P2-3): a moving entry is judged against the previous trusted sample's error, never
   the watch's r -- an exact arrival 14 -> 0 is evidence, a one-count slip 13 -> 12 into the band is not */
static void watch_moving_entry_evidence(void)
{
    wstart(30, 12);
    drive_on(1);
    CHECK_EQ_U(wtick(30, true, true, false), 0); /* the interval's first sample: no previous one in it */
    CHECK_EQ_U(wtick(14, true, true, false), 0);
    CHECK(h.progress); /* watch 3: the error fell by R or more */
    CHECK_EQ_U(wtick(0, true, true, false), 0);
    CHECK(h.progress); /* the exact arrival: in from out, moved the output's way, 14 smaller */
    CHECK_EQ_U(wtick(0, true, true, false), 0);
    CHECK(!h.progress); /* staying in the band is no evidence */

    /* r 14, the previous sample 13: the old r-based rule took 13 -> 12 as evidence */
    wstart(30, 12);
    drive_on(1);
    CHECK_EQ_U(wtick(30, true, true, false), 0);
    CHECK_EQ_U(wtick(14, true, true, false), 0); /* watch 3: r 14 */
    CHECK_EQ_U(wtick(13, true, true, false), 0); /* not R better than r: r stays 14 */
    CHECK_EQ_U(h.r, 14u);
    CHECK_EQ_U(wtick(12, true, true, false), 0);
    CHECK(!h.progress); /* 13 -> 12: in, but only one count smaller than the previous sample */

    /* r 0, the previous sample 14: the old r-based rule missed the return 14 -> 0 */
    wstart(30, 12);
    drive_on(1);
    CHECK_EQ_U(wtick(30, true, true, false), 0);
    CHECK_EQ_U(wtick(0, true, true, false), 0); /* in: r 0 */
    run_on = false;
    CHECK_EQ_U(wtick(14, false, true, false), 0); /* pushed off with no output: not eligible, r stays 0 */
    drive_on(1);
    CHECK_EQ_U(wtick(14, true, true, false), 0); /* the new interval's first sample */
    CHECK_EQ_U(h.r, 0u);
    CHECK_EQ_U(wtick(0, true, true, false), 0);
    CHECK(h.progress); /* back in from 14 on the same interval: evidence */
}

/* bench12: the output changes at most slew_e4_per_s a second; 0 leaves the law's output as it is; a sample the law
   cannot use still cuts it at once */
static void slew_limits_the_output_change(void)
{
    link_bench_hold c = cfg_default();
    c.slew_e4_per_s = 10000; /* 1.0 duty a second: 0.01 a 10 ms tick */
    start_at(c, 1000u, 500u); /* far from the target: the law asks the cap */
    float u = bench_hold_control(&h, true, true, 1000u, 10000u, 0.01f);
    CHECK(u > 0.0f && u <= 0.0100001f);
    float u2 = bench_hold_control(&h, true, true, 1000u, 20000u, 0.01f);
    CHECK(u2 > u && u2 <= 0.0200002f);
    CHECK_EQ_I((int)(bench_hold_control(&h, false, false, 1000u, 30000u, 0.01f) * 10000.0f), 0); /* unusable: 0 */
    (void)bench_hold_control(&h, true, true, 1000u, 40000u, 0.01f); /* back to 0.01 */
    h.integ = INFINITY; /* a non-finite state: 0 at once, not a slew down (Codex bench12 r1 P2) */
    h.cfg.ki = 1.0f;
    CHECK_EQ_I((int)(bench_hold_control(&h, true, true, 1000u, 50000u, 0.01f) * 10000.0f), 0);
    CHECK_EQ_I((int)(h.last_u * 10000.0f), 0);
    c.slew_e4_per_s = 0;
    start_at(c, 1000u, 500u);
    CHECK(bench_hold_control(&h, true, true, 1000u, 10000u, 0.01f) > 0.1f); /* no limit: the cap at once */
}

/* bench15: above the current limit the output's magnitude is cut in proportion, the overcurrent latch never needed;
   below it the output recovers at BENCH_HOLD_ILIM_RECOVER; 0 means no limit */
static void current_limit_cuts_the_output(void)
{
    link_bench_hold c = cfg_default();
    c.slew_e4_per_s = 0;
    c.current_limit_ma = 4000;
    start_at(c, 1000u, 500u); /* far from the target: the law asks the cap */
    float u0 = bench_hold_control_i(&h, true, true, 1000u, 10000u, 0.001f, 1.0f);
    CHECK(u0 > 0.1f); /* 1 A: the cap */
    float u = u0;
    for (int k = 0; k < 50; k++) { /* a held shaft at 40 A per duty: 6 A at the cap, settled at the 4 A limit */
        u = bench_hold_control_i(&h, true, true, 1000u, 11000u + (uint64_t)k * 1000u, 0.001f, 40.0f * u);
    }
    CHECK(fabsf(u - 0.1f) < 0.005f);
    for (int k = 0; k < 400; k++) { /* released to 1 A: back up at 0.5 duty/s */
        u = bench_hold_control_i(&h, true, true, 1000u, 70000u + (uint64_t)k * 1000u, 0.001f, 1.0f);
    }
    CHECK(u > u0 - 0.0001f);
    c.current_limit_ma = 0; /* no limit: 6 A leaves the output alone */
    start_at(c, 1000u, 500u);
    float v = 0.0f;
    for (int k = 0; k < 50; k++) {
        v = bench_hold_control_i(&h, true, true, 1000u, 10000u + (uint64_t)k * 1000u, 0.001f, 6.0f);
    }
    CHECK(v > 0.1f);
}

/* bench15: the integral goes back to 0 inside the deadband (lead 2026-12-02) */
static void integral_resets_in_band(void)
{
    link_bench_hold c = cfg_default();
    c.ki = 5.0f;
    c.slew_e4_per_s = 0;
    start_at(c, 0, 100); /* outside: the integral grows */
    for (int k = 0; k < 20; k++) {
        (void)bench_hold_control(&h, true, true, 0u, 1000u + (uint64_t)k * 1000u, 0.001f);
    }
    CHECK(h.integ != 0.0f);
    CHECK(bench_hold_control(&h, true, true, 100u, 30000u, 0.001f) == 0.0f); /* at the target */
    CHECK(h.integ == 0.0f);
}

/* bench15: a current rippling above the limit holds the cut near limit/current of the output the limit first met,
   it does not compound tick after tick (Codex bench15 r3 P2); the integral stops while limited (lead 2026-12-02) */
static void current_limit_ripple_and_windup(void)
{
    link_bench_hold c = cfg_default();
    c.slew_e4_per_s = 0;
    c.ki = 0.05f;
    c.current_limit_ma = 4000;
    start_at(c, 1000u, 500u);
    float u = 0.0f, lo = 1.0f, hi = 0.0f;
    float integ_at_limit = 0.0f;
    for (int k = 0; k < 1000; k++) { /* a held shaft: 40 A per duty, +/-0.7 A at 50 Hz */
        float i = 40.0f * fabsf(u) + 0.7f * sinf(6.2831853f * 50.0f * (float)k * 0.001f);
        u = bench_hold_control_i(&h, true, true, 1000u, 10000u + (uint64_t)k * 1000u, 0.001f, i);
        if (k == 300) {
            integ_at_limit = h.integ;
        }
        if (k >= 500) {
            lo = u < lo ? u : lo;
            hi = u > hi ? u : hi;
        }
    }
    CHECK(h.ilim_on);
    CHECK(hi < 0.11f && lo > 0.09f);       /* about 0.1 = 4 A / 40 A per duty, not falling away */
    CHECK(h.integ == integ_at_limit);      /* no windup while limited */
}

/* bench15b: a slew-0 wheel hold's output rises at the wheels' 2/s after it; the limit's first cut scales that applied
   output, not the law's request at the cap, so the current stays under the 5 A latch (Codex bench15 r5 P2) */
static void current_limit_first_cut_on_the_applied_output(void)
{
    link_bench_hold c = cfg_default();
    c.slew_e4_per_s = 0;
    c.kp = 50.0f;
    c.duty_max_e4 = 5000;
    c.current_limit_ma = 4000;
    start_at(c, 1000u, 500u);
    float applied = 0.0f, peak = 0.0f;
    for (int k = 0; k < 300; k++) { /* a held shaft: 40 A per duty */
        float i = 40.0f * fabsf(applied);
        bench_hold_note_applied(&h, applied);
        float u = bench_hold_control_i(&h, true, true, 1000u, 10000u + (uint64_t)k * 1000u, 0.001f, i);
        float up = applied + 0.002f; /* the wheels' 2/s rise; a cut passes at once */
        applied = fabsf(u) <= fabsf(applied) ? u : (u > up ? up : u);
        peak = 40.0f * fabsf(applied) > peak ? 40.0f * fabsf(applied) : peak;
    }
    CHECK(h.ilim_on);
    CHECK(peak < 5.0f);
    CHECK(applied > 0.08f && applied < 0.11f);
    CHECK(h.ilim_clamped); /* bench16: the law asks more than the limit gives */
    float u0 = bench_hold_control_i(&h, false, false, 1000u, 10000u + 300u * 1000u, 0.001f, 4.0f);
    CHECK(u0 == 0.0f && !h.ilim_clamped); /* a failed read: 0, not held by the limit (Codex bench16 r2 P2) */
}

/* bench16: the duty run's limiter (the hold's rule) -- the first cut on the applied output, then back up at most
   BENCH_HOLD_ILIM_RECOVER a second also while still on (a current between 75 % and 100 % of the limit) */
static void run_limiter_recovers_at_the_recovery_rate(void)
{
    bench_ilim s = {0};
    float cap = bench_ilim_cap(&s, 0.2f, 0.0f, 4.0f, 0.5f, 0.001f);
    CHECK(cap == 0.5f && !s.on);
    for (int k = 0; k < 50; k++) {
        cap = bench_ilim_cap(&s, 0.2f, 6.0f, 4.0f, 0.5f, 0.001f);
    }
    CHECK(s.on && cap < 0.14f);
    float prev = cap;
    for (int k = 0; k < 500; k++) {
        cap = bench_ilim_cap(&s, cap, 3.2f, 4.0f, 0.5f, 0.001f);
        CHECK(cap - prev <= BENCH_HOLD_ILIM_RECOVER * 0.001f + 1e-7f);
        prev = cap;
    }
    CHECK(s.on && cap > 0.14f);
}

int main(void)
{
    integral_resets_in_band();
    current_limit_ripple_and_windup();
    current_limit_first_cut_on_the_applied_output();
    run_limiter_recovers_at_the_recovery_rate();
    current_limit_cuts_the_output();
    slew_limits_the_output_change();
    targets();
    value_checks();
    watch_moving_entry_evidence();
    control_order();
    min_duty_only_toward_the_error();
    control_non_finite_resets();
    watch_steady_progress();
    watch_stalled_outside();
    watch_rounded_zero_outside();
    watch_rest_in_band();
    watch_noise_with_reversals();
    watch_fast_sag();
    watch_resume_after_brake();
    watch_disturbance_return();
    watch_band_entry_resets();
    watch_previous_sample_outside_the_run();
    watch_previous_sample_before_the_write();
    watch_two_tick_correction();
    watch_eligibility_window();
    watch_zero_frames_outside();
    watch_time_added_once();
    watch_driven_zero_run();
    watch_entries_wrap();
    watch_unreported_ticks();
    return fw_test_failures;
}
