/* Bench image: a hold run's target, control and progress watch (fw/bench_hold.h, plan 4.3 A1b-2 decisions 2-7). */
#include "fw/bench_hold.h"

#if defined(FW_CORE_BENCH)

#include <math.h>
#include <string.h>

#include "fw/bench_kth.h"
#include "fw/drive.h"

#define TWO_PI_F 6.28318530717958647692f

/* rad of the source's shaft per count: the KTH sensor shaft at 4096, the MT motor shaft at its own CPR (A1c 5) */
static float rad_per_count(const bench_hold *h)
{
    return TWO_PI_F / (float)h->cfg.cpr;
}

bool bench_hold_values_ok(const link_bench_hold *c, uint16_t axis_duty_max_e4)
{
    if (!isfinite(c->kp) || !isfinite(c->ki) || !isfinite(c->kd)) {
        return false;
    }
    if (!(c->kp > 0.0f && c->kp <= 100.0f) || !(c->ki >= 0.0f && c->ki <= 1000.0f) ||
        !(c->kd >= 0.0f && c->kd <= 10.0f)) {
        return false;
    }
    if (c->duty_max_e4 < 1u || c->duty_max_e4 > axis_duty_max_e4 || c->min_duty_e4 > c->duty_max_e4) {
        return false;
    }
    if (c->valid_after_echo_ms == 0 || c->deadband_counts > 512u || c->target_kind > BENCH_HOLD_TARGET_REL) {
        return false;
    }
    if (c->source == DRIVE_BENCH_SOURCE_MT) {
        /* the MT count is relative: no zero, no absolute target; its CPR is the host's motor shaft value */
        if (c->cpr == 0u || c->target_kind == BENCH_HOLD_TARGET_ZERO || c->target_kind == BENCH_HOLD_TARGET_ABS) {
            return false;
        }
    } else if (c->cpr != BENCH_HOLD_CPR) {
        return false;
    }
    if (c->target_kind == BENCH_HOLD_TARGET_ABS && (c->target_value < 0 || c->target_value > 4095)) {
        return false;
    }
    if (c->target_kind == BENCH_HOLD_TARGET_REL &&
        (c->target_value <= -(int32_t)(1 << 30) || c->target_value >= (int32_t)(1 << 30))) {
        return false;
    }
    if ((c->target_kind == BENCH_HOLD_TARGET_ZERO || c->target_kind == BENCH_HOLD_TARGET_HERE) &&
        c->target_value != 0) {
        return false;
    }
    if (c->current_limit_ma > 20000u) {
        return false; /* bench15: at most 20 A, past any channel's latch */
    }
    return true;
}

/* The shortest way from raw a to raw b on 4096 counts: exactly half a turn is -2048 (the counter's convention). */
static int32_t shortest(uint16_t from, uint16_t to)
{
    int32_t d = ((int32_t)to - (int32_t)from) & 0xFFF;
    return d >= 2048 ? d - 4096 : d;
}

uint32_t bench_hold_target(uint8_t kind, int32_t value, uint16_t raw, uint32_t cum)
{
    switch (kind) {
    case BENCH_HOLD_TARGET_ZERO:
        return cum + (uint32_t)shortest(raw, 0);
    case BENCH_HOLD_TARGET_ABS:
        return cum + (uint32_t)shortest(raw, (uint16_t)value);
    case BENCH_HOLD_TARGET_REL:
        return cum + (uint32_t)value;
    default:
        return cum; /* here */
    }
}

static uint32_t abs_err(const bench_hold *h, uint32_t cum)
{
    int32_t e = bench_kth_diff(h->target, cum);
    return e < 0 ? (uint32_t)(-(int64_t)e) : (uint32_t)e;
}

void bench_hold_start(bench_hold *h, const link_bench_hold *c, uint16_t raw, uint32_t cum, uint64_t trust_t,
                      bool lo_known, uint64_t lo)
{
    memset(h, 0, sizeof *h);
    h->cfg = *c;
    h->target = bench_hold_target(c->target_kind, c->target_value, raw, cum);
    h->rate_have = true;
    h->rate_cum = cum;
    h->rate_t = trust_t;
    h->r = abs_err(h, cum);
    h->in_band = h->r <= c->deadband_counts;
    h->prev_in = h->in_band;
    h->prev_cum = cum;
    h->prev_lo_known = lo_known;
    h->prev_lo = lo;
    h->prev_run_valid = false; /* no output before the run's first HOLD */
}

bool bench_hold_same(const bench_hold *h, const link_bench_hold *c)
{
    const link_bench_hold *a = &h->cfg;
    return a->run_id == c->run_id && a->axis == c->axis && a->source == c->source &&
           a->target_kind == c->target_kind && a->target_value == c->target_value && a->cpr == c->cpr &&
           memcmp(&a->kp, &c->kp, sizeof a->kp) == 0 && memcmp(&a->ki, &c->ki, sizeof a->ki) == 0 &&
           memcmp(&a->kd, &c->kd, sizeof a->kd) == 0 && a->deadband_counts == c->deadband_counts &&
           a->duty_max_e4 == c->duty_max_e4 && a->min_duty_e4 == c->min_duty_e4 && a->sign == c->sign &&
           a->slew_e4_per_s == c->slew_e4_per_s && a->current_limit_ma == c->current_limit_ma;
}

static float hold_law(bench_hold *h, bool usable, bool trusted_new, uint32_t trust_cum, uint64_t trust_t, float dt_s);

/* bench12: the controller's output changes at most slew_e4_per_s a second (0: as the law gives it); a sample the law
   cannot use (no count, a loss, a non-finite state) still cuts the output at once */
float bench_hold_control(bench_hold *h, bool usable, bool trusted_new, uint32_t trust_cum, uint64_t trust_t,
                         float dt_s)
{
    return bench_hold_control_i(h, usable, trusted_new, trust_cum, trust_t, dt_s, 0.0f);
}

float bench_ilim_cap(bench_ilim *s, float applied, float current_a, float limit_a, float cap_max, float dt_s)
{
    if (!s->init) {
        s->cap = cap_max;
        s->filt = isfinite(current_a) ? fabsf(current_a) : 0.0f;
        s->init = true;
    }
    if (dt_s <= 0.0f || !isfinite(current_a)) {
        return s->cap;
    }
    s->filt += dt_s / (BENCH_HOLD_ILIM_TAU_S + dt_s) * (fabsf(current_a) - s->filt);
    if (!s->on && s->filt > limit_a) {
        s->on = true;
        float scaled = fabsf(applied) * limit_a / s->filt;
        s->cap = scaled < s->cap ? scaled : s->cap;
    } else if (s->on && s->filt < BENCH_HOLD_ILIM_RELEASE * limit_a) {
        s->on = false;
    }
    if (s->on) {
        /* down with the excess; back up (a current below the limit) at most the recovery rate, so the output never
           rises past 0.5 duty/s after a cut (Codex bench16 r1 P2: 5 x (4 - 3) A rose at 5/s) */
        float delta = -BENCH_HOLD_ILIM_GAIN * (s->filt - limit_a) * dt_s;
        float up = BENCH_HOLD_ILIM_RECOVER * dt_s;
        s->cap += delta > up ? up : delta;
    } else {
        s->cap += BENCH_HOLD_ILIM_RECOVER * dt_s;
    }
    s->cap = s->cap < 0.0f ? 0.0f : (s->cap > cap_max ? cap_max : s->cap);
    return s->cap;
}

void bench_hold_note_applied(bench_hold *h, float applied)
{
    if (h->cfg.slew_e4_per_s == 0u && isfinite(applied)) {
        h->last_u = applied;
    }
}

float bench_hold_control_i(bench_hold *h, bool usable, bool trusted_new, uint32_t trust_cum, uint64_t trust_t,
                           float dt_s, float current_a)
{
    float u = hold_law(h, usable, trusted_new, trust_cum, trust_t, dt_s);
    if (!usable || !isfinite(u)) {
        h->last_u = 0.0f;
        h->ilim_clamped = false; /* the output is 0, not held by the limit (Codex bench16 r2 P2) */
        return 0.0f;
    }
    if (h->cfg.slew_e4_per_s != 0u && dt_s > 0.0f) {
        float step = (float)h->cfg.slew_e4_per_s / 10000.0f * dt_s;
        if (u > h->last_u + step) {
            u = h->last_u + step;
        } else if (u < h->last_u - step) {
            u = h->last_u - step;
        }
    }
    if (h->cfg.current_limit_ma != 0u && dt_s > 0.0f && isfinite(current_a)) {
        /* bench15: the hold's own current limit, below the 5 A overcurrent latch (which stays) */
        float cap = (float)h->cfg.duty_max_e4 / 10000.0f;
        if (!h->ilim_init) {
            h->ilim_cap = cap;
            h->i_filt = fabsf(current_a);
            h->ilim_init = true;
        }
        h->i_filt += dt_s / (BENCH_HOLD_ILIM_TAU_S + dt_s) * (fabsf(current_a) - h->i_filt);
        float lim = (float)h->cfg.current_limit_ma / 1000.0f;
        if (!h->ilim_on && h->i_filt > lim) {
            /* the limit met: one cut in proportion (limit / current) of the output applied last, then the cap tracks
               the current below */
            h->ilim_on = true;
            float scaled = fabsf(h->last_u) * lim / h->i_filt;
            h->ilim_cap = scaled < h->ilim_cap ? scaled : h->ilim_cap;
        } else if (h->ilim_on && h->i_filt < BENCH_HOLD_ILIM_RELEASE * lim) {
            h->ilim_on = false; /* well below: back up at the recovery rate */
        }
        if (h->ilim_on) {
            /* the cap moves with the excess (an integral on current - limit), so the current settles at the limit
               and a ripple about it only wobbles the cap; the per-tick proportional re-cut compounded on ripple
               (Codex bench15 r3 P2) */
            h->ilim_cap -= BENCH_HOLD_ILIM_GAIN * (h->i_filt - lim) * dt_s;
            h->ilim_cap = h->ilim_cap < 0.0f ? 0.0f : (h->ilim_cap > cap ? cap : h->ilim_cap);
        } else {
            h->ilim_cap += BENCH_HOLD_ILIM_RECOVER * dt_s;
            h->ilim_cap = h->ilim_cap > cap ? cap : h->ilim_cap;
        }
        h->ilim_clamped = fabsf(u) > h->ilim_cap;
        u = u > h->ilim_cap ? h->ilim_cap : (u < -h->ilim_cap ? -h->ilim_cap : u);
    } else {
        h->ilim_clamped = false;
    }
    h->last_u = u;
    return u;
}

static float hold_law(bench_hold *h, bool usable, bool trusted_new, uint32_t trust_cum, uint64_t trust_t, float dt_s)
{
    if (!usable) {
        return 0.0f; /* a tentative 0x0000, no count or a loss: no output and no state update (decision 5) */
    }
    if (trusted_new) {
        /* the rate on the samples' own acquisition times, never the consuming ticks' (independent review P1-4) */
        if (h->rate_have && trust_t > h->rate_t) {
            float dt = (float)(trust_t - h->rate_t);
            float raw = (float)bench_kth_diff(trust_cum, h->rate_cum) * rad_per_count(h) / (dt * 1e-6f);
            float alpha = dt / (BENCH_HOLD_TAU_US + dt);
            h->rate += alpha * (raw - h->rate);
        }
        h->rate_have = true;
        h->rate_cum = trust_cum;
        h->rate_t = trust_t;
    }
    const link_bench_hold *c = &h->cfg;
    int32_t e = bench_kth_diff(h->target, trust_cum);
    uint32_t ae = e < 0 ? (uint32_t)(-(int64_t)e) : (uint32_t)e;
    if (ae <= c->deadband_counts) {
        /* inside the deadband: no minimum duty, no D. bench15 (lead 2026-12-02): the integral -- the push that grew
           while the shaft stuck -- goes back to 0, so it cannot carry a stale push out the other side (Codex
           stiction review P2); in the stiction model it removed the cycles the neighbouring gains still had */
        h->integ = 0.0f;
        return 0.0f;
    }
    float cap = (float)c->duty_max_e4 / 10000.0f;
    float er = (float)e * rad_per_count(h);
    /* bench15 (lead 2026-12-02, hold_L_20261202_220833): at the current limit the integral stops growing -- a
       held shaft no longer winds it up to the latch, nor flings the shaft when let go */
    float integ = h->ilim_on ? h->integ : h->integ + c->ki * er * dt_s;
    if (!isfinite(integ) || !isfinite(h->rate)) {
        h->integ = 0.0f; /* checked before the clamp turns an infinity into the cap (Codex A1b-2a round 1) */
        return NAN;      /* bench12: the wrapper cuts at once, never slews down (Codex bench12 r1 P2) */
    }
    integ = integ > cap ? cap : (integ < -cap ? -cap : integ);
    float q = c->kp * er + integ - c->kd * h->rate;
    if (!isfinite(q)) {
        h->integ = 0.0f;
        return NAN; /* bench12: cut at once */
    }
    h->integ = integ;
    float min = (float)c->min_duty_e4 / 10000.0f;
    bool toward = (q > 0.0f && e > 0) || (q < 0.0f && e < 0);
    if (toward && fabsf(q) < min) {
        q = q > 0.0f ? min : -min; /* the minimum duty only toward the error (independent review P1-4) */
    }
    q = q > cap ? cap : (q < -cap ? -cap : q);
    return (float)c->sign * q;
}

void bench_hold_count_entry(bench_hold *h, bool trusted_new, uint32_t trust_cum)
{
    if (!trusted_new) {
        return;
    }
    bool in = abs_err(h, trust_cum) <= h->cfg.deadband_counts;
    if (in && !h->in_band) {
        h->entries++;
    }
    h->in_band = in;
}

uint8_t bench_hold_watch(bench_hold *h, const bench_hold_tick *t)
{
    uint32_t db = h->cfg.deadband_counts;
    uint32_t now_err = abs_err(h, t->last_zero ? t->cum : t->trust_cum); /* tentative when the last frame was 0 */
    /* a reported window covers the unreported ticks since the last report: only what they did not already add counts
       (Codex A1b-2a rounds 3-4). The report does not say where in its window a non-zero was, so a window across a
       reset may add time from before the reset: an earlier stop, accepted (round 5; the board reports every tick). */
    uint64_t wt = t->window_us, wz = t->window_us;
    if (t->reported) {
        wt = wt > h->fb_timer_us ? wt - h->fb_timer_us : 0u;
        wz = wz > h->fb_zr_us ? wz - h->fb_zr_us : 0u;
        h->fb_timer_us = h->fb_zr_us = 0;
    }
    /* time: the window when a non-zero may have been active or the error is outside the deadband (decision 7) */
    if (t->applied_any || now_err > db) {
        h->timer_us += wt;
        if (!t->reported) {
            h->fb_timer_us += wt;
        }
    }
    if (t->last_zero) {
        if (t->applied_any) {
            h->zr_us += wz;
            if (!t->reported) {
                h->fb_zr_us += wz;
            }
        }
    } else {
        h->zr_us = 0;
        h->fb_zr_us = 0;
    }
    h->progress = false;
    if (t->trusted_new) {
        uint32_t a = abs_err(h, t->trust_cum);
        int32_t e = bench_kth_diff(h->target, t->trust_cum);
        bool in = a <= db;
        h->trusted_seen = true;
        bool timing = t->run_valid && t->lo_known && h->prev_lo_known && h->prev_run_valid &&
                      h->prev_run_since == t->run_since && h->prev_lo >= t->run_since &&
                      t->lo >= t->run_since + BENCH_HOLD_ELIGIBLE_US;
        bool eligible = timing && e != 0 && (e > 0 ? 1 : -1) == t->run_dir;
        /* A1c decision 8: a moving entry -- the previous trusted sample out, this one in, moved the output's way, the
           error R or more smaller than that previous sample's (never the watch's r), on the same output interval; the
           error's own sign is not needed (an exact arrival has none) -- Codex A1c-1 r1 P2-3 */
        int32_t moved = bench_kth_diff(t->trust_cum, h->prev_cum);
        uint32_t prev_a = abs_err(h, h->prev_cum);
        bool moving_entry = in && !h->prev_in && timing && moved != 0 && (moved > 0 ? 1 : -1) == t->run_dir &&
                            (int64_t)a <= (int64_t)prev_a - BENCH_HOLD_R;
        if (moving_entry) {
            h->progress = true;
        }
        if (in) {
            h->timer_us = h->fb_timer_us = 0; /* 1: the target reached, eligible or not */
            h->r = a;
            h->trusted_seen = false;
        } else if (!eligible) {
            if (a < h->r) {
                h->r = a; /* 2: lower only */
            }
        } else if ((int64_t)a <= (int64_t)h->r - BENCH_HOLD_R) {
            h->timer_us = h->fb_timer_us = 0; /* 3 */
            h->r = a;
            h->trusted_seen = false;
            h->progress = true;
        } else if ((int64_t)a >= (int64_t)h->r + 2 * BENCH_HOLD_R) {
            h->r = a; /* 4: moved away; the return will count */
        }
        h->prev_in = in;
        h->prev_cum = t->trust_cum;
        h->prev_lo_known = t->lo_known;
        h->prev_lo = t->lo;
        h->prev_run_valid = t->run_valid;
        h->prev_run_since = t->run_since;
    }
    if (h->zr_us > BENCH_HOLD_ZERO_RUN_US) {
        return DRIVE_BENCH_STOP_KTH_ZERO_SUSPECT;
    }
    if (h->timer_us >= BENCH_HOLD_WATCH_US) {
        return h->trusted_seen || t->mt ? DRIVE_BENCH_STOP_NO_PROGRESS : DRIVE_BENCH_STOP_KTH_ZERO_SUSPECT;
    }
    return 0;
}

#endif /* FW_CORE_BENCH */
