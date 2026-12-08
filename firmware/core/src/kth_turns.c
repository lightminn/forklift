/* One KTH7801 axis's multi-turn travel counter and the lift's operating wrapper (fw/kth_turns.h, lift multi-turn plan
   2.1). The judgement is the bench image's bench_kth unchanged, with its three bounds taken from a configuration. */
#include "fw/kth_turns.h"

#include <string.h>

#include "fw/abs_axis.h"

int32_t kth_turns_diff(uint32_t a, uint32_t b)
{
    uint32_t d = a - b; /* both unsigned: no signed overflow at 0x7fffffff/0x80000000 */
    return d <= 0x7fffffffu ? (int32_t)d : -(int32_t)(~d) - 1;
}

void kth_turns_reset(kth_turns *k)
{
    memset(k, 0, sizeof *k);
}

/* The shortest 12-bit step from prev to raw (-2048..2047). */
static int32_t shortest(uint16_t raw, uint16_t prev)
{
    int32_t d = (int32_t)raw - (int32_t)prev;
    if (d >= 2048) {
        d -= 4096;
    } else if (d < -2048) {
        d += 4096;
    }
    return d;
}

static uint64_t magnitude(int32_t step)
{
    return (uint64_t)(step < 0 ? -(int64_t)step : step);
}

/* The interval between an earlier sample (lo0, hi0) and a frame (lo1, hi1): at most hi1 - lo0, at least lo1 - hi0
   (0 when the reads overlap). */
typedef struct {
    uint64_t hi;
    uint64_t lo;
} span;

static span between(uint64_t lo0, uint64_t hi0, uint64_t lo1, uint64_t hi1)
{
    span s = {hi1 - lo0, lo1 > hi0 ? lo1 - hi0 : 0u};
    return s;
}

/* A step of |step| counts is within the gap over the interval's upper bound and within the speed bound over its lower
   bound (Codex lift r20 P2, r21 P2-1). */
static bool step_ok(const kth_turns_config *c, int32_t step, span dt)
{
    return dt.hi <= c->gap_us && magnitude(step) * 1000u <= (uint64_t)c->step_per_ms * dt.lo;
}

/* Why a step failed: the interval, or the speed. */
static uint8_t step_cause(const kth_turns_config *c, uint64_t dt_us)
{
    return dt_us > c->gap_us ? KTH_TURNS_CAUSE_GAP : KTH_TURNS_CAUSE_STEP;
}

static void note_interval(kth_turns *k, uint64_t dt_us)
{
    if (dt_us > k->interval_max) {
        k->interval_max = dt_us;
    }
}

/* A counted step: its speed (counts a ms, over the interval's lower bound) and its interval (the upper bound). */
static void note_step(kth_turns *k, int32_t step, span dt)
{
    note_interval(k, dt.hi);
    if (dt.lo > 0u) {
        uint64_t speed = magnitude(step) * 1000u / dt.lo;
        if (speed > k->peak_step) {
            k->peak_step = speed > 0xffffffffu ? 0xffffffffu : (uint32_t)speed;
        }
    }
}

static uint8_t lose(kth_turns *k, uint8_t cause, uint64_t interval, bool base, uint16_t raw, uint64_t t,
                    uint64_t t_hi)
{
    k->lost = true;
    k->losses++;
    k->cause = cause;
    note_interval(k, interval);
    k->base_valid = base;
    k->base_raw = raw;
    k->base_t = t;
    k->base_hi = t_hi;
    return KTH_TURNS_LOST;
}

uint8_t kth_turns_lose(kth_turns *k, uint8_t cause, uint64_t interval)
{
    return k->have && !k->lost ? lose(k, cause, interval, false, 0, 0, 0) : 0u;
}

static void trust(kth_turns *k, uint16_t raw, uint64_t t, uint64_t t_hi)
{
    k->trust_raw = raw;
    k->trust_cum = k->cum;
    k->trust_t = t;
    k->trust_hi = t_hi;
    k->last_raw = raw;
    k->last_t = t;
    k->last_hi = t_hi;
    k->last_zero = false;
}

uint8_t kth_turns_tick(kth_turns *k, const kth_turns_config *c, bool fresh, uint16_t frame, kth_crc_variant v,
                       uint64_t t_lo, uint64_t t_hi, uint64_t now, bool zero_value)
{
    /* t_lo <= the latch <= t_hi (fw/kth_turns.h): ages from t_lo, intervals as spans (Codex lift r20 P2, r21 P2-1) */
    uint64_t t_acq = t_lo;
    uint16_t raw = 0;
    bool decoded = fresh && t_hi - t_lo <= c->bundle_max_us && kth7801_decode(frame, v, &raw);
    bool zero = raw == 0u && !zero_value; /* the 0x0000 exceptions below, unless 0 is read as a value (bench10) */
    if (decoded && now - t_lo > c->late_us) {
        /* consumed too late: never counted, never a base (bench console plan 4.2, independent review round 8) */
        return kth_turns_lose(k, KTH_TURNS_CAUSE_GAP, now - k->last_t);
    }
    if (decoded) {
        if (!k->have) {
            if (zero) {
                return 0u; /* a 0x0000 is never the first sample */
            }
            k->have = true;
            trust(k, raw, t_acq, t_hi);
            return KTH_TURNS_TRUSTED;
        }
        if (k->lost) {
            if (zero) {
                return 0u; /* no 0x0000 while lost: it can neither recover nor be a base */
            }
            if (k->base_valid) {
                int32_t step = shortest(raw, k->base_raw);
                span dt = between(k->base_t, k->base_hi, t_acq, t_hi);
                if (step_ok(c, step, dt)) {
                    k->lost = false;
                    k->base_valid = false;
                    k->cum += (uint32_t)step;
                    note_step(k, step, dt);
                    trust(k, raw, t_acq, t_hi);
                    return KTH_TURNS_TRUSTED | KTH_TURNS_RECOVERED;
                }
            }
            k->base_valid = true; /* the latest non-zero frame is the next comparison base */
            k->base_raw = raw;
            k->base_t = t_acq;
            k->base_hi = t_hi;
            return 0u;
        }
        if (zero) {
            if (k->last_raw > c->zero_near && k->last_raw < 4096u - c->zero_near) {
                decoded = false; /* not countable: as if no frame came (the gap judges it) */
            } else {
                int32_t step = shortest(0u, k->last_raw);
                span dt = between(k->last_t, k->last_hi, t_acq, t_hi);
                if (!step_ok(c, step, dt)) {
                    return lose(k, step_cause(c, dt.hi), dt.hi, false, 0, 0, 0);
                }
                note_interval(k, dt.hi);
                k->cum += (uint32_t)step; /* tentative until the next non-zero frame */
                k->last_raw = 0u;
                k->last_t = t_acq;
                k->last_hi = t_hi;
                k->last_zero = true;
                return KTH_TURNS_COUNTED_ZERO;
            }
        } else {
            /* re-anchored from the last trusted sample over the whole acquisition interval */
            int32_t step = shortest(raw, k->trust_raw);
            span dt = between(k->trust_t, k->trust_hi, t_acq, t_hi);
#if defined(FW_CORE_LIFT_MULTITURN)
            /* lift L2a-1 (plan 2.2): after counted 0x0000 frames the interval from the trusted sample may reach
               zero_hold_us; drive_config_valid bounds it so the lift cannot turn half a turn meanwhile */
            kth_turns_config held = *c;
            if (k->last_zero) {
                held.gap_us = c->zero_hold_us;
            }
            if (!step_ok(&held, step, dt)) {
#else
            if (!step_ok(c, step, dt)) {
#endif
                /* the detecting frame: the next base */
                return lose(k, step_cause(c, dt.hi), dt.hi, true, raw, t_acq, t_hi);
            }
            k->cum = k->trust_cum + (uint32_t)step;
            note_step(k, step, dt);
            trust(k, raw, t_acq, t_hi);
            return KTH_TURNS_TRUSTED;
        }
    }
    if (k->have && !k->lost && now - k->last_t > c->gap_us) {
        return lose(k, KTH_TURNS_CAUSE_GAP, now - k->last_t, false, 0, 0, 0); /* no countable frame for too long */
    }
    return 0u;
}

void lift_turns_init(lift_turns *t, const kth_turns_config *c)
{
    memset(t, 0, sizeof *t);
    t->cfg = *c;
}

bool lift_turns_count_valid(const lift_turns *t)
{
    return t->k.have && !t->k.lost;
}

bool lift_turns_usable(const lift_turns *t)
{
    return lift_turns_count_valid(t) && !t->k.last_zero;
}

void lift_turns_tick(lift_turns *t, bool fresh, uint16_t frame, kth_crc_variant v, uint64_t t_lo, uint64_t t_hi,
                     uint64_t now)
{
    kth_turns *k = &t->k;
    uint32_t losses = k->losses;
    uint16_t raw = 0;
    bool decoded = fresh && t_hi - t_lo <= t->cfg.bundle_max_us && kth7801_decode(frame, v, &raw);
    bool resolving = decoded && raw != 0u && now - t_lo <= t->cfg.late_us;
    /* only 0x0000 frames for longer than the gap: lost at this tick, without waiting for a non-zero frame (plan 2.4).
       A timely non-zero frame consumed this tick is judged first -- the core re-anchors it over the whole acquisition
       interval (Codex r17 P2-1); without one the timeout comes before the frame, so a lost count takes no 0x0000 */
#if defined(FW_CORE_LIFT_MULTITURN)
    if (!resolving && lift_turns_count_valid(t) && k->last_zero && now - k->trust_t > t->cfg.zero_hold_us) {
#else
    if (!resolving && lift_turns_count_valid(t) && k->last_zero && now - k->trust_t > t->cfg.gap_us) {
#endif
        kth_turns_lose(k, KTH_TURNS_CAUSE_ZERO, now - k->trust_t);
    }
    uint8_t bits = kth_turns_tick(k, &t->cfg, fresh, frame, v, t_lo, t_hi, now, false);
    if (decoded) {
        t->tentative = raw == 0u; /* the last consumed frame, counted or not */
    }
    if (bits & KTH_TURNS_COUNTED_ZERO) {
        t->zero_frames++;
    }
    t->epoch = (uint16_t)(t->epoch + (uint16_t)(k->losses - losses));
    if (bits & KTH_TURNS_TRUSTED) {
        if (!t->anchored) {
            t->anchor = (uint32_t)k->trust_raw - k->trust_cum; /* reported = the raw angle at the first sample */
            t->anchored = true;
            t->reported = k->cum + t->anchor;
            t->origin = t->reported;
        } else if (bits & KTH_TURNS_RECOVERED) {
            /* the turns lost meanwhile are unknown: the shortest correction that puts the phase back on the raw */
            int32_t off = shortest(k->trust_raw, (uint16_t)((k->cum + t->anchor) & 4095u));
            t->anchor += (uint32_t)off;
        }
    }
    if (lift_turns_usable(t)) {
        t->reported = k->cum + t->anchor;
    }
}

uint16_t lift_turns_peak_step(const lift_turns *t)
{
    return t->k.peak_step > 0xffffu ? 0xffffu : (uint16_t)t->k.peak_step;
}

uint16_t lift_turns_count_age_us(const lift_turns *t, uint64_t now)
{
    if (!t->k.have || now < t->k.trust_t) {
        return 0xffffu;
    }
    uint64_t age = now - t->k.trust_t;
    return age > 0xffffu ? 0xffffu : (uint16_t)age;
}

uint16_t lift_turns_interval_max_us(const lift_turns *t)
{
    return t->k.interval_max > 0xffffu ? 0xffffu : (uint16_t)t->k.interval_max;
}
