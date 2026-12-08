/* One KTH7801 axis's multi-turn travel counter, every build (lift multi-turn plan 2.1, generalised from the bench
   image's bench_kth with the three bounds as a configuration).

   The 12-bit angle is unwrapped frame by frame into a 32-bit modular count. A 0x0000 frame passes the CRC and is
   also what a MISO stuck low reads, so it is counted only near the sensor's zero and only tentatively: the next
   non-zero frame re-anchors the count from the last trusted (non-zero) sample. Every interval is measured on the
   frames' acquisition times, never on the tick that consumed them. A frame comes with two: t_lo <= its latch <= t_hi
   (the operating image: its SPI bundle's start and completion; the bench: both the completion). A sample keeps both.
   The gap, the consumption limit, the ages and interval_max take the upper bound of a time -- an interval from the
   earlier t_lo to the later t_hi, an age from t_lo to now (Codex lift r20 P2); the step bound and peak_step take the
   lower bound of an interval, the later t_lo minus the earlier t_hi, so a step over the speed bound is never accepted
   for a read that took time (Codex lift r21 P2-1).

   lift_turns is the operating wrapper: the phase-preserving reported count, the tentative state, the 0x0000 counter,
   the loss epoch and the diagnostics the STATE tail carries (plan 2.1, 2.4, 2.6). */
#ifndef FW_KTH_TURNS_H
#define FW_KTH_TURNS_H

#include <stdbool.h>
#include <stdint.h>

#include "fw/crc.h"

typedef struct {
    uint32_t step_per_ms; /* counts a ms: the step bound */
    uint32_t gap_us;      /* no countable frame for longer, or a frame older than this: the count is lost */
    uint32_t zero_near;   /* a 0x0000 frame is countable only this close to the sensor's zero */
    uint32_t late_us;     /* a frame consumed longer than this after its acquisition is never counted (plan 2.4:
                             its own bound, 3 ms, whatever gap_us is -- Codex r17 P2-2) */
    uint32_t bundle_max_us; /* a read longer than this (t_hi - t_lo) is never counted -- as if no frame came: the
                               step bound's lower interval bound (lo - the previous hi) is the true interval less at
                               most two of these (lift multi-turn plan 2.2, Codex lift r23) */
#if defined(FW_CORE_LIFT_MULTITURN)
    uint32_t zero_hold_us; /* lift L2a-1 (plan 2.2): only 0x0000 frames for longer than this loses the lift count
                              (gap_us without the multi-turn lift): a slow lift rests on raw 0 for ~3 ms a pass */
#endif
} kth_turns_config;

/* kth_turns_tick result bits */
#define KTH_TURNS_COUNTED_ZERO 0x01u /* a 0x0000 frame counted (tentative) */
#define KTH_TURNS_TRUSTED 0x02u      /* a non-zero frame counted: the count re-anchored on it */
#define KTH_TURNS_LOST 0x04u         /* the count was lost this tick */
#define KTH_TURNS_RECOVERED 0x08u    /* the first normal step after a loss (with TRUSTED) */

/* last loss cause (STATE lift_status bits 6-7) */
#define KTH_TURNS_CAUSE_NONE 0u
#define KTH_TURNS_CAUSE_STEP 1u /* a step over the bound */
#define KTH_TURNS_CAUSE_GAP 2u  /* no countable frame for longer than the gap, or a frame consumed too late */
#define KTH_TURNS_CAUSE_ZERO 3u /* only 0x0000 frames for longer than the gap (lift_turns) */

typedef struct {
    bool have;     /* a trusted sample exists: the count is no longer none_yet */
    bool lost;     /* lost until a normal non-zero step from the comparison base */
    bool base_valid;
    uint16_t base_raw; /* while lost: the latest non-zero frame, the base the next one is judged from */
    uint64_t base_t;   /* each sample's t_lo, and its t_hi beside it */
    uint64_t base_hi;
    uint16_t trust_raw; /* the last counted non-zero frame */
    uint32_t trust_cum;
    uint64_t trust_t;
    uint64_t trust_hi;
    uint16_t last_raw; /* the last counted frame, zero or not */
    uint64_t last_t;
    uint64_t last_hi;
    bool last_zero; /* the last counted frame was 0x0000 (the count is tentative) */
    uint32_t cum;   /* modular: read differences with kth_turns_diff */
    uint32_t losses; /* loss events since boot (modular): a run compares it with its value at the ARM */
    /* diagnostics since boot (plan 2.1): measured by this counter, so never evidence for the speed premise */
    uint8_t cause;         /* KTH_TURNS_CAUSE_* of the last loss */
    uint32_t peak_step;    /* the fastest counted step over its interval's lower bound, counts a ms (rounded down) */
    uint64_t interval_max; /* the longest acquisition interval: counted, loss-causing, or elapsed at a gap loss */
} kth_turns;

void kth_turns_reset(kth_turns *k);

/* One control tick. fresh: a frame was consumed this tick, latched between t_lo and t_hi (64-bit, t_lo <= t_hi <= now).
   Returns KTH_TURNS_* bits. zero_value: a decoded 0x0000 is the value 0 like any other frame (bench10). */
uint8_t kth_turns_tick(kth_turns *k, const kth_turns_config *c, bool fresh, uint16_t frame, kth_crc_variant v,
                       uint64_t t_lo, uint64_t t_hi, uint64_t now, bool zero_value);

/* Lose the count now with the given cause (the wrapper's 0x0000-only gap). No effect while already lost. */
uint8_t kth_turns_lose(kth_turns *k, uint8_t cause, uint64_t interval);

/* a - b as a signed difference of two modular counts (both converted to unsigned before the subtraction). */
int32_t kth_turns_diff(uint32_t a, uint32_t b);

typedef struct {
    kth_turns k;
    kth_turns_config cfg;
    bool anchored;     /* the reported count has an anchor (from the first trusted sample) */
    uint32_t anchor;   /* reported = cum + anchor while usable: congruent to the last trusted raw mod 4096 */
    uint32_t reported; /* the last reported count (held while not usable) */
    uint32_t origin;   /* L1: the first trusted reported count */
    bool tentative;    /* the last consumed (decoded) frame was 0x0000 */
    uint16_t zero_frames; /* counted 0x0000 frames since boot (modular), at most one a tick */
    uint16_t epoch;       /* loss events since boot (modular) */
} lift_turns;

void lift_turns_init(lift_turns *t, const kth_turns_config *c);
void lift_turns_tick(lift_turns *t, bool fresh, uint16_t frame, kth_crc_variant v, uint64_t t_lo, uint64_t t_hi,
                     uint64_t now);
bool lift_turns_count_valid(const lift_turns *t);
bool lift_turns_usable(const lift_turns *t);
/* the STATE tail values (u16 saturated where the contract says so) */
uint16_t lift_turns_peak_step(const lift_turns *t);
uint16_t lift_turns_interval_max_us(const lift_turns *t);
/* v4 lift_count_age_us: now minus the t_lo of the trusted sample the reported count rests on (an upper bound of its
   age), saturated at 0xFFFF; 0xFFFF before the first trusted sample */
uint16_t lift_turns_count_age_us(const lift_turns *t, uint64_t now);

#endif
