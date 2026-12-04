/* kth_turns / lift_turns: the multi-turn counter with a configuration and its operating wrapper (lift multi-turn
   plan 2.1, 2.4, 2.6, 7). The bench wrapper keeps test_bench_kth.c unchanged. */
#include "fw/kth_turns.h"
#include "fw/crc.h"
#include "fw_test.h"

#define V KTH_CRC_G704_BYTES
#define MS 1000u

static const kth_turns_config OPS = {512u, 3000u, 512u, 3000u, 200u}; /* the provisional operating bounds */

static uint16_t fr(uint16_t raw)
{
    return (uint16_t)((uint16_t)(raw << 4) | crc4_kth7801(raw, V));
}

static uint8_t at(kth_turns *k, const kth_turns_config *c, uint16_t raw, uint64_t t)
{
    return kth_turns_tick(k, c, true, fr(raw), V, t, t, t, false);
}

static uint8_t none(kth_turns *k, const kth_turns_config *c, uint64_t now)
{
    return kth_turns_tick(k, c, false, 0, V, 0, 0, now, false);
}

static void lt(lift_turns *t, uint16_t raw, uint64_t time)
{
    lift_turns_tick(t, true, fr(raw), V, time, time, time);
}

static void test_the_configuration_is_honoured(void)
{
    const kth_turns_config slow = {256u, 1000u, 256u, 3000u, 200u};
    kth_turns k;
    kth_turns_reset(&k);
    at(&k, &OPS, 1000, 0);
    CHECK_EQ_U(at(&k, &OPS, 1300, 1 * MS), KTH_TURNS_TRUSTED); /* 300 a ms: within 512 */
    kth_turns_reset(&k);
    at(&k, &slow, 1000, 0);
    CHECK(at(&k, &slow, 1300, 1 * MS) & KTH_TURNS_LOST); /* over 256 */
    CHECK_EQ_U(k.cause, KTH_TURNS_CAUSE_STEP);
    kth_turns_reset(&k);
    at(&k, &slow, 1000, 0);
    CHECK(none(&k, &slow, 1001) & KTH_TURNS_LOST); /* gap 1 ms */
    CHECK_EQ_U(k.cause, KTH_TURNS_CAUSE_GAP);
    kth_turns_reset(&k);
    at(&k, &OPS, 1000, 0);
    CHECK(!(none(&k, &OPS, 3000) & KTH_TURNS_LOST)); /* gap 3 ms: not yet */
    CHECK(none(&k, &OPS, 3001) & KTH_TURNS_LOST);
    kth_turns_reset(&k);
    at(&k, &slow, 300, 0);
    CHECK_EQ_U(at(&k, &slow, 0, 1 * MS), 0); /* 300 from zero: not countable with zero_near 256 */
    kth_turns_reset(&k);
    at(&k, &OPS, 300, 0);
    CHECK_EQ_U(at(&k, &OPS, 0, 1 * MS), KTH_TURNS_COUNTED_ZERO);
}

static void test_twenty_turns_each_way(void)
{
    kth_turns k;
    kth_turns_reset(&k);
    uint16_t raw = 100;
    at(&k, &OPS, raw, 0);
    uint32_t ref = k.cum;
    uint64_t t = 0;
    for (int i = 0; i < 20 * 4096 / 400; i++) { /* 400 counts a ms, never landing on 0x0000 */
        t += MS;
        raw = (uint16_t)((raw + 400u) & 4095u);
        CHECK_EQ_U(at(&k, &OPS, raw, t), KTH_TURNS_TRUSTED);
    }
    CHECK_EQ_I(kth_turns_diff(k.cum, ref), 20 * 4096 / 400 * 400);
    for (int i = 0; i < 2 * (20 * 4096 / 400); i++) {
        t += MS;
        raw = (uint16_t)((raw + 4096u - 400u) & 4095u);
        CHECK_EQ_U(at(&k, &OPS, raw, t), KTH_TURNS_TRUSTED);
    }
    CHECK_EQ_I(kth_turns_diff(k.cum, ref), -(20 * 4096 / 400 * 400));
    CHECK(!k.lost);
    CHECK_EQ_U(k.peak_step, 400u);
    CHECK_EQ_U(k.interval_max, 1000u);
}

static void test_a_real_move_over_half_a_turn_reads_backwards(void)
{
    /* the premise's limit, fixed: with a bound that lets it through, +2,500 counts reads as -1,596 */
    const kth_turns_config wide = {4096u, 3000u, 512u, 3000u, 200u};
    kth_turns k;
    kth_turns_reset(&k);
    at(&k, &wide, 1000, 0);
    uint32_t ref = k.cum;
    CHECK_EQ_U(at(&k, &wide, 3500, 1 * MS), KTH_TURNS_TRUSTED);
    CHECK_EQ_I(kth_turns_diff(k.cum, ref), 2500 - 4096);
}

static void test_diagnostics_take_the_losing_intervals(void)
{
    kth_turns k;
    kth_turns_reset(&k);
    at(&k, &OPS, 1000, 0);
    at(&k, &OPS, 1100, 1 * MS);
    CHECK_EQ_U(k.peak_step, 100u);
    CHECK(at(&k, &OPS, 3000, 2 * MS) & KTH_TURNS_LOST); /* 1,900 in 1 ms: the losing step is not a counted speed */
    CHECK_EQ_U(k.peak_step, 100u);
    CHECK_EQ_U(k.interval_max, 1000u);
    kth_turns_reset(&k);
    at(&k, &OPS, 1000, 0);
    CHECK(at(&k, &OPS, 1010, 3500) & KTH_TURNS_LOST); /* a 3.5 ms interval loses and is recorded */
    CHECK_EQ_U(k.cause, KTH_TURNS_CAUSE_GAP);
    CHECK_EQ_U(k.interval_max, 3500u);
    kth_turns_reset(&k);
    at(&k, &OPS, 1000, 0);
    CHECK(none(&k, &OPS, 4200) & KTH_TURNS_LOST); /* no frame: the elapsed time at the loss */
    CHECK_EQ_U(k.interval_max, 4200u);
    kth_turns_reset(&k);
    at(&k, &OPS, 1000, 0);
    CHECK(kth_turns_tick(&k, &OPS, true, fr(1001), V, 1 * MS, 1 * MS, 1 * MS + 3001u, false) & KTH_TURNS_LOST); /* late */
    CHECK_EQ_U(k.cause, KTH_TURNS_CAUSE_GAP);
    CHECK_EQ_U(k.interval_max, 4001u);
}

static void test_boot_at_raw_zero(void)
{
    lift_turns t;
    lift_turns_init(&t, &OPS);
    lt(&t, 0, 1 * MS);
    CHECK(!lift_turns_count_valid(&t));
    CHECK(t.tentative);
    CHECK(!lift_turns_usable(&t));
    CHECK_EQ_U(t.zero_frames, 0u); /* never the first sample: not counted */
    lt(&t, 7, 2 * MS);
    CHECK(lift_turns_count_valid(&t) && lift_turns_usable(&t) && !t.tentative);
    CHECK_EQ_U(t.reported & 4095u, 7u);
    CHECK_EQ_U(t.origin, t.reported);
}

static void test_the_count_keeps_the_raw_phase(void)
{
    lift_turns t;
    lift_turns_init(&t, &OPS);
    uint16_t raw = 3000;
    uint64_t time = 0;
    lt(&t, raw, time);
    for (int i = 0; i < 100; i++) {
        time += MS;
        raw = (uint16_t)((raw + 300u) & 4095u);
        if (raw == 0) {
            raw = 1;
        }
        lt(&t, raw, time);
        CHECK(lift_turns_usable(&t));
        CHECK_EQ_U(t.reported & 4095u, raw);
    }
    /* a loss and a recovery: still congruent, and the reported count moves by the shortest phase correction */
    uint32_t before = t.reported;
    lift_turns_tick(&t, false, 0, V, 0, 0, time + 3001u);
    CHECK(!lift_turns_count_valid(&t));
    CHECK_EQ_U(t.epoch, 1u);
    CHECK_EQ_U(t.reported, before); /* held while lost */
    lt(&t, 2000, time + 10 * MS);
    lt(&t, 2010, time + 11 * MS);
    CHECK(lift_turns_usable(&t));
    CHECK_EQ_U(t.reported & 4095u, 2010u);
    /* the anchor's correction is the shortest; the recovery step itself is kept (Codex r17 P3) */
}

static void test_a_tentative_zero_holds_the_last_trusted_count(void)
{
    lift_turns t;
    lift_turns_init(&t, &OPS);
    lt(&t, 200, 0);
    uint32_t trusted = t.reported;
    lt(&t, 0, 1 * MS);
    CHECK(lift_turns_count_valid(&t));
    CHECK(!lift_turns_usable(&t));
    CHECK(t.tentative);
    CHECK_EQ_U(t.reported, trusted); /* the bench counter moved cum by -200; the report does not */
    CHECK_EQ_U(t.zero_frames, 1u);
    lt(&t, 4090, 2 * MS); /* resolved: re-anchored from 200 over 2 ms, -206 */
    CHECK(lift_turns_usable(&t) && !t.tentative);
    CHECK_EQ_I(kth_turns_diff(t.reported, trusted), -206);
    CHECK_EQ_U(t.reported & 4095u, 4090u);
    CHECK_EQ_U(t.zero_frames, 1u);
    CHECK_EQ_U(t.epoch, 0u);
}

static void test_a_far_zero_is_tentative_but_not_counted(void)
{
    lift_turns t;
    lift_turns_init(&t, &OPS);
    lt(&t, 2000, 0);
    uint32_t trusted = t.reported;
    lt(&t, 0, 1 * MS);
    CHECK(t.tentative);
    CHECK(lift_turns_usable(&t)); /* the counter did not take it */
    CHECK_EQ_U(t.zero_frames, 0u);
    CHECK_EQ_U(t.reported, trusted);
    lt(&t, 2001, 2 * MS);
    CHECK(!t.tentative);
}

static void test_zeros_only_for_longer_than_the_gap_lose_now(void)
{
    lift_turns t;
    lift_turns_init(&t, &OPS);
    lt(&t, 4, 0);
    lt(&t, 0, 1 * MS);
    lt(&t, 0, 2 * MS);
    lt(&t, 0, 3 * MS);
    CHECK(lift_turns_count_valid(&t)); /* 3 ms from the last trusted sample: not yet */
    lt(&t, 0, 3 * MS + 1u);
    CHECK(!lift_turns_count_valid(&t)); /* lost at this tick, without waiting for a non-zero frame */
    CHECK_EQ_U(t.k.cause, KTH_TURNS_CAUSE_ZERO);
    CHECK_EQ_U(t.epoch, 1u);
    CHECK_EQ_U(t.zero_frames, 3u); /* at most one a tick; none once lost */
    lt(&t, 0, 4 * MS);
    CHECK_EQ_U(t.epoch, 1u); /* one loss */
}

static void test_a_timely_non_zero_frame_resolves_before_the_zero_timeout(void)
{
    /* Codex r17 P2-1: 4090 @ 10, 0 @ 1010, 0 @ 2010, 6 @ 3010 consumed at 4000 -- 3,000 us between the trusted
       samples, 990 us old: re-anchored to +12 in the same epoch, not lost by the tentative timeout */
    lift_turns t;
    lift_turns_init(&t, &OPS);
    lift_turns_tick(&t, true, fr(4090), V, 10, 10, 10);
    uint32_t start = t.reported;
    lift_turns_tick(&t, true, fr(0), V, 1010, 1010, 1010);
    lift_turns_tick(&t, true, fr(0), V, 2010, 2010, 2010);
    lift_turns_tick(&t, false, 0, V, 0, 0, 3000);
    lift_turns_tick(&t, true, fr(6), V, 3010, 3010, 4000);
    CHECK(lift_turns_usable(&t));
    CHECK_EQ_U(t.epoch, 0u);
    CHECK_EQ_I(kth_turns_diff(t.reported, start), 12);
    /* without a resolving frame the timeout still loses at this tick, and a later 0x0000 is not counted */
    lift_turns_init(&t, &OPS);
    lift_turns_tick(&t, true, fr(4090), V, 10, 10, 10);
    lift_turns_tick(&t, true, fr(0), V, 1010, 1010, 1010);
    lift_turns_tick(&t, true, fr(0), V, 3011, 3011, 3011);
    CHECK(!lift_turns_count_valid(&t));
    CHECK_EQ_U(t.k.cause, KTH_TURNS_CAUSE_ZERO);
    CHECK_EQ_U(t.zero_frames, 1u);
}

static void test_the_consumption_limit_is_its_own_bound(void)
{
    /* Codex r17 P2-2: a 1 ms acquisition bound keeps the 3 ms consumption limit */
    const kth_turns_config fast = {512u, 1000u, 512u, 3000u, 200u};
    kth_turns k;
    kth_turns_reset(&k);
    kth_turns_tick(&k, &fast, true, fr(1000), V, 0, 0, 0, false);
    CHECK_EQ_U(kth_turns_tick(&k, &fast, true, fr(1100), V, 1000, 1000, 2200, false), KTH_TURNS_TRUSTED); /* 1.2 ms late */
    CHECK(!k.lost);
    CHECK(kth_turns_tick(&k, &fast, true, fr(1200), V, 2000, 2000, 5001, false) & KTH_TURNS_LOST); /* 3.001 ms late */
    CHECK_EQ_U(k.cause, KTH_TURNS_CAUSE_GAP);
}

static void test_the_count_age(void)
{
    /* v4 lift_count_age_us: the reported count's acquisition age at the report, saturated */
    lift_turns t;
    lift_turns_init(&t, &OPS);
    lift_turns_tick(&t, true, fr(100), V, 900, 900, 1000);
    CHECK_EQ_U(lift_turns_count_age_us(&t, 1000), 100u);
    lift_turns_tick(&t, true, fr(0), V, 1900, 1900, 2000); /* tentative: the trusted sample's age keeps growing */
    CHECK_EQ_U(lift_turns_count_age_us(&t, 2000), 1100u);
    CHECK_EQ_U(lift_turns_count_age_us(&t, 900u + 70000u), 0xFFFFu);
}

static void test_intervals_run_from_the_earlier_start_to_the_later_completion(void)
{
    /* Codex lift r20 P2: a bundle start is a lower bound of its latch and the completion an upper bound, so reads
       started 3,000 us apart, the later completing 3,020 us after the earlier started, may be 3,020 us between the
       latches -- the gap and the interval diagnostic take hi - the previous lo */
    kth_turns k;
    kth_turns_reset(&k);
    kth_turns_tick(&k, &OPS, true, fr(1000), V, 1000, 1010, 1010, false);
    CHECK(kth_turns_tick(&k, &OPS, true, fr(1100), V, 4000, 4020, 4020, false) & KTH_TURNS_LOST);
    CHECK_EQ_U(k.cause, KTH_TURNS_CAUSE_GAP);
    CHECK_EQ_U(k.interval_max, 3020u);
    kth_turns_reset(&k); /* the edge: completed exactly the gap after the previous start */
    kth_turns_tick(&k, &OPS, true, fr(1000), V, 1000, 1010, 1010, false);
    CHECK_EQ_U(kth_turns_tick(&k, &OPS, true, fr(1100), V, 3980, 4000, 4000, false), KTH_TURNS_TRUSTED);
    CHECK_EQ_U(k.interval_max, 3000u);
    /* Codex lift r21 P2-1: the step bound takes the lower bound lo - the previous hi -- reads [1000, 1015] and
       [2000, 2015] latched alike are 1,000 us apart, so 519 counts is over 512 a ms; 985 us allows 504 */
    kth_turns_reset(&k);
    kth_turns_tick(&k, &OPS, true, fr(1000), V, 1000, 1015, 1015, false);
    CHECK(kth_turns_tick(&k, &OPS, true, fr(1519), V, 2000, 2015, 2015, false) & KTH_TURNS_LOST);
    CHECK_EQ_U(k.cause, KTH_TURNS_CAUSE_STEP);
    kth_turns_reset(&k);
    kth_turns_tick(&k, &OPS, true, fr(1000), V, 1000, 1015, 1015, false);
    CHECK(kth_turns_tick(&k, &OPS, true, fr(1505), V, 2000, 2015, 2015, false) & KTH_TURNS_LOST);
    kth_turns_reset(&k);
    kth_turns_tick(&k, &OPS, true, fr(1000), V, 1000, 1015, 1015, false);
    CHECK_EQ_U(kth_turns_tick(&k, &OPS, true, fr(1504), V, 2000, 2015, 2015, false), KTH_TURNS_TRUSTED);
    CHECK_EQ_U(k.peak_step, 511u); /* 504 over 985 us: an upper bound of the speed */
    CHECK_EQ_U(k.interval_max, 1015u);
    kth_turns_reset(&k); /* overlapping reads: no time between them, so only a zero step */
    kth_turns_tick(&k, &OPS, true, fr(1000), V, 1000, 1015, 1015, false);
    CHECK_EQ_U(kth_turns_tick(&k, &OPS, true, fr(1000), V, 1010, 1020, 1020, false), KTH_TURNS_TRUSTED);
    CHECK(kth_turns_tick(&k, &OPS, true, fr(1001), V, 1015, 1020, 1020, false) & KTH_TURNS_LOST);
    kth_turns_reset(&k); /* a tentative 0x0000 is judged the same way */
    kth_turns_tick(&k, &OPS, true, fr(4090), V, 1000, 1010, 1010, false);
    CHECK(kth_turns_tick(&k, &OPS, true, fr(0), V, 4000, 4020, 4020, false) & KTH_TURNS_LOST);
    CHECK_EQ_U(k.cause, KTH_TURNS_CAUSE_GAP);
    kth_turns_reset(&k); /* and the step that recovers from a base */
    kth_turns_tick(&k, &OPS, true, fr(1000), V, 0, 0, 0, false);
    kth_turns_tick(&k, &OPS, true, fr(3000), V, 1000, 1000, 1000, false); /* lost (step), 3000 the base at 1000 */
    CHECK(k.lost);
    CHECK_EQ_U(kth_turns_tick(&k, &OPS, true, fr(3100), V, 3990, 4001, 4001, false), 0u); /* 3,001 us: a new base */
    CHECK(k.lost);
    CHECK_EQ_U(kth_turns_tick(&k, &OPS, true, fr(3150), V, 4990, 5000, 5000, false),
               KTH_TURNS_TRUSTED | KTH_TURNS_RECOVERED);
}

static void test_the_consumption_limit_counts_from_the_start(void)
{
    /* Codex lift r20 P2: late_us is measured from the bundle start, an upper bound of the frame's age */
    kth_turns k;
    kth_turns_reset(&k);
    kth_turns_tick(&k, &OPS, true, fr(1000), V, 0, 0, 0, false);
    CHECK_EQ_U(kth_turns_tick(&k, &OPS, true, fr(1100), V, 1000, 1200, 4000, false), KTH_TURNS_TRUSTED);
    kth_turns_reset(&k);
    kth_turns_tick(&k, &OPS, true, fr(1000), V, 0, 0, 0, false);
    CHECK(kth_turns_tick(&k, &OPS, true, fr(1100), V, 1000, 1200, 4001, false) & KTH_TURNS_LOST);
    CHECK_EQ_U(k.cause, KTH_TURNS_CAUSE_GAP);
    lift_turns t; /* the wrapper's count age and its timely-frame test take the start too */
    lift_turns_init(&t, &OPS);
    lift_turns_tick(&t, true, fr(100), V, 900, 950, 1000);
    CHECK_EQ_U(lift_turns_count_age_us(&t, 1000), 100u);
}

static void test_a_read_longer_than_the_bound_is_not_counted(void)
{
    /* Codex lift r23: the step bound's lower interval bound (lo - the previous hi) rests on every read being at most
       bundle_max_us long; a longer one is as if no frame came, and the gap judges it */
    kth_turns k;
    kth_turns_reset(&k);
    kth_turns_tick(&k, &OPS, true, fr(1000), V, 0, 10, 10, false);
    CHECK_EQ_U(kth_turns_tick(&k, &OPS, true, fr(1100), V, 1000, 1201, 1201, false), 0u);
    CHECK(!k.lost && k.trust_raw == 1000u);
    CHECK_EQ_U(kth_turns_tick(&k, &OPS, true, fr(1100), V, 2000, 2200, 2200, false), KTH_TURNS_TRUSTED); /* 200 */
    lift_turns t;
    lift_turns_init(&t, &OPS);
    lift_turns_tick(&t, true, fr(100), V, 0, 10, 10);
    lift_turns_tick(&t, true, fr(0), V, 1000, 1201, 1201); /* not consumed: not tentative either */
    CHECK(!t.tentative && lift_turns_usable(&t));
    CHECK_EQ_U(t.zero_frames, 0u);
}

int main(void)
{
    test_a_read_longer_than_the_bound_is_not_counted();
    test_intervals_run_from_the_earlier_start_to_the_later_completion();
    test_the_consumption_limit_counts_from_the_start();
    test_a_timely_non_zero_frame_resolves_before_the_zero_timeout();
    test_the_consumption_limit_is_its_own_bound();
    test_the_count_age();
    test_the_configuration_is_honoured();
    test_twenty_turns_each_way();
    test_a_real_move_over_half_a_turn_reads_backwards();
    test_diagnostics_take_the_losing_intervals();
    test_boot_at_raw_zero();
    test_the_count_keeps_the_raw_phase();
    test_a_tentative_zero_holds_the_last_trusted_count();
    test_a_far_zero_is_tentative_but_not_counted();
    test_zeros_only_for_longer_than_the_gap_lose_now();
    return fw_test_failures;
}
