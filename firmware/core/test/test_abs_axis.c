#include "fw/abs_axis.h"
#include "fw_test.h"

#define TWO_PI 6.28318530717958647692

/* synthetic configuration */
static abs_axis_config base_config(void)
{
    abs_axis_config c = {.crc = KTH_CRC_G704_BYTES,
                         .zero_offset_rad = 0.0f,
                         .sign = 1,
                         .sensor_per_joint = 1.0f,
                         .min_joint = -1.0f,
                         .max_joint = 1.0f,
                         .invalid_limit = 3};
    return c;
}

/* Frame = 12-bit angle << 4 | CRC; 0x0FF2 is the datasheet's example word. */
static uint16_t frame(uint16_t angle12)
{
    return (uint16_t)((angle12 << 4) | crc4_kth7801(angle12, KTH_CRC_G704_BYTES));
}

static void decodes_datasheet_word(void)
{
    uint16_t angle = 0;
    CHECK(kth7801_decode(0x0FF2, KTH_CRC_G704_BYTES, &angle));
    CHECK_EQ_U(angle, 0x0FF);
    CHECK(!kth7801_decode(0x0FF3, KTH_CRC_G704_BYTES, &angle));
}

static void crc_and_freshness_streaks(void)
{
    abs_axis_config c = base_config();
    abs_axis a;
    abs_axis_init(&a);
    CHECK(!a.valid);
    abs_axis_update(&a, &c, 0x0FF2, true);
    CHECK(a.valid);
    float held = a.position;
    CHECK_NEAR(held, 0x0FF * TWO_PI / 4096.0, 1e-5);

    abs_axis_update(&a, &c, 0x0FF3, true); /* bad CRC: position held */
    CHECK_EQ_U(a.crc_errors, 1);
    CHECK(a.valid);
    CHECK_NEAR(a.position, held, 0.0);
    abs_axis_update(&a, &c, 0x0FF2, false); /* not refreshed this cycle: also a failure */
    CHECK(a.valid);
    abs_axis_update(&a, &c, 0x0FF3, true); /* third failure in a row */
    CHECK(!a.valid);
    abs_axis_update(&a, &c, 0x0FF2, true); /* one good sample recovers */
    CHECK(a.valid);
    CHECK_EQ_U(a.bad_streak, 0);
}

/* v3 counters (contract 3.3): every fresh frame counts once; errors under the configured variant and,
   separately, under the other variant; stale frames count nothing. */
static uint16_t with_crc(uint16_t angle12, kth_crc_variant v)
{
    return (uint16_t)((angle12 << 4) | crc4_kth7801(angle12, v));
}

static uint16_t angle_where_variants_differ(void)
{
    for (uint16_t a = 1; a < 4096; a++) {
        if (crc4_kth7801(a, KTH_CRC_G704_BYTES) != crc4_kth7801(a, KTH_CRC_REFLECTED_MSB_FIRST)) {
            return a;
        }
    }
    return 0;
}

static void kth_counters(void)
{
    abs_axis_config c = base_config();
    abs_axis a;
    abs_axis_init(&a);
    CHECK_EQ_U(a.frames, 0);
    CHECK_EQ_U(a.crc_errors, 0);
    CHECK_EQ_U(a.alt_crc_errors, 0);
    uint16_t ang = angle_where_variants_differ();
    CHECK(ang != 0);
    CHECK(crc4_kth7801(0, KTH_CRC_G704_BYTES) == crc4_kth7801(0, KTH_CRC_REFLECTED_MSB_FIRST));

    abs_axis_update(&a, &c, with_crc(ang, KTH_CRC_G704_BYTES), true); /* good; the other variant fails */
    CHECK_EQ_U(a.frames, 1);
    CHECK_EQ_U(a.crc_errors, 0);
    CHECK_EQ_U(a.alt_crc_errors, 1);
    abs_axis_update(&a, &c, with_crc(ang, KTH_CRC_REFLECTED_MSB_FIRST), true); /* the other variant's word */
    CHECK_EQ_U(a.frames, 2);
    CHECK_EQ_U(a.crc_errors, 1);
    CHECK_EQ_U(a.alt_crc_errors, 1);
    abs_axis_update(&a, &c, 0x0000, true); /* a stuck-low MISO passes both variants */
    CHECK_EQ_U(a.frames, 3);
    CHECK_EQ_U(a.crc_errors, 1);
    CHECK_EQ_U(a.alt_crc_errors, 1);
    uint8_t g = crc4_kth7801(ang, KTH_CRC_G704_BYTES), r = crc4_kth7801(ang, KTH_CRC_REFLECTED_MSB_FIRST);
    uint8_t neither = 0;
    while (neither == g || neither == r) {
        neither++;
    }
    abs_axis_update(&a, &c, (uint16_t)((ang << 4) | neither), true); /* wrong under both */
    CHECK_EQ_U(a.frames, 4);
    CHECK_EQ_U(a.crc_errors, 2);
    CHECK_EQ_U(a.alt_crc_errors, 2);
    abs_axis_update(&a, &c, (uint16_t)((ang << 4) | neither), false); /* not fresh: nothing counts */
    CHECK_EQ_U(a.frames, 4);
    CHECK_EQ_U(a.crc_errors, 2);
    CHECK_EQ_U(a.alt_crc_errors, 2);

    c.crc = KTH_CRC_REFLECTED_MSB_FIRST; /* the alternative is the other one, whichever is configured */
    abs_axis_init(&a);
    abs_axis_update(&a, &c, with_crc(ang, KTH_CRC_REFLECTED_MSB_FIRST), true);
    CHECK_EQ_U(a.frames, 1);
    CHECK_EQ_U(a.crc_errors, 0);
    CHECK_EQ_U(a.alt_crc_errors, 1);
    CHECK(a.valid);
}

static void continuous_across_sensor_zero(void)
{
    abs_axis_config c = base_config();
    c.zero_offset_rad = (float)(4000.0 * TWO_PI / 4096.0);
    abs_axis a;
    abs_axis_init(&a);
    abs_axis_update(&a, &c, frame(4090), true);
    float before = a.position;
    abs_axis_update(&a, &c, frame(10), true);
    CHECK(a.valid);
    CHECK_NEAR(a.position - before, 16.0 * TWO_PI / 4096.0, 1e-5);
}

static void out_of_range_flagged(void)
{
    abs_axis_config c = base_config();
    abs_axis a;
    abs_axis_init(&a);
    abs_axis_update(&a, &c, frame(800), true); /* 1.227 rad > max 1.0 */
    CHECK(a.out_of_range);
    CHECK(a.valid);
    abs_axis_update(&a, &c, frame(100), true);
    CHECK(!a.out_of_range);
}

static void config_must_avoid_wrap_cut(void)
{
    abs_axis_config c = base_config();
    CHECK(abs_axis_config_valid(&c));
    c.min_joint = -3.0f;
    c.max_joint = 3.0f;
    c.sensor_per_joint = 1.1f; /* 3.3 rad of sensor travel crosses +-pi */
    CHECK(!abs_axis_config_valid(&c));
    c = base_config();
    c.min_joint = 1.0f;
    c.max_joint = -1.0f;
    CHECK(!abs_axis_config_valid(&c));
    c = base_config();
    c.invalid_limit = 0;
    CHECK(!abs_axis_config_valid(&c));
    c = base_config();
    c.sensor_per_joint = 0.0f;
    CHECK(!abs_axis_config_valid(&c));
    c = base_config();
    c.sign = 0;
    CHECK(!abs_axis_config_valid(&c));
}

/* Raw 0 inside the joint range (2026-12-08): slow crossings both ways and a stop on 0 stay valid; a stuck-low MISO
   (0x0000 after a far angle, or from boot) turns the axis invalid after invalid_limit frames. */
static void zero_crossed_slowly_both_ways(void)
{
    abs_axis_config c = base_config(); /* zero offset 0: raw 0 is joint 0, inside [-1, 1] */
    abs_axis a;
    abs_axis_init(&a);
    for (int r = 20; r >= -20; r--) { /* down through 0 one count a frame */
        abs_axis_update(&a, &c, frame((uint16_t)((r + 4096) % 4096)), true);
        CHECK(a.valid);
        CHECK_NEAR(a.position, r * TWO_PI / 4096.0, 1e-5);
    }
    for (int r = -20; r <= 20; r += 3) { /* and back up, 3 counts a frame */
        abs_axis_update(&a, &c, frame((uint16_t)((r + 4096) % 4096)), true);
        CHECK(a.valid);
    }
    abs_axis_update(&a, &c, frame(16), true); /* exactly ZERO_NEAR away, then 0 */
    abs_axis_update(&a, &c, 0x0000, true);
    CHECK(a.valid && a.bad_streak == 0);
    CHECK_NEAR(a.position, 0.0, 0.0);
    abs_axis_update(&a, &c, frame(4080), true); /* -16 */
    abs_axis_update(&a, &c, 0x0000, true);
    CHECK(a.valid && a.bad_streak == 0);
    CHECK_EQ_U(a.zero_rejects, 0);
    CHECK_EQ_U(a.crc_errors, 0);
}

static void stops_on_zero_and_stays_valid(void)
{
    abs_axis_config c = base_config();
    abs_axis a;
    abs_axis_init(&a);
    abs_axis_update(&a, &c, frame(2), true);
    for (int i = 0; i < 5000; i++) { /* parked on raw 0 for 5 s of frames */
        abs_axis_update(&a, &c, 0x0000, true);
    }
    CHECK(a.valid && !a.out_of_range);
    CHECK_NEAR(a.position, 0.0, 0.0);
    abs_axis_update(&a, &c, frame(4095), true); /* sensor noise either side */
    abs_axis_update(&a, &c, 0x0000, true);
    abs_axis_update(&a, &c, frame(1), true);
    CHECK(a.valid);
    CHECK_EQ_U(a.zero_rejects, 0);
}

static void stuck_low_after_a_far_angle_is_invalid(void)
{
    abs_axis_config c = base_config();
    abs_axis a;
    abs_axis_init(&a);
    abs_axis_update(&a, &c, frame(300), true);
    float held = a.position;
    abs_axis_update(&a, &c, 0x0000, true); /* 300 -> 0 in one frame: not motion */
    CHECK(a.valid);                        /* one failed sample, position held */
    CHECK_NEAR(a.position, held, 0.0);
    abs_axis_update(&a, &c, 0x0000, true);
    CHECK(a.valid);
    abs_axis_update(&a, &c, 0x0000, true); /* invalid_limit (3) in a row */
    CHECK(!a.valid);
    CHECK_EQ_U(a.zero_rejects, 3);
    CHECK_EQ_U(a.crc_errors, 0); /* not a CRC failure: the host tells a stuck-low apart by this */
    for (int i = 0; i < 1000; i++) {
        abs_axis_update(&a, &c, 0x0000, true);
    }
    CHECK(!a.valid); /* stays invalid while it reads 0 */
    abs_axis_update(&a, &c, frame(300), true); /* the MISO back: valid again */
    CHECK(a.valid);
    /* 17 counts away is far: rejected */
    abs_axis_update(&a, &c, frame(17), true);
    abs_axis_update(&a, &c, 0x0000, true);
    CHECK_EQ_U(a.bad_streak, 1);
    abs_axis_update(&a, &c, frame(4079), true);
    abs_axis_update(&a, &c, 0x0000, true);
    CHECK_EQ_U(a.bad_streak, 1);
}

static void zero_from_boot_is_invalid_until_it_moves(void)
{
    abs_axis_config c = base_config();
    abs_axis a;
    abs_axis_init(&a);
    for (int i = 0; i < 10; i++) {
        abs_axis_update(&a, &c, 0x0000, true); /* stuck low from boot, or parked exactly on raw 0 */
    }
    CHECK(!a.valid);
    abs_axis_update(&a, &c, frame(3), true); /* turned a little by hand */
    CHECK(a.valid);
    abs_axis_update(&a, &c, 0x0000, true); /* now 0 is the value 0 */
    CHECK(a.valid && a.bad_streak == 0);
}

int main(void)
{
    zero_crossed_slowly_both_ways();
    stops_on_zero_and_stays_valid();
    stuck_low_after_a_far_angle_is_invalid();
    zero_from_boot_is_invalid_until_it_moves();
    kth_counters();
    decodes_datasheet_word();
    crc_and_freshness_streaks();
    continuous_across_sensor_zero();
    out_of_range_flagged();
    config_must_avoid_wrap_cut();
    return FW_TEST_RESULT();
}
