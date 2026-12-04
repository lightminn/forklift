/* Bench extension of mcu-link (contract section 8, wire generation bench7): the golden vectors shared with
   tests/unit/mcu_link/test_bench_messages.py (generated there with Python struct and binascii.crc_hqx), and the
   bench types round trip through the stream decoder. Built against the core with FW_CORE_BENCH. */
#include "fw/link.h"
#include "fw_test.h"

#include <string.h>

static const uint8_t BENCH_SET_000B[] = {
    0x04, 0x04, 0x06, 0x0b, 0x08, 0xef, 0xbe, 0xad, 0xde, 0xef, 0xcd, 0xab, 0x02, 0x01, 0x01, 0x01,
    0x07, 0x78, 0x56, 0x34, 0x12, 0x01, 0x02, 0x03, 0x01, 0x01, 0x01, 0x01, 0x0c, 0x10, 0x27, 0x10,
    0x27, 0xc4, 0x09, 0xdc, 0x05, 0x9b, 0xc4, 0x20, 0x04, 0x9b, 0xc4, 0x20, 0x03, 0x30, 0x75, 0x01,
    0x03, 0xd0, 0x07, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x03, 0x1e, 0x93, 0x00};
static const uint8_t BENCH_ARM_000C[] = {
    0x04, 0x04, 0x08, 0x0c, 0x08, 0xef, 0xbe, 0xad, 0xde, 0xef, 0xcd, 0xab, 0x02, 0x01, 0x01, 0x01,
    0x07, 0x78, 0x56, 0x34, 0x12, 0x55, 0xfb, 0x00};
static const uint8_t BENCH_STATE_0103[] = {
    0x10, 0x04, 0x82, 0x03, 0x01, 0x02, 0x01, 0x78, 0x56, 0x34, 0x12, 0x44, 0x33, 0x22, 0x11, 0x02,
    0x01, 0x01, 0x0a, 0xbc, 0x0a, 0xc0, 0x1d, 0xfe, 0xff, 0xf1, 0xfb, 0x09, 0x06, 0xf9, 0xff, 0xff,
    0xff, 0x08, 0x01, 0x01, 0x02, 0x01, 0x02, 0x03, 0x02, 0x04, 0x04, 0xff, 0xff, 0xfa, 0x04, 0x01,
    0x13, 0x05, 0x02, 0x02, 0x01, 0x01, 0x01, 0x03, 0xfd, 0xf2, 0x00};

/* bench6 meaning (plan 4.2 A1b-1), the same two vectors as test_bench_messages.py */
static const uint8_t BENCH_SET_000D[] = {
    0x04, 0x04, 0x06, 0x0d, 0x08, 0xef, 0xbe, 0xad, 0xde, 0xef, 0xcd, 0xab, 0x02, 0x01, 0x01, 0x01,
    0x0a, 0x0d, 0xf0, 0xad, 0x0b, 0x01, 0x03, 0x01, 0xff, 0x02, 0x01, 0x01, 0x0c, 0x10, 0x27, 0x10,
    0x27, 0xdc, 0x05, 0xd0, 0x07, 0x9b, 0xc4, 0x20, 0x04, 0x9b, 0xc4, 0x20, 0x03, 0xd0, 0x07, 0x01,
    0x03, 0x88, 0x13, 0x01, 0x01, 0x04, 0xf0, 0xff, 0xff, 0x01, 0x01, 0x03, 0x26, 0x25, 0x00};
static const uint8_t BENCH_STATE_0202[] = {
    0x19, 0x04, 0x82, 0x02, 0x02, 0x01, 0x02, 0x0d, 0xf0, 0xad, 0x0b, 0x0d, 0xf0, 0xad, 0x0b, 0x03,
    0x01, 0x01, 0x02, 0x23, 0x01, 0x78, 0xec, 0xff, 0xff, 0x01, 0x01, 0x01, 0x0a, 0x78, 0xfc, 0xff,
    0xff, 0x78, 0xec, 0xff, 0xff, 0x09, 0x02, 0x02, 0x01, 0x01, 0x04, 0xfe, 0xff, 0x03, 0x07, 0x02,
    0x13, 0x07, 0x0b, 0x03, 0x01, 0x01, 0x01, 0x03, 0x97, 0x84, 0x00};

/* bench7 meaning (plan 4.3 A1b-2), the same two vectors as test_bench_messages.py */
static const uint8_t BENCH_HOLD_0010[] = {
    0x04, 0x04, 0x07, 0x10, 0x0a, 0xef, 0xbe, 0xad, 0xde, 0x02, 0x01, 0xef, 0xcd, 0xab, 0x02, 0x01,
    0x01, 0x01, 0x02, 0x64, 0x04, 0xee, 0xff, 0xc0, 0x04, 0x03, 0x01, 0x03, 0x04, 0xf0, 0xff, 0xff,
    0x02, 0x10, 0x01, 0x01, 0x02, 0x3f, 0x01, 0x01, 0x01, 0x06, 0x0a, 0xd7, 0xa3, 0x3c, 0x0c, 0x0c,
    0xdc, 0x05, 0xb0, 0x04, 0xff, 0x10, 0x27, 0xa0, 0x0f, 0xb1, 0xd2, 0x00};
static const uint8_t BENCH_STATE_0303[] = {
    0x0a, 0x04, 0x82, 0x03, 0x03, 0x02, 0x03, 0xee, 0xff, 0xc0, 0x04, 0xee, 0xff, 0xc0, 0x04, 0x03,
    0x01, 0x01, 0x0b, 0xff, 0x0f, 0xcc, 0xcf, 0xff, 0xff, 0xc7, 0xcf, 0xff, 0xff, 0x01, 0x01, 0x01,
    0x06, 0xcb, 0xcf, 0xff, 0xff, 0x01, 0x01, 0x01, 0x01, 0x01, 0x02, 0x07, 0x02, 0x05, 0x01, 0x0b,
    0x23, 0x09, 0x20, 0x03, 0x01, 0xfe, 0xff, 0x02, 0x78, 0xbf, 0x00};
/* bench8 (plan 4.5 A1c): an L MT distance SET, an R MT hold, the L run's result (MT sample age 3 ms, H lost) */
static const uint8_t BENCH_SET_0011[] = {
    0x04, 0x04, 0x06, 0x11, 0x08, 0xef, 0xbe, 0xad, 0xde, 0xef, 0xcd, 0xab, 0x02, 0x01, 0x01, 0x01,
    0x04, 0xb8, 0xb8, 0xb8, 0x02, 0x01, 0x03, 0x02, 0xff, 0x01, 0x01, 0x01, 0x0b, 0xdc, 0x05, 0x10,
    0x27, 0xdc, 0x05, 0xdc, 0x05, 0xd0, 0x07, 0x01, 0x04, 0x9b, 0xc4, 0x20, 0x03, 0xd0, 0x07, 0x01,
    0x03, 0xd0, 0x07, 0x01, 0x01, 0x04, 0xf0, 0xff, 0xff, 0x01, 0x01, 0x03, 0x6b, 0xbf, 0x00};
static const uint8_t BENCH_HOLD_0012[] = {
    0x04, 0x04, 0x07, 0x12, 0x0a, 0xef, 0xbe, 0xad, 0xde, 0x03, 0x02, 0xef, 0xcd, 0xab, 0x02, 0x01,
    0x01, 0x01, 0x02, 0x64, 0x04, 0xb9, 0xb8, 0xb8, 0x05, 0x01, 0x02, 0x03, 0xc8, 0x01, 0x01, 0x01,
    0x02, 0x20, 0x01, 0x01, 0x02, 0x3f, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x02, 0x0c, 0x06,
    0xdc, 0x05, 0xb0, 0x04, 0x01, 0x01, 0x01, 0x01, 0x03, 0xdf, 0x59, 0x00};
static const uint8_t BENCH_STATE_0404[] = {
    0x0a, 0x04, 0x82, 0x04, 0x04, 0x03, 0x04, 0xb8, 0xb8, 0xb8, 0x04, 0xb8, 0xb8, 0xb8, 0x01, 0x05,
    0x02, 0x01, 0x02, 0x03, 0x04, 0x70, 0x11, 0x01, 0x01, 0x01, 0x01, 0x01, 0x04, 0x70, 0x21, 0x01,
    0x04, 0x70, 0x11, 0x01, 0x02, 0x08, 0x02, 0x01, 0x01, 0x01, 0x02, 0x04, 0x01, 0x01, 0x01, 0x04,
    0x13, 0x0b, 0x40, 0x02, 0x02, 0x01, 0x01, 0x03, 0x24, 0xa9, 0x00};

/* bench9 (plan 4.6 A2): an M source-none duty SET with the KTH-invalid and steering range bits (0x05), and
   its result: ended by the host's zero, result_bypass KTH_INVALID (0x04), run_flags RES_KTH_INVALID_SEEN */
static const uint8_t BENCH_SET_0013[] = {
    0x04, 0x04, 0x06, 0x13, 0x08, 0xef, 0xbe, 0xad, 0xde, 0xef, 0xcd, 0xab, 0x02, 0x01, 0x01, 0x01,
    0x04, 0xb9, 0xb9, 0xb9, 0x03, 0x01, 0x02, 0x03, 0x01, 0x05, 0x01, 0x01, 0x0b, 0xdc, 0x05, 0xdc,
    0x05, 0xdc, 0x05, 0xdc, 0x05, 0xd0, 0x07, 0x01, 0x03, 0xd0, 0x07, 0x01, 0x03, 0xd0, 0x07, 0x01,
    0x03, 0xd0, 0x07, 0x01, 0x01, 0x01, 0x01, 0x01, 0x06, 0x03, 0xdc, 0x05, 0x6b, 0x2b, 0x00};
static const uint8_t BENCH_STATE_0505[] = {
    0x0a, 0x04, 0x82, 0x05, 0x05, 0x04, 0x05, 0xb9, 0xb9, 0xb9, 0x04, 0xb9, 0xb9, 0xb9, 0x02, 0x02,
    0x01, 0x02, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01,
    0x01, 0x01, 0x01, 0x01, 0x02, 0x01, 0x01, 0x01, 0x01, 0x01, 0x05, 0xff, 0xff, 0xff, 0xff, 0x05,
    0x13, 0x0c, 0x80, 0x02, 0x01, 0x01, 0x04, 0x04, 0x5f, 0xfb, 0x00};

static link_msg bench8_set(void)
{
    link_msg m = {.type = LINK_BENCH_SET, .seq = 0x0011};
    m.u.bench_set = (link_bench_set){.boot_id = 0xDEADBEEFu,
                                      .echo_mcu_time_us = 0x0000000100ABCDEFull,
                                      .run_id = 0x00B8B8B8u,
                                      .mode = 1,
                                      .axis = 0,
                                      .source = 2,
                                      .count_sign = -1,
                                      .bypass = 0,
                                      .duty_max_e4 = {1500, 10000, 1500, 1500},
                                      .time_ms = {2000, 2147483, 2000, 2000},
                                      .stop_counts = -4096};
    return m;
}

static link_msg bench8_hold(void)
{
    link_msg m = {.type = LINK_BENCH_HOLD, .seq = 0x0012};
    m.u.bench_hold = (link_bench_hold){.boot_id = 0xDEADBEEFu,
                                        .arm_gen = 0x0203,
                                        .echo_mcu_time_us = 0x0000000100ABCDEFull,
                                        .valid_after_echo_ms = 100,
                                        .run_id = 0x00B8B8B9u,
                                        .axis = 1,
                                        .source = 2,
                                        .target_kind = 3,
                                        .target_value = 200,
                                        .cpr = 8192,
                                        .kp = 0.5f,
                                        .deadband_counts = 12,
                                        .duty_max_e4 = 1500,
                                        .min_duty_e4 = 1200,
                                        .sign = 1};
    return m;
}

static link_msg bench8_state(void)
{
    link_msg m = {.type = LINK_BENCH_STATE, .seq = 0x0404};
    m.u.bench_state = (link_bench_state){.pair_seq = 0x0403,
                                          .run_id = 0x00B8B8B8u,
                                          .result_run_id = 0x00B8B8B8u,
                                          .axis = 0,
                                          .source = 2,
                                          .count_state = 1,
                                          .kth_lost = 2,
                                          .raw_angle = 3,
                                          .cumulative = 70000,
                                          .distance_ref = 74096,
                                          .cut_position = 70000,
                                          .stop_reason = 8,
                                          .blocked = 1,
                                          .evidence_age_ms = 4,
                                          .end_evidence_age_ms = 0,
                                          .drive = 0x13,
                                          .conn_gen = 11,
                                          .run_flags = 0x40,
                                          .result_axis = 0,
                                          .result_source = 2};
    return m;
}

static link_msg bench9_set(void)
{
    link_msg m = {.type = LINK_BENCH_SET, .seq = 0x0013};
    m.u.bench_set = (link_bench_set){.boot_id = 0xDEADBEEFu,
                                      .echo_mcu_time_us = 0x0000000100ABCDEFull,
                                      .run_id = 0x00B9B9B9u,
                                      .mode = 1,
                                      .axis = 2,
                                      .source = 0,
                                      .count_sign = 1,
                                      .bypass = 0x05u,
                                      .duty_max_e4 = {1500, 1500, 1500, 1500},
                                      .time_ms = {2000, 2000, 2000, 2000},
                                      .stop_counts = 0,
                                      .drv_cfg = 0x03, /* bench14: TSD latch, OCP retry */
                                      .current_limit_ma = 1500 /* bench16 */};
    return m;
}

static link_msg bench9_state(void)
{
    link_msg m = {.type = LINK_BENCH_STATE, .seq = 0x0505};
    m.u.bench_state = (link_bench_state){.pair_seq = 0x0504,
                                          .run_id = 0x00B9B9B9u,
                                          .result_run_id = 0x00B9B9B9u,
                                          .axis = 2,
                                          .source = 0,
                                          .count_state = 0,
                                          .kth_lost = 1,
                                          .stop_reason = 1,
                                          .evidence_age_ms = 0xFFFF,
                                          .end_evidence_age_ms = 0xFFFF,
                                          .drive = 0x13,
                                          .conn_gen = 12,
                                          .run_flags = 0x80,
                                          .result_axis = 2,
                                          .result_source = 0,
                                          .result_bypass = 0x04};
    return m;
}

static link_msg bench_hold_0010(void)
{
    link_msg m = {.type = LINK_BENCH_HOLD, .seq = 0x0010};
    m.u.bench_hold = (link_bench_hold){.boot_id = 0xDEADBEEFu,
                                        .arm_gen = 0x0102,
                                        .echo_mcu_time_us = 0x0000000100ABCDEFull,
                                        .valid_after_echo_ms = 100,
                                        .run_id = 0x00C0FFEEu,
                                        .axis = 3,
                                        .source = 1,
                                        .target_kind = 3,
                                        .target_value = -4096,
                                        .cpr = 4096,
                                        .kp = 0.5f,
                                        .ki = 0.0f,
                                        .kd = 0.02f,
                                        .deadband_counts = 12,
                                        .duty_max_e4 = 1500,
                                        .min_duty_e4 = 1200,
                                        .sign = -1,
                                        .slew_e4_per_s = 10000,
                                        .current_limit_ma = 4000 /* bench15 */}; /* bench12 */
    return m;
}

static link_msg bench_state_0303(void)
{
    link_msg m = {.type = LINK_BENCH_STATE, .seq = 0x0303};
    m.u.bench_state = (link_bench_state){.pair_seq = 0x0302,
                                          .run_id = 0x00C0FFEEu,
                                          .result_run_id = 0x00C0FFEEu,
                                          .axis = 3,
                                          .source = 1,
                                          .count_state = 1,
                                          .raw_angle = 0x0FFF,
                                          .cumulative = -12340,
                                          .target = -12345,
                                          .cut_position = -12341,
                                          .stop_reason = 1,
                                          .evidence_age_ms = 7,
                                          .end_evidence_age_ms = 5,
                                          .drive = 0x23,
                                          .conn_gen = 9,
                                          .run_flags = 0x20,
                                          .result_axis = 3,
                                          .result_source = 1,
                                          .deadband_entries = 0xFFFE,
                                          .result_bypass = 2};
    return m;
}

static link_msg bench_set_000d(void)
{
    link_msg m = {.type = LINK_BENCH_SET, .seq = 0x000D};
    m.u.bench_set = (link_bench_set){.boot_id = 0xDEADBEEFu,
                                      .echo_mcu_time_us = 0x0000000100ABCDEFull,
                                      .run_id = 0x0BADF00Du,
                                      .mode = 1,
                                      .axis = 3,
                                      .source = 1,
                                      .count_sign = -1,
                                      .bypass = 2,
                                      .duty_max_e4 = {10000, 10000, 1500, 2000},
                                      .time_ms = {2147483, 2147483, 2000, 5000},
                                      .stop_counts = -4096};
    return m;
}

static link_msg bench_state_0202(void)
{
    link_msg m = {.type = LINK_BENCH_STATE, .seq = 0x0202};
    m.u.bench_state = (link_bench_state){.pair_seq = 0x0201,
                                          .run_id = 0x0BADF00Du,
                                          .result_run_id = 0x0BADF00Du,
                                          .axis = 3,
                                          .source = 1,
                                          .count_state = 1,
                                          .kth_lost = 2,
                                          .raw_angle = 0x0123,
                                          .cumulative = -5000,
                                          .distance_ref = -904,
                                          .cut_position = -5000,
                                          .stop_reason = 9,
                                          .blocked = 2,
                                          .evidence_age_ms = 0xFFFE,
                                          .end_evidence_age_ms = 3,
                                          .mcu_bypass = 2,
                                          .drive = 0x13,
                                          .conn_gen = 7,
                                          .run_flags = 0x0B,
                                          .result_axis = 3,
                                          .result_source = 1};
    return m;
}

static int encodes_to(const link_msg *m, const uint8_t *want, size_t want_len)
{
    uint8_t wire[LINK_WIRE_MAX];
    size_t n = link_encode(m, wire, sizeof wire);
    return n == want_len && memcmp(wire, want, n) == 0;
}

static int feed_all(link_rx *rx, const uint8_t *wire, size_t len, link_msg *last)
{
    int count = 0;
    for (size_t i = 0; i < len; i++) {
        if (link_rx_feed(rx, wire[i], last)) {
            count++;
        }
    }
    return count;
}

static link_msg bench_set_000b(void)
{
    link_msg m = {.type = LINK_BENCH_SET, .seq = 0x000B};
    m.u.bench_set = (link_bench_set){.boot_id = 0xDEADBEEFu,
                                      .echo_mcu_time_us = 0x0000000100ABCDEFull,
                                      .run_id = 0x12345678u,
                                      .mode = 1,
                                      .axis = 2,
                                      .source = 0,
                                      .count_sign = 1,
                                      .bypass = 1,
                                      .duty_max_e4 = {10000, 10000, 2500, 1500},
                                      .time_ms = {2147483, 2147483, 30000, 2000},
                                      .stop_counts = 0};
    return m;
}

static link_msg bench_arm_000c(void)
{
    link_msg m = {.type = LINK_BENCH_ARM, .seq = 0x000C};
    m.u.bench_arm = (link_bench_arm){.boot_id = 0xDEADBEEFu, .echo_mcu_time_us = 0x0000000100ABCDEFull,
                                      .run_id = 0x12345678u};
    return m;
}

static link_msg bench_state_0103(void)
{
    link_msg m = {.type = LINK_BENCH_STATE, .seq = 0x0103};
    m.u.bench_state = (link_bench_state){.pair_seq = 0x0102,
                                          .run_id = 0x12345678u,
                                          .result_run_id = 0x11223344u,
                                          .axis = 2,
                                          .raw_angle = 0x0ABC,
                                          .cumulative = -123456,
                                          .target = 654321,
                                          .distance_ref = -7,
                                          .cut_position = 8,
                                          .stop_reason = 1,
                                          .blocked = 3,
                                          .dropped_pairs = 4,
                                          .evidence_age_ms = 0xFFFF,
                                          .end_evidence_age_ms = 250,
                                          .mcu_bypass = 1,
                                          .drive = 0x13,
                                          .conn_gen = 5,
                                          .result_axis = 2};
    return m;
}

static void golden_vectors(void)
{
    link_msg set = bench_set_000b(), arm = bench_arm_000c(), st = bench_state_0103();
    CHECK(encodes_to(&set, BENCH_SET_000B, sizeof BENCH_SET_000B));
    CHECK(encodes_to(&arm, BENCH_ARM_000C, sizeof BENCH_ARM_000C));
    CHECK(encodes_to(&st, BENCH_STATE_0103, sizeof BENCH_STATE_0103));
    link_msg set6 = bench_set_000d(), st6 = bench_state_0202();
    CHECK(encodes_to(&set6, BENCH_SET_000D, sizeof BENCH_SET_000D));
    CHECK(encodes_to(&st6, BENCH_STATE_0202, sizeof BENCH_STATE_0202));
    link_msg h7 = bench_hold_0010(), st7 = bench_state_0303();
    CHECK(encodes_to(&h7, BENCH_HOLD_0010, sizeof BENCH_HOLD_0010));
    CHECK(encodes_to(&st7, BENCH_STATE_0303, sizeof BENCH_STATE_0303));
    link_msg s8 = bench8_set(), h8 = bench8_hold(), st8 = bench8_state();
    CHECK(encodes_to(&s8, BENCH_SET_0011, sizeof BENCH_SET_0011));
    CHECK(encodes_to(&h8, BENCH_HOLD_0012, sizeof BENCH_HOLD_0012));
    CHECK(encodes_to(&st8, BENCH_STATE_0404, sizeof BENCH_STATE_0404));
    link_msg s9 = bench9_set(), st9 = bench9_state();
    CHECK(encodes_to(&s9, BENCH_SET_0013, sizeof BENCH_SET_0013));
    CHECK(encodes_to(&st9, BENCH_STATE_0505, sizeof BENCH_STATE_0505));
    {
        link_rx rx9;
        link_rx_init(&rx9);
        link_msg m9;
        CHECK_EQ_I(feed_all(&rx9, BENCH_SET_0013, sizeof BENCH_SET_0013, &m9), 1);
        CHECK_EQ_U(m9.u.bench_set.bypass, 0x05u);
        CHECK_EQ_U(m9.u.bench_set.drv_cfg, 0x03u); /* bench14 */
        CHECK_EQ_U(m9.u.bench_set.current_limit_ma, 1500u); /* bench16 */
        CHECK_EQ_I(feed_all(&rx9, BENCH_STATE_0505, sizeof BENCH_STATE_0505, &m9), 1);
        CHECK_EQ_U(m9.u.bench_state.run_flags, 0x80); /* the two fields kept apart */
        CHECK_EQ_U(m9.u.bench_state.result_bypass, 0x04);
        CHECK_EQ_U(m9.u.bench_state.mcu_bypass, 0);
    }

    link_rx rx;
    link_rx_init(&rx);
    link_msg m;
    CHECK_EQ_I(feed_all(&rx, BENCH_SET_000B, sizeof BENCH_SET_000B, &m), 1);
    CHECK_EQ_U(m.type, LINK_BENCH_SET);
    CHECK_EQ_U(m.seq, 0x000B);
    CHECK_EQ_U(m.u.bench_set.echo_mcu_time_us, 0x0000000100ABCDEFull);
    CHECK_EQ_U(m.u.bench_set.run_id, 0x12345678u);
    CHECK_EQ_U(m.u.bench_set.axis, 2);
    CHECK_EQ_I(m.u.bench_set.count_sign, 1);
    CHECK_EQ_U(m.u.bench_set.duty_max_e4[3], 1500);
    CHECK_EQ_U(m.u.bench_set.time_ms[0], 2147483);
    CHECK_EQ_I(m.u.bench_set.stop_counts, 0);

    CHECK_EQ_I(feed_all(&rx, BENCH_ARM_000C, sizeof BENCH_ARM_000C, &m), 1);
    CHECK_EQ_U(m.type, LINK_BENCH_ARM);
    CHECK_EQ_U(m.u.bench_arm.run_id, 0x12345678u);
    CHECK_EQ_U(m.u.bench_arm.echo_mcu_time_us, 0x0000000100ABCDEFull);

    CHECK_EQ_I(feed_all(&rx, BENCH_STATE_0103, sizeof BENCH_STATE_0103, &m), 1);
    CHECK_EQ_U(m.type, LINK_BENCH_STATE);
    CHECK_EQ_U(m.u.bench_state.pair_seq, 0x0102);
    CHECK_EQ_U(m.u.bench_state.result_run_id, 0x11223344u);
    CHECK_EQ_I(m.u.bench_state.cumulative, -123456);
    CHECK_EQ_I(m.u.bench_state.distance_ref, -7);
    CHECK_EQ_U(m.u.bench_state.evidence_age_ms, 0xFFFF);
    CHECK_EQ_U(m.u.bench_state.drive, 0x13);
    CHECK_EQ_U(m.u.bench_state.result_axis, 2);

    CHECK_EQ_I(feed_all(&rx, BENCH_HOLD_0010, sizeof BENCH_HOLD_0010, &m), 1);
    CHECK_EQ_U(m.type, LINK_BENCH_HOLD);
    CHECK_EQ_U(m.u.bench_hold.arm_gen, 0x0102);
    CHECK_EQ_U(m.u.bench_hold.valid_after_echo_ms, 100);
    CHECK_EQ_U(m.u.bench_hold.target_kind, 3);
    CHECK_EQ_I(m.u.bench_hold.target_value, -4096);
    CHECK(m.u.bench_hold.kp == 0.5f && m.u.bench_hold.kd == 0.02f);
    CHECK_EQ_U(m.u.bench_hold.min_duty_e4, 1200);
    CHECK_EQ_I(m.u.bench_hold.sign, -1);

    CHECK_EQ_I(feed_all(&rx, BENCH_STATE_0303, sizeof BENCH_STATE_0303, &m), 1);
    CHECK_EQ_I(m.u.bench_state.target, -12345);
    CHECK_EQ_U(m.u.bench_state.deadband_entries, 0xFFFE);
    CHECK_EQ_U(m.u.bench_state.result_bypass, 2);
    CHECK_EQ_U(m.u.bench_state.run_flags, 0x20);

    CHECK_EQ_I(feed_all(&rx, BENCH_SET_0011, sizeof BENCH_SET_0011, &m), 1);
    CHECK_EQ_U(m.u.bench_set.source, 2);
    CHECK_EQ_I(m.u.bench_set.stop_counts, -4096);
    CHECK_EQ_I(feed_all(&rx, BENCH_HOLD_0012, sizeof BENCH_HOLD_0012, &m), 1);
    CHECK_EQ_U(m.u.bench_hold.cpr, 8192);
    CHECK_EQ_U(m.u.bench_hold.axis, 1);
    CHECK_EQ_I(feed_all(&rx, BENCH_STATE_0404, sizeof BENCH_STATE_0404, &m), 1);
    CHECK_EQ_U(m.u.bench_state.raw_angle, 3);
    CHECK_EQ_U(m.u.bench_state.kth_lost, 2);
    CHECK_EQ_U(m.u.bench_state.result_source, 2);
    CHECK_EQ_U(rx.errors, 0);
}

/* A negative stop count and the extreme run id survive the round trip. */
static void round_trip_extremes(void)
{
    link_msg set = bench_set_000b();
    set.u.bench_set.stop_counts = INT32_MIN;
    set.u.bench_set.run_id = 0xFFFFFFFFu;
    set.u.bench_set.count_sign = -1;
    uint8_t wire[LINK_WIRE_MAX];
    size_t n = link_encode(&set, wire, sizeof wire);
    CHECK(n > 0);
    link_rx rx;
    link_rx_init(&rx);
    link_msg m;
    CHECK_EQ_I(feed_all(&rx, wire, n, &m), 1);
    CHECK_EQ_I(m.u.bench_set.stop_counts, INT32_MIN);
    CHECK_EQ_U(m.u.bench_set.run_id, 0xFFFFFFFFu);
    CHECK_EQ_I(m.u.bench_set.count_sign, -1);
}

int main(void)
{
    golden_vectors();
    round_trip_extremes();
    return fw_test_failures;
}
