#include "fw/link.h"

#include <string.h>

#include "fw/cobs.h"

#define HEADER_LEN 4u
#define CRC_LEN 2u
#define ENCODED_MAX (LINK_BODY_MAX + 1u)

#define DRIVE_LEN 33u
#define ARM_LEN 12u
#define ARM_FLAGS_LEN 13u /* the ARM with its teleop_flags byte (plan 1.1) */
#define CLEAR_LEN 4u
#define COMMISSION_LEN 19u
#define STATE_LEN 109u /* v4: + the lift multi-turn tail */
#define STATE_BATTERY_LEN 111u /* v4 battery tail (battery plan 1): + battery_adc */
#define BENCH_SET_LEN 55u   /* contract 8; bench14: drv_cfg appended (52); bench16: current_limit_ma (53) */
#define BENCH_ARM_LEN 16u
#define BENCH_HOLD_LEN 52u  /* bench15: current_limit_ma appended (bench12: 50 with slew_e4_per_s; bench7: 48) */
#define BENCH_STATE_LEN 51u /* bench7: + deadband_entries, result_bypass */

/* Little-endian writer/reader over a byte buffer; no struct copies (padding, endianness). */
typedef struct {
    uint8_t *p;
} wr;

static void put_u8(wr *w, uint8_t v)
{
    *w->p++ = v;
}

static void put_u16(wr *w, uint16_t v)
{
    put_u8(w, (uint8_t)v);
    put_u8(w, (uint8_t)(v >> 8));
}

static void put_u32(wr *w, uint32_t v)
{
    put_u16(w, (uint16_t)v);
    put_u16(w, (uint16_t)(v >> 16));
}

static void put_u64(wr *w, uint64_t v)
{
    put_u32(w, (uint32_t)v);
    put_u32(w, (uint32_t)(v >> 32));
}

static void put_f32(wr *w, float f)
{
    uint32_t v;
    memcpy(&v, &f, sizeof v);
    put_u32(w, v);
}

typedef struct {
    const uint8_t *p;
} rd;

static uint8_t get_u8(rd *r)
{
    return *r->p++;
}

static uint16_t get_u16(rd *r)
{
    uint16_t lo = get_u8(r);
    return (uint16_t)(lo | (uint16_t)(get_u8(r) << 8));
}

static uint32_t get_u32(rd *r)
{
    uint32_t lo = get_u16(r);
    return lo | ((uint32_t)get_u16(r) << 16);
}

static uint64_t get_u64(rd *r)
{
    uint64_t lo = get_u32(r);
    return lo | ((uint64_t)get_u32(r) << 32);
}

static float get_f32(rd *r)
{
    uint32_t v = get_u32(r);
    float f;
    memcpy(&f, &v, sizeof f);
    return f;
}

static size_t payload_len(uint8_t type)
{
    switch (type) {
    case LINK_DRIVE:
        return DRIVE_LEN;
    case LINK_ARM:
        return ARM_LEN;
    case LINK_DISARM:
        return 0;
    case LINK_CLEAR_FAULTS:
        return CLEAR_LEN;
    case LINK_COMMISSION:
        return COMMISSION_LEN;
    case LINK_STATE:
        return STATE_LEN;
#if defined(FW_CORE_BENCH) /* every other image keeps these types unknown (plan A1, contract 8) */
    case LINK_BENCH_SET:
        return BENCH_SET_LEN;
    case LINK_BENCH_HOLD:
        return BENCH_HOLD_LEN;
    case LINK_BENCH_ARM:
        return BENCH_ARM_LEN;
    case LINK_BENCH_STATE:
        return BENCH_STATE_LEN;
#endif
    default:
        return SIZE_MAX;
    }
}

static void put_payload(wr *w, const link_msg *m)
{
    switch (m->type) {
    case LINK_DRIVE: {
        const link_drive *d = &m->u.drive;
        put_f32(w, d->left_wheel_rad_s);
        put_f32(w, d->right_wheel_rad_s);
        put_f32(w, d->steering_rad);
        put_f32(w, d->lift_m);
        put_u16(w, d->valid_after_echo_ms);
        put_u8(w, d->flags);
        put_u16(w, d->arm_gen);
        put_u32(w, d->boot_id);
        put_u64(w, d->echo_mcu_time_us);
        break;
    }
    case LINK_ARM:
        put_u32(w, m->u.arm.boot_id);
        put_u64(w, m->u.arm.echo_mcu_time_us);
        if (m->u.arm.flags_present) {
            put_u8(w, m->u.arm.teleop_flags);
        }
        break;
    case LINK_CLEAR_FAULTS:
        put_u32(w, m->u.clear.boot_id);
        break;
    case LINK_COMMISSION: {
        const link_commission *c = &m->u.commission;
        put_u8(w, c->axis);
        put_u16(w, (uint16_t)c->duty_e4);
        put_u16(w, c->valid_after_echo_ms);
        put_u16(w, c->arm_gen);
        put_u32(w, c->boot_id);
        put_u64(w, c->echo_mcu_time_us);
        break;
    }
    case LINK_STATE: {
        const link_state *s = &m->u.state;
        put_u64(w, s->mcu_time_us);
        put_u32(w, s->boot_id);
        put_u16(w, s->arm_gen);
        put_u16(w, s->last_rx_seq);
        put_u8(w, s->mode);
        put_u8(w, s->reject_reason);
        put_u32(w, s->fault_flags);
        put_u32(w, (uint32_t)s->wheel_count_left);
        put_u32(w, (uint32_t)s->wheel_count_right);
        put_f32(w, s->wheel_rate_left_rad_s);
        put_f32(w, s->wheel_rate_right_rad_s);
        put_f32(w, s->steering_rad);
        put_f32(w, s->lift_m);
        for (int i = 0; i < 4; i++) {
            put_u16(w, (uint16_t)s->current_ma[i]);
        }
        for (int i = 0; i < 4; i++) {
            put_u16(w, (uint16_t)s->duty_e4[i]);
        }
        for (int i = 0; i < 4; i++) {
            put_u8(w, s->driver_status[i]);
        }
        put_u16(w, s->rx_errors);
        put_u16(w, s->cycle_overruns);
        put_u8(w, s->flags);
        put_u8(w, s->reset_cause);
        for (int i = 0; i < 2; i++) {
            put_u16(w, s->kth_frames[i]);
        }
        for (int i = 0; i < 2; i++) {
            put_u16(w, s->kth_crc_errors[i]);
        }
        for (int i = 0; i < 2; i++) {
            put_u16(w, s->kth_alt_crc_errors[i]);
        }
        put_u32(w, (uint32_t)s->lift_count);
        put_u32(w, (uint32_t)s->lift_origin_count);
        put_u16(w, s->lift_epoch);
        put_u8(w, s->lift_status);
        put_u16(w, s->lift_zero_frames);
        put_u16(w, s->lift_peak_step);
        put_u32(w, s->vehicle_calibration);
        put_u16(w, s->state_slot);
        put_u16(w, s->lift_interval_max_us);
        put_u16(w, s->lift_count_age_us);
        if (s->battery_present) {
            put_u16(w, s->battery_adc);
        }
        break;
    }
#if defined(FW_CORE_BENCH)
    case LINK_BENCH_SET: {
        const link_bench_set *b = &m->u.bench_set;
        put_u32(w, b->boot_id);
        put_u64(w, b->echo_mcu_time_us);
        put_u32(w, b->run_id);
        put_u8(w, b->mode);
        put_u8(w, b->axis);
        put_u8(w, b->source);
        put_u8(w, (uint8_t)b->count_sign);
        put_u32(w, b->bypass);
        for (int i = 0; i < 4; i++) {
            put_u16(w, b->duty_max_e4[i]);
        }
        for (int i = 0; i < 4; i++) {
            put_u32(w, b->time_ms[i]);
        }
        put_u32(w, (uint32_t)b->stop_counts);
        put_u8(w, b->drv_cfg);
        put_u16(w, b->current_limit_ma);
        break;
    }
    case LINK_BENCH_HOLD: {
        const link_bench_hold *h = &m->u.bench_hold;
        put_u32(w, h->boot_id);
        put_u16(w, h->arm_gen);
        put_u64(w, h->echo_mcu_time_us);
        put_u16(w, h->valid_after_echo_ms);
        put_u32(w, h->run_id);
        put_u8(w, h->axis);
        put_u8(w, h->source);
        put_u8(w, h->target_kind);
        put_u32(w, (uint32_t)h->target_value);
        put_u16(w, h->cpr);
        put_f32(w, h->kp);
        put_f32(w, h->ki);
        put_f32(w, h->kd);
        put_u16(w, h->deadband_counts);
        put_u16(w, h->duty_max_e4);
        put_u16(w, h->min_duty_e4);
        put_u8(w, (uint8_t)h->sign);
        put_u16(w, h->slew_e4_per_s);
        put_u16(w, h->current_limit_ma);
        break;
    }
    case LINK_BENCH_ARM: {
        const link_bench_arm *a = &m->u.bench_arm;
        put_u32(w, a->boot_id);
        put_u64(w, a->echo_mcu_time_us);
        put_u32(w, a->run_id);
        break;
    }
    case LINK_BENCH_STATE: {
        const link_bench_state *b = &m->u.bench_state;
        put_u16(w, b->pair_seq);
        put_u32(w, b->run_id);
        put_u32(w, b->result_run_id);
        put_u8(w, b->axis);
        put_u8(w, b->source);
        put_u8(w, b->count_state);
        put_u8(w, b->kth_lost);
        put_u16(w, b->raw_angle);
        put_u32(w, (uint32_t)b->cumulative);
        put_u32(w, (uint32_t)b->target);
        put_u32(w, (uint32_t)b->distance_ref);
        put_u32(w, (uint32_t)b->cut_position);
        put_u8(w, b->stop_reason);
        put_u8(w, b->distance_confirm);
        put_u16(w, b->blocked);
        put_u16(w, b->dropped_pairs);
        put_u16(w, b->evidence_age_ms);
        put_u16(w, b->end_evidence_age_ms);
        put_u8(w, b->mcu_bypass);
        put_u8(w, b->drive);
        put_u8(w, b->conn_gen);
        put_u8(w, b->run_flags);
        put_u8(w, b->result_axis);
        put_u8(w, b->result_source);
        put_u16(w, b->deadband_entries);
        put_u8(w, b->result_bypass);
        break;
    }
#endif
    default:
        break;
    }
}

static void get_payload(rd *r, link_msg *m)
{
    switch (m->type) {
    case LINK_DRIVE: {
        link_drive *d = &m->u.drive;
        d->left_wheel_rad_s = get_f32(r);
        d->right_wheel_rad_s = get_f32(r);
        d->steering_rad = get_f32(r);
        d->lift_m = get_f32(r);
        d->valid_after_echo_ms = get_u16(r);
        d->flags = get_u8(r);
        d->arm_gen = get_u16(r);
        d->boot_id = get_u32(r);
        d->echo_mcu_time_us = get_u64(r);
        break;
    }
    case LINK_ARM:
        m->u.arm.boot_id = get_u32(r);
        m->u.arm.echo_mcu_time_us = get_u64(r);
        m->u.arm.teleop_flags = 0; /* the 12-byte ARM: no flags (plan 1.1) */
        m->u.arm.flags_present = false;
        break;
    case LINK_CLEAR_FAULTS:
        m->u.clear.boot_id = get_u32(r);
        break;
    case LINK_COMMISSION: {
        link_commission *c = &m->u.commission;
        c->axis = get_u8(r);
        c->duty_e4 = (int16_t)get_u16(r);
        c->valid_after_echo_ms = get_u16(r);
        c->arm_gen = get_u16(r);
        c->boot_id = get_u32(r);
        c->echo_mcu_time_us = get_u64(r);
        break;
    }
    case LINK_STATE: {
        link_state *s = &m->u.state;
        s->mcu_time_us = get_u64(r);
        s->boot_id = get_u32(r);
        s->arm_gen = get_u16(r);
        s->last_rx_seq = get_u16(r);
        s->mode = get_u8(r);
        s->reject_reason = get_u8(r);
        s->fault_flags = get_u32(r);
        s->wheel_count_left = (int32_t)get_u32(r);
        s->wheel_count_right = (int32_t)get_u32(r);
        s->wheel_rate_left_rad_s = get_f32(r);
        s->wheel_rate_right_rad_s = get_f32(r);
        s->steering_rad = get_f32(r);
        s->lift_m = get_f32(r);
        for (int i = 0; i < 4; i++) {
            s->current_ma[i] = (int16_t)get_u16(r);
        }
        for (int i = 0; i < 4; i++) {
            s->duty_e4[i] = (int16_t)get_u16(r);
        }
        for (int i = 0; i < 4; i++) {
            s->driver_status[i] = get_u8(r);
        }
        s->rx_errors = get_u16(r);
        s->cycle_overruns = get_u16(r);
        s->flags = get_u8(r);
        s->reset_cause = get_u8(r);
        for (int i = 0; i < 2; i++) {
            s->kth_frames[i] = get_u16(r);
        }
        for (int i = 0; i < 2; i++) {
            s->kth_crc_errors[i] = get_u16(r);
        }
        for (int i = 0; i < 2; i++) {
            s->kth_alt_crc_errors[i] = get_u16(r);
        }
        s->lift_count = (int32_t)get_u32(r);
        s->lift_origin_count = (int32_t)get_u32(r);
        s->lift_epoch = get_u16(r);
        s->lift_status = get_u8(r);
        s->lift_zero_frames = get_u16(r);
        s->lift_peak_step = get_u16(r);
        s->vehicle_calibration = get_u32(r);
        s->state_slot = get_u16(r);
        s->lift_interval_max_us = get_u16(r);
        s->lift_count_age_us = get_u16(r);
        s->battery_present = false; /* the 109-byte STATE: no battery tail */
        s->battery_adc = 0;
        break;
    }
#if defined(FW_CORE_BENCH)
    case LINK_BENCH_SET: {
        link_bench_set *b = &m->u.bench_set;
        b->boot_id = get_u32(r);
        b->echo_mcu_time_us = get_u64(r);
        b->run_id = get_u32(r);
        b->mode = get_u8(r);
        b->axis = get_u8(r);
        b->source = get_u8(r);
        b->count_sign = (int8_t)get_u8(r);
        b->bypass = get_u32(r);
        for (int i = 0; i < 4; i++) {
            b->duty_max_e4[i] = get_u16(r);
        }
        for (int i = 0; i < 4; i++) {
            b->time_ms[i] = get_u32(r);
        }
        b->stop_counts = (int32_t)get_u32(r);
        b->drv_cfg = get_u8(r);
        b->current_limit_ma = get_u16(r);
        break;
    }
    case LINK_BENCH_HOLD: {
        link_bench_hold *h = &m->u.bench_hold;
        h->boot_id = get_u32(r);
        h->arm_gen = get_u16(r);
        h->echo_mcu_time_us = get_u64(r);
        h->valid_after_echo_ms = get_u16(r);
        h->run_id = get_u32(r);
        h->axis = get_u8(r);
        h->source = get_u8(r);
        h->target_kind = get_u8(r);
        h->target_value = (int32_t)get_u32(r);
        h->cpr = get_u16(r);
        h->kp = get_f32(r);
        h->ki = get_f32(r);
        h->kd = get_f32(r);
        h->deadband_counts = get_u16(r);
        h->duty_max_e4 = get_u16(r);
        h->min_duty_e4 = get_u16(r);
        h->sign = (int8_t)get_u8(r);
        h->slew_e4_per_s = get_u16(r);
        h->current_limit_ma = get_u16(r);
        break;
    }
    case LINK_BENCH_ARM: {
        link_bench_arm *a = &m->u.bench_arm;
        a->boot_id = get_u32(r);
        a->echo_mcu_time_us = get_u64(r);
        a->run_id = get_u32(r);
        break;
    }
    case LINK_BENCH_STATE: {
        link_bench_state *b = &m->u.bench_state;
        b->pair_seq = get_u16(r);
        b->run_id = get_u32(r);
        b->result_run_id = get_u32(r);
        b->axis = get_u8(r);
        b->source = get_u8(r);
        b->count_state = get_u8(r);
        b->kth_lost = get_u8(r);
        b->raw_angle = get_u16(r);
        b->cumulative = (int32_t)get_u32(r);
        b->target = (int32_t)get_u32(r);
        b->distance_ref = (int32_t)get_u32(r);
        b->cut_position = (int32_t)get_u32(r);
        b->stop_reason = get_u8(r);
        b->distance_confirm = get_u8(r);
        b->blocked = get_u16(r);
        b->dropped_pairs = get_u16(r);
        b->evidence_age_ms = get_u16(r);
        b->end_evidence_age_ms = get_u16(r);
        b->mcu_bypass = get_u8(r);
        b->drive = get_u8(r);
        b->conn_gen = get_u8(r);
        b->run_flags = get_u8(r);
        b->result_axis = get_u8(r);
        b->result_source = get_u8(r);
        b->deadband_entries = get_u16(r);
        b->result_bypass = get_u8(r);
        break;
    }
#endif
    default:
        break;
    }
}

size_t link_encode(const link_msg *msg, uint8_t *wire, size_t cap)
{
    size_t plen = payload_len(msg->type);
    if (plen == SIZE_MAX) {
        return 0;
    }
    if (msg->type == LINK_ARM && msg->u.arm.flags_present) {
        plen = ARM_FLAGS_LEN;
    }
    if (msg->type == LINK_STATE && msg->u.state.battery_present) {
        plen = STATE_BATTERY_LEN;
    }
    uint8_t body[LINK_BODY_MAX];
    wr w = {body};
    put_u8(&w, LINK_VERSION);
    put_u8(&w, msg->type);
    put_u16(&w, msg->seq);
    put_payload(&w, msg);
    size_t len = HEADER_LEN + plen;
    put_u16(&w, crc16_ccitt_false(body, len));
    len += CRC_LEN;
    if (cap < 1) {
        return 0;
    }
    size_t n = cobs_encode(body, len, wire, cap - 1);
    if (n == 0) {
        return 0;
    }
    wire[n] = 0x00;
    return n + 1;
}

link_status link_decode_body(const uint8_t *body, size_t len, link_msg *out)
{
    if (len > LINK_BODY_MAX) {
        return LINK_OVERSIZE;
    }
    if (len < HEADER_LEN + CRC_LEN) {
        return LINK_BAD_LENGTH;
    }
    uint16_t crc = (uint16_t)(body[len - 2] | (body[len - 1] << 8));
    if (crc16_ccitt_false(body, len - CRC_LEN) != crc) {
        return LINK_BAD_CRC;
    }
    if (body[0] != LINK_VERSION) {
        return LINK_BAD_VERSION;
    }
    size_t plen = payload_len(body[1]);
    if (plen == SIZE_MAX) {
        return LINK_BAD_TYPE;
    }
    bool arm_flags = body[1] == LINK_ARM && len == HEADER_LEN + ARM_FLAGS_LEN + CRC_LEN;
    bool state_battery = body[1] == LINK_STATE && len == HEADER_LEN + STATE_BATTERY_LEN + CRC_LEN;
    if (len != HEADER_LEN + plen + CRC_LEN && !arm_flags && !state_battery) {
        return LINK_BAD_LENGTH;
    }
    rd r = {body + 1}; /* past the version byte */
    out->type = get_u8(&r);
    out->seq = get_u16(&r);
    get_payload(&r, out);
    if (arm_flags) {
        out->u.arm.teleop_flags = get_u8(&r);
        out->u.arm.flags_present = true;
    }
    if (state_battery) {
        out->u.state.battery_adc = get_u16(&r);
        out->u.state.battery_present = true;
    }
    return LINK_OK;
}

void link_rx_init(link_rx *rx)
{
    rx->len = 0;
    rx->overflow = false;
    rx->errors = 0;
}

static void count_error(link_rx *rx)
{
    if (rx->errors < UINT16_MAX) {
        rx->errors++;
    }
}

bool link_rx_feed(link_rx *rx, uint8_t byte, link_msg *out)
{
    if (byte != 0x00) {
        if (rx->len < ENCODED_MAX) {
            rx->buf[rx->len++] = byte;
        } else {
            rx->overflow = true;
        }
        return false;
    }
    size_t len = rx->len;
    bool overflow = rx->overflow;
    rx->len = 0;
    rx->overflow = false;
    if (len == 0 && !overflow) {
        return false; /* empty frame: not an error */
    }
    uint8_t body[LINK_BODY_MAX + 1];
    size_t n = overflow ? 0 : cobs_decode(rx->buf, len, body, sizeof body);
    if (n == 0 || link_decode_body(body, n, out) != LINK_OK) {
        count_error(rx);
        return false;
    }
    return true;
}

bool link_seq_newer(uint16_t candidate, uint16_t last)
{
    return (int16_t)(uint16_t)(candidate - last) > 0;
}
