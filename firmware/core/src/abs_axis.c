#include "fw/abs_axis.h"

#include <math.h>

#define PI_F 3.14159265358979323846f
#define TWO_PI_F 6.28318530717958647692f

bool kth7801_decode(uint16_t frame, kth_crc_variant v, uint16_t *angle12)
{
    uint16_t angle = (uint16_t)(frame >> 4);
    if (crc4_kth7801(angle, v) != (frame & 0xFu)) {
        return false;
    }
    *angle12 = angle;
    return true;
}

bool abs_axis_config_valid(const abs_axis_config *c)
{
    if ((c->sign != 1 && c->sign != -1) || c->invalid_limit == 0 || !isfinite(c->zero_offset_rad) ||
        fabsf(c->zero_offset_rad) > TWO_PI_F || !isfinite(c->sensor_per_joint) ||
        !(c->sensor_per_joint > 0.0f) || !isfinite(c->min_joint) || !isfinite(c->max_joint) ||
        !(c->min_joint < c->max_joint)) {
        return false;
    }
    /* The joint range, seen on the sensor, must stay inside (-pi, pi). */
    float reach = fmaxf(fabsf(c->min_joint), fabsf(c->max_joint)) * c->sensor_per_joint;
    return reach < PI_F;
}

void abs_axis_init(abs_axis *a)
{
    a->position = 0.0f;
    a->valid = false;
    a->out_of_range = false;
    a->bad_streak = 0;
    a->frames = 0;
    a->crc_errors = 0;
    a->alt_crc_errors = 0;
    a->last_angle = 0;
    a->have_angle = false;
    a->zero_rejects = 0;
}

/* Into (-pi, pi] in bounded time (no subtract loop that a large input could stall). */
static float wrap_pi(float x)
{
    x = fmodf(x, TWO_PI_F); /* (-2pi, 2pi) */
    if (x > PI_F) {
        x -= TWO_PI_F;
    } else if (x <= -PI_F) {
        x += TWO_PI_F;
    }
    return x;
}

void abs_axis_update(abs_axis *a, const abs_axis_config *c, uint16_t frame, bool fresh)
{
    uint16_t angle = 0;
    bool good = fresh && kth7801_decode(frame, c->crc, &angle);
    if (fresh) {
        a->frames++;
        if (!good) {
            a->crc_errors++;
        }
        kth_crc_variant other =
            c->crc == KTH_CRC_G704_BYTES ? KTH_CRC_REFLECTED_MSB_FIRST : KTH_CRC_G704_BYTES;
        if (crc4_kth7801((uint16_t)(frame >> 4), other) != (frame & 0xFu)) {
            a->alt_crc_errors++;
        }
    }
    if (good && angle == 0u &&
        !(a->have_angle && (a->last_angle <= ABS_AXIS_ZERO_NEAR || a->last_angle >= 4096u - ABS_AXIS_ZERO_NEAR))) {
        good = false; /* a 0x0000 not next to 0: a MISO stuck low, not the value 0 (header) */
        a->zero_rejects++;
    }
    if (!good) {
        if (a->bad_streak < UINT16_MAX) {
            a->bad_streak++;
        }
        if (a->bad_streak >= c->invalid_limit) {
            a->valid = false;
        }
        return;
    }
    a->bad_streak = 0;
    a->last_angle = angle;
    a->have_angle = true;
    float sensor = wrap_pi((float)angle * TWO_PI_F / 4096.0f - c->zero_offset_rad);
    a->position = (float)c->sign * sensor / c->sensor_per_joint;
    a->valid = true;
    a->out_of_range = a->position < c->min_joint || a->position > c->max_joint;
}
