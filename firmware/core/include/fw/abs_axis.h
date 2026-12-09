/* KTH7801 absolute angle frames -> one joint position with validity (design section 5). */
#ifndef FW_ABS_AXIS_H
#define FW_ABS_AXIS_H

#include <stdbool.h>
#include <stdint.h>

#include "fw/crc.h"

typedef struct {
    kth_crc_variant crc;
    float zero_offset_rad;  /* sensor angle at joint zero */
    int8_t sign;            /* +1 or -1 */
    float sensor_per_joint; /* sensor radians per joint unit (> 0) */
    float min_joint, max_joint;
    uint16_t invalid_limit; /* consecutive failed samples before the axis is invalid (>= 1) */
} abs_axis_config;

/* A KTH7801 frame 0x0000 (angle 0) passes the CRC under both variants, and it is also what a MISO stuck low reads. The
   raw angle may cross 0 inside the joint range (the magnet cannot be refitted, 2026-12-08), so 0 is told apart by the
   last trusted angle: a 0x0000 right after an angle within this many counts of 0 is the value 0; after any other angle,
   or as the first frame of a boot, it is a failed sample like a CRC error (a jump from far to exactly 0 in one 1 ms
   period is not motion), and invalid_limit of them in a row make the axis invalid. */
#define ABS_AXIS_ZERO_NEAR 16u

typedef struct {
    float position; /* joint units; held through failed samples */
    bool valid;
    bool out_of_range;
    uint16_t bad_streak;
    /* Fresh frames, and of those the ones whose CRC fails under the configured variant and under the
       other variant (diagnostic only, mcu-link/3 3.3). Cleared by abs_axis_init alone, i.e. at boot. */
    uint32_t frames;
    uint32_t crc_errors;
    uint32_t alt_crc_errors;
    uint16_t last_angle; /* the last trusted raw angle (valid when have_angle) */
    bool have_angle;
    uint32_t zero_rejects; /* 0x0000 frames taken as failed samples (diagnostic, not on the wire) */
} abs_axis;

/* 16-bit SPI word = angle (bits 15..4) | CRC-4 (bits 3..0). */
bool kth7801_decode(uint16_t frame, kth_crc_variant v, uint16_t *angle12);

/* The joint range must not reach the +-pi cut of the wrapped sensor angle. */
bool abs_axis_config_valid(const abs_axis_config *c);

void abs_axis_init(abs_axis *a);

/* fresh = the HAL received this frame in the current cycle. */
void abs_axis_update(abs_axis *a, const abs_axis_config *c, uint16_t frame, bool fresh);

#endif
