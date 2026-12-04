/* Bench image (bench console plan 4.2, A1b-1): one KTH7801 axis's travel counter -- since the lift multi-turn plan
   2.1 a thin wrapper of fw/kth_turns.h with the bench's bounds below.

   The 12-bit angle is unwrapped frame by frame into a 32-bit modular count. A 0x0000 frame passes the CRC and is
   also what a MISO stuck low reads, so it is counted only near the sensor's zero and only tentatively: the next
   non-zero frame re-anchors the count from the last trusted (non-zero) sample. Every interval is measured on the
   frames' acquisition times (the board's SPI completion time, widened to 64 bits), never on the tick that consumed
   them. Compiled only with FW_CORE_BENCH. */
#ifndef FW_BENCH_KTH_H
#define FW_BENCH_KTH_H

#include <stdbool.h>
#include <stdint.h>

#include "fw/crc.h"
#include "fw/kth_turns.h"

#if defined(FW_CORE_BENCH)

#define BENCH_KTH_STEP_PER_MS 512u /* counts a ms: the step bound (125 sensor turns/s) */
#define BENCH_KTH_GAP_US 3000u     /* no countable frame for longer, or a frame older than this: the count is lost */
#define BENCH_KTH_ZERO_NEAR 512u   /* a 0x0000 frame is countable only this close to the sensor's zero */

/* bench_kth_tick result bits */
#define BENCH_KTH_COUNTED_ZERO KTH_TURNS_COUNTED_ZERO /* a 0x0000 frame counted (tentative) */
#define BENCH_KTH_TRUSTED KTH_TURNS_TRUSTED           /* a non-zero frame counted: the count re-anchored on it */
#define BENCH_KTH_LOST KTH_TURNS_LOST                 /* the count was lost this tick */
#define BENCH_KTH_RECOVERED KTH_TURNS_RECOVERED       /* the first normal step after a loss (with TRUSTED) */

/* The counter itself (fw/kth_turns.h): have, lost, base_*, trust_*, last_*, cum, losses and the diagnostics. */
typedef kth_turns bench_kth;

void bench_kth_reset(bench_kth *k);

/* One control tick. fresh: a frame was consumed this tick, acquired at t_acq (64-bit, never after now). Returns
   BENCH_KTH_* bits. */
/* zero_value (bench10 DRIVE_BENCH_KTH_ZERO): a decoded 0x0000 is the value 0 like any other frame */
uint8_t bench_kth_tick(bench_kth *k, bool fresh, uint16_t frame, kth_crc_variant v, uint64_t t_acq, uint64_t now,
                       bool zero_value);

/* a - b as a signed difference of two modular counts (both converted to unsigned before the subtraction). */
int32_t bench_kth_diff(uint32_t a, uint32_t b);

#endif /* FW_CORE_BENCH */
#endif
