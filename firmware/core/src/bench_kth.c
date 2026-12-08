/* Bench image: one KTH7801 axis's travel counter (fw/bench_kth.h, bench console plan 4.2 A1b-1 decision 2), a thin
   wrapper of fw/kth_turns.h with the bench's bounds (lift multi-turn plan 2.1). */
#include "fw/bench_kth.h"

#if defined(FW_CORE_BENCH)

/* the bench passes one time (t_lo = t_hi): no read is ever too long */
static const kth_turns_config BENCH_KTH_CONFIG = {BENCH_KTH_STEP_PER_MS, BENCH_KTH_GAP_US, BENCH_KTH_ZERO_NEAR,
                                                  BENCH_KTH_GAP_US, 0xffffffffu
#if defined(FW_CORE_LIFT_MULTITURN) /* the host model's core: unused by the bench counter (lift_turns only) */
                                                  ,
                                                  BENCH_KTH_GAP_US
#endif
};

int32_t bench_kth_diff(uint32_t a, uint32_t b)
{
    return kth_turns_diff(a, b);
}

void bench_kth_reset(bench_kth *k)
{
    kth_turns_reset(k);
}

uint8_t bench_kth_tick(bench_kth *k, bool fresh, uint16_t frame, kth_crc_variant v, uint64_t t_acq, uint64_t now,
                       bool zero_value)
{
    return kth_turns_tick(k, &BENCH_KTH_CONFIG, fresh, frame, v, t_acq, t_acq, now, zero_value); /* unchanged */
}

#endif /* FW_CORE_BENCH */
