#include "fw/drive.h"

#include <math.h>
#include <string.h>

#define US_PER_MS 1000u
#define TWO_PI_F 6.28318530717958647692f
#define CM_AXIS_NONE 0xFFu
/* Single-axis commissioning (fw-single) is compiled in only with FW_CORE_SINGLE_AXIS. */
#if defined(FW_CORE_SINGLE_AXIS)
#define SINGLE_AXIS(c) ((c)->commission_single_axis)
#else
#define SINGLE_AXIS(c) false
#endif
/* The bench image (contract 8) is compiled in only with FW_CORE_BENCH. */
#if defined(FW_CORE_BENCH)
#define BENCH(c) ((c)->bench_build)
#else
#define BENCH(c) false
#endif
#if defined(FW_CORE_LIFT_MULTITURN)
#define LIFT_RANGE_MARGIN_M 0.005f
/* the multi-turn lift is on when the configuration carries a lift_axis (an all-zero one is off) */
#define LIFT_MT(c) ((c)->lift_axis.counts_per_m > 0.0f)
#endif
#define HALF_RANGE_MARGIN 16383.0f /* half of the 16-bit difference's half range */

/* Bits cleared by a successful ARM rather than by CLEAR_FAULTS: the expiry and commissioning
   time limit, and the encoder judgements a commission build only reports (design 3.1). In a
   normal build the encoder bits come with FAULT, where ARM is refused, so this cannot clear them.
 */
#define ARM_CLEARS                                                                                 \
    (DRIVE_FAULT_COMMAND_TIMEOUT | DRIVE_FAULT_COMMISSION_TIME_LIMIT |                             \
     DRIVE_FAULT_ENCODER_STUCK(0) | DRIVE_FAULT_ENCODER_STUCK(1) |                                 \
     DRIVE_FAULT_ENCODER_POLARITY(0) | DRIVE_FAULT_ENCODER_POLARITY(1))

static bool finite_pos(float x)
{
    return isfinite(x) && x > 0.0f;
}

static bool pi_valid(const pi_config *p)
{
    return isfinite(p->kp) && p->kp >= 0.0f && isfinite(p->ki) && p->ki >= 0.0f &&
           isfinite(p->kff) && p->kff >= 0.0f && finite_pos(p->out_max) && p->out_max <= 1.0f &&
           isfinite(p->deadband) && p->deadband >= 0.0f;
}

/* The most a DRIVE's wheel target may be: a DEGRADE arming's wheels run open loop, by a person's hand up to the full duty
   (user 2026-12-23), the closed loop's limit is the vehicle's. */
static float wheel_limit(const drive *d)
{
    const drive_config *c = d->cfg;
    return d->degrade && c->open_loop_wheel_rad_s > 0.0f ? c->open_loop_wheel_rad_s : c->max_wheel_rad_s;
}

bool drive_config_valid(const drive_config *c)
{
    const uint32_t max_us = 0x7FFFFFFFu;
    const uint32_t max_ms = max_us / US_PER_MS;
    /* period >= 1 ms: mcu-link/3 3.3 promises at most 1000 KTH counts per axis per second. */
    if (c->period_us < 1000u || c->period_us > max_us / 2u || c->command_timeout_ms == 0 ||
        c->command_timeout_ms > 0xFFFFu || c->stop_grace_ms > max_ms || c->driver_retry_ms == 0 ||
        c->driver_retry_ms > max_ms || c->driver_wake_us > max_us ||
        c->spi_timeout_us < 2u * c->period_us || c->spi_timeout_us > max_us ||
        c->status_poll_ms == 0 || c->status_poll_ms > max_ms || c->overrun_limit == 0 ||
        c->adc_invalid_limit == 0 || c->overcurrent_hold_ms == 0 ||
        c->overcurrent_hold_ms > max_ms || c->lift_turns.step_per_ms == 0u || c->lift_turns.gap_us == 0u ||
        c->lift_turns.gap_us > max_us || c->lift_turns.zero_near >= 2048u || c->lift_turns.late_us == 0u ||
        c->lift_turns.late_us > max_us || c->lift_turns.bundle_max_us == 0u ||
        c->lift_turns.bundle_max_us >= 500u || 2u * c->lift_turns.bundle_max_us >= c->lift_turns.gap_us) {
        /* bundle_max_us: two reads leave a positive lower bound of a 1 kHz interval and of the gap (Codex lift r23) */
        return false;
    }
#if defined(FW_CORE_LIFT_MULTITURN)
    {
        /* lift L2a-1 (plan 2.3): an all-zero lift_axis is off (the abs_axis lift); otherwise a finite scale and range
           whose counts stay far inside the i32 difference. 0x0000 frames keep L1a's gap rule (Codex L2a impl r1 P1-2:
           a longer hold re-anchors over an interval the physical speed bound cannot keep inside half a turn). The
           range holds 0 m: the origin is the forks at power-on, the floor, so a range above it would fault the first
           trusted count (Codex L2a impl r4 P2-1). */
        const lift_axis_config *la = &c->lift_axis;
        bool off = la->counts_per_m == 0.0f && la->count_sign == 0 && la->min_m == 0.0f && la->max_m == 0.0f;
        if (!off && (!finite_pos(la->counts_per_m) || (la->count_sign != 1 && la->count_sign != -1) ||
                     !isfinite(la->min_m) || !isfinite(la->max_m) || !(la->min_m <= 0.0f && la->max_m > 0.0f) ||
                     !(fmaxf(fabsf(la->min_m), fabsf(la->max_m)) * la->counts_per_m < 1073741824.0f))) {
            return false;
        }
    }
#endif
#if defined(FW_CORE_LIFT_OPEN)
    {
        /* L2a-2 (plan 3): the open-loop press's values; all 0 only where it is off (no multi-turn lift) */
        const lift_lower_config *lw = &c->lift_lower;
        bool off = lw->duty == 0.0f && lw->raise_duty == 0.0f;
#if defined(FW_CORE_LIFT_MULTITURN)
        off = off && !LIFT_MT(c);
#endif
        if (!off &&
            (!finite_pos(lw->duty) || !(lw->duty_max <= 1.0f) || !(lw->duty <= lw->duty_max) ||
             lw->press_max_ms == 0u || !(lw->raise_duty >= 0.0f && lw->raise_duty <= lw->duty_max) ||
             (lw->sign != 1 && lw->sign != -1) ||
             lw->press_max_ms > 10000u || !finite_pos(lw->bottom_a) || lw->bottom_ms == 0u ||
             lw->bottom_ms > lw->press_max_ms || lw->stall_window_ms == 0u ||
             lw->stall_after_ms + lw->stall_window_ms > lw->press_max_ms)) {
            return false;
        }
    }
#endif
    {
        /* lift multi-turn plan 2.3: a step the gap allows stays within 1536 counts and within half a turn less the
           zero band (Codex lift r18 P2-3) */
        uint32_t window = 2048u - c->lift_turns.zero_near;
        if (window > 1536u) {
            window = 1536u;
        }
        if ((uint64_t)c->lift_turns.step_per_ms * c->lift_turns.gap_us > (uint64_t)window * 1000u) {
            return false;
        }
    }
    for (int i = 0; i < 2; i++) {
        const wheel_enc_config *w = &c->wheel[i];
        if (w->counts_per_rev == 0 || w->window == 0 || w->window > WHEEL_ENC_WINDOW_MAX ||
            (w->sign != 1 && w->sign != -1)) {
            return false;
        }
    }
    if (!pi_valid(&c->wheel_pi) || !pi_valid(&c->steer_pi) || !pi_valid(&c->lift_pi) ||
        !abs_axis_config_valid(&c->steer) || !abs_axis_config_valid(&c->lift) ||
        !finite_pos(c->steer_rate_max) || !finite_pos(c->lift_rate_max) ||
        !finite_pos(c->max_wheel_rad_s) || !isfinite(c->open_loop_wheel_rad_s) ||
        !(c->open_loop_wheel_rad_s >= 0.0f) || !drv8244_config3_valid(c->drv_config3) ||
        !(c->steer_command_margin >= 0.0f) || !isfinite(c->steer_command_margin) ||
        !(c->steer.min_joint + c->steer_command_margin < c->steer.max_joint - c->steer_command_margin) ||
        !finite_pos(c->ipropi_ohm) || !finite_pos(c->ipropi_gain) || !finite_pos(c->adc_vref_v) ||
        c->adc_full_scale == 0) {
        return false;
    }
    if (c->steer_stall_ms != 0u &&
        !(c->steer_hold_duty > 0.0f && c->steer_hold_duty < c->steer_stall_duty && c->steer_stall_duty <= 1.0f &&
          finite_pos(c->steer_stall_move_rad))) {
        return false;
    }
    for (int ch = 0; ch < DRIVE_CH_COUNT; ch++) {
        if ((c->duty_sign[ch] != 1 && c->duty_sign[ch] != -1) ||
            !finite_pos(c->overcurrent_a[ch])) {
            return false;
        }
    }
    /* v2: build identity. */
    if ((c->hil_plant && !c->outputs_locked) || (c->hil_plant && c->commission_build)) {
        return false;
    }
    /* The waiver only means something for an open normal build without a pin. */
    if (c->estop_waived &&
        (c->estop_wired || c->outputs_locked || c->commission_build || c->hil_plant)) {
        return false;
    }
    /* Single-axis commissioning: an open commissioning build only (plan 2026-11-25 PR-B). */
    if (SINGLE_AXIS(c) && (!c->commission_build || c->outputs_locked || c->hil_plant)) {
        return false;
    }
    /* The bench image: an open commissioning build only, never single-axis at the same time. */
    if (BENCH(c) && (!c->commission_build || c->outputs_locked || c->hil_plant || SINGLE_AXIS(c))) {
        return false;
    }
    if (c->commission_build) {
        for (int ch = 0; ch < DRIVE_CH_COUNT; ch++) {
            if (c->commission_duty_max_e4[ch] == 0 || c->commission_duty_max_e4[ch] > 10000u ||
                c->commission_time_ms[ch] == 0 || c->commission_time_ms[ch] > max_ms) {
                return false;
            }
        }
    }
    /* v2: slew and encoder fault detection. */
    if (!finite_pos(c->wheel_duty_slew_per_s) || !finite_pos(c->wheel_duty_fall_per_s) || c->enc_gap_max_us < 2u * c->period_us ||
        c->enc_gap_max_us > max_us || !finite_pos(c->enc_phys_max_rad_s) ||
        !(c->wheel_regen_floor_per_rad_s >= 0.0f && c->wheel_regen_floor_per_rad_s <= 1.0f) ||
        !(c->wheel_regen_from_rad_s >= 0.0f && isfinite(c->wheel_regen_from_rad_s)) ||
        !finite_pos(c->enc_jump_rad_s) || !finite_pos(c->enc_stuck_duty) ||
        c->enc_stuck_duty > 1.0f || c->enc_stuck_ms == 0 || c->enc_stuck_ms > max_ms ||
        c->enc_stuck_counts == 0 || !finite_pos(c->enc_polarity_duty) ||
        c->enc_polarity_duty > 1.0f || c->enc_polarity_ms == 0 || c->enc_polarity_ms > max_ms ||
        !finite_pos(c->enc_polarity_rise_rad_s) || c->enc_polarity_persist_ms > max_ms) {
        return false;
    }
    for (int i = 0; i < 2; i++) {
        /* The largest real step inside the allowed gap must not fold in 16 bits (design 5). */
        float counts = (float)c->enc_gap_max_us * 1e-6f * c->enc_phys_max_rad_s *
                       (float)c->wheel[i].counts_per_rev / TWO_PI_F;
        if (!(counts <= HALF_RANGE_MARGIN)) {
            return false;
        }
        /* The persistence window must outlast the rise check (window + rise time). */
        uint64_t window_ms = (uint64_t)c->wheel[i].window * c->period_us / US_PER_MS;
        if ((uint64_t)c->enc_polarity_persist_ms <= window_ms + c->enc_polarity_ms) {
            return false;
        }
    }
    return true;
}

/* ---- bench image (contract 8) --------------------------------------------------------- */

#if defined(FW_CORE_BENCH)
/* The KTH counter of an axis (M 0, H 1; plan 4.2 A1b-1). */
static int kth_index(uint8_t axis)
{
    return axis == DRIVE_CH_M ? 0 : 1;
}

/* The evidence age of this run (ms): 0xFFFF none yet since the ARM, 0xFFFE saturated. */
static uint16_t bench_age(const drive *d)
{
    if (!d->run_ev) {
        return 0xFFFFu;
    }
    if (d->run_ev_t >= d->time_us) {
        return 0u; /* a sample of this tick, possibly acquired after its time (plan 4.5 decision 8) */
    }
    uint64_t a = (d->time_us - d->run_ev_t) / US_PER_MS;
    return a >= 0xFFFEu ? 0xFFFEu : (uint16_t)a;
}

/* The MT view's wheel for a run axis (L 0, R 1). */
static int mt_wheel(uint8_t axis)
{
    return axis == DRIVE_CH_R ? 1 : 0;
}

/* The count view of a run's source, this tick's trusted bit and the sample's acquisition lower bound. */
static const bench_kth *src_view(const drive *d, uint8_t axis, uint8_t source, uint8_t *bits, bool *lo_known,
                                 uint64_t *lo)
{
    if (source == DRIVE_BENCH_SOURCE_MT) {
        int w = mt_wheel(axis);
        *bits = d->mt_bits[w];
        *lo_known = d->mt_lo_known[w];
        *lo = d->mt_lo[w];
        return &d->mt[w];
    }
    int i = kth_index(axis);
    *bits = d->kth_bits[i];
    *lo_known = d->kth_lo_known[i];
    *lo = d->kth_lo[i];
    return &d->kth[i];
}
#endif

/* The run ends (a run that drove gets its result, kept until the next BENCH_ARM consumes a new SET). Only
   the first cause is recorded. */
#if defined(FW_CORE_BENCH)
static void bench_end(drive *d, uint8_t reason);
static void enter_stopping(drive *d, uint32_t why);

/* bench14: this run's driver holds nFAULT and its status byte names an overheat or overcurrent the run asked to
   latch -- the chip stays off until a clear, so the run ends with that cause (the time is the record's) */
static void bench_latched_end(drive *d, uint32_t nfault)
{
    if (!BENCH(d->cfg) || !d->run_active || d->mode != DRIVE_MODE_ARMED || d->run_drive != DRIVE_BENCH_RUN_DRIVING ||
        (nfault & DRIVE_FAULT_DRIVER(d->run_axis)) == 0u) {
        return;
    }
    uint8_t st = d->driver_status[d->run_axis];
    uint8_t why = DRIVE_BENCH_STOP_NONE;
    if ((d->run_drv_cfg & DRIVE_BENCH_DRV_TSD_LATCH) != 0u && (st & DRV8244_ST_TSD) != 0u) {
        why = DRIVE_BENCH_STOP_TSD_LATCHED;
    } else if ((d->run_drv_cfg & DRIVE_BENCH_DRV_OCP_RETRY) == 0u && (st & DRV8244_ST_OCP) != 0u) {
        why = DRIVE_BENCH_STOP_OCP_LATCHED;
    }
    if (why != DRIVE_BENCH_STOP_NONE) {
        bench_end(d, why);
        enter_stopping(d, 0);
    }
}
#endif

static void bench_end(drive *d, uint8_t reason)
{
#if defined(FW_CORE_BENCH)
    if (!BENCH(d->cfg) || !d->run_active || d->run_drive == DRIVE_BENCH_RUN_ENDED) {
        return;
    }
    if (d->run_drive == DRIVE_BENCH_RUN_DRIVING) {
        d->res_run_id = d->run_id;
        d->res_stop = reason;
        d->res_axis = d->run_axis;
        d->res_source = d->run_source;
        d->res_blocked = 0;
        /* fixed at the end transition (plan 4.2 A1b-1 decision 7) */
        d->res_ref = d->run_ref;
        d->res_stop_counts = d->run_stop;
        d->res_confirm = DRIVE_BENCH_CONFIRM_NONE;
        d->res_flags = 0;
        d->res_cut = 0;
        d->res_end_age = bench_age(d);
        d->res_bypass = d->run_bypass; /* the run's own, fixed at its end (independent review P2-8) */
        if (d->run_kinv_seen) {
            d->res_flags |= DRIVE_BENCH_FLAG_RES_KTH_INVALID_SEEN; /* set after the reset above (plan 4.6) */
        }
        if (d->run_mode == DRIVE_BENCH_MODE_HOLD) {
            d->res_flags |= DRIVE_BENCH_FLAG_RES_HOLD;
        } else if (d->run_stop != 0) {
            d->res_flags |= DRIVE_BENCH_FLAG_RES_DISTANCE;
        }
        if (d->run_source == DRIVE_BENCH_SOURCE_KTH) {
            const bench_kth *k = &d->kth[kth_index(d->run_axis)];
            d->res_cut = k->cum; /* the end position of every run, the cut one included */
            d->res_losses = k->losses;
            if (d->run_unclean || k->losses != d->run_losses0) {
                d->res_flags |= DRIVE_BENCH_FLAG_RES_UNCLEAN;
            }
            if (k->last_zero) {
                d->res_flags |= DRIVE_BENCH_FLAG_RES_TENTATIVE;
            }
            if (d->run_no_ref) {
                d->res_flags |= DRIVE_BENCH_FLAG_RES_NO_REF;
            }
        } else if (d->run_source == DRIVE_BENCH_SOURCE_MT) {
            int w = mt_wheel(d->run_axis);
            const bench_kth *k = &d->mt[w];
            d->res_cut = k->cum; /* the last accepted sample's count */
            d->res_losses = k->losses;
            if (d->run_unclean || k->losses != d->run_losses0) {
                d->res_flags |= DRIVE_BENCH_FLAG_RES_UNCLEAN;
            }
            /* the end position is this tick's sample only once this tick's wheel samples are in and that read
               succeeded (plan 4.5 decision 10); an end before them (an SPI answer) is tentative and may still get a
               loss of this tick attributed */
            if (!d->wheels_done || !(d->mt_bits[w] & BENCH_KTH_TRUSTED)) {
                d->res_flags |= DRIVE_BENCH_FLAG_RES_TENTATIVE;
            }
            if (!d->wheels_done) {
                d->res_pre_wheel = true;
            }
            if (d->run_no_ref) {
                d->res_flags |= DRIVE_BENCH_FLAG_RES_NO_REF;
            }
        }
    }
    d->run_drive = DRIVE_BENCH_RUN_ENDED;
#else
    (void)d;
    (void)reason;
#endif
}

/* The run's overrides end with its arming: the build's defaults again. */
static void bench_close_if_left(drive *d)
{
#if defined(FW_CORE_BENCH)
    if (!BENCH(d->cfg) || !d->run_active ||
        d->mode == DRIVE_MODE_ARMED || d->mode == DRIVE_MODE_STOPPING) {
        return;
    }
    d->run_drive = DRIVE_BENCH_RUN_ENDED;
    d->run_active = false;
    d->run_bypass = 0;
#else
    (void)d;
#endif
}

#if defined(FW_CORE_BENCH)
static bool bench_bypassed(const drive *d, uint32_t bit)
{
    return BENCH(d->cfg) && d->run_active && (d->run_bypass & bit) != 0;
}

#if defined(FW_CORE_BENCH)
/* A received command for a steering or lift axis (plan 4.6 decision 3, keyed on the command's axis -- after the
   arming's L(0) the output axis is still L): an invalid axis is taken under the KTH-invalid bit of this run's axis,
   its stale out_of_range not read; a valid one out of range under its range bit. */
static bool bench_axis_takes(const drive *d, uint8_t axis, const abs_axis *a, uint32_t range_bit)
{
    if (!a->valid) {
        return bench_bypassed(d, DRIVE_BENCH_KTH_INVALID) && d->run_axis == axis;
    }
    return !a->out_of_range || bench_bypassed(d, range_bit);
}

/* The result's KTH-invalid latch: the bit applied, the run driving, its axis invalid this tick (decision 3). */
static void bench_note_kth_invalid(drive *d)
{
    if (!bench_bypassed(d, DRIVE_BENCH_KTH_INVALID) || d->run_drive != DRIVE_BENCH_RUN_DRIVING) {
        return;
    }
    if ((d->run_axis == DRIVE_CH_M && !d->steer.valid) || (d->run_axis == DRIVE_CH_H && !d->lift.valid)) {
        d->run_kinv_seen = true;
    }
}
#endif
#endif

#if defined(FW_CORE_BENCH)
/* The commissioning limits in force: the build's, or the bench run's. */
static uint32_t cm_duty_max_e4(const drive *d, uint8_t ch)
{
    if (BENCH(d->cfg) && d->run_active) {
        return d->run_duty_max_e4[ch];
    }
    return d->cfg->commission_duty_max_e4[ch];
}

static uint32_t cm_time_ms(const drive *d, uint8_t ch)
{
    if (BENCH(d->cfg) && d->run_active) {
        return d->run_time_ms[ch];
    }
    return d->cfg->commission_time_ms[ch];
}
#endif

#if defined(FW_CORE_BENCH)
static void bench_apply_link_change(drive *d, uint32_t now32);
#endif

/* ---- faults ------------------------------------------------------------------------- */

static void enter_fault(drive *d, uint32_t bits)
{
    bench_end(d, DRIVE_BENCH_STOP_FAULT); /* the result only: the outputs and the latch are FAULT's own */
#if defined(FW_CORE_BENCH)
    d->bset_valid = false;
#endif
    d->latched |= bits;
    if (d->mode != DRIVE_MODE_ESTOP) {
        d->mode = DRIVE_MODE_FAULT;
    }
}

/* ---- driver initialisation and SPI (one transaction at a time) --------------------- */

static void queue_frame(drive *d, uint8_t ch, uint16_t frame)
{
    d->spi_pending = true;
    d->spi_ch = ch;
    d->spi_frame = frame;
    d->spi_since_us = d->time_us;
}

static void start_driver_init(drive *d, bool after_clear)
{
    d->drivers_ready = false;
    d->init_after_clear = after_clear;
    d->retry_waiting = false;
    d->init_ch = 0;
    d->init_sdo = 0;
    d->spi_pending = false;
    d->spi_inflight = false; /* its late answer carries an old tag and is dropped */
#if defined(FW_CORE_BENCH)
    drv8244_set_config1(BENCH(d->cfg) ? d->drv_config1_want : 0u); /* bench11 TSD retry; bench14 the run's */
#endif
    drv8244_init_start(&d->ini, (uint32_t)d->time_us, d->cfg->driver_wake_us);
}

/* The CONFIG3 written and read back at initialisation: the bench image's faster slew (bench13), else the board's. */
static uint8_t driver_config3(const drive *d)
{
#if defined(FW_CORE_BENCH)
    if (BENCH(d->cfg)) {
        return d->drv_config3_want; /* bench14: the run's slew, DRV8244_CONFIG3_BENCH unless asked */
    }
#endif
    return d->cfg->drv_config3;
}

static void driver_init_failed(drive *d)
{
    if (d->init_after_clear) {
        /* The clear did not bring the drivers back: latch again (design 4). */
        enter_fault(d, DRIVE_FAULT_DRIVER_NOT_READY);
        d->init_after_clear = false;
    }
    d->spi_pending = false;
    d->spi_inflight = false;
    d->retry_waiting = true;
    d->retry_at_us = d->time_us + (uint64_t)d->cfg->driver_retry_ms * US_PER_MS;
}

static void step_driver_init(drive *d, const drive_inputs *in)
{
    for (;;) {
        if (d->drivers_ready || d->spi_inflight || d->spi_pending) {
            return;
        }
        if (d->retry_waiting) {
            if (d->time_us < d->retry_at_us) {
                return;
            }
            start_driver_init(d, false);
        }
        uint16_t frame;
        if (drv8244_init_next(&d->ini, (uint32_t)d->time_us, d->init_sdo, driver_config3(d),
                              d->cfg->drv_config4, &frame)) {
            queue_frame(d, d->init_ch, frame);
            return;
        }
        if (d->ini.failed) {
            driver_init_failed(d);
            return;
        }
        if (!d->ini.done) {
            return; /* waiting for tREADY */
        }
        if (d->init_ch + 1 < DRIVE_CH_COUNT) {
            d->init_ch++;
            d->init_sdo = 0;
            drv8244_init_start(&d->ini, (uint32_t)d->time_us, 0);
            continue;
        }
        break;
    }
    /* All four configured; CLR_FLT must have released every nFAULT. */
    uint32_t stuck = 0;
    for (int ch = 0; ch < DRIVE_CH_COUNT; ch++) {
        if (in->nfault_low[ch]) {
            stuck |= DRIVE_FAULT_DRIVER(ch);
        }
    }
    if (stuck) {
#if defined(FW_CORE_BENCH)
        if (d->init_after_clear && !(BENCH(d->cfg) && d->bench_drv_report)) {
#else
        if (d->init_after_clear) {
#endif
            d->latched |= stuck; /* bench11: a hot driver under the report window just retries until it cools */
        }
        driver_init_failed(d);
        return;
    }
    d->drivers_ready = true;
    d->init_after_clear = false;
#if defined(FW_CORE_BENCH)
    d->drv_config1_now = d->drv_config1_want; /* bench14: written and read back on all four */
    d->drv_config3_now = d->drv_config3_want;
#endif
    d->poll_ch = 0;
    d->next_poll_us = d->time_us + (uint64_t)d->cfg->status_poll_ms * US_PER_MS;
    if (d->mode == DRIVE_MODE_BOOT) {
        d->mode = DRIVE_MODE_DISARMED;
    }
}

static void step_status_poll(drive *d)
{
    if (!d->drivers_ready || d->spi_inflight || d->spi_pending || d->time_us < d->next_poll_us) {
        return;
    }
    queue_frame(d, d->poll_ch, drv8244_read_frame(DRV8244_REG_FAULT_SUMMARY));
    d->poll_ch = (uint8_t)((d->poll_ch + 1) % DRIVE_CH_COUNT);
    /* Each channel is read once per status_poll_ms. */
    d->next_poll_us = d->time_us + (uint64_t)d->cfg->status_poll_ms * US_PER_MS / DRIVE_CH_COUNT;
}

/* Lost-transaction detection: the app hands responses in at the head of the cycle, so a
   transaction (or a start the HAL keeps refusing) older than spi_timeout_us is lost. */
static void check_spi_timeout(drive *d)
{
    if (!(d->spi_pending || d->spi_inflight) ||
        d->time_us - d->spi_since_us < d->cfg->spi_timeout_us) {
        return;
    }
    uint8_t ch = d->spi_ch;
    if (!d->drivers_ready) {
        driver_init_failed(d);
    } else {
        d->spi_pending = false;
        d->spi_inflight = false;
        enter_fault(d, DRIVE_FAULT_DRIVER(ch));
    }
}

bool drive_spi_next(drive *d, uint8_t *ch, uint16_t *frame, uint32_t *tag)
{
    if (!d->spi_pending || d->spi_inflight) {
        return false;
    }
    *ch = d->spi_ch;
    *frame = d->spi_frame;
    *tag = d->spi_tag + 1u; /* the tag it gets if it starts */
    return true;
}

void drive_spi_started(drive *d)
{
    /* Tags advance only on transactions that really start: while an old one keeps the bus
       busy the HAL refuses new starts, so its tag cannot come round again. */
    d->spi_tag++;
    d->spi_pending = false;
    d->spi_inflight = true; /* spi_since_us keeps counting from when the frame was queued */
}

void drive_spi_result(drive *d, uint8_t ch, uint16_t sdo, uint32_t tag)
{
    if (!d->spi_inflight || tag != d->spi_tag || ch != d->spi_ch || ch >= DRIVE_CH_COUNT) {
        return; /* an answer to a transaction that is no longer current */
    }
    d->spi_inflight = false;
    bool valid = drv8244_response_valid(sdo);
    d->driver_status[ch] = valid ? drv8244_status_byte(sdo) : 0;
    if (!d->drivers_ready) {
        d->init_sdo = sdo;
    } else if (!valid) {
        enter_fault(d, DRIVE_FAULT_DRIVER(ch));
    }
}

/* ---- life cycle --------------------------------------------------------------------- */

static void reset_control(drive *d)
{
    for (int i = 0; i < 2; i++) {
        d->wheel_target[i] = 0.0f;
        d->wheel_duty[i] = 0.0f;
        d->wheel_regen[i] = 0.0f;
        pi_reset(&d->wheel_pi[i]);
    }
    d->cm_axis = CM_AXIS_NONE;
    d->cm_duty = 0.0f;
    /* cm_on is not cleared here: only a cycle whose applied outputs are all zero clears it, so
       a DISARM and ARM in one cycle cannot restart the commissioning clock (Codex round 2). */
    pi_reset(&d->steer_pi);
    pi_reset(&d->lift_pi);
    d->steer_stall_sign = 0;
    d->steer_stall_pos = d->steer_stall_peak = d->steer.position;
    d->steer_stall_t0_us = d->time_us;
    d->steer_held = false;
    d->steer_target = d->steer_ref = d->steer.position;
    d->lift_target = d->lift_ref = d->lift.position;
}

bool drive_init(drive *d, const drive_config *c, const drive_inputs *first, uint32_t boot_id,
                uint8_t reset_cause)
{
    if (boot_id == 0 || reset_cause > DRIVE_RESET_OTHER || !drive_config_valid(c)) {
        return false;
    }
    memset(d, 0, sizeof *d);
    d->cfg = c;
    d->boot_id = boot_id;
    d->reset_cause = reset_cause;
    d->first_cycle = true;
    d->cm_axis = CM_AXIS_NONE;
    d->cm_on_axis = CM_AXIS_NONE;
#if defined(FW_CORE_SINGLE_AXIS)
    d->sa_last_axis = CM_AXIS_NONE;
#endif
    d->last_now32 = first->now_us;
    d->mode = DRIVE_MODE_BOOT;
    for (int i = 0; i < 2; i++) {
        wheel_enc_init(&d->wheel[i], &c->wheel[i], first->wheel_hw[i], first->now_us);
#if defined(FW_CORE_BENCH)
        if (BENCH(c)) {
            /* plan 4.5 decision 4: no base from a failed first read; the first success takes it */
            bool ok = !first->wheel_report || first->wheel_fresh[i];
            if (ok && first->wheel_report) {
                wheel_enc_init(&d->wheel[i], &c->wheel[i], first->wheel_hw[i], first->wheel_start_us[i]);
            }
            d->wheel_based[i] = ok;
            d->wheel_grace[i] = true;
            d->mt[i].lost = !ok;
        }
#endif
    }
    abs_axis_init(&d->steer);
    abs_axis_init(&d->lift);
    lift_turns_init(&d->lturns, &c->lift_turns);
    for (int ch = 0; ch < DRIVE_CH_COUNT; ch++) {
        d->out.drvoff[ch] = true;
    }
#if defined(FW_CORE_BENCH)
    d->drv_config1_want = DRV8244_CONFIG1_BENCH; /* bench14: drv_cfg 0 until a BENCH_SET asks otherwise */
    d->drv_config3_want = DRV8244_CONFIG3_BENCH;
#endif
    start_driver_init(d, false);
    return true;
}

static bool driving(const drive *d)
{
    return d->mode == DRIVE_MODE_ARMED || d->mode == DRIVE_MODE_STOPPING;
}

static bool axis_ok(const abs_axis *a)
{
    return a->valid && !a->out_of_range;
}

/* What a normal ARM requires. A commission build needs only the current sense: the
   steering and lift sensors matter only for the axis a COMMISSION picks (design 3.1). */
static bool sensors_valid(const drive *d)
{
    if (d->cfg->commission_build) {
        return d->adc_valid;
    }
    return axis_ok(&d->steer) && axis_ok(&d->lift) && d->adc_valid;
}

/* What CLEAR_FAULTS requires (contract 3.2 as amended 2026-12-08). An invalid steering or lift KTH does not keep a
   latch: it is the axis a DEGRADE ARM cuts (DRIVE_PART_FAULTS), so after a FAULT in DEGRADE (overcurrent with the lift
   KTH absent) the operator could otherwise never clear. The next ARM still decides: a normal ARM refuses the invalid
   axis, a DEGRADE ARM cuts it. A valid axis outside its range still refuses, as does an invalid current sense. */
static bool clear_range_blocks(const abs_axis *a, uint32_t latched, uint32_t range_bit)
{
    if (a->valid) {
        return a->out_of_range;
    }
    /* out_of_range is stale while invalid; a range fault latched before the KTH dropped waits for an in-range sample
       (Codex r1 P2: else CLEAR would drop it and a DEGRADE ARM would drive the wheels with the axis at its end) */
    return (latched & range_bit) != 0u;
}

static bool clear_sensors_ok(const drive *d)
{
    if (d->cfg->commission_build) {
        return d->adc_valid;
    }
    /* plan 2026-12-11-fw-minimal-stops row 18: a normal build's CLEAR has no sensor condition (the steering outside
       its range is the next arming's recovery, row 5; a missing KTH or current sense is a part the arming cuts) */
    (void)clear_range_blocks;
    return true;
}

/* The outputs really act on the wheels: not a locked non-HIL build (design 5). */
static bool outputs_act(const drive *d)
{
    return !d->cfg->outputs_locked || d->cfg->hil_plant;
}

#if defined(FW_CORE_BENCH)
static void restart_wheel_watch(drive *d, int i)
{
    d->stuck_active[i] = false; /* a dropped step: the stuck and polarity episodes restart (plan 4.5 decision 4) */
    d->pol_active[i] = false;
}

/* The bench image's wheel samples (plan 4.5 decisions 4-5): a failed read is skipped (value and time stay at the
   last success), so the existing gap and jump judge from the last successful sample, on each wheel's own read time.
   A gap or jump faults only a run measuring that wheel with MT; otherwise it is reported (cleared by the next ARM),
   and a result fixed earlier in this tick of that wheel gets it attributed. */
static void bench_read_wheels(drive *d, const drive_inputs *in)
{
    const drive_config *c = d->cfg;
    uint32_t fault_bits = 0;
    if (!d->first_tick_seen) {
        d->first_tick_seen = true;
        d->first_tick_us = d->time_us;
    }
    for (int i = 0; i < 2; i++) {
        wheel_enc *e = &d->wheel[i];
        bool fresh = in->wheel_report ? in->wheel_fresh[i] : true;
        uint32_t t32 = in->wheel_report ? in->wheel_start_us[i] : in->now_us;
        uint16_t hw = in->wheel_hw[i];
        uint32_t loss = 0;
        bool accepted = false;
        d->mt_bits[i] = 0;
        d->mt_fresh[i] = fresh;
        bool jump_bypassed = false;
        uint32_t gap_us = c->enc_gap_max_us;
#if defined(FW_CORE_BENCH)
        /* bench15: the run wheel (L or R) is not bounded by the plausibility check (DRIVE_BENCH_WHEEL_JUMP); its
           reads must then come within DRIVE_BENCH_WHEEL_FOLD_US, or a 16-bit step could fold back unseen at the
           sensor's rated speed -- a late success and a run of failed reads alike (Codex bench15 r1-r2 P2) */
        jump_bypassed = bench_bypassed(d, DRIVE_BENCH_WHEEL_JUMP) &&
                        (d->run_axis == DRIVE_CH_L || d->run_axis == DRIVE_CH_R) && mt_wheel(d->run_axis) == i;
        if (jump_bypassed && gap_us > DRIVE_BENCH_WHEEL_FOLD_US) {
            gap_us = DRIVE_BENCH_WHEEL_FOLD_US;
        }
#endif
        /* the read's own time on the 64-bit clock: its signed difference from the tick (decision 8) */
        int32_t off = (int32_t)(t32 - in->now_us);
        uint64_t t64 = off >= 0 ? d->time_us + (uint64_t)off
                                : ((uint64_t)(-(int64_t)off) <= d->time_us ? d->time_us - (uint64_t)(-(int64_t)off) : 0u);
        if (!d->wheel_based[i]) {
            if (fresh) {
                if (d->wheel_grace[i] && t64 > d->first_tick_us + (uint64_t)c->enc_gap_max_us) {
                    loss = DRIVE_FAULT_ENCODER_GAP; /* the first success came after the limit (Codex A1c-1 r1 P2-2) */
                }
                wheel_enc_rebase(e, hw, t32); /* the first base: no step */
                d->wheel_based[i] = true;
                d->wheel_grace[i] = false;
                d->mt[i].lost = loss != 0; /* a late first success: lost until the next one (Codex A1c-1 r2 P2-1) */
                restart_wheel_watch(d, i);
                accepted = loss == 0;
            } else if (d->wheel_grace[i] && t64 > d->first_tick_us + (uint64_t)c->enc_gap_max_us) {
                loss = DRIVE_FAULT_ENCODER_GAP; /* no first success within the gap limit (decision 4 (b)) */
                d->wheel_grace[i] = false;
            }
        } else if (!fresh) {
            if (!d->mt[i].lost && (uint32_t)(t32 - wheel_enc_last_us(e)) > gap_us) {
                loss = DRIVE_FAULT_ENCODER_GAP; /* at the first tick past the limit, without a new sample */
                d->mt[i].lost = true;
            }
        } else if (d->mt[i].lost) {
            wheel_enc_rebase(e, hw, t32); /* the first success after a loss: a new base, the step not counted */
            d->mt[i].lost = false;
            restart_wheel_watch(d, i);
            accepted = true;
        } else {
            uint32_t dt_us = t32 - wheel_enc_last_us(e);
            bool drop = false;
            if (dt_us > gap_us) {
                if (!d->wheel_grace[i]) {
                    loss |= DRIVE_FAULT_ENCODER_GAP;
                }
                drop = true; /* the late first sample's step is dropped without a loss (decision 4 (a)) */
            }
            float dt_s = (float)dt_us * 1e-6f;
            float floor_s = (float)c->period_us * 0.5e-6f;
            float limit = c->enc_jump_rad_s * (dt_s > floor_s ? dt_s : floor_s) *
                              (float)c->wheel[i].counts_per_rev / TWO_PI_F +
                          1.0f;
            int32_t step = wheel_enc_step(e, &c->wheel[i], hw);
            if (!drop && !jump_bypassed && fabsf((float)step) > limit) {
                loss |= DRIVE_FAULT_ENCODER_JUMP(i);
                drop = true;
            }
            if (drop) {
                wheel_enc_rebase(e, hw, t32);
                restart_wheel_watch(d, i);
                if (loss) {
                    d->mt[i].lost = true; /* until the next success re-bases it (Codex A1c-1 r1 P2-1) */
                }
            } else {
                wheel_enc_update(e, &c->wheel[i], hw, t32);
            }
            d->wheel_grace[i] = false;
            accepted = loss == 0;
        }
        if (loss) {
            d->mt[i].losses++; /* before any fault below ends the run: its result sees the loss */
            bool measuring = d->run_active && d->run_source == DRIVE_BENCH_SOURCE_MT && mt_wheel(d->run_axis) == i &&
                             driving(d);
            if (measuring) {
                fault_bits |= loss;
            } else {
                d->latched |= loss; /* reported only (lead decision 2026-11-28): cleared by the next ARM */
                if (d->res_pre_wheel && d->res_run_id != 0 && d->res_source == DRIVE_BENCH_SOURCE_MT &&
                    mt_wheel(d->res_axis) == i) {
                    d->res_flags |= DRIVE_BENCH_FLAG_RES_UNCLEAN; /* the late attribution (decision 10) */
                }
            }
        }
        if (accepted) {
            bench_kth *k = &d->mt[i];
            k->have = true;
            k->cum = k->trust_cum = e->count;
            k->trust_t = t64; /* the sample time: the read's start */
            d->mt_bits[i] = BENCH_KTH_TRUSTED;
            d->mt_lo[i] = k->trust_t;
            d->mt_lo_known[i] = d->pwm_reported;
        } else {
            d->mt_lo_known[i] = false;
        }
    }
    d->wheels_done = true;
    if (fault_bits) {
        enter_fault(d, fault_bits);
    }
}
#endif

#if defined(FW_CORE_LIFT_MULTITURN)
/* Lift L2a-1 (plan 2.2): the lift's position, validity and range from the multi-turn count, over the abs_axis values
   (which stay for the frame and CRC counters). Valid only with an origin taken on a power-on boot -- any other reset
   may come at any height, and 0 m is where the forks were when the MCU was powered -- and without a loss since the
   boot: a recovered count is anchored on the phase alone, the turns lost meanwhile unknown. The range fault leaves
   5 mm beyond travel_m so a target on the end does not fault a count or two past it (Codex L2a r1 P2-7). */
static void lift_mt_view(drive *d, const drive_config *c)
{
    const lift_turns *t = &d->lturns;
    const lift_axis_config *a = &c->lift_axis;
    if (d->reset_cause != DRIVE_RESET_POWER || !lift_turns_count_valid(t) || t->k.losses != 0u) {
        d->lift.valid = false;
        d->lift.position = d->lift_mt_m;
        return;
    }
    d->lift_mt_m = (float)kth_turns_diff(t->reported, t->origin) * (float)a->count_sign / a->counts_per_m;
    d->lift.position = d->lift_mt_m;
    d->lift.valid = true;
    d->lift.out_of_range =
        d->lift_mt_m < a->min_m - LIFT_RANGE_MARGIN_M || d->lift_mt_m > a->max_m + LIFT_RANGE_MARGIN_M;
}

#endif

#if defined(FW_CORE_LIFT_OPEN)
/* Lift L2a-2 (plan 3): the open-loop press an arming may run now -- the lift cut by its sensor (not switched off), a
   duty configured. A multi-turn lift is no condition since the lift-by-drive-time plan: no KTH at all is its case. */
static bool lift_lower_allowed(const drive *d, const drive_config *c)
{
    return c->lift_lower.duty > 0.0f && d->lift_cut && !d->lift_off_asked; /* any arming (fw-minimal-stops row 23) */
}

/* Which press is in force, once a tick as the tick's messages leave it: a release, or a DISARM and a new ARM, and a
   press again taken in one tick never turned the output off and start nothing over (Codex lift-by-time r2-r3 P1). */
static void lift_press_tick(drive *d)
{
    int8_t want = d->mode == DRIVE_MODE_ARMED ? d->lower_req : 0;
    for (int i = 0; i < 2; i++) {
        if (want != d->lower_on && d->wheel_duty[i] != 0.0f && (d->degrade || d->wheel_ol[i])) {
            want = 0; /* the lift never runs beside a wheel: the press starts, its time too, once their ramp is down */
        }
    }
    if (want != d->lower_on) { /* released, or a new press (the other way is one too) */
        d->lower_on = want;
        d->lower_since_us = d->time_us;
        d->lower_i_on = d->lower_ref_set = false;
        d->lower_stopped = false;
    }
}

/* One tick of a press: true while the forks are to be driven (lower_on: -1 down, +1 up). The press ends
   (lower_stopped, until a DRIVE without its bit) at its cap, on the bottom current held bottom_ms (down at the board's own duty
   only) and, with a multi-turn lift, at a valid reading's end of travel or on a valid count that stands over a window. */
static bool lift_lower_step(drive *d, const drive_config *c)
{
    const lift_lower_config *l = &c->lift_lower;
    if (d->lower_on == 0 || d->lower_stopped || !lift_lower_allowed(d, c) || d->mode != DRIVE_MODE_ARMED ||
        !d->has_deadline || d->time_us > d->deadline_us) {
        d->lower_i_on = false;
        d->lower_ref_set = false;
        return false;
    }
#if defined(FW_CORE_LIFT_MULTITURN)
    bool mt = LIFT_MT(c); /* a single-turn angle that came back says nothing about the height: no end, no stand */
    if (mt && d->lift.valid &&
        (d->lower_on < 0 ? d->lift.position <= c->lift_axis.min_m : d->lift.position >= c->lift_axis.max_m)) {
        /* a valid count already at or past the end of travel (a lift cut before it read again): never further out
           (Codex L2a-2 r1 P1-3) */
        d->lower_stopped = true;
        return false;
    }
#else
    const bool mt = false;
#endif
    uint64_t t = d->time_us - d->lower_since_us;
    if (t >= (uint64_t)l->press_max_ms * US_PER_MS) {
        d->lower_stopped = true;
        return false;
    }
    if (d->lower_on < 0 && d->lower_duty == 0.0f && d->adc_valid && fabsf(d->current_a[DRIVE_CH_H]) >= l->bottom_a) {
        if (!d->lower_i_on) {
            d->lower_i_on = true;
            d->lower_i_since_us = d->time_us;
        }
        if (d->time_us - d->lower_i_since_us >= (uint64_t)l->bottom_ms * US_PER_MS) {
            d->lower_stopped = true;
            return false;
        }
    } else {
        d->lower_i_on = false;
    }
    if (mt && t >= (uint64_t)l->stall_after_ms * US_PER_MS && lift_turns_count_valid(&d->lturns)) {
        uint32_t now = d->lturns.reported;
        if (!d->lower_ref_set) {
            d->lower_ref_set = true;
            d->lower_ref_cnt = now;
            d->lower_ref_us = d->time_us;
        } else if (d->time_us - d->lower_ref_us >= (uint64_t)l->stall_window_ms * US_PER_MS) {
            int32_t moved = kth_turns_diff(now, d->lower_ref_cnt);
            if ((uint32_t)(moved < 0 ? -moved : moved) <= l->stall_counts) {
                d->lower_stopped = true;
                return false;
            }
            d->lower_ref_cnt = now;
            d->lower_ref_us = d->time_us;
        }
    } else {
        d->lower_ref_set = false; /* an invalid count restarts the window when it is back */
    }
    return true;
}
#endif

/* ---- the parts a normal build switches off instead of a FAULT (plan 2026-12-11-fw-minimal-stops) ------- */

static void report_parts(drive *d, uint32_t bits)
{
    for (int i = 0; i < DRIVE_REPORT_COUNT; i++) {
        if (bits & (1u << (DRIVE_REPORT_BIT0 + i))) {
            d->report_until_us[i] = d->time_us + (uint64_t)DRIVE_PART_REPORT_HOLD_MS * US_PER_MS;
        }
    }
}

static uint32_t reported_parts(const drive *d)
{
    uint32_t bits = d->wheel_ol_bits[0] | d->wheel_ol_bits[1];
    for (int i = 0; i < DRIVE_REPORT_COUNT; i++) {
        if (d->report_until_us[i] > d->time_us) {
            bits |= 1u << (DRIVE_REPORT_BIT0 + i);
        }
    }
    return bits;
}

static void restart_episodes(drive *d, int i)
{
    d->stuck_active[i] = false;
    d->pol_active[i] = false;
}

/* A plain arming's wheel goes open loop for the rest of the arming (rows 14-15); a DEGRADE arming's are already. */
static void wheel_open_loop(drive *d, int i, uint32_t bits)
{
    if (driving(d) && !d->degrade) {
        d->wheel_ol[i] = true;
        d->wheel_ol_bits[i] |= bits;
    }
}

/* Row 16: a gap is a late tick whose step was dropped -- reported, both wheels' episodes restart so the dropped step
   is never read as stuck (Codex plan r2 #3). Row 14: a jump puts its wheel open loop. A DEGRADE arming also keeps them
   in mt_diag as before (plan 2026-12-04 1.3). */
static void wheel_losses(drive *d, uint32_t bits)
{
    report_parts(d, bits);
    for (int i = 0; i < 2; i++) {
        if (bits & (DRIVE_FAULT_ENCODER_GAP | DRIVE_FAULT_ENCODER_JUMP(i))) {
            restart_episodes(d, i);
        }
        if (bits & DRIVE_FAULT_ENCODER_JUMP(i)) {
            wheel_open_loop(d, i, DRIVE_FAULT_ENCODER_JUMP(i));
        }
    }
    if (d->degrade && driving(d)) {
        d->mt_diag |= bits & ~DRIVE_FAULT_ENCODER_GAP; /* a gap is reported its second only, DEGRADE too (Codex fw r1 P2) */
    }
}

/* Row 5: the steering past its end while driving -- the one sensor stop left. A valid sample outside faults, except
   while the ARM's recovery lasts (the ARM found it valid outside); the first valid sample inside ends the recovery. */
static bool steer_range_fault(drive *d)
{
    if (!d->steer.valid) {
        d->steer_recover = false; /* cut by its sensor: the recovery ends -- valid again outside is the stop (Codex fw r1
                                     P1) */
        return false;
    }
    if (!d->steer.out_of_range) {
        d->steer_recover = false;
        return false;
    }
    return !d->steer_recover;
}

static void read_sensors(drive *d, const drive_inputs *in)
{
    const drive_config *c = d->cfg;
    uint32_t bits = 0;
#if defined(FW_CORE_BENCH)
    if (BENCH(c)) {
        bench_read_wheels(d, in); /* the bench image's own wheel samples (plan 4.5 A1c decision 4) */
    } else
#endif
    for (int i = 0; i < 2; i++) {
        wheel_enc *e = &d->wheel[i];
        uint32_t dt_us = in->now_us - wheel_enc_last_us(e);
        bool drop = false;
        if (dt_us > c->enc_gap_max_us) {
            /* The step may have folded. The first cycle after init may be late (USB start-up):
               drop its step without a fault (Codex round 2). */
            if (!d->first_cycle) {
                bits |= DRIVE_FAULT_ENCODER_GAP;
            }
            drop = true;
        }
        /* An impossible step; dt has a floor so a cycle right after a late one is not judged
           on a tiny interval (design 5). */
        float dt_s = (float)dt_us * 1e-6f;
        float floor_s = (float)c->period_us * 0.5e-6f;
        float limit = c->enc_jump_rad_s * (dt_s > floor_s ? dt_s : floor_s) *
                          (float)c->wheel[i].counts_per_rev / TWO_PI_F +
                      1.0f;
        int32_t step = wheel_enc_step(e, &c->wheel[i], in->wheel_hw[i]);
        if (!drop && fabsf((float)step) > limit) {
            bits |= DRIVE_FAULT_ENCODER_JUMP(i);
            drop = true;
        }
        if (drop) {
            wheel_enc_rebase(e, in->wheel_hw[i], in->now_us);
        } else {
            wheel_enc_update(e, &c->wheel[i], in->wheel_hw[i], in->now_us);
        }
    }
    if (bits && !c->commission_build) {
        wheel_losses(d, bits); /* plan 2026-12-11-fw-minimal-stops rows 14, 16: reported, never a FAULT */
    } else if (bits) {
        enter_fault(d, bits); /* in every mode: the odometry count lost a step */
    }
    abs_axis_update(&d->steer, &c->steer, in->abs_frame[0], in->abs_fresh[0]);
    abs_axis_update(&d->lift, &c->lift, in->abs_frame[1], in->abs_fresh[1]);
    {
        /* v4: the lift's multi-turn count on the frame's acquisition time (plan 2.1, 2.2) */
        bool fresh = in->abs_fresh[1];
        /* the latch lies between the bundle's start (taken before the first CS edge) and its completion. The start
           is the sample's time: STATE's lift_count_age_us is an upper bound and a sample counts as taken after a
           deadline only if its read began after it (Codex lift r19 P2, L3); intervals run to the completion, so the
           counter's gap and step bound judge an upper bound too (Codex lift r20 P2). Without a start (the HIL model:
           a frame made at the tick) both are the completion */
        uint32_t back_hi = in->now_us - in->abs_time_us[1];
        uint32_t back_lo = in->abs_start_known[1] ? in->now_us - in->abs_start_us[1] : back_hi;
        if (fresh && (back_lo > 0x7fffffffu || back_hi > back_lo || (uint64_t)back_lo > d->time_us)) {
            fresh = false; /* acquired after this tick's time, or completed before it started: never counted */
        }
        uint64_t t_lo = fresh ? d->time_us - back_lo : d->time_us;
        uint64_t t_hi = fresh ? d->time_us - back_hi : d->time_us;
        lift_turns_tick(&d->lturns, fresh, in->abs_frame[1], c->lift.crc, t_lo, t_hi, d->time_us);
    }
#if defined(FW_CORE_LIFT_MULTITURN)
    if (LIFT_MT(c)) {
        lift_mt_view(d, c); /* a configuration without lift_axis (the bench, the host model's default) keeps abs_axis */
    }
#endif
    d->adc_fresh_now = in->adc_fresh;
    d->battery_adc = in->battery_adc;
#if defined(FW_CORE_BENCH)
    bench_note_kth_invalid(d);
#endif
    if (in->adc_fresh) {
        d->adc_bad_streak = 0;
        d->adc_valid = true;
        for (int ch = 0; ch < DRIVE_CH_COUNT; ch++) {
            float volts = (float)in->adc_raw[ch] / (float)c->adc_full_scale * c->adc_vref_v;
            d->current_a[ch] = volts / c->ipropi_ohm * c->ipropi_gain;
        }
        return;
    }
    if (d->adc_bad_streak < UINT16_MAX) {
        d->adc_bad_streak++;
    }
    if (d->adc_bad_streak >= c->adc_invalid_limit) {
        d->adc_valid = false;
    }
}

static uint32_t sensor_bits(const drive *d)
{
    uint32_t bits = 0;
    if (!d->steer.valid) {
        bits |= DRIVE_FAULT_STEER_SENSOR_INVALID;
    } else if (d->steer.out_of_range) {
        bits |= DRIVE_FAULT_STEER_OUT_OF_RANGE;
    }
    if (!d->lift.valid) {
        bits |= DRIVE_FAULT_LIFT_SENSOR_INVALID;
    } else if (d->lift.out_of_range) {
        bits |= DRIVE_FAULT_LIFT_OUT_OF_RANGE;
    }
    if (!d->adc_valid) {
        bits |= DRIVE_FAULT_CURRENT_SENSE_INVALID;
    }
    return bits;
}

/* Judged only while the outputs are on: after a high-side overcurrent the DRV8244 keeps
   IPROPI clamped high with the outputs off (design 4). */
/* The sensor bits that fault while driving. A commission build judges only the axis the
   COMMISSION picked among steering and lift (design 3.1). */
static uint32_t driving_sensor_bits(const drive *d)
{
    uint32_t bits = sensor_bits(d);
    if (!d->cfg->commission_build) {
        return bits;
    }
    uint32_t keep = DRIVE_FAULT_CURRENT_SENSE_INVALID;
    if (SINGLE_AXIS(d->cfg)) {
        return bits & keep; /* M and H drive without their KTH: the bits stay in STATE only */
    }
#if defined(FW_CORE_BENCH)
    /* bench9: the run axis's KTH invalidity under its bit, keyed on the output's axis (plan 4.6 decision 3) */
    bool kinv = bench_bypassed(d, DRIVE_BENCH_KTH_INVALID) && d->cm_axis == d->run_axis;
    if (d->cm_axis == DRIVE_CH_M) {
        if (!kinv) {
            keep |= DRIVE_FAULT_STEER_SENSOR_INVALID;
        }
        if (!bench_bypassed(d, DRIVE_BENCH_STEER_RANGE)) {
            keep |= DRIVE_FAULT_STEER_OUT_OF_RANGE;
        }
    } else if (d->cm_axis == DRIVE_CH_H) {
        if (!kinv) {
            keep |= DRIVE_FAULT_LIFT_SENSOR_INVALID;
        }
        if (!bench_bypassed(d, DRIVE_BENCH_LIFT_RANGE)) {
            keep |= DRIVE_FAULT_LIFT_OUT_OF_RANGE;
        }
    }
#else
    if (d->cm_axis == DRIVE_CH_M) {
        keep |= DRIVE_FAULT_STEER_SENSOR_INVALID | DRIVE_FAULT_STEER_OUT_OF_RANGE;
    } else if (d->cm_axis == DRIVE_CH_H) {
        keep |= DRIVE_FAULT_LIFT_SENSOR_INVALID | DRIVE_FAULT_LIFT_OUT_OF_RANGE;
    }
#endif
    return bits & keep;
}

/* Encoder stuck and wrong-polarity episodes on one wheel, judged from the duty applied in the
   previous cycle (control coordinates) against this cycle's measurement (design 5). */
static uint32_t judge_encoder(drive *d, int i)
{
    const drive_config *c = d->cfg;
    const wheel_enc *e = &d->wheel[i];
    float u = d->wheel_duty[i];
    float w = e->rate_rad_s;
    uint32_t bits = 0;
#if defined(FW_CORE_BENCH)
    if (BENCH(c) && !d->mt_fresh[i]) {
        /* plan 4.5 decision 4: the output condition still ends an episode; while it holds, nothing is judged on a
           stale value and the elapsed-time marks move on by this tick (the rate window's start mark does not) */
        if (fabsf(u) >= c->enc_stuck_duty) {
            if (d->stuck_active[i]) {
                d->stuck_t0_us[i] += d->tick_dt_us;
            }
        } else {
            d->stuck_active[i] = false;
        }
        if (fabsf(u) >= c->enc_polarity_duty) {
            if (d->pol_active[i]) {
                d->pol_t0_us[i] += d->tick_dt_us;
                d->pol_tb_us[i] += d->tick_dt_us;
            }
        } else {
            d->pol_active[i] = false;
        }
        return 0;
    }
    if (BENCH(c) && d->run_active && d->run_source == DRIVE_BENCH_SOURCE_MT && mt_wheel(d->run_axis) == i) {
        u *= (float)d->run_sign; /* the declared relation is the expected direction (independent round 3 P1) */
    }
#endif

    if (fabsf(u) >= c->enc_stuck_duty) {
        int32_t moved = (int32_t)(e->count - d->stuck_c0[i]);
        uint32_t moved_abs = moved < 0 ? (uint32_t)(-(int64_t)moved) : (uint32_t)moved;
        if (!d->stuck_active[i] || moved_abs >= c->enc_stuck_counts) {
            d->stuck_active[i] = true; /* start, or progress seen: new baseline */
            d->stuck_t0_us[i] = d->time_us;
            d->stuck_c0[i] = e->count;
        } else if (d->time_us - d->stuck_t0_us[i] >= (uint64_t)c->enc_stuck_ms * US_PER_MS) {
            bits |= DRIVE_FAULT_ENCODER_STUCK(i);
        }
    } else {
        d->stuck_active[i] = false;
    }

    if (fabsf(u) >= c->enc_polarity_duty && u * w < 0.0f) {
        if (!d->pol_active[i]) {
            d->pol_active[i] = true;
            d->pol_base_set[i] = false;
            d->pol_t0_us[i] = d->time_us;
            d->pol_t0_hal[i] = d->last_now32;
        }
        /* Baseline once the oldest sample of the rate window is from the episode itself, so a
           slow real cycle cannot leave the earlier acceleration in it (Codex round 2). */
        if (!d->pol_base_set[i] &&
            (int32_t)(wheel_enc_oldest_us(e, &c->wheel[i]) - d->pol_t0_hal[i]) >= 0) {
            d->pol_base_set[i] = true; /* the rate window has been replaced once */
            d->pol_r0[i] = fabsf(w);
            d->pol_tb_us[i] = d->time_us;
        }
        if (d->pol_base_set[i]) {
            if (fabsf(w) - d->pol_r0[i] >= c->enc_polarity_rise_rad_s) {
                bits |= DRIVE_FAULT_ENCODER_POLARITY(i); /* (a) rising the wrong way */
            } else if (d->time_us - d->pol_tb_us[i] >= (uint64_t)c->enc_polarity_ms * US_PER_MS) {
                d->pol_r0[i] = fabsf(w); /* slide the baseline */
                d->pol_tb_us[i] = d->time_us;
            }
        }
        if (d->time_us - d->pol_t0_us[i] >= (uint64_t)c->enc_polarity_persist_ms * US_PER_MS) {
            bits |= DRIVE_FAULT_ENCODER_POLARITY(i); /* (b) wrong way for too long */
        }
    } else {
        d->pol_active[i] = false;
    }
    return bits;
}

static void clear_encoder_episodes(drive *d)
{
    for (int i = 0; i < 2; i++) {
        d->stuck_active[i] = false;
        d->pol_active[i] = false;
    }
}

static void judge_driving_faults(drive *d, const drive_inputs *in)
{
    const drive_config *c = d->cfg;
    uint32_t bits;
    if (!c->commission_build) {
        /* plan 2026-12-11-fw-minimal-stops: an axis without its KTH is cut for the rest of the arming (rows 10-11),
           the lift outside its range only stops pushing out (row 12, the output), the current sense pauses the
           overcurrent watch below (row 13), a stuck or wrong-way wheel goes open loop (row 15). The steering past
           its end is the sensor stop that stays (row 5). */
        d->steer_cut = d->steer_cut || !d->steer.valid;
        d->lift_cut = d->lift_cut || !d->lift.valid;
        bits = steer_range_fault(d) ? DRIVE_FAULT_STEER_OUT_OF_RANGE : 0u;
        if (d->degrade || !outputs_act(d)) {
            clear_encoder_episodes(d); /* open-loop wheels have no stuck or polarity judgement (plan 2026-12-04 1.3) */
        } else {
            for (int i = 0; i < 2; i++) {
                uint32_t enc = d->wheel_ol[i] ? 0u : judge_encoder(d, i);
                if (enc) {
                    report_parts(d, enc);
                    wheel_open_loop(d, i, enc);
                }
            }
        }
    } else {
        bits = driving_sensor_bits(d);
        if (outputs_act(d)) {
            d->latched |= judge_encoder(d, 0) | judge_encoder(d, 1); /* reported only; cleared by the next ARM (3.1) */
        } else {
            clear_encoder_episodes(d);
        }
    }
    for (int ch = 0; ch < DRIVE_CH_COUNT; ch++) {
        if (d->adc_valid && fabsf(d->current_a[ch]) > c->overcurrent_a[ch]) {
            if (!d->over_active[ch]) {
                d->over_active[ch] = true;
                d->over_since_us[ch] = d->time_us;
            }
            if (d->time_us - d->over_since_us[ch] >= (uint64_t)c->overcurrent_hold_ms * US_PER_MS) {
                bits |= DRIVE_FAULT_OVERCURRENT(ch);
            }
        } else {
            d->over_active[ch] = false;
        }
    }
    d->overrun_streak = in->cycle_overrun ? (uint16_t)(d->overrun_streak + 1u) : 0u;
    if (d->overrun_streak >= c->overrun_limit) {
        bits |= DRIVE_FAULT_CYCLE_OVERRUN;
    }
    if (bits) {
        enter_fault(d, bits);
    }
}

/* A DEGRADE arming's state ends with the arming (DISARMED, FAULT, ESTOP, BOOT). */
static void degrade_end_if_left(drive *d)
{
    if (!driving(d)) {
        d->degrade = false;
        d->steer_cut = d->lift_cut = false;
        d->mt_diag = 0;
        d->wheel_ol[0] = d->wheel_ol[1] = false;
        d->wheel_ol_bits[0] = d->wheel_ol_bits[1] = 0;
        d->steer_recover = false;
#if defined(FW_CORE_LIFT_OPEN)
        d->lift_off_asked = false;
        d->lower_req = 0;
#endif
    }
}

/* Latched bits | live status bits; recomputed after every state change a message makes. */
static void refresh_flags(drive *d)
{
    uint32_t live = sensor_bits(d);
    if (!d->cfg->commission_build) {
        live |= reported_parts(d); /* plan 2026-12-11-fw-minimal-stops: the wheel reports (rows 14-16) */
    }
    if (d->degrade || (!d->cfg->commission_build && driving(d))) {
        /* plan 1.3: in a DEGRADE arming the sensor-invalid bits say the axis is cut, and the MT bits say an anomaly
           was seen in this arming (live, not latched) */
        live &= ~(DRIVE_FAULT_STEER_SENSOR_INVALID | DRIVE_FAULT_LIFT_SENSOR_INVALID);
        live |= (d->steer_cut ? DRIVE_FAULT_STEER_SENSOR_INVALID : 0u) |
                (d->lift_cut ? DRIVE_FAULT_LIFT_SENSOR_INVALID : 0u) | d->mt_diag;
    }
    if (d->estop_now) {
        live |= DRIVE_FAULT_ESTOP_INPUT;
    }
    if (!d->drivers_ready) {
        live |= DRIVE_FAULT_DRIVER_NOT_READY;
    }
#if defined(FW_CORE_BENCH)
    live |= d->bench_drv_live; /* bench11: reported, never latched */
#endif
    d->fault_flags = d->latched | live;
}

static bool commission_over_limit(const drive *d)
{
    /* The interval's own axis, fixed at its first non-zero output: a DISARM resets cm_axis while
       cm_on still holds until a zero-output cycle (design 2026-11-25 1.1, Codex S P1-1). */
    return d->cfg->commission_build && d->cm_on && d->cm_on_axis < DRIVE_CH_COUNT &&
           d->time_us - d->cm_on_since_us >
#if defined(FW_CORE_BENCH)
               (uint64_t)(BENCH(d->cfg) ? d->cm_on_limit_ms : cm_time_ms(d, d->cm_on_axis)) * US_PER_MS;
#else
               (uint64_t)d->cfg->commission_time_ms[d->cm_on_axis] * US_PER_MS;
#endif
}

/* After the commissioning time limit: the limit bit, and no ARM before stop_grace_ms of zero
   output from now (Codex PR review). */
static void hold_commission(drive *d)
{
    d->latched |= DRIVE_FAULT_COMMISSION_TIME_LIMIT;
    uint64_t until = d->time_us + (uint64_t)d->cfg->stop_grace_ms * US_PER_MS;
    if (until > d->cm_hold_until_us) {
        d->cm_hold_until_us = until;
    }
}

static void enter_stopping(drive *d, uint32_t why)
{
    d->mode = DRIVE_MODE_STOPPING;
    d->has_deadline = false;
    d->latched |= why;
    d->wheel_target[0] = d->wheel_target[1] = 0.0f;
    d->steer_target = d->steer_ref = d->steer.position;
    d->lift_target = d->lift_ref = d->lift.position;
    d->cm_duty = 0.0f; /* a commission build stops with every duty 0 at once (design 3) */
    d->stop_until_us = d->time_us + (uint64_t)d->cfg->stop_grace_ms * US_PER_MS;
}

#if defined(FW_CORE_BENCH)
/* Both axes' travel counters, every tick, on the frames' acquisition times widened to 64 bits. */
static void bench_kth_update(drive *d, const drive_inputs *in)
{
    const kth_crc_variant v[2] = {d->cfg->steer.crc, d->cfg->lift.crc};
    for (int i = 0; i < 2; i++) {
        bool fresh = in->abs_fresh[i];
        uint32_t back = in->now_us - in->abs_time_us[i];
        if (fresh && back > 0x7fffffffu) {
            fresh = false; /* acquired after this tick's time: never counted (the board keeps such a frame) */
        }
        uint64_t t = fresh ? d->time_us - back : d->time_us;
        /* bench10: 0x0000 as a value on the run axis under the run's bit, or on a fresh SET's axis before its ARM
           (the ARM's first sample); never on the other axis, an expired SET or an earlier run's result (Codex r1 P2) */
        bool zero_value;
        if (d->run_active) {
            zero_value = (d->run_bypass & DRIVE_BENCH_KTH_ZERO) != 0u && d->run_axis < DRIVE_CH_COUNT &&
                         (d->run_axis == DRIVE_CH_M || d->run_axis == DRIVE_CH_H) && kth_index(d->run_axis) == i;
        } else {
            zero_value = d->bset_valid && (d->bset.bypass & DRIVE_BENCH_KTH_ZERO) != 0u &&
                         (d->bset.axis == DRIVE_CH_M || d->bset.axis == DRIVE_CH_H) && kth_index(d->bset.axis) == i &&
                         d->time_us - d->bset_at_us <= (uint64_t)DRIVE_BENCH_SET_TTL_MS * US_PER_MS;
        }
        d->kth_bits[i] = bench_kth_tick(&d->kth[i], fresh, in->abs_frame[i], v[i], t, d->time_us, zero_value);
        /* the frame's acquisition lower bound (its bundle start, plan 4.3 decision 6); without a HAL report the
           acquisition time itself */
        bool known = in->pwm_report ? in->abs_start_known[i] : true;
        uint32_t lo_back = in->now_us - (in->pwm_report ? in->abs_start_us[i] : in->abs_time_us[i]);
        d->kth_lo_known[i] = fresh && known && lo_back <= 0x7fffffffu && (uint64_t)lo_back <= d->time_us;
        d->kth_lo[i] = d->kth_lo_known[i] ? d->time_us - lo_back : 0u;
        /* a 0x0000 the absolute axis refused (far from its last angle: raw-0 rule) is a zero suspicion too -- its
           fault ends the run before the 4 ms zero-run watch, and the next ARM waits for a non-zero frame as after
           that watch (Codex raw-0 r1 P2-2). Before the clear below: a refusal seen a tick late never outlives the
           non-zero frame after it. */
        uint32_t zr = i == 0 ? d->steer.zero_rejects : d->lift.zero_rejects;
        if (zr > d->kth_zr_seen[i]) {
            d->kth_zs_wait[i] = true;
        }
        d->kth_zr_seen[i] = zr;
        if (d->kth_bits[i] & BENCH_KTH_TRUSTED) {
            d->kth_zs_wait[i] = false; /* a non-zero frame counted after the zero suspicion */
        }
    }
    /* the evidence of the consumed run, before anything in this tick can end it, and on after its end until the next
       ARM (the host's settling check reads it after DISARMED; impl round 1 P2-2) */
    if (d->run_id != 0 && d->run_source == DRIVE_BENCH_SOURCE_KTH &&
        (d->kth_bits[kth_index(d->run_axis)] & BENCH_KTH_TRUSTED)) {
        d->run_ev = true;
        d->run_ev_t = d->kth[kth_index(d->run_axis)].trust_t;
    }
}

/* A HAL clock value widened to 64 bits against this tick (a later one reads as now). */
static uint64_t bench_widen(const drive *d, uint32_t now32, uint32_t t32)
{
    uint32_t back = now32 - t32;
    if (back > 0x7fffffffu) {
        return d->time_us;
    }
    return (uint64_t)back <= d->time_us ? d->time_us - back : 0u;
}

/* This tick's motor output report (plan 4.3 decision 6): the HAL's, or the core's own last writes taken as written
   at its tick time and active at once. */
static void bench_pwm_view(drive *d, const drive_inputs *in)
{
    if (in->pwm_report) {
        d->pwm_reported = true;
        d->pwm_window_us = in->applied_window_us; /* the unreported ticks it covers: bench_hold_watch */
        for (int ch = 0; ch < DRIVE_CH_COUNT; ch++) {
            d->pwm_applied[ch] = in->applied_e4[ch];
            d->pwm_any[ch] = in->applied_any[ch];
            d->pwm_run_valid[ch] = in->run_valid[ch];
            d->pwm_run_since[ch] = in->run_valid[ch] ? bench_widen(d, in->now_us, in->run_since_us[ch]) : 0u;
            d->pwm_run_sign[ch] = in->run_valid[ch] ? in->run_sign[ch] : 0;
        }
    } else {
        d->pwm_reported = false;
        d->pwm_window_us = d->pwm_have_last ? d->time_us - d->pwm_last_us : 0u;
        for (int ch = 0; ch < DRIVE_CH_COUNT; ch++) {
            float u = d->out.drvoff[ch] ? 0.0f : d->out.duty[ch];
            float m = u < 0.0f ? -u : u;
            int16_t e4 = (int16_t)(m >= 1.0f ? 10000 : (int)(m * 10000.0f + 0.5f));
            d->pwm_applied[ch] = u < 0.0f ? (int16_t)-e4 : e4;
            d->pwm_any[ch] = e4 != 0;
            d->pwm_run_valid[ch] = d->fb_run_valid[ch];
            d->pwm_run_since[ch] = d->fb_run_since[ch];
            d->pwm_run_sign[ch] = d->fb_run_sign[ch];
        }
    }
    d->pwm_last_us = d->time_us;
    d->pwm_have_last = true;
}

/* The fallback's runs: the core's written duty, as if the HAL wrote it at this tick's time. */
static void bench_fallback_runs(drive *d, const drive_outputs *o)
{
    for (int ch = 0; ch < DRIVE_CH_COUNT; ch++) {
        float u = o->drvoff[ch] ? 0.0f : o->duty[ch];
        float m = u < 0.0f ? -u : u;
        if ((uint32_t)(m * 10000.0f + 0.5f) == 0u) {
            d->fb_run_valid[ch] = false;
            continue;
        }
        int8_t s = u < 0.0f ? -1 : 1;
        if (!d->fb_run_valid[ch] || d->fb_run_sign[ch] != s) {
            d->fb_run_valid[ch] = true;
            d->fb_run_since[ch] = d->time_us;
            d->fb_run_sign[ch] = s;
        }
    }
}

/* A hold run's stops (plan 4.3 decision 7), judged after the existing faults and before this tick's commands. */
static uint8_t bench_hold_step(drive *d)
{
    uint8_t bits;
    bool lo_known;
    uint64_t lo;
    const bench_kth *k = src_view(d, d->run_axis, d->run_source, &bits, &lo_known, &lo);
    bool mt = d->run_source == DRIVE_BENCH_SOURCE_MT;
    if (!mt && (k->lost || k->losses != d->run_losses0)) {
        return DRIVE_BENCH_STOP_KTH_LOST; /* an MT loss of the run wheel is a fault, already taken (A1c decision 4) */
    }
    uint8_t ax = d->run_axis;
    bench_hold_tick t = {.reported = d->pwm_reported,
                         .window_us = d->pwm_window_us,
                         .applied_any = d->pwm_any[ax],
                         .last_zero = k->last_zero,
                         .cum = k->cum,
                         .trusted_new = (bits & BENCH_KTH_TRUSTED) != 0,
                         .trust_cum = k->trust_cum,
                         /* without a HAL report the core cannot know when a sample's acquisition began or what the
                            HAL wrote: no progress eligibility (Codex A1b-2a round 1 P1-2) */
                         .lo_known = lo_known && d->pwm_reported,
                         .lo = lo,
                         .run_valid = d->pwm_run_valid[ax],
                         .run_since = d->pwm_run_since[ax],
                         /* physical -> request (duty_sign) -> count space (count_sign) */
                         .run_dir = (int8_t)(d->pwm_run_sign[ax] * d->cfg->duty_sign[ax] * d->run_sign),
                         .mt = mt};
    uint8_t why = bench_hold_watch(&d->hold, &t);
    if (mt && d->hold.progress) {
        d->run_ev = true; /* the MT evidence: qualified progress only (A1c decision 8) */
        d->run_ev_t = k->trust_t;
    }
    return why;
}

/* An MT distance run's stops (plan 4.5 decision 7): progress on the HAL's applied output interval, a watch base per
   interval, the evidence before the crossing, the wrong way, the watch. A loss of the run wheel is a fault, taken in
   read_sensors. */
static uint8_t bench_mt_distance_step(drive *d, uint64_t dt)
{
    int w = mt_wheel(d->run_axis);
    uint8_t ax = d->run_axis;
    const bench_kth *k = &d->mt[w];
    int64_t e = (int64_t)d->run_sign * d->run_dir;
    int64_t sgn = d->run_stop < 0 ? -1 : 1;
    int64_t mag = sgn * (int64_t)d->run_stop;
    /* the driven time first (a reset below is never undone), on the HAL's read-to-read window when it reports (plan
       4.3 decision 6, Codex A1c-1 r1 P2-4); the command expiry and the output limit stay on the tick's time */
    d->w_timer_us += d->pwm_any[ax] ? (d->pwm_reported ? d->pwm_window_us : dt) : 0u;
    if (d->mt_bits[w] & BENCH_KTH_TRUSTED) {
        bool interval = d->pwm_reported && d->pwm_run_valid[ax] && d->mt_lo_known[w] &&
                        d->pwm_run_sign[ax] * d->cfg->duty_sign[ax] == d->run_dir &&
                        d->mt_lo[w] >= d->pwm_run_since[ax] + BENCH_HOLD_ELIGIBLE_US;
        if (interval) {
            if (!d->w_base_set || d->w_base_since != d->pwm_run_since[ax]) {
                d->w_base = k->trust_cum; /* the interval's first qualified sample: the base only, no evidence */
                d->w_base_set = true;
                d->w_base_since = d->pwm_run_since[ax];
            } else if (e * bench_kth_diff(k->trust_cum, d->w_base) >= DRIVE_BENCH_PROGRESS_COUNTS) {
                d->w_timer_us = 0;
                d->w_base = k->trust_cum;
                d->run_ev = true;
                d->run_ev_t = k->trust_t;
            }
        }
    }
    if (sgn * bench_kth_diff(k->cum, d->run_ref) >= mag) {
        return DRIVE_BENCH_STOP_DISTANCE_REACHED;
    }
    if (bench_bypassed(d, DRIVE_BENCH_PROGRESS_WATCH)) {
        return DRIVE_BENCH_STOP_NONE; /* bench10: no wrong-way stop, no watch */
    }
    if ((d->mt_bits[w] & BENCH_KTH_TRUSTED) &&
        e * bench_kth_diff(k->trust_cum, d->run_ref) <= -(int64_t)DRIVE_BENCH_REVERSE_COUNTS) {
        return DRIVE_BENCH_STOP_NO_PROGRESS;
    }
    if (d->w_timer_us >= DRIVE_BENCH_WATCH_US) {
        return DRIVE_BENCH_STOP_NO_PROGRESS;
    }
    return DRIVE_BENCH_STOP_NONE;
}

/* A provisional cut's confirmation, once, until the next BENCH_ARM: the first trusted sample after the cut, or a
   loss of that axis's count (plan 4.2 A1b-1 decision 4). */
static void bench_confirm_step(drive *d)
{
    if (d->res_run_id == 0 || d->res_stop != DRIVE_BENCH_STOP_DISTANCE_PROVISIONAL ||
        d->res_confirm != DRIVE_BENCH_CONFIRM_NONE || d->res_source != DRIVE_BENCH_SOURCE_KTH) {
        return;
    }
    int i = kth_index(d->res_axis);
    const bench_kth *k = &d->kth[i];
    if (k->losses != d->res_losses) {
        d->res_confirm = DRIVE_BENCH_CONFIRM_HELD;
        d->res_flags |= DRIVE_BENCH_FLAG_RES_LOSS;
    } else if (d->kth_bits[i] & BENCH_KTH_TRUSTED) {
        int64_t sgn = d->res_stop_counts < 0 ? -1 : 1;
        int64_t mag = sgn * (int64_t)d->res_stop_counts;
        d->res_confirm = sgn * bench_kth_diff(k->trust_cum, d->res_ref) >= mag ? DRIVE_BENCH_CONFIRM_REACHED
                                                                             : DRIVE_BENCH_CONFIRM_HELD;
    }
}

/* A distance run's stops, judged after the existing faults and before this tick's commands (plan 4.2 A1b-1
   decisions 4-5): the count lost, the distance crossed, the wrong way, a driven 0x0000-only run, the progress
   watch. Attributed output: the duty the previous tick wrote on the run axis. */
static void bench_run_step(drive *d)
{
    uint64_t dt = d->time_us - d->bench_last_us;
    d->bench_last_us = d->time_us;
    if (d->run_active && d->run_source == DRIVE_BENCH_SOURCE_MT && d->mode == DRIVE_MODE_ARMED &&
        d->run_drive == DRIVE_BENCH_RUN_DRIVING && d->run_stop != 0) {
        uint8_t why = bench_mt_distance_step(d, dt);
        if (why != DRIVE_BENCH_STOP_NONE) {
            bench_end(d, why);
            enter_stopping(d, 0);
        }
    } else if (d->run_active && d->run_source == DRIVE_BENCH_SOURCE_KTH && d->mode == DRIVE_MODE_ARMED &&
        d->run_drive == DRIVE_BENCH_RUN_DRIVING && d->run_stop != 0) {
        int i = kth_index(d->run_axis);
        bench_kth *k = &d->kth[i];
        uint8_t bits = d->kth_bits[i];
        bool driven = d->out.duty[d->run_axis] != 0.0f;
        int64_t e = (int64_t)d->run_sign * d->run_dir;
        int64_t sgn = d->run_stop < 0 ? -1 : 1;
        int64_t mag = sgn * (int64_t)d->run_stop;
        uint8_t why = DRIVE_BENCH_STOP_NONE;
        if (k->lost || k->losses != d->run_losses0) {
            why = DRIVE_BENCH_STOP_KTH_LOST;
        } else if (sgn * bench_kth_diff(k->cum, d->run_ref) >= mag) {
            why = k->last_zero ? DRIVE_BENCH_STOP_DISTANCE_PROVISIONAL : DRIVE_BENCH_STOP_DISTANCE_REACHED;
        } else if ((bits & BENCH_KTH_TRUSTED) && !bench_bypassed(d, DRIVE_BENCH_PROGRESS_WATCH) &&
                   e * bench_kth_diff(k->trust_cum, d->run_ref) <= -(int64_t)DRIVE_BENCH_REVERSE_COUNTS) {
            why = DRIVE_BENCH_STOP_NO_PROGRESS; /* the wrong way at once (a wrong count_sign) */
        } else {
            d->w_timer_us += driven ? dt : 0u; /* the driven time first: a reset below is never undone */
            if (bits & BENCH_KTH_TRUSTED) {
                d->w_trusted = true;
                /* progress on a trusted sample of a driven tick only: an output-0 tick neither adds nor resets
                   (plan 1 progress watch; impl round 1 P2-3) */
                if (driven && e * bench_kth_diff(k->trust_cum, d->w_base) >= DRIVE_BENCH_PROGRESS_COUNTS) {
                    d->w_timer_us = 0;
                    d->w_base = k->trust_cum;
                    d->w_trusted = false;
                }
            }
            if (k->last_zero) {
                d->zr_us += driven ? dt : 0u; /* frameless ticks included until a non-zero frame or a loss */
            } else {
                d->zr_us = 0;
            }
            if (d->zr_us > DRIVE_BENCH_ZERO_RUN_US) {
                why = DRIVE_BENCH_STOP_KTH_ZERO_SUSPECT;
            } else if (d->w_timer_us >= DRIVE_BENCH_WATCH_US &&
                       !(d->w_trusted && bench_bypassed(d, DRIVE_BENCH_PROGRESS_WATCH))) {
                why = d->w_trusted ? DRIVE_BENCH_STOP_NO_PROGRESS : DRIVE_BENCH_STOP_KTH_ZERO_SUSPECT;
            }
        }
        if (why != DRIVE_BENCH_STOP_NONE) {
            if (why == DRIVE_BENCH_STOP_KTH_ZERO_SUSPECT) {
                d->kth_zs_wait[i] = true;
            }
            bench_end(d, why);
            enter_stopping(d, 0); /* the MCU stops the run itself (plan 1, end transition) */
        }
    } else if (d->run_active && d->run_mode == DRIVE_BENCH_MODE_HOLD && d->mode == DRIVE_MODE_ARMED &&
               d->run_drive == DRIVE_BENCH_RUN_DRIVING) {
        uint8_t why = bench_hold_step(d);
        if (why == DRIVE_BENCH_STOP_NO_PROGRESS && bench_bypassed(d, DRIVE_BENCH_PROGRESS_WATCH)) {
            why = DRIVE_BENCH_STOP_NONE; /* bench10: the hold goes on to its time limit or a stop */
        }
        if (why != DRIVE_BENCH_STOP_NONE) {
            if (why == DRIVE_BENCH_STOP_KTH_ZERO_SUSPECT && d->run_source == DRIVE_BENCH_SOURCE_KTH) {
                d->kth_zs_wait[kth_index(d->run_axis)] = true;
            }
            bench_end(d, why);
            enter_stopping(d, 0);
        }
    }
    bench_confirm_step(d);
}
#endif

void drive_begin(drive *d, const drive_inputs *in)
{
#if defined(FW_CORE_BENCH)
    d->tick_dt_us = (uint32_t)(in->now_us - d->last_now32);
#endif
    d->time_us += (uint32_t)(in->now_us - d->last_now32); /* widen the HAL clock */
    d->last_now32 = in->now_us;
#if defined(FW_CORE_BENCH)
    if (BENCH(d->cfg)) {
        bench_kth_update(d, in); /* first: a fault, a limit or a wheel jump ending the run this tick sees these frames */
        bench_pwm_view(d, in);
        if (d->hold_started && d->run_drive == DRIVE_BENCH_RUN_DRIVING && d->run_source == DRIVE_BENCH_SOURCE_KTH) {
            /* a deadband entry counts when its sample is consumed, before any end this tick (Codex A1b-2a round 1) */
            int i = kth_index(d->run_axis);
            bench_hold_count_entry(&d->hold, (d->kth_bits[i] & BENCH_KTH_TRUSTED) != 0, d->kth[i].trust_cum);
        }
        /* the bench image closes an output interval on the HAL's report, not on a requested 0: without an update
           event a 0 preload may be overwritten and the output never stop (plan 4.3 decision 6) */
        if (d->cm_on && d->cm_on_axis < DRIVE_CH_COUNT && d->pwm_reported && d->pwm_applied[d->cm_on_axis] == 0 &&
            !d->pwm_any[d->cm_on_axis]) { /* no report this tick: the interval stays open (Codex A1b-2a round 2 P1) */
            d->cm_on = false;
            d->cm_on_axis = CM_AXIS_NONE;
        }
    }
#endif
    /* The commissioning time limit is judged first and whatever the mode: a fault taken in
       this same cycle must not drop its hold (Codex PR review 3). */
    bool cm_over = commission_over_limit(d);
    if (cm_over) {
        hold_commission(d);
    }
    read_sensors(d, in);
#if defined(FW_CORE_BENCH)
    if (BENCH(d->cfg) && d->hold_started && d->run_drive == DRIVE_BENCH_RUN_DRIVING &&
        d->run_source == DRIVE_BENCH_SOURCE_MT) {
        int w = mt_wheel(d->run_axis); /* the MT sample is consumed in read_sensors */
        bench_hold_count_entry(&d->hold, (d->mt_bits[w] & BENCH_KTH_TRUSTED) != 0, d->mt[w].trust_cum);
    }
#endif
    check_spi_timeout(d);

#if defined(FW_CORE_BENCH)
    if (BENCH(d->cfg)) {
        bench_apply_link_change(d, in->now_us);
    }
#endif
    /* Expiry first, so a DRIVE arriving after the deadline cannot extend it. The command
       deadline and the commissioning time limit (applied output, design 3) are judged
       independently before the mode changes, so one cannot hide the other (Codex PR review 2). */
    if (d->mode == DRIVE_MODE_ARMED) {
        bool expired = d->has_deadline && d->time_us > d->deadline_us;
        bool over = cm_over;
        if (expired || over) {
#if defined(FW_CORE_BENCH)
            /* Both past in one tick: the one that passed first is the run's first cause. */
            bool limit_earlier = over && (!expired || d->cm_on_since_us + (uint64_t)d->cm_on_limit_ms * US_PER_MS <
                                                          d->deadline_us);
            bench_end(d, limit_earlier ? DRIVE_BENCH_STOP_TIME_LIMIT : DRIVE_BENCH_STOP_COMMAND_TIMEOUT);
#endif
            enter_stopping(d, (expired ? DRIVE_FAULT_COMMAND_TIMEOUT : 0u) |
                                  (over ? DRIVE_FAULT_COMMISSION_TIME_LIMIT : 0u));
        }
    }
    /* Faults are judged while the outputs are still on, including the cycle the STOPPING
       grace ends, so they latch before the drop to DISARMED. */
    if (driving(d)) {
        judge_driving_faults(d, in);
    } else {
        for (int ch = 0; ch < DRIVE_CH_COUNT; ch++) {
            d->over_active[ch] = false;
        }
        d->overrun_streak = 0;
        clear_encoder_episodes(d);
    }
    /* While a wheel's duty is still held up behind its speed the stop goes on (4 s at the most, regen_range): let go in
       the middle, the truck rolls on and an ARM meets wheels at speed, whose braking latches the overcurrent. */
    if (d->mode == DRIVE_MODE_STOPPING && d->time_us >= d->stop_until_us && d->wheel_regen[0] <= 0.0f && d->wheel_regen[1] <= 0.0f) {
        d->mode = DRIVE_MODE_DISARMED;
        reset_control(d);
    }
    if (d->drivers_ready) {
        uint32_t bits = 0;
        for (int ch = 0; ch < DRIVE_CH_COUNT; ch++) {
            if (in->nfault_low[ch]) {
                bits |= DRIVE_FAULT_DRIVER(ch);
            }
        }
#if defined(FW_CORE_BENCH)
        /* bench11: from an ARM with the driver-fault bit to the next ARM, nFAULT is reported only -- unless the chip's
           own status says SPI_ERR, a communication fault that still latches (Codex P2-1) */
        d->bench_drv_live = 0;
        d->nfault_now = bits;
        if (BENCH(d->cfg) && d->bench_drv_report) {
            uint32_t spi_err = 0;
            for (int ch = 0; ch < DRIVE_CH_COUNT; ch++) {
                if ((d->driver_status[ch] & DRV8244_ST_SPI_ERR) != 0u) {
                    spi_err |= DRIVE_FAULT_DRIVER(ch);
                }
            }
            d->bench_drv_live = bits & ~spi_err;
            bits &= spi_err;
            if (bits == 0u) {
                /* bench14: a latch the run asked for ends it -- only on this report path, where nFAULT is not a FAULT
                   (Codex bench14 P2: without the bit the FAULT path keeps its own stop reason) */
                bench_latched_end(d, d->bench_drv_live);
            }
        }
#endif
        if (bits) {
            enter_fault(d, bits);
        }
    }
    d->estop_now = in->estop_active;
    if (in->estop_active) {
        bench_end(d, DRIVE_BENCH_STOP_ESTOP); /* the result only: ESTOP keeps its own outputs */
#if defined(FW_CORE_BENCH)
        d->bset_valid = false;
#endif
        d->latched |= DRIVE_FAULT_ESTOP_INPUT;
        d->mode = DRIVE_MODE_ESTOP;
    }

#if defined(FW_CORE_BENCH)
    if (BENCH(d->cfg)) {
        bench_run_step(d);
    }
#endif
    step_driver_init(d, in);
    step_status_poll(d);
    bench_close_if_left(d);
    degrade_end_if_left(d);
    refresh_flags(d);
    d->first_cycle = false;
}

/* ---- messages ----------------------------------------------------------------------- */

static bool echo_fresh(const drive *d, uint64_t echo, uint32_t window_ms)
{
    return echo <= d->time_us && d->time_us - echo <= (uint64_t)window_ms * US_PER_MS;
}

/* An ARM's teleop flags (plan 1.1): bits the contract does not define, or an off bit without DEGRADE, are a bad
   value. A 12-byte ARM carries none. */
static uint8_t arm_flags_check(const link_arm *a)
{
    uint8_t f = a->flags_present ? a->teleop_flags : 0u;
    if ((f & (uint8_t)~LINK_ARM_FLAGS_DEFINED) != 0u || (f != 0u && (f & LINK_ARM_DEGRADE) == 0u)) {
        return DRIVE_REJECT_BAD_VALUE;
    }
    return DRIVE_REJECT_NONE;
}

static bool arm_degrade(const link_arm *a)
{
    return a->flags_present && (a->teleop_flags & LINK_ARM_DEGRADE) != 0u;
}

/* degrade (plan 1.2): a normal build only; a FAULT with nothing but DRIVE_PART_FAULTS latched is taken once the drivers
   are ready; the current sense is the only sensor condition. */
static uint8_t arm_check(const drive *d, const link_arm *a, bool degrade)
{
    if (a->boot_id != d->boot_id) {
        return DRIVE_REJECT_BOOT_MISMATCH;
    }
    if (!echo_fresh(d, a->echo_mcu_time_us, d->cfg->command_timeout_ms)) {
        return DRIVE_REJECT_STALE_ECHO;
    }
    if (degrade && d->cfg->commission_build) {
        return DRIVE_REJECT_WRONG_BUILD;
    }
    switch (d->mode) {
    case DRIVE_MODE_BOOT:
        return DRIVE_REJECT_DRIVER_NOT_READY;
    case DRIVE_MODE_STOPPING:
        return DRIVE_REJECT_STOPPING;
    case DRIVE_MODE_ARMED:
        return DRIVE_REJECT_NOT_DISARMED;
    case DRIVE_MODE_FAULT:
        if (degrade && (d->latched & ~DRIVE_PART_FAULTS) == 0u && d->drivers_ready &&
            !((d->latched & (DRIVE_FAULT_STEER_SENSOR_INVALID | DRIVE_FAULT_LIFT_SENSOR_INVALID)) &&
              (sensor_bits(d) & (DRIVE_FAULT_STEER_OUT_OF_RANGE | DRIVE_FAULT_LIFT_OUT_OF_RANGE)))) {
            /* a KTH latched invalid that came back out of its range is a range fault, not a part fault (item 8,
               Codex r1 P2): refused as a latched range bit would be */
            break;
        }
        return DRIVE_REJECT_LATCHED;
    case DRIVE_MODE_ESTOP:
        return DRIVE_REJECT_LATCHED;
    default:
        break;
    }
    if (d->cfg->commission_build && d->time_us < d->cm_hold_until_us) {
        return DRIVE_REJECT_STOPPING; /* the commissioning time limit's stop is not over */
    }
#if defined(FW_CORE_BENCH)
    if (BENCH(d->cfg) && !d->drivers_ready) {
        return DRIVE_REJECT_DRIVER_NOT_READY; /* bench14: a BENCH_SET's re-initialisation is still running */
    }
#endif
    if (d->estop_now) {
        return DRIVE_REJECT_ESTOP_ACTIVE;
    }
    /* No e-stop pin: only a build whose outputs are locked, a commission build on the stand
       with a hand on the main switch (lead decision Q3 as revised 2026-11-11), or a normal build
       under the user's e-stop waiver record (plan 2026-11-18) may arm. */
    const drive_config *c = d->cfg;
    if (!c->estop_wired && !c->outputs_locked && !c->commission_build && !c->estop_waived) {
        return DRIVE_REJECT_ESTOP_UNWIRED;
    }
    /* plan 2026-12-11-fw-minimal-stops row 17: a normal build arms whatever its sensors read (the parts decide); a
       commission build still needs its current sense */
    if (c->commission_build && !sensors_valid(d)) {
        return DRIVE_REJECT_SENSOR_INVALID;
    }
    return DRIVE_REJECT_NONE;
}

/* An accepted DEGRADE ARM (plan 1.2-1.3): the axes without a KTH or switched off are cut, and the part faults it
   cleared become the arming's first diagnosis. */
/* Any accepted ARM of a normal build (plan 2026-12-11-fw-minimal-stops rows 5, 10-11): an axis without its KTH starts
   cut, the steering found valid outside its range starts its recovery, the wheels start closed loop. */
static void parts_begin(drive *d)
{
    if (d->cfg->commission_build) {
        return;
    }
    d->steer_cut = !d->steer.valid;
    d->lift_cut = !d->lift.valid;
    d->steer_recover = d->steer.valid && d->steer.out_of_range;
    d->wheel_ol[0] = d->wheel_ol[1] = false;
    d->wheel_ol_bits[0] = d->wheel_ol_bits[1] = 0;
#if defined(FW_CORE_LIFT_OPEN)
    d->lower_req = 0; /* no press from before this ARM */
#endif
}

static void degrade_begin(drive *d, uint8_t flags)
{
    d->degrade = true;
    /* on top of parts_begin: the range no longer cuts an axis (the steering's is row 5, the lift's row 12) */
    d->steer_cut = d->steer_cut || (flags & LINK_ARM_STEER_OFF) != 0u;
    d->lift_cut = d->lift_cut || (flags & LINK_ARM_LIFT_OFF) != 0u;
#if defined(FW_CORE_LIFT_OPEN)
    d->lift_off_asked = (flags & LINK_ARM_LIFT_OFF) != 0u;
#endif
    d->mt_diag = d->latched & DRIVE_MT_PART_FAULTS; /* a latched KTH bit is told by its axis's cut, not here */
    d->latched &= ~DRIVE_PART_FAULTS;
}

#if defined(FW_CORE_BENCH)
static void arm_accept(drive *d, uint64_t echo_mcu_time_us, uint16_t seq);

static void handle_arm(drive *d, const link_msg *m)
{
    if (BENCH(d->cfg)) {
        d->reject_reason = DRIVE_REJECT_WRONG_BUILD; /* the bench image arms with BENCH_ARM only */
        return;
    }
    const link_arm *a = &m->u.arm;
    bool degrade = arm_degrade(a);
    uint8_t why = arm_flags_check(a);
    if (why == DRIVE_REJECT_NONE) {
        why = arm_check(d, a, degrade);
    }
    d->reject_reason = why;
    if (why != DRIVE_REJECT_NONE) {
        return;
    }
    arm_accept(d, a->echo_mcu_time_us, m->seq);
    parts_begin(d);
    if (degrade) {
        degrade_begin(d, a->teleop_flags);
    }
}

static void arm_accept(drive *d, uint64_t echo_mcu_time_us, uint16_t seq)
{
    d->arm_gen = d->arm_gen == 0xFFFFu ? 1u : (uint16_t)(d->arm_gen + 1u);
    d->mode = DRIVE_MODE_ARMED;
    d->latched &= ~ARM_CLEARS;
    reset_control(d);
    d->zero_seen = false;
    d->have_drive_seq = false;
    d->limited = false;
    /* An ARM with no DRIVE behind it expires like a command. */
    d->has_deadline = true;
    d->deadline_us = echo_mcu_time_us + (uint64_t)d->cfg->command_timeout_ms * US_PER_MS;
    d->last_rx_seq = seq;
}

#else
static void handle_arm(drive *d, const link_msg *m)
{
    const link_arm *a = &m->u.arm;
    bool degrade = arm_degrade(a);
    uint8_t why = arm_flags_check(a);
    if (why == DRIVE_REJECT_NONE) {
        why = arm_check(d, a, degrade);
    }
    d->reject_reason = why;
    if (why != DRIVE_REJECT_NONE) {
        return;
    }
    d->arm_gen = d->arm_gen == 0xFFFFu ? 1u : (uint16_t)(d->arm_gen + 1u);
    d->mode = DRIVE_MODE_ARMED;
    d->latched &= ~ARM_CLEARS;
    reset_control(d);
    d->zero_seen = false;
    d->have_drive_seq = false;
    d->limited = false;
    /* An ARM with no DRIVE behind it expires like a command. */
    d->has_deadline = true;
    d->deadline_us = m->u.arm.echo_mcu_time_us + (uint64_t)d->cfg->command_timeout_ms * US_PER_MS;
    d->last_rx_seq = m->seq;
    parts_begin(d);
    if (degrade) {
        degrade_begin(d, a->teleop_flags);
    }
}

#endif

static float clip(float x, float lo, float hi, bool *limited)
{
    if (x < lo) {
        *limited = true;
        return lo;
    }
    if (x > hi) {
        *limited = true;
        return hi;
    }
    return x;
}

/* The checks DRIVE and COMMISSION share after their format check (contract 3.1, 3.4). */
static uint8_t command_check(const drive *d, uint16_t seq, uint32_t boot_id, uint16_t arm_gen,
                             uint64_t echo, uint32_t window_ms, bool nonzero)
{
    if (boot_id != d->boot_id) {
        return DRIVE_REJECT_BOOT_MISMATCH;
    }
    if (d->mode != DRIVE_MODE_ARMED) {
        return d->mode == DRIVE_MODE_STOPPING ? DRIVE_REJECT_STOPPING : DRIVE_REJECT_NOT_ARMED;
    }
    if (arm_gen != d->arm_gen) {
        return DRIVE_REJECT_ARM_GEN_MISMATCH;
    }
    if (!echo_fresh(d, echo, window_ms)) {
        return DRIVE_REJECT_STALE_ECHO;
    }
    if (d->have_drive_seq && !link_seq_newer(seq, d->last_drive_seq)) {
        return DRIVE_REJECT_STALE_SEQ;
    }
    if (!d->zero_seen && nonzero) {
        return DRIVE_REJECT_ZERO_FIRST;
    }
    return DRIVE_REJECT_NONE;
}

static uint32_t window_for(const drive *d, uint16_t valid_after_echo_ms)
{
    uint32_t t = d->cfg->command_timeout_ms;
    return valid_after_echo_ms < t ? valid_after_echo_ms : t;
}

static uint8_t drive_check(const drive *d, const link_msg *m, uint32_t window_ms)
{
    const link_drive *c = &m->u.drive;
    if (d->cfg->commission_build) {
        return DRIVE_REJECT_WRONG_BUILD;
    }
#if defined(FW_CORE_LIFT_OPEN)
    /* L2a-2 (plan 3): the lowering or raising bit only where it may move the forks, one of them alone, never with
       lift_hold, and only with both wheel targets 0 (Codex L2a-2 r1 P1-1) */
    uint8_t press = (uint8_t)(c->flags & (LINK_DRIVE_FLAG_LIFT_LOWER | LINK_DRIVE_FLAG_LIFT_RAISE));
    if (!isfinite(c->left_wheel_rad_s) || !isfinite(c->right_wheel_rad_s) ||
        !isfinite(c->steering_rad) || !isfinite(c->lift_m) || c->valid_after_echo_ms == 0 ||
        (c->flags & ~(LINK_DRIVE_FLAG_LIFT_HOLD | LINK_DRIVE_FLAG_LIFT_LOWER | LINK_DRIVE_FLAG_LIFT_RAISE)) ||
        (press != 0u &&
         (c->lift_m < 0.0f || (c->flags & LINK_DRIVE_FLAG_LIFT_HOLD) ||
          press == (LINK_DRIVE_FLAG_LIFT_LOWER | LINK_DRIVE_FLAG_LIFT_RAISE) ||
          (press == LINK_DRIVE_FLAG_LIFT_RAISE && !(d->cfg->lift_lower.raise_duty > 0.0f)) ||
          !lift_lower_allowed(d, d->cfg) || c->left_wheel_rad_s != 0.0f || c->right_wheel_rad_s != 0.0f))) { /* with the wheels at 0 only */
        return DRIVE_REJECT_BAD_VALUE;
    }
#else
    if (!isfinite(c->left_wheel_rad_s) || !isfinite(c->right_wheel_rad_s) ||
        !isfinite(c->steering_rad) || !isfinite(c->lift_m) || c->valid_after_echo_ms == 0 ||
        (c->flags & ~LINK_DRIVE_FLAG_LIFT_HOLD)) {
        return DRIVE_REJECT_BAD_VALUE;
    }
#endif
    return command_check(d, m->seq, c->boot_id, c->arm_gen, c->echo_mcu_time_us, window_ms,
                         c->left_wheel_rad_s != 0.0f || c->right_wheel_rad_s != 0.0f);
}

static uint8_t commission_check(const drive *d, const link_msg *m, uint32_t window_ms)
{
    const link_commission *c = &m->u.commission;
    if (!d->cfg->commission_build) {
        return DRIVE_REJECT_WRONG_BUILD;
    }
    if (c->axis >= DRIVE_CH_COUNT || c->valid_after_echo_ms == 0) {
        return DRIVE_REJECT_BAD_VALUE;
    }
    /* Integer e4 against the picked axis's limit: a float x 10000 comparison misreads the edge. */
    int32_t duty = c->duty_e4;
    uint32_t duty_abs = (uint32_t)(duty < 0 ? -duty : duty);
#if defined(FW_CORE_BENCH)
    if (duty_abs > cm_duty_max_e4(d, c->axis)) {
#else
    if (duty_abs > d->cfg->commission_duty_max_e4[c->axis]) {
#endif
        return DRIVE_REJECT_BAD_VALUE;
    }
#if defined(FW_CORE_BENCH)
    /* A bench run drives its own axis only; a zero on another axis (the arming's L(0)) is preparation. */
    if (BENCH(d->cfg) && d->run_active && duty != 0 && c->axis != d->run_axis) {
        return DRIVE_REJECT_BAD_VALUE;
    }
    /* a hold run is driven by BENCH_HOLD only; its readiness zero and its end zero are on its own axis (plan 4.3
       decision 3) */
    if (BENCH(d->cfg) && d->run_active && d->run_mode == DRIVE_BENCH_MODE_HOLD &&
        (duty != 0 || c->axis != d->run_axis)) {
        return DRIVE_REJECT_BAD_VALUE;
    }
#endif
    uint8_t why =
        command_check(d, m->seq, c->boot_id, c->arm_gen, c->echo_mcu_time_us, window_ms, duty != 0);
    if (why != DRIVE_REJECT_NONE) {
        return why;
    }
    /* One axis per output interval (design 2026-11-25 1.1): another axis waits for a cycle whose
       applied outputs are all zero, so an interval's time limit is one axis's. */
    if (d->cm_on && d->cm_on_axis < DRIVE_CH_COUNT && c->axis != d->cm_on_axis) {
        return DRIVE_REJECT_STOPPING;
    }
    if (SINGLE_AXIS(d->cfg)) {
        /* The arming's axis is fixed by its first accepted COMMISSION until DISARM. Before that,
           another axis than one whose DRVOFF the last applied tick left low waits for a tick with
           all four high: the HAL writes the channels in order, so a DISARM-ARM-M(0) in one tick
           while H brakes would drop M's DRVOFF before raising H's (plan v4 PR-B 1). */
        if (d->cm_axis < DRIVE_CH_COUNT) {
            return c->axis == d->cm_axis ? DRIVE_REJECT_NONE : DRIVE_REJECT_STOPPING;
        }
        for (int ch = 0; ch < DRIVE_CH_COUNT; ch++) {
            if (ch != c->axis && !d->out.drvoff[ch]) {
                return DRIVE_REJECT_STOPPING;
            }
        }
        return DRIVE_REJECT_NONE; /* M and H need no KTH here */
    }
#if defined(FW_CORE_BENCH) /* the bench run's bypasses; the other images keep their exact code */
    if ((c->axis == DRIVE_CH_M && !bench_axis_takes(d, DRIVE_CH_M, &d->steer, DRIVE_BENCH_STEER_RANGE)) ||
        (c->axis == DRIVE_CH_H && !bench_axis_takes(d, DRIVE_CH_H, &d->lift, DRIVE_BENCH_LIFT_RANGE))) {
#else
    if ((c->axis == DRIVE_CH_M && !axis_ok(&d->steer)) ||
        (c->axis == DRIVE_CH_H && !axis_ok(&d->lift))) {
#endif
        return DRIVE_REJECT_SENSOR_INVALID; /* the picked axis must be measurable */
    }
#if defined(FW_CORE_BENCH)
    if (BENCH(d->cfg) && d->run_active && d->run_source == DRIVE_BENCH_SOURCE_MT && d->run_stop != 0 &&
        c->duty_e4 != 0 && c->axis == d->run_axis) {
        int w = mt_wheel(d->run_axis);
        const bench_kth *k = &d->mt[w];
        int8_t dir = c->duty_e4 > 0 ? 1 : -1;
        if (d->run_drive == DRIVE_BENCH_RUN_PREP) {
            /* the reference is a sample accepted in this very tick, no loss since the ARM (plan 4.5 decision 7) */
            if (d->run_unclean || k->losses != d->run_losses0 || !d->wheel_based[w] || k->lost ||
                !(d->mt_bits[w] & BENCH_KTH_TRUSTED)) {
                return DRIVE_REJECT_SENSOR_INVALID;
            }
            if ((d->run_stop < 0 ? -1 : 1) != d->run_sign * dir) {
                return DRIVE_REJECT_BAD_VALUE; /* the target's sign must be count_sign x the duty's */
            }
        } else if (dir != d->run_dir) {
            return DRIVE_REJECT_BAD_VALUE; /* one direction per distance run */
        }
    }
    if (BENCH(d->cfg) && d->run_active && d->run_source == DRIVE_BENCH_SOURCE_KTH && d->run_stop != 0 &&
        c->duty_e4 != 0 && c->axis == d->run_axis) {
        int i = kth_index(d->run_axis);
        const bench_kth *k = &d->kth[i];
        int8_t dir = c->duty_e4 > 0 ? 1 : -1;
        if (d->run_drive == DRIVE_BENCH_RUN_PREP) {
            /* a distance run's first non-zero: no loss since the ARM, and a non-zero frame counted in this very
               tick, the reference (plan 4.2 A1b-1 decisions 3-4) */
            if (d->run_unclean || k->losses != d->run_losses0 || !k->have || k->lost || d->kth_zs_wait[i] ||
                !(d->kth_bits[i] & BENCH_KTH_TRUSTED)) {
                return DRIVE_REJECT_SENSOR_INVALID;
            }
            if ((d->run_stop < 0 ? -1 : 1) != d->run_sign * dir) {
                return DRIVE_REJECT_BAD_VALUE; /* the target's sign must be count_sign x the duty's */
            }
        } else if (dir != d->run_dir) {
            return DRIVE_REJECT_BAD_VALUE; /* one direction per distance run */
        }
    }
#endif
    return DRIVE_REJECT_NONE;
}

static void handle_commission(drive *d, const link_msg *m)
{
    const link_commission *c = &m->u.commission;
    uint32_t window_ms = window_for(d, c->valid_after_echo_ms);
    d->reject_reason = commission_check(d, m, window_ms);
    if (d->reject_reason != DRIVE_REJECT_NONE) {
#if defined(FW_CORE_BENCH)
        if (BENCH(d->cfg) && d->run_drive == DRIVE_BENCH_RUN_ENDED && d->res_run_id == d->run_id &&
            (d->reject_reason == DRIVE_REJECT_STOPPING || d->reject_reason == DRIVE_REJECT_NOT_ARMED) &&
            (c->duty_e4 == 0 || c->axis == d->res_axis) &&
            (!(d->res_flags & DRIVE_BENCH_FLAG_RES_HOLD) || c->axis == d->res_axis) && /* hold: its axis only */
            d->res_blocked < UINT16_MAX) {
            d->res_blocked++; /* refused after the run that drove had ended */
        }
#endif
        return;
    }
#if defined(FW_CORE_BENCH)
    if (BENCH(d->cfg) && d->run_active) {
        if (c->duty_e4 == 0 && d->run_drive == DRIVE_BENCH_RUN_DRIVING) {
            /* The run's end (plan A1): the MCU stops it itself; the deadline is not extended. */
            d->have_drive_seq = true;
            d->last_drive_seq = m->seq;
            d->last_rx_seq = m->seq;
            bench_end(d, DRIVE_BENCH_STOP_END_ZERO);
            enter_stopping(d, 0);
            return;
        }
        if (c->duty_e4 != 0 && d->run_drive == DRIVE_BENCH_RUN_PREP) {
            d->run_drive = DRIVE_BENCH_RUN_DRIVING;
            bench_note_kth_invalid(d); /* the window opens on this tick: its read was before (Codex A2 impl r1 P2-1) */
            if (d->run_source == DRIVE_BENCH_SOURCE_KTH) {
                int i = kth_index(d->run_axis);
                const bench_kth *k = &d->kth[i];
                d->run_dir = c->duty_e4 > 0 ? 1 : -1;
                d->run_ref = d->w_base = k->cum;
                d->w_timer_us = d->zr_us = 0;
                d->w_trusted = false;
                if (!k->have || k->lost) {
                    d->run_unclean = true; /* not valid at its drive start */
                }
                if (!(d->kth_bits[i] & BENCH_KTH_TRUSTED)) {
                    d->run_no_ref = true; /* a measuring run started without a fresh non-zero frame */
                }
            } else if (d->run_source == DRIVE_BENCH_SOURCE_MT) {
                int w = mt_wheel(d->run_axis);
                const bench_kth *k = &d->mt[w];
                d->run_dir = c->duty_e4 > 0 ? 1 : -1;
                d->run_ref = d->w_base = k->cum;
                d->w_timer_us = 0;
                d->w_base_set = false;
                if (!d->wheel_based[w] || k->lost) {
                    d->run_unclean = true;
                }
                if (!(d->mt_bits[w] & BENCH_KTH_TRUSTED)) {
                    d->run_no_ref = true; /* a measuring run started on a failed read */
                }
            }
        }
    }
#endif
    if (d->cm_axis != c->axis && d->cm_axis < 2) {
        d->wheel_duty[d->cm_axis] = 0.0f; /* the old wheel restarts from 0 if picked again */
    }
    d->cm_axis = c->axis;
#if defined(FW_CORE_SINGLE_AXIS)
    d->sa_last_axis = c->axis;
#endif
    d->cm_duty = (float)c->duty_e4 / 10000.0f;
    d->zero_seen = true;
    d->has_deadline = true;
    d->deadline_us = c->echo_mcu_time_us + (uint64_t)window_ms * US_PER_MS;
    d->have_drive_seq = true;
    d->last_drive_seq = m->seq;
    d->last_rx_seq = m->seq;
}

static void handle_drive(drive *d, const link_msg *m)
{
    const link_drive *c = &m->u.drive;
    const drive_config *cfg = d->cfg;
    uint32_t window_ms = window_for(d, c->valid_after_echo_ms);
    d->reject_reason = drive_check(d, m, window_ms);
    if (d->reject_reason != DRIVE_REJECT_NONE) {
        return;
    }
    bool limited = false;
    d->zero_seen = true;
#if defined(FW_CORE_LIFT_OPEN)
    {
        int8_t press = (c->flags & LINK_DRIVE_FLAG_LIFT_LOWER) ? -1 : (c->flags & LINK_DRIVE_FLAG_LIFT_RAISE) ? 1 : 0;
        d->lower_req = press; /* a press starts and ends in lift_press_tick, once a tick */
        d->lower_duty = press != 0 ? clip(c->lift_m, 0.0f, cfg->lift_lower.duty_max, &limited) : 0.0f;
    }
#endif
    float w = wheel_limit(d);
    d->wheel_target[0] = clip(c->left_wheel_rad_s, -w, w, &limited);
    d->wheel_target[1] = clip(c->right_wheel_rad_s, -w, w, &limited);
    if (!d->steer_cut) { /* a cut axis's command is checked above and ignored (plan 1.3) */
        /* inside the joint limits by the command margin, so a target never sits on the limit the fault judges --
           except that a still frame (both wheels 0: the host's stop and wait frames carry the measured angle and
           move nothing) may hold an axis already in the margin band where it is -- its last good position while
           the axis is valid, so one failed read does not make the stop an inward command: never pulled in, never
           pushed further out. A driving frame keeps the fixed margin. */
        float lo = cfg->steer.min_joint + cfg->steer_command_margin;
        float hi = cfg->steer.max_joint - cfg->steer_command_margin;
        bool still = c->left_wheel_rad_s == 0.0f && c->right_wheel_rad_s == 0.0f;
        if (still && d->steer.valid) {
            lo = fmaxf(fminf(lo, d->steer.position), cfg->steer.min_joint);
            hi = fminf(fmaxf(hi, d->steer.position), cfg->steer.max_joint);
        }
        d->steer_target = clip(c->steering_rad, lo, hi, &limited);
        /* The reference slews at steer_rate_max and runs ahead of a lagging axis; a new target that is not further
           along that lead (a stop or wait frame at an angle the axis already passed, a reversal, a nearer target)
           takes it back toward the measurement now -- to the target when it lies between them, else to the
           measurement -- so the reference leaves no position error away from the new target (HIL full transport,
           wait_axis_moved:steer; with the P-only steering of the board and the HIL model the tick's duty follows,
           the axis's own inertia does not). It only ever moves toward the measurement: a target further along
           keeps the reference and its rate limit. Applied per accepted frame (several in one tick each take it in
           turn). The last good position while the axis is valid. */
        if (d->steer.valid) {
            float p = d->steer.position;
            d->steer_ref = fminf(fmaxf(d->steer_target, fminf(p, d->steer_ref)), fmaxf(p, d->steer_ref));
        }
    }
    if (!(c->flags & LINK_DRIVE_FLAG_LIFT_HOLD) && !d->lift_cut) {
#if defined(FW_CORE_LIFT_MULTITURN)
        d->lift_target = LIFT_MT(cfg) ? clip(c->lift_m, cfg->lift_axis.min_m, cfg->lift_axis.max_m, &limited)
                                      : clip(c->lift_m, cfg->lift.min_joint, cfg->lift.max_joint, &limited);
#else
        d->lift_target = clip(c->lift_m, cfg->lift.min_joint, cfg->lift.max_joint, &limited);
#endif
        /* The steering's rule above, for the lift (hardware-day review item 6, the real teleop's R1/L1): a new target
           that is not further along the reference's lead (a stop at the measurement, a reversal, a nearer target)
           takes the reference back toward the measurement now, so a released or reversed lift does not keep pushing
           the old way while the reference slews back at lift_rate_max; a target further along keeps the reference
           and its rate limit. The last good position while the axis is valid. */
        if (d->lift.valid) {
            float p = d->lift.position;
            d->lift_ref = fminf(fmaxf(d->lift_target, fminf(p, d->lift_ref)), fmaxf(p, d->lift_ref));
        }
    }
    d->limited = limited;
    d->has_deadline = true;
    d->deadline_us = c->echo_mcu_time_us + (uint64_t)window_ms * US_PER_MS;
    d->have_drive_seq = true;
    d->last_drive_seq = m->seq;
    d->last_rx_seq = m->seq;
}

static void handle_clear(drive *d, const link_msg *m)
{
    if (d->mode != DRIVE_MODE_FAULT && d->mode != DRIVE_MODE_ESTOP) {
        return;
    }
    if (m->u.clear.boot_id != d->boot_id) {
        d->reject_reason = DRIVE_REJECT_BOOT_MISMATCH;
        return;
    }
    if (d->estop_now) {
        d->reject_reason = DRIVE_REJECT_ESTOP_ACTIVE;
        return;
    }
    if (!clear_sensors_ok(d)) {
        d->reject_reason = DRIVE_REJECT_SENSOR_INVALID;
        return;
    }
    /* Driver faults and overcurrent are not conditions: the re-initialisation decides. The
       commissioning time limit stays until the next ARM (contract 3.4). */
    d->latched &= DRIVE_FAULT_COMMISSION_TIME_LIMIT;
#if defined(FW_CORE_BENCH)
    d->bset_valid = false; /* a SET from before the fault never outlives it */
#endif
    d->mode = DRIVE_MODE_BOOT;
    d->reject_reason = DRIVE_REJECT_NONE;
    d->last_rx_seq = m->seq;
    reset_control(d);
    start_driver_init(d, true);
}

#if defined(FW_CORE_BENCH)
/* A bench command's echo: fresh, and of a STATE sent after the last connection change. */
/* drive_begin, after the clock: a noted link change, against this tick's time. */
static void bench_apply_link_change(drive *d, uint32_t now32)
{
    if (!d->lc_pending) {
        return;
    }
    uint32_t ago = now32 - d->lc_since32;
    if ((int32_t)ago < 0) {
        ago = 0; /* stamped after this tick read its clock: it began now */
    }
    uint64_t began = (uint64_t)ago <= d->time_us ? d->time_us - ago : 0u;
    if (d->mode == DRIVE_MODE_ARMED) { /* an arming never outlives its connection */
        bool expired_first = d->has_deadline && d->deadline_us < began;
        bool limit_first = d->cm_on && d->cm_on_since_us + (uint64_t)d->cm_on_limit_ms * US_PER_MS < began;
        if (!expired_first && !limit_first) { /* else the expiry or the limit below is the first cause */
            bench_end(d, DRIVE_BENCH_STOP_LINK_BOUNDARY);
            enter_stopping(d, 0);
        }
    }
    if (d->lc_settled) {
        d->conn_gen++;
        d->boundary_us = d->time_us; /* every STATE sent before this tick is older */
        d->bset_valid = false;
    }
    d->lc_pending = d->lc_settled = false;
}

static bool bench_echo_ok(const drive *d, uint64_t echo)
{
    return echo >= d->boundary_us && echo_fresh(d, echo, d->cfg->command_timeout_ms);
}

/* bench14: CONFIG1 for a BENCH_SET's drv_cfg -- SSC_DIS (its reset value), TSD_RETRY unless latched, OCP_RETRY if
   asked; drv_cfg 0 is DRV8244_CONFIG1_BENCH (bench11) */
static uint8_t bench_config1(uint8_t drv_cfg)
{
    uint8_t c = (uint8_t)(DRV8244_CONFIG1_BENCH & ~DRV8244_CONFIG1_TSD_RETRY);
    if ((drv_cfg & DRIVE_BENCH_DRV_TSD_LATCH) == 0u) {
        c |= DRV8244_CONFIG1_TSD_RETRY;
    }
    if ((drv_cfg & DRIVE_BENCH_DRV_OCP_RETRY) != 0u) {
        c |= DRV8244_CONFIG1_OCP_RETRY;
    }
    return c;
}

/* bench14: CONFIG3 for a BENCH_SET's slew field -- DRV8244_CONFIG3_BENCH's TOFF and S_MODE with S_SR replaced */
static uint8_t bench_config3(uint8_t drv_cfg)
{
    static const uint8_t s_sr[4] = {4u, 0u, 2u, 3u}; /* 17, 1.2, 6.7, 11.4 V/us */
    uint8_t pick = (uint8_t)((drv_cfg & DRIVE_BENCH_DRV_SLEW_MASK) >> DRIVE_BENCH_DRV_SLEW_SHIFT);
    return (uint8_t)((DRV8244_CONFIG3_BENCH & ~0x1Cu) | (uint8_t)(s_sr[pick] << 2));
}

static uint8_t bench_set_check(const drive *d, const link_bench_set *b)
{
    const uint32_t max_ms = 0x7FFFFFFFu / US_PER_MS; /* drive_config_valid's ceiling */
    if (!BENCH(d->cfg)) {
        return DRIVE_REJECT_WRONG_BUILD;
    }
    if (d->mode != DRIVE_MODE_DISARMED || d->cm_on) {
        return DRIVE_REJECT_NOT_DISARMED;
    }
    if (b->boot_id != d->boot_id) {
        return DRIVE_REJECT_BOOT_MISMATCH;
    }
    if (!bench_echo_ok(d, b->echo_mcu_time_us)) {
        return DRIVE_REJECT_STALE_ECHO;
    }
    /* bench6: duty runs, measured by the KTH count on M or H and stopped at a distance; hold (A1b-2) and the MT
       source (A1c) are not yet. */
    if (b->run_id == 0 || (b->mode != DRIVE_BENCH_MODE_DUTY && b->mode != DRIVE_BENCH_MODE_HOLD) ||
        b->axis >= DRIVE_CH_COUNT ||
        (b->count_sign != 1 && b->count_sign != -1) || (b->bypass & ~DRIVE_BENCH_KNOWN) != 0 ||
        (b->drv_cfg & ~DRIVE_BENCH_DRV_KNOWN) != 0 ||
        ((b->bypass & DRIVE_BENCH_WHEEL_JUMP) != 0u && b->axis != DRIVE_CH_L && b->axis != DRIVE_CH_R)) {
        return DRIVE_REJECT_BAD_VALUE;
    }
    /* the source and axis pairs (bench8, plan 4.5 decision 3): KTH on M or H, MT on L or R */
    if (b->source != DRIVE_BENCH_SOURCE_NONE &&
        !(b->source == DRIVE_BENCH_SOURCE_KTH && (b->axis == DRIVE_CH_M || b->axis == DRIVE_CH_H)) &&
        !(b->source == DRIVE_BENCH_SOURCE_MT && (b->axis == DRIVE_CH_L || b->axis == DRIVE_CH_R))) {
        return DRIVE_REJECT_BAD_VALUE;
    }
    if (b->stop_counts != 0 && (b->source == DRIVE_BENCH_SOURCE_NONE || b->stop_counts == INT32_MIN)) {
        return DRIVE_REJECT_BAD_VALUE;
    }
    if (b->current_limit_ma > 20000u || (b->mode == DRIVE_BENCH_MODE_HOLD && b->current_limit_ma != 0u)) {
        return DRIVE_REJECT_BAD_VALUE; /* bench16: a duty run's limit; a hold has its own in BENCH_HOLD (8.15) */
    }
    if (b->mode == DRIVE_BENCH_MODE_HOLD && (b->source == DRIVE_BENCH_SOURCE_NONE || b->stop_counts != 0)) {
        return DRIVE_REJECT_BAD_VALUE; /* hold: a measured source, no distance (plan 4.3 decision 3) */
    }
    if ((b->bypass & DRIVE_BENCH_KTH_INVALID) != 0 &&
        ((b->axis != DRIVE_CH_M && b->axis != DRIVE_CH_H) || b->source != DRIVE_BENCH_SOURCE_NONE)) {
        return DRIVE_REJECT_BAD_VALUE; /* bench9: M or H, a source-none duty run only (plan 4.6 decision 2) */
    }
    for (int ch = 0; ch < DRIVE_CH_COUNT; ch++) {
        if (b->duty_max_e4[ch] == 0 || b->duty_max_e4[ch] > 10000u || b->time_ms[ch] == 0 ||
            b->time_ms[ch] > max_ms) {
            return DRIVE_REJECT_BAD_VALUE;
        }
    }
    return DRIVE_REJECT_NONE;
}

static void handle_bench_set(drive *d, const link_msg *m)
{
    d->reject_reason = bench_set_check(d, &m->u.bench_set);
    if (d->reject_reason != DRIVE_REJECT_NONE) {
        return;
    }
    d->bset = m->u.bench_set;
    d->bset_valid = true;
    d->bset_at_us = d->time_us;
    d->bset_gen = d->conn_gen;
    d->last_rx_seq = m->seq;
    /* bench14: the run's CONFIG1 is written and read back by a driver initialisation (CLR_FLT included) before the
       ARM -- when it differs from the drivers' or a driver holds nFAULT (a latched one is released). DISARMED stays;
       the ARM is refused as driver_not_ready until it is done */
    uint8_t want = bench_config1(d->bset.drv_cfg);
    uint8_t want3 = bench_config3(d->bset.drv_cfg);
    if (!d->drivers_ready || want != d->drv_config1_now || want3 != d->drv_config3_now || d->nfault_now != 0u) {
        /* an initialisation already running restarts with the new values */
        d->drv_config1_want = want;
        d->drv_config3_want = want3;
        start_driver_init(d, false);
    }
}

static void handle_bench_arm(drive *d, const link_msg *m)
{
    const link_bench_arm *a = &m->u.bench_arm;
    if (!BENCH(d->cfg)) {
        d->reject_reason = DRIVE_REJECT_WRONG_BUILD;
        return;
    }
    link_arm as_arm = {.boot_id = a->boot_id, .echo_mcu_time_us = a->echo_mcu_time_us};
    uint8_t why = arm_check(d, &as_arm, false);
    if (why == DRIVE_REJECT_NONE && a->echo_mcu_time_us < d->boundary_us) {
        why = DRIVE_REJECT_STALE_ECHO;
    }
    /* The run's BENCH_SET: on this connection, unconsumed, unexpired, with this run id. */
    if (why == DRIVE_REJECT_NONE &&
        (!d->bset_valid || d->bset.run_id != a->run_id || d->bset_gen != d->conn_gen ||
         d->time_us - d->bset_at_us > (uint64_t)DRIVE_BENCH_SET_TTL_MS * US_PER_MS)) {
        why = DRIVE_REJECT_BAD_VALUE;
    }
    if (why == DRIVE_REJECT_NONE && d->bset.source == DRIVE_BENCH_SOURCE_KTH &&
        (d->bset.stop_counts != 0 || d->bset.mode == DRIVE_BENCH_MODE_HOLD)) {
        /* a distance run arms only on a valid count with no zero suspicion pending (plan 4.2 A1b-1 decision 3) */
        int i = kth_index(d->bset.axis);
        if (!d->kth[i].have || d->kth[i].lost || d->kth_zs_wait[i]) {
            why = DRIVE_REJECT_SENSOR_INVALID;
        }
    }
    if (why == DRIVE_REJECT_NONE && d->bset.source == DRIVE_BENCH_SOURCE_MT) {
        /* any MT run (hold, distance, measuring) arms only on a based wheel not in a loss (plan 4.5 decision 4) */
        int w = mt_wheel(d->bset.axis);
        if (!d->wheel_based[w] || d->mt[w].lost) {
            why = DRIVE_REJECT_SENSOR_INVALID;
        }
    }
    d->reject_reason = why;
    if (why != DRIVE_REJECT_NONE) {
        return;
    }
    arm_accept(d, a->echo_mcu_time_us, m->seq);
    d->run_active = true;
    d->run_id = d->bset.run_id;
    d->run_axis = d->bset.axis;
    d->run_mode = d->bset.mode;
    d->run_source = d->bset.source;
    d->run_drive = DRIVE_BENCH_RUN_PREP;
    d->run_bypass = d->bset.bypass;
    d->bench_drv_report = (d->bset.bypass & DRIVE_BENCH_DRIVER_FAULT) != 0u; /* bench11: until the next ARM */
    d->run_drv_cfg = d->bset.drv_cfg; /* bench14 */
    d->run_ilim_ma = d->bset.current_limit_ma; /* bench16 */
    d->run_ilim = (bench_ilim){0};
    d->run_ilim_applied = 0.0f;
    d->run_ilim_clamped = false;
    for (int ch = 0; ch < DRIVE_CH_COUNT; ch++) {
        d->run_duty_max_e4[ch] = d->bset.duty_max_e4[ch];
        d->run_time_ms[ch] = d->bset.time_ms[ch];
    }
    d->res_run_id = 0; /* a new run consumed: the last result is gone */
    d->res_stop = DRIVE_BENCH_STOP_NONE;
    d->res_axis = d->res_source = 0;
    d->res_blocked = 0;
    d->res_ref = d->res_cut = d->res_losses = 0;
    d->res_stop_counts = 0;
    d->res_confirm = DRIVE_BENCH_CONFIRM_NONE;
    d->res_flags = 0;
    d->res_end_age = 0xFFFFu;
    d->run_losses0 = d->run_source == DRIVE_BENCH_SOURCE_MT ? d->mt[mt_wheel(d->run_axis)].losses
                                                            : d->kth[kth_index(d->run_axis)].losses;
    d->w_base_set = false;
    /* the reported wheel gap and jump end with their arming, like the commission build's encoder reports (A1c 4) */
    d->latched &= ~(DRIVE_FAULT_ENCODER_GAP | DRIVE_FAULT_ENCODER_JUMP(0) | DRIVE_FAULT_ENCODER_JUMP(1));
    d->run_unclean = d->run_no_ref = d->run_ev = false;
    d->run_kinv_seen = false;
    d->run_ev_t = 0;
    d->run_stop = d->bset.stop_counts;
    d->run_sign = d->bset.count_sign;
    d->run_dir = 0;
    d->run_ref = d->w_base = 0;
    d->w_timer_us = d->zr_us = 0;
    d->w_trusted = false;
    memset(&d->hold, 0, sizeof d->hold);
    d->hold_started = false;
    d->res_bypass = 0;
    d->bset_valid = false;
}

/* bench7 (plan 4.3 A1b-2 decisions 2-4): the common command checks, the run's echo boundary, the run's own
   mode, axis, run id and sign, the values, the axis's range; the first one also needs a fresh trusted frame with no
   loss since the ARM; the later ones must match the first. */
static uint8_t bench_hold_check(const drive *d, const link_msg *m, uint32_t window_ms)
{
    const link_bench_hold *c = &m->u.bench_hold;
    if (!BENCH(d->cfg)) {
        return DRIVE_REJECT_WRONG_BUILD;
    }
    if (c->axis >= DRIVE_CH_COUNT || c->valid_after_echo_ms == 0) {
        return DRIVE_REJECT_BAD_VALUE;
    }
    uint8_t why = command_check(d, m->seq, c->boot_id, c->arm_gen, c->echo_mcu_time_us, window_ms, true);
    if (why != DRIVE_REJECT_NONE) {
        return why;
    }
    if (c->echo_mcu_time_us < d->boundary_us) {
        return DRIVE_REJECT_STALE_ECHO;
    }
    if (!d->run_active || d->run_mode != DRIVE_BENCH_MODE_HOLD || c->run_id != d->run_id || c->axis != d->run_axis ||
        c->source != d->run_source || c->sign != d->run_sign ||
        !bench_hold_values_ok(c, (uint16_t)cm_duty_max_e4(d, c->axis))) {
        return DRIVE_REJECT_BAD_VALUE;
    }
    if (d->cm_on && d->cm_on_axis < DRIVE_CH_COUNT && c->axis != d->cm_on_axis) {
        return DRIVE_REJECT_STOPPING; /* one axis per output interval */
    }
    if ((c->axis == DRIVE_CH_M && !(d->steer.valid && (!d->steer.out_of_range ||
                                                       bench_bypassed(d, DRIVE_BENCH_STEER_RANGE)))) ||
        (c->axis == DRIVE_CH_H && !(d->lift.valid && (!d->lift.out_of_range ||
                                                      bench_bypassed(d, DRIVE_BENCH_LIFT_RANGE))))) {
        return DRIVE_REJECT_SENSOR_INVALID; /* the wheels have no range (plan 4.5 decision 6) */
    }
    if (d->run_drive == DRIVE_BENCH_RUN_PREP) {
        if (d->run_source == DRIVE_BENCH_SOURCE_MT) {
            int w = mt_wheel(d->run_axis);
            const bench_kth *k = &d->mt[w];
            /* the target from a sample accepted in this very tick, no loss since the ARM (decision 6) */
            if (d->run_unclean || k->losses != d->run_losses0 || !d->wheel_based[w] || k->lost ||
                !(d->mt_bits[w] & BENCH_KTH_TRUSTED)) {
                return DRIVE_REJECT_SENSOR_INVALID;
            }
        } else {
            int i = kth_index(d->run_axis);
            const bench_kth *k = &d->kth[i];
            if (d->run_unclean || k->losses != d->run_losses0 || !k->have || k->lost || d->kth_zs_wait[i] ||
                !(d->kth_bits[i] & BENCH_KTH_TRUSTED)) {
                return DRIVE_REJECT_SENSOR_INVALID;
            }
        }
    } else if (!bench_hold_same(&d->hold, c)) {
        return DRIVE_REJECT_BAD_VALUE; /* a different HOLD while driving: refused, the drive goes on */
    }
    return DRIVE_REJECT_NONE;
}

static void handle_bench_hold(drive *d, const link_msg *m)
{
    const link_bench_hold *c = &m->u.bench_hold;
    uint32_t window_ms = window_for(d, c->valid_after_echo_ms);
    d->reject_reason = bench_hold_check(d, m, window_ms);
    if (d->reject_reason != DRIVE_REJECT_NONE) {
        /* refused after the run that drove had ended: counted when it is that run's (plan 4.3 decision 8) */
        if (BENCH(d->cfg) && d->run_drive == DRIVE_BENCH_RUN_ENDED && d->res_run_id != 0 &&
            (d->reject_reason == DRIVE_REJECT_STOPPING || d->reject_reason == DRIVE_REJECT_NOT_ARMED) &&
            c->run_id == d->res_run_id && c->axis == d->res_axis && c->source == d->res_source &&
            d->res_blocked < UINT16_MAX) {
            d->res_blocked++;
        }
        return;
    }
    if (d->run_drive == DRIVE_BENCH_RUN_PREP) {
        uint8_t bits;
        bool lo_known;
        uint64_t lo;
        const bench_kth *k = src_view(d, d->run_axis, d->run_source, &bits, &lo_known, &lo);
        bench_hold_start(&d->hold, c, k->trust_raw, k->trust_cum, k->trust_t, lo_known, lo);
        d->hold_started = true;
        d->run_drive = DRIVE_BENCH_RUN_DRIVING; /* the drive starts with the first HOLD, output or not */
        d->run_ref = k->cum;
        if (!k->have || k->lost) {
            d->run_unclean = true;
        }
        if (d->cm_axis != c->axis && d->cm_axis < 2) {
            d->wheel_duty[d->cm_axis] = 0.0f;
        }
        d->cm_axis = c->axis; /* the axis checks, the range and the time limit follow the run axis (decision 3) */
        d->cm_duty = 0.0f;
    }
    d->has_deadline = true;
    d->deadline_us = c->echo_mcu_time_us + (uint64_t)window_ms * US_PER_MS;
    d->have_drive_seq = true;
    d->last_drive_seq = m->seq;
    d->last_rx_seq = m->seq;
}

void drive_note_link_change(drive *d, uint32_t since_hal_us, bool settled)
{
    if (!BENCH(d->cfg)) {
        return;
    }
    if (!d->lc_pending) {
        d->lc_since32 = since_hal_us;
    }
    d->lc_pending = true;
    d->lc_settled = d->lc_settled || settled;
}

void drive_fill_bench_state(const drive *d, link_bench_state *s)
{
    memset(s, 0, sizeof *s);
    s->run_id = d->run_id;
    s->result_run_id = d->res_run_id;
    s->axis = d->run_axis;
    s->source = d->run_source;
    s->stop_reason = d->res_stop;
    s->blocked = d->res_blocked;
    s->evidence_age_ms = bench_age(d);
    s->end_evidence_age_ms = d->res_run_id != 0 ? d->res_end_age : 0xFFFFu;
    if (d->run_source == DRIVE_BENCH_SOURCE_KTH) {
        const bench_kth *k = &d->kth[kth_index(d->run_axis)];
        s->count_state = !k->have ? DRIVE_BENCH_COUNT_NONE_YET : k->lost ? DRIVE_BENCH_COUNT_LOST
                                                                         : DRIVE_BENCH_COUNT_VALID;
        s->raw_angle = k->last_raw;
        s->cumulative = bench_kth_diff(k->cum, 0u);
        if (d->run_id != 0 && (d->run_unclean || k->losses != d->run_losses0)) {
            s->run_flags |= DRIVE_BENCH_FLAG_UNCLEAN; /* live until the next ARM */
        }
    }
    if (d->run_source == DRIVE_BENCH_SOURCE_MT) {
        int w = mt_wheel(d->run_axis);
        const bench_kth *k = &d->mt[w];
        s->count_state = !d->wheel_based[w] ? DRIVE_BENCH_COUNT_NONE_YET
                         : k->lost         ? DRIVE_BENCH_COUNT_LOST
                                           : DRIVE_BENCH_COUNT_VALID;
        /* bench8 (plan 4.5 decision 10): raw_angle carries the age of the last accepted MT sample in ms -- 0 only
           for a sample accepted at this tick (its read flag, not the age's rounding), a previous one at least 1 */
        if (d->mt_bits[w] & BENCH_KTH_TRUSTED) {
            s->raw_angle = 0u;
        } else if (!k->have) {
            s->raw_angle = 0xFFFFu;
        } else {
            uint64_t a = k->trust_t >= d->time_us ? 0u : (d->time_us - k->trust_t) / US_PER_MS;
            s->raw_angle = a < 1u ? 1u : (a >= 0xFFFEu ? 0xFFFEu : (uint16_t)a);
        }
        s->cumulative = bench_kth_diff(k->cum, 0u);
        if (d->run_id != 0 && (d->run_unclean || k->losses != d->run_losses0)) {
            s->run_flags |= DRIVE_BENCH_FLAG_UNCLEAN; /* live until the next ARM */
        }
    }
    s->kth_lost = (uint8_t)((d->kth[0].lost ? 1u : 0u) | (d->kth[1].lost ? 2u : 0u));
    s->distance_ref = bench_kth_diff(d->run_drive == DRIVE_BENCH_RUN_DRIVING ? d->run_ref : d->res_ref, 0u);
    s->cut_position = bench_kth_diff(d->res_cut, 0u);
    s->distance_confirm = d->res_confirm;
    s->run_flags |= d->res_flags;
    s->mcu_bypass = (uint8_t)(d->run_active ? d->run_bypass : 0u);
    s->drive = (uint8_t)((d->run_drive & 0x03u) | ((d->run_mode & 0x03u) << 4));
    bool clamped = d->run_mode == DRIVE_BENCH_MODE_HOLD ? d->hold_started && d->hold.ilim_clamped : d->run_ilim_clamped;
    if (d->run_active && d->mode == DRIVE_MODE_ARMED && d->run_drive == DRIVE_BENCH_RUN_DRIVING && clamped) {
        s->drive |= DRIVE_BENCH_DRIVE_ILIM; /* bench16 */
    }
    s->conn_gen = d->conn_gen;
    s->result_axis = d->res_axis;
    s->result_source = d->res_source;
    if (d->hold_started) {
        s->target = bench_kth_diff(d->hold.target, 0u); /* kept until the next ARM, like the result */
        s->deadband_entries = d->hold.entries;
    }
    s->result_bypass = (uint8_t)(d->res_run_id != 0 ? d->res_bypass : 0u);
}
#endif

void drive_handle(drive *d, const link_msg *m)
{
    switch (m->type) {
    case LINK_ARM:
        handle_arm(d, m);
        break;
    case LINK_DRIVE:
        handle_drive(d, m);
        break;
    case LINK_DISARM:
#if defined(FW_CORE_BENCH)
        d->bset_valid = false;
#endif
#if defined(FW_CORE_BENCH)
        /* The bench image never cuts a STOPPING brake short: the MCU's own end, a connection change or a
           late frame of an old host all leave the brake to stop_grace_ms (contract 8.3). */
        if (BENCH(d->cfg) && d->mode == DRIVE_MODE_STOPPING) {
            d->last_rx_seq = m->seq;
            break;
        }
#endif
        if (driving(d)) {
            bench_end(d, DRIVE_BENCH_STOP_DISARM);
            d->mode = DRIVE_MODE_DISARMED;
            d->has_deadline = false;
            reset_control(d);
        }
        d->last_rx_seq = m->seq;
        break;
    case LINK_CLEAR_FAULTS:
        handle_clear(d, m);
        break;
    case LINK_COMMISSION:
        handle_commission(d, m);
        break;
#if defined(FW_CORE_BENCH)
    case LINK_BENCH_SET:
        handle_bench_set(d, m);
        break;
    case LINK_BENCH_ARM:
        handle_bench_arm(d, m);
        break;
    case LINK_BENCH_HOLD:
        handle_bench_hold(d, m);
        break;
#endif
    default:
        break;
    }
    bench_close_if_left(d);
    degrade_end_if_left(d);
    refresh_flags(d);
}

/* ---- control and outputs ------------------------------------------------------------ */

/* Wheel duty slew (design 4): the magnitude may grow by at most step per cycle; it may fall to
   0 at once, and a sign change restarts from 0. */
static void slew_range(float prev, float step, float out_max, float *lo, float *hi)
{
    *hi = prev >= 0.0f ? prev + step : step;
    *lo = prev <= 0.0f ? prev - step : -step;
    if (*hi > out_max) {
        *hi = out_max;
    }
    if (*lo < -out_max) {
        *lo = -out_max;
    }
}

/* An open-loop wheel's (user 2026-12-24): the magnitude falls by at most fall per cycle too, and a sign change passes
   through 0 at that rate. The board's own stop for want of commands (STOPPING) goes the same way; a DISARM, a driver
   fault, an overcurrent and the e-stop cut the outputs as ever. */
static void ramp_range(float prev, float step, float fall, float out_max, float *lo, float *hi)
{
    slew_range(prev, step, out_max, lo, hi);
    if (prev > 0.0f) {
        *lo = fmaxf(prev - fall, 0.0f); /* one cycle at 0 before the other way */
        *hi = fmaxf(*hi, *lo);          /* over a cap that came down: to it at the same rate */
    } else if (prev < 0.0f) {
        *hi = fminf(prev + fall, 0.0f);
        *lo = fminf(*lo, *hi);
    }
}

/* A turning wheel's duty follows its rate down (drive_config.wheel_regen_floor_per_rad_s), whatever asked for less:
   a release, the other way, a lower cap, STOPPING. It only holds a fall back, never raises a duty, and what it holds
   shrinks by WHEEL_REGEN_LEAST_PER_S at least -- slower than any truck rolls out, so a rate that reads wrong ends in
   0 all the same. A wheel whose own count stands while the other turns goes by the other's; with neither there is
   nothing to follow and the duty falls as asked. */
#define WHEEL_REGEN_LEAST_PER_S 0.25f
static float regen_range(const drive *d, int i, float dt, float *lo, float *hi)
{
    const drive_config *c = d->cfg;
    float prev = d->wheel_duty[i], w = d->wheel[i].rate_rad_s, other = d->wheel[1 - i].rate_rad_s;
    if (fabsf(w) < 1.0f && fabsf(other) > c->wheel_regen_from_rad_s) {
        w = other;
    }
    if (fabsf(w) <= c->wheel_regen_from_rad_s || prev * w <= 0.0f) {
        return 0.0f;
    }
    float keep = fminf(fabsf(prev), c->wheel_regen_floor_per_rad_s * fabsf(w));
    if (d->wheel_regen[i] > 0.0f) {
        keep = fminf(keep, fmaxf(d->wheel_regen[i] - WHEEL_REGEN_LEAST_PER_S * dt, 0.0f));
    }
    if (prev > 0.0f) {
        *lo = fmaxf(*lo, keep);
        *hi = fmaxf(*hi, *lo);
    } else {
        *hi = fminf(*hi, -keep);
        *lo = fminf(*lo, *hi);
    }
    return keep;
}

static float clamp_to(float x, float lo, float hi)
{
    return x > hi ? hi : (x < lo ? lo : x);
}

static bool channel_safe_drvoff(const drive *d, int ch)
{
    bool own_fault = (d->fault_flags & DRIVE_FAULT_DRIVER(ch)) != 0;
    return !d->drivers_ready || own_fault || !d->cfg->safe_brake[ch];
}

/* Commission build (design 3): the picked axis gets the open-loop duty (wheels through the
   slew), the others sit at their safe output; STOPPING holds every duty at 0 with the outputs
   on. The time limit runs while any applied duty is non-zero. */
/* bench15: a wheel's started hold with its own slew owns the duty's rate. The hold already slews its output
   (bench_hold_control_i) and cuts it at once on a lost count or its current limit; the wheels' 2.0 duty/s here on
   top held a freed shaft driven past the target (the stiction model cycled at 2/s, Codex bench15 r3 P2) and slowed
   the current limit's cut. A hold with slew 0 keeps the wheels' limit on the way up only: its cuts (the current
   limit, a lost count, the deadband) still go through at once (Codex bench15 r4 P2). 0: not a started wheel hold;
   1: its own slew; 2: slew 0. */
static int hold_owns_slew(const drive *d, int ch)
{
#if defined(FW_CORE_BENCH)
    if (!(BENCH(d->cfg) && d->run_active && d->run_mode == DRIVE_BENCH_MODE_HOLD && d->mode == DRIVE_MODE_ARMED &&
          d->run_drive == DRIVE_BENCH_RUN_DRIVING && d->hold_started && ch == (int)d->run_axis)) {
        return 0;
    }
    return d->hold.cfg.slew_e4_per_s != 0u ? 1 : 2;
#else
    (void)d;
    (void)ch;
    return 0;
#endif
}

/* bench16: a duty run's own current limit (BENCH_SET.current_limit_ma) on its axis -- the output magnitude allowed
   this tick, or a negative value with none (a hold has its own, 8.15; the commission build has none) */
static float run_ilim_cap(drive *d, int ch, float dt)
{
#if defined(FW_CORE_BENCH)
    if (BENCH(d->cfg) && d->run_active && d->run_mode == DRIVE_BENCH_MODE_DUTY && d->mode == DRIVE_MODE_ARMED &&
        d->run_ilim_ma != 0u && ch == (int)d->run_axis) {
        float cap_max = (float)d->run_duty_max_e4[ch] / 10000.0f;
        /* the first cut's base: the output the HAL reports active (a reversal's brake reads 0), else the core's last
           (Codex bench16 r1 P2) */
        float base = d->pwm_reported ? fabsf((float)d->pwm_applied[ch] / 10000.0f) : d->run_ilim_applied;
        return bench_ilim_cap(&d->run_ilim, base, d->adc_valid ? d->current_a[ch] : 0.0f,
                              (float)d->run_ilim_ma / 1000.0f, cap_max, dt);
    }
#else
    (void)d;
    (void)ch;
    (void)dt;
#endif
    return -1.0f;
}

static void commission_outputs(drive *d, drive_outputs *o, float dt)
{
    const drive_config *c = d->cfg;
    bool any = false;
    if (d->mode == DRIVE_MODE_STOPPING) {
        /* Every axis at duty 0 with the outputs on: the electric brake (Codex round 2). A
           channel's own driver fault still cuts it. */
        for (int ch = 0; ch < DRIVE_CH_COUNT; ch++) {
            bool own_fault = (d->fault_flags & DRIVE_FAULT_DRIVER(ch)) != 0;
            o->drvoff[ch] = !d->drivers_ready || own_fault;
            if (SINGLE_AXIS(c) && ch != d->cm_axis) {
                o->drvoff[ch] = true; /* the untested channels stay cut (plan v4 PR-B 2) */
            }
        }
        d->wheel_duty[0] = d->wheel_duty[1] = 0.0f;
        d->cm_on = false;
        d->cm_on_axis = CM_AXIS_NONE;
        return;
    }
    for (int ch = 0; ch < DRIVE_CH_COUNT; ch++) {
        if (ch != d->cm_axis) {
            /* single-axis: cut, the arming's own axis too until a COMMISSION fixes it */
            o->drvoff[ch] = SINGLE_AXIS(c) || channel_safe_drvoff(d, ch);
            if (ch < 2) {
                d->wheel_duty[ch] = 0.0f;
            }
            continue;
        }
        bool over = commission_over_limit(d);
        if (over) {
            hold_commission(d); /* past the limit by whatever path: zero and hold */
        }
        float u = d->mode == DRIVE_MODE_ARMED && !over ? d->cm_duty : 0.0f;
        float icap = over ? -1.0f : run_ilim_cap(d, ch, dt);
        bool limited = icap >= 0.0f && fabsf(u) > icap;
        if (limited) {
            u = u > 0.0f ? icap : -icap; /* bench16: the duty run's current limit */
        }
        if (ch < 2) {
            int own = over || d->mode != DRIVE_MODE_ARMED ? 0 : hold_owns_slew(d, ch);
            /* a cut by a slew-0 hold or by the duty run's current limit goes through at once (Codex bench15 r4 P2) */
            bool cut = (own == 2 || limited) && fabsf(u) <= fabsf(d->wheel_duty[ch]) && u * d->wheel_duty[ch] >= 0.0f;
            if (own != 1 && !cut) {
                float lo, hi;
                slew_range(d->wheel_duty[ch], c->wheel_duty_slew_per_s * dt, 1.0f, &lo, &hi);
                u = clamp_to(u, lo, hi);
            }
            d->wheel_duty[ch] = u;
        }
#if defined(FW_CORE_BENCH)
        if (icap >= 0.0f) {
            d->run_ilim_applied = u;
            d->run_ilim_clamped = limited;
        }
#endif
        o->duty[ch] = (float)c->duty_sign[ch] * u;
        any = any || u != 0.0f;
    }
    if (!any) {
        if (!BENCH(c) || d->mode != DRIVE_MODE_ARMED) {
            d->cm_on = false; /* the bench image closes an armed interval on the HAL's report (drive_begin) */
            d->cm_on_axis = CM_AXIS_NONE;
        }
    } else if (!d->cm_on) {
        d->cm_on = true;
        d->cm_on_axis = d->cm_axis;
        d->cm_on_since_us = d->time_us;
#if defined(FW_CORE_BENCH)
        /* The interval keeps the limit it opened under, also past the run's end (a DISARM before cm_on
           clears must not judge it against the build's shorter default). */
        d->cm_on_limit_ms = cm_time_ms(d, d->cm_axis);
#endif
    }
}

/* The steering end-stall hold (drive_config.steer_stall_ms). Entering: the axis has not moved steer_stall_move_rad
   the way the output pushes for steer_stall_ms, measured from where it last relaxed back to, so motion after a relax
   restarts the time (Codex stall r2 P2-2). Releasing: only motion past the furthest point the axis reached that way
   since the watch began, so a relax at the hold duty (the steering's ends gave 16-46 counts, 2026-12-08) and a
   return part or all of the way does not pulse the output back to full (r1 P2-1, r2 P2-1). The time is the MCU
   clock's, not a count of ticks (r1 P2-2). */
static void steer_stall_watch(drive *d, int8_t sign)
{
    d->steer_stall_sign = sign;
    d->steer_stall_pos = d->steer_stall_peak = d->steer.position;
    d->steer_stall_t0_us = d->time_us;
    d->steer_held = false;
}

static float steer_stall_limit(drive *d, float u)
{
    const drive_config *c = d->cfg;
    if (c->steer_stall_ms == 0u) {
        return u;
    }
    int8_t sign = (int8_t)(u > 0.0f ? 1 : (u < 0.0f ? -1 : 0));
    if (fabsf(u) < c->steer_stall_duty || sign != d->steer_stall_sign) {
        steer_stall_watch(d, fabsf(u) >= c->steer_stall_duty ? sign : 0);
        return u;
    }
    float pos = d->steer.position, s = (float)sign;
    if (d->steer_held) {
        if ((pos - d->steer_stall_peak) * s > c->steer_stall_move_rad) {
            steer_stall_watch(d, sign); /* moved on past the end it stood at */
            return u;
        }
        return s * c->steer_hold_duty;
    }
    float moved = (pos - d->steer_stall_pos) * s;
    if (moved > c->steer_stall_move_rad) {
        d->steer_stall_pos = pos; /* moving the way it pushes: the time starts again */
        d->steer_stall_t0_us = d->time_us;
    } else if (moved < 0.0f) {
        d->steer_stall_pos = pos; /* relaxed back: measured from here */
    }
    if ((pos - d->steer_stall_peak) * s > 0.0f) {
        d->steer_stall_peak = pos;
    }
    d->steer_held = d->time_us - d->steer_stall_t0_us >= (uint64_t)c->steer_stall_ms * 1000u;
    return d->steer_held ? s * c->steer_hold_duty : u;
}

void drive_finish(drive *d, drive_outputs *out)
{
    const drive_config *c = d->cfg;
    float dt = (float)c->period_us * 1e-6f;
    drive_outputs o;
    memset(&o, 0, sizeof o);
    if (commission_over_limit(d)) {
        hold_commission(d); /* before any branch below clears cm_on */
    }
#if defined(FW_CORE_LIFT_OPEN)
    lift_press_tick(d);
#endif
    if (driving(d) && !c->commission_build) {
        float duty[DRIVE_CH_COUNT];
        for (int i = 0; i < 2; i++) {
            float lo, hi, keep;
            if (d->degrade || d->wheel_ol[i]) {
                /* plan 1.3: open loop -- the PI's feed-forward alone, capped at kff x wheel_limit (never over the full duty),
                   its duty growing by the same slew and falling by its own; the MT count is not used. A plain arming's wheel the same once its MT was judged bad
                   (plan 2026-12-11-fw-minimal-stops rows 14-15); the other wheel stays closed loop */
                float cap = fminf(fabsf(c->wheel_pi.kff) * wheel_limit(d), 1.0f);
                ramp_range(d->wheel_duty[i], c->wheel_duty_slew_per_s * dt, c->wheel_duty_fall_per_s * dt, cap, &lo, &hi);
                keep = regen_range(d, i, dt, &lo, &hi);
                duty[i] = clamp_to(c->wheel_pi.kff * d->wheel_target[i], lo, hi);
            } else {
                slew_range(d->wheel_duty[i], c->wheel_duty_slew_per_s * dt, c->wheel_pi.out_max, &lo,
                           &hi);
                keep = regen_range(d, i, dt, &lo, &hi);
                duty[i] = pi_step_range(&c->wheel_pi, &d->wheel_pi[i], d->wheel_target[i],
                                        d->wheel[i].rate_rad_s, dt, lo, hi);
            }
            d->wheel_duty[i] = duty[i];
            /* held there (within the rate's count noise), or free of it: a driven wheel's duty is over it by the winding's drop */
            d->wheel_regen[i] = keep > 0.0f && fabsf(duty[i]) <= keep + 0.02f ? keep : 0.0f;
        }
        d->steer_ref = slew_step(d->steer_ref, d->steer_target, c->steer_rate_max, dt);
#if defined(FW_CORE_LIFT_MULTITURN)
        if (LIFT_MT(c) && d->lift.valid && d->lift.position >= c->lift_axis.min_m &&
            d->lift.position <= c->lift_axis.max_m) {
            /* back inside travel_m: a hold target left in the margin comes to the end (Codex L2a impl r3 P2-2) */
            d->lift_target = fminf(fmaxf(d->lift_target, c->lift_axis.min_m), c->lift_axis.max_m);
            d->lift_ref = fminf(fmaxf(d->lift_ref, c->lift_axis.min_m), c->lift_axis.max_m);
        }
#endif
        d->lift_ref = slew_step(d->lift_ref, d->lift_target, c->lift_rate_max, dt);
        duty[DRIVE_CH_M] =
            d->steer_cut ? 0.0f
                         : steer_stall_limit(d, pi_step(&c->steer_pi, &d->steer_pi, d->steer_ref, d->steer.position, dt));
        duty[DRIVE_CH_H] = d->lift_cut ? 0.0f : pi_step(&c->lift_pi, &d->lift_pi, d->lift_ref, d->lift.position, dt);
        /* plan 2026-12-11-fw-minimal-stops row 5: while the ARM's recovery lasts the steering is pulled back in (its
           target is clipped to the range) but never pushed further out */
        if (d->steer_recover && d->steer.valid &&
            ((d->steer.position > c->steer.max_joint && duty[DRIVE_CH_M] > 0.0f) ||
             (d->steer.position < c->steer.min_joint && duty[DRIVE_CH_M] < 0.0f))) {
            duty[DRIVE_CH_M] = 0.0f;
            pi_reset(&d->steer_pi);
        }
        /* row 12: a single-turn lift at or past its end holds there instead of a FAULT, as the multi-turn one below */
        if (
#if defined(FW_CORE_LIFT_MULTITURN)
            !LIFT_MT(c) &&
#endif
            d->lift.valid &&
            ((d->lift.position >= c->lift.max_joint && duty[DRIVE_CH_H] > 0.0f) ||
             (d->lift.position <= c->lift.min_joint && duty[DRIVE_CH_H] < 0.0f))) {
            duty[DRIVE_CH_H] = 0.0f;
            pi_reset(&d->lift_pi);
        }
#if defined(FW_CORE_LIFT_MULTITURN)
        /* lift L2a-1 (plan 2.2): at or past a travel_m end (the 5 mm fault margin) the PI holds where the forks are
           (ARM and a stop hold the position) but never pushes them further out; inward motion starts with a DRIVE
           target, which is clipped to travel_m (Codex L2a impl r2 P2-2, r3 P2-2) */
        if (LIFT_MT(c) && d->lift.valid &&
            ((d->lift.position >= c->lift_axis.max_m && duty[DRIVE_CH_H] > 0.0f) ||
             (d->lift.position <= c->lift_axis.min_m && duty[DRIVE_CH_H] < 0.0f))) {
            duty[DRIVE_CH_H] = 0.0f;
            pi_reset(&d->lift_pi);
        }
#endif
#if defined(FW_CORE_LIFT_OPEN)
        bool lowering = lift_lower_step(d, c); /* L2a-2: a cut lift driven open loop while the press is held */
        if (lowering) {
            float own = d->lower_on < 0 ? c->lift_lower.duty : c->lift_lower.raise_duty;
            float logical = (d->lower_on < 0 ? -1.0f : 1.0f) * (d->lower_duty > 0.0f ? d->lower_duty : own);
            duty[DRIVE_CH_H] = (float)c->lift_lower.sign * logical;
        }
#endif
        for (int ch = 0; ch < DRIVE_CH_COUNT; ch++) {
            o.duty[ch] = (float)c->duty_sign[ch] * duty[ch];
        }
        o.drvoff[DRIVE_CH_M] = d->steer_cut; /* a cut axis's driver is off (plan 1.3) */
#if defined(FW_CORE_LIFT_OPEN)
        o.drvoff[DRIVE_CH_H] = d->lift_cut && !lowering;
#else
        o.drvoff[DRIVE_CH_H] = d->lift_cut;
#endif
    } else if (driving(d)) {
#if defined(FW_CORE_BENCH)
        if (BENCH(c) && d->run_active && d->run_mode == DRIVE_BENCH_MODE_HOLD && d->mode == DRIVE_MODE_ARMED &&
            d->run_drive == DRIVE_BENCH_RUN_DRIVING) {
            uint8_t bits;
            bool lo_known;
            uint64_t lo;
            const bench_kth *k = src_view(d, d->run_axis, d->run_source, &bits, &lo_known, &lo);
            bool usable = k->have && !k->lost && !k->last_zero && k->losses == d->run_losses0;
            if (d->run_source == DRIVE_BENCH_SOURCE_MT) {
                /* a failed read gives no output and no state update (plan 4.5 decision 6) */
                usable = usable && d->wheel_based[mt_wheel(d->run_axis)] && (bits & BENCH_KTH_TRUSTED);
            }
            if (d->run_axis < 2) {
                bench_hold_note_applied(&d->hold, d->wheel_duty[d->run_axis]); /* a slew-0 hold: the wheels' slew */
            }
            d->cm_duty = bench_hold_control_i(&d->hold, usable, (bits & BENCH_KTH_TRUSTED) != 0, k->trust_cum,
                                              k->trust_t, dt, d->adc_valid ? d->current_a[d->run_axis] : 0.0f);
        }
#endif
        commission_outputs(d, &o, dt);
    } else {
        /* Safe output per channel: cut unless configured to brake; always cut before the
           drivers are ready and on the channel's own driver fault. */
        for (int ch = 0; ch < DRIVE_CH_COUNT; ch++) {
            /* single-axis: only the axis that drove last keeps its safe output, the rest are cut */
#if defined(FW_CORE_SINGLE_AXIS)
            o.drvoff[ch] = channel_safe_drvoff(d, ch) ||
                           (c->commission_single_axis && ch != d->sa_last_axis);
#else
            o.drvoff[ch] = channel_safe_drvoff(d, ch);
#endif
        }
        d->wheel_duty[0] = d->wheel_duty[1] = 0.0f;
        d->cm_on = false;
        d->cm_on_axis = CM_AXIS_NONE;
    }
    d->out = o;
    *out = o;
#if defined(FW_CORE_BENCH)
    if (BENCH(c)) {
        bench_fallback_runs(d, &o);
    }
    d->wheels_done = false; /* the next SPI answers come before the next tick's wheel samples */
    d->res_pre_wheel = false;
#endif
}

/* ---- STATE -------------------------------------------------------------------------- */

static int16_t sat16(float x)
{
    if (isnan(x)) {
        return 0;
    }
    if (x > 32767.0f) {
        return 32767;
    }
    if (x < -32768.0f) {
        return -32768;
    }
    return (int16_t)lroundf(x);
}

void drive_fill_state(const drive *d, link_state *s)
{
    s->mcu_time_us = d->time_us;
    s->boot_id = d->boot_id;
    s->arm_gen = d->arm_gen;
    s->last_rx_seq = d->last_rx_seq;
    s->mode = d->mode;
    s->reject_reason = d->reject_reason;
    s->fault_flags = d->fault_flags;
    s->wheel_count_left = (int32_t)d->wheel[0].count;
    s->wheel_count_right = (int32_t)d->wheel[1].count;
    s->wheel_rate_left_rad_s = d->wheel[0].rate_rad_s;
    s->wheel_rate_right_rad_s = d->wheel[1].rate_rad_s;
    s->steering_rad = d->steer.valid ? d->steer.position : NAN;
    s->lift_m = d->lift.valid ? d->lift.position : NAN;
    const abs_axis *ax[2] = {&d->steer, &d->lift};
    for (int i = 0; i < 2; i++) { /* the wire carries them mod 2^16 */
        s->kth_frames[i] = (uint16_t)ax[i]->frames;
        s->kth_crc_errors[i] = (uint16_t)ax[i]->crc_errors;
        s->kth_alt_crc_errors[i] = (uint16_t)ax[i]->alt_crc_errors;
    }
    {
        const lift_turns *lt = &d->lturns;
        s->lift_count = (int32_t)lt->reported;
        s->lift_origin_count = (int32_t)lt->origin;
        s->lift_epoch = lt->epoch;
        s->lift_status = (uint8_t)((lift_turns_count_valid(lt) ? LINK_LIFT_COUNT_VALID : 0u) |
                                   (lt->tentative ? LINK_LIFT_COUNT_TENTATIVE : 0u) |
                                   (d->adc_fresh_now ? LINK_LIFT_CURRENT_FRESH : 0u) |
                                   ((uint32_t)(lt->k.cause & 3u) << LINK_LIFT_CAUSE_SHIFT));
        s->lift_zero_frames = lt->zero_frames;
        s->lift_peak_step = lift_turns_peak_step(lt);
        s->lift_interval_max_us = lift_turns_interval_max_us(lt);
        s->vehicle_calibration = d->cfg->vehicle_calibration;
        s->lift_count_age_us = lift_turns_count_age_us(lt, d->time_us);
    }
    s->battery_present = true; /* battery plan 1: every image sends the 111-byte STATE (0 = no reading) */
    s->battery_adc = d->battery_adc;
    for (int ch = 0; ch < DRIVE_CH_COUNT; ch++) {
        s->current_ma[ch] = sat16(d->current_a[ch] * 1000.0f);
        s->duty_e4[ch] = sat16(d->out.duty[ch] * 10000.0f);
        s->driver_status[ch] = d->driver_status[ch];
    }
    uint8_t flags = 0;
    if (d->limited) {
        flags |= DRIVE_STATE_LIMITED;
    }
    if (d->mode == DRIVE_MODE_ARMED && d->has_deadline && d->time_us <= d->deadline_us) {
        flags |= DRIVE_STATE_COMMAND_FRESH;
    }
    if (d->zero_seen) {
        flags |= DRIVE_STATE_ZERO_SEEN;
    }
    if (d->drivers_ready) {
        flags |= DRIVE_STATE_DRIVERS_READY;
    }
    const drive_config *c = d->cfg;
    if (c->commission_build) {
        flags |= DRIVE_STATE_COMMISSION_BUILD;
    }
    if (c->hil_plant) {
        flags |= DRIVE_STATE_HIL_PLANT;
    }
    if (c->outputs_locked) {
        flags |= DRIVE_STATE_OUTPUTS_LOCKED;
    }
    if (!c->estop_wired) {
        flags |= DRIVE_STATE_ESTOP_UNWIRED;
    }
    s->flags = flags;
    s->reset_cause = d->reset_cause;
}
