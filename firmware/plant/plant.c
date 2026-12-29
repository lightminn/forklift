/* See plant.h. Moved from firmware/tools/mcu_model.c (board design 9) and generalised to an
   axis's zero offset and sign, so it fits the board's KTH configuration as well as the host
   model's. */
#include "plant.h"

#include <math.h>
#include <string.h>

#include "fw/crc.h"
#include "fw/drv8244.h"

#define TWO_PI 6.28318530717958647692

/* Zero, held 1 % of the span inside the range: a start on the edge could read out of range
   after the sensor's 12-bit quantisation and fault the HIL board at boot. */
static double start_in(const abs_axis_config *a)
{
    double lo = (double)a->min_joint, hi = (double)a->max_joint, m = 0.01 * (hi - lo);
    return 0.0 < lo + m ? lo + m : 0.0 > hi - m ? hi - m : 0.0;
}

void plant_init(plant *p, const drive_config *c)
{
    memset(p, 0, sizeof *p);
    p->wheel_full_rad_s = (double)c->max_wheel_rad_s * 1.25;
    for (int i = 0; i < 2; i++) {
        p->wheel_wiring[i] = c->duty_sign[i] < 0 ? -1 : 1;
        p->enc_wiring[i] = c->wheel[i].sign < 0 ? -1 : 1; /* the raw counts the board's sign brings back forward */
    }
    p->counts_per_rev[0] = (double)c->wheel[0].counts_per_rev;
    p->counts_per_rev[1] = (double)c->wheel[1].counts_per_rev;
    p->steer_axis = c->steer;
    p->lift_axis = c->lift;
    p->steer_rad = start_in(&c->steer);
    p->steer_wheel_rad = p->steer_rad;
    p->steer_play_up = 0.0;
    p->steer_play_down = 0.0;
    p->steer_fric[0] = p->steer_fric[1] = 0.0;
    p->steer_fric_roll = 1.0;
    p->wheel_break[0] = p->wheel_break[1] = p->wheel_drag = 0.0;
    p->wheel_stands_rad_s = PLANT_WHEEL_STANDS_RAD_S;
    p->link_n[0] = p->link_n[1] = 0;
    p->link_track_m = p->link_wheelbase_m = p->link_enc_k_bias = 0.0;
    p->lift_m = start_in(&c->lift);
#if defined(FW_CORE_LIFT_MULTITURN)
    if (c->lift_axis.counts_per_m > 0.0f) {
        p->lift_mt = true;
        p->lift_cpm = (double)c->lift_axis.counts_per_m;
        p->lift_count_sign = c->lift_axis.count_sign;
        p->lift_duty_sign = c->duty_sign[DRIVE_CH_H];
        p->lift_m = 0.0; /* the power-on height is the multi-turn lift's 0 m */
        p->lift_m0 = 0.0;
    }
#endif
    p->wheel_load = p->wheel_together = false;
    p->wheel_give = 0.0;
    p->wheel_run[0] = p->wheel_run[1] = p->wheel_extra[0] = p->wheel_extra[1] = 0.0;
    p->load_at = p->load_len = p->wheel_travel = p->wheel_amps[0] = p->wheel_amps[1] = 0.0;
    p->wall_duty = p->wall_at = p->wheel_roll = 0.0;
    p->wall_dir = 0;
    p->amps_to_raw = (double)c->ipropi_ohm / (double)c->ipropi_gain / (double)c->adc_vref_v * (double)c->adc_full_scale;
    p->enc_flip = -1;
    p->enc_frozen = -1;
    for (int ch = 0; ch < DRIVE_CH_COUNT; ch++) {
        p->nfault_low[ch] = true;
    }
}

static double applied(const drive_outputs *out, int ch)
{
    return out->drvoff[ch] ? 0.0 : (double)out->duty[ch];
}

/* The duty friction takes from a wheel driven by ``duty``. */
static double wheel_hold(const plant *p, int i, double duty)
{
    bool in = p->wheel_travel >= p->load_at && p->wheel_travel < p->load_at + p->load_len;
    double hold = p->wheel_run[i] + (in ? p->wheel_extra[i] : 0.0);
    if (p->wall_dir * duty > 0.0 && (p->wheel_roll - p->wall_at) * p->wall_dir >= 0.0) {
        hold += p->wall_duty;
    }
    return hold;
}

/* A wheel under load one tick on: friction only takes, never drives -- a wheel it would turn back stands. */
static double loaded_speed(double w, double duty, double hold, double dt)
{
    if (w == 0.0) {
        return fabs(duty) > hold * PLANT_WHEEL_STATIC
                   ? copysign(fabs(duty) - hold, duty) / PLANT_WHEEL_BACK_DUTY / PLANT_WHEEL_TAU_S * dt
                   : 0.0;
    }
    double next = w + ((duty - copysign(hold, w)) / PLANT_WHEEL_BACK_DUTY - w) / PLANT_WHEEL_TAU_S * dt;
    return next * w <= 0.0 ? 0.0 : next;
}

static void loaded_wheels(plant *p, const double duty[2], double dt)
{
    double hold[2] = {wheel_hold(p, 0, duty[0]), wheel_hold(p, 1, duty[1])};
    double both = loaded_speed((p->wheel_rad_s[0] + p->wheel_rad_s[1]) / 2.0, (duty[0] + duty[1]) / 2.0, (hold[0] + hold[1]) / 2.0, dt);
    for (int i = 0; i < 2; i++) {
        double w = p->wheel_together ? both : loaded_speed(p->wheel_rad_s[i], duty[i], hold[i], dt);
        p->wheel_rad_s[i] = w;
        p->wheel_amps[i] = fabs(duty[i]) > 0.0 ? fabs(duty[i] - PLANT_WHEEL_BACK_DUTY * w) * PLANT_WHEEL_A_PER_DUTY : 0.0;
    }
}

void plant_meet_wall(plant *p)
{
    double w = p->wheel_rad_s[0] + p->wheel_rad_s[1];
    p->wall_dir = w > 0.0 ? 1 : w < 0.0 ? -1 : 0;
    p->wall_at = p->wheel_roll;
}

void plant_step(plant *p, const drive_outputs *out, double dt)
{
    if (p->wheel_load) {
        double duty[2] = {applied(out, 0) * (double)p->wheel_wiring[0], applied(out, 1) * (double)p->wheel_wiring[1]};
        loaded_wheels(p, duty, dt);
        p->wheel_roll += (p->wheel_rad_s[0] + p->wheel_rad_s[1]) / 2.0 * dt;
        if ((p->wheel_roll - p->wall_at) * p->wall_dir < -0.4) {
            p->wall_dir = 0;
        }
        p->wheel_travel += fabs(p->wheel_rad_s[0] + p->wheel_rad_s[1]) / 2.0 * dt;
    }
    bool one = p->wheel_together && p->wheel_break[0] > 0.0; /* dry friction, the floor holding the two to each other */
    for (int i = 0; i < 2 && !p->wheel_load; i++) {
        if (one && i == 1) {
            p->wheel_rad_s[1] = p->wheel_rad_s[0];
            break;
        }
        double duty = one ? (applied(out, 0) * (double)p->wheel_wiring[0] + applied(out, 1) * (double)p->wheel_wiring[1]) / 2.0 *
                                (double)p->wheel_wiring[0]
                          : applied(out, i);
        double stands = one ? (p->wheel_break[0] + p->wheel_break[1]) / 2.0 : p->wheel_break[i];
        if (p->wheel_break[i] > 0.0) {
            /* the motor's current is what holds against it: all its duty's while it stands, the friction's while it turns */
            bool held = fabs(duty) < stands && fabs(p->wheel_rad_s[i]) < p->wheel_stands_rad_s;
            for (int k = i; k < (one ? 2 : i + 1); k++) {
                p->wheel_amps[k] = (held ? fabs(applied(out, k)) : fmin(fabs(applied(out, k)), p->wheel_drag)) * PLANT_WHEEL_A_PER_DUTY;
            }
            if (held) {
                p->wheel_rad_s[i] = 0.0;
                continue;
            }
            duty = fabs(duty) <= p->wheel_drag ? 0.0 : duty - copysign(p->wheel_drag, duty);
        }
        double target = p->wheel_full_rad_s * duty * (double)p->wheel_wiring[i];
        p->wheel_rad_s[i] += (target - p->wheel_rad_s[i]) / PLANT_WHEEL_TAU_S * dt;
    }
    double split = 0.0; /* drive-to-spot PR-A: the encoders follow the wheel angle's path, not the motors' split */
    if (p->link_n[0] > 0 && p->link_wheelbase_m > 0.0) {
        split = (tan(p->steer_wheel_rad) / p->link_wheelbase_m + p->link_enc_k_bias) * p->link_track_m / 2.0;
    }
    double mean = (p->wheel_rad_s[0] + p->wheel_rad_s[1]) / 2.0;
    /* a wheel its friction or its load holds counts nothing: the other turns alone, no path's split */
    bool own = ((p->wheel_load || p->wheel_break[0] > 0.0) && p->wheel_rad_s[0] == 0.0) ||
               ((p->wheel_load || p->wheel_break[1] > 0.0) && p->wheel_rad_s[1] == 0.0);
    for (int i = 0; i < 2; i++) {
        double roll = (p->link_n[0] > 0 && p->link_wheelbase_m > 0.0 && !own) ? mean * (i == 0 ? 1.0 - split : 1.0 + split)
                                                                                : p->wheel_rad_s[i];
        if (one && p->wheel_give > 0.0 && p->wheel_rad_s[0] != 0.0) {
            double apart = applied(out, i) * (double)p->wheel_wiring[i] - applied(out, 1 - i) * (double)p->wheel_wiring[1 - i];
            roll += p->wheel_give * p->wheel_full_rad_s * apart / 2.0;
        }
        p->wheel_counts[i] += roll * dt * p->counts_per_rev[i] / TWO_PI;
    }
    double steer_duty = applied(out, DRIVE_CH_M);
    if (p->steer_fric[0] > 0.0 || p->steer_fric[1] > 0.0) {
        bool rolls = fabs(p->wheel_rad_s[0]) + fabs(p->wheel_rad_s[1]) > 2.0 * PLANT_ROLL_RAD_S;
        double hold = p->steer_fric[steer_duty > 0.0 ? 0 : 1] * (rolls ? p->steer_fric_roll : 1.0);
        steer_duty = fabs(steer_duty) <= hold ? 0.0 : steer_duty - copysign(hold, steer_duty);
    }
    p->steer_rad += steer_duty * PLANT_STEER_RAD_S_PER_DUTY * dt;
    if (p->link_n[0] > 0) {
        double lo = plant_link_branch(p, 0, p->steer_rad), hi = plant_link_branch(p, 1, p->steer_rad);
        if (p->steer_wheel_rad < lo) {
            p->steer_wheel_rad = lo;
        } else if (p->steer_wheel_rad > hi) {
            p->steer_wheel_rad = hi;
        }
    } else if (p->steer_wheel_rad < p->steer_rad - p->steer_play_up) {
        p->steer_wheel_rad = p->steer_rad - p->steer_play_up;
    } else if (p->steer_wheel_rad > p->steer_rad + p->steer_play_down) {
        p->steer_wheel_rad = p->steer_rad + p->steer_play_down;
    }
#if defined(FW_CORE_LIFT_MULTITURN)
    if (p->lift_mt) { /* physical up = the applied duty x the measured sign that raises */
        p->lift_m += applied(out, DRIVE_CH_H) * (double)p->lift_duty_sign * PLANT_LIFT_M_S_PER_DUTY * dt;
        return;
    }
#endif
    p->lift_m += applied(out, DRIVE_CH_H) * PLANT_LIFT_M_S_PER_DUTY * dt;
}

uint16_t plant_kth_frame(double joint, const abs_axis_config *axis)
{
    double a = fmod((double)axis->sign * joint * (double)axis->sensor_per_joint +
                        (double)axis->zero_offset_rad,
                    TWO_PI);
    if (a < 0) {
        a += TWO_PI;
    }
    uint16_t angle = (uint16_t)((uint32_t)lround(a * 4096.0 / TWO_PI) & 0x0FFFu);
    return (uint16_t)((angle << 4) | crc4_kth7801(angle, axis->crc));
}

void plant_inputs(const plant *p, drive_inputs *in)
{
    for (int i = 0; i < 2; i++) {
        double c = (double)p->enc_wiring[i] * (p->enc_flip == i ? -p->wheel_counts[i] : p->wheel_counts[i]);
        if (p->enc_frozen == i) {
            c = 0.0; /* no encoder on this wheel: the counts stay put while it turns */
        }
        in->wheel_hw[i] = (uint16_t)(int64_t)llround(c);
    }
    in->abs_frame[0] = plant_kth_frame(p->steer_rad, &p->steer_axis);
    in->abs_frame[1] = plant_kth_frame(p->lift_m, &p->lift_axis);
#if defined(FW_CORE_LIFT_MULTITURN)
    if (p->lift_mt) {
        int64_t raw = (PLANT_LIFT_RAW0 + (int64_t)llround((double)p->lift_count_sign * (p->lift_m - p->lift_m0) *
                                                          p->lift_cpm)) % 4096;
        uint16_t a = (uint16_t)(raw < 0 ? raw + 4096 : raw);
        in->abs_frame[1] = (uint16_t)((a << 4) | crc4_kth7801(a, p->lift_axis.crc));
    }
#endif
    in->abs_fresh[0] = in->abs_fresh[1] = true;
    in->abs_time_us[0] = in->abs_time_us[1] = in->now_us; /* acquired in this tick */
    for (int ch = 0; ch < DRIVE_CH_COUNT; ch++) {
        in->adc_raw[ch] = 0; /* no current, but that of wheels with a load or with friction */
        if (ch < 2 && (p->wheel_load || p->wheel_break[ch] > 0.0)) {
            in->adc_raw[ch] = (uint32_t)fmin(65535.0, p->wheel_amps[ch] * p->amps_to_raw);
        }
        in->nfault_low[ch] = p->nfault_low[ch];
    }
    in->adc_fresh = true;
}

bool plant_spi_start(plant *p, uint8_t ch, uint16_t tx, uint32_t tag)
{
    uint8_t addr = (uint8_t)((tx >> 8) & 0x3Fu);
    bool rd = (tx & 0x4000u) != 0;
    if (!rd && addr < PLANT_DRV_REGS) {
        p->regs[ch][addr] = (uint8_t)tx;
        if (addr == DRV8244_REG_COMMAND && (tx & 0x80u)) { /* CLR_FLT */
            p->nfault_low[ch] = false;
        }
    }
    p->spi_done = true;
    p->spi_ch = ch;
    p->spi_tag = tag;
    p->spi_rx = (uint16_t)(0xC000u | ((rd && addr < PLANT_DRV_REGS) ? p->regs[ch][addr] : 0));
    return true;
}

bool plant_spi_take(plant *p, uint8_t *ch, uint16_t *rx, uint32_t *tag)
{
    if (!p->spi_done) {
        return false;
    }
    p->spi_done = false;
    *ch = p->spi_ch;
    *rx = p->spi_rx;
    *tag = p->spi_tag;
    return true;
}

double plant_link_branch(const plant *p, int b, double q)
{
    int n = p->link_n[b], k = 0;
    while (k < n - 2 && q > p->link_q[b][k + 1]) {
        k++;
    }
    double q0 = p->link_q[b][k], q1 = p->link_q[b][k + 1], w0 = p->link_w[b][k], w1 = p->link_w[b][k + 1];
    return w0 + (w1 - w0) * (q - q0) / (q1 - q0);
}
