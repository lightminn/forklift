/* The vehicle model behind the firmware core's inputs (board design 9): first-order wheels, an
   integrating steering and lift, KTH7801 frames and DRV8244 SPI answers. One copy, two users:
   the host model endpoint (firmware/tools/mcu_model.c) and the MCU's HIL build
   (FW_BUILD=hil). Every value here is synthetic, none is a measured robot value. */
#ifndef FW_PLANT_H
#define FW_PLANT_H

#include <stdbool.h>
#include <stdint.h>

#include "fw/drive.h"

#define PLANT_DRV_REGS 0x0Eu

#define PLANT_LINK_MAX 8 /* drive-to-spot PR-A: points per steering-link branch */
#define PLANT_LINK_RANGE_RAD 0.54 /* the branches are checked over |q| <= this: the mechanism ends, +-30.32 deg */

typedef struct {
    /* Parameters (plant_init, from the drive configuration). */
    double wheel_full_rad_s; /* wheel speed a full duty settles at */
    int wheel_wiring[2];     /* L, R: the board's duty_sign -- a reversed motor turns the wheel against its output */
    int enc_wiring[2];       /* L, R: the board's encoder sign -- a reversed encoder counts down going forward */
    double counts_per_rev[2];
    abs_axis_config steer_axis, lift_axis;
#if defined(FW_CORE_LIFT_MULTITURN)
    /* lift L2a-1: with a lift_axis the lift frame is the multi-turn count -- raw = PLANT_LIFT_RAW0 + count_sign x
       counts_per_m x (lift_m - the start) -- and the lift moves at the applied duty x duty_sign[H] */
    bool lift_mt;
    double lift_cpm, lift_m0;
    int lift_count_sign, lift_duty_sign;
#endif
    /* State. */
    double wheel_rad_s[2], wheel_counts[2];
    double steer_rad, lift_m;
    /* real play PR-2b: a fixed steering dead band (host model only, 0 = none): steer_rad is the motor the KTH reads,
       steer_wheel_rad the wheel, held within [steer_rad - steer_play_up, steer_rad + steer_play_down] */
    double steer_play_up, steer_play_down, steer_wheel_rad;
    /* drive-to-spot PR-A (host model only, link_n 0 = none): a loose link as two branches over the motor angle --
       the wheel held within [up(steer_rad), down(steer_rad)], each a table of link_n[b] points (q strictly increasing,
       linear between, the end segments' slope beyond); replaces the fixed play when set */
    int link_n[2];
    /* with a link: the encoders roll on the wheel angle's path -- the mean wheel speed split by tan(wheel) / base x
       track / 2 (left slower turning left); the logged wheel speeds stay the motors' own */
    double link_track_m, link_wheelbase_m, link_enc_k_bias; /* + an encoder curvature bias (1/m): the residual the
                                                               rolls showed between encoders and gyro */
    double link_q[2][PLANT_LINK_MAX], link_w[2][PLANT_LINK_MAX];
    /* the steering drive's dry friction (host model only, 0 = none), duty: [0] holds a motion up (left), [1] down --
       duty inside it moves nothing, beyond it the rest does; x steer_fric_roll while the wheels roll */
    double steer_fric[2], steer_fric_roll;
    /* the drive wheels' dry friction (host model only, 0 = none), duty: a standing wheel turns only from wheel_break[i]
       on (L, R), a turning one loses wheel_drag of its duty and stands again once what is left drives it no more */
    double wheel_break[2], wheel_drag;
    /* the drive wheels under load (host model only, wheel_load false = the plain first-order wheels): duty that friction
       takes from a turning wheel, and more of it (wheel_extra) from load_at to load_at + load_len of the wheels' mean
       travel (rad). A wheel standing starts only over PLANT_WHEEL_STATIC x that; the motor's current is read by the ADC */
    bool wheel_load;
    bool wheel_together; /* the floor holds them to each other: they turn and stand as one, by the mean of their duties and frictions */
    /* ... with some give (dry friction, host model only, 0 = none): the wheel pushed the harder counts on past the other,
       by this much of the two free wheels' difference, while they turn -- without it the board's two PIs, asked for a
       bend's two speeds the model's bend is not exactly, wind up against each other without end */
    double wheel_give;
    double wheel_run[2], wheel_extra[2], load_at, load_len, wheel_travel, wheel_amps[2], amps_to_raw;
    double wheel_stands_rad_s; /* slower than this under less than its break, a wheel with friction stands */
    /* a block one of the forks met (host model only, under wheel_load): from wall_at on (rad of the wheels' mean signed
       travel) wall_duty more in the direction wall_dir they went when it was met; gone once they are 0.4 rad back from it */
    double wall_duty, wall_at, wheel_roll;
    int wall_dir; /* 0: none */
    int enc_flip; /* wheel whose counts run against its motion, -1 none */
    int enc_frozen; /* wheel whose counts never move (no encoder fitted), -1 none */
    uint8_t regs[DRIVE_CH_COUNT][PLANT_DRV_REGS];
    bool nfault_low[DRIVE_CH_COUNT];
    bool spi_done;
    uint8_t spi_ch;
    uint32_t spi_tag;
    uint16_t spi_rx;
} plant;

/* Full duty reaches 1.25 x the configured wheel limit; time constants and rates below. */
/* drive-to-spot PR-A: a steering-link branch (0 up, 1 down) at motor angle q */
double plant_link_branch(const plant *p, int b, double q);

#define PLANT_WHEEL_TAU_S 0.05
#define PLANT_WHEEL_STANDS_RAD_S 0.01 /* wheel_stands_rad_s unless told */
/* the truck's drive motors as its record of 2026-12-22 has them (docs/plans/2026-12-23-wheel-stall-assist.md): the duty
   a wheel's speed takes (per rad/s) and the current of the duty left over (A per duty) */
#define PLANT_WHEEL_BACK_DUTY 0.065
#define PLANT_WHEEL_A_PER_DUTY 35.6
#define PLANT_WHEEL_STATIC 1.1
#define PLANT_STEER_RAD_S_PER_DUTY 1.0
#define PLANT_ROLL_RAD_S 0.1 /* the wheels' mean speed over this rolls (steer_fric_roll) */
#define PLANT_LIFT_M_S_PER_DUTY 0.1
#define PLANT_LIFT_RAW0 2048 /* lift L2a-1: the multi-turn lift's raw angle at the start (clear of 0x0000) */

/* Wheels at rest, steering and lift at zero held 1 % inside their configured ranges, every driver
   with a latched fault until CLR_FLT (as DRV8244 wakes). */
void plant_init(plant *p, const drive_config *c);

/* Advance by dt seconds under the outputs the core computed (DRVOFF high = no drive). */
/* A block is met now, by wheels that turn (wall_duty). */
void plant_meet_wall(plant *p);
void plant_step(plant *p, const drive_outputs *out, double dt);

/* The inputs a board would read now: encoder counters, KTH frames, ADC (zero current), nFAULT. */
void plant_inputs(const plant *p, drive_inputs *in);

/* A KTH7801 frame for a joint position under an axis configuration (the inverse of
   abs_axis_update). */
uint16_t plant_kth_frame(double joint, const abs_axis_config *axis);

/* DRV8244 SPI: writes land in the register model (CLR_FLT releases nFAULT), reads return
   0xC0 status with the register. One transaction in flight, answered on the next take. */
bool plant_spi_start(plant *p, uint8_t ch, uint16_t tx, uint32_t tag);
bool plant_spi_take(plant *p, uint8_t *ch, uint16_t *rx, uint32_t *tag);

#endif
