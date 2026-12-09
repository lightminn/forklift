/* Lift L2a-1 (plan 2.7): the plant as the HIL image and the host model build it with FW_CORE_LIFT_MULTITURN. With a
   lift_axis its lift frame is the multi-turn count and the lift moves at the applied duty x duty_sign[H], so the model
   and the board agree whatever the measured signs; without one it is the abs_axis plant. */
#include <math.h>
#include <string.h>

#include "fw/kth_turns.h"
#include "fw_test.h"
#include "plant.h"

#if !defined(FW_CORE_LIFT_MULTITURN)
#error "this test must be built with FW_CORE_LIFT_MULTITURN"
#endif

static drive_config config(int count_sign, int duty_sign)
{
    drive_config c;
    memset(&c, 0, sizeof c);
    c.max_wheel_rad_s = 10.0f;
    c.wheel[0].counts_per_rev = c.wheel[1].counts_per_rev = 4096;
    c.lift = (abs_axis_config){.crc = KTH_CRC_G704_BYTES, .zero_offset_rad = 3.14159265f, .sign = 1,
                               .sensor_per_joint = 10.0f, .min_joint = -0.01f, .max_joint = 0.25f, .invalid_limit = 3};
    c.steer = c.lift;
    c.lift_axis = (lift_axis_config){.counts_per_m = 16384.0f, .count_sign = (int8_t)count_sign, .min_m = -0.01f,
                                     .max_m = 0.25f};
    for (int ch = 0; ch < DRIVE_CH_COUNT; ch++) {
        c.duty_sign[ch] = 1;
    }
    c.duty_sign[DRIVE_CH_H] = (int8_t)duty_sign;
    return c;
}

static uint16_t raw_of(uint16_t frame)
{
    return (uint16_t)(frame >> 4);
}

static void lift_frames_follow_the_count_and_the_signs(void)
{
    for (int cs = 1; cs >= -1; cs -= 2) {
        for (int ds = 1; ds >= -1; ds -= 2) {
            drive_config c = config(cs, ds);
            plant p;
            plant_init(&p, &c);
            drive_inputs in;
            memset(&in, 0, sizeof in);
            plant_inputs(&p, &in);
            CHECK_EQ_U(raw_of(in.abs_frame[1]), PLANT_LIFT_RAW0);
            drive_outputs out;
            memset(&out, 0, sizeof out);
            out.duty[DRIVE_CH_H] = (float)ds * 0.5f; /* the logical up duty after the board's sign */
            for (int i = 0; i < 1000; i++) {
                plant_step(&p, &out, 0.001);
            }
            CHECK(fabs(p.lift_m - 0.05) < 1e-9); /* 0.5 x 0.1 m/s x 1 s: up whatever the signs */
            plant_inputs(&p, &in);
            int32_t want = (PLANT_LIFT_RAW0 + cs * 819) % 4096; /* 0.05 m x 16384 = 819.2 counts */
            CHECK_EQ_U(raw_of(in.abs_frame[1]), (uint16_t)(want < 0 ? want + 4096 : want));
        }
    }
}

static void without_a_lift_axis_the_abs_plant(void)
{
    drive_config c = config(1, 1);
    c.lift_axis = (lift_axis_config){0};
    plant p;
    plant_init(&p, &c);
    CHECK(!p.lift_mt);
    drive_inputs in;
    memset(&in, 0, sizeof in);
    plant_inputs(&p, &in);
    CHECK_EQ_U(in.abs_frame[1], plant_kth_frame(p.lift_m, &c.lift));
}

int main(void)
{
    lift_frames_follow_the_count_and_the_signs();
    without_a_lift_axis_the_abs_plant();
    return FW_TEST_RESULT();
}
