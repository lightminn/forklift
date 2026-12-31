/* MCU model endpoint (sim-to-real plan P0-7): the firmware core (fw_app) on a fake board, in real
   time at 1 kHz, speaking mcu-link/2 over a tty (a pty slave in the tests). Host-only: it drives no
   hardware. Vehicle values come from the generated vehicle_config.h (tools/real_vehicle_header.py);
   every other drive_config value is synthetic, not a hardware value.

   usage: mcu_model (--link PATH | --link-fd N) [--boot-id N] [--duration-ms N] [--fault-at-ms N] [--estop-at-ms N]
                    [--estop-release-ms N] [--silent-at-ms N]
                    [--hand-turn-wheel 0|1 --hand-turn-revs N --hand-turn-ms T
   --hand-turn-duration-ms D]
                    [--commission-build 1 [--commission-time-ms N] [--commission-single 1 | --bench 1]]
                    [--outputs-locked 1] [--estop-waived 1] [--battery-adc N]
                    [--encoder-sign-flip 0|1] [--encoder-frozen 0|1] [--encoder-test-thresholds 1]
                    [--stop-grace-ms N] [--lift-turns STEP:GAP]
                    [--lift-open UP:DOWN[:DELAY_MS[:HELD_A[:FLOOR_MS]]]] [--lift-wired-reverse 1]
   --link-fd N: an inherited open fd instead of a path (the rehearsal bench passes the pty master).
   --fault-at-ms: nFAULT L goes low then and stays low until the core sends CLR_FLT.
   --silent-at-ms: from then the model neither reads nor writes the link (host silence detection
   only; it is not an IWDG and proves nothing about output cut-off).
   --hand-turn-*: a known encoder trajectory independent of the drive (bring-up tool 1's CPR test):
   from T ms the wheel's counts advance by N wheel revolutions at an even rate over D ms, forward
   rolling, whatever the outputs.
   --commission-build 1: an FW_COMMISSION build (COMMISSION only; synthetic duty limit 0.15 and time
   limit 2000 ms, the plan's proposals, or --commission-time-ms). --outputs-locked 1: the
   outputs_locked build bit (the model's plant still follows the outputs the core computes).
   --estop-waived 1: no e-stop input and the waiver, as the truck's image (2026-12-23): STATE carries estop_unwired.
   --battery-adc N: the board's battery reading in every STATE (0, the default: none).
   --commission-single 1: the fw-single image (partial-parts plan 2026-11-25 PR-B): an open
   commissioning model with one axis per arming; the product string ends " lim=lr1 sa1".
  --bench 1: the bench image (bench console plan A1, mcu-link contract 8): an open commissioning model that takes
  BENCH_SET/BENCH_ARM (one run per arming) and sends a BENCH_STATE with every STATE; the board's product string ends
  " lim=lr1 bench10" (bench10: the progress-watch bypass bit, user 2026-11-30; bench9: the KTH-invalid bit), and says that whole product on its first
  stdout line ("product: ...", plan 4.5 A1c decision 2) so a host never gives an old model binary a product it cannot
  speak. The model has no connection changes (no link_conn). The model links the bench core even without
  --bench, so there a bench frame (0x06-0x08) reaches the core as wrong_build where a non-bench board drops it as an
  unknown type (rx_errors); the bench types' unknown-ness is held by test_link_nobench, not by this model.
  --lift-turns STEP_PER_MS:GAP_US (a test allowance): the lift multi-turn counter's speed and gap bounds in place of
  vehicle.yaml lift step_per_ms / gap_us. The model ticks on this host's wall clock, so a host stall longer than the
  gap loses the count and raises the lift epoch -- a loaded test host, not the MCU's 1 kHz tick; a run that needs the
  epoch to hold (a row 4b approval is bound to it) gives a gap longer than any stall, with a speed bound low enough
  for the core's check (step x gap within 1536 counts) and above the plant's lift (0.1 m/s a unit duty, about 0.65
  counts a ms at 10 rad/m). The late bound is unchanged; fw_app_init refuses a pair the core would.
  --kth-start-raw M,H: the KTH raw angles (0..4095) of M and H at their joint zero (each axis's zero offset; default 2048), so a
  distance run can start on a non-zero frame (bench console plan 4.2 A1b-1b). --kth-zero-at-ms AXIS:MS (AXIS M or
  H): from MS on, that axis's reported KTH frame is 0x0000 (a MISO stuck low) while the plant goes on moving; the
  real position is in --axis-log.
  --encoder-read-fail-armed W:MS:N: the same, MS after the first accepted BENCH_ARM.
  --kth-invalid-at-ms AXIS:MS[:N] (AXIS M or H; bench9, plan 4.6 decision 7): from MS on, for N ms (every ms after
  when N is left out), that axis's KTH frames are not fresh -- the core's absolute axis turns invalid after its
  invalid_limit ticks (a sensor gone, not the stuck-low 0x0000 of --kth-zero-at-ms, which is a valid frame).
  --kth-invalid-armed AXIS:MS[:N]: the same, MS after the first accepted BENCH_ARM. Both may be given more than once
  (up to 4 in all, e.g. M and H together; teleop degraded parts plan 3.3).
  --wheel-current-at-ms CH:MS:A (CH L, R, M or H; repeatable, up to 4): from MS on, that channel's current sense reads
  A amperes (the plant's own is 0) -- an overcurrent injection for the stop paths (teleop degraded parts plan 3.3).
  --lift-soft-floor BELOW:SOFT:STALL[:CREEP] (the lift homing's plastic bottom, user 2026-12-03): the lift starts at
  0.1 m (room to descend) and BELOW lift-KTH counts under it meets a resistance growing with the press x (counts past
  it): going down it moves only CREEP + (1 - CREEP) x exp(-x/SOFT) of the duty's travel (slowing toward CREEP, 0 by
  default, never to 0), and the H current -- otherwise 0 -- is |duty| x (3 + (STALL - 3) x (1 - exp(-x/SOFT))) A,
  |duty| x 3 A off the floor (STALL in A per unit duty).
  --lift-open UP:DOWN[:DELAY_MS] (the lift by drive time, docs/plans/2026-12-17-lift-by-drive-time.md 4): the forks' own
  speeds in m/s at a raise of 0.15 and a lowering of 0.06 duty, in proportion to the duty, from DELAY_MS after the
  motor starts; they stop on the floor (the start height), where a lowering's H current reads HELD_A (0 by default;
  the truck 2026-12-21 at duty 0.6: 5.4 A), and which they leave FLOOR_MS after a raise began (the slack wound off there; 0 by
  default, 320 on the truck). --lift-wired-reverse 1: the motor wired the other way, as lift_timed.yaml's
  reverse: a raising duty lowers them.
  --lift-touch FREE_A:RISE_MS[:SOFT_MS] (with --lift-open): the H current is FREE_A while the forks run and climbs from 1 A
  to HELD_A in RISE_MS once something holds them, as long as they are pressed (the truck 2026-12-29: 0.6 A, 1 to 5.2 A in
  0.26 s on the floor); on --lift-platform it first climbs from 1.2 to 1.9 A over SOFT_MS (0.25 s there), kept over a pause.
  --lift-top M (with --lift-open): the forks stand at their upper end M above the floor, where a raising reads HELD_A too.
  --lift-platform HIGH:FILE (with --lift-open): while FILE is there, forks let down from above stand HIGH m up, as on the floor.
  --encoder-read-fail W:MS:N (bench image): wheel W's stable reads fail for N ticks from MS on -- the core sees
  the board's read report with that wheel not fresh and the last good value (bench console plan 4.5 A1c decision 4).
   --encoder-sign-flip W: wheel W's counts run against its motion (a wrong encoder sign for the
   commissioning tool's tests). --encoder-frozen W[:MS]: wheel W's counts never move (a wheel with no encoder
   fitted, design 2026-11-25-bench-commission-limits 4); with MS they stop at their value at MS ms (an encoder lost
   mid-drive); repeatable, so both wheels may freeze (teleop degraded parts plan 3.3).
   --encoder-test-thresholds 1: stuck/polarity judged from duty 0.05
   within 100-300 ms, so a commissioning-limited duty can raise the bits. --stop-grace-ms: the
   STOPPING length and so the commissioning re-arm hold (default 100; the board's is 300).
   Real HIL 6a (docs/design/2026-11-20-real-hil-6a.md 1, 6): --hil-plant 1 sets the hil_plant and outputs_locked
   build bits together (the core refuses one without the other, and either with a commissioning build).
   --state-silent-at-ms N --state-silent-ms D: from N for D ms no STATE is written while frames are still read and
   handled (a host-side receive cut; unlike --silent-at-ms, a DISARM sent then is taken; STATEs queued before it are
   dropped, none goes out in it). --state-silent-moving-ms N in place of the -at-ms: N ms after the wheels first turn (a
   run whose plan takes 8 to 25 s, by the host's load). --accept-log PATH: each frame the core handled (the core's own frame_handled hook,
   at the frame, with the core's own read budget) is a line "MCU-us seq kind verdict prior-mode prior-expiry-us boot-id host-mono-ns"
   (verdict "accepted", "rejected:<reason>", "handled" for CLEAR_FAULTS, "ignored"; expiry -1 when none). A frame
   cut mid-way at a STATE cut is dropped and the poison (0x01 x 96, 0x00) goes before the first STATE after it.
   --short-write-at-ms N (a test injection): from N the next write sends 10 bytes, then EAGAIN until a STATE cut.
   --axis-log PATH:
   each tick a line "MCU-us wall-gap-ns mode lift-m steer-rad wheel-L wheel-R host-mono-ns pushed" (the plant's own
   values, rad/s; host-mono-ns this host's CLOCK_MONOTONIC at the tick; pushed 1 on the tick a SIGUSR1 push of
   --axis-push-lift-m / --axis-push-steer-rad was applied in, else 0); with --steer-play a 10th field, the plant's
   wheel steering angle.
   SIGUSR2 (a test injection): the drive wheels stand, whatever the duty, until the next SIGUSR2 (--wheel-wall: see there).
   --steer-play UP:DOWN[:W0] (real play PR-2b, docs/plans/2026-12-12-real-play-compensation.md section 6): a fixed
   steering dead band -- the KTH reads the motor, the wheel stays within [motor - UP, motor + DOWN] and starts W0 off
   the motor (-UP <= W0 <= DOWN; 0 <= UP, DOWN < 0.5 rad).
   --steer-link UP/DOWN (drive-to-spot PR-A, docs/plans/2026-12-22-drive-to-spot.md 3): a loose link as two branches,
   each "q:w,q:w,..." (rad, 2-8 points, q and w strictly increasing, linear between and beyond the ends, UP <= DOWN
   over the mechanism (|q| <= 0.54 rad), each option once, the geometry only with a link): the wheel stays
   within [UP(motor), DOWN(motor)] and starts on DOWN; not with --steer-play. The encoders then roll on the wheel's
   path: the mean wheel speed split by tan(wheel) / WHEELBASE x TRACK / 2 (--steer-link-geometry TRACK:WHEELBASE[:BIAS],
   default 0.53:0.66:0, BIAS an encoder curvature bias in 1/m); the logged wheel speeds stay the motors' own.
   --steer-friction LEFT:RIGHT[:ROLL]: the steering drive's dry friction in duty (0 <= each < 1; LEFT holds a motion up,
   RIGHT down; x ROLL, 0..1, default 1, while the wheels roll). The motor then stops short of its command by
   friction / kp, as the truck's did standing on 2026-12-21; the steering loop takes the real board's gain (kp 5,
   whole duty) with it, so the shortfall is the board's.
   --wheel-friction LEFT:RIGHT[:DRAG[:STANDS]]: the drive wheels' dry friction in duty (0 < each < 1): a standing wheel
   turns only from its own duty on (the truck's: 0.04-0.08, docs/validation/2026-12-22-low-speed-start/README.md), a
   turning one loses DRAG of it (0..the lesser of the two, default 0.03) and stands again slower than STANDS rad/s
   (0 < STANDS <= 1, default 0.01) under less than its own duty: the truck's stop dead from 20-40 mm/s (0.15-0.3 rad/s)
   with 0.055-0.076 left (2026-12-23 hand survey). The wheel PI takes the real board's gains and duty slew with it, so a
   start takes as long as the board's.
   --wheel-load FL:FR:EL:ER:AT:LEN: the drive wheels under friction (plant.h wheel_load): FL, FR the duty it takes from a
   turning left / right wheel, EL, ER more of it from AT to AT + LEN of the wheels' mean travel (rad, both ways added);
   the ADC then reads the two motors' currents.
   --wheel-together 1 (with --wheel-load or --wheel-friction): the two wheels turn and stand as one, as on the floor (the truck's own starts,
   16 legs of 2026-12-21 and 22: at most 4 mm between them).
   --wheel-give G (with --wheel-friction and --wheel-together 1): the floor holds them with some give (plant.h wheel_give).
   --wheel-wall D (with --wheel-load): on SIGUSR2 a fork meets a block: D more duty to go on the way the wheels turn then
   (0 < D < 1), none to go back; it is gone 0.4 rad back.
   --catch-up-ms N (0, the default: none): cycles a busy host kept the model from are run when it wakes, each at its own
   ms, when it is no more than N ms late; later than that they are skipped, a gap the core sees. The truck's own board was
   never late (2026-12-22 to 24, 300 min of STATEs 10.0 ms apart), the model on a loaded node was, by 29-33 ms.
   What came over the link meanwhile is read once it has caught up, never in a cycle before it was sent: keep N well under
   a DRIVE's validity.
   --steer-start-rad Q: the steering motor starts at Q (inside the joint range), a link's wheel on DOWN there.
   It ends with the process that started it: a test that is killed cleans nothing up (one was still running 7 h later). */
#define _DEFAULT_SOURCE /* cfmakeraw, clock_nanosleep */
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

#include "fw/app.h"
#include "fw/bench_pwm.h"
#include "plant.h"
#include "vehicle_config.h"

#define TWO_PI 6.28318530717958647692
#define TX_CAP 4096u

typedef struct {
    int fd;
    uint64_t t0_ns, now_ns;
    plant p; /* the shared vehicle model (firmware/plant, board design 9) */
    drive_outputs out;
    uint8_t tx[TX_CAP];
    size_t tx_len;
    long fault_at_ms, estop_at_ms, estop_release_ms, silent_at_ms;
    long battery_adc;
    long hand_wheel, hand_revs, hand_at_ms, hand_duration_ms;
    bool fault_fired;
    long state_silent_at_ms, state_silent_ms; /* 6a: STATE writes withheld in [at, at + ms) */
    long state_silent_moving_ms; /* the same, at from the wheels' first turn (-1: none) */
    FILE *accept_log, *axis_log;              /* 6a: per frame / per tick records */
    bool log_failed;                          /* 6a-2b (design 10.8): a log write, flush or close failed -> exit 4 */
    bool was_state_silent;
    bool behind; /* this cycle is one caught up (--catch-up-ms), a whole ms or more before the host's now */
    bool tx_mid; /* the last flush stopped inside a frame (its delimiter not yet out) */
    bool resync_after_cut; /* a frame was cut mid-way at a STATE cut: the poison goes first when it ends */
    long short_write_at_ms; /* test injection (see --short-write-at-ms) */
    bool short_written;
    int kth_zero_axis; /* --kth-zero-at-ms: 0 M, 1 H, -1 none */
    long kth_zero_at_ms;
    bool bench; /* --bench: the bench image's output rule and report; other builds keep the plant on the duty */
    bench_pwm_model pwm; /* bench7: the board's output rule and report (plan 4.3 A1b-2 decision 6) */
    int read_fail_wheel;  /* bench8 --encoder-read-fail W:MS:N: wheel W's reads fail for N ticks from MS (-1 none) */
    long read_fail_at_ms, read_fail_ticks;
    bool read_fail_armed; /* --encoder-read-fail-armed: MS counts from the first bench arming, not the start */
    long armed_at_ms;     /* the first BENCH_ARM accepted, -1 none yet */
    int kinv_n;           /* bench9 --kth-invalid-at-ms / -armed entries (repeatable) */
    int kinv_axis[4];     /* 0 M, 1 H */
    long kinv_at_ms[4], kinv_ms[4]; /* from, for (-1: on and on) */
    bool kinv_armed[4];
    long frozen_at_ms[2]; /* --encoder-frozen W[:MS]: wheel W's counts stop at MS (-1 never) */
    bool frozen_have[2];
    uint16_t frozen_hw[2];
    int cur_n;            /* --wheel-current-at-ms entries */
    int cur_ch[4];
    long cur_at_ms[4];
    double cur_a[4];
    drive_outputs applied; /* what that rule wrote: the plant moves on it */
    bool soft_on;          /* --lift-soft-floor */
    double open_up, open_down, open_delay_ms, open_on_ms, open_floor; /* --lift-open; open_up 0: off */
    double top_m;             /* --lift-platform; 0: none */
    const char *top_file;
    unsigned top_n;
    bool top_there;
    double open_slack_ms, open_wound_ms; /* --lift-open: raised so long from the floor before they leave it; so far */
    double stop_m;         /* --lift-top: the forks' upper end above the floor; 0: none */
    double touch_free_a, touch_rise_ms, touch_soft_ms, held_ms, soft_ms; /* --lift-touch; how long held so far, and on the platform */
    bool on_top;           /* held by the platform, not the floor */
    double open_held_a;    /* --lift-open: the H current of a lowering that stands on the floor */
    bool open_reverse, open_held; /* --lift-wired-reverse; standing on the floor under a lowering duty now */
    bool steer_play;       /* --steer-play: the axis log's 10th field is the plant's wheel */
    double soft_floor_m, soft_m, soft_stall; /* the floor (lift m), the softness (m), A per unit duty at full press */
    double soft_creep;     /* the share of the travel the plastic never takes away */
    double lift_cpm;       /* lift KTH counts per lift metre */
} board;

static board B;
static volatile sig_atomic_t stop_requested;
static volatile sig_atomic_t push_requested; /* 6a-2b: SIGUSR1 -- push the plant's axes once (a test injection) */
static volatile sig_atomic_t wheels_blocked; /* SIGUSR2 -- something holds the drive wheels until the next one */
static volatile sig_atomic_t wall_requested; /* SIGUSR2 under --wheel-wall, in place of the above */
static double push_lift_m, push_steer_rad;   /* --axis-push-lift-m / --axis-push-steer-rad */
static double push_lift_left; /* lift L2a-1: the multi-turn lift's push still to apply */

static void on_term(int sig)
{
    (void)sig;
    stop_requested = 1;
}

static void on_push(int sig)
{
    (void)sig;
    push_requested = 1;
}

static void on_block(int sig)
{
    (void)sig;
    wheels_blocked = !wheels_blocked;
}

static void on_wall(int sig)
{
    (void)sig;
    wall_requested = 1;
}

static uint64_t mono_ns(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000u + (uint64_t)ts.tv_nsec;
}

static long elapsed_ms(void)
{
    return (long)((B.now_ns - B.t0_ns) / 1000000u);
}

static bool silent(void)
{
    return B.silent_at_ms >= 0 && elapsed_ms() >= B.silent_at_ms;
}

static bool state_silent(void)
{
    long t = elapsed_ms();
    return B.state_silent_at_ms >= 0 && t >= B.state_silent_at_ms &&
           t < B.state_silent_at_ms + B.state_silent_ms;
}

/* ---- HAL ---------------------------------------------------------------------------- */
static uint32_t hal_now(void *ctx)
{
    (void)ctx;
    return (uint32_t)((B.now_ns - B.t0_ns) / 1000u);
}

static void hal_read(void *ctx, drive_inputs *in)
{
    (void)ctx;
    if (B.fault_at_ms >= 0 && !B.fault_fired && elapsed_ms() >= B.fault_at_ms) {
        B.fault_fired = true;
        B.p.nfault_low[DRIVE_CH_L] = true;
    }
    plant_inputs(&B.p, in);
    if (B.soft_on) {
        /* the lift's current (the plant's own is 0): running, or pressing into the plastic */
        double x = fmax(0.0, B.soft_floor_m - B.p.lift_m), d = fabs(B.applied.drvoff[DRIVE_CH_H]
                                                                  ? 0.0 : (double)B.applied.duty[DRIVE_CH_H]);
        double a = d * (3.0 + (B.soft_stall - 3.0) * (1.0 - exp(-x / B.soft_m)));
        double raw = a / 4750.0 * 1000.0 / 3.3 * 65535.0; /* make_config's IPROPI gain, resistor and ADC */
        in->adc_raw[DRIVE_CH_H] = (uint16_t)fmin(65535.0, raw);
    }
    bool runs = B.touch_rise_ms > 0.0 && !B.applied.drvoff[DRIVE_CH_H] && B.applied.duty[DRIVE_CH_H] != 0.0f;
    if ((B.open_held && B.open_held_a > 0.0) || runs) {
        double a = B.open_held_a;
        if (B.touch_rise_ms > 0.0) {
            a = !B.open_held ? B.touch_free_a : B.on_top && B.soft_ms < B.touch_soft_ms ? 1.2 + 0.7 * B.soft_ms / B.touch_soft_ms
                : 1.0 + (B.open_held_a - 1.0) * fmin(1.0, B.held_ms / B.touch_rise_ms);
        }
        double raw = a / 4750.0 * 1000.0 / 3.3 * 65535.0; /* as above */
        in->adc_raw[DRIVE_CH_H] = (uint16_t)fmin(65535.0, raw);
    }
    long t = elapsed_ms();
    if (B.kth_zero_axis >= 0 && t >= B.kth_zero_at_ms) {
        in->abs_frame[B.kth_zero_axis] = 0x0000u; /* stuck low: the plant moves on, the frame says 0 */
    }
    for (int k = 0; k < B.kinv_n; k++) {
        /* elapsed times only, never a sum of two user values (Codex A2 impl r2-r3 P3) */
        long base = B.kinv_armed[k] ? B.armed_at_ms : 0;
        long since = base < 0 ? -1 : t - base;
        if (since >= B.kinv_at_ms[k] && (B.kinv_ms[k] < 0 || since - B.kinv_at_ms[k] < B.kinv_ms[k])) {
            in->abs_fresh[B.kinv_axis[k]] = false; /* no fresh frame: the sensor gone (plan 4.6 decision 7) */
        }
    }
    for (int i = 0; i < 2; i++) {
        if (B.frozen_at_ms[i] >= 0 && t >= B.frozen_at_ms[i]) {
            if (!B.frozen_have[i]) {
                B.frozen_have[i] = true;
                B.frozen_hw[i] = B.frozen_at_ms[i] == 0 ? 0u : in->wheel_hw[i]; /* W alone: 0 from the start */
            }
            in->wheel_hw[i] = B.frozen_hw[i];
        }
    }
    for (int k = 0; k < B.cur_n; k++) {
        if (t >= B.cur_at_ms[k]) {
            double raw = B.cur_a[k] / 4750.0 * 1000.0 / 3.3 * 65535.0; /* make_config's IPROPI gain, resistor, ADC */
            in->adc_raw[B.cur_ch[k]] = (uint16_t)fmin(65535.0, raw);
        }
    }
    in->battery_adc = (uint16_t)B.battery_adc;
    in->estop_active = B.estop_at_ms >= 0 && t >= B.estop_at_ms &&
                       (B.estop_release_ms < 0 || t < B.estop_release_ms);
    /* bench7: an update event passes between every two calls here (20 kHz PWM, 1 kHz ticks); the frames are read
       in this call, so their bundle starts are now */
    if (B.bench) {
        in->abs_start_us[0] = in->abs_start_us[1] = in->now_us;
        in->abs_start_known[0] = in->abs_start_known[1] = true;
        bench_pwm_read(&B.pwm.t, true, hal_now(ctx), in);
        /* bench8 (plan 4.5 A1c decision 4): the wheel reads' report, as the board's; a failed read keeps the last
           successful value, as the board's HAL does */
        static uint16_t last_ok[2];
        static bool have_ok[2];
        in->wheel_report = true;
        for (int i = 0; i < 2; i++) {
            long from = B.read_fail_armed ? (B.armed_at_ms < 0 ? -1 : B.armed_at_ms + B.read_fail_at_ms)
                                          : B.read_fail_at_ms;
            bool fail = B.read_fail_wheel == i && from >= 0 && t >= from && B.read_fail_ticks > 0;
            in->wheel_fresh[i] = !fail || !have_ok[i];
            in->wheel_start_us[i] = in->now_us;
            if (in->wheel_fresh[i]) {
                last_ok[i] = in->wheel_hw[i];
                have_ok[i] = true;
            } else {
                in->wheel_hw[i] = last_ok[i];
            }
            if (fail && !in->wheel_fresh[i]) {
                B.read_fail_ticks--; /* only a failure really given (the first read has nothing to repeat) */
            }
        }
    }
}

static void hal_write(void *ctx, const drive_outputs *out)
{
    B.out = *out;
    B.applied = *out;
    if (!B.bench) {
        return; /* the HIL and the other images: the plant on the core's duty, as board_hal_hil.c */
    }
    bench_pwm_model_apply(&B.pwm, out, true, hal_now(ctx));
    for (int ch = 0; ch < DRIVE_CH_COUNT; ch++) {
        B.applied.duty[ch] = (float)B.pwm.t.w[ch] / (float)BENCH_PWM_TOP; /* a reversal's brake, a rounded 0 */
    }
}

static size_t hal_link_read(void *ctx, uint8_t *buf, size_t cap)
{
    (void)ctx;
    if (silent() || B.behind) {
        return 0; /* behind: --catch-up-ms, what came meanwhile was sent later than this cycle */
    }
    ssize_t n = read(B.fd, buf, cap);
    return n > 0 ? (size_t)n : 0;
}

static bool hal_link_write(void *ctx, const uint8_t *frame, size_t len)
{
    (void)ctx;
    if (silent() || state_silent()) {
        return true; /* swallowed: the host sees silence */
    }
    if (B.tx_len + len > TX_CAP) {
        return false; /* whole frame or nothing */
    }
    memcpy(B.tx + B.tx_len, frame, len);
    B.tx_len += len;
    return true;
}

static void flush_tx(void)
{
    while (B.tx_len > 0) {
        size_t want = B.tx_len;
        if (B.short_write_at_ms >= 0 && elapsed_ms() >= B.short_write_at_ms) {
            /* --short-write-at-ms (a test injection): 10 bytes once, then EAGAIN until a STATE cut starts */
            if (B.short_written) {
                return;
            }
            want = want < 10 ? want : 10;
        }
        ssize_t n = write(B.fd, B.tx, want);
        if (n < 0) {
            if (errno == EINTR) {
                continue;
            }
            return; /* EAGAIN or a closed peer: keep the bytes, try next tick */
        }
        if (n == 0) {
            return; /* no progress: the buffer and tx_mid stay as they are */
        }
        if (B.short_write_at_ms >= 0 && elapsed_ms() >= B.short_write_at_ms) {
            B.short_written = true; /* only once bytes really went out */
        }
        B.tx_mid = B.tx[n - 1] != 0;
        memmove(B.tx, B.tx + n, B.tx_len - (size_t)n);
        B.tx_len -= (size_t)n;
    }
}

static bool hal_spi_start(void *ctx, uint8_t ch, uint16_t tx, uint32_t tag)
{
    (void)ctx;
    return plant_spi_start(&B.p, ch, tx, tag);
}

static bool hal_spi_take(void *ctx, uint8_t *ch, uint16_t *rx, uint32_t *tag)
{
    (void)ctx;
    return plant_spi_take(&B.p, ch, rx, tag);
}

static void hal_kick(void *ctx)
{
    (void)ctx;
}

static void frame_handled(void *ctx, const link_msg *m, uint8_t prior_mode, int64_t prior_expiry_us,
                          const drive *after);

static const fw_hal HAL = {
    &B,           hal_now, hal_read, hal_write, hal_link_read, hal_link_write, hal_spi_start,
    hal_spi_take, hal_kick, frame_handled, 0};

/* ---- plant: the shared model, plus the host-only hand turn ------------------------------ */
static void step_plant(double dt)
{
    double lift0 = B.p.lift_m;
    if (wheels_blocked) { /* no duty turns them: the plant's own dry friction, past every duty for this step */
        double was[2] = {B.p.wheel_break[0], B.p.wheel_break[1]}, run[2] = {B.p.wheel_run[0], B.p.wheel_run[1]};
        B.p.wheel_break[0] = B.p.wheel_break[1] = 2.0;
        B.p.wheel_run[0] = B.p.wheel_run[1] = 2.0; /* --wheel-load's friction is this one (read under wheel_load alone) */
        B.p.wheel_rad_s[0] = B.p.wheel_rad_s[1] = 0.0;
        plant_step(&B.p, &B.applied, dt);
        B.p.wheel_break[0] = was[0];
        B.p.wheel_break[1] = was[1];
        B.p.wheel_run[0] = run[0];
        B.p.wheel_run[1] = run[1];
    } else {
        plant_step(&B.p, &B.applied, dt);
    }
    if (B.open_up > 0.0) {
        double d = B.p.lift_m - lift0; /* the plant's own step: which way, and how hard */
        double duty = (B.open_reverse ? -d : d) / (PLANT_LIFT_M_S_PER_DUTY * dt);
        B.open_on_ms = d != 0.0 ? B.open_on_ms + dt * 1000.0 : 0.0;
        B.p.lift_m = lift0;
        bool stands = duty > 0.0 && lift0 <= B.open_floor;
        B.open_wound_ms = stands ? B.open_wound_ms + dt * 1000.0 : duty != 0.0 ? 0.0 : B.open_wound_ms;
        if (B.open_on_ms > B.open_delay_ms && (!stands || B.open_wound_ms > B.open_slack_ms)) {
            B.p.lift_m += (duty > 0.0 ? duty / 0.15 * B.open_up : duty / 0.06 * B.open_down) * dt;
        }
        double floor_m = B.open_floor;
        if (B.top_m > 0.0 && B.top_n++ % 10 == 0) {
            B.top_there = access(B.top_file, F_OK) == 0;
        }
        if (B.top_there && lift0 >= B.open_floor + B.top_m - 1e-9) { /* the blades came over it from above */
            floor_m += B.top_m;
        }
        B.p.lift_m = fmax(floor_m, B.p.lift_m);
        if (B.stop_m > 0.0) {
            B.p.lift_m = fmin(B.open_floor + B.stop_m, B.p.lift_m);
        }
        B.open_held = (duty < 0.0 && B.p.lift_m <= floor_m)
                      || (duty > 0.0 && B.stop_m > 0.0 && B.p.lift_m >= B.open_floor + B.stop_m);
        B.on_top = B.open_held && duty < 0.0 && floor_m > B.open_floor;
        if (B.on_top && B.soft_ms < B.touch_soft_ms) {
            B.soft_ms += dt * 1000.0;
        } else {
            B.held_ms = B.open_held ? B.held_ms + dt * 1000.0 : 0.0;
        }
        if (floor_m <= B.open_floor || B.p.lift_m > floor_m + 1e-9) {
            B.soft_ms = 0.0; /* off it again */
        }
    }
    if (B.soft_on && B.p.lift_m < lift0 && B.p.lift_m < B.soft_floor_m) {
        /* going down into the plastic: only exp(-x/SOFT) of this step's travel */
        double x = fmax(0.0, B.soft_floor_m - lift0);
        B.p.lift_m = lift0 + (B.p.lift_m - lift0) * (B.soft_creep + (1.0 - B.soft_creep) * exp(-x / B.soft_m));
    }
    if (B.hand_wheel >= 0 && B.hand_wheel < 2 && B.hand_duration_ms > 0) {
        /* A hand turn: counts only, the modelled rate untouched. Only the part of this step inside the
           turn's window counts, so the total is exactly hand_revs turns whatever the steps' phase. */
        double t1 = (double)(B.now_ns - B.t0_ns) / 1e6, t0 = t1 - dt * 1000.0;
        double lo = (double)B.hand_at_ms, hi = lo + (double)B.hand_duration_ms;
        double in_ms = fmin(t1, hi) - fmax(t0, lo);
        if (in_ms > 0.0) {
            const int w = (int)B.hand_wheel;
            B.p.wheel_counts[w] +=
                B.p.counts_per_rev[w] * (double)B.hand_revs * in_ms / (double)B.hand_duration_ms;
        }
    }
}

static drive_config make_config(bool commission, long commission_time_ms, bool locked,
                                bool enc_test, long stop_grace_ms)
{
    drive_config c;
    memset(&c, 0, sizeof c);
    c.period_us = 1000;
    c.command_timeout_ms = 200;
    c.stop_grace_ms = (uint32_t)stop_grace_ms;
    c.driver_retry_ms = 50;
    c.driver_wake_us = 1000;
    c.spi_timeout_us = 3000;
    c.status_poll_ms = 10;
    c.overrun_limit = 50; /* a loaded host must not fault the model on scheduling jitter */
    c.adc_invalid_limit = 5;
    c.wheel[0] =
        (wheel_enc_config){.counts_per_rev = FW_WHEEL_COUNTS_PER_REV_L, .window = 5, .sign = FW_WHEEL_COUNT_SIGN_L};
    c.wheel[1] =
        (wheel_enc_config){.counts_per_rev = FW_WHEEL_COUNTS_PER_REV_R, .window = 5, .sign = FW_WHEEL_COUNT_SIGN_R};
    c.wheel_pi = (pi_config){
        .kp = 0.05f, .ki = 0.5f, .kff = FW_WHEEL_KFF_DUTY_PER_RAD_S, .out_max = 1.0f};
    c.steer_pi = (pi_config){.kp = 4.0f, .out_max = 0.8f};
    c.lift_pi = (pi_config){.kp = 20.0f, .out_max = 0.8f};
    /* the joint zeros at raw 2048 unless --kth-start-raw names others: a 0x0000 at rest would read as a stuck-low
       line on a fresh boot (raw-0 rule, Codex raw-0 r1 P2-1) */
    c.steer = (abs_axis_config){.crc = KTH_CRC_G704_BYTES,
                                .zero_offset_rad = 3.14159265358979323846f,
                                .sign = 1,
                                .sensor_per_joint = 1.0f,
                                .min_joint = FW_STEER_MIN_RAD,
                                .max_joint = FW_STEER_MAX_RAD,
                                .invalid_limit = 3};
    c.lift = (abs_axis_config){.crc = KTH_CRC_G704_BYTES,
                               .zero_offset_rad = 3.14159265358979323846f,
                               .sign = 1,
                               .sensor_per_joint = 10.0f,
                               .min_joint = -0.01f,
                               .max_joint = 0.3f,
                               .invalid_limit = 3};
    c.steer_rate_max = 1.0f;
    c.lift_rate_max = 0.1f;
    c.max_wheel_rad_s = FW_MAX_WHEEL_RAD_S;
    c.open_loop_wheel_rad_s = 1.0f / FW_WHEEL_KFF_DUTY_PER_RAD_S; /* DEGRADE by hand: up to the full duty (user 2026-12-23) */
    c.steer_command_margin = FW_STEER_COMMAND_MARGIN_RAD; /* the host's command clip (vehicle.yaml) */
    for (int ch = 0; ch < DRIVE_CH_COUNT; ch++) {
        c.duty_sign[ch] = 1;
        c.overcurrent_a[ch] = 10.0f; /* the board's (board_config.c; it was 5 A here until 2026-12-26) */
    }
    /* the wheels as the board has them (vehicle.yaml wheel_duty_sign, the host's polarity check reads the same):
       with (+1, +1) here the host read a sound R as reversed (Codex truck-night P2) */
    c.duty_sign[DRIVE_CH_L] = FW_WHEEL_DUTY_SIGN_L;
    c.duty_sign[DRIVE_CH_R] = FW_WHEEL_DUTY_SIGN_R;
    c.drv_config3 = 0x40;
    c.drv_config4 = 0x04;
    c.ipropi_ohm = 1000.0f;
    c.ipropi_gain = 4750.0f;
    c.adc_vref_v = 3.3f;
    c.adc_full_scale = 65535;
    c.overcurrent_hold_ms = 20;
    /* lift multi-turn plan 2.1/2.7: the counter's bounds from vehicle.yaml lift; the late-consumption bound is
       its own 3 ms (plan 2.4), whatever the gap */
    c.lift_turns = (kth_turns_config){.step_per_ms = FW_LIFT_STEP_PER_MS, .gap_us = FW_LIFT_GAP_US,
                                      .zero_near = FW_LIFT_ZERO_NEAR, .late_us = 3000u,
                                      .bundle_max_us = FW_LIFT_BUNDLE_MAX_US};
    c.vehicle_calibration = FW_VEHICLE_CALIBRATION_ID_U32; /* mcu-link v4 STATE */
#if FW_LIFT_MULTITURN
    /* lift L2a-1: the measured lift as the operating image has it (board_config.c): metres from the multi-turn
       count, the measured output sign; the 0x0000 hold is set once the counter's bounds are final (main) */
    c.lift_axis = (lift_axis_config){.counts_per_m = FW_LIFT_COUNTS_PER_M,
                                     .count_sign = FW_LIFT_COUNT_SIGN,
                                     .min_m = FW_LIFT_MIN_M,
                                     .max_m = FW_LIFT_MAX_M};
    if (!commission) {
        c.duty_sign[DRIVE_CH_H] = FW_LIFT_DUTY_SIGN; /* the board's rule: an operating build only (Codex r2 P2-4) */
    }
#endif
    /* Lift L2a-2 (plan 3): DEGRADE L1 lowering of a lift its sensor cut -- 0.06 duty (board_config.c), one press at
       most 3 s, stopped on the homing's bottom current (FW_LIFT_HOME_BOTTOM_MA_MIN, provisional) held 100 ms or on a
       valid count that moves at most 8 over 200 ms from 300 ms into the press */
    c.lift_lower = (lift_lower_config){.duty = 0.06f, .press_max_ms = 3000u,
                                       .bottom_a = (float)FW_LIFT_HOME_BOTTOM_MA_MIN / 1000.0f, .bottom_ms = 100u,
                                       .stall_after_ms = 300u, .stall_window_ms = 200u, .stall_counts = 8u,
                                       .raise_duty = 0.15f, .duty_max = 1.0f, .sign = 1}; /* raising: plan 2026-12-17, as the board */
    /* mcu-link/2: a normal build with an e-stop input (the model's --estop-at-ms); no slew in
       effect and encoder limits loose enough for the model's own motion. The read-gap limit is
       the longest the 16-bit step stays unambiguous at the model's top speed (design 5). */
    c.estop_wired = true;
    c.wheel_duty_slew_per_s = c.wheel_duty_fall_per_s = 1000.0f;
    c.enc_phys_max_rad_s = FW_MAX_WHEEL_RAD_S * 1.25f;
    double cpr = FW_WHEEL_COUNTS_PER_REV_L > FW_WHEEL_COUNTS_PER_REV_R ? FW_WHEEL_COUNTS_PER_REV_L
                                                                       : FW_WHEEL_COUNTS_PER_REV_R;
    c.enc_jump_rad_s = c.enc_phys_max_rad_s * 1.5f;
    /* A loaded host holds this process 27 to 41 ms (UBAI 2026-12-30: 13 of 40 missions ended for it); the board reads its counters by a
       timer (none late in 1.16 million STATEs of the truck). Up to 5 rad/s (0.63 m/s) the step stays unambiguous for 49 ms. */
    if (c.enc_phys_max_rad_s > 5.0f) {
        c.enc_phys_max_rad_s = 5.0f;
    }
    c.enc_gap_max_us = (uint32_t)(16000.0 * TWO_PI / ((double)c.enc_phys_max_rad_s * cpr) * 1e6);
    c.enc_stuck_duty = 0.95f;
    c.enc_stuck_ms = 1000;
    c.enc_stuck_counts = 1;
    c.enc_polarity_duty = 0.95f;
    c.enc_polarity_ms = 200;
    c.enc_polarity_rise_rad_s = 5.0f;
    c.enc_polarity_persist_ms = 2000;
    c.commission_build = commission;
    if (commission) {
        /* As the board (design 2026-11-25-bench-commission-limits 1.1): 0.15 / 2 s on every axis;
           an open commissioning model raises the wheels to duty 1.0, and their time limit is
           --commission-time-ms (default: the open board's ceiling, a locked model's 2 s). */
        for (int ch = 0; ch < DRIVE_CH_COUNT; ch++) {
            c.commission_duty_max_e4[ch] = 1500;
            c.commission_time_ms[ch] = 2000;
        }
        if (!locked) {
            c.commission_duty_max_e4[DRIVE_CH_L] = c.commission_duty_max_e4[DRIVE_CH_R] = 10000;
        }
        c.commission_time_ms[DRIVE_CH_L] = c.commission_time_ms[DRIVE_CH_R] =
            (uint32_t)(commission_time_ms >= 0 ? commission_time_ms
                                               : (locked ? 2000L : 0x7FFFFFFFL / 1000L));
    }
    c.outputs_locked = locked;
    if (enc_test) {
        c.enc_stuck_duty = 0.05f;
        c.enc_stuck_ms = 200;
        c.enc_polarity_duty = 0.05f;
        c.enc_polarity_ms = 100;
        c.enc_polarity_rise_rad_s = 0.5f;
        c.enc_polarity_persist_ms = 300;
    }
    return c;
}

static long arg_long(int argc, char **argv, const char *name, long dflt)
{
    for (int i = 1; i + 1 < argc; i++) {
        if (strcmp(argv[i], name) == 0) {
            return strtol(argv[i + 1], NULL, 0);
        }
    }
    return dflt;
}

static int arg_count(int argc, char **argv, const char *name)
{
    int n = 0;
    for (int i = 1; i < argc; i++) {
        n += strcmp(argv[i], name) == 0;
    }
    return n;
}

static const char *arg_str(int argc, char **argv, const char *name)
{
    for (int i = 1; i + 1 < argc; i++) {
        if (strcmp(argv[i], name) == 0) {
            return argv[i + 1];
        }
    }
    return NULL;
}

/* Every value of a repeatable option, in order; the count, or -1 past cap or for the option given last with no
 * value (a test whose injection lost its value never starts as a plain model). */
static int arg_all(int argc, char **argv, const char *name, const char **vals, int cap)
{
    int n = 0;
    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], name) == 0) {
            if (n == cap || i + 1 >= argc) {
                return -1;
            }
            vals[n++] = argv[++i];
        }
    }
    return n;
}

static int axis_letter(char c)
{
    return c == 'L' ? DRIVE_CH_L : c == 'R' ? DRIVE_CH_R : c == 'M' ? DRIVE_CH_M : c == 'H' ? DRIVE_CH_H : -1;
}

static void frame_handled(void *ctx, const link_msg *m, uint8_t prior_mode, int64_t prior_expiry_us,
                          const drive *after);

static const char *kind_name(uint8_t t)
{
    switch (t) {
    case LINK_DRIVE: return "DRIVE";
    case LINK_ARM: return "ARM";
    case LINK_DISARM: return "DISARM";
    case LINK_CLEAR_FAULTS: return "CLEAR_FAULTS";
    case LINK_COMMISSION: return "COMMISSION";
    case LINK_BENCH_SET: return "BENCH_SET";
    case LINK_BENCH_HOLD: return "BENCH_HOLD";
    case LINK_BENCH_ARM: return "BENCH_ARM";
    default: return "OTHER";
    }
}

static void frame_handled(void *ctx, const link_msg *m, uint8_t prior_mode, int64_t prior_expiry_us,
                          const drive *after)
{
    (void)ctx;
    if (m->type == LINK_BENCH_ARM && after->mode == DRIVE_MODE_ARMED && B.armed_at_ms < 0) {
        B.armed_at_ms = elapsed_ms(); /* --encoder-read-fail-armed counts from here */
    }
    if (B.accept_log == NULL) {
        return;
    }
    char verdict[24];
    if (m->type == LINK_DISARM) {
        snprintf(verdict, sizeof verdict, "accepted"); /* always taken (it names its seq) */
    } else if (m->type == LINK_CLEAR_FAULTS) {
        snprintf(verdict, sizeof verdict, "handled");
    } else if (m->type != LINK_ARM && m->type != LINK_DRIVE && m->type != LINK_COMMISSION &&
               m->type != LINK_BENCH_SET && m->type != LINK_BENCH_HOLD && m->type != LINK_BENCH_ARM) {
        snprintf(verdict, sizeof verdict, "ignored"); /* a STATE or an unknown type: no branch handles it */
    } else if (after->reject_reason == 0) {
        snprintf(verdict, sizeof verdict, "accepted"); /* ARM / DRIVE / COMMISSION set it on every frame */
    } else {
        snprintf(verdict, sizeof verdict, "rejected:%u", (unsigned)after->reject_reason);
    }
    /* + the boot id and this host's CLOCK_MONOTONIC ns (the runner's time.monotonic_ns clock) for the send-to-accept
       matching (6a-2b design 10.6) */
    if (fprintf(B.accept_log, "%llu %u %s %s %u %lld %lu %llu\n", (unsigned long long)after->time_us, (unsigned)m->seq,
            kind_name(m->type), verdict, (unsigned)prior_mode, (long long)prior_expiry_us,
            (unsigned long)after->boot_id, (unsigned long long)mono_ns()) < 0
        || fflush(B.accept_log) != 0) {
        B.log_failed = true;
    }
}

int main(int argc, char **argv)
{
    const pid_t parent = getppid();
    const char *link = arg_str(argc, argv, "--link");
    long link_fd = arg_long(argc, argv, "--link-fd", -1);
    if ((link == NULL) == (link_fd < 0)) {
        fprintf(stderr, "usage: mcu_model --link PATH | --link-fd N [options]\n");
        return 2;
    }
    memset(&B, 0, sizeof B);
    if (link != NULL) {
        B.fd = open(link, O_RDWR | O_NOCTTY | O_NONBLOCK);
        if (B.fd < 0) {
            perror("open link");
            return 2;
        }
    } else {
        /* the rehearsal bench (docs/design/2026-11-15-arrival-day-rehearsal.md 2.1): an inherited fd, the pty
           master, so the model itself holds the peer of the slave the host tools open by path */
        B.fd = (int)link_fd;
        int fl = fcntl(B.fd, F_GETFL);
        if (fl < 0 || fcntl(B.fd, F_SETFL, fl | O_NONBLOCK) < 0) {
            perror("link fd");
            return 2;
        }
    }
    struct termios tio;
    if (tcgetattr(B.fd, &tio) == 0) {
        cfmakeraw(&tio);
        tcsetattr(B.fd, TCSANOW, &tio);
    }
    B.fault_at_ms = arg_long(argc, argv, "--fault-at-ms", -1);
    B.estop_at_ms = arg_long(argc, argv, "--estop-at-ms", -1);
    B.battery_adc = arg_long(argc, argv, "--battery-adc", 0);
    if (B.battery_adc < 0 || B.battery_adc > 65535) {
        fprintf(stderr, "--battery-adc: 0 to 65535\n");
        return 2;
    }
    B.estop_release_ms = arg_long(argc, argv, "--estop-release-ms", -1);
    B.silent_at_ms = arg_long(argc, argv, "--silent-at-ms", -1);
    B.hand_wheel = arg_long(argc, argv, "--hand-turn-wheel", -1);
    B.hand_revs = arg_long(argc, argv, "--hand-turn-revs", 0);
    B.hand_at_ms = arg_long(argc, argv, "--hand-turn-ms", 0);
    B.hand_duration_ms = arg_long(argc, argv, "--hand-turn-duration-ms", 0);
    long enc_flip = arg_long(argc, argv, "--encoder-sign-flip", -1);
    bool commission = arg_long(argc, argv, "--commission-build", 0) != 0;
    long commission_time_ms = arg_long(argc, argv, "--commission-time-ms", -1); /* -1: build default */
    long stop_grace_ms = arg_long(argc, argv, "--stop-grace-ms", 100);
    bool locked = arg_long(argc, argv, "--outputs-locked", 0) != 0;
    bool hil_plant = arg_long(argc, argv, "--hil-plant", 0) != 0;
    B.state_silent_at_ms = arg_long(argc, argv, "--state-silent-at-ms", -1);
    B.state_silent_moving_ms = arg_long(argc, argv, "--state-silent-moving-ms", -1);
    B.short_write_at_ms = arg_long(argc, argv, "--short-write-at-ms", -1);
    B.state_silent_ms = arg_long(argc, argv, "--state-silent-ms", 0);
    const char *accept_path = arg_str(argc, argv, "--accept-log");
    const char *axis_path = arg_str(argc, argv, "--axis-log");
    if (accept_path != NULL && (B.accept_log = fopen(accept_path, "w")) == NULL) {
        perror("accept log");
        return 2;
    }
    if (axis_path != NULL && (B.axis_log = fopen(axis_path, "w")) == NULL) {
        perror("axis log");
        return 2;
    }
    bool enc_test = arg_long(argc, argv, "--encoder-test-thresholds", 0) != 0;
    long duration_ms = arg_long(argc, argv, "--duration-ms", -1);
    uint32_t boot_id = (uint32_t)arg_long(argc, argv, "--boot-id", 0x0B00700L);
    signal(SIGTERM, on_term);
    signal(SIGINT, on_term);
    signal(SIGPIPE, SIG_IGN);
    push_lift_m = strtod(arg_str(argc, argv, "--axis-push-lift-m") ? arg_str(argc, argv, "--axis-push-lift-m") : "0",
                         NULL);
    push_steer_rad = strtod(arg_str(argc, argv, "--axis-push-steer-rad")
                            ? arg_str(argc, argv, "--axis-push-steer-rad") : "0", NULL);
    signal(SIGUSR1, on_push);
    signal(SIGUSR2, on_block);

    static drive_config cfg;
    static fw_app app;
    cfg = make_config(commission, commission_time_ms, locked || hil_plant, enc_test, stop_grace_ms);
    if (arg_long(argc, argv, "--estop-waived", 0) != 0) {
        cfg.estop_wired = false;
        cfg.estop_waived = true; /* fw_app_init refuses it with a commissioning or a locked build */
    }
    cfg.hil_plant = hil_plant; /* 6a: with outputs_locked; fw_app_init refuses it with a commissioning build */
    const char *lift_turns_arg = NULL;
    int lift_turns_n = arg_all(argc, argv, "--lift-turns", &lift_turns_arg, 1);
    if (lift_turns_n != 0) {
        unsigned step = 0, gap = 0; /* a test allowance for this host's stalls (usage above) */
        int used = -1;
        if (lift_turns_n != 1 || sscanf(lift_turns_arg, "%u:%u%n", &step, &gap, &used) != 2 ||
            used != (int)strlen(lift_turns_arg)) {
            fprintf(stderr, "--lift-turns STEP_PER_MS:GAP_US: once, two counts and nothing else\n");
            return 2;
        }
        cfg.lift_turns.step_per_ms = step;
        cfg.lift_turns.gap_us = gap;
    }
    cfg.commission_single_axis = arg_long(argc, argv, "--commission-single", 0) != 0; /* fw-single */
    cfg.bench_build = arg_long(argc, argv, "--bench", 0) != 0; /* the bench image (core refuses it off commissioning) */
    B.bench = cfg.bench_build;
    if (cfg.bench_build) {
        cfg.command_timeout_ms = 150; /* as the board (board_config.c): the echo bounds of SET/ARM match it */
    }
    B.read_fail_wheel = -1;
    B.armed_at_ms = -1;
    const char *read_fail = arg_str(argc, argv, "--encoder-read-fail");
    if (read_fail == NULL && arg_str(argc, argv, "--encoder-read-fail-armed") != NULL) {
        read_fail = arg_str(argc, argv, "--encoder-read-fail-armed");
        B.read_fail_armed = true;
    }
    if (read_fail != NULL) {
        int w = -1;
        long at = -1, n = -1;
        if (sscanf(read_fail, "%d:%ld:%ld", &w, &at, &n) != 3 || w < 0 || w > 1 || at < 0 || n < 1) {
            fprintf(stderr, "--encoder-read-fail W:MS:N: wheel 0 or 1, MS >= 0, N >= 1 ticks\n");
            return 2;
        }
        B.read_fail_wheel = w;
        B.read_fail_at_ms = at;
        B.read_fail_ticks = n;
    }
    {
        const char *vals[5];
        int n_at = arg_all(argc, argv, "--kth-invalid-at-ms", vals, 4);
        int n_armed = n_at < 0 ? -1 : arg_all(argc, argv, "--kth-invalid-armed", vals + n_at, 4 - n_at);
        if (n_at < 0 || n_armed < 0) {
            fprintf(stderr, "--kth-invalid-at-ms / --kth-invalid-armed: at most 4 in all, each with a value\n");
            return 2;
        }
        for (int k = 0; k < n_at + n_armed; k++) {
            const char *kinv = vals[k];
            char ax = 0;
            long at = -1, n = -1;
            int used = 0, used3 = 0;
            int got = sscanf(kinv, "%c:%ld%n:%ld%n", &ax, &at, &used, &n, &used3);
            size_t len = strlen(kinv);
            bool whole = (got == 2 && (size_t)used == len) || (got == 3 && (size_t)used3 == len);
            if (!whole || (ax != 'M' && ax != 'H') || at < 0 || (got == 3 && n < 1)) {
                fprintf(stderr, "--kth-invalid-at-ms AXIS:MS[:N]: AXIS M or H, MS >= 0, N >= 1 ms\n");
                return 2;
            }
            B.kinv_axis[k] = ax == 'M' ? 0 : 1;
            B.kinv_at_ms[k] = at;
            B.kinv_ms[k] = got == 3 ? n : -1;
            B.kinv_armed[k] = k >= n_at;
        }
        B.kinv_n = n_at + n_armed;
    }
    B.frozen_at_ms[0] = B.frozen_at_ms[1] = -1;
    {
        const char *vals[2];
        int n = arg_all(argc, argv, "--encoder-frozen", vals, 2);
        for (int k = 0; k < (n < 0 ? 1 : n); k++) {
            long w = -1, at = 0;
            int used = 0, used2 = 0;
            int got = n < 0 ? 0 : sscanf(vals[k], "%ld%n:%ld%n", &w, &used, &at, &used2);
            size_t len = n < 0 ? 0 : strlen(vals[k]);
            bool whole = (got == 1 && (size_t)used == len) || (got == 2 && (size_t)used2 == len);
            if (!whole || w < 0 || w > 1 || at < 0 || B.frozen_at_ms[w] >= 0) {
                fprintf(stderr, "--encoder-frozen W[:MS]: wheel 0 or 1 (each at most once), MS >= 0\n");
                return 2;
            }
            B.frozen_at_ms[w] = at;
        }
    }
    {
        const char *vals[4];
        int n = arg_all(argc, argv, "--wheel-current-at-ms", vals, 4);
        for (int k = 0; k < (n < 0 ? 1 : n); k++) {
            char ch = 0;
            long at = -1;
            double a = -1.0;
            int used = 0;
            int got = n < 0 ? 0 : sscanf(vals[k], "%c:%ld:%lf%n", &ch, &at, &a, &used);
            if (got != 3 || (size_t)used != strlen(vals[k]) || axis_letter(ch) < 0 || at < 0 || !(a >= 0.0)) {
                fprintf(stderr, "--wheel-current-at-ms CH:MS:A: CH L, R, M or H, MS >= 0, A >= 0 (at most 4)\n");
                return 2;
            }
            B.cur_ch[k] = axis_letter(ch);
            B.cur_at_ms[k] = at;
            B.cur_a[k] = a;
        }
        B.cur_n = n < 0 ? 0 : n;
    }
    const char *kth_start = arg_str(argc, argv, "--kth-start-raw");
    if (kth_start) {
        unsigned m_raw = 0, h_raw = 0;
        if (sscanf(kth_start, "%u,%u", &m_raw, &h_raw) != 2 || m_raw > 4095u || h_raw > 4095u) {
            fprintf(stderr, "--kth-start-raw M,H: two raw angles 0..4095\n");
            return 2;
        }
        cfg.steer.zero_offset_rad = (float)((double)m_raw * TWO_PI / 4096.0);
        cfg.lift.zero_offset_rad = (float)((double)h_raw * TWO_PI / 4096.0);
    }
    B.kth_zero_axis = -1;
    const char *kth_zero = arg_str(argc, argv, "--kth-zero-at-ms");
    if (kth_zero) {
        char ax = 0;
        long at = -1;
        if (sscanf(kth_zero, "%c:%ld", &ax, &at) != 2 || (ax != 'M' && ax != 'H') || at < 0) {
            fprintf(stderr, "--kth-zero-at-ms AXIS:MS: AXIS M or H, MS >= 0\n");
            return 2;
        }
        B.kth_zero_axis = ax == 'M' ? 0 : 1;
        B.kth_zero_at_ms = at;
    }
    if (cfg.bench_build) {
        cfg.lift_axis = (lift_axis_config){0}; /* the bench keeps its abs_axis lift (lift L2a-1) */
        cfg.duty_sign[DRIVE_CH_H] = 1;
    }
    const char *friction = arg_str(argc, argv, "--steer-friction");
    double fric[3] = {0.0, 0.0, 1.0};
    if (friction) {
        int n = -1, n3 = -1;
        bool whole = sscanf(friction, "%lf:%lf%n", &fric[0], &fric[1], &n) == 2 && n > 0 &&
                     (friction[n] == '\0' ||
                      (sscanf(friction + n, ":%lf%n", &fric[2], &n3) == 1 && n3 > 0 && friction[n + n3] == '\0'));
        if (!whole || !(fric[0] >= 0.0 && fric[0] < 1.0) || !(fric[1] >= 0.0 && fric[1] < 1.0) ||
            !(fric[2] >= 0.0 && fric[2] <= 1.0)) {
            fprintf(stderr, "--steer-friction LEFT:RIGHT[:ROLL]: duties 0 <= F < 1, 0 <= ROLL <= 1\n");
            return 2;
        }
        cfg.steer_pi = (pi_config){.kp = 8.0f, .out_max = 1.0f}; /* boards/weact_h743 board_config */
        cfg.steer_rate_max = 3.0f;
    }
    const char *steer_drive = arg_str(argc, argv, "--steer-drive"); /* another image's: 5:0.5 before 2026-12-23 */
    if (steer_drive) {
        double kp = 0.0, rate = 0.0;
        int n = -1;
        if (sscanf(steer_drive, "%lf:%lf%n", &kp, &rate, &n) != 2 || n <= 0 || steer_drive[n] != '\0' ||
            !(kp > 0.0 && kp <= 20.0) || !(rate > 0.0 && rate <= 10.0)) {
            fprintf(stderr, "--steer-drive KP:RATE: 0 < KP <= 20 per rad, 0 < RATE <= 10 rad/s\n");
            return 2;
        }
        cfg.steer_pi = (pi_config){.kp = (float)kp, .out_max = 1.0f};
        cfg.steer_rate_max = (float)rate;
    }
    const char *wheel_friction = arg_str(argc, argv, "--wheel-friction");
    double wfric[4] = {0.0, 0.0, 0.03, PLANT_WHEEL_STANDS_RAD_S};
    if (wheel_friction) {
        int n = -1, n3 = -1, n4 = -1;
        bool whole = sscanf(wheel_friction, "%lf:%lf%n", &wfric[0], &wfric[1], &n) == 2 && n > 0 &&
                     (wheel_friction[n] == '\0' || (sscanf(wheel_friction + n, ":%lf%n", &wfric[2], &n3) == 1 && n3 > 0 &&
                                                    (wheel_friction[n + n3] == '\0' ||
                                                     (sscanf(wheel_friction + n + n3, ":%lf%n", &wfric[3], &n4) == 1 &&
                                                      n4 > 0 && wheel_friction[n + n3 + n4] == '\0'))));
        if (!whole || !(wfric[0] > 0.0 && wfric[0] < 1.0) || !(wfric[1] > 0.0 && wfric[1] < 1.0) ||
            !(wfric[2] >= 0.0 && wfric[2] <= fmin(wfric[0], wfric[1])) || !(wfric[3] > 0.0 && wfric[3] <= 1.0)) {
            fprintf(stderr, "--wheel-friction LEFT:RIGHT[:DRAG[:STANDS]]: duties 0 < each < 1, 0 <= DRAG <= both, "
                            "0 < STANDS <= 1 rad/s\n");
            return 2;
        }
        cfg.wheel_pi.kp = 0.02f; /* boards/weact_h743 board_config, its duty slew too */
        cfg.wheel_pi.ki = 0.1f;
        cfg.wheel_pi.out_max = 0.3f;
        cfg.wheel_duty_slew_per_s = 2.0f;
        cfg.wheel_duty_fall_per_s = 5.0f;
        cfg.wheel_regen_floor_per_rad_s = 0.06f;
        cfg.wheel_regen_from_rad_s = 3.0f;
    }
    plant_init(&B.p, &cfg); /* drivers wake with a fault latched until CLR_FLT */
    if (wheel_friction) {
        B.p.wheel_break[0] = wfric[0];
        B.p.wheel_break[1] = wfric[1];
        B.p.wheel_drag = wfric[2];
        B.p.wheel_stands_rad_s = wfric[3];
    }
#if defined(FW_CORE_LIFT_MULTITURN) && FW_LIFT_MULTITURN
    if (B.p.lift_mt) {
        /* the plant's physical polarity is the measured one, whatever sign a commission build commands with (the
           board applies a COMMISSION duty raw; Codex L2a impl r3 P2-4) */
        B.p.lift_duty_sign = FW_LIFT_DUTY_SIGN;
    }
#endif
    const char *soft = arg_str(argc, argv, "--lift-soft-floor");
    if (soft) {
        double below, sc, stall, creep = 0.0;
        int got = sscanf(soft, "%lf:%lf:%lf:%lf", &below, &sc, &stall, &creep);
        if (got < 3 || !(below >= 0.0) || !(sc > 0.0) || !(stall >= 3.0) || !(creep >= 0.0 && creep < 1.0)) {
            fprintf(stderr, "--lift-soft-floor BELOW:SOFT:STALL[:CREEP]: counts >= 0, counts > 0, A per duty >= 3, "
                            "0 <= CREEP < 1\n");
            return 2;
        }
        B.lift_cpm = (double)cfg.lift.sensor_per_joint * 4096.0 / 6.28318530717958647692;
        B.soft_on = true;
        B.soft_creep = creep;
        B.p.lift_m = 0.1; /* room above the floor (the lift's range is -0.01 .. 0.3 m) */
        B.soft_floor_m = B.p.lift_m - below / B.lift_cpm;
        B.soft_m = sc / B.lift_cpm;
        B.soft_stall = stall;
    }
    const char *steer_start = arg_str(argc, argv, "--steer-start-rad");
    if (steer_start) {
        double q = 0.0;
        int n = -1;
        if (sscanf(steer_start, "%lf%n", &q, &n) != 1 || steer_start[n] != '\0' ||
            !(q > (double)cfg.steer.min_joint && q < (double)cfg.steer.max_joint)) {
            fprintf(stderr, "--steer-start-rad Q: rad inside the steering's joint range\n");
            return 2;
        }
        B.p.steer_rad = B.p.steer_wheel_rad = q;
    }
    if (friction) {
        B.p.steer_fric[0] = fric[0];
        B.p.steer_fric[1] = fric[1];
        B.p.steer_fric_roll = fric[2];
    }
    const char *load = arg_str(argc, argv, "--wheel-load");
    if (load) {
        if (wheel_friction) {
            fprintf(stderr, "--wheel-load and --wheel-friction are two models of the drive wheels: give one\n");
            return 2;
        }
        double v[6];
        int n = -1;
        bool ok = sscanf(load, "%lf:%lf:%lf:%lf:%lf:%lf%n", &v[0], &v[1], &v[2], &v[3], &v[4], &v[5], &n) == 6 && n > 0 &&
                  load[n] == '\0';
        for (int k = 0; k < 6 && ok; k++) {
            ok = v[k] >= 0.0 && (k >= 4 ? isfinite(v[k]) : v[k] < 1.0);
        }
        if (!ok) {
            fprintf(stderr, "--wheel-load FL:FR:EL:ER:AT:LEN: four duties 0 <= F < 1 and two travels in rad >= 0\n");
            return 2;
        }
        B.p.wheel_load = true;
        for (int i = 0; i < 2; i++) {
            B.p.wheel_run[i] = v[i];
            B.p.wheel_extra[i] = v[2 + i];
        }
        B.p.load_at = v[4];
        B.p.load_len = v[5];
    }
    const char *together = arg_str(argc, argv, "--wheel-together");
    if (together && (strcmp(together, "1") != 0 || (!load && !wheel_friction))) {
        fprintf(stderr, "--wheel-together 1: with --wheel-load or --wheel-friction\n");
        return 2;
    }
    B.p.wheel_together = together != NULL;
    const char *give = arg_str(argc, argv, "--wheel-give");
    if (give) {
        char *end = NULL;
        B.p.wheel_give = strtod(give, &end);
        if (end == give || *end != '\0' || !(B.p.wheel_give > 0.0 && B.p.wheel_give <= 1.0) || !together || !wheel_friction) {
            fprintf(stderr, "--wheel-give G: 0 < G <= 1, with --wheel-friction and --wheel-together 1\n");
            return 2;
        }
    }
    const char *wall = arg_str(argc, argv, "--wheel-wall");
    if (wall) {
        char *end = NULL;
        B.p.wall_duty = strtod(wall, &end);
        if (end == wall || *end != '\0' || !(B.p.wall_duty > 0.0 && B.p.wall_duty < 1.0) || !load) {
            fprintf(stderr, "--wheel-wall D: a duty 0 < D < 1, with --wheel-load\n");
            return 2;
        }
        signal(SIGUSR2, on_wall);
    }
    const char *play = arg_str(argc, argv, "--steer-play");
    if (play == NULL && argc > 1 && strcmp(argv[argc - 1], "--steer-play") == 0) {
        fprintf(stderr, "--steer-play UP:DOWN[:W0]: no value\n"); /* Codex PR-2b r2 P2: not silently no play */
        return 2;
    }
    if (play) {
        /* real play PR-2b: the plant's fixed steering dead band; the wheel starts W0 off the motor (W0 within
           [-UP, DOWN]); the axis log then carries the wheel as a 10th field */
        double up, down, w0 = 0.0;
        int n = -1, n3 = -1;
        bool whole = sscanf(play, "%lf:%lf%n", &up, &down, &n) == 2 && n > 0 &&
                     (play[n] == '\0' || (sscanf(play + n, ":%lf%n", &w0, &n3) == 1 && n3 > 0 && play[n + n3] == '\0'));
        if (!whole || !(up >= 0.0 && up < 0.5) || !(down >= 0.0 && down < 0.5) || !(w0 >= -up && w0 <= down)) {
            fprintf(stderr, "--steer-play UP:DOWN[:W0]: 0 <= UP, DOWN < 0.5 rad, -UP <= W0 <= DOWN\n");
            return 2;
        }
        B.p.steer_play_up = up;
        B.p.steer_play_down = down;
        B.p.steer_wheel_rad = B.p.steer_rad + w0;
        B.steer_play = true;
    }
    const char *steer_link = arg_str(argc, argv, "--steer-link");
    if (steer_link == NULL && argc > 1 && strcmp(argv[argc - 1], "--steer-link") == 0) {
        fprintf(stderr, "--steer-link UP/DOWN: no value\n");
        return 2;
    }
    /* Codex A P2-2: a repeated option, or the geometry without a link, is refused, never silently half-used */
    if (arg_count(argc, argv, "--steer-link") > 1 || arg_count(argc, argv, "--steer-link-geometry") > 1) {
        fprintf(stderr, "--steer-link / --steer-link-geometry: given more than once\n");
        return 2;
    }
    if (steer_link == NULL && arg_count(argc, argv, "--steer-link-geometry") > 0) {
        fprintf(stderr, "--steer-link-geometry: only with --steer-link\n");
        return 2;
    }
    if (steer_link) {
        /* drive-to-spot PR-A: the loose link's two branches "q:w,q:w,.../q:w,..." (rad); the wheel starts on the
           down branch at the start motor; the axis log then carries it as a 10th field, as with --steer-play */
        if (play) {
            fprintf(stderr, "--steer-link and --steer-play: one steering model\n");
            return 2;
        }
        const char *c = steer_link;
        bool ok = true;
        for (int b = 0; b < 2 && ok; b++) {
            int n = 0;
            for (;;) {
                double q, w;
                int used = -1;
                if (n == PLANT_LINK_MAX || sscanf(c, "%lf:%lf%n", &q, &w, &used) != 2 || used <= 0 ||
                    (n > 0 && !(q > B.p.link_q[b][n - 1] && w > B.p.link_w[b][n - 1])) || !isfinite(q) ||
                    !isfinite(w)) {
                    ok = false;
                    break;
                }
                B.p.link_q[b][n] = q;
                B.p.link_w[b][n] = w;
                n++;
                c += used;
                if (*c == ',') {
                    c++;
                    continue;
                }
                break;
            }
            B.p.link_n[b] = n;
            if (ok && n < 2) {
                ok = false;
            }
            if (ok && b == 0) {
                ok = *c == '/';
                c++;
            }
        }
        ok = ok && *c == '\0';
        /* up never above down over the whole command range, the end slopes' continuations included (Codex A P2-3:
           knots alone let two branches cross beyond them) */
        /* the branches' difference is piecewise linear: both branches' knots inside the range and its two ends
           decide it exactly (Codex A r2 P2-3: a sampled check let a crossing between samples through) */
        for (int b = 0; b < 3 && ok; b++) {
            int n = b < 2 ? B.p.link_n[b] : 2;
            for (int k = 0; k < n && ok; k++) {
                double q = b < 2 ? B.p.link_q[b][k] : (k == 0 ? -PLANT_LINK_RANGE_RAD : PLANT_LINK_RANGE_RAD);
                if (q < -PLANT_LINK_RANGE_RAD || q > PLANT_LINK_RANGE_RAD) {
                    continue;
                }
                ok = plant_link_branch(&B.p, 0, q) <= plant_link_branch(&B.p, 1, q) + 1e-12;
            }
        }
        if (!ok) {
            B.p.link_n[0] = B.p.link_n[1] = 0;
            fprintf(stderr, "--steer-link UP/DOWN: two tables \"q:w,...\" of 2-%d points (rad), q and w strictly "
                            "increasing, UP <= DOWN over |q| <= %.1f rad\n", PLANT_LINK_MAX, PLANT_LINK_RANGE_RAD);
            return 2;
        }
        B.p.steer_wheel_rad = plant_link_branch(&B.p, 1, B.p.steer_rad);
        double track = 0.53, base = 0.66, bias = 0.0; /* the measured chassis' track and the steering map's wheelbase */
        const char *geo = arg_str(argc, argv, "--steer-link-geometry");
        if (geo || (argc > 1 && strcmp(argv[argc - 1], "--steer-link-geometry") == 0)) {
            int used = -1;
            int used3 = -1;
            bool shape = geo != NULL && sscanf(geo, "%lf:%lf%n", &track, &base, &used) == 2 && used > 0 &&
                         (geo[used] == '\0' ||
                          (sscanf(geo + used, ":%lf%n", &bias, &used3) == 1 && used3 > 0 && geo[used + used3] == '\0'));
            if (!shape || !(track > 0.0 && track < 5.0) || !(base > 0.0 && base < 5.0) || !(fabs(bias) < 0.2)) {
                fprintf(stderr, "--steer-link-geometry TRACK:WHEELBASE[:BIAS]: two lengths in metres, each in (0, 5), "
                                "and an encoder curvature bias in 1/m, |BIAS| < 0.2\n");
                return 2;
            }
        }
        B.p.link_track_m = track;
        B.p.link_wheelbase_m = base;
        B.p.link_enc_k_bias = bias;
        B.steer_play = true;
    }
    if (B.p.lift_mt) {
        /* the lift's raw angle at the start: --kth-start-raw's H, else PLANT_LIFT_RAW0; the power-on height is 0 m */
        double h0 = kth_start ? (double)(((unsigned)lroundf(cfg.lift.zero_offset_rad * 4096.0f / (float)TWO_PI)) & 4095u)
                              : (double)PLANT_LIFT_RAW0;
        B.p.lift_m0 = B.p.lift_m - (h0 - (double)PLANT_LIFT_RAW0) / ((double)B.p.lift_count_sign * B.p.lift_cpm);
        if (B.soft_on) {
            B.lift_cpm = B.p.lift_cpm;
            double below = (0.1 - B.soft_floor_m) * ((double)cfg.lift.sensor_per_joint * 4096.0 / TWO_PI);
            B.soft_floor_m = B.p.lift_m - below / B.lift_cpm;
            B.soft_m = B.soft_m * ((double)cfg.lift.sensor_per_joint * 4096.0 / TWO_PI) / B.lift_cpm;
        }
    }
    bench_pwm_model_init(&B.pwm);
    for (int ch = 0; ch < DRIVE_CH_COUNT; ch++) {
        B.applied.drvoff[ch] = true;
    }
    B.p.enc_flip = (int)enc_flip;
    B.t0_ns = B.now_ns = mono_ns();
    const char *open = arg_str(argc, argv, "--lift-open");
    if (open) {
        double up, down, delay = 0.0, held = 0.0, slack = 0.0;
        if (sscanf(open, "%lf:%lf:%lf:%lf:%lf", &up, &down, &delay, &held, &slack) < 2 || !(up > 0.0) || !(down > 0.0) || !(delay >= 0.0) ||
            !(held >= 0.0) || !(slack >= 0.0)) {
            fprintf(stderr, "--lift-open UP:DOWN[:DELAY_MS[:HELD_A[:FLOOR_MS]]]: m/s > 0, ms >= 0, A >= 0\n");
            return 2;
        }
        B.open_up = up;
        B.open_down = down;
        B.open_delay_ms = delay;
        B.open_floor = B.p.lift_m;
        B.open_held_a = held;
        B.open_slack_ms = slack;
        B.open_reverse = arg_str(argc, argv, "--lift-wired-reverse") != NULL;
    }
    const char *touch = arg_str(argc, argv, "--lift-touch");
    if (touch && (sscanf(touch, "%lf:%lf:%lf", &B.touch_free_a, &B.touch_rise_ms, &B.touch_soft_ms) < 2 || !(B.touch_free_a >= 0.0) ||
                  !(B.touch_rise_ms > 0.0) || !(B.touch_soft_ms >= 0.0))) {
        fprintf(stderr, "--lift-touch FREE_A:RISE_MS[:SOFT_MS]: A >= 0, ms > 0, ms >= 0\n");
        return 2;
    }
    const char *stop = arg_str(argc, argv, "--lift-top");
    if (stop) {
        char *end = NULL;
        B.stop_m = strtod(stop, &end);
        if (end == stop || *end != '\0' || !(B.stop_m > 0.0)) {
            fprintf(stderr, "--lift-top M: metres > 0\n");
            return 2;
        }
    }
    const char *top = arg_str(argc, argv, "--lift-platform");
    if (top) {
        char *end;
        B.top_m = strtod(top, &end);
        if (!(B.top_m > 0.0) || *end != ':' || !end[1]) {
            fprintf(stderr, "--lift-platform HIGH:FILE: m > 0\n");
            return 2;
        }
        B.top_file = end + 1;
    }
    if (!fw_app_init(&app, &HAL, &cfg, 10, boot_id, DRIVE_RESET_POWER)) {
        fprintf(stderr, "fw_app_init refused the configuration\n");
        return 2;
    }
    if (B.bench) {
        /* the model's own product (bench9), on its first stdout line, flushed at once (plan 4.5 decision 2) */
        printf("product: forklift-mcu commission OPEN model rec=00000000 lim=lr1 bench16\n");
        fflush(stdout);
    }
    const uint64_t catch_up_ns = (uint64_t)arg_long(argc, argv, "--catch-up-ms", 0) * 1000000u;
    uint64_t next = B.now_ns;
    while (!stop_requested && getppid() == parent && (duration_ms < 0 || elapsed_ms() < duration_ms)) {
        next += 1000000u;
        struct timespec ts = {.tv_sec = (time_t)(next / 1000000000u),
                              .tv_nsec = (long)(next % 1000000000u)};
        while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, NULL) == EINTR &&
               !stop_requested) {
        }
        uint64_t prev = B.now_ns;
        B.now_ns = mono_ns();
        B.behind = B.now_ns - next <= catch_up_ns && B.now_ns - next >= 1000000u;
        if (B.now_ns - next <= catch_up_ns) {
            B.now_ns = next; /* --catch-up-ms: this cycle in its own time, the missed ones after it with no wait */
        } else if (next < B.now_ns) {
            /* Late (the host stalled us): skip the missed cycles rather than run them back to back, so
               cycles stay at least 1 ms apart like the MCU's (mcu-link/3 3.3: <= 1 KTH count per ms). */
            next = B.now_ns;
        }
        step_plant((double)(B.now_ns - prev) / 1e9);
        bool pushed_now = false;
        if (wall_requested) {
            wall_requested = 0;
            plant_meet_wall(&B.p);
        }
        if (push_requested) {
            /* 6a-2b (design 2 (가)): an external push of the plant's axes, as a hand or a load would -- the core sees
               it only through its sensors, the next STATE */
            push_requested = 0;
            if (B.p.lift_mt) {
                push_lift_left += push_lift_m; /* lift L2a-1: spread over ticks (below) -- one tick's jump of a few
                                                  mm would exceed the multi-turn counter's step bound */
            } else {
                B.p.lift_m += push_lift_m;
            }
            B.p.steer_rad += push_steer_rad;
            pushed_now = true; /* the axis log marks the tick it was applied in (round 5) */
        }
        if (push_lift_left != 0.0) { /* 0.2 mm a tick, inside the step bound at any measured ratio up to 600 turns/m */
            double step = fmax(-0.0002, fmin(0.0002, push_lift_left));
            B.p.lift_m += step;
            push_lift_left -= step;
            if (fabs(push_lift_left) < 1e-12) {
                push_lift_left = 0.0;
            }
        }
        fw_app_tick(&app);
        if (B.axis_log != NULL) {
            /* + this host's CLOCK_MONOTONIC ns of the tick (6a-2b round 4: compared with the runner's instants
               directly, no receipt-delay offset) */
            if (fprintf(B.axis_log, "%llu %llu %u %.6f %.6f %.6f %.6f %llu %d", (unsigned long long)app.d.time_us,
                        (unsigned long long)(B.now_ns - prev), (unsigned)app.d.mode, B.p.lift_m, B.p.steer_rad,
                        B.p.wheel_rad_s[0], B.p.wheel_rad_s[1], (unsigned long long)B.now_ns,
                        pushed_now ? 1 : 0) < 0 ||
                (B.steer_play && fprintf(B.axis_log, " %.6f", B.p.steer_wheel_rad) < 0) ||
                fputc('\n', B.axis_log) == EOF) {
                B.log_failed = true;
            }
        }
        if (B.state_silent_moving_ms >= 0 && fabs(B.p.wheel_rad_s[0]) + fabs(B.p.wheel_rad_s[1]) > 0.1) {
            B.state_silent_at_ms = elapsed_ms() + B.state_silent_moving_ms;
            B.state_silent_moving_ms = -1; /* once */
        }
        bool ss = state_silent();
        if (ss && !B.was_state_silent) {
            /* 6a: every STATE queued before the cut is dropped -- a frame already partly out too (impl round 3 P2: its
               rest sent in the cut would refresh the host on a STATE measured before it); its head left in the host's
               decoder is closed by the poison (design 3) before the first STATE after the cut */
            B.resync_after_cut = B.tx_mid;
            B.tx_len = 0;
            B.tx_mid = false;
            B.short_write_at_ms = -1; /* the injection ends with the cut */
        }
        if (!ss && B.was_state_silent && B.resync_after_cut) {
            /* LINK_WIRE_MAX - 1 bytes of 0x01 before the delimiter: longer than any encoded frame (LINK_WIRE_MAX - 2),
               so a head of any length left in the host's decoder overflows with it (Codex lift r18 P2-2: v4's longer
               STATE outgrew the old 96) */
            static const size_t POISON_LEN = LINK_WIRE_MAX;
            if (B.tx_len + POISON_LEN <= TX_CAP) {
                memmove(B.tx + POISON_LEN, B.tx, B.tx_len);
                memset(B.tx, 0x01, POISON_LEN - 1u);
                B.tx[POISON_LEN - 1u] = 0x00;
                B.tx_len += POISON_LEN;
            }
            B.resync_after_cut = false;
        }
        B.was_state_silent = ss;
        if (!silent() && !ss) {
            flush_tx();
        }
    }
    /* 6a-2b (design 10.8): exit 0 says every log row was written and both logs closed; any failure exits 4
       (log_write_failed) so that a verdict never reads an incomplete log as complete */
    if (B.accept_log != NULL && (fflush(B.accept_log) != 0 || fclose(B.accept_log) != 0)) {
        B.log_failed = true;
    }
    if (B.axis_log != NULL && (fflush(B.axis_log) != 0 || fclose(B.axis_log) != 0)) {
        B.log_failed = true;
    }
    close(B.fd);
    if (B.log_failed) {
        fprintf(stderr, "log_write_failed\n");
        return 4;
    }
    return 0;
}
