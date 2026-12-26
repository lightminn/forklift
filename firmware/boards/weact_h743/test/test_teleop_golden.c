/* Non-DEGRADE arming stays byte-identical (teleop degraded-parts plan 3.4 (2)): fixed-tick scripts on
   the operating board's configuration and the shared vehicle model, the link input as fixed 12-byte-ARM
   wire bytes and every STATE / reply frame the core writes captured raw before any decoding.

   The golden file was recorded once on the merge-base build (main) and is committed; a later build must
   write the same bytes. Record: FW_GOLDEN_RECORD=1 ./test_teleop_golden (writes FW_GOLDEN_FILE). Compare
   (default): the link input comes from the file, not from today's encoder, so a codec change cannot move
   the script along with the firmware.
   Re-recorded 2026-12-06 for the steering reference rule (a DRIVE target not further along the reference's lead
   takes the reference back toward the measurement): only arm_drive_disarm's frames from the turn back to straight
   (tick 4040) to its end changed; every other script is byte-identical.
   Re-recorded 2026-12-08 for the measured steering zero (raw 3938 in place of the 2048 placeholder): 326 STATE
   frames differ, in two fields only -- the steering KTH alt_crc_errors counter (raw 3938's frames fail the other CRC
   variant, 2048's did not) and the lowest byte of steering_rad (float rounding from another raw base); every other
   field and every reply frame is byte-identical.
   Re-recorded 2026-12-08 for wheel_duty_sign (+1, -1) and the steering PI kp 2.0 / out_max 0.5 (user, on the
   floor): 959 output frames differ -- every one in the 4-byte vehicle_calibration (a new calibration id) and the
   frame CRC, and those where the steering moves in the steering fields the larger gain changes.
   Re-recorded 2026-12-08 for the battery tail (docs/plans/2026-12-08-battery-voltage.md 1): all 959 STATE output
   frames grow from 109 to 111 payload bytes by battery_adc 0x0000 (the model has no PC5 input) and a new CRC;
   every earlier byte, every input and every reply frame is identical.
   Re-recorded 2026-12-09 for wheel_count_sign (-1, +1) (lead: L counted forward negative): 959 output frames differ,
   every one only in the 4-byte vehicle_calibration and the frame CRC -- the shared vehicle model wires the raw counts
   by the same sign, so every count, speed and verdict is byte-identical.
   Re-recorded 2026-12-21 for the gear ratio 100 (user; 80 before): 959 output frames differ, only in the wheel counts
   and rates, the wheel duties the loop makes of them, the vehicle_calibration and the frame CRC.
   Re-recorded 2026-12-21 for the wheel radius 0.127 m (S8): 959 output frames differ, every one only in the 4-byte
   vehicle_calibration and the frame CRC -- the board does not compute with the radius.
   Re-recorded 2026-12-27 for the faster steering of 2026-12-23 (8916aceda: steering kp 5 -> 8, the reference's rate
   0.5 -> 3 rad/s): 350 STATE frames of arm_drive_disarm differ, from the first turn (tick 3040) on, only in steering_rad,
   the steering duty, the steering KTH alt_crc_errors counter (it counts by the angles passed) and the frame CRC. With
   those two values put back the frames of 2026-12-21 are written again, byte for byte. The falling duty of 2026-12-24
   changes none and is not seen here: no script drives a wheel open loop, or past the 3 rad/s it starts from (2 at most). */
#include <stdlib.h>
#include <string.h>

#include "board/board.h"
#include "board/board_config.h"
#include "board/board_hal.h"
#include "fw/app.h"
#include "fw/link.h"
#include "fw_test.h"
#include "plant.h"
#include "regmodel.h"

#ifndef FW_GOLDEN_FILE
#error "FW_GOLDEN_FILE: the golden frame file"
#endif

typedef struct {
    plant p;
    uint32_t now;
    uint32_t tick;
    drive_outputs out;
    uint8_t rx[256];
    size_t rx_n, rx_off;
    bool nfault_l, no_kth;
} world;

static world W;
static fw_app A;
static drive_config cfg;
static uint16_t seq;

/* the recording (record mode) or the expectation (compare mode): one line per event */
enum { MAX_LINES = 20000, MAX_HEX = 2 * 256 + 1 };
typedef struct {
    char kind; /* 'S' scenario, 'I' input frame, 'O' output frame */
    uint32_t tick;
    char hex[MAX_HEX];
} line;
static line *L;
static int n_lines, cursor;
static bool recording;
static int scenario_outputs_mismatched;

static void to_hex(const uint8_t *b, size_t n, char *out)
{
    static const char d[] = "0123456789abcdef";
    for (size_t i = 0; i < n; i++) {
        out[2 * i] = d[b[i] >> 4];
        out[2 * i + 1] = d[b[i] & 15u];
    }
    out[2 * n] = 0;
}

static size_t from_hex(const char *h, uint8_t *out, size_t cap)
{
    size_t n = strlen(h) / 2;
    if (n > cap) {
        return 0;
    }
    for (size_t i = 0; i < n; i++) {
        unsigned v;
        sscanf(h + 2 * i, "%2x", &v);
        out[i] = (uint8_t)v;
    }
    return n;
}

static void push(char kind, uint32_t tick, const char *hex)
{
    CHECK(n_lines < MAX_LINES);
    if (n_lines < MAX_LINES) {
        L[n_lines].kind = kind;
        L[n_lines].tick = tick;
        snprintf(L[n_lines].hex, sizeof L[n_lines].hex, "%s", hex);
        n_lines++;
    }
}

/* compare mode: the next line, which must be of this kind */
static line *expect(char kind)
{
    if (cursor >= n_lines || L[cursor].kind != kind) {
        return NULL;
    }
    return &L[cursor++];
}

static uint32_t hal_now(void *c)
{
    (void)c;
    return W.now;
}

static void hal_read(void *c, drive_inputs *in)
{
    (void)c;
    plant_inputs(&W.p, in);
    if (W.nfault_l) {
        in->nfault_low[DRIVE_CH_L] = true;
    }
    if (W.no_kth) {
        in->abs_frame[0] = in->abs_frame[1] = 0xFFFFu;
    }
}

static void hal_write(void *c, const drive_outputs *out)
{
    (void)c;
    W.out = *out;
    motor_out_apply(out);
}

static size_t hal_link_read(void *c, uint8_t *buf, size_t cap)
{
    (void)c;
    size_t n = W.rx_n - W.rx_off < cap ? W.rx_n - W.rx_off : cap;
    memcpy(buf, W.rx + W.rx_off, n);
    W.rx_off += n;
    return n;
}

static bool hal_link_write(void *c, const uint8_t *f, size_t len)
{
    (void)c;
    char hex[MAX_HEX];
    if (len > 256) {
        CHECK(len <= 256);
        return true;
    }
    to_hex(f, len, hex);
    if (recording) {
        push('O', W.tick, hex);
    } else {
        line *e = expect('O');
        if (e == NULL || e->tick != W.tick || strcmp(e->hex, hex) != 0) {
            if (scenario_outputs_mismatched++ < 5) {
                fprintf(stderr, "output frame differs at tick %u: got %s, expected %s (tick %u)\n",
                        (unsigned)W.tick, hex, e ? e->hex : "<none>", e ? (unsigned)e->tick : 0u);
            }
            fw_test_failures++;
        }
    }
    return true;
}

static bool hal_spi_start(void *c, uint8_t ch, uint16_t tx, uint32_t tag)
{
    (void)c;
    return plant_spi_start(&W.p, ch, tx, tag);
}

static bool hal_spi_take(void *c, uint8_t *ch, uint16_t *rx, uint32_t *tag)
{
    (void)c;
    return plant_spi_take(&W.p, ch, rx, tag);
}

static void hal_kick(void *c)
{
    (void)c;
}

static const fw_hal HAL = {0,          hal_now,       hal_read, hal_write, hal_link_read, hal_link_write,
                           hal_spi_start, hal_spi_take, hal_kick,  0,         0};

static void tick(void)
{
    W.now += 1000u;
    W.tick++;
    fw_app_tick(&A);
    regmodel_uev();
    plant_step(&W.p, &W.out, 1e-3);
}

static void ticks(int n)
{
    for (int i = 0; i < n; i++) {
        tick();
    }
}

/* One link frame then one tick. Record: today's encoder writes it and the bytes are kept; compare: the
   kept bytes are fed, whatever the message asked for (only its place in the script matters). */
static void send(link_msg m)
{
    char hex[MAX_HEX];
    W.rx_n = W.rx_off = 0;
    if (recording) {
        m.seq = ++seq;
        W.rx_n = link_encode(&m, W.rx, sizeof W.rx);
        CHECK(W.rx_n > 0);
        to_hex(W.rx, W.rx_n, hex);
        push('I', W.tick + 1, hex);
    } else {
        line *e = expect('I');
        CHECK(e != NULL && e->tick == W.tick + 1);
        if (e != NULL) {
            W.rx_n = from_hex(e->hex, W.rx, sizeof W.rx);
        }
    }
    tick();
}

static void boot(const char *name)
{
    memset(&W, 0, sizeof W);
    seq = 0;
    scenario_outputs_mismatched = 0;
    if (recording) {
        push('S', 0, name);
    } else {
        line *e = expect('S');
        CHECK(e != NULL && strcmp(e->hex, name) == 0);
    }
    cfg = *board_drive_config();
    cfg.outputs_locked = false; /* an output build, as the operating image (design 2) */
    cfg.estop_wired = true;
    CHECK(drive_config_valid(&cfg));
    regmodel_reset();
    motor_out_safe_init();
    motor_out_wake_drivers();
    plant_init(&W.p, &cfg);
    W.now = 1000u;
    CHECK(fw_app_init(&A, &HAL, &cfg, 10, 0x1234u, DRIVE_RESET_POWER));
    for (int i = 0; i < 500 && A.d.mode != DRIVE_MODE_DISARMED; i++) {
        tick();
    }
    CHECK_EQ_U(A.d.mode, DRIVE_MODE_DISARMED);
    for (int ch = 0; ch < 4; ch++) {
        regmodel_allow(ch, RM_ALLOW_FWD | RM_ALLOW_REV);
    }
}

static link_msg arm12(void) /* the 12-byte ARM: no teleop flags */
{
    link_msg m = {.type = LINK_ARM};
    m.u.arm = (link_arm){.boot_id = A.d.boot_id, .echo_mcu_time_us = A.d.time_us};
    return m;
}

static link_msg drive_cmd(float wheel, float steer)
{
    link_msg m = {.type = LINK_DRIVE};
    m.u.drive = (link_drive){.left_wheel_rad_s = wheel,
                             .right_wheel_rad_s = wheel,
                             .steering_rad = steer,
                             .lift_m = (float)W.p.lift_m,
                             .valid_after_echo_ms = 150,
                             .flags = LINK_DRIVE_FLAG_LIFT_HOLD,
                             .arm_gen = A.d.arm_gen,
                             .boot_id = A.d.boot_id,
                             .echo_mcu_time_us = A.d.time_us};
    return m;
}

static link_msg simple(uint8_t type)
{
    link_msg m = {.type = type};
    m.u.clear.boot_id = A.d.boot_id;
    return m;
}

/* 12 B ARM -> zero DRIVE -> forward, a turn, back -> DISARM -> standing */
static void arm_drive_disarm(void)
{
    boot("arm_drive_disarm");
    send(arm12());
    send(drive_cmd(0.0f, 0.0f));
    for (int i = 0; i < 300; i++) {
        send(drive_cmd(2.0f, 0.0f));
        ticks(9);
    }
    CHECK_EQ_U(A.d.mode, DRIVE_MODE_ARMED);
    CHECK(W.p.wheel_rad_s[0] > 1.0 && W.p.wheel_rad_s[1] > 1.0);
    for (int i = 0; i < 100; i++) {
        send(drive_cmd(1.0f, 0.15f));
        ticks(9);
    }
    for (int i = 0; i < 200; i++) {
        send(drive_cmd(-1.5f, 0.0f));
        ticks(9);
    }
    send(simple(LINK_DISARM));
    ticks(500);
    CHECK_EQ_U(A.d.mode, DRIVE_MODE_DISARMED);
}

/* a driver fault while rolling -> FAULT; the fault gone, a 12 B ARM is refused LATCHED */
static void arm_in_fault(void)
{
    boot("arm_in_fault");
    send(arm12());
    send(drive_cmd(0.0f, 0.0f));
    for (int i = 0; i < 100; i++) {
        send(drive_cmd(2.0f, 0.0f));
        ticks(9);
    }
    W.nfault_l = true;
    send(drive_cmd(2.0f, 0.0f));
    ticks(200);
    CHECK_EQ_U(A.d.mode, DRIVE_MODE_FAULT);
    W.nfault_l = false;
    ticks(100);
    send(arm12());
    ticks(300);
    CHECK_EQ_U(A.d.mode, DRIVE_MODE_FAULT); /* refused: LATCHED */
}

/* a missing KTH before arming: the 12 B ARM is taken with that axis cut (plan 2026-12-11-fw-minimal-stops row 17,
   re-recorded then; the two scenarios above stayed byte-identical) */
static void arm_without_kth(void)
{
    boot("arm_without_kth");
    W.no_kth = true;
    ticks(200);
    send(arm12());
    CHECK_EQ_U(A.d.mode, DRIVE_MODE_ARMED);
    CHECK(A.d.steer_cut);
    send(simple(LINK_DISARM));
    ticks(300);
    CHECK_EQ_U(A.d.mode, DRIVE_MODE_DISARMED);
    W.no_kth = false;
    ticks(200);
    send(arm12());
    send(drive_cmd(0.0f, 0.0f));
    for (int i = 0; i < 50; i++) {
        send(drive_cmd(1.0f, 0.0f));
        ticks(9);
    }
    CHECK_EQ_U(A.d.mode, DRIVE_MODE_ARMED);
    send(simple(LINK_DISARM));
    ticks(200);
}

static void load(void)
{
    FILE *f = fopen(FW_GOLDEN_FILE, "r");
    CHECK(f != NULL);
    if (f == NULL) {
        return;
    }
    char buf[MAX_HEX + 64];
    while (fgets(buf, sizeof buf, f) && n_lines < MAX_LINES) {
        line *l = &L[n_lines];
        unsigned t;
        if (sscanf(buf, "%c %u %s", &l->kind, &t, l->hex) == 3) {
            l->tick = t;
            n_lines++;
        }
    }
    fclose(f);
}

static void save(void)
{
    FILE *f = fopen(FW_GOLDEN_FILE, "w");
    CHECK(f != NULL);
    if (f == NULL) {
        return;
    }
    for (int i = 0; i < n_lines; i++) {
        fprintf(f, "%c %u %s\n", L[i].kind, (unsigned)L[i].tick, L[i].hex);
    }
    fclose(f);
}

int main(void)
{
    L = calloc(MAX_LINES, sizeof *L);
    if (L == NULL) {
        return 1;
    }
    recording = getenv("FW_GOLDEN_RECORD") != NULL;
    if (!recording) {
        load();
    }
    arm_drive_disarm();
    arm_in_fault();
    arm_without_kth();
    if (recording) {
        save();
        printf("recorded %d lines to %s\n", n_lines, FW_GOLDEN_FILE);
    } else {
        CHECK_EQ_I(cursor, n_lines); /* every recorded frame was written again */
    }
    free(L);
    return fw_test_failures;
}
