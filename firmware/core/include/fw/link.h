/* mcu-link/3 messages (docs/interfaces/2026-10-22-mcu-link-contract.md). */
#ifndef FW_LINK_H
#define FW_LINK_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "fw/crc.h"

#define LINK_VERSION 4u
#define LINK_BODY_MAX 117u /* v4: the 111-byte STATE payload (battery tail, battery plan 1) + 6 */
#define LINK_WIRE_MAX 120u /* COBS(LINK_BODY_MAX) + delimiter, with room for one more code */

#define LINK_DRIVE 0x01u
#define LINK_ARM 0x02u
#define LINK_DISARM 0x03u
#define LINK_CLEAR_FAULTS 0x04u
#define LINK_COMMISSION 0x05u /* v2: FW_COMMISSION builds only */
#define LINK_STATE 0x81u
/* Bench extension (contract section 8, wire generation bench7): decoded only by a core compiled with
   FW_CORE_BENCH (the bench image and the host tests); every other image drops these types as unknown. */
#define LINK_BENCH_SET 0x06u
#define LINK_BENCH_HOLD 0x07u /* bench7 (plan 4.3 A1b-2) */
#define LINK_BENCH_ARM 0x08u
#define LINK_BENCH_STATE 0x82u

#define LINK_DRIVE_FLAG_LIFT_HOLD 0x01u
/* lift L2a-2 (plan 3): lower the forks open loop while held, only in an arming whose lift the sensor cut, on an image
   with FW_CORE_LIFT_OPEN; every other image and state refuses it as bad_value */
#define LINK_DRIVE_FLAG_LIFT_LOWER 0x02u
/* lift by drive time (docs/plans/2026-12-17-lift-by-drive-time.md 2): raise them the same way and under the same
   conditions; never with LIFT_LOWER or LIFT_HOLD. With either bit lift_m is no height but the press's duty: 0 the
   board's own, above 0 that size up to the board's cap */
#define LINK_DRIVE_FLAG_LIFT_RAISE 0x04u

typedef struct {
    float left_wheel_rad_s, right_wheel_rad_s, steering_rad, lift_m;
    uint16_t valid_after_echo_ms;
    uint8_t flags;
    uint16_t arm_gen;
    uint32_t boot_id;
    uint64_t echo_mcu_time_us;
} link_drive;

/* ARM teleop_flags (13-byte ARM, teleop degraded-parts plan 1.1) */
#define LINK_ARM_DEGRADE 0x01u
#define LINK_ARM_STEER_OFF 0x02u
#define LINK_ARM_LIFT_OFF 0x04u
#define LINK_ARM_FLAGS_DEFINED 0x07u

typedef struct {
    uint32_t boot_id;
    uint64_t echo_mcu_time_us;
    uint8_t teleop_flags; /* 0 for the 12-byte ARM */
    bool flags_present;   /* the 13-byte ARM: encode sends the byte, decode saw it */
} link_arm;

typedef struct {
    uint32_t boot_id;
} link_clear;

/* v2, contract 3.4: one axis's open-loop duty for axis-by-axis commissioning. */
typedef struct {
    uint8_t axis; /* 0 L, 1 R, 2 M (steering), 3 H (lift) */
    int16_t duty_e4;
    uint16_t valid_after_echo_ms;
    uint16_t arm_gen;
    uint32_t boot_id;
    uint64_t echo_mcu_time_us;
} link_commission;

typedef struct {
    uint64_t mcu_time_us;
    uint32_t boot_id;
    uint16_t arm_gen, last_rx_seq;
    uint8_t mode, reject_reason;
    uint32_t fault_flags;
    int32_t wheel_count_left, wheel_count_right;
    float wheel_rate_left_rad_s, wheel_rate_right_rad_s, steering_rad, lift_m;
    int16_t current_ma[4], duty_e4[4];
    uint8_t driver_status[4];
    uint16_t rx_errors, cycle_overruns;
    uint8_t flags;
    uint8_t reset_cause; /* v2 */
    /* v3, contract 3.3: per axis (0 M steering, 1 H lift) fresh KTH7801 frames, configured-variant CRC
       errors, other-variant CRC errors; each 16-bit modular, cleared only at boot. */
    uint16_t kth_frames[2], kth_crc_errors[2], kth_alt_crc_errors[2];
    /* v4, lift multi-turn plan 2.6: the lift's multi-turn count (raw sensor direction, 32-bit modular), its origin
       (L1: the first trusted count), the loss epoch, lift_status (LINK_LIFT_* bits 0-5, the last loss cause in bits
       6-7), counted 0x0000 frames (modular), the peak counted step (counts/ms, saturated), the short calibration id,
       the scheduled report slot (modular) and the longest acquisition interval (µs, saturated). */
    int32_t lift_count, lift_origin_count;
    uint16_t lift_epoch;
    uint8_t lift_status;
    uint16_t lift_zero_frames, lift_peak_step;
    uint32_t vehicle_calibration;
    uint16_t state_slot, lift_interval_max_us;
    uint16_t lift_count_age_us; /* the reported count's acquisition age at mcu_time_us, saturated (0xFFFF: none) */
    /* version 4 battery tail (docs/plans/2026-12-08-battery-voltage.md 1): PC5's averaged 16-bit ADC counts, 0 = no
       reading. battery_present selects the 111-byte form; the core always sets it, a zeroed message is the
       109-byte form (no tail) -- as the 13-byte ARM's flags_present. */
    bool battery_present;
    uint16_t battery_adc;
} link_state;

/* v4 STATE.lift_status */
#define LINK_LIFT_HOMED 0x01u
#define LINK_LIFT_COUNT_VALID 0x02u
#define LINK_LIFT_COUNT_TENTATIVE 0x04u
#define LINK_LIFT_CURRENT_FRESH 0x08u
#define LINK_LIFT_HOMING 0x10u
#define LINK_LIFT_CURRENT_LIMITED 0x20u
#define LINK_LIFT_CAUSE_SHIFT 6u

#if defined(FW_CORE_BENCH)
/* Bench extension (contract 8): one run's settings, consumed once by the BENCH_ARM with its run_id. */
typedef struct {
    uint32_t boot_id;
    uint64_t echo_mcu_time_us;
    uint32_t run_id;
    uint8_t mode, axis, source;
    int8_t count_sign;
    uint32_t bypass;
    uint16_t duty_max_e4[4];
    uint32_t time_ms[4];
    int32_t stop_counts;
    uint8_t drv_cfg; /* bench14: the drivers' fault handling for this run (DRIVE_BENCH_DRV_*), appended */
    uint16_t current_limit_ma; /* bench16: a duty run's own current limit, mA (0: none; a hold's is BENCH_HOLD's) */
} link_bench_set;

typedef struct {
    uint32_t boot_id;
    uint64_t echo_mcu_time_us;
    uint32_t run_id;
} link_bench_arm;

/* bench7 (plan 4.3 A1b-2 decision 2): a hold run's command; the first accepted one fixes the target and settings,
   the later ones (identical) extend its deadline. */
typedef struct {
    uint32_t boot_id;
    uint16_t arm_gen;
    uint64_t echo_mcu_time_us;
    uint16_t valid_after_echo_ms;
    uint32_t run_id;
    uint8_t axis, source, target_kind;
    int32_t target_value;
    uint16_t cpr;
    float kp, ki, kd;
    uint16_t deadband_counts, duty_max_e4, min_duty_e4;
    int8_t sign;
    /* bench12 (user 2026-11-30): the most the hold's output may change in a second, duty e4/s (0: no limit) -- a step
       of the controller's output reset the Jetson through the mainboard's 19 V */
    uint16_t slew_e4_per_s;
    /* bench15 (user 2026-12-02): the hold's own current limit, mA (0: none) -- a held shaft at cap 0.15 and slew 6.7
       V/us passed the 5 A overcurrent latch in 0.37 s (hold_L_20261202_212607); the output is cut below this first */
    uint16_t current_limit_ma;
} link_bench_hold;

/* Sent right after its STATE (header seq pair_seq), as one write. Ages in ms, 0xFFFF = none yet. */
typedef struct {
    uint16_t pair_seq;
    uint32_t run_id, result_run_id;
    uint8_t axis, source, count_state, kth_lost;
    uint16_t raw_angle;
    int32_t cumulative, target, distance_ref, cut_position;
    uint8_t stop_reason, distance_confirm;
    uint16_t blocked, dropped_pairs, evidence_age_ms, end_evidence_age_ms;
    uint8_t mcu_bypass, drive, conn_gen, run_flags, result_axis, result_source; /* run_flags: bench6 (contract 8.5) */
    uint16_t deadband_entries; /* bench7: a hold run's deadband entries (out -> in), modular, kept until the next ARM */
    uint8_t result_bypass;     /* bench7: the result run's bypass bits, fixed at its end */
} link_bench_state;
#endif

typedef struct {
    uint8_t type;
    uint16_t seq;
    union {
        link_drive drive;
        link_arm arm;
        link_clear clear;
        link_commission commission;
        link_state state;
#if defined(FW_CORE_BENCH)
        link_bench_set bench_set;
        link_bench_hold bench_hold;
        link_bench_arm bench_arm;
        link_bench_state bench_state;
#endif
    } u;
} link_msg;

/* Wire bytes including the 0x00 delimiter, or 0 on failure. */
size_t link_encode(const link_msg *msg, uint8_t *wire, size_t cap);

typedef enum {
    LINK_OK = 0,
    LINK_BAD_COBS,
    LINK_BAD_CRC,
    LINK_BAD_VERSION,
    LINK_BAD_TYPE,
    LINK_BAD_LENGTH,
    LINK_OVERSIZE,
} link_status;

/* body = version .. crc (COBS already removed). */
link_status link_decode_body(const uint8_t *body, size_t len, link_msg *out);

typedef struct {
    uint8_t buf[LINK_WIRE_MAX];
    size_t len;
    bool overflow;
    uint16_t errors; /* saturating */
} link_rx;

void link_rx_init(link_rx *rx);

/* True when byte completes a valid message (written to out). Broken frames are counted. */
bool link_rx_feed(link_rx *rx, uint8_t byte, link_msg *out);

/* candidate is newer than last in modular 16-bit order. */
bool link_seq_newer(uint16_t candidate, uint16_t last);

#endif
