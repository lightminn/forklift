/* One control cycle over a board HAL table (design section 3). Every HAL call is
   non-blocking; a board provides the table once its pins and peripherals are fixed. */
#ifndef FW_APP_H
#define FW_APP_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "fw/drive.h"
#include "fw/link.h"

typedef struct {
    void *ctx;
    uint32_t (*now_us)(void *ctx);
    /* Fills the input snapshot except now_us and cycle_overrun (set by the app). */
    void (*read_inputs)(void *ctx, drive_inputs *in);
    void (*write_outputs)(void *ctx, const drive_outputs *out);
    size_t (*link_read)(void *ctx, uint8_t *buf, size_t cap);
    /* Queues the whole frame or nothing. */
    bool (*link_write_frame)(void *ctx, const uint8_t *frame, size_t len);
    /* Starts one DRV8244 transaction (false = cannot start now, e.g. the bus is busy). */
    bool (*drv_spi_start)(void *ctx, uint8_t ch, uint16_t tx, uint32_t tag);
    /* A completed transaction, if any, with the tag it was started with. */
    bool (*drv_spi_take)(void *ctx, uint8_t *ch, uint16_t *rx, uint32_t *tag);
    void (*watchdog_kick)(void *ctx);
    /* Optional (NULL on the boards): after each link frame the core handled, with the mode and the active command
       expiry it found just before handling it (-1: none) -- the MCU model's --accept-log (real HIL 6a). */
    void (*frame_handled)(void *ctx, const link_msg *m, uint8_t prior_mode, int64_t prior_expiry_us,
                          const drive *after);
#if defined(FW_CORE_BENCH)
    /* Optional, bench image only (contract 8.4): the link's connection generation, settled when a change is
       done; *busy while one is in progress (the tick then reads no byte); *since_us the HAL clock when the
       latest one began. NULL: no connection changes. */
    uint32_t (*link_conn)(void *ctx, bool *busy, uint32_t *since_us);
#endif
} fw_hal;

typedef struct {
    const fw_hal *hal;
    drive d;
    link_rx rx;
    uint16_t tx_seq;
    uint64_t state_period_us, next_state_us;
    uint16_t state_slot; /* the scheduled report period of the last STATE (plan 2.6) */
    uint32_t last_tick_us;
    uint16_t cycle_overruns; /* saturating */
    uint32_t state_drops;    /* STATE frames the link could not take */
#if defined(FW_CORE_BENCH)
    uint32_t conn_seen;     /* the link_conn generation last handled */
    uint16_t bench_dropped; /* STATE/BENCH_STATE pairs the link could not take (saturating) */
#endif
} fw_app;

/* false for an invalid drive config, boot_id 0, state_period_ms 0 or an unknown reset_cause.
   reset_cause is DRIVE_RESET_* from the board's reset flags, carried in every STATE. */
bool fw_app_init(fw_app *app, const fw_hal *hal, const drive_config *cfg, uint32_t state_period_ms,
                 uint32_t boot_id, uint8_t reset_cause);

/* Order: SPI responses -> inputs -> drive_begin -> received messages -> drive_finish ->
   outputs -> next SPI frame -> STATE -> watchdog. */
void fw_app_tick(fw_app *app);

#endif
