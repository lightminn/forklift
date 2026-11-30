/* DRV8244S-Q1 (SPI variant) frames and initialisation sequencer (TI SLVSG24C 8.5-8.6). */
#ifndef FW_DRV8244_H
#define FW_DRV8244_H

#include <stdbool.h>
#include <stdint.h>

#define DRV8244_REG_FAULT_SUMMARY 0x01u
#define DRV8244_REG_STATUS1 0x02u
#define DRV8244_REG_COMMAND 0x08u
#define DRV8244_REG_CONFIG1 0x0Au /* SLVSG24C 8.6.1.7: bit3 OCP_RETRY, bit2 TSD_RETRY, bit1 VMOV_RETRY; reset 10h */
#define DRV8244_REG_CONFIG3 0x0Cu
#define DRV8244_REG_CONFIG4 0x0Du

/* Status byte of every SDO word (table 8-21): bits 7..6 always 11, then these. */
#define DRV8244_ST_FAULT 0x20u
#define DRV8244_ST_VMOV 0x10u
#define DRV8244_ST_VMUV 0x08u
#define DRV8244_ST_OCP 0x04u
#define DRV8244_ST_TSD 0x02u
#define DRV8244_ST_SPI_ERR 0x01u

uint16_t drv8244_write_frame(uint8_t addr, uint8_t data);
uint16_t drv8244_read_frame(uint8_t addr);
/* The two status MSBs are forced to 11; anything else means no device or a wiring fault. */
bool drv8244_response_valid(uint16_t sdo);
uint8_t drv8244_status_byte(uint16_t sdo);
/* The output mapping assumes PH/EN mode: CONFIG3.S_MODE must be 00b. */
bool drv8244_config3_valid(uint8_t config3);
#if defined(FW_CORE_BENCH)
/* bench11 (user 2026-11-30): a CONFIG1 value the next initialisation writes and reads back after CONFIG4 (0: none,
   CONFIG1 left at its reset value). The bench image sets TSD_RETRY so a driver that overheats re-enables itself once
   it has cooled 30 C instead of latching. */
#define DRV8244_CONFIG1_BENCH 0x14u /* SSC_DIS 1 (its reset value) | TSD_RETRY */
#define DRV8244_CONFIG1_TSD_RETRY 0x04u /* SLVSG24C 8.6.1.7 bit 2 */
#define DRV8244_CONFIG1_OCP_RETRY 0x08u /* SLVSG24C 8.6.1.7 bit 3 */
/* bench13 (lead 2026-11-30): the bench image's CONFIG3 -- TOFF 01b (its reset value), S_SR 100b = 17 V/us instead of
   the reset 000b = 1.2 V/us, S_MODE 00b (PH/EN). At 1.2 V/us a 12 V edge takes about 10 us, so at 20 kHz the switching
   loss V x I x f x V/SR (SLVSG24C table 7-1 note 4) is about 4.8 W at 2 A; at 17 V/us about 0.34 W. The other images
   keep the board configuration's value. */
#define DRV8244_CONFIG3_BENCH 0x50u
void drv8244_set_config1(uint8_t config1);
#endif

typedef struct {
    uint8_t step;
    uint32_t wait_start_us, wait_us;
    bool done, failed;
    uint8_t fault_summary; /* FAULT_SUMMARY read at the end */
} drv8244_init;

void drv8244_init_start(drv8244_init *ini, uint32_t now_us, uint32_t wake_wait_us);

/* Next frame to send, if any. last_sdo is the response to the previous frame. Runs with
   DRVOFF high: CLR_FLT re-enables the outputs. Unlocks CONFIG first because an MCU-only
   reset leaves the device locked from the previous run, and reads both CONFIG registers
   back. */
bool drv8244_init_next(drv8244_init *ini, uint32_t now_us, uint16_t last_sdo, uint8_t config3,
                       uint8_t config4, uint16_t *frame_out);

#endif
