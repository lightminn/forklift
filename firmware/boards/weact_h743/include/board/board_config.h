/* The board's drive_config and its checks (board design 3.7). Pure: host-tested. */
#ifndef BOARD_BOARD_CONFIG_H
#define BOARD_BOARD_CONFIG_H

#include <stdbool.h>

#include "fw/abs_axis.h"
#include "fw/drive.h"

/* The configuration this build runs with (commission_build, hil_plant from FW_BUILD; outputs
   locked). The core itself refuses hil_plant with commission_build or without outputs_locked. */
const drive_config *board_drive_config(void);

/* drive_config_valid plus the board's own rules (outputs locked, e-stop unwired while the schematic has no net).
   Raw 0 may lie inside a joint range: a stuck-low MISO is told apart in the core (abs_axis.h ABS_AXIS_ZERO_NEAR),
   not by keeping 0 outside the range (2026-12-08). */
bool board_config_valid(const drive_config *c);

#endif
