#include "board/board_config.h"

bool board_config_valid(const drive_config *c)
{
    return drive_config_valid(c) && (c->outputs_locked || c->commission_build || c->estop_waived) &&
           !c->estop_wired;
}
