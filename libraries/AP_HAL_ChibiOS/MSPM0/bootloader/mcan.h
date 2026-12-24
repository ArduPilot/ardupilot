// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "node.h"

// Requires the MSPM0_CAN_* defines from hwdef-bl.dat. bl_can_send() and
// bl_can_receive() declared in node.h are implemented here.
bool bl_mcan_init(uint32_t (*millis)(void));
void bl_mcan_recover(void);
