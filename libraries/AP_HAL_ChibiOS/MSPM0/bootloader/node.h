// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

// Minimal DroneCAN node for the MSPM0 bootloader: dynamic node ID allocation,
// NodeStatus, GetNodeInfo, RestartNode and firmware update through
// BeginFirmwareUpdate and File.Read. The image is the same .m0fw file the
// application accepts; it is written to the staging area and installed by the
// normal boot path after a restart.
//
// The node logic is hardware independent so it can be tested on the host.

#include <stdbool.h>
#include <stdint.h>
#include <canard.h>

#ifdef __cplusplus
extern "C" {
#endif

// Supplied by the target (bootloader/main.c, bootloader/mcan.c) or a host test.
uint32_t bl_millis(void);
bool bl_can_send(const CanardCANFrame *frame);
bool bl_can_receive(CanardCANFrame *frame);
void bl_unique_id(uint8_t id[16]);
void bl_restart(void);

// Why the bootloader is resident, reported as the NodeStatus vendor status code.
enum {
    BL_REASON_BAD_FIRMWARE = 1,
    BL_REASON_HOLD = 2,
    BL_REASON_WATCHDOG = 3,
};

// node_id 0 (or above 125) uses dynamic node ID allocation.
void bl_node_init(uint8_t node_id, uint16_t reason);
void bl_node_poll(void);
uint8_t bl_node_id(void);
bool bl_node_updating(void);

#ifdef __cplusplus
}
#endif
