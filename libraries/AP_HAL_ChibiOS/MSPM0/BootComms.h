// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <stdint.h>

// Bootloader and application exchange through the SYSCTL SHUTDNSTORE bytes.
// They persist through BOOTRST, SYSRST and BOR and are cleared only by POR.
//
// REQUEST byte: written by the application before a reset, consumed by the bootloader.
// CAUSE byte:   written by the bootloader before starting the application. RSTCAUSE is
//               read-to-clear, so the bootloader reads it and forwards it here with
//               MSPM0_BOOT_CAUSE_VALID set. The application clears the byte after
//               reading. A zero byte means an older bootloader that did not read
//               RSTCAUSE, and the application reads RSTCAUSE itself.
// STATE byte:   PENDING when the bootloader starts the application, FWOK once the
//               application has run for 30 s. A watchdog reset while still PENDING
//               keeps the bootloader resident so a fixed firmware can be loaded, as
//               the ArduPilot bootloader does with RTC_BOOT_FWOK.
// NODE byte:    the application's DroneCAN node ID, so the bootloader can rejoin the
//               bus without a dynamic node ID allocator.

#define MSPM0_BOOT_REQUEST_BYTE     DL_SYSCTL_SHUTDOWN_STORAGE_BYTE_0
#define MSPM0_BOOT_CAUSE_BYTE       DL_SYSCTL_SHUTDOWN_STORAGE_BYTE_1
#define MSPM0_BOOT_STATE_BYTE       DL_SYSCTL_SHUTDOWN_STORAGE_BYTE_2
#define MSPM0_BOOT_NODE_BYTE        DL_SYSCTL_SHUTDOWN_STORAGE_BYTE_3

#define MSPM0_BOOT_REQUEST_NONE     0x00U
// Application asks the bootloader to stay resident as a DroneCAN node.
#define MSPM0_BOOT_REQUEST_HOLD     0xB1U

// 0xD0..DF are retained until the app reads them. Bits 3:2 are the
// reason (panic, assert, task overflow, MSP guard), 1:0 the context.
#define MSPM0_CRASH_TAG 0xD0U
#define MSPM0_IS_CRASH(x) (((x) & 0xF0U) == MSPM0_CRASH_TAG)

#define MSPM0_BOOT_CAUSE_VALID      0x80U
#define MSPM0_BOOT_CAUSE_MASK       0x1FU

#define MSPM0_BOOT_STATE_PENDING    0xA5U
#define MSPM0_BOOT_STATE_FWOK       0x5AU
#define MSPM0_BOOT_FWOK_MS          30000U

#ifdef __cplusplus
extern "C" {
#endif
// Application side, implemented in system.cpp.
uint8_t mspm0_take_crash(void);
void mspm0_boot_set_node_id(uint8_t node_id);
#ifdef __cplusplus
}
#endif
