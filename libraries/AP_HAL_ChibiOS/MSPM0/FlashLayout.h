// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

// MAIN flash is two 256 KiB banks. The application runs from bank 0; staging,
// parameters and the image manifests are all in bank 1.
#define MSPM0_FLASH_END          0x80000U
#define MSPM0_FLASH_SECTOR       0x00400U
#define MSPM0_PARAMS_START       0x78000U
#define MSPM0_PARAMS_SLOT_SIZE   0x01400U
#define MSPM0_PARAMS_SLOTS       6U

#define MSPM0_BOOT_LIMIT         0x08000U
#define MSPM0_APP_START          0x08000U
#define MSPM0_APP_CAPACITY       0x38000U
#define MSPM0_STAGE_START        0x40000U
#define MSPM0_ACTIVE_MANIFEST    0x7F800U
#define MSPM0_STAGE_MANIFEST     0x7FC00U
#define MSPM0_IMAGE_MAGIC        0x314D304DU
#define MSPM0_APP_STACK_TOP      0x20210000U
