// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include "FlashOps.h"

typedef struct {
    uint32_t size;
    uint32_t crc;
    uint32_t origin;
    uint32_t magic;
} MSPM0_ImageHeader;

#ifdef __cplusplus
extern "C" {
#endif

bool mspm0_image_header_valid(const MSPM0_ImageHeader *header);
bool mspm0_stage_clear(void);
bool mspm0_stage_write(uint32_t offset, const uint8_t *data, size_t length);
bool mspm0_stage_commit(const MSPM0_ImageHeader *header);
bool mspm0_select_application(uint32_t vectors[2]);

#ifdef __cplusplus
}
#endif
