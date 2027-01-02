// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "FlashLayout.h"

#ifdef __cplusplus
extern "C" {
#endif

bool mspm0_flash_read(uint32_t address, void *data, size_t length);
// Parameter journal only. Returns 0 while busy, 1 on success or -1 on failure.
int mspm0_flash_param_erase_step(uint32_t address);
bool mspm0_flash_erase_sector(uint32_t address);
bool mspm0_flash_program_word(uint32_t address, const uint32_t data[2]);

#ifdef __cplusplus
}
#endif
