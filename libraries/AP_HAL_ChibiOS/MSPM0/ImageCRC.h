// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <stdint.h>
#include <stddef.h>

// Reflected CRC-32/ISO-HDLC. Start at UINT32_MAX and invert the final state.
static inline uint32_t mspm0_crc32(uint32_t state, const void *data, size_t length)
{
    const uint8_t *src = (const uint8_t *)data;
    for (size_t i = 0; i < length; ++i) {
        state ^= src[i];
        for (unsigned bit = 0; bit < 8; ++bit) {
            state = (state >> 1) ^ (0xEDB88320U & (0U - (state & 1U)));
        }
    }
    return state;
}
