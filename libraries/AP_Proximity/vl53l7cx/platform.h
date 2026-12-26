// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <stdint.h>
#include <string.h>

#define VL53L7CX_NB_TARGET_PER_ZONE 1U
#define SWAP_UINT16(x) (x)
#define SWAP_UINT32(x) (x)
#define VL53L7CX_DISABLE_AMBIENT_PER_SPAD
#define VL53L7CX_DISABLE_NB_SPADS_ENABLED
#define VL53L7CX_DISABLE_SIGNAL_PER_SPAD
#define VL53L7CX_DISABLE_RANGE_SIGMA_MM
#define VL53L7CX_DISABLE_REFLECTANCE_PERCENT
#define VL53L7CX_DISABLE_MOTION_INDICATOR

typedef struct {
    uint16_t address;
    void *device;
    uint8_t failed;
} VL53L7CX_Platform;

uint8_t VL53L7CX_RdByte(VL53L7CX_Platform *, uint16_t, uint8_t *);
uint8_t VL53L7CX_WrByte(VL53L7CX_Platform *, uint16_t, uint8_t);
uint8_t VL53L7CX_RdMulti(VL53L7CX_Platform *, uint16_t, uint8_t *, uint32_t);
uint8_t VL53L7CX_WrMulti(VL53L7CX_Platform *, uint16_t, uint8_t *, uint32_t);
void VL53L7CX_SwapBuffer(uint8_t *, uint16_t);
uint8_t VL53L7CX_WaitMs(VL53L7CX_Platform *, uint32_t);
