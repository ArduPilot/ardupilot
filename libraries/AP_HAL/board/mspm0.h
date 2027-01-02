// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <hwdef.h>
#include <AP_HAL_ChibiOS/hwdef/scripts/defaults_periph.h>
#include <AP_HAL_ChibiOS/MSPM0/FlashLayout.h>
#ifdef __cplusplus
#include <AP_HAL_ChibiOS/MSPM0/Semaphores.h>
#endif

#define CONFIG_HAL_BOARD_SUBTYPE HAL_BOARD_SUBTYPE_NONE
// Lowest class defined. The 40 MHz Cortex-M0+ has no FPU and is well below it.
#define HAL_CPU_CLASS HAL_CPU_CLASS_150
#define HAL_WITH_EKF_DOUBLE 0
#define HAL_MEM_CLASS HAL_MEM_CLASS_64
// The application slot, not the whole 512 KiB: the rest holds the bootloader,
// update staging and parameters.
#define HAL_PROGRAM_SIZE_LIMIT_KB (MSPM0_APP_CAPACITY / 1024U)
#define HAL_STORAGE_SIZE 4096
#define HAL_STORAGE_SIZE_AVAILABLE HAL_STORAGE_SIZE

#define HAL_HAVE_BOARD_VOLTAGE 0
#define HAL_HAVE_SERVO_VOLTAGE 0
#define HAL_HAVE_SAFETY_SWITCH 0
#define HAL_Semaphore MSPM0::Semaphore
#define HAL_BinarySemaphore MSPM0::BinarySemaphore
