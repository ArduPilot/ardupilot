// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <stddef.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <assert.h>
#define TRUE 1
#define FALSE 0
#define HAL_USE_EFL TRUE
#define PLATFORM_EFL_USE_EFL1 TRUE
#define EFL_USE_MUTUAL_EXCLUSION FALSE
#define HAL_RET_SUCCESS 0
#define osalSysLock() ((void)0)
#define osalSysUnlock() ((void)0)
#define osalDbgAssert(cond, text) assert(cond)
#define osalDbgCheck(cond) assert(cond)
typedef int msg_t;
#include "hal_objects.h"
#include "hal_flash.h"
#include "hal_efl.h"
