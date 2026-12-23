#pragma once

#include <stdbool.h>

#if defined(STM32H723xx)
#include "stm32h723xx.h"
#elif defined(STM32H7A3xx)
#include "stm32h7a3xx.h"
#else
#include "stm32h743xx.h"
#endif

#define STM32H7 1
#define STORAGE_FLASH_PAGE 6
