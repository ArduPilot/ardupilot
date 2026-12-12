#pragma once

#include <AP_HAL/AP_HAL_Boards.h>
#include <AP_BattMonitor/AP_BattMonitor_config.h>

#ifndef AP_RETURN_ENERGY_MONITOR_ENABLED
#define AP_RETURN_ENERGY_MONITOR_ENABLED (CONFIG_HAL_BOARD == HAL_BOARD_SITL && AP_BATTERY_ENABLED)
#endif
