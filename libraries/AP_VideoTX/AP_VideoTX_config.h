#pragma once

#include <AP_HAL/AP_HAL_Boards.h>
#include <AP_OSD/AP_OSD_config.h>
#include <AP_MSP/AP_MSP_config.h>

#ifndef AP_VIDEOTX_ENABLED
#define AP_VIDEOTX_ENABLED 1
#endif

#ifndef AP_TRAMP_ENABLED
#define AP_TRAMP_ENABLED AP_VIDEOTX_ENABLED && OSD_ENABLED && HAL_PROGRAM_SIZE_LIMIT_KB>1024
#endif

#ifndef AP_SMARTAUDIO_ENABLED
#define AP_SMARTAUDIO_ENABLED AP_VIDEOTX_ENABLED
#endif

// AP_MSP_VIDEOTX_ENABLED defaults in AP_MSP/AP_MSP_config.h (included above)

// the band and power tables a VTX declares for itself. Only MSP VTXs do, and
// MSP VTX control needs it, so it follows that rather than being set on its own
#define AP_VIDEOTX_DEVICE_TABLE_ENABLED (AP_VIDEOTX_ENABLED && AP_MSP_VIDEOTX_ENABLED)

