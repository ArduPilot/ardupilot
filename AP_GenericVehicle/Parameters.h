#pragma once

#define AP_PARAM_VEHICLE_NAME genericvehicle

#include <AP_Param/AP_Param.h>

// Global parameter class.
//
class Parameters {
public:

    // must differ from every other vehicle's, so that parameters are
    // erased when changing from another vehicle's firmware
    static const uint16_t        k_format_version = 1000;

    enum {
        // Layout version number, always key zero.
        //
        k_param_format_version =   0,
        k_param_vehicle =   1,
#if HAL_GCS_ENABLED
        k_param_gcs =   2,
#endif

        // objects in PARAM_VEHICLE_OBJECTS
        k_param_BoardConfig = 3,
        k_param_barometer = 5,
        k_param_gps = 6,
        k_param_can_mgr = 7,
        k_param_ahrs = 8,

#if HAL_LOGGING_ENABLED
        k_param_log_bitmask = 4,
#endif
        k_param_ins = 9,
        k_param_NavEKF2 = 11,
        k_param_NavEKF3 = 12,
        k_param_compass = 15,
        k_param_battery = 16,
    };

    AP_Int16 format_version;
#if HAL_LOGGING_ENABLED
    AP_UInt32 log_bitmask;
#endif

};
