#include "AP_GenericVehicle.h"

const AP_Param::Info AP_GenericVehicle::var_info[] = {
    // @Param: FORMAT_VERSION
    // @DisplayName: Eeprom format version number
    // @Description: This value is incremented when changes are made to the eeprom format
    // @User: Advanced
    GSCALAR(format_version,         "FORMAT_VERSION", 0),

    // @Group:
    // @Path: ../libraries/AP_Vehicle/AP_Vehicle.cpp
    PARAM_VEHICLE_INFO,
    PARAM_VEHICLE_OBJECTS

#if HAL_GCS_ENABLED
    // @Group: MAV
    // @Path: ../libraries/GCS_MAVLink/GCS.cpp
    GOBJECTN(_gcs,                  gcs, "MAV",       GCS),
#endif

#if HAL_LOGGING_ENABLED
    // @Param: LOG_BITMASK
    // @DisplayName: Log bitmask
    // @Description: yes
    // @User: Standard
    GSCALAR(log_bitmask,    "LOG_BITMASK",          65535),
#endif

#if AP_INERTIALSENSOR_ENABLED
    // @Group: INS
    // @Path: ../libraries/AP_InertialSensor/AP_InertialSensor.cpp
    GOBJECT(ins,                    "INS",  AP_InertialSensor),
#endif  // AP_INERTIALSENSOR_ENABLED

#if AP_AHRS_ENABLED && HAL_NAVEKF2_AVAILABLE
    // @Group: EK2_
    // @Path: ../libraries/AP_NavEKF2/AP_NavEKF2.cpp
    GOBJECTN(ahrs.ekf2.EKF2, NavEKF2, "EK2_", NavEKF2),
#endif  // AP_AHRS_ENABLED && HAL_NAVEKF2_AVAILABLE

#if AP_AHRS_ENABLED && HAL_NAVEKF3_AVAILABLE
    // @Group: EK3_
    // @Path: ../libraries/AP_NavEKF3/AP_NavEKF3.cpp
    GOBJECTN(ahrs.ekf3.EKF3, NavEKF3, "EK3_", NavEKF3),
#endif  // AP_AHRS_ENABLED && HAL_NAVEKF3_AVAILABLE

#if AP_COMPASS_ENABLED
    // @Group: COMPASS_
    // @Path: ../libraries/AP_Compass/AP_Compass.cpp
    GOBJECT(compass,                "COMPASS_", Compass),
#endif  // AP_COMPASS_ENABLED

#if AP_BATTERY_ENABLED
    // @Group: BATT
    // @Path: ../libraries/AP_BattMonitor/AP_BattMonitor.cpp
    GOBJECT(battery,                "BATT", AP_BattMonitor),
#endif  // AP_BATTERY_ENABLED

    AP_VAREND
};

void AP_GenericVehicle::load_parameters(void)
{
    AP_Vehicle::load_parameters(g.format_version, Parameters::k_format_version);
}
