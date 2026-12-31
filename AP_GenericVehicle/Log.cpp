#include "AP_GenericVehicle.h"

#if HAL_LOGGING_ENABLED

const struct LogStructure AP_GenericVehicle::log_structure[] = {
    LOG_COMMON_STRUCTURES,
};

uint8_t AP_GenericVehicle::get_num_log_structures() const
{
    return ARRAY_SIZE(log_structure);
}

#endif  // HAL_LOGGING_ENABLED
