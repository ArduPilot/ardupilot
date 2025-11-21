#include "AP_Baro_config.h"

#if AP_BARO_HALDEV_ENABLED

#include "AP_Baro_HALDev.h"

// constructor; dev is owned by the caller until the backend is added
AP_Baro_HALDev::AP_Baro_HALDev(AP_HAL::Device &__dev)
    : AP_Baro_Backend(AP::baro())
    , dev(&__dev)
    , _dev(&__dev)
{ }

// initialise sensor and register it with the frontend, returning it if
// it was found.  Deletes sensor and returns nullptr if it was not.
AP_Baro_HALDev *AP_Baro_HALDev::probe_sensor(AP_Baro_HALDev *sensor)
{
    if (sensor == nullptr) {
        return nullptr;
    }
    if (!sensor->init()) {
        delete sensor;
        return nullptr;
    }

    // device_type() may depend on what init() found, so register afterwards
    sensor->instance = sensor->_frontend.register_sensor();
    {
        // init() has registered the periodic callback, so take the bus lock
        WITH_SEMAPHORE(sensor->dev->get_semaphore());
        sensor->dev->set_device_type(sensor->device_type());
        sensor->set_bus_id(sensor->instance, sensor->dev->get_bus_id());
    }
    sensor->_frontend.set_type(sensor->instance, sensor->baro_type());

    return sensor;
}

#endif  // AP_BARO_HALDEV_ENABLED
