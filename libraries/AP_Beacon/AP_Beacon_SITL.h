#pragma once

#include "AP_Beacon_Backend.h"

#if AP_BEACON_SITL_ENABLED

#include <SITL/SITL.h>

class AP_Beacon_SITL : public AP_Beacon_Backend
{

public:
    // constructor
    AP_Beacon_SITL(AP_Beacon &frontend);

    // update
    void update() override;

private:
    SITL::SIM *sitl;
    uint8_t next_beacon;
};

#endif // AP_BEACON_SITL_ENABLED
