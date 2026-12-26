#pragma once

#include "AP_HAL_Empty.h"

class Empty::Semaphore : public AP_HAL::Semaphore {
public:

    bool give() override;
    bool take(uint32_t timeout_ms) override;
    bool take_nonblocking() override WARN_IF_UNUSED;
    bool check_owner() WARN_IF_UNUSED { return true; }
private:
    bool _taken;
};
