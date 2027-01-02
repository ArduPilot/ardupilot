// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <AP_HAL/HAL.h>

class HAL_MSPM0 : public AP_HAL::HAL {
public:
    HAL_MSPM0();
    void run(int argc, char * const argv[], Callbacks *callbacks) const override;
};
