// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <AP_HAL_Empty/Util.h>

namespace MSPM0 {

class Util : public Empty::Util {
public:
    void set_hw_rtc(uint64_t time_utc_usec) override;
    uint64_t get_hw_rtc() const override;
    bool get_system_id_unformatted(uint8_t buf[], uint8_t &len) override;
    bool was_watchdog_reset() const override;
    uint32_t available_memory(void) override;
private:
    uint64_t rtc_epoch_us;
};

}
