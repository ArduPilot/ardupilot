// SPDX-License-Identifier: GPL-3.0-or-later

#include "Util.h"
#include "Board.h"
#include <algorithm>

void MSPM0::Util::set_hw_rtc(uint64_t time_utc_usec)
{
    const uint64_t since_boot = AP_HAL::micros64();
    rtc_epoch_us = time_utc_usec >= since_boot ? time_utc_usec - since_boot : 0;
}

uint64_t MSPM0::Util::get_hw_rtc() const
{
    return rtc_epoch_us == 0 ? 0 : rtc_epoch_us + AP_HAL::micros64();
}

bool MSPM0::Util::was_watchdog_reset() const
{
    return MSPM0::was_watchdog_reset();
}

uint32_t MSPM0::Util::available_memory(void)
{
    return MSPM0::free_memory();
}

bool MSPM0::Util::get_system_id_unformatted(uint8_t buf[], uint8_t &len)
{
    const uint32_t id[] = {0x4d305447U, FACTORYVALUE->DEVICEID,
                           FACTORYVALUE->USERID, FACTORYVALUE->TRACEID};
    len = std::min<uint8_t>(len, sizeof(id));
    memcpy(buf, id, len);
    return true;
}
