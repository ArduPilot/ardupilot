/*
   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program.  If not, see <http://www.gnu.org/licenses/>.

   The band and power tables a VTX declares for itself (betaflight's
   vtxtable), held for this boot: what the VTX can be set to, and the
   power each of its power levels gives
*/
#pragma once

#include "AP_VideoTX_config.h"

#if AP_VIDEOTX_DEVICE_TABLE_ENABLED

#include <AP_HAL/Semaphores.h>
#include <stdint.h>

class AP_VideoTX_DeviceTable
{
public:
    // betaflight's limits, which VTXs size their tables to
    static constexpr uint8_t MAX_BANDS = 8;
    static constexpr uint8_t MAX_CHANNELS = 8;
    static constexpr uint8_t MAX_POWER_LEVELS = 8;
    static constexpr uint8_t BAND_NAME_LENGTH = 8;
    static constexpr uint8_t POWER_LABEL_LENGTH = 3;

    struct Band {
        char name[BAND_NAME_LENGTH];
        char letter;
        bool factory;
        uint16_t freq_mhz[MAX_CHANNELS];
    };

    struct PowerLevel {
        // in the VTX's own units, by convention dBm
        uint16_t value;
        // what the user is shown, by convention the power in mW
        char label[POWER_LABEL_LENGTH];
        // the label's length as the VTX gave it; a longer one was cut
        uint8_t label_length;
    };

    // set the declared counts, emptying the table first if clear is set; false if larger than betaflight holds
    bool set_size(uint8_t num_bands, uint8_t num_channels, uint8_t num_power_levels, bool clear);
    // the declared counts
    void get_size(uint8_t &num_bands, uint8_t &num_channels, uint8_t &num_power_levels) const;

    // set a one based band, false past the declared bands
    bool set_band(uint8_t band, const Band &b);
    // a one based band and the declared channel count, false past any band betaflight holds
    bool get_band(uint8_t band, Band &b, uint8_t &num_channels) const;
    // set a one based power level, false past the declared levels
    bool set_power_level(uint8_t level, const PowerLevel &p);
    // a one based power level, false past any betaflight holds
    bool get_power_level(uint8_t level, PowerLevel &p) const;

    // power in mW of a one based power level, -1 if not known
    int32_t get_power_mw(uint8_t level) const;
    // true once the power of any of the levels is known
    bool has_known_power() const;
    // one based power level to select for a power in mW, 0 if no level's power is known
    uint8_t get_power_level_for_mw(uint16_t mw) const;
    // the powers the RC power switch steps through, 0 (pitmode) first; how many, 0 if no level's power is known
    uint8_t get_switch_powers_mw(uint16_t powers_mw[MAX_POWER_LEVELS + 1], uint16_t max_mw) const;
    // changes each time the power levels change
    uint8_t get_power_levels_changes() const;

private:
    // the range a level's value is taken as dBm in, for a label that is not a
    // number: from the least powerful built-in level (14dBm, 25mW), below which
    // a VTX's value is a mode rather than a power (ExpressLRS gives race mode
    // as 2), to the most VTX_POWER holds (45dBm, 31.6W)
    static constexpr uint8_t MIN_VALUE_DBM = 14;
    static constexpr uint8_t MAX_VALUE_DBM = 45;

    // power in mW of a one based power level, -1 if not known; the caller holds _sem
    int32_t level_power_mw(uint8_t level) const;

    // written by the thread talking to the VTX, read by the RC power switch on the main thread
    mutable HAL_Semaphore _sem;

    uint8_t _num_bands;
    uint8_t _num_channels;
    uint8_t _num_power_levels;
    // see get_power_levels_changes()
    uint8_t _power_levels_changes;
    Band _bands[MAX_BANDS];
    PowerLevel _power_levels[MAX_POWER_LEVELS];
};

#endif  // AP_VIDEOTX_DEVICE_TABLE_ENABLED
