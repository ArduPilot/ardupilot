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

   The band and power tables a VTX declares for itself. The table is kept
   as betaflight keeps its vtxtable, since that is what VTXs check theirs
   against when they read it back.
*/
#include "AP_VideoTX_DeviceTable.h"

#if AP_VIDEOTX_DEVICE_TABLE_ENABLED

#include "AP_VideoTX.h"
#include <AP_Math/AP_Math.h>
#include <string.h>

/*
  set the band, channel and power level counts the VTX declares. A VTX sets
  clear before it uploads a new table, and the old entries are emptied as
  betaflight empties them. Counts larger than betaflight holds are refused,
  leaving the table as it was
 */
bool AP_VideoTX_DeviceTable::set_size(uint8_t num_bands, uint8_t num_channels, uint8_t num_power_levels, bool clear)
{
    if (num_bands > MAX_BANDS || num_channels > MAX_CHANNELS || num_power_levels > MAX_POWER_LEVELS) {
        return false;
    }
    WITH_SEMAPHORE(_sem);
    if (clear || num_power_levels != _num_power_levels) {
        _power_levels_changes++;
    }
    _num_bands = num_bands;
    _num_channels = num_channels;
    _num_power_levels = num_power_levels;
    if (clear) {
        memset(_bands, 0, sizeof(_bands));
        memset(_power_levels, 0, sizeof(_power_levels));
    }
    return true;
}

void AP_VideoTX_DeviceTable::get_size(uint8_t &num_bands, uint8_t &num_channels, uint8_t &num_power_levels) const
{
    WITH_SEMAPHORE(_sem);
    num_bands = _num_bands;
    num_channels = _num_channels;
    num_power_levels = _num_power_levels;
}

// frequencies past the declared channel count are zeroed, as betaflight drops them
bool AP_VideoTX_DeviceTable::set_band(uint8_t band, const Band &b)
{
    WITH_SEMAPHORE(_sem);
    if (band == 0 || band > _num_bands) {
        return false;
    }
    Band &stored = _bands[band - 1];
    stored = b;
    for (uint8_t i = _num_channels; i < MAX_CHANNELS; i++) {
        stored.freq_mhz[i] = 0;
    }
    return true;
}

bool AP_VideoTX_DeviceTable::get_band(uint8_t band, Band &b, uint8_t &num_channels) const
{
    if (band == 0 || band > MAX_BANDS) {
        return false;
    }
    WITH_SEMAPHORE(_sem);
    b = _bands[band - 1];
    num_channels = _num_channels;
    return true;
}

bool AP_VideoTX_DeviceTable::set_power_level(uint8_t level, const PowerLevel &p)
{
    WITH_SEMAPHORE(_sem);
    if (level == 0 || level > _num_power_levels) {
        return false;
    }
    // a VTX may send a level again unchanged, which is not a change
    PowerLevel &stored = _power_levels[level - 1];
    if (stored.value != p.value || stored.label_length != p.label_length
        || memcmp(stored.label, p.label, sizeof(p.label)) != 0) {
        stored = p;
        _power_levels_changes++;
    }
    return true;
}

uint8_t AP_VideoTX_DeviceTable::get_power_levels_changes() const
{
    WITH_SEMAPHORE(_sem);
    return _power_levels_changes;
}

bool AP_VideoTX_DeviceTable::get_power_level(uint8_t level, PowerLevel &p) const
{
    if (level == 0 || level > MAX_POWER_LEVELS) {
        return false;
    }
    WITH_SEMAPHORE(_sem);
    p = _power_levels[level - 1];
    return true;
}

int32_t AP_VideoTX_DeviceTable::get_power_mw(uint8_t level) const
{
    WITH_SEMAPHORE(_sem);
    return level_power_mw(level);
}

/*
  the power in mW of a one based power level, -1 if not known. The label is
  what betaflight shows the user, and VTXs label their levels in mW, while
  the value is in the device's own units: dBm from OpenVTx and ExpressLRS
  and in betaflight's tables for HDZero, mW from others. So a label that is a number is the power,
  unless it was cut to fit ("1000" is kept as "100"), and the value is
  taken as dBm only for a label that is not ("MAX"), and only in the range
  of real VTX powers
 */
int32_t AP_VideoTX_DeviceTable::level_power_mw(uint8_t level) const
{
    if (level == 0 || level > _num_power_levels) {
        return -1;
    }
    const PowerLevel &p = _power_levels[level - 1];
    uint8_t i = 0;
    int32_t label_mw = 0;
    while (i < POWER_LABEL_LENGTH && p.label[i] >= '0' && p.label[i] <= '9') {
        label_mw = label_mw * 10 + (p.label[i] - '0');
        i++;
    }
    const uint8_t num_digits = i;
    while (i < POWER_LABEL_LENGTH && p.label[i] == ' ') {
        i++;
    }
    if (num_digits > 0 && i == POWER_LABEL_LENGTH && p.label_length <= POWER_LABEL_LENGTH) {
        return label_mw;
    }
    // a level the VTX has not given yet, or one whose value is not a power
    if (p.value < MIN_VALUE_DBM || p.value > MAX_VALUE_DBM) {
        return -1;
    }
    return AP_VideoTX::get_power_mw_for_dbm(uint8_t(p.value));
}

bool AP_VideoTX_DeviceTable::has_known_power() const
{
    WITH_SEMAPHORE(_sem);
    for (uint8_t level = 1; level <= _num_power_levels; level++) {
        if (level_power_mw(level) >= 0) {
            return true;
        }
    }
    return false;
}

/*
  the one based power level to select for a power in mW: for 0mW the VTX's
  first 0mW level. Otherwise the most powerful level not above it, the first
  of equals, or the least powerful if every level is above it, but never a
  0mW level: HDZero turns its RF off at one, so a power the user set is never
  taken to mean that. 0 if no level's power is known, or only 0mW levels
  when a power is asked for
 */
uint8_t AP_VideoTX_DeviceTable::get_power_level_for_mw(uint16_t mw) const
{
    WITH_SEMAPHORE(_sem);
    uint8_t best = 0;
    int32_t best_mw = -1;
    uint8_t lowest = 0;
    int32_t lowest_mw = INT32_MAX;
    for (uint8_t level = 1; level <= _num_power_levels; level++) {
        const int32_t level_mw = level_power_mw(level);
        if (level_mw < 0 || (mw > 0 && level_mw == 0)) {
            continue;
        }
        if (level_mw <= mw && level_mw > best_mw) {
            best = level;
            best_mw = level_mw;
        }
        if (level_mw < lowest_mw) {
            lowest = level;
            lowest_mw = level_mw;
        }
    }
    return best != 0 ? best : lowest;
}

/*
  the powers the RC power switch steps through: 0, which is pitmode as with
  the built-in levels, then each distinct known non-zero power not above
  max_mw in ascending order, or the least powerful alone if every one is
  above it, as the VTX can go no lower
 */
uint8_t AP_VideoTX_DeviceTable::get_switch_powers_mw(uint16_t powers_mw[MAX_POWER_LEVELS + 1], uint16_t max_mw) const
{
    WITH_SEMAPHORE(_sem);
    powers_mw[0] = 0;
    uint8_t count = 1;
    int32_t lowest_mw = INT32_MAX;
    for (uint8_t level = 1; level <= _num_power_levels; level++) {
        const int32_t level_mw = level_power_mw(level);
        if (level_mw <= 0) {
            continue;
        }
        lowest_mw = MIN(lowest_mw, level_mw);
        if (level_mw > max_mw) {
            continue;
        }
        // insert in order, once
        uint8_t i = 1;
        while (i < count && powers_mw[i] < level_mw) {
            i++;
        }
        if (i < count && powers_mw[i] == level_mw) {
            continue;
        }
        memmove(&powers_mw[i + 1], &powers_mw[i], (count - i) * sizeof(powers_mw[0]));
        powers_mw[i] = uint16_t(level_mw);
        count++;
    }
    if (lowest_mw == INT32_MAX) {
        // no level has a known power
        return 0;
    }
    if (count == 1) {
        powers_mw[count++] = uint16_t(lowest_mw);
    }
    return count;
}

#endif  // AP_VIDEOTX_DEVICE_TABLE_ENABLED
