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
*/

#include "AP_VideoTX.h"

#if AP_VIDEOTX_ENABLED

#include <AP_RCTelemetry/AP_CRSF_Telem.h>
#include <GCS_MAVLink/GCS.h>
#include <AP_Logger/AP_Logger.h>

#include <AP_HAL/AP_HAL.h>

extern const AP_HAL::HAL& hal;

AP_VideoTX *AP_VideoTX::singleton;

const AP_Param::GroupInfo AP_VideoTX::var_info[] = {

    // @Param: ENABLE
    // @DisplayName: Is the Video Transmitter enabled or not
    // @Description: Toggles the Video Transmitter on and off
    // @Values: 0:Disable,1:Enable
    AP_GROUPINFO_FLAGS("ENABLE", 1, AP_VideoTX, _enabled, 0, AP_PARAM_FLAG_ENABLE),

    // @Param: POWER
    // @DisplayName: Video Transmitter Power Level
    // @Description: Video Transmitter Power Level. Different VTXs support different power levels, the power level chosen will be rounded down to the nearest supported power level. When VTX_PWRTBL_EN is enabled the value is used as-is on transports that accept arbitrary power levels (IRC Tramp).
    // @Range: 0 32767
    // @Units: mW
    AP_GROUPINFO("POWER",    2, AP_VideoTX, _power_mw, 0),

    // @Param: CHANNEL
    // @DisplayName: Video Transmitter Channel
    // @Description: Video Transmitter Channel
    // @User: Standard
    // @Range: 0 7
    AP_GROUPINFO("CHANNEL",  3, AP_VideoTX, _channel, 0),

    // @Param: BAND
    // @DisplayName: Video Transmitter Band
    // @Description: Video Transmitter Band
    // @User: Standard
    // @Values: 0:Band A,1:Band B,2:Band E,3:Airwave,4:RaceBand,5:Low RaceBand,6:1G3 Band A,7:1G3 Band B,8:Band X,9:3G3 Band A,10:3G3 Band B,11:User band 1 (Y),12:User band 2 (Z)
    AP_GROUPINFO("BAND",  4, AP_VideoTX, _band, 0),

    // @Param: FREQ
    // @DisplayName: Video Transmitter Frequency
    // @Description: Video Transmitter Frequency. The frequency is derived from the setting of BAND and CHANNEL
    // @User: Standard
    // @ReadOnly: True
    // @Range: 1000 6000
    AP_GROUPINFO("FREQ",  5, AP_VideoTX, _frequency_mhz, 0),

    // @Param: OPTIONS
    // @DisplayName: Video Transmitter Options
    // @Description: Video Transmitter Options. Pitmode puts the VTX in a low power state. Unlocked enables certain restricted frequencies and power levels. Do not enable the Unlocked option unless you have appropriate permissions in your jurisdiction to transmit at high power levels. One stop-bit may be required for VTXs that erroneously mimic iNav behaviour.
    // @User: Advanced
    // @Bitmask: 0:Pitmode,1:Pitmode until armed,2:Pitmode when disarmed,3:Unlocked,4:Add leading zero byte to requests,5:Use 1 stop-bit in SmartAudio,6:Ignore CRC in SmartAudio,7:Ignore status updates in CRSF and blindly set VTX options
    AP_GROUPINFO("OPTIONS",  6, AP_VideoTX, _options, 0),

    // @Param: MAX_POWER
    // @DisplayName: Video Transmitter Max Power Level
    // @Description: Video Transmitter Maximum Power Level. Different VTXs support different power levels, this prevents the power aux switch from requesting too high a power level. The switch supports 6 power levels and the selected power will be a subdivision between 0 and this setting. 0 means no limit. This is ignored when VTX_PWRTBL_EN is enabled, since the user power table then defines the available levels.
    // @Range: 0 32767
    // @Units: mW
    AP_GROUPINFO("MAX_POWER", 7, AP_VideoTX, _max_power_mw, 800),

    // @Param: TYPES
    // @DisplayName: Allowed VTX control transports
    // @Description: Bitmask of the control transports permitted to manage the VTX. AP_VideoTX represents a single VTX, so when more than one transport is present (for example a CRSF VTX on the receiver and an MSP VTX on the goggles) this selects which one owns it. Clear a transport's bit to stop it taking control of the VTX.
    // @Bitmask: 0:CRSF,1:SmartAudio,2:Tramp,3:MSP
    // @User: Advanced
    AP_GROUPINFO("TYPES", 8, AP_VideoTX, _types_allowed, uint8_t(CRSF | SmartAudio | Tramp | MSP)),

#if AP_VIDEOTX_POWER_TABLE_ENABLED
    // @Param: PWRTBL_EN
    // @DisplayName: Enable user-defined VTX power table
    // @Description: Enables the user-defined power table in VTX_PWRTBL1 to VTX_PWRTBL6, which replaces the built-in power levels and VTX_MAX_POWER for the VTX power aux switch. A value of -1 ignores a table entry and a 0 entry selects pit mode. The power channel's whole range (RCn_MIN to RCn_MAX) is split evenly between the used entries in slot order, so a pot or a switch can select them; a 6-position switch selects one entry per position when the channel's range is its default or calibrated to the switch. Only transports that accept arbitrary power levels (IRC Tramp) can use levels outside the built-in list.
    // @Values: 0:Disabled,1:Enabled
    // @User: Advanced
    AP_GROUPINFO("PWRTBL_EN", 9, AP_VideoTX, _power_table_enabled, 0),

    // @Param: PWRTBL1
    // @DisplayName: Video Transmitter Power Table Entry 1
    // @Description: Power table entry 1 for the VTX power aux switch (RCn_OPTION = 94) when VTX_PWRTBL_EN is enabled. A value of -1 ignores this entry, 0 selects pit mode at this switch position, otherwise the power in mW.
    // @Range: -1 32767
    // @Units: mW
    // @User: Advanced
    AP_GROUPINFO("PWRTBL1", 10, AP_VideoTX, _power_table[0], 0),

    // @Param: PWRTBL2
    // @DisplayName: Video Transmitter Power Table Entry 2
    // @Description: Power table entry 2 for the VTX power aux switch (RCn_OPTION = 94) when VTX_PWRTBL_EN is enabled. A value of -1 ignores this entry, 0 selects pit mode at this switch position, otherwise the power in mW.
    // @Range: -1 32767
    // @Units: mW
    // @User: Advanced
    AP_GROUPINFO("PWRTBL2", 11, AP_VideoTX, _power_table[1], 0),

    // @Param: PWRTBL3
    // @DisplayName: Video Transmitter Power Table Entry 3
    // @Description: Power table entry 3 for the VTX power aux switch (RCn_OPTION = 94) when VTX_PWRTBL_EN is enabled. A value of -1 ignores this entry, 0 selects pit mode at this switch position, otherwise the power in mW.
    // @Range: -1 32767
    // @Units: mW
    // @User: Advanced
    AP_GROUPINFO("PWRTBL3", 12, AP_VideoTX, _power_table[2], 0),

    // @Param: PWRTBL4
    // @DisplayName: Video Transmitter Power Table Entry 4
    // @Description: Power table entry 4 for the VTX power aux switch (RCn_OPTION = 94) when VTX_PWRTBL_EN is enabled. A value of -1 ignores this entry, 0 selects pit mode at this switch position, otherwise the power in mW.
    // @Range: -1 32767
    // @Units: mW
    // @User: Advanced
    AP_GROUPINFO("PWRTBL4", 13, AP_VideoTX, _power_table[3], 0),

    // @Param: PWRTBL5
    // @DisplayName: Video Transmitter Power Table Entry 5
    // @Description: Power table entry 5 for the VTX power aux switch (RCn_OPTION = 94) when VTX_PWRTBL_EN is enabled. A value of -1 ignores this entry, 0 selects pit mode at this switch position, otherwise the power in mW.
    // @Range: -1 32767
    // @Units: mW
    // @User: Advanced
    AP_GROUPINFO("PWRTBL5", 14, AP_VideoTX, _power_table[4], 0),

    // @Param: PWRTBL6
    // @DisplayName: Video Transmitter Power Table Entry 6
    // @Description: Power table entry 6 for the VTX power aux switch (RCn_OPTION = 94) when VTX_PWRTBL_EN is enabled. A value of -1 ignores this entry, 0 selects pit mode at this switch position, otherwise the power in mW.
    // @Range: -1 32767
    // @Units: mW
    // @User: Advanced
    AP_GROUPINFO("PWRTBL6", 15, AP_VideoTX, _power_table[5], 0),
#endif  // AP_VIDEOTX_POWER_TABLE_ENABLED

#if AP_VIDEOTX_TABLE_ENABLED
    // @Param: BND1_REPL
    // @DisplayName: User band 1 placement
    // @Description: Where user band 1 goes. -1 adds it as band 11 (Y), which is commanded by frequency. 0 to 10 replaces the set channels of that factory band (numbered as in VTX_BAND), to match a VTX whose own band map differs; the VTX is still commanded by band and channel where the protocol allows it. Other values add the band. If both user bands replace the same factory band, user band 2 takes precedence.
    // @Values: -1:Add as band 11,0:Replace Band A,1:Replace Band B,2:Replace Band E,3:Replace Airwave,4:Replace RaceBand,5:Replace Low RaceBand,6:Replace 1G3 Band A,7:Replace 1G3 Band B,8:Replace Band X,9:Replace 3G3 Band A,10:Replace 3G3 Band B
    // @User: Advanced
    AP_GROUPINFO("BND1_REPL", 16, AP_VideoTX, _user_bands[0].replace, -1),

    // @Param: BND1_CH1
    // @DisplayName: User band 1 channel 1 frequency
    // @Description: Frequency of channel 1 of user band 1. 0 leaves the channel unset: unused in an added band, the factory frequency in a replaced band. -1 disables the channel. Other values outside 1000 to 6000 also disable it.
    // @Units: MHz
    // @Range: -1 6000
    // @User: Advanced
    AP_GROUPINFO("BND1_CH1", 17, AP_VideoTX, _user_bands[0].freq[0], 0),

    // @Param: BND1_CH2
    // @DisplayName: User band 1 channel 2 frequency
    // @Description: Frequency of channel 2 of user band 1. 0 leaves the channel unset: unused in an added band, the factory frequency in a replaced band. -1 disables the channel. Other values outside 1000 to 6000 also disable it.
    // @Units: MHz
    // @Range: -1 6000
    // @User: Advanced
    AP_GROUPINFO("BND1_CH2", 18, AP_VideoTX, _user_bands[0].freq[1], 0),

    // @Param: BND1_CH3
    // @DisplayName: User band 1 channel 3 frequency
    // @Description: Frequency of channel 3 of user band 1. 0 leaves the channel unset: unused in an added band, the factory frequency in a replaced band. -1 disables the channel. Other values outside 1000 to 6000 also disable it.
    // @Units: MHz
    // @Range: -1 6000
    // @User: Advanced
    AP_GROUPINFO("BND1_CH3", 19, AP_VideoTX, _user_bands[0].freq[2], 0),

    // @Param: BND1_CH4
    // @DisplayName: User band 1 channel 4 frequency
    // @Description: Frequency of channel 4 of user band 1. 0 leaves the channel unset: unused in an added band, the factory frequency in a replaced band. -1 disables the channel. Other values outside 1000 to 6000 also disable it.
    // @Units: MHz
    // @Range: -1 6000
    // @User: Advanced
    AP_GROUPINFO("BND1_CH4", 20, AP_VideoTX, _user_bands[0].freq[3], 0),

    // @Param: BND1_CH5
    // @DisplayName: User band 1 channel 5 frequency
    // @Description: Frequency of channel 5 of user band 1. 0 leaves the channel unset: unused in an added band, the factory frequency in a replaced band. -1 disables the channel. Other values outside 1000 to 6000 also disable it.
    // @Units: MHz
    // @Range: -1 6000
    // @User: Advanced
    AP_GROUPINFO("BND1_CH5", 21, AP_VideoTX, _user_bands[0].freq[4], 0),

    // @Param: BND1_CH6
    // @DisplayName: User band 1 channel 6 frequency
    // @Description: Frequency of channel 6 of user band 1. 0 leaves the channel unset: unused in an added band, the factory frequency in a replaced band. -1 disables the channel. Other values outside 1000 to 6000 also disable it.
    // @Units: MHz
    // @Range: -1 6000
    // @User: Advanced
    AP_GROUPINFO("BND1_CH6", 22, AP_VideoTX, _user_bands[0].freq[5], 0),

    // @Param: BND1_CH7
    // @DisplayName: User band 1 channel 7 frequency
    // @Description: Frequency of channel 7 of user band 1. 0 leaves the channel unset: unused in an added band, the factory frequency in a replaced band. -1 disables the channel. Other values outside 1000 to 6000 also disable it.
    // @Units: MHz
    // @Range: -1 6000
    // @User: Advanced
    AP_GROUPINFO("BND1_CH7", 23, AP_VideoTX, _user_bands[0].freq[6], 0),

    // @Param: BND1_CH8
    // @DisplayName: User band 1 channel 8 frequency
    // @Description: Frequency of channel 8 of user band 1. 0 leaves the channel unset: unused in an added band, the factory frequency in a replaced band. -1 disables the channel. Other values outside 1000 to 6000 also disable it.
    // @Units: MHz
    // @Range: -1 6000
    // @User: Advanced
    AP_GROUPINFO("BND1_CH8", 24, AP_VideoTX, _user_bands[0].freq[7], 0),

    // @Param: BND2_REPL
    // @DisplayName: User band 2 placement
    // @Description: Where user band 2 goes. -1 adds it as band 12 (Z), which is commanded by frequency. 0 to 10 replaces the set channels of that factory band (numbered as in VTX_BAND), to match a VTX whose own band map differs; the VTX is still commanded by band and channel where the protocol allows it. Other values add the band. If both user bands replace the same factory band, user band 2 takes precedence.
    // @Values: -1:Add as band 12,0:Replace Band A,1:Replace Band B,2:Replace Band E,3:Replace Airwave,4:Replace RaceBand,5:Replace Low RaceBand,6:Replace 1G3 Band A,7:Replace 1G3 Band B,8:Replace Band X,9:Replace 3G3 Band A,10:Replace 3G3 Band B
    // @User: Advanced
    AP_GROUPINFO("BND2_REPL", 25, AP_VideoTX, _user_bands[1].replace, -1),

    // @Param: BND2_CH1
    // @DisplayName: User band 2 channel 1 frequency
    // @Description: Frequency of channel 1 of user band 2. 0 leaves the channel unset: unused in an added band, the factory frequency in a replaced band. -1 disables the channel. Other values outside 1000 to 6000 also disable it.
    // @Units: MHz
    // @Range: -1 6000
    // @User: Advanced
    AP_GROUPINFO("BND2_CH1", 26, AP_VideoTX, _user_bands[1].freq[0], 0),

    // @Param: BND2_CH2
    // @DisplayName: User band 2 channel 2 frequency
    // @Description: Frequency of channel 2 of user band 2. 0 leaves the channel unset: unused in an added band, the factory frequency in a replaced band. -1 disables the channel. Other values outside 1000 to 6000 also disable it.
    // @Units: MHz
    // @Range: -1 6000
    // @User: Advanced
    AP_GROUPINFO("BND2_CH2", 27, AP_VideoTX, _user_bands[1].freq[1], 0),

    // @Param: BND2_CH3
    // @DisplayName: User band 2 channel 3 frequency
    // @Description: Frequency of channel 3 of user band 2. 0 leaves the channel unset: unused in an added band, the factory frequency in a replaced band. -1 disables the channel. Other values outside 1000 to 6000 also disable it.
    // @Units: MHz
    // @Range: -1 6000
    // @User: Advanced
    AP_GROUPINFO("BND2_CH3", 28, AP_VideoTX, _user_bands[1].freq[2], 0),

    // @Param: BND2_CH4
    // @DisplayName: User band 2 channel 4 frequency
    // @Description: Frequency of channel 4 of user band 2. 0 leaves the channel unset: unused in an added band, the factory frequency in a replaced band. -1 disables the channel. Other values outside 1000 to 6000 also disable it.
    // @Units: MHz
    // @Range: -1 6000
    // @User: Advanced
    AP_GROUPINFO("BND2_CH4", 29, AP_VideoTX, _user_bands[1].freq[3], 0),

    // @Param: BND2_CH5
    // @DisplayName: User band 2 channel 5 frequency
    // @Description: Frequency of channel 5 of user band 2. 0 leaves the channel unset: unused in an added band, the factory frequency in a replaced band. -1 disables the channel. Other values outside 1000 to 6000 also disable it.
    // @Units: MHz
    // @Range: -1 6000
    // @User: Advanced
    AP_GROUPINFO("BND2_CH5", 30, AP_VideoTX, _user_bands[1].freq[4], 0),

    // @Param: BND2_CH6
    // @DisplayName: User band 2 channel 6 frequency
    // @Description: Frequency of channel 6 of user band 2. 0 leaves the channel unset: unused in an added band, the factory frequency in a replaced band. -1 disables the channel. Other values outside 1000 to 6000 also disable it.
    // @Units: MHz
    // @Range: -1 6000
    // @User: Advanced
    AP_GROUPINFO("BND2_CH6", 31, AP_VideoTX, _user_bands[1].freq[5], 0),

    // @Param: BND2_CH7
    // @DisplayName: User band 2 channel 7 frequency
    // @Description: Frequency of channel 7 of user band 2. 0 leaves the channel unset: unused in an added band, the factory frequency in a replaced band. -1 disables the channel. Other values outside 1000 to 6000 also disable it.
    // @Units: MHz
    // @Range: -1 6000
    // @User: Advanced
    AP_GROUPINFO("BND2_CH7", 32, AP_VideoTX, _user_bands[1].freq[6], 0),

    // @Param: BND2_CH8
    // @DisplayName: User band 2 channel 8 frequency
    // @Description: Frequency of channel 8 of user band 2. 0 leaves the channel unset: unused in an added band, the factory frequency in a replaced band. -1 disables the channel. Other values outside 1000 to 6000 also disable it.
    // @Units: MHz
    // @Range: -1 6000
    // @User: Advanced
    AP_GROUPINFO("BND2_CH8", 33, AP_VideoTX, _user_bands[1].freq[7], 0),

#endif  // AP_VIDEOTX_TABLE_ENABLED

    AP_GROUPEND
};

//#define VTX_DEBUG
#ifdef VTX_DEBUG
# define debug(fmt, args...)	hal.console->printf("VTX: " fmt "\n", ##args)
#else
# define debug(fmt, args...)	do {} while(0)
#endif

extern const AP_HAL::HAL& hal;

// mapping of power level to milliwatt to dbm
// valid power levels from SmartAudio spec, the adjacent levels might be the actual values
// so these are marked as level + 0x10 and will be switched if a dbm message proves it
AP_VideoTX::PowerLevel AP_VideoTX::_power_levels[VTX_MAX_POWER_LEVELS] = {
    // level, mw, dbm, dac
    { 0xFF,  0,    0, 0    }, // only in SA 2.1
    { 0,    25,   14, 7    },
    { 0x11, 100,  20, 0xFF }, // only in SA 2.1
    { 1,    200,  23, 16   },
    { 0x12, 400,  26, 0xFF }, // only in SA 2.1
    { 2,    500,  27, 25   },
    { 0x12, 600,  28, 0xFF }, // Tramp lies above power levels and always returns 25/100/200/400/600
    { 3,    800,  29, 40   },
    { 0x13, 1000, 30, 0xFF }, // only in SA 2.1
    { 0xFF, 0,    0,  0XFF, PowerActive::Inactive }  // slot reserved for a custom power level
};

AP_VideoTX::AP_VideoTX()
{
    if (singleton) {
        AP_HAL::panic("Too many VTXs");
        return;
    }
    singleton = this;

    AP_Param::setup_object_defaults(this, var_info);
}

AP_VideoTX::~AP_VideoTX(void)
{
    singleton = nullptr;
}

bool AP_VideoTX::init(void)
{
    if (_initialized) {
        return false;
    }

#if AP_VIDEOTX_TABLE_ENABLED
    update_user_bands();
#endif

    // find the index into the power table. When the user has declared the
    // levels their VTX supports, take the configured power as-is instead of
    // rounding it down to a built-in level.
    if (!use_power_table()) {
        for (uint8_t i = 0; i < VTX_MAX_POWER_LEVELS; i++) {
            if (_power_mw <= _power_levels[i].mw) {
                if (_power_mw != _power_levels[i].mw) {
                    if (i > 0) {
                        _current_power = i - 1;
                    }
                    _power_mw.set_and_save(get_power_mw());
                } else {
                    _current_power = i;
                }
                break;
            }
        }
    }
    _current_band = _band;
    _current_channel = _channel;
    _current_frequency = _frequency_mhz;
    _current_options = _options;
    _current_enabled = _enabled;
    _initialized = true;

    return true;
}

// band/channel (zero-based) -> frequency in MHz via the active table
uint16_t AP_VideoTX::get_frequency_mhz(uint8_t band, uint8_t channel)
{
    if (singleton == nullptr) {
        return 0;
    }
    return singleton->_table.frequency(band, channel);
}

bool AP_VideoTX::get_band_and_channel(uint16_t freq, VideoBand& band, uint8_t& channel)
{
    if (singleton == nullptr) {
        return false;
    }
    uint8_t b;
    if (singleton->_table.band_and_channel_for_frequency(freq, b, channel)) {
        band = VideoBand(b);
        return true;
    }
    return false;
}

// set the current power
void AP_VideoTX::set_configured_power_mw(uint16_t power)
{
    _power_mw.set_and_save_ifchanged(power);
}

// get the power in dbm, rounding appropriately
uint8_t AP_VideoTX::get_configured_power_dbm() const
{
    const uint8_t idx = find_current_power();
#if AP_VIDEOTX_POWER_TABLE_ENABLED
    if (_power_levels[idx].mw != _power_mw) {
        // a level with no table entry, e.g. a VTX_PWRTBL entry on a transport
        // that takes an arbitrary power: derive its dbm rather than reporting
        // the 0mW entry that find_current_power() falls back to
        const int16_t power = _power_mw.get();
        if (power <= 0) {
            return 0;
        }
        return uint8_t(roundf(10.0f * log10f(float(power))));
    }
#endif
    return _power_levels[idx].dbm;
}

// get the power "level"
uint8_t AP_VideoTX::get_configured_power_level() const
{
    return _power_levels[find_nearest_power_level()].level & 0xF;
}

// get the power "dac"
uint8_t AP_VideoTX::get_configured_power_dac() const
{
    return _power_levels[find_nearest_power_level()].dac;
}

// index of the nearest SmartAudio level slot for the configured power: an
// exact match among the built-in slots first, then the highest built-in level
// not exceeding it. The custom learned slot never matches here - its level
// and dac values are Tramp bookkeeping, not SmartAudio levels - so a user
// table power with no SmartAudio equivalent is reported as the closest lower
// supported level instead of a meaningless level byte
uint8_t AP_VideoTX::find_nearest_power_level() const
{
    if (_power_mw <= 0) {
        return 0;
    }
    uint8_t nearest = 1;
    for (uint8_t i = 1; i < VTX_MAX_POWER_LEVELS - 1; i++) {
        if (_power_mw == _power_levels[i].mw) {
            return i;
        }
        if (_power_levels[i].mw < _power_mw && _power_levels[i].mw > _power_levels[nearest].mw) {
            nearest = i;
        }
    }
    return nearest;
}

// true when the user has enabled the user power table
#if AP_VIDEOTX_POWER_TABLE_ENABLED
bool AP_VideoTX::use_power_table() const
{
    // the parameter is the only thing that decides this. An enabled table with
    // no entries leaves the aux switch with pitmode alone, which is what was
    // asked for; silently falling back to the built-in levels would be worse.
    return _power_table_enabled != 0;
}
#endif

// highest power the user has authorised
uint16_t AP_VideoTX::get_power_cap_mw() const
{
    if (!use_power_table()) {
        return _max_power_mw;
    }
    uint16_t cap = 0;
    for (uint8_t i = 0; i < VTX_USER_POWER_LEVELS; i++) {
        const int16_t entry = get_table_entry(i);
        if (entry > 0 && uint16_t(entry) > cap) {
            cap = uint16_t(entry);
        }
    }
    return cap;
}

uint8_t AP_VideoTX::find_current_power() const
{
    for (uint8_t i = 0; i < VTX_MAX_POWER_LEVELS; i++) {
        if (_power_mw == _power_levels[i].mw) {
            return i;
        }
    }
    return 0;
}

// set the power in dbm, rounding appropriately
void AP_VideoTX::set_power_dbm(uint8_t power, PowerActive active)
{
    if (power == _power_levels[_current_power].dbm
        && _power_levels[_current_power].active == active) {
        return;
    }

    for (uint8_t i = 0; i < VTX_MAX_POWER_LEVELS; i++) {
        if (power == _power_levels[i].dbm) {
            _current_power = i;
            _power_levels[i].active = active;
            debug("learned power %ddbm", power);
            // now unlearn the "other" power level since we have no other way of guessing
            // the supported levels
            if ((_power_levels[i].level & 0xF0) == 0x10) {
                _power_levels[i].level = _power_levels[i].level & 0xF;
            }
            if (i > 0 && _power_levels[i-1].level == _power_levels[i].level) {
                debug("invalidated power %dwm, level %d is now %dmw", _power_levels[i-1].mw, _power_levels[i].level, _power_levels[i].mw);
                _power_levels[i-1].level = 0xFF;
                _power_levels[i-1].active = PowerActive::Inactive;
            } else if (i < VTX_MAX_POWER_LEVELS-1 && _power_levels[i+1].level == _power_levels[i].level) {
                debug("invalidated power %dwm, level %d is now %dmw", _power_levels[i+1].mw, _power_levels[i].level, _power_levels[i].mw);
                _power_levels[i+1].level = 0xFF;
                _power_levels[i+1].active = PowerActive::Inactive;
            }
            return;
        }
    }
    // learn the non-standard power
    _current_power = update_power_dbm(power, active);
}

// add an active power setting in dbm
uint8_t AP_VideoTX::update_power_dbm(uint8_t power, PowerActive active)
{
    for (uint8_t i = 0; i < VTX_MAX_POWER_LEVELS; i++) {
        if (power == _power_levels[i].dbm) {
            if (_power_levels[i].active != active) {
                _power_levels[i].active = active;
                debug("%s power %ddbm", active == PowerActive::Active ? "learned" : "invalidated", power);
            }
            return i;
        }
    }
    // handed a non-standard value, use the last slot
    _power_levels[VTX_MAX_POWER_LEVELS-1].dbm = power;
    _power_levels[VTX_MAX_POWER_LEVELS-1].level = 255;
    _power_levels[VTX_MAX_POWER_LEVELS-1].dac = 255;
    _power_levels[VTX_MAX_POWER_LEVELS-1].mw = uint16_t(roundf(powf(10, power * 0.1f)));
    _power_levels[VTX_MAX_POWER_LEVELS-1].active = active;
    debug("non-standard power %ddbm -> %dmw", power, _power_levels[VTX_MAX_POWER_LEVELS-1].mw);
    return VTX_MAX_POWER_LEVELS-1;
}

// add all active power setting in dbm
void AP_VideoTX::update_all_power_dbm(uint8_t nlevels, const uint8_t power[])
{
    for (uint8_t i = 0; i < nlevels; i++) {
        update_power_dbm(power[i], PowerActive::Active);
    }
    // invalidate the remaining ones
    for (uint8_t i = 0; i < VTX_MAX_POWER_LEVELS; i++) {
        if (_power_levels[i].active == PowerActive::Unknown) {
            _power_levels[i].active = PowerActive::Inactive;
        }
    }
}

// mark the level matching the given mW as active, stashing a non-standard
// value in the custom slot; does not change the currently selected power
void AP_VideoTX::update_power_mw(uint16_t power_mw, PowerActive active)
{
    for (uint8_t i = 0; i < ARRAY_SIZE(_power_levels); i++) {
        if (power_mw == _power_levels[i].mw) {
            _power_levels[i].active = active;
            return;
        }
    }
    if (power_mw == 0) {
        return;
    }
    // non-standard value: use the custom slot
    PowerLevel &slot = _power_levels[ARRAY_SIZE(_power_levels) - 1];
    slot.mw = power_mw;
    slot.dbm = uint8_t(roundf(10.0f * log10f(float(power_mw))));
    slot.level = 255;
    slot.dac = 255;
    slot.active = active;
}

// number of active power levels
uint8_t AP_VideoTX::get_num_power_levels() const
{
    uint8_t count = 0;
    for (uint8_t i = 0; i < ARRAY_SIZE(_power_levels); i++) {
        if (_power_levels[i].active == PowerActive::Active) {
            count++;
        }
    }
    return count;
}

// mW for a one based index into the active levels (ascending), 0 if unknown
uint16_t AP_VideoTX::get_power_mw_for_index(uint8_t index) const
{
    uint8_t count = 0;
    for (uint8_t i = 0; i < ARRAY_SIZE(_power_levels); i++) {
        if (_power_levels[i].active == PowerActive::Active && ++count == index) {
            return _power_levels[i].mw;
        }
    }
    return 0;
}

// one based index into the active levels for a mW value, 0 if not matched
uint8_t AP_VideoTX::get_power_index_for_mw(uint16_t power_mw) const
{
    uint8_t count = 0;
    for (uint8_t i = 0; i < ARRAY_SIZE(_power_levels); i++) {
        if (_power_levels[i].active == PowerActive::Active) {
            count++;
            if (_power_levels[i].mw == power_mw) {
                return count;
            }
        }
    }
    return 0;
}

// set the power in mw
void AP_VideoTX::set_power_mw(uint16_t power)
{
    for (uint8_t i = 0; i < VTX_MAX_POWER_LEVELS; i++) {
        if (power == _power_levels[i].mw) {
            _current_power = i;
            return;
        }
    }
    // power 0 (pit mode) should always match the built-in 0mW entry; bail
    // here so it can never reach log10f below
    if (power == 0) {
        return;
    }
    // non-standard value (e.g. Tramp 2500mW): stash it in the custom slot
    PowerLevel &slot = _power_levels[VTX_MAX_POWER_LEVELS - 1];
    slot.mw = power;
    slot.dbm = uint8_t(roundf(10.0f * log10f(float(power))));
    slot.level = 255;
    slot.dac = 255;
    slot.active = PowerActive::Active;
    _current_power = VTX_MAX_POWER_LEVELS - 1;
}

// set the power "level"
void AP_VideoTX::set_power_level(uint8_t level, PowerActive active)
{
    if (level == _power_levels[_current_power].level
        && _power_levels[_current_power].active == active) {
        return;
    }

    for (uint8_t i = 0; i < VTX_MAX_POWER_LEVELS; i++) {
        if (level == _power_levels[i].level) {
            _current_power = i;
            _power_levels[i].active = active;
            debug("learned power level %d: %dmw", level, get_power_mw());
            break;
        }
    }
}

// set the power dac
void AP_VideoTX::set_power_dac(uint16_t power, PowerActive active)
{
    if (power == _power_levels[_current_power].dac
        && _power_levels[_current_power].active == active) {
        return;
    }

    for (uint8_t i = 0; i < VTX_MAX_POWER_LEVELS; i++) {
        if (power == _power_levels[i].dac) {
            _current_power = i;
            _power_levels[i].active = active;
            debug("learned power %dmw", get_power_mw());
        }
    }
}

// set the current channel
void AP_VideoTX::set_enabled(bool enabled)
{
    _current_enabled = enabled;
    if (!_enabled.configured()) {
        _enabled.set_and_save(enabled);
    }
}

void AP_VideoTX::set_power_is_current()
{
    set_power_dbm(get_configured_power_dbm());
}

void AP_VideoTX::set_freq_is_current()
{
    _current_frequency = _frequency_mhz;
    _current_band = _band;
    _current_channel = _channel;
}

// periodic update
void AP_VideoTX::update(void)
{
#if AP_VIDEOTX_TABLE_ENABLED
    update_user_bands();
#endif

    if (!_enabled) {
        return;
    }

    update_rejected();

    // manipulate pitmode if pitmode-on-disarm or power-on-arm is set
    if (has_option(VideoOptions::VTX_PITMODE_ON_DISARM) || has_option(VideoOptions::VTX_PITMODE_UNTIL_ARM)) {
        if (hal.util->get_soft_armed() && has_option(VideoOptions::VTX_PITMODE)) {
            _options.set(_options & ~uint8_t(VideoOptions::VTX_PITMODE));
        } else if (!hal.util->get_soft_armed() && !has_option(VideoOptions::VTX_PITMODE)
            && has_option(VideoOptions::VTX_PITMODE_ON_DISARM)) {
            _options.set(_options | uint8_t(VideoOptions::VTX_PITMODE));
        }
    }
    // check that the requested power is actually allowed
    // reset if not. The user table is the user's own statement of what this
    // VTX supports, so this check does not apply when it is enabled; the
    // built-in slot lookup below predates the table and does not know about it
    if (!use_power_table() && _power_mw != get_power_mw()) {
        if (_power_levels[find_current_power()].active == PowerActive::Inactive) {
            // reset to something we know works
            debug("power reset to %dmw from %dmw", get_power_mw(), _power_mw.get());
            // for this boot only: what the VTX supports is never saved over
            // the user's setting
            _power_mw.set(get_power_mw());
        }
    }

#if AP_VIDEOTX_TABLE_ENABLED
    report_state_changes();
#endif
}

uint16_t AP_VideoTX::get_reported_power_mw() const
{
    if (get_pitmode()) {
        return 0;
    }
    // prefer the power the VTX says it is putting out, where it reports one
    return _actual_power_mw >= 0 ? uint16_t(_actual_power_mw) : get_power_mw();
}

#if AP_VIDEOTX_TABLE_ENABLED
void AP_VideoTX::report_state_changes()
{
    if (!_defaults_set) {
        return;
    }
    // the power the VTX has taken, and separately what it says it is putting
    // out, as a VTX can take a power and not deliver it
    const uint16_t power_mw = get_pitmode() ? 0 : get_power_mw();
    if (_last_reported.band == _current_band &&
        _last_reported.channel == _current_channel &&
        _last_reported.frequency == _current_frequency &&
        _last_reported.power_mw == power_mw &&
        _last_reported.actual_power_mw == _actual_power_mw) {
        return;
    }
    _last_reported.band = _current_band;
    _last_reported.channel = _current_channel;
    _last_reported.frequency = _current_frequency;
    _last_reported.power_mw = power_mw;
    _last_reported.actual_power_mw = _actual_power_mw;

    send_vtx_settings();

#if HAL_LOGGING_ENABLED
    // @LoggerMessage: VTX
    // @Description: Video transmitter state as the VTX reports it, with the configuration being sent to it
    // @Field: TimeUS: Time since system startup
    // @Field: Band: band the VTX is on
    // @Field: Chan: channel the VTX is on (0 is channel 1)
    // @Field: Freq: frequency the VTX is on
    // @Field: Pwr: power the VTX has taken, 0 in pit mode
    // @Field: APwr: power the VTX says it is putting out, -1 if it doesn't report one
    // @Field: CBand: configured band (VTX_BAND)
    // @Field: CChan: configured channel (VTX_CHANNEL)
    // @Field: CFreq: configured frequency (VTX_FREQ)
    // @Field: CPwr: configured power (VTX_POWER)
    AP::logger().Write("VTX", "TimeUS,Band,Chan,Freq,Pwr,APwr,CBand,CChan,CFreq,CPwr",
                       "s---------", "F---------", "QBBHHiBBHH",
                       AP_HAL::micros64(),
                       _current_band, _current_channel, _current_frequency, power_mw,
                       int32_t(_actual_power_mw),
                       uint8_t(_band.get()), uint8_t(_channel.get()), uint16_t(_frequency_mhz.get()),
                       uint16_t(_power_mw.get()));
#endif
}
#endif  // AP_VIDEOTX_TABLE_ENABLED

bool AP_VideoTX::update_options() const
{
    if (!_defaults_set) {
        return false;
    }
    // check pitmode
    if ((_options & uint8_t(VideoOptions::VTX_PITMODE))
        != (_current_options & uint8_t(VideoOptions::VTX_PITMODE))) {
        return true;
    }

#if HAL_CRSF_TELEM_ENABLED
    // using CRSF so unlock is not an option
    if (AP::crsf_telem() != nullptr) {
        return false;
    }
#endif
    // check unlock only
    if ((_options & uint8_t(VideoOptions::VTX_UNLOCKED)) != 0
        && (_current_options & uint8_t(VideoOptions::VTX_UNLOCKED)) == 0) {
        return true;
    }

    // ignore everything else
    return false;
}

bool AP_VideoTX::update_power() const {
    if (!_defaults_set || _power_mw == get_power_mw() || get_pitmode()) {
        return false;
    }
    // check that the requested power is actually allowed
    for (uint8_t i = 0; i < VTX_MAX_POWER_LEVELS; i++) {
        if (_power_mw == _power_levels[i].mw
            && _power_levels[i].active != PowerActive::Inactive) {
            return true;
        }
    }
    // Tramp accepts arbitrary mW; the table check above is SmartAudio-only
    if (_power_mw > 0 && is_provider_enabled(VTXType::Tramp)) {
        return true;
    }
    // asked for something unsupported - only SA2.1 allows this and will have already provided a list
    return false;
}

// not inline: update_band(), update_channel() and update_frequency() are
// tested together in several places in the backends
bool AP_VideoTX::update_tuning() const
{
    return update_band() || update_channel() || update_frequency();
}

bool AP_VideoTX::have_params_changed() const
{
    return _enabled
        && (update_power()
        || update_tuning()
        || update_options());
}

// update the configured frequency to match the channel and band
void AP_VideoTX::update_configured_frequency()
{
    // a disabled (0 MHz) channel leaves VTX_FREQ alone
    const uint16_t freq = get_frequency_mhz(_band, _channel);
    if (freq != 0) {
        _frequency_mhz.set_and_save(freq);
    }
}

#if AP_VIDEOTX_TABLE_ENABLED
// build the band table from the VTX_BNDn_* parameters at boot, and rebuild it
// when they change. A new band plan changes what VTX_BAND/VTX_CHANNEL mean, so VTX_FREQ is moved to
// the frequency they now select and the backends command the VTX as for any
// other parameter change. A disabled (0 MHz) channel leaves VTX_FREQ alone
void AP_VideoTX::update_user_bands()
{
    AP_VideoTX_Table::UserBand bands[AP_VideoTX_Table::NUM_USER_BANDS];
    // zeroed so the padding compares equal below
    memset(bands, 0, sizeof(bands));
    for (uint8_t u = 0; u < AP_VideoTX_Table::NUM_USER_BANDS; u++) {
        bands[u].replace = _user_bands[u].replace.get();
        for (uint8_t c = 0; c < AP_VideoTX_Table::MAX_CHANNELS; c++) {
            bands[u].freq[c] = _user_bands[u].freq[c].get();
        }
    }
    if (_user_bands_applied && memcmp(bands, _applied_user_bands, sizeof(bands)) == 0) {
        return;
    }
    memcpy(_applied_user_bands, bands, sizeof(bands));
    _table.set_user_bands(bands);
    // the band plan has changed, so a slot the VTX did not take, or that was
    // disabled, may be worth asking for again
    _rejected = false;
    if (!_user_bands_applied) {
        // at boot the stored VTX_FREQ already goes with these bands
        _user_bands_applied = true;
        return;
    }

    const uint16_t freq = get_frequency_mhz(_band, _channel);
    if (freq != 0) {
        _frequency_mhz.set_and_save_ifchanged(freq);
    }
}
#endif

void AP_VideoTX::resolve_reported(const AP_VideoTX_Table &table, uint8_t cfg_band, uint8_t cfg_channel,
                                  bool by_index, uint8_t &band, uint8_t &channel, uint16_t &freq)
{
#if AP_VIDEOTX_TABLE_ENABLED
    // the table may be rebuilt from the main thread while a VTX report is
    // placed in it from a backend thread
    WITH_SEMAPHORE(table.get_semaphore());
#endif

    // a VTX's own band/channel indices refer to its factory band map, not to
    // the user table
    if (freq == 0) {
        freq = AP_VideoTX_Table::factory_frequency(band, channel);
    }
    // a frequency may be in more than one band: the VTX is on the configured
    // slot when it reports that slot's frequency
    if (freq != 0 && freq == table.frequency(cfg_band, cfg_channel)) {
        band = cfg_band;
        channel = cfg_channel;
        return;
    }
    if (table.band_is_factory(cfg_band)) {
        // commanded by index, the VTX tunes a factory band from its own map
        // even if the table's frequencies were edited, so it is on the
        // configured slot when it reports that slot or the map's frequency
        // for it, and is shown on the table's frequency
        if (by_index && selectable(table, cfg_band, cfg_channel) &&
            ((band == cfg_band && channel == cfg_channel) ||
             (freq != 0 && freq == AP_VideoTX_Table::factory_frequency(cfg_band, cfg_channel)))) {
            band = cfg_band;
            channel = cfg_channel;
            freq = table.frequency(cfg_band, cfg_channel);
        }
        return;
    }
    if (freq == 0) {
        return;
    }
    // the VTX's indices mean nothing for a custom band, so place it by
    // frequency, wherever the table has it
    uint8_t b, c;
    if (table.band_and_channel_for_frequency(freq, b, c)) {
        band = b;
        channel = c;
    }
}

// not inline: it is used by each of update_band(), update_channel() and
// update_frequency(), which are themselves inlined in every backend
bool AP_VideoTX::configured_rejected() const
{
    return _rejected && _band == _rejected_band && _channel == _rejected_channel && _frequency_mhz == _rejected_frequency;
}

void AP_VideoTX::frequency_rejected(uint8_t band, uint8_t channel, uint16_t freq, bool warn)
{
    // called from the backend's thread: if the configuration has changed
    // since this was asked for, it is not the one that was refused
    if (band != _band || channel != _channel || freq != _frequency_mhz) {
        return;
    }
    if (warn && !configured_rejected()) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "VTX: rejected frequency %uMHz", unsigned(freq));
    }
    // what was asked for, not the parameters, which the main thread may have
    // changed since the check above. The flag is set last: update() reads
    // these from another thread
    _rejected_band = band;
    _rejected_channel = channel;
    _rejected_frequency = freq;
    _rejected_unlocked = (_current_options & uint8_t(VideoOptions::VTX_UNLOCKED)) != 0;
    _rejected = true;
}

// the VTX has replied to a frequency command. The reply says what the VTX is
// now on; the configuration is what the user set and is left alone, so a
// change made while the command was in flight is still sent
void AP_VideoTX::frequency_command_reply(uint8_t sent_band, uint8_t sent_channel, uint16_t sent_freq, uint16_t freq)
{
    set_reported_frequency(freq);
}

// the VTX has replied to a channel command, as above
void AP_VideoTX::channel_command_reply(uint8_t sent_band, uint8_t sent_channel, uint8_t band, uint8_t channel)
{
    set_band(band);
    set_channel(channel);
    set_frequency_mhz(get_frequency_mhz(band, channel));
}

bool AP_VideoTX::keep_reported_frequency(bool custom_band, bool by_index, uint16_t freq)
{
    // a VTX commanded by band/channel index tunes a factory band from its own
    // map, and a frequency off the factory grid is taken to be the configured
    // one, as before user bands. Keep the reported frequency for a custom
    // band, or for a VTX commanded by frequency that is on a factory
    // frequency the user bands have edited away, so that a retune is due
    return custom_band || (!by_index && AP_VideoTX_Table::is_factory_frequency(freq));
}

void AP_VideoTX::set_reported_state(uint8_t band, uint8_t channel, uint16_t freq, bool by_index)
{
    _reported_by_index = by_index;
    resolve_reported(_table, _band.get(), _channel.get(), by_index, band, channel, freq);
    _current_band = band;
    _current_channel = channel;
    _current_frequency = freq;
}

void AP_VideoTX::set_reported_frequency(uint16_t freq)
{
    _current_frequency = freq;
    if (freq == 0) {
        return;
    }
#if AP_VIDEOTX_TABLE_ENABLED
    WITH_SEMAPHORE(_table.get_semaphore());
#endif
    uint8_t band = UINT8_MAX, channel = UINT8_MAX;
    _table.band_and_channel_for_frequency(freq, band, channel);
    resolve_reported(_table, _band.get(), _channel.get(), _reported_by_index, band, channel, freq);
    _current_frequency = freq;
    if (band != UINT8_MAX) {
        _current_band = band;
        _current_channel = channel;
    }
}

// update the configured channel and band to match the frequency
void AP_VideoTX::update_configured_channel_and_band()
{
    // a frequency may be in more than one band (a user band, or a factory
    // band shared with another): stay on the configured slot if it already
    // gives this frequency
    if (_frequency_mhz != 0 && get_frequency_mhz(_band, _channel) == _frequency_mhz) {
        return;
    }
    VideoBand band;
    uint8_t channel;
    if (get_band_and_channel(_frequency_mhz, band, channel)) {
        _band.set_and_save(band);
        _channel.set_and_save(channel);
    } else {
        update_configured_frequency();
    }
}

// set the current configured values if not currently set in storage
// this is necessary so that the current settings can be seen
bool AP_VideoTX::set_defaults()
{
    if (_defaults_set) {
        return false;
    }

    // check that our current view of frequency matches band/channel
    // if not then force one to be correct
    uint16_t calced_freq = get_frequency_mhz(_current_band, _current_channel);
    if (_current_frequency != calced_freq) {
        if (_current_frequency > 0) {
            VideoBand band;
            uint8_t channel;
            if (get_band_and_channel(_current_frequency, band, channel)) {
                _current_band = band;
                _current_channel = channel;
            } else if (!keep_reported_frequency(configured_band_is_custom(), _reported_by_index, _current_frequency)) {
                _current_frequency = calced_freq;
            }
        } else {
            _current_frequency = calced_freq;
        }
    }

    // settings the user has not set follow the VTX, for this boot only: what
    // the VTX reports is never saved over the parameters
    if (!_options.configured()) {
        _options.set(_current_options);
    }
    if (!_power_mw.configured()) {
        _power_mw.set(get_power_mw());
    }
    // band, channel and frequency are one setting: if the user has set any of
    // them (a channel of 1 is the default, so it is often not stored) the VTX
    // is tuned to it, otherwise it follows the VTX
    if (!_band.configured() && !_channel.configured() && !_frequency_mhz.configured()) {
        // take the VTX's slot with the table's frequency for it, so a VTX
        // on a factory frequency the user bands have edited away is retuned
        _band.set(_current_band);
        _channel.set(_current_channel);
        const uint16_t slot_freq = get_frequency_mhz(_current_band, _current_channel);
        _frequency_mhz.set(slot_freq != 0 ? slot_freq : _current_frequency);
    } else if (configured_slot_selectable() && _frequency_mhz != get_frequency_mhz(_band, _channel)) {
        // the user's settings disagree, e.g. a frequency set without a band.
        // A disabled channel is left selected, as it is when it is disabled
        // or selected after startup
        if (_frequency_mhz > 0) {
            update_configured_channel_and_band();
        } else {
            update_configured_frequency();
        }
    }

    _defaults_set = true;

#if AP_VIDEOTX_TABLE_ENABLED
    // announced and logged by report_state_changes()
#else
    announce_vtx_settings();
#endif
    return true;
}

void AP_VideoTX::announce_vtx_settings() const
{
#if !AP_VIDEOTX_TABLE_ENABLED
    send_vtx_settings();
#endif
}

void AP_VideoTX::send_vtx_settings() const
{
    // what the VTX reports it is on, not what is being asked of it. The power
    // is the one it has taken, with what it says it is putting out if that
    // differs
    const uint16_t power_mw = get_pitmode() ? 0 : get_power_mw();
#if AP_VIDEOTX_TABLE_ENABLED
    if (!get_pitmode() && _actual_power_mw >= 0 && _actual_power_mw != power_mw) {
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "VTX: %c%d %dMHz, PWR: %dmW (actual %dmW)",
            _table.band_letter(_current_band), _current_channel + 1, _current_frequency,
            power_mw, int(_actual_power_mw));
        return;
    }
#endif
    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "VTX: %c%d %dMHz, PWR: %dmW",
        _table.band_letter(_current_band), _current_channel + 1, _current_frequency,
        power_mw);
}

// change the video power based on switch input
// 6-pos range is in the middle of the available range
void AP_VideoTX::change_power(int8_t position)
{
    if (!_enabled || position < 0 || position > 5) {
        return;
    }
    int16_t table[VTX_USER_POWER_LEVELS];
    for (uint8_t i = 0; i < VTX_USER_POWER_LEVELS; i++) {
        table[i] = get_table_entry(i);
    }
    uint16_t power;
    if (!switch_power_mw(position, table, VTX_USER_POWER_LEVELS, use_power_table(), _max_power_mw.get(), power)) {
        return;
    }
    debug("pos %d selected power %dmw", position, power);
    set_switch_power(power);
}

#if AP_VIDEOTX_POWER_TABLE_ENABLED
uint8_t AP_VideoTX::power_channel_levels() const
{
    if (!use_power_table()) {
        return 0;
    }
    uint8_t levels = 0;
    for (uint8_t i = 0; i < VTX_USER_POWER_LEVELS; i++) {
        if (get_table_entry(i) >= 0) {
            levels++;
        }
    }
    return levels;
}

uint8_t AP_VideoTX::power_level_for_input(float input, uint8_t levels)
{
    if (levels == 0) {
        return 0;
    }
    const int16_t level = int16_t(constrain_float(input, 0, 1) * levels);
    return constrain_int16(level, 0, levels - 1);
}

bool AP_VideoTX::table_level_power_mw(uint8_t level, const int16_t *user_table, uint8_t user_table_len, uint16_t &power_mw)
{
    for (uint8_t i = 0; i < user_table_len; i++) {
        if (user_table[i] < 0) {
            continue;
        }
        if (level == 0) {
            power_mw = uint16_t(user_table[i]);
            return true;
        }
        level--;
    }
    return false;
}

void AP_VideoTX::change_power_level(uint8_t level)
{
    if (!_enabled) {
        return;
    }
    int16_t table[VTX_USER_POWER_LEVELS];
    for (uint8_t i = 0; i < VTX_USER_POWER_LEVELS; i++) {
        table[i] = get_table_entry(i);
    }
    uint16_t power;
    if (!table_level_power_mw(level, table, VTX_USER_POWER_LEVELS, power)) {
        return;
    }
    debug("level %u selected power %umw", level, power);
    set_switch_power(power);
}

#endif  // AP_VIDEOTX_POWER_TABLE_ENABLED

void AP_VideoTX::set_switch_power(uint16_t power)
{
    if (power == 0) {
        if (!hal.util->get_soft_armed()) {    // don't allow pitmode to be entered if already armed
            set_configured_options(get_configured_options() | uint8_t(VideoOptions::VTX_PITMODE));
        }
    } else {
        if (has_option(VideoOptions::VTX_PITMODE)) {
            set_configured_options(get_configured_options() & ~uint8_t(VideoOptions::VTX_PITMODE));
        }
        set_configured_power_mw(power);
    }
}

// build the list of powers the switch selects between for the given
// configuration and select the one matching the switch position
bool AP_VideoTX::switch_power_mw(int8_t position, const int16_t *user_table, uint8_t user_table_len, bool user_table_enabled, uint16_t max_power_mw, uint16_t &power_mw)
{
    uint16_t steps[VTX_MAX_POWER_LEVELS + 1];
    uint8_t num_steps = 0;

#if AP_VIDEOTX_POWER_TABLE_ENABLED
    if (user_table_enabled) {
        // the user table is the definitive list of what this VTX supports, so
        // VTX_MAX_POWER does not apply - the table itself is the ceiling that
        // was asked for. A value of -1 ignores an entry, a 0 entry is pit mode at
        // that position, and the used entries in slot order are the switch's
        // only choices
        for (uint8_t i = 0; i < user_table_len; i++) {
            if (user_table[i] >= 0) {
                steps[num_steps++] = uint16_t(user_table[i]);
            }
        }
    } else
#endif  // AP_VIDEOTX_POWER_TABLE_ENABLED
    {
        // every level we believe the VTX supports, up to VTX_MAX_POWER. This
        // is the built-in list with anything above the cap trimmed off the
        // top; 0 means no cap
        const uint32_t cap = max_power_mw > 0 ? uint32_t(max_power_mw) : UINT16_MAX;
        for (uint8_t i = 0; i < VTX_MAX_POWER_LEVELS; i++) {
            if (_power_levels[i].active != PowerActive::Inactive
                && _power_levels[i].mw <= cap) {
                steps[num_steps++] = _power_levels[i].mw;
            }
        }
        // the custom learned slot can sit out of order - a VTX-reported power
        // like 300mW is stored in the slot after the built-in 1000mW slot - so
        // sort to keep the position mapping monotonic
        for (uint8_t i = 1; i < num_steps; i++) {
            const uint16_t key = steps[i];
            uint8_t j = i;
            while (j > 0 && steps[j-1] > key) {
                steps[j] = steps[j-1];
                j--;
            }
            steps[j] = key;
        }
    }

    if (num_steps == 0) {
        return false;
    }

    // subdivide the 6 switch positions over the steps
    const uint16_t level = constrain_int16(roundf((num_steps * (position + 1) / 6.0f) - 1), 0, num_steps - 1);
    power_mw = steps[level];
    debug("pos %d selected power %dmw (step %d of %d)", position, power_mw, level, num_steps);

    if (!user_table_enabled && position == 5 && power_mw < max_power_mw) {
        power_mw = max_power_mw;
        debug("selected power %dmw", power_mw);
    }

    return true;
}

namespace AP {
    AP_VideoTX& vtx() {
        return *AP_VideoTX::get_singleton();
    }
};

#endif
