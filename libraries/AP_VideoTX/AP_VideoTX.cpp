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

#include <GCS_MAVLink/GCS.h>
#include <RC_Channel/RC_Channel.h>

#include <AP_HAL/AP_HAL.h>

extern const AP_HAL::HAL& hal;

// times a change is sent that the VTX answers without making it before it is
// taken to have refused it. Some VTXs ignore changes while they start up,
// which this outlasts: Tramp and SmartAudio take about 9s over it
static constexpr uint8_t VTX_MAX_ATTEMPTS = 20;
// options are given about 30s, as it matters more to leave pit mode
static constexpr uint8_t VTX_MAX_OPTIONS_ATTEMPTS = 60;
// requests in a row without an answer after which the VTX may have been
// powered off. Some do not answer every request
static constexpr uint8_t VTX_MAX_LOST_REQUESTS = 3;

AP_VideoTX *AP_VideoTX::singleton;

const AP_Param::GroupInfo AP_VideoTX::var_info[] = {

    // @Param: ENABLE
    // @DisplayName: Is the Video Transmitter enabled or not
    // @Description: Toggles the Video Transmitter on and off
    // @Values: 0:Disable,1:Enable
    AP_GROUPINFO_FLAGS("ENABLE", 1, AP_VideoTX, _enabled, 0, AP_PARAM_FLAG_ENABLE),

    // @Param: POWER
    // @DisplayName: Video Transmitter Power Level
    // @Description: Video Transmitter Power Level. Different VTXs support different power levels, the power level chosen will be rounded down to the nearest supported power level
    // @Range: 1 1000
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
    // @Values: 0:Band A,1:Band B,2:Band E,3:Airwave,4:RaceBand,5:Low RaceBand,6:1G3 Band A,7:1G3 Band B,8:Band X,9:3G3 Band A,10:3G3 Band B
    AP_GROUPINFO("BAND",  4, AP_VideoTX, _band, 0),

    // @Param: FREQ
    // @DisplayName: Video Transmitter Frequency
    // @Description: Video Transmitter Frequency. It follows BAND and CHANNEL, and setting it on its own selects the band and channel that have it
    // @User: Standard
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
    // @Description: Video Transmitter Maximum Power Level. Different VTXs support different power levels, this prevents the power aux switch from requesting too high a power level. The switch supports 6 power levels and the selected power will be a subdivision between 0 and this setting. A VTX that declares its own power levels (MSP) is switched between pitmode and its levels up to this setting, or its least powerful level if all are above it.
    // @Range: 25 1000
    AP_GROUPINFO("MAX_POWER", 7, AP_VideoTX, _max_power_mw, 800),

    // @Param: TYPES
    // @DisplayName: Allowed VTX control transports
    // @Description: Bitmask of the control transports permitted to manage the VTX. AP_VideoTX represents a single VTX, so when more than one transport is present (for example a CRSF VTX on the receiver and an MSP VTX on the goggles) this selects which one owns it. Clear a transport's bit to stop it taking control of the VTX. CRSF is not used once a VTX has answered on a SmartAudio or Tramp port.
    // @Bitmask: 0:CRSF,1:SmartAudio,2:Tramp,3:MSP
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("TYPES", 8, AP_VideoTX, _types_allowed, uint8_t(CRSF | SmartAudio | Tramp | MSP)),

    AP_GROUPEND
};

//#define VTX_DEBUG
#ifdef VTX_DEBUG
# define debug(fmt, args...)	hal.console->printf("VTX: " fmt "\n", ##args)
#else
# define debug(fmt, args...)	do {} while(0)
#endif

extern const AP_HAL::HAL& hal;

const char * AP_VideoTX::band_names[] = {"A","B","E","F","R","L","1G3_A","1G3_B","X","3G3_A","3G3_B"};

const uint16_t AP_VideoTX::VIDEO_CHANNELS[AP_VideoTX::MAX_BANDS][VTX_MAX_CHANNELS] =
{
    { 5865, 5845, 5825, 5805, 5785, 5765, 5745, 5725}, /* Band A */
    { 5733, 5752, 5771, 5790, 5809, 5828, 5847, 5866}, /* Band B */
    { 5705, 5685, 5665, 5645, 5885, 5905, 5925, 5945}, /* Band E */
    { 5740, 5760, 5780, 5800, 5820, 5840, 5860, 5880}, /* Airwave */
    { 5658, 5695, 5732, 5769, 5806, 5843, 5880, 5917}, /* Race */
    { 5362, 5399, 5436, 5473, 5510, 5547, 5584, 5621}, /* LO Race */
    { 1080, 1120, 1160, 1200, 1240, 1280, 1320, 1360}, /* Band 1G3_A */
    { 1080, 1120, 1160, 1200, 1258, 1280, 1320, 1360}, /* Band 1G3_B */
    { 4990, 5020, 5050, 5080, 5110, 5140, 5170, 5200}, /* Band X */
    { 3330, 3350, 3370, 3390, 3410, 3430, 3450, 3470}, /* Band 3G3_A */
    { 3170, 3190, 3210, 3230, 3250, 3270, 3290, 3310}  /* Band 3G3_B */
};

// mapping of power level to milliwatt to dbm
// valid power levels from SmartAudio spec, the adjacent levels might be the actual values
// so these are marked as level + 0x10 and will be switched if a dbm message proves it
const AP_VideoTX::PowerLevel AP_VideoTX::DEFAULT_POWER_LEVELS[VTX_MAX_POWER_LEVELS] = {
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
AP_VideoTX::PowerLevel AP_VideoTX::_power_levels[VTX_MAX_POWER_LEVELS];

AP_VideoTX::AP_VideoTX()
{
    if (singleton) {
        AP_HAL::panic("Too many VTXs");
        return;
    }
    singleton = this;

    memcpy(_power_levels, DEFAULT_POWER_LEVELS, sizeof(_power_levels));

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

    // find the index into the power table
    for (uint8_t i = 0; i < VTX_MAX_POWER_LEVELS; i++) {
        if (_power_mw <= _power_levels[i].mw) {
            if (_power_mw != _power_levels[i].mw) {
                // VTX_POWER is left alone, as the VTX may have this power
                if (i > 0) {
                    _current_power = i - 1;
                }
            } else {
                _current_power = i;
            }
            break;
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

uint16_t AP_VideoTX::get_frequency_mhz(uint8_t band, uint8_t channel)
{
    return (band < MAX_BANDS && channel < VTX_MAX_CHANNELS) ? VIDEO_CHANNELS[band][channel] : 0;
}

bool AP_VideoTX::get_band_and_channel(uint16_t freq, VideoBand& band, uint8_t& channel)
{
    for (uint8_t i = 0; i < AP_VideoTX::MAX_BANDS; i++) {
        for (uint8_t j = 0; j < VTX_MAX_CHANNELS; j++) {
            if (VIDEO_CHANNELS[i][j] == freq) {
                band = VideoBand(i);
                channel = j;
                return true;
            }
        }
    }
    return false;
}

// set the current power
void AP_VideoTX::set_configured_power_mw(uint16_t power)
{
    _power_mw.set_and_save_ifchanged(power);
}

#if AP_VIDEOTX_DEVICE_TABLE_ENABLED
// true if powers are selected from the levels an MSP VTX has declared. Not
// while SmartAudio or CRSF is in use too, as they only take the built-in ones
bool AP_VideoTX::uses_device_power_levels() const
{
    const AP_VideoTX_DeviceTable *table = get_device_table();
    return table != nullptr && table->has_known_power() &&
           (_types & (VTXType::MSP | VTXType::SmartAudio | VTXType::CRSF)) == VTXType::MSP;
}
#endif

// the configured power, rounded down to one that the VTX has, or its lowest if
// they are all higher. VTX_POWER is left as it was set. Tramp takes any power,
// and has no table of them
uint16_t AP_VideoTX::get_supported_power_mw() const
{
    if (_power_mw > 0 && is_provider_enabled(VTXType::Tramp)) {
        return _power_mw;
    }
#if AP_VIDEOTX_DEVICE_TABLE_ENABLED
    // nor are an MSP VTX's own levels in the table, and AP_MSP selects from
    // them. SmartAudio and CRSF only take powers that are
    if (_power_mw > 0 && uses_device_power_levels()) {
        return _power_mw;
    }
#endif
    uint16_t power_mw = 0;
    uint16_t lowest_mw = UINT16_MAX;
    for (uint8_t i = 0; i < VTX_MAX_POWER_LEVELS; i++) {
        const uint16_t mw = _power_levels[i].mw;
        if (_power_levels[i].active == PowerActive::Inactive) {
            continue;
        }
        if (mw == _power_mw) {
            return mw;
        }
        // 0mW is off, so it is only for when it is asked for
        if (mw > 0) {
            lowest_mw = MIN(lowest_mw, mw);
            if (mw < _power_mw) {
                power_mw = MAX(power_mw, mw);
            }
        }
    }
    return power_mw > 0 ? power_mw : lowest_mw;
}

uint16_t AP_VideoTX::get_configured_power_mw() const
{
    return is_refused(Change::POWER) ? get_power_mw() : get_supported_power_mw();
}

uint8_t AP_VideoTX::find_power(uint16_t power_mw) const
{
    for (uint8_t i = 0; i < VTX_MAX_POWER_LEVELS; i++) {
        if (power_mw == _power_levels[i].mw) {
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

/*
  mW for a power in dBm. Where a built-in level has that dBm its mW is used,
  so 26dBm is the 400mW a user sets rather than the 398mW it converts to.
  Powers above what a uint16_t holds (48dBm) give UINT16_MAX
 */
uint16_t AP_VideoTX::get_power_mw_for_dbm(uint8_t dbm)
{
    // the last level is the slot for a custom power
    for (uint8_t i = 0; i < VTX_MAX_POWER_LEVELS - 1; i++) {
        if (dbm == DEFAULT_POWER_LEVELS[i].dbm) {
            return DEFAULT_POWER_LEVELS[i].mw;
        }
    }
    return uint16_t(MIN(roundf(powf(10, dbm * 0.1f)), float(UINT16_MAX)));
}

/*
  the power levels a VTX that gives its power as an index is taken to have
  until it declares its own: CRSF VTXs, and MSP VTXs without a table. The
  index is one based, so index 1 is 25mW.
  14dBm (25mW), 20dBm (100mW), 26dBm (400mW), 29dBm (800mW)
 */
static const uint16_t default_power_mw[] { 25, 100, 400, 800 };

// mW of a one based index into the default levels, 0 past them
uint16_t AP_VideoTX::get_default_power_mw(uint8_t index)
{
    if (index < 1 || index > ARRAY_SIZE(default_power_mw)) {
        return 0;
    }
    return default_power_mw[index - 1];
}

/*
  the one based index into the default levels for a power in mW: the most
  powerful level not above it, or the least powerful if every level is.
  0 for 0mW
 */
uint8_t AP_VideoTX::get_default_power_index(uint16_t power_mw)
{
    if (power_mw == 0) {
        return 0;
    }
    uint8_t index = 1;
    for (uint8_t i = 0; i < ARRAY_SIZE(default_power_mw); i++) {
        if (power_mw >= default_power_mw[i]) {
            index = i + 1;
        }
    }
    return index;
}

#if AP_VIDEOTX_DEVICE_TABLE_ENABLED
// allocated on the VTX's first declaration, so only a VTX that has a table pays for it
AP_VideoTX_DeviceTable *AP_VideoTX::declare_device_table()
{
    WITH_SEMAPHORE(_device_table_sem);
    if (_device_table == nullptr) {
        _device_table = NEW_NOTHROW AP_VideoTX_DeviceTable;
    }
    return _device_table;
}
#endif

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

void AP_VideoTX::set_provider_enabled(VTXType type)
{
    if (!is_type_enabled(type)) {
        return;
    }
    if ((type == VTXType::SmartAudio || type == VTXType::Tramp) && (_types & VTXType::CRSF) != 0) {
        // this takes over from CRSF, which changes the powers and their levels
        // to fit what the receiver reports
        memcpy(_power_levels, DEFAULT_POWER_LEVELS, sizeof(_power_levels));
        _types = (_types & ~VTXType::CRSF) | type;
        return;
    }
    _types |= type;
}

// periodic update
void AP_VideoTX::update(void)
{
    if (!_enabled) {
        return;
    }

#if AP_VIDEOTX_DEVICE_TABLE_ENABLED
    update_for_device_table();
#endif

    // manipulate pitmode if pitmode-on-disarm or power-on-arm is set
    if (has_option(VideoOptions::VTX_PITMODE_ON_DISARM) || has_option(VideoOptions::VTX_PITMODE_UNTIL_ARM)) {
        if (hal.util->get_soft_armed() && has_option(VideoOptions::VTX_PITMODE)) {
            _options.set(_options & ~uint8_t(VideoOptions::VTX_PITMODE));
        } else if (!hal.util->get_soft_armed() && !has_option(VideoOptions::VTX_PITMODE)
            && has_option(VideoOptions::VTX_PITMODE_ON_DISARM)) {
            _options.set(_options | uint8_t(VideoOptions::VTX_PITMODE));
        }
    }
}

bool AP_VideoTX::update_options() const
{
    if (!_defaults_set) {
        return false;
    }
    // ignore everything else
    return get_pitmode() != get_configured_pitmode() || is_unlock_needed();
}

// unlock is a SmartAudio command, and is only asked for and not undone
bool AP_VideoTX::is_unlock_needed() const
{
    if (!is_provider_enabled(VTXType::SmartAudio)) {
        // CRSF and Tramp have no command for it
        return false;
    }
    if (_unlock_attempts == REFUSED) {
        // not asked for again until the option is cleared and set
        return false;
    }
    return has_option(VideoOptions::VTX_UNLOCKED) && !has_current_option(VideoOptions::VTX_UNLOCKED);
}

bool AP_VideoTX::update_power() const {
    return _defaults_set && !get_pitmode() && get_configured_power_mw() != get_power_mw();
}

bool AP_VideoTX::update_tuning() const
{
    return !is_refused(Change::TUNING) && (update_band() || update_channel() || update_frequency());
}

bool AP_VideoTX::have_params_changed() const
{
    return _enabled
        && (update_power()
        || update_tuning()
        || update_options());
}

// one that is selected again is tried again, even if too quickly for the
// backend to have seen it change
void AP_VideoTX::set_configured_tuning(AP_Int8 &param, uint8_t value)
{
    if (param != value) {
        param.set_and_save(value);
        _num_selected++;
    }
}

bool AP_VideoTX::is_tuning_taken_up() const
{
    return _tuning_index == uint8_t(_band * VTX_MAX_CHANNELS + _channel) && _num_selected == _num_taken_up;
}

// have the band or channel been set, in storage or since boot
bool AP_VideoTX::is_channel_set() const
{
    return _band != 0 || _channel != 0 || _band.configured() || _channel.configured();
}

// the band and channel that update_configured_settings() will settle on, for
// a backend that has to give them before it can be called
void AP_VideoTX::get_selected_band_and_channel(uint8_t &band, uint8_t &channel) const
{
    band = _band;
    channel = _channel;
    const bool channel_wins = _defaults_set ? !is_tuning_taken_up() : is_channel_set();
    const uint16_t frequency_mhz = _frequency_mhz;
    VideoBand frequency_band;
    uint8_t frequency_channel;
    if (!channel_wins && frequency_mhz != get_frequency_mhz(band, channel) &&
        get_band_and_channel(frequency_mhz, frequency_band, frequency_channel)) {
        band = frequency_band;
        channel = frequency_channel;
    }
}

// take up what the user has changed, making the band, channel and frequency
// agree. Band and channel win if they have changed too. Only for use once
// set_defaults() has been called, as until then they may not have been set
void AP_VideoTX::update_configured_settings()
{
    // these can be set from another thread, so what is recorded below is what
    // is read here and a change made meanwhile is taken up next time. MSP sets
    // the frequency last, so it is read first
    const uint16_t frequency_mhz = _frequency_mhz;
    const uint8_t num_selected = _num_selected;
    uint8_t band = _band;
    uint8_t channel = _channel;
    const bool channel_changed = _tuning_index != uint8_t(band * VTX_MAX_CHANNELS + channel) || _num_taken_up != num_selected;
    _num_taken_up = num_selected;
    if (channel_changed || frequency_mhz != get_frequency_mhz(band, channel)) {
        VideoBand frequency_band;
        if (!channel_changed && get_band_and_channel(frequency_mhz, frequency_band, channel)) {
            band = frequency_band;
            _band.set_and_save(band);
            _channel.set_and_save(channel);
        }
        _tuning_index = band * VTX_MAX_CHANNELS + channel;
        _frequency_mhz.set_and_save_ifchanged(get_frequency_mhz(band, channel));
        _attempts[uint8_t(Change::TUNING)] = 0;

        if (_defaults_set && _frequency_mhz == _current_frequency) {
            // the VTX is on it already, 5880MHz is both F8 and R7
            _current_band = band;
            _current_channel = channel;
            _configuration_finished = false;
        }
    }

    if (!_defaults_set) {
        // it may not be a backend that uses next_change()
        return;
    }
    const bool pitmode = get_configured_pitmode();
    if (pitmode != _last_pitmode) {
        // the count is of the pit mode that was asked for before
        _last_pitmode = pitmode;
        _attempts[uint8_t(Change::OPTIONS)] = 0;
    }
    if (!has_option(VideoOptions::VTX_UNLOCKED)) {
        // an unlock that was refused is asked for again once the option
        // has been cleared
        _unlock_attempts = 0;
    }
    if (_power_mw != _last_power_mw) {
        _last_power_mw = _power_mw;
        _attempts[uint8_t(Change::POWER)] = 0;
        // say what it has been rounded to
        _configuration_finished = false;
    }
    // there is no such channel
    if (_frequency_mhz == 0 && !is_refused(Change::TUNING)) {
        change_refused(Change::TUNING);
    }
}

// the next change needed to bring the VTX to the configured settings, which
// the backend then sends. It is worked out afresh each time from what the VTX
// last reported, so one that is missed, or undone with the VTX's own buttons,
// is sent again. They are taken in turn, so that one that the VTX does not
// make does not hold back the others.
// A VTX that keeps answering without making a change has refused it, and it is
// not sent again. One that does not answer has not refused anything
AP_VideoTX::Change AP_VideoTX::next_change(bool locked)
{
    if (!_enabled || !_defaults_set) {
        _configuration_finished = true;
        return Change::NONE;
    }
    update_configured_settings();

    for (uint8_t i = 0; i < NUM_CHANGES; i++) {
        const Change change = Change(_next_change);
        uint8_t *attempts = &_attempts[_next_change];
        // the VTX may have made a change that it has not answered, so it is
        // sent again even if the settings have since been changed back
        const uint8_t mask = 1U << _next_change;
        const bool unconfirmed = (_unconfirmed & mask) != 0;
        _next_change = (_next_change + 1) % NUM_CHANGES;

        uint8_t max_attempts = VTX_MAX_ATTEMPTS;
        bool needed = false;
        bool persist = false;
        bool answered = _answered;
        switch (change) {
        case Change::OPTIONS: {
            max_attempts = VTX_MAX_OPTIONS_ATTEMPTS;
            // there may be no video without it, so it is never given up on
            persist = get_pitmode() != get_configured_pitmode();
            const bool unlock = !persist && is_unlock_needed();
            needed = unconfirmed || persist || unlock;
            if (unlock) {
                // this is counted apart from pit mode, so that neither is
                // taken for the other
                attempts = &_unlock_attempts;
                // only the settings say whether it is unlocked
                answered = answered && !_status_due;
            }
            break;
        }
        case Change::TUNING:
            needed = !locked && (unconfirmed || update_tuning());
            break;
        case Change::POWER:
            needed = !locked && (unconfirmed || update_power());
            if (get_configured_pitmode()) {
                // setting the power takes some VTXs out of pit mode. It is
                // only lowered, if that is all that can be done
                needed = needed && is_refused(Change::OPTIONS) && get_configured_power_mw() < get_power_mw();
            }
            break;
        case Change::NONE:
            break;
        }
        if (!needed) {
            continue;
        }
        if (answered && *attempts != REFUSED && ++*attempts > max_attempts) {
            if (attempts == &_unlock_attempts) {
                unlock_refused();
            } else {
                change_refused(change);
            }
        }
        if (*attempts == REFUSED && !persist) {
            continue;
        }
        _unconfirmed |= mask;
        _answered = false;
        _status_due = true;
        _configuration_finished = false;
        return change;
    }
    _next_change = 0;

    if (locked && (update_tuning() || update_power())) {
        // these are still to be sent
        _configuration_finished = false;
    } else if (!_status_due && !_configuration_finished) {
        announce_vtx_settings();
        _configuration_finished = true;
    }
    return Change::NONE;
}

bool AP_VideoTX::is_update_needed() const
{
    if (!_defaults_set) {
        return false;
    }
    return !_configuration_finished ||
           (_enabled && (_unconfirmed != 0 || _power_mw != _last_power_mw || !is_tuning_taken_up() || have_params_changed()));
}

// the VTX cannot make, or has refused, a change. It is not sent again until
// it is changed or the VTX is restarted or unlocked. The parameters are left
// alone, so a reboot tries again
void AP_VideoTX::change_refused(Change change)
{
    _attempts[uint8_t(change)] = REFUSED;
    // say what the VTX is on
    _configuration_finished = false;
    switch (change) {
    case Change::OPTIONS:
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "VTX: pitmode change not accepted");
        break;
    case Change::TUNING:
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "VTX: rejected frequency %uMHz", unsigned(_frequency_mhz));
        break;
    case Change::POWER:
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "VTX: rejected power %dmW", int(_last_power_mw));
        break;
    case Change::NONE:
        break;
    }
}

// the same for the unlock, which a change of pit mode does not ask for again
void AP_VideoTX::unlock_refused()
{
    _unlock_attempts = REFUSED;
    _configuration_finished = false;
    GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "VTX: unlock change not accepted");
}

// what was refused is the settings last taken up, not ones selected since
bool AP_VideoTX::is_refused(Change change) const
{
    if (_attempts[uint8_t(change)] != REFUSED) {
        return false;
    }
    switch (change) {
    case Change::TUNING:
        return is_tuning_taken_up();
    case Change::POWER:
        return _last_power_mw == _power_mw;
    case Change::OPTIONS:
    case Change::NONE:
        break;
    }
    return true;
}

bool AP_VideoTX::is_change_refused() const
{
    return _unlock_attempts == REFUSED || is_refused(Change::OPTIONS) || is_refused(Change::TUNING) || is_refused(Change::POWER);
}

void AP_VideoTX::forget_refusals()
{
    memset(_attempts, 0, sizeof(_attempts));
    _unlock_attempts = 0;
}

void AP_VideoTX::request_sent()
{
    if (_unanswered < UINT8_MAX) {
        _unanswered++;
    }
}

void AP_VideoTX::reply_received(bool certain)
{
    _unconfirmed = 0;
    if (!certain) {
        return;
    }
    if (_unanswered > VTX_MAX_LOST_REQUESTS) {
        // it may have been powered up since, and what it refused before that
        // is no guide to what it takes now
        forget_refusals();
    }
    _unanswered = 0;
    _answered = true;
}

// record the options that the VTX has reported
void AP_VideoTX::set_options(uint16_t options)
{
    if (options & ~_current_options & uint8_t(VideoOptions::VTX_UNLOCKED)) {
        // a locked VTX refuses channels and powers that it takes once
        // unlocked. Pit mode is asked for even if it has been refused
        _attempts[uint8_t(Change::TUNING)] = 0;
        _attempts[uint8_t(Change::POWER)] = 0;
        _unlock_attempts = 0;
    }
    _current_options = options;
}

void AP_VideoTX::set_pitmode(bool pitmode)
{
    if (pitmode) {
        _current_options |= uint8_t(VideoOptions::VTX_PITMODE);
    } else {
        _current_options &= ~uint8_t(VideoOptions::VTX_PITMODE);
    }
}

// record the band and channel that the VTX is on
void AP_VideoTX::set_band_and_channel(uint8_t band, uint8_t channel)
{
    const uint16_t frequency_mhz = get_frequency_mhz(band, channel);
    if (frequency_mhz != 0) {
        _current_band = band;
        _current_channel = channel;
    }
    set_frequency_and_channel(frequency_mhz);
}

// record the frequency that the VTX is on and a band and channel that have
// it. 5880MHz is both F8 and R7, so the configured ones are preferred, and
// then the ones it was last on
void AP_VideoTX::set_frequency_and_channel(uint16_t frequency_mhz)
{
    _current_frequency = frequency_mhz;
    VideoBand band;
    uint8_t channel;
    if (get_frequency_mhz(_band, _channel) == frequency_mhz) {
        _current_band = _band;
        _current_channel = _channel;
    } else if (get_frequency_mhz(_current_band, _current_channel) != frequency_mhz &&
               get_band_and_channel(frequency_mhz, band, channel)) {
        _current_band = band;
        _current_channel = channel;
    }
}

// set the current configured values if not currently set in storage
// this is necessary so that the current settings can be seen
bool AP_VideoTX::set_defaults()
{
    // this is called each time that all of what the VTX is set to is known
    _status_due = false;
    // start again on anything that the VTX is now as configured for
    if (get_pitmode() == get_configured_pitmode()) {
        _attempts[uint8_t(Change::OPTIONS)] = 0;
    }
    if (!update_band() && !update_channel() && !update_frequency()) {
        _attempts[uint8_t(Change::TUNING)] = 0;
    }
    if (get_supported_power_mw() == get_power_mw()) {
        _attempts[uint8_t(Change::POWER)] = 0;
    }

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
            } else {
                _current_frequency = calced_freq;
            }
        } else {
            _current_frequency = calced_freq;
        }
    }

    // use the VTX's for any that have not been set. One that is not zero has
    // been, even if it has not reached storage yet
    if (_options == 0 && !_options.configured()) {
        _options.set_and_save(_current_options);
    }
    if (_power_mw == 0 && !_power_mw.configured()) {
        _power_mw.set_and_save(get_power_mw());
    }
    _last_power_mw = _power_mw;
    // band, channel and frequency are one setting: R1 has the default
    // channel, so it is not stored and must not be taken as not having been set
    if (is_channel_set()) {
        // they win over the frequency, which is the old one if they were
        // changed while the VTX was not powered
        _tuning_index = UINT8_MAX;
    } else if (_frequency_mhz == 0) {
        _band.set_and_save(_current_band);
        _channel.set_and_save(_current_channel);
    }
    update_configured_settings();

    _defaults_set = true;
    _configuration_finished = true;

    announce_vtx_settings();

    return true;
}

void AP_VideoTX::announce_vtx_settings() const
{
    // Output a friendly message so the user knows the VTX has been detected,
    // with the channel it is on if it has refused the configured one
#if HAL_GCS_ENABLED
    const bool refused = is_refused(Change::TUNING);
    const uint8_t band = refused ? _current_band : _band.get();
    const uint8_t channel = refused ? _current_channel : _channel.get();
    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "VTX: %s%d %dMHz, PWR: %dmW",
        band < MAX_BANDS ? band_names[band] : "?", channel + 1, refused ? _current_frequency : _frequency_mhz.get(),
        has_option(VideoOptions::VTX_PITMODE) ? 0 : get_configured_power_mw());
#endif
}

// change the video power based on switch input
// 6-pos range is in the middle of the available range
void AP_VideoTX::change_power(int8_t position)
{
    if (!_enabled || position < 0 || position > 5) {
        return;
    }
#if AP_VIDEOTX_DEVICE_TABLE_ENABLED
    _switch_position = position;
#endif
    const uint16_t power = get_switch_power_mw(position);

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

#if AP_VIDEOTX_DEVICE_TABLE_ENABLED
/*
  act on the power levels an MSP VTX declares once they have stopped
  changing for a tick, on the main thread as the power switch is read. The
  switch is first read soon after boot, before the VTX has declared its
  levels, so it chose from the built-in ones: choose again from the VTX's own
 */
void AP_VideoTX::update_for_device_table()
{
    const AP_VideoTX_DeviceTable *table = get_device_table();
    if (table == nullptr) {
        return;
    }
    const uint8_t changes = table->get_power_levels_changes();
    if (changes != _device_table_changes) {
        _device_table_changes = changes;
        _device_table_changed = true;
        return;
    }
    if (!_device_table_changed) {
        return;
    }
    _device_table_changed = false;
#if AP_RC_CHANNEL_ENABLED
    // unless the switch has been unassigned since
    if (_switch_position >= 0 && rc().find_channel_for_option(RC_Channel::AUX_FUNC::VTX_POWER) != nullptr) {
        change_power(_switch_position);
    }
#endif
}

AP_VideoTX_DeviceTable *AP_VideoTX::get_device_table() const
{
    WITH_SEMAPHORE(_device_table_sem);
    return _device_table;
}
#endif

// the power the RC power switch selects at a position from 0 to 5, 0 for pitmode
uint16_t AP_VideoTX::get_switch_power_mw(int8_t position) const
{
#if AP_VIDEOTX_DEVICE_TABLE_ENABLED
    // an MSP VTX that has declared its own power levels is switched between
    // pitmode, at the bottom position, and those allowed by VTX_MAX_POWER,
    // spread evenly over the other five with the least powerful at position 1
    // and the most powerful at the top, since it has none above them
    const AP_VideoTX_DeviceTable *table = get_device_table();
    if (is_type_enabled(VTXType::MSP) && uses_device_power_levels()) {
        uint16_t powers_mw[AP_VideoTX_DeviceTable::MAX_POWER_LEVELS + 1];
        const uint8_t num_powers = table->get_switch_powers_mw(powers_mw, uint16_t(MAX(_max_power_mw.get(), 0)));
        if (num_powers > 1) {
            if (position == 0) {
                return 0;
            }
            const uint8_t num_levels = num_powers - 1;
            return powers_mw[1 + uint8_t(roundf((num_levels - 1) * (position - 1) * 0.25f))];
        }
    }
#endif
    // first find out how many possible levels there are
    uint8_t num_active_levels = 0;
    for (uint8_t i = 0; i < VTX_MAX_POWER_LEVELS; i++) {
        if (_power_levels[i].active != PowerActive::Inactive && _power_levels[i].mw <= _max_power_mw) {
            num_active_levels++;
        }
    }
    // iterate through to find the level
    uint16_t level = constrain_int16(roundf((num_active_levels * (position + 1)/ 6.0f) - 1), 0, num_active_levels - 1);
    debug("looking for pos %d power level %d from %d", position, level, num_active_levels);
    uint16_t power = 0;
    for (uint8_t i = 0, j = 0; i < num_active_levels; i++, j++) {
        while (j < VTX_MAX_POWER_LEVELS-1 && _power_levels[j].active == PowerActive::Inactive) {
            j++;
        }
        if (i == level) {
            power = _power_levels[j].mw;
            debug("selected power %dmw", power);
            break;
        }
    }

    if (position == 5 && power < _max_power_mw) {
        power = _max_power_mw;
        debug("selected power %dmw", power);
    }
    return power;
}

namespace AP {
    AP_VideoTX& vtx() {
        return *AP_VideoTX::get_singleton();
    }
};

#endif
