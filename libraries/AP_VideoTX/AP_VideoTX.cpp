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
    // @Description: Video Transmitter Maximum Power Level. Different VTXs support different power levels, this prevents the power aux switch from requesting too high a power level. The switch supports 6 power levels and the selected power will be a subdivision between 0 and this setting.
    // @Range: 25 1000
    AP_GROUPINFO("MAX_POWER", 7, AP_VideoTX, _max_power_mw, 800),

    // @Param: TYPES
    // @DisplayName: Allowed VTX control transports
    // @Description: Bitmask of the control transports permitted to manage the VTX. AP_VideoTX represents a single VTX, so when more than one transport is present (for example a CRSF VTX on the receiver and an MSP VTX on the goggles) this selects which one owns it. Clear a transport's bit to stop it taking control of the VTX.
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

    // find the index into the power table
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
    _current_band = _band;
    _current_channel = _channel;
    _current_frequency = _frequency_mhz;
    _current_options = _options;
    _current_enabled = _enabled;
    _initialized = true;

    return true;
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

// the VTX has reported this frequency: record it, and the band and channel
// that have it. Returns false if no channel has it, leaving the band and
// channel alone
bool AP_VideoTX::set_frequency_and_matching_channel(uint16_t frequency_mhz)
{
    _current_frequency = frequency_mhz;

    const uint8_t conf_band = _band;
    const uint8_t conf_channel = _channel;
    VideoBand band;
    uint8_t channel;
    if (conf_band < MAX_BANDS && conf_channel < VTX_MAX_CHANNELS &&
        get_frequency_mhz(conf_band, conf_channel) == frequency_mhz) {
        // two channels can share a frequency, 5880MHz is both F8 and R7. The
        // VTX is on the configured one if it has its frequency
        _current_band = conf_band;
        _current_channel = conf_channel;
    } else if (get_band_and_channel(frequency_mhz, band, channel)) {
        _current_band = band;
        _current_channel = channel;
    } else {
        return false;
    }
    return true;
}

// not inline: it is used by each of update_band(), update_channel() and
// update_frequency(), which are themselves inlined in every backend
bool AP_VideoTX::configured_rejected() const
{
    WITH_SEMAPHORE(_sem);
    return _rejected && _band == _rejected_band && _channel == _rejected_channel && _frequency_mhz == _rejected_frequency;
}

bool AP_VideoTX::rejected_frequency_superseded() const
{
    WITH_SEMAPHORE(_sem);
    return _rejected && _frequency_mhz == _rejected_frequency && (_band != _rejected_band || _channel != _rejected_channel);
}

void AP_VideoTX::clear_rejected()
{
    WITH_SEMAPHORE(_sem);
    _rejected = false;
}

void AP_VideoTX::update_rejected()
{
    WITH_SEMAPHORE(_sem);
    if (!_rejected) {
        return;
    }
    const bool unlocked = (_current_options & uint8_t(VideoOptions::VTX_UNLOCKED)) != 0;
    if ((unlocked && !_rejected_unlocked) || (!configured_rejected() && !rejected_frequency_superseded())) {
        _rejected = false;
    }
}

void AP_VideoTX::frequency_rejected(uint8_t band, uint8_t channel, uint16_t freq, bool warn)
{
    WITH_SEMAPHORE(_sem);
    // called from the backend's thread: if the configuration has changed
    // since this was asked for, it is not the one that was refused
    if (band != _band || channel != _channel || freq != _frequency_mhz) {
        return;
    }
    if (warn && !configured_rejected()) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "VTX: rejected frequency %uMHz", unsigned(freq));
    }
    // what was asked for, not the parameters, which the main thread may have
    // changed since the check above
    _rejected_band = band;
    _rejected_channel = channel;
    _rejected_frequency = freq;
    _rejected_unlocked = (_current_options & uint8_t(VideoOptions::VTX_UNLOCKED)) != 0;
    _rejected = true;
}

// set the current power
void AP_VideoTX::set_configured_power_mw(uint16_t power)
{
    _power_mw.set_and_save_ifchanged(power);
}

uint16_t AP_VideoTX::get_configured_power_mw() const
{
    WITH_SEMAPHORE(_sem);
    return (_power_fallback && _power_mw == _power_unsupported_mw) ? _power_fallback_mw : uint16_t(_power_mw.get());
}

uint8_t AP_VideoTX::find_current_power() const
{
    return find_power(get_configured_power_mw());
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
    // check that the requested power is actually allowed. If it is not the
    // VTX is kept at the power it is on. VTX_POWER is left as the user set
    // it, in RAM as well as in storage: a save of it may still be queued,
    // and a later selection of the power the VTX is on is then a change
    const bool unsupported = _power_levels[find_power(_power_mw)].active == PowerActive::Inactive;
    WITH_SEMAPHORE(_sem);
    if (_power_fallback && (_power_mw != _power_unsupported_mw || !unsupported)) {
        _power_fallback = false;
    }
    if (!_power_fallback && unsupported && _power_mw != get_power_mw()) {
        debug("power kept at %dmw, not %dmw", get_power_mw(), _power_mw.get());
        _power_unsupported_mw = _power_mw;
        _power_fallback_mw = get_power_mw();
        _power_fallback = true;
    }
}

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
    const uint16_t power_mw = get_configured_power_mw();
    if (!_defaults_set || power_mw == get_power_mw() || get_pitmode()) {
        return false;
    }
    // check that the requested power is actually allowed
    for (uint8_t i = 0; i < VTX_MAX_POWER_LEVELS; i++) {
        if (power_mw == _power_levels[i].mw
            && _power_levels[i].active != PowerActive::Inactive) {
            return true;
        }
    }
    // Tramp accepts arbitrary mW; the table check above is SmartAudio-only
    if (power_mw > 0 && is_provider_enabled(VTXType::Tramp)) {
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
    const uint16_t frequency_mhz = get_frequency_mhz(_band, _channel);
    if (_tuning_followed && _band == _followed_band && _channel == _followed_channel &&
        !_band.configured() && !_channel.configured() && !_frequency_mhz.configured()) {
        // nothing has been set, so the tuning is the VTX's own, which is
        // followed and not stored. A band or channel that has been changed
        // is the user's, whether or not it has reached storage yet
        _frequency_mhz.set(frequency_mhz);
        return;
    }
    _tuning_followed = false;
    _frequency_mhz.set_and_save(frequency_mhz);
    // the band and channel go with it. One the user has not set is the
    // VTX's, and without it a frequency two bands have, as 5880MHz is both
    // F8 and R7, comes back on the other band after a reboot
    _band.save();
    _channel.save();
}

// update the configured channel and band to match the frequency
void AP_VideoTX::update_configured_channel_and_band()
{
    // a frequency may be in more than one band: stay on the configured
    // channel if it already gives this frequency
    if (get_frequency_mhz(_band, _channel) == _frequency_mhz) {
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
            } else {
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
        _band.set(_current_band);
        _channel.set(_current_channel);
        _frequency_mhz.set(_current_frequency);
        _followed_band = _current_band;
        _followed_channel = _current_channel;
        _tuning_followed = true;
    } else if (_frequency_mhz != get_frequency_mhz(_band, _channel)) {
        // the user's settings disagree, e.g. a frequency set without a band
        if (_frequency_mhz > 0) {
            update_configured_channel_and_band();
        } else {
            update_configured_frequency();
        }
    }

    _defaults_set = true;

    announce_vtx_settings();

    return true;
}

void AP_VideoTX::announce_vtx_settings() const
{
    // Output a friendly message so the user knows the VTX has been detected.
    // While the configuration is one the VTX refused, show what it is on
    const bool rejected = configured_rejected() && _current_band < MAX_BANDS;
    const uint8_t band = rejected ? _current_band : uint8_t(_band.get());
    const uint8_t channel = rejected ? _current_channel : uint8_t(_channel.get());
    const uint16_t freq = rejected ? _current_frequency : uint16_t(_frequency_mhz.get());
    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "VTX: %s%d %dMHz, PWR: %dmW",
        band_names[band], channel + 1, freq,
        has_option(VideoOptions::VTX_PITMODE) ? 0 : get_configured_power_mw());
}

// change the video power based on switch input
// 6-pos range is in the middle of the available range
void AP_VideoTX::change_power(int8_t position)
{
    if (!_enabled || position < 0 || position > 5) {
        return;
    }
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

namespace AP {
    AP_VideoTX& vtx() {
        return *AP_VideoTX::get_singleton();
    }
};

#endif
