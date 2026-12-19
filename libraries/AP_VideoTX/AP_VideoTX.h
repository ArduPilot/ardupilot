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
#pragma once

#include "AP_VideoTX_config.h"

#if AP_VIDEOTX_ENABLED

#include <AP_Param/AP_Param.h>
#include <AP_HAL/Semaphores.h>

#define VTX_MAX_CHANNELS 8
#define VTX_MAX_POWER_LEVELS 10
// attempts at a frequency the VTX does not take before giving up on it
#define VTX_MAX_FREQUENCY_ATTEMPTS 10

class AP_VideoTX {
public:
    AP_VideoTX();
    ~AP_VideoTX();

    /* Do not allow copies */
    CLASS_NO_COPY(AP_VideoTX);

    // init - perform required initialisation
    bool init();

    // run any required updates
    void update();

    static AP_VideoTX *get_singleton(void) {
        return singleton;
    }
    static const struct AP_Param::GroupInfo var_info[];

    enum class VideoOptions {
        VTX_PITMODE           = (1 << 0),
        VTX_PITMODE_UNTIL_ARM = (1 << 1),
        VTX_PITMODE_ON_DISARM = (1 << 2),
        VTX_UNLOCKED          = (1 << 3),
        VTX_PULLDOWN          = (1 << 4),
        VTX_SA_ONE_STOP_BIT   = (1 << 5),
        VTX_SA_IGNORE_CRC     = (1 << 6),
        VTX_CRSF_IGNORE_STAT  = (1 << 7),
    };

    static const char *band_names[];

    enum VideoBand {
        BAND_A,
        BAND_B,
        BAND_E,
        FATSHARK,
        RACEBAND,
        LOW_RACEBAND,
        BAND_1G3_A,
        BAND_1G3_B,
        BAND_X,
        BAND_3G3_A,
        BAND_3G3_B,
        MAX_BANDS
    };

    enum class PowerActive {
        Unknown,
        Active,
        Inactive
    };

    enum VTXType {
        CRSF       = 1U<<0,
        SmartAudio = 1U<<1,
        Tramp      = 1U<<2,
        MSP        = 1U<<3
    };

    struct PowerLevel {
        uint8_t level;
        uint16_t mw;
        uint8_t dbm;
        uint8_t dac; // SmartAudio v1 dac value
        PowerActive active;
    };

    static PowerLevel _power_levels[VTX_MAX_POWER_LEVELS];

    static const uint16_t VIDEO_CHANNELS[MAX_BANDS][VTX_MAX_CHANNELS];

    static uint16_t get_frequency_mhz(uint8_t band, uint8_t channel) { return VIDEO_CHANNELS[band][channel]; }
    static bool get_band_and_channel(uint16_t freq, VideoBand& band, uint8_t& channel);
    // the VTX has reported this frequency: record it, and the band and
    // channel that have it. Returns false if no channel has it, leaving the
    // band and channel alone
    bool set_frequency_and_matching_channel(uint16_t frequency_mhz);

    void set_frequency_mhz(uint16_t freq) { _current_frequency = freq; }
    void set_configured_frequency_mhz(uint16_t freq) { save_selection(_frequency_mhz, freq, _frequency_selected); }
    uint16_t get_frequency_mhz() const { return _current_frequency; }
    uint16_t get_configured_frequency_mhz() const { return _frequency_mhz; }
    bool update_frequency() const { return _defaults_set && _frequency_mhz != _current_frequency && !configured_rejected(); }
    void update_configured_frequency();
    // the VTX has not taken the configured frequency after repeated
    // attempts: warn once and stop asking for it until the configuration
    // changes, so that other changes can go out. The parameters are left
    // alone, so a reboot tries again
    void frequency_rejected(uint8_t band, uint8_t channel, uint16_t freq, bool warn=true);
    // the configured band, channel and frequency are the ones the VTX refused
    bool configured_rejected() const;
    // the VTX is not on the configured band, channel or frequency
    bool update_tuning() const;
    // true if VTX_FREQ still holds the frequency the VTX did not take but the
    // band or channel has been changed since, so they are what is wanted now
    bool rejected_frequency_superseded() const;
    // the backend has taken the band and channel that superseded the refused
    // frequency as a new request: forget the refusal, so that going back to
    // what was refused is tried and warned about again
    void clear_rejected();
    // once the configuration has moved off what the VTX refused, forget the
    // refusal, so that selecting it again is tried and warned about again.
    // A VTX unlocked since it refused may take what it would not when locked
    void update_rejected();
    // get / set power level
    void set_power_mw(uint16_t power);
    void set_power_level(uint8_t level, PowerActive active=PowerActive::Active);
    void set_power_dbm(uint8_t power, PowerActive active=PowerActive::Active);
    void set_power_dac(uint16_t power, PowerActive active=PowerActive::Active);
    // add a new dbm setting to those supported
    uint8_t update_power_dbm(uint8_t power, PowerActive active=PowerActive::Active);
    void update_all_power_dbm(uint8_t nlevels, const uint8_t levels[]);
    void set_configured_power_mw(uint16_t power);
    // VTX_POWER, or the power the VTX is kept at while VTX_POWER is one it
    // does not have
    uint16_t get_configured_power_mw() const;
    uint16_t get_power_mw() const { return _power_levels[_current_power].mw; }
    // VTX-reported actual power; -1 if the provider doesn't report it, 0 is pit mode
    void set_actual_power_mw(uint16_t power) { _actual_power_mw = int32_t(power); }
    int32_t get_actual_power_mw() const { return _actual_power_mw; }
    uint16_t get_max_power_mw() const { return _max_power_mw; }

    // get the power in dbm, rounding appropriately
    uint8_t get_configured_power_dbm() const {
        return _power_levels[find_current_power()].dbm;
    }
    // get the power "level"
    uint8_t get_configured_power_level() const {
        return _power_levels[find_current_power()].level & 0xF;
    }
    // get the power "dac"
    uint8_t get_configured_power_dac() const {
        return _power_levels[find_current_power()].dac;
    }

    // mark the power level matching the given mW as supported, learning it
    // into the custom slot if it is not a standard value
    void update_power_mw(uint16_t power_mw, PowerActive active = PowerActive::Active);
    // a provider's power index is one based and refers to the supported (active)
    // levels in ascending order, so index 1 is the lowest supported level
    uint8_t get_num_power_levels() const;
    // mW for a one based power index, 0 if not known
    uint16_t get_power_mw_for_index(uint8_t index) const;
    // one based power index for a mW value, 0 if not matched
    uint8_t get_power_index_for_mw(uint16_t power_mw) const;

    bool update_power() const;
    // change the video power based on switch input
    void change_power(int8_t position);
    // get / set the frequency band
    void set_band(uint8_t band) { _current_band = band; }
    void set_configured_band(uint8_t band) { save_selection(_band, band, _band_selected); }
    uint8_t get_configured_band() const { return _band; }
    uint8_t get_band() const { return _current_band; }
    bool update_band() const { return _defaults_set && _band != _current_band && !configured_rejected(); }
    // get / set the frequency channel
    void set_channel(uint8_t channel) { _current_channel = channel; }
    void set_configured_channel(uint8_t channel) { save_selection(_channel, channel, _channel_selected); }
    uint8_t get_configured_channel() const { return _channel; }
    uint8_t get_channel() const { return _current_channel; }
    bool update_channel() const { return _defaults_set && _channel != _current_channel && !configured_rejected(); }
    void update_configured_channel_and_band();
    // get / set vtx option
    void set_options(uint16_t options) { _current_options = options; }
    void set_configured_options(uint16_t options) { _options.set_and_save_ifchanged(options); }
    uint16_t get_configured_options() const { return _options; }
    uint16_t get_options() const { return _current_options; }
    bool has_option(VideoOptions option) const { return _options.get() & uint16_t(option); }
    // set or clear a single configured option bit, leaving the others untouched
    void set_option_enabled(VideoOptions option, bool enabled) {
        set_configured_options(enabled ? (get_configured_options() | uint16_t(option))
                                       : (get_configured_options() & ~uint16_t(option)));
    }
    bool get_configured_pitmode() const { return _options.get() & uint8_t(AP_VideoTX::VideoOptions::VTX_PITMODE); }
    bool get_pitmode() const { return _current_options & uint8_t(AP_VideoTX::VideoOptions::VTX_PITMODE); }
    bool update_options() const;
    // get / set whether the vtx is enabled
    void set_enabled(bool enabled);
    bool get_enabled() const { return _enabled; }
    bool update_enabled() const { return _defaults_set && _enabled != _current_enabled; }

    // have the parameters been updated
    bool have_params_changed() const;
    // set configured defaults from current settings, return true if defaults were set
    bool set_defaults();
    // display the current VTX settings in the GCS
    void announce_vtx_settings() const;
    // force the current values to reflect the configured values
    void set_power_is_current();
    void set_freq_is_current();
    void set_options_are_current() {  _current_options = _options; }

    void set_configuration_finished(bool configuration_finished) { _configuration_finished = configuration_finished; }
    bool is_configuration_finished() { return _configuration_finished; }

    // manage VTX backends
    bool is_provider_enabled(VTXType type) const { return (_types & type) != 0; }
    // a provider may only register if the user allows its type (VTX_TYPES)
    void set_provider_enabled(VTXType type) { if (is_type_enabled(type)) { _types |= type; } }
    // is this control transport allowed to manage the VTX
    bool is_type_enabled(VTXType type) const { return (_types_allowed & uint8_t(type)) != 0; }

    static AP_VideoTX *singleton;

private:
    uint8_t find_current_power() const;
    uint8_t find_power(uint16_t power_mw) const;
    // a band, channel or frequency that is selected is stored even when it
    // is the one being followed from the VTX, which is not. This is only
    // looked at for the first selection, as they can come with every RC
    // frame
    template <typename T, typename V>
    static void save_selection(T &param, V value, bool &selected) {
        if (!selected && !param.configured()) {
            param.set_and_save(value);
        } else {
            param.set_and_save_ifchanged(value);
        }
        selected = true;
    }
    bool _band_selected;
    bool _channel_selected;
    bool _frequency_selected;
    // channel frequency
    AP_Int16 _frequency_mhz;
    uint16_t _current_frequency;

    // power output in mw
    AP_Int16 _power_mw;
    uint16_t _current_power;
    int32_t _actual_power_mw {-1};
    AP_Int16 _max_power_mw;
    // VTX_POWER is _power_unsupported_mw, which the VTX does not have, and
    // it is kept at _power_fallback_mw. VTX_POWER itself is left alone
    bool _power_fallback;
    int16_t _power_unsupported_mw;
    uint16_t _power_fallback_mw;

    // frequency band
    AP_Int8 _band;
    uint16_t _current_band;

    // frequency channel
    AP_Int8 _channel;
    uint8_t _current_channel;

    // vtx options
    AP_UInt16 _options;
    uint16_t _current_options;

    AP_Int8 _enabled;
    bool _current_enabled;

    // bitmask of VTXType control transports the user permits (VTX_TYPES)
    AP_UInt8 _types_allowed;

    bool _initialized;
    // when defaults have been configured
    bool _defaults_set;
    // the configuration the VTX did not take, see frequency_rejected()
    bool _rejected;
    uint8_t _rejected_band;
    uint8_t _rejected_channel;
    uint16_t _rejected_frequency;
    // the VTX was unlocked when it refused
    bool _rejected_unlocked;
    // the refusal record is written by the SmartAudio thread and by
    // update(), and the power fallback is read by the SmartAudio thread
    mutable HAL_Semaphore _sem;
    // the band and channel being followed from the VTX, as none of the
    // band, channel and frequency were set when it was found
    bool _tuning_followed;
    uint8_t _followed_band;
    uint8_t _followed_channel;
    // true when configuration have been applied successfully to the VTX
    bool _configuration_finished;

    // types of VTX providers
    uint8_t _types;
};

namespace AP {
    AP_VideoTX& vtx();
};

#endif  // AP_VIDEOTX_ENABLED
