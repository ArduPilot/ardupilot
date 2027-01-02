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

#define VTX_MAX_CHANNELS 8
#define VTX_MAX_POWER_LEVELS 10
// entries in the user power table, one for each position of a 6 position switch
#define VTX_USER_POWER_LEVELS 6

/*
  AP_VideoTX represents the one video transmitter (VTX) on the vehicle. It
  holds what the VTX should be set to and what it last said it is set to, and
  works out what has to be sent to make the two agree. A backend only
  translates that into its protocol.

    VTX_ parameters, RC switch, --> configured   reported <-- VTX status
    OSD, Spektrum, MSP                     \     /
                                        next_change() ------> VTX command

  Configured (get_configured_*) is the VTX_ parameters, which can be changed
  from any thread. Reported (get_*) is the parameters until the VTX is found.

  A backend calls these, all from one thread:
    - next_change() each time that it can send, and sends what is returned
    - request_sent() for each request that the VTX should answer, if it can
      ask for an answer, and reply_received() for each answer
    - set_* for what the VTX reports, and then set_defaults() when it has all
      of it
  AP_SmartAudio does this from its own thread, AP_Tramp from the main loop and
  AP_CRSF_Telem from the thread that reads the RC input. An MSP VTX gives its
  settings when it starts but does not confirm a change, so AP_MSP does not use
  next_change() and sends all of the settings when one is changed. VTX_TYPES
  selects which of these are allowed, and CRSF is not used once a VTX has
  answered SmartAudio or Tramp.

  Nothing is sent until the first call to set_defaults(), which also gives any
  setting that has never been set the VTX's value. After that the options, the
  tuning (band, channel and frequency) and the power are each in one of these
  states. The state is not stored. It is worked out each time from what is
  configured, what is reported, _unconfirmed and _attempts.

    MATCHED  The VTX reports what is configured.
               -> NEEDED   the user changes it, or the VTX reports another
    NEEDED   The VTX reports something else.
               -> SENT     its turn comes in next_change()
               -> MATCHED  the VTX reports it, or the user changes it back
               -> REFUSED  the VTX has answered VTX_MAX_ATTEMPTS times, or more
                           for the options, without making it, or it is not
                           one that can be made
    SENT     The VTX has not answered since it was sent. It is sent again when
             its turn comes, even if the user has changed it back.
               -> MATCHED or NEEDED  the VTX answers
    REFUSED  It is not sent, and the user has been warned.
               -> NEEDED   the user selects another, or the VTX is unlocked or
                           may have been restarted
               -> MATCHED  the VTX reports it

  The reasons for the less obvious parts:
    - They take turns, so that one that is refused does not hold back the rest.
    - No answer is not a refusal, as the VTX may not be powered yet. After
      VTX_MAX_LOST_REQUESTS without one it may have been restarted, and what it
      refused before is no guide to what it takes now.
    - CRSF cannot tell the receiver answering from the VTX answering, so a
      change sent over it is never taken to be refused.
    - Leaving or entering pit mode is sent even if it has been refused, as there
      may be no video until the VTX leaves it. The power is not sent in pit
      mode, as that takes some VTXs out of it, except to lower it on a VTX that
      refuses to enter it.
    - What the user has changed is told from the settings last taken up
      (_tuning_index and _last_power_mw) and not from what the VTX reports, so
      a VTX that is moved with its own button is put back once it reports it.
      SmartAudio is only asked around a change, so that is at the next one.
    - VTX_POWER is left as the user set it and is rounded to a power that the
      VTX has when it is used. Only CRSF changes it, to one that has a level.
*/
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
        MAX_BANDS   // of those that VTXs have
    };
#if AP_VIDEOTX_TABLE_ENABLED
    // the user bands come after them, unless they replace one
    static constexpr uint8_t NUM_USER_BANDS = 2;
#else
    static constexpr uint8_t NUM_USER_BANDS = 0;
#endif
    static constexpr uint8_t NUM_BANDS = MAX_BANDS + NUM_USER_BANDS;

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

    // the changes that can be sent to a VTX, most important first
    enum class Change : uint8_t {
        OPTIONS,
        TUNING,
        POWER,
        NONE
    };

    struct PowerLevel {
        uint8_t level;
        uint16_t mw;
        uint8_t dbm;
        uint8_t dac; // SmartAudio v1 dac value
        PowerActive active;
    };

    static PowerLevel _power_levels[VTX_MAX_POWER_LEVELS];
    static const PowerLevel DEFAULT_POWER_LEVELS[VTX_MAX_POWER_LEVELS];

    static const uint16_t VIDEO_CHANNELS[MAX_BANDS][VTX_MAX_CHANNELS];

    // 0 if there is no such band or channel, or it is a user band's that is not used
    static uint16_t get_frequency_mhz(uint8_t band, uint8_t channel);
    static bool get_band_and_channel(uint16_t freq, VideoBand& band, uint8_t& channel);
    // the frequency that a VTX has for its own band and channel, 0 if it has no such one
    static uint16_t get_vtx_frequency_mhz(uint8_t band, uint8_t channel) {
        return (band < MAX_BANDS && channel < VTX_MAX_CHANNELS) ? VIDEO_CHANNELS[band][channel] : 0;
    }
    // the channel is set in a user band, so the VTX can only be set to it with its frequency
    static bool is_user_channel(uint8_t band, uint8_t channel) {
#if AP_VIDEOTX_TABLE_ENABLED
        // the VTX does not have an added band, whatever is set in it
        return band >= MAX_BANDS || get_user_frequency_mhz(band, channel) != 0;
#else
        return false;
#endif
    }

    void set_configured_frequency_mhz(uint16_t freq) { _frequency_mhz.set_and_save_ifchanged(freq); }
    uint16_t get_frequency_mhz() const { return _current_frequency; }
    uint16_t get_configured_frequency_mhz() const { return _frequency_mhz; }
    bool update_frequency() const { return _defaults_set && _frequency_mhz != _current_frequency; }
    // the VTX is not on the configured band, channel and frequency, and has not refused them
    bool update_tuning() const;
    // record the band and channel, or the frequency, that the VTX is on
    void set_band_and_channel(uint8_t band, uint8_t channel);
    void set_frequency_and_channel(uint16_t frequency_mhz);

    // for use by the backend controlling the VTX, from one thread:
    // the next change to send, or NONE. locked is whether the VTX only takes options
    Change next_change(bool locked);
    // the VTX cannot make, or has refused, a change
    void change_refused(Change change);
    void unlock_refused();
    // the VTX has refused something, which it may take after a restart
    bool is_change_refused() const;
    // set_defaults() has not been called, with all that the VTX is set to, since it was sent a change
    bool is_status_due() const { return _status_due; }
    // next_change() needs to be called
    bool is_update_needed() const;
    // a request that the VTX answers has been sent, and its answer received.
    // A backend that cannot tell that the VTX is there and has not been
    // restarted is not certain, and a change is then never taken to be refused
    void request_sent();
    void reply_received(bool certain);
    // requests sent since the VTX last answered
    uint8_t get_num_unanswered() const { return _unanswered; }

    // get / set power level
    void set_power_mw(uint16_t power);
    void set_power_level(uint8_t level, PowerActive active=PowerActive::Active);
    void set_power_dbm(uint8_t power, PowerActive active=PowerActive::Active);
    void set_power_dac(uint16_t power, PowerActive active=PowerActive::Active);
    // add a new dbm setting to those supported
    uint8_t update_power_dbm(uint8_t power, PowerActive active=PowerActive::Active);
    void update_all_power_dbm(uint8_t nlevels, const uint8_t levels[]);
    void set_configured_power_mw(uint16_t power);
    // rounded down to one that the VTX has, or the current one if it has refused it
    uint16_t get_configured_power_mw() const;
    const PowerLevel &get_configured_power() const { return _power_levels[find_current_power()]; }
    uint16_t get_power_mw() const { return _power_levels[_current_power].mw; }
    // VTX-reported actual power; -1 if the provider doesn't report it, 0 is pit mode
    void set_actual_power_mw(uint16_t power) { _actual_power_mw = int32_t(power); }
    int32_t get_actual_power_mw() const { return _actual_power_mw; }
    uint16_t get_max_power_mw() const { return _max_power_mw; }

    // get the power in dbm, rounding appropriately
    uint8_t get_configured_power_dbm() const {
        return _power_levels[find_current_power()].dbm;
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
#if AP_VIDEOTX_POWER_TABLE_ENABLED
    // the power table is used in place of the powers that change_power() has
    bool use_power_table() const { return _power_table_enabled != 0; }
    uint8_t get_num_power_table_levels() const;
    static uint8_t get_power_table_level(float input, uint8_t num_levels);
    void change_power_table_level(uint8_t level);
#endif
    // get / set the frequency band
    void set_configured_band(uint8_t band) { set_configured_tuning(_band, band); }
    uint8_t get_configured_band() const { return _band; }
    uint8_t get_band() const { return _current_band; }
    bool update_band() const { return _defaults_set && _band != _current_band; }
    // get / set the frequency channel
    void set_configured_channel(uint8_t channel) { set_configured_tuning(_channel, channel); }
    uint8_t get_configured_channel() const { return _channel; }
    uint8_t get_channel() const { return _current_channel; }
    bool update_channel() const { return _defaults_set && _channel != _current_channel; }
    // get / set vtx option
    void set_options(uint16_t options);
    void set_pitmode(bool pitmode);
    void set_configured_options(uint16_t options) { _options.set_and_save_ifchanged(options); }
    uint16_t get_configured_options() const { return _options; }
    uint16_t get_options() const { return _current_options; }
    bool has_option(VideoOptions option) const { return _options.get() & uint16_t(option); }
    // the same for the options that the VTX last reported
    bool has_current_option(VideoOptions option) const { return _current_options & uint16_t(option); }
    // set or clear a single configured option bit, leaving the others untouched
    void set_option_enabled(VideoOptions option, bool enabled) {
        set_configured_options(enabled ? (get_configured_options() | uint16_t(option))
                                       : (get_configured_options() & ~uint16_t(option)));
    }
    bool get_configured_pitmode() const { return _options.get() & uint8_t(AP_VideoTX::VideoOptions::VTX_PITMODE); }
    bool get_pitmode() const { return _current_options & uint8_t(AP_VideoTX::VideoOptions::VTX_PITMODE); }
    bool update_options() const;
    bool is_unlock_needed() const;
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
    void set_provider_enabled(VTXType type);
    // is the VTX enabled and this control transport allowed to manage it. A
    // Crossfire receiver can report a VTX that is not the one in use, so CRSF is
    // not used once one has answered SmartAudio or Tramp
    bool is_type_enabled(VTXType type) const {
        return _enabled && (_types_allowed & uint8_t(type)) != 0 &&
               (type != CRSF || (_types & (SmartAudio | Tramp)) == 0);
    }

    static AP_VideoTX *singleton;

private:
    uint8_t find_power(uint16_t power_mw) const;
    void set_switch_power_mw(uint16_t power);
#if AP_VIDEOTX_TABLE_ENABLED
    static int16_t get_user_frequency_mhz(uint8_t band, uint8_t channel);
#endif
    void set_configured_tuning(AP_Int8 &param, uint8_t value);
    bool is_tuning_taken_up() const;
    void update_configured_settings();
    uint16_t get_supported_power_mw() const;
    bool is_refused(Change change) const;
    void forget_refusals();
    uint8_t find_current_power() const { return find_power(get_configured_power_mw()); }
    // channel frequency
    AP_Int16 _frequency_mhz;
    uint16_t _current_frequency;

    // power output in mw
    AP_Int16 _power_mw;
    // the configured power last taken up, any difference from this is a
    // change by the user
    int16_t _last_power_mw;
    int32_t _actual_power_mw {-1};
    AP_Int16 _max_power_mw;
    uint8_t _current_power;

    // frequency band
    AP_Int8 _band;
    uint8_t _current_band;

    // frequency channel
    AP_Int8 _channel;
    uint8_t _current_channel;
    // likewise the configured band and channel, as band * 8 + channel
    uint8_t _tuning_index;
    // times that a band or channel has been selected, which may be from
    // another thread, and how many of them have been taken up
    uint8_t _num_selected;
    uint8_t _num_taken_up;

#if AP_VIDEOTX_TABLE_ENABLED
    // the user bands
    struct UserBand {
        UserBand() { AP_Param::setup_object_defaults(this, var_info); }
        static const struct AP_Param::GroupInfo var_info[];
        // the band it replaces the set channels of, or -1 to add it
        AP_Int8 replace;
        // 0 is not set and anything that is not plausible is not used
        AP_Int16 frequency_mhz[VTX_MAX_CHANNELS];
    } _user_bands[NUM_USER_BANDS];
    // the frequency that the configured channel had when it was taken up
    uint16_t _tuning_frequency_mhz;
#endif

#if AP_VIDEOTX_POWER_TABLE_ENABLED
    // the powers that the power switch selects, 0 is pit mode and -1 is not used
    AP_Int8 _power_table_enabled;
    AP_Int16 _power_table[VTX_USER_POWER_LEVELS];
#endif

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

    // for each change, how many times the VTX has answered without making
    // it. One that has been refused is not sent until it is changed again
    static constexpr uint8_t NUM_CHANGES = uint8_t(Change::NONE);
    static constexpr uint8_t REFUSED = UINT8_MAX;
    uint8_t _attempts[NUM_CHANGES];
    // the same for the unlock, which is counted apart from pit mode in the
    // options. One that has been refused is not asked for until the option
    // is cleared and set again. A change of pit mode still carries it, as
    // one command sets both
    uint8_t _unlock_attempts;
    // the configured pit mode that the attempts are counted for
    bool _last_pitmode;
    // the change whose turn it is
    uint8_t _next_change;
    // changes sent since the VTX last answered, one bit for each
    uint8_t _unconfirmed;
    // the VTX has certainly answered since it was last sent a change
    bool _answered;
    uint8_t _unanswered;
    bool _status_due;

    // true when configuration have been applied successfully to the VTX
    bool _configuration_finished;

    // types of VTX providers
    uint8_t _types;
};

namespace AP {
    AP_VideoTX& vtx();
};

#endif  // AP_VIDEOTX_ENABLED
