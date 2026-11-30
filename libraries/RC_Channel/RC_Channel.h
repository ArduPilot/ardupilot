/// @file	RC_Channel.h
/// @brief	RC_Channel manager, with EEPROM-backed storage of constants.
#pragma once

#include "RC_Channel_config.h"

#if AP_RC_CHANNEL_ENABLED

#include <AP_Common/AP_Common.h>
#include <AP_Param/AP_Param.h>
#include <AP_Math/AP_Math.h>
#include <AP_Common/Bitmask.h>

#include <AP_AuxFunc/AP_AuxFunc.h>

#if !AP_AUXFUNC_ENABLED
#error "RC_Channel requires AP_AuxFunc"
#endif

#define NUM_RC_CHANNELS 16

/// @class	RC_Channel
/// @brief	Object managing one RC channel
class RC_Channel {
public:
    friend class RC_Channels;
    // Constructor
    RC_Channel(void);

    enum class ControlType {
        ANGLE = 0,
        RANGE = 1,
    };

    // ch returns the radio channel be read, starting at 1.  so
    // typically Roll=1, Pitch=2, throttle=3, yaw=4.  If this returns
    // 0 then this is the dummy object which means that one of roll,
    // pitch, yaw or throttle has not been configured correctly.
    uint8_t ch() const { return ch_in + 1; }

    // setup the control preferences
    void        set_range(uint16_t high);
    uint16_t    get_range() const { return high_in; }
    void        set_angle(uint16_t angle);
    bool        get_reverse(void) const;
    void        set_default_dead_zone(int16_t dzone);
    uint16_t    get_dead_zone(void) const { return dead_zone; }

    // get the center stick position expressed as a control_in value
    int16_t     get_control_mid() const;

    // read input from hal.rcin - create a control_in value
    bool        update(void);

    // calculate an angle given dead_zone and trim. This is used by the quadplane code
    // for hover throttle
    float       pwm_to_angle_dz_trim(uint16_t dead_zone, uint16_t trim) const;

    // return a normalised input for a channel, in range -1 to 1,
    // centered around the channel trim. Ignore deadzone.
    float       norm_input() const;

    // return a normalised input for a channel, in range -1 to 1,
    // centered around the channel trim. Take into account the deadzone
    float       norm_input_dz() const;

    // return a normalised input for a channel, in range -1 to 1,
    // ignores trim and deadzone
    float       norm_input_ignore_trim() const;

    // return a normalised input for a channel, in range -1 to 1 (in
    // return parameter).  Ignores trim and deadzone.  Returns false
    // if a current value is not available (eg. in RC failsafe)
    bool       norm_input_ignore_trim(float &norm_in) const;

    // returns true if input is within deadzone of min
    bool        in_min_dz() const;

    uint8_t     percent_input() const;

    static const struct AP_Param::GroupInfo var_info[];

    // return true if input is within deadzone of trim
    bool       in_trim_dz() const;

    int16_t    get_radio_in() const { return radio_in;}
    void       set_radio_in(int16_t val) {radio_in = val;}

    int16_t    get_control_in() const { return control_in;}
    void       set_control_in(int16_t val) { control_in = val;}

    void       clear_override();
    void       set_override(const uint16_t v, const uint32_t timestamp_ms);
    bool       has_override() const;

    float    stick_mixing(const float servo_in);

    // get control input with zero deadzone
    float      get_control_in_zero_dz(void) const;

    int16_t    get_radio_min() const {return radio_min.get();}

    int16_t    get_radio_max() const {return radio_max.get();}

    int16_t    get_radio_trim() const { return radio_trim.get();}

    void       set_and_save_trim() { radio_trim.set_and_save_ifchanged(radio_in);}

    // set and save trim if changed
    void       set_and_save_radio_trim(int16_t val) { radio_trim.set_and_save_ifchanged(val);}

    // check if any of the trim/min/max param are configured, this would indicate that the user has done a calibration at somepoint
    bool       configured() { return radio_min.configured() || radio_max.configured() || radio_trim.configured(); }

    ControlType get_type(void) const { return type_in; }

    AP_Int16    option; // e.g. activate EPM gripper / enable fence

    // auxiliary switch support
    void init_aux();
    bool read_aux();

    AP_AuxFunc::SwitchPos get_aux_switch_pos() const;

    // aux position for stick gestures used by RunCam menus etc
    AP_AuxFunc::SwitchPos get_stick_gesture_pos() const;

    // pwm value under which we consider that Radio value is invalid
    static const uint16_t RC_MIN_LIMIT_PWM = 800;
    // pwm value above which we consider that Radio value is invalid
    static const uint16_t RC_MAX_LIMIT_PWM = 2200;

    // pwm value above which we condider that Radio min value is invalid
    static const uint16_t RC_CALIB_MIN_LIMIT_PWM = 1300;
    // pwm value under which we condider that Radio max value is invalid
    static const uint16_t RC_CALIB_MAX_LIMIT_PWM = 1700;

    // pwm value above which the switch/button will be invoked:
    static const uint16_t AUX_SWITCH_PWM_TRIGGER_HIGH = 1800;
    // pwm value below which the switch/button will be disabled:
    static const uint16_t AUX_SWITCH_PWM_TRIGGER_LOW = 1200;

    // pwm value above which the option will be invoked:
    static const uint16_t AUX_PWM_TRIGGER_HIGH = 1700;
    // pwm value below which the option will be disabled:
    static const uint16_t AUX_PWM_TRIGGER_LOW = 1300;

protected:

    typedef int8_t modeswitch_pos_t;
    virtual void mode_switch_changed(modeswitch_pos_t new_pos) {
        // no action by default (e.g. Tracker, Sub, who do their own thing)
    };

    // the input channel this corresponds to
    uint8_t ch_in;

private:

    // pwm is stored here; if an override is active, override_value is stored instead
    int16_t     radio_in;
    // stores the raw pwm value read from hal.rcin
    int16_t     raw_radio_in;

    // value generated from PWM normalised to configured scale
    int16_t    control_in;

    AP_Int16    radio_min;
    AP_Int16    radio_trim;
    AP_Int16    radio_max;

    AP_Int8     reversed;
    AP_Int16    dead_zone;

    ControlType type_in;
    int16_t     high_in;

    // overrides
    uint16_t override_value;
    uint32_t last_override_time;

    // return true if raw input is within deadzone of trim
    bool in_raw_trim_dz() const;
    int16_t get_raw_radio_in() const { return raw_radio_in; }

    float pwm_to_angle() const;
    float pwm_to_angle_dz(uint16_t dead_zone) const;

    float pwm_to_range() const;
    float pwm_to_range_dz(uint16_t dead_zone) const;

    bool read_3pos_switch(AP_AuxFunc::SwitchPos &ret) const WARN_IF_UNUSED;
    bool read_6pos_switch(int8_t& position) WARN_IF_UNUSED;

    // Structure used to detect and debounce switch changes
    struct {
        int8_t debounce_position = -1;
        int8_t current_position = -1;
        uint32_t last_edge_time_ms;
        bool initialised;
    } switch_state;

    void reset_mode_switch();
    void read_mode_switch();
    bool debounce_completed(int8_t position);
    // returns true if the first time we successfully read the
    // channel's three-position-switch position we should record that
    // position as the current position *without* executing the
    // associated auxiliary function.  e.g. do not attempt to arm a
    // vehicle when the user turns on their transmitter with the arm
    // switch high!
    bool init_position_on_first_radio_read(AP_AuxFunc::Function func) const;
};


/*
  class	RC_Channels. Hold the full set of RC_Channel objects
*/
class RC_Channels {
public:
    friend class SRV_Channels;
    friend class RC_Channel;
    // constructor
    RC_Channels(void);

    __INITFUNC__ void init(void);

    // get singleton instance
    static RC_Channels *get_singleton() {
        return _singleton;
    }

    static const struct AP_Param::GroupInfo var_info[];

    // this function is implemented in the child class in the vehicle
    // code
    virtual RC_Channel *channel(uint8_t chan) = 0;
    virtual const RC_Channel *channel(uint8_t chan) const = 0;
    // helper used by scripting to convert the above function from 0 to 1 indexeing
    // range is checked correctly by the underlying channel function
    RC_Channel *lua_rc_channel(const uint8_t chan) {
        return channel(chan -1);
    }

    uint8_t get_radio_in(uint16_t *chans, const uint8_t num_channels); // reads a block of chanel radio_in values starting from channel 0
                                                                       // returns the number of valid channels

    static uint8_t get_valid_channel_count(void);                      // returns the number of valid channels in the last read
    static int16_t get_receiver_rssi(void);                            // returns [0, 255] for receiver RSSI (0 is no link) if present, otherwise -1
    static int16_t get_receiver_link_quality(void);                         // returns 0-100 % of last 100 packets received at receiver are valid
    bool read_input(void);                                             // returns true if new input has been read in
    static void clear_overrides(void);                                 // clears any active overrides
    static void set_override(const uint8_t chan, const int16_t value, const uint32_t timestamp_ms = 0); // set a channels override value
    static bool has_active_overrides(void);                            // returns true if there are overrides applied that are valid

    // returns a mask indicating which channels have overrides.  Bit 0
    // is RC channel 1.  Beware this is not a cheap call.
    uint16_t get_override_mask() const;

    class RC_Channel *find_channel_for_option(const AP_AuxFunc::Function option);
    bool duplicate_options_exist();

    void init_aux_all();
    void read_aux_all();

    // mode switch handling
    void reset_mode_switch();
    virtual void read_mode_switch();

    virtual bool in_rc_failsafe() const { return true; };
    virtual bool has_valid_input() const;
    virtual RC_Channel *get_arming_channel(void) const { return nullptr; };

    bool gcs_overrides_enabled() const { return _gcs_overrides_enabled; }
    void set_gcs_overrides_enabled(bool enable) {
        _gcs_overrides_enabled = enable;
        if (!_gcs_overrides_enabled) {
            clear_overrides();
        }
    }

    enum class Option {
        IGNORE_RECEIVER         = (1U << 0), // RC receiver modules
        IGNORE_OVERRIDES        = (1U << 1), // MAVLink overrides
        IGNORE_FAILSAFE         = (1U << 2), // ignore RC failsafe bits
        FPORT_PAD               = (1U << 3), // pad fport telem output
        LOG_RAW_DATA            = (1U << 4), // log rc input bytes
        ARMING_CHECK_THROTTLE   = (1U << 5), // run an arming check for neutral throttle
        ARMING_SKIP_CHECK_RPY   = (1U << 6), // skip the an arming checks for the roll/pitch/yaw channels
        ALLOW_SWITCH_REV        = (1U << 7), // honor the reversed flag on switches
        CRSF_CUSTOM_TELEMETRY   = (1U << 8), // use passthrough data for crsf telemetry
        SUPPRESS_CRSF_MESSAGE   = (1U << 9), // suppress CRSF mode/rate message for ELRS systems
        MULTI_RECEIVER_SUPPORT  = (1U << 10), // allow multiple receivers
        USE_CRSF_LQ_AS_RSSI     = (1U << 11), // returns CRSF link quality as RSSI value, instead of RSSI
        CRSF_FM_DISARM_STAR     = (1U << 12), // when disarmed, add a star at the end of the flight mode in CRSF telemetry
        ELRS_420KBAUD           = (1U << 13), // use 420kbaud for ELRS protocol
        CLEAR_OVERRIDES_BY_RC   = (1U << 14), // clear MAVLink overrides when the pilot moves the RC sticks (per-vehicle definition)
    };

    bool option_is_enabled(Option option) const {
        return _options & uint32_t(option);
    }

    virtual bool arming_check_throttle() const {
        return option_is_enabled(Option::ARMING_CHECK_THROTTLE);
    }

    // returns true if overrides should time out.  If true is returned
    // then returned_timeout_ms will contain the timeout in
    // milliseconds, with 0 meaning overrides are disabled.
    bool get_override_timeout_ms(uint32_t &returned_timeout_ms) const {
        const float value = _override_timeout.get();
        if (is_positive(value)) {
            returned_timeout_ms = uint32_t(value * 1e3f);
            return true;
        }
        if (is_zero(value)) {
            returned_timeout_ms = 0;
            return true;
        }
        // overrides will not time out
        return false;
    }

    // get mask of enabled protocols
    uint32_t enabled_protocols() const;

    // returns true if we have had a direct detach RC receiver, does not include overrides
    bool has_had_rc_receiver() const { return _has_had_rc_receiver; }

    // returns true if we have had an override on any channel
    bool has_had_rc_override() const { return _has_had_override; }

    /*
      get the RC input PWM value given a channel number.  Note that
      channel numbers start at 1, as this API is designed for use in
      LUA
    */
    bool get_pwm(uint8_t channel, uint16_t &pwm) const;

    uint32_t last_input_ms() const { return last_update_ms; };

    // scripting binding; use AP::auxfunc().run_function() instead
    bool run_aux_function(AP_AuxFunc::Function ch_option, AP_AuxFunc::SwitchPos pos, AP_AuxFunc::Trigger::Source source, uint16_t source_index) {
        return AP::auxfunc().run_function(ch_option, pos, source, source_index);
    }

    // check if flight mode channel is assigned RC option
    // return true if assigned
    bool flight_mode_channel_conflicts_with_rc_option() const;

    // flight_mode_channel_number must be overridden in vehicle specific code
    virtual int8_t flight_mode_channel_number() const = 0;

    // set and get calibrating flag, stops arming if true
    void calibrating(bool b) { gcs_is_calibrating = b; }
    bool calibrating() { return gcs_is_calibrating; }

#if AP_EXTERNAL_BINDING_ENABLED
    // scripting binding; use AP::auxfunc().get_cached() instead
    bool get_aux_cached(AP_AuxFunc::Function aux_fn, uint8_t &pos) {
        return AP::auxfunc().get_cached(aux_fn, pos);
    }
#endif

    // returns true if we've ever seen RC input, via overrides or via
    // AP_RCProtocol
    bool has_ever_seen_rc_input() const {
        return _has_ever_seen_rc_input;
    }

    // get failsafe timeout in milliseconds
    uint32_t get_fs_timeout_ms() const { return MAX(_fs_timeout * 1000, 100); }

    // methods which return RC input channels used for various axes.
    const RC_Channel &get_roll_channel() const;
    const RC_Channel &get_pitch_channel() const;
    const RC_Channel &get_yaw_channel() const;
    const RC_Channel &get_throttle_channel() const;
    const RC_Channel &get_forward_channel() const;
    const RC_Channel &get_lateral_channel() const;

    RC_Channel &get_roll_channel();
    RC_Channel &get_pitch_channel();
    RC_Channel &get_yaw_channel();
    RC_Channel &get_throttle_channel();
    RC_Channel &get_forward_channel();
    RC_Channel &get_lateral_channel();

    bool seen_neutral_rudder() const { return have_seen_neutral_rudder; }

    // returns true when pilot input should clear an active MAVLink override; vehicles override to define which axes count
    virtual bool has_pilot_input_for_override_clear();

protected:

    void new_override_received() {
        has_new_overrides = true;
        _has_had_override = true;
    }

    // returns true if the channel's raw pwm is outside its trim deadzone
    static bool channel_outside_trim_dz(const RC_Channel &ch);

    // returns true if throttle moved beyond deadzone since override start
    bool throttle_moved_since_override_start() const;

private:
    static RC_Channels *_singleton;
    // this static arrangement is to avoid static pointers in AP_Param tables
    static RC_Channel *channels;

    uint32_t last_update_ms;
    bool has_new_overrides;
    bool _has_had_rc_receiver; // true if we have had a direct detach RC receiver, does not include overrides
    bool _has_had_override; // true if we have had an override on any channel
    int16_t override_start_throttle; // throttle value at the moment an override was activated

    AP_Float _override_timeout;
    AP_UInt32 _options;
    AP_UInt32 _protocols;
    AP_Float _fs_timeout;

    // set to true if we see overrides or other RC input
    bool _has_ever_seen_rc_input;

    RC_Channel *flight_mode_channel();
    const RC_Channel *flight_mode_channel() const;

    // Allow override by default at start
    bool _gcs_overrides_enabled = true;

    // true if GCS is performing a RC calibration
    bool gcs_is_calibrating;

    const RC_Channel &get_rcmap_channel_nonnull(uint8_t rcmap_number) const;
    RC_Channel &get_rcmap_channel_nonnull(uint8_t rcmap_number);

    // time that rudder arming has been running
    uint32_t rudder_arm_timer;
    // true if we have seen a neutral rudder control input after
    // arming via rudder-input:
    bool have_seen_neutral_rudder;
    // check for arm/disarm command based on rudder stick position:
    void rudder_arm_disarm_check();

    // returns true if pilot stick input has exited any deadzone (or throttle moved)
    bool should_ignore_overrides(void);
    void set_override_start_throttle(int16_t pwm) { override_start_throttle = pwm; }
};

RC_Channels &rc();

#endif  // AP_RC_CHANNEL_ENABLED
