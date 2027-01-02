/*
 * AP_ServoRelayEvent.h
 *
 * handle DO_SET_SERVO, DO_REPEAT_SERVO, DO_SET_RELAY and
 * DO_REPEAT_RELAY commands
 */
#pragma once

#include "AP_ServoRelayEvents_config.h"

#if AP_SERVORELAYEVENTS_ENABLED

#include <AP_Param/AP_Param.h>
#include <AP_Relay/AP_Relay.h>
#include <SRV_Channel/SRV_Channel_config.h>

class AP_ServoRelayEvents {
public:
    AP_ServoRelayEvents()
#if AP_RELAY_ENABLED
        : type(EVENT_TYPE_RELAY)
#endif
    {
        _singleton = this;
    }

    /* Do not allow copies */
    CLASS_NO_COPY(AP_ServoRelayEvents);

    // get singleton instance
    static AP_ServoRelayEvents *get_singleton() {
        return _singleton;
    }

#if AP_SRV_CHANNELS_ENABLED
    bool do_set_servo(uint8_t channel, uint16_t pwm);
#endif  // AP_SRV_CHANNELS_ENABLED
#if AP_RELAY_ENABLED
    bool do_set_relay(uint8_t relay_num, uint8_t state);
#endif
#if AP_SRV_CHANNELS_ENABLED
    bool do_repeat_servo(uint8_t channel, uint16_t servo_value, int16_t repeat, uint16_t delay_time_ms);
#endif  // AP_SRV_CHANNELS_ENABLED
#if AP_RELAY_ENABLED
    bool do_repeat_relay(uint8_t relay_num, int16_t count, uint32_t period_ms);
#endif
    void update_events(void);

private:

    static AP_ServoRelayEvents *_singleton;

    // event control state
    enum event_type { 
#if AP_RELAY_ENABLED
        EVENT_TYPE_RELAY=0,
#endif
#if AP_SRV_CHANNELS_ENABLED
        EVENT_TYPE_SERVO=1
#endif  // AP_SRV_CHANNELS_ENABLED
    };

    enum event_type type;

	// when the event was started in ms
    uint32_t start_time_ms;

	// how long to delay the next firing of event in millis
    uint16_t delay_ms;

	// how many times to cycle : -1 (or -2) = forever, 2 = do one cycle, 4 = do two cycles
    int16_t repeat;

    // RC channel for servos, relay number for relays
    uint8_t channel;

#if AP_SRV_CHANNELS_ENABLED
	// PWM for servos
	uint16_t servo_value;
#endif  // AP_SRV_CHANNELS_ENABLED
};

namespace AP {
    AP_ServoRelayEvents *servorelayevents();
};

#endif  // AP_SERVORELAYEVENTS_ENABLED
