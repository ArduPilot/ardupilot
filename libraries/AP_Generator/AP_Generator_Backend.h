#pragma once

#include "AP_Generator.h"

#if HAL_GENERATOR_ENABLED

class AP_Generator_Backend
{
public:

    // Constructor
    AP_Generator_Backend(AP_Generator& frontend);

    // Declare a virtual destructor in case Generator drivers want to override
    virtual ~AP_Generator_Backend() {};

    virtual void init(void) = 0;
    virtual void update(void) = 0;

    // Set default to not fail arming checks
    virtual bool pre_arm_check(char *failmsg, uint8_t failmsg_len) const WARN_IF_UNUSED { return true; }

    // Set default to not fail failsafes
    virtual AP_BattMonitor::Failsafe update_failsafes(void) const {
        return AP_BattMonitor::Failsafe::None;
    }

    virtual bool healthy(void) const WARN_IF_UNUSED = 0;

    // Generator controls must return true if present in generator type
    virtual bool stop(void) WARN_IF_UNUSED { return false; }
    virtual bool idle(void) WARN_IF_UNUSED { return false; }
    virtual bool run(void) WARN_IF_UNUSED { return false; }

    // Use generator mavlink message
    virtual void send_generator_status(const GCS_MAVLINK &channel) {}

    virtual const struct AP_Param::GroupInfo *get_var_info() const {
        return nullptr;
    }

    // method to reset the amount of energy remaining in a generator.
    // This typically means someone has refueled the vehicle without
    // powering it off, and is indicating that the fuel tank is full.
    virtual bool reset_consumed_energy() WARN_IF_UNUSED { return false; }

protected:

    // Update frontend
    void update_frontend(void);

    // Measurements readings to write to front end
    float _voltage;
    float _current;
    float _fuel_remaining; // Decimal from 0 to 1
    float _fuel_remaining_l = -1; // -1 means unused
    float _consumed_mah;
    uint16_t _rpm;

    AP_Generator& _frontend;

};
#endif
