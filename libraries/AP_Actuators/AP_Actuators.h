#pragma once

#include "AP_Actuators_config.h"

#if AP_ACTUATORS_ENABLED

#include <AP_Param/AP_Param.h>

class AP_Actuators
{
public:
    AP_Actuators();

    /* Do not allow copies */
    CLASS_NO_COPY(AP_Actuators);

    // var_info for holding Parameter information
    static const struct AP_Param::GroupInfo var_info[];

    // Singleton access
    static AP_Actuators *get_singleton(void)
    {
        return _singleton;
    }

    void initialize_actuators();
    void update_actuators();
    void increase_actuator(uint8_t actuator_num);
    void decrease_actuator(uint8_t actuator_num);
    void min_actuator(uint8_t actuator_num);
    void max_actuator(uint8_t actuator_num);
    void min_toggle_actuator(uint8_t actuator_num);
    void max_toggle_actuator(uint8_t actuator_num);
    void center_actuator(uint8_t actuator_num);

    // set actuator from a value in [-1,1]; out-of-range values are
    // constrained. Returns false if no output is assigned to the actuator.
    // The output is not written until update_actuators() is called.
    bool set_actuator(uint8_t actuator_num, float value);

    // true if an output is assigned to the actuator
    bool actuator_assigned(uint8_t actuator_num) const;

protected:
    // one per SRV_Channel function k_actuator1..k_actuator6
    static const uint8_t MAX_INSTANCES = 6;

    AP_Float actuator_increment_step[MAX_INSTANCES];
    float aux_actuator_value[MAX_INSTANCES];

private:
    static AP_Actuators *_singleton;
};

#endif // AP_ACTUATORS_ENABLED
