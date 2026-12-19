#pragma once

#include <AP_AuxFunc/AP_AuxFunc.h>
#include "mode.h"

class AP_AuxFunc_Rover : public AP_AuxFunc
{
public:

    void init_function(Function ch_option, SwitchPos, uint16_t source_index) override;

protected:

    bool do_function(const Trigger &trigger) override;

private:

    void do_function_change_mode(Mode &mode,
                                 const SwitchPos ch_flag);

    void add_waypoint_for_current_loc();

    void do_function_sailboat_motor_3pos(const SwitchPos ch_flag);
};
