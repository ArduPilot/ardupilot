#pragma once

#include <AP_AuxFunc/AP_AuxFunc.h>

class AP_AuxFunc_Plane : public AP_AuxFunc
{
public:

    void init_function(Function ch_option, SwitchPos ch_flag, uint16_t source_index) override;

protected:

    bool do_function(const Trigger &trigger) override;

private:

    void do_function_change_mode(Mode::Number number,
                                 SwitchPos ch_flag);

#if HAL_QUADPLANE_ENABLED
    void do_function_q_assist_state(SwitchPos ch_flag);
#endif

    void do_function_crow_mode(SwitchPos ch_flag);

    void do_function_soaring_3pos(SwitchPos ch_flag);

    void do_function_flare(SwitchPos ch_flag);
};
