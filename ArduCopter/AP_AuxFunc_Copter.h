#pragma once

#include <AP_AuxFunc/AP_AuxFunc.h>
#include "mode.h"

class AP_AuxFunc_Copter : public AP_AuxFunc
{
public:

    __INITFUNC__ void init_function(Function ch_option, SwitchPos, uint16_t source_index) override;

protected:

    bool do_function(const Trigger &trigger) override;

private:

    void do_function_change_mode(const Mode::Number mode,
                                 const SwitchPos ch_flag);
    void do_function_change_air_mode(const SwitchPos ch_flag);
    void do_function_change_force_flying(const SwitchPos ch_flag);
#if AP_COPTER_AHRS_AUTO_TRIM_ENABLED
    void do_function_ahrs_auto_trim(const SwitchPos ch_flag);
#endif  // AP_COPTER_AHRS_AUTO_TRIM_ENABLED
};
