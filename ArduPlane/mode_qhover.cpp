#include "mode.h"
#include "Plane.h"

#if HAL_QUADPLANE_ENABLED

bool ModeQHover::_enter()
{
    quadplane.init_pilot_vertical_limits();

    quadplane.set_climb_rate_ms(0);

    quadplane.init_throttle_wait();
    return true;
}

void ModeQHover::update()
{
    set_vtol_roll_pitch_from_pilot();
}

/*
  control QHOVER mode
 */
void ModeQHover::run()
{
    // check for recovery from extreme attitudes, this allows
    // for the fixed wing controller to handle the recovery
    quadplane.assist.check_VTOL_recovery();

    // Tailsitters in FW pull up phase of VTOL transition run FW controllers
    if (vtol_tailsitter_transition_run()) {
        return;
    }

    vtol_hover_run();
}

#endif
