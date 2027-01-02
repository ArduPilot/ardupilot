#include "mode.h"
#include "Plane.h"

#include "qautotune.h"

#if QAUTOTUNE_ENABLED

bool ModeQAutotune::_enter()
{
    return quadplane.qautotune.init();
}

void ModeQAutotune::update()
{
    set_vtol_roll_pitch_from_pilot();
}

void ModeQAutotune::run()
{
    // Tailsitters in FW pull up phase of VTOL transition run FW controllers
    if (vtol_tailsitter_transition_run()) {
        return;
    }

    quadplane.qautotune.run();

    vtol_stabilize_fixed_wing();
}

void ModeQAutotune::_exit()
{
    quadplane.qautotune.stop();
}

#endif
