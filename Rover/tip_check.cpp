#include "Rover.h"

#define TIP_CHECK_DELAY_MS  500     // a level is raised once the pitch has been past it for this many milliseconds, so bumps are ignored
#define TIP_CHECK_HYST_DEG  3.0f    // the level resets once the pitch is this many degrees below TIP_CAUTION

const AP_Param::GroupInfo TipCheck::var_info[] = {

    // @Param: ENABLE
    // @DisplayName: Tip-over warning enable
    // @Description: Warns the operator when the pitch nears tipping the vehicle forward (nose down) or backward (nose up). Warning only, it never changes the vehicle's outputs or mode. Runs in all modes, armed or disarmed
    // @Values: 0:Disabled,1:Enabled
    // @User: Standard
    AP_GROUPINFO_FLAGS("ENABLE", 1, TipCheck, enable, 0, AP_PARAM_FLAG_ENABLE),

    // @Param: CAUTION
    // @DisplayName: Tip-over caution pitch
    // @Description: Pitch, nose up or nose down, at which the operator is cautioned
    // @Units: deg
    // @Range: 5 80
    // @Increment: 1
    // @User: Standard
    AP_GROUPINFO("CAUTION", 2, TipCheck, caution_deg, 20),

    // @Param: WARN
    // @DisplayName: Tip-over warning pitch
    // @Description: Pitch, nose up or nose down, at which the operator is warned to stop
    // @Units: deg
    // @Range: 5 80
    // @Increment: 1
    // @User: Standard
    AP_GROUPINFO("WARN", 3, TipCheck, warn_deg, 25),

    AP_GROUPEND
};

TipCheck::TipCheck()
{
    AP_Param::setup_object_defaults(this, var_info);
}

// check the pitch and warn the operator, called at 10Hz
void TipCheck::update()
{
    if (enable <= 0) {
        level = Level::NORMAL;
        raise_ms = 0;
        return;
    }

    const uint32_t now_ms = AP_HAL::millis();
    const float pitch_deg = AP::ahrs().get_pitch_deg();
    const float pitch_abs = fabsf(pitch_deg);

    // level the pitch is past now
    Level new_level = Level::NORMAL;
    if (pitch_abs >= warn_deg) {
        new_level = Level::WARNING;
    } else if (pitch_abs >= caution_deg) {
        new_level = Level::CAUTION;
    }

    // raise the level once the pitch has been past it for TIP_CHECK_DELAY_MS
    if (new_level > level) {
        if (raise_ms == 0) {
            raise_ms = now_ms;
        }
        if ((now_ms - raise_ms) < TIP_CHECK_DELAY_MS) {
            return;
        }
        raise_ms = 0;
        level = new_level;
        const char *dir = is_negative(pitch_deg) ? "nose down" : "nose up";
        if (level == Level::WARNING) {
            GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "Tip-over warning: %s %.1f deg, stop mission", dir, (double)pitch_abs);
        } else {
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Tip-over caution: %s %.1f deg", dir, (double)pitch_abs);
        }
        return;
    }
    raise_ms = 0;

    // reset once the pitch is TIP_CHECK_HYST_DEG below the caution pitch, so the next tilt warns again
    if (pitch_abs < (caution_deg - TIP_CHECK_HYST_DEG)) {
        level = Level::NORMAL;
    }
}
