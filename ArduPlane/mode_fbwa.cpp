#include "mode.h"
#include "Plane.h"

void ModeFBWA::_exit()
{
    // disable taildrag takeoff on mode exit
    tdrag_takeoff_mode = false;
    tdrag_switch_low_required = false;
}

void ModeFBWA::update()
{
    // set nav_roll and nav_pitch using sticks
    plane.nav_roll_cd  = plane.channel_roll->norm_input() * plane.roll_limit_cd;
    plane.update_load_factor();
    float pitch_input = plane.channel_pitch->norm_input();
    if (pitch_input > 0) {
        plane.nav_pitch_cd = pitch_input * plane.aparm.pitch_limit_max*100;
    } else {
        plane.nav_pitch_cd = -(pitch_input * plane.pitch_limit_min*100);
    }
    plane.adjust_nav_pitch_throttle();
    plane.nav_pitch_cd = constrain_int32(plane.nav_pitch_cd, plane.pitch_limit_min*100, plane.aparm.pitch_limit_max.get()*100);
    if (plane.fly_inverted()) {
        plane.nav_pitch_cd = -plane.nav_pitch_cd;
    }

    // Autotune mode also calls this update function
    if (plane.control_mode != this) {
        return;
    }

    RC_Channel *chan = rc().find_channel_for_option(RC_Channel::AUX_FUNC::FBWA_TAILDRAGGER);
    if (chan != nullptr) {
        // check for the user enabling FBWA taildrag takeoff mode
        bool tdrag_mode = chan->get_aux_switch_pos() == RC_Channel::AuxSwitchPos::HIGH;
        if (!tdrag_mode) {
            tdrag_switch_low_required = false;
        }
        if (tdrag_mode && !tdrag_takeoff_mode && !tdrag_switch_low_required) {
            if ((plane.g.takeoff_tdrag_elevator != 0) &&
                (plane.auto_state.highest_airspeed < plane.g.takeoff_tdrag_speed1)) {
                tdrag_takeoff_mode = true;
                plane.gcs().send_text(MAV_SEVERITY_WARNING, "FBWA tdrag mode");
            }
        }
    }

    // leave FBWA taildrag takeoff mode once the tail is no longer being held down
    if (tdrag_takeoff_mode && (plane.takeoff_tail_hold() == 0)) {
        plane.gcs().send_text(MAV_SEVERITY_NOTICE, "FBWA tdrag off");
        tdrag_takeoff_mode = false;

        // do not enable again until the switch has been lowered
        tdrag_switch_low_required = true;
    }
}

void ModeFBWA::run()
{
    // Run base class function and then output throttle
    Mode::run();

    output_pilot_throttle();
}
