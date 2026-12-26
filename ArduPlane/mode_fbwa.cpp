#include "mode.h"
#include "Plane.h"

void ModeFBWA::_exit()
{
    // disable taildrag takeoff on mode exit
    tdrag_takeoff_mode = false;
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

    // leave FBWA taildrag takeoff mode once the tail is no longer being held down
    // it is only enabled again by the switch going high
    if (tdrag_takeoff_mode && (plane.takeoff_tail_hold() == 0)) {
        plane.gcs().send_text(MAV_SEVERITY_NOTICE, "FBWA tdrag off");
        tdrag_takeoff_mode = false;
    }
}

// set the position of the FBWA taildragger takeoff switch
void ModeFBWA::set_tdrag_switch(bool high)
{
    if (!high) {
        // once in FBWA taildrag takeoff is latched until the tail is no longer being held down
        if (plane.control_mode != this) {
            tdrag_takeoff_mode = false;
        }
        return;
    }

    // the switch going high enables taildrag takeoff, this can be done before entering FBWA
    if (tdrag_takeoff_mode) {
        return;
    }
    if ((plane.g.takeoff_tdrag_elevator != 0) &&
        (plane.auto_state.highest_airspeed < plane.g.takeoff_tdrag_speed1)) {
        tdrag_takeoff_mode = true;
        plane.gcs().send_text(MAV_SEVERITY_WARNING, "FBWA tdrag mode");
    }
}

void ModeFBWA::run()
{
    // Run base class function and then output throttle
    Mode::run();

    output_pilot_throttle();
}
