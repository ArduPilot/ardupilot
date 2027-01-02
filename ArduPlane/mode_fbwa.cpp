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
#if AP_INVERTED_FLIGHT_ENABLED
    if (plane.fly_inverted()) {
        plane.nav_pitch_cd = -plane.nav_pitch_cd;
    }
#endif  // AP_INVERTED_FLIGHT_ENABLED

    // Autotune mode also calls this update function
    if (plane.control_mode != this) {
        return;
    }

    // leave FBWA taildrag takeoff mode once the tail is no longer being held down
    // it is only enabled again by the switch going high
    if (tdrag_takeoff_mode && !plane.takeoff_tail_hold()) {
        plane.gcs().send_text(MAV_SEVERITY_NOTICE, "FBWA tdrag off");
        tdrag_takeoff_mode = false;
    }
}

// set the position of the FBWA taildragger takeoff switch
void ModeFBWA::set_tdrag_switch(bool high)
{
    // taildrag takeoff is enabled by the switch going high, lowering it does nothing
    if (!high || tdrag_takeoff_mode) {
        return;
    }

    // report why the switch has not enabled taildrag takeoff
    if (plane.control_mode != this) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "FBWA tdrag: not in FBWA");
        return;
    }
    if (plane.g.takeoff_tdrag_elevator == 0) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "FBWA tdrag: TKOFF_TDRAG_ELEV is zero");
        return;
    }
    if (plane.auto_state.highest_airspeed >= plane.g.takeoff_tdrag_speed1) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "FBWA tdrag: airspeed too high");
        return;
    }
    if (plane.is_flying()) {
        // the highest airspeed is reset on mode entry, it can not be relied on in flight
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "FBWA tdrag: must be landed");
        return;
    }

    tdrag_takeoff_mode = true;
    plane.gcs().send_text(MAV_SEVERITY_WARNING, "FBWA tdrag mode");
}

void ModeFBWA::run()
{
    // Run base class function and then output throttle
    Mode::run();

    output_pilot_throttle();
}
