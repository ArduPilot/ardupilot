#include "Copter.h"

#if MODE_SWARM_DROP_ENABLED

/*
 * SWARM DROP flight mode (mode number 29)
 *
 * Listens for the custom NODE_SERVICE mavlink message (id 11070).
 * When a message arrives from node_id 0, the
 * vehicle flies to the message's lat / lon / alt (alt relative to home)
 * at NODE_SPEED m/s, then holds position there.
 *
 * Until a target arrives the vehicle holds its current position.
 */

// node whose messages this mode obeys
static constexpr uint8_t SWARM_DROP_MASTER_NODE_ID = 0;

// initialise the mode
bool ModeSwarmDrop::init(bool ignore_checks)
{
    // set up waypoint controller with the NODE_SPEED parameter
    wp_nav->wp_and_spline_init_m(constrain_float(g2.node_speed_ms, 0.5f, 20.0f));

    // hold at the current stopping point until a target arrives
    Vector3p stopping_point_ned_m;
    wp_nav->get_wp_stopping_point_NED_m(stopping_point_ned_m);
    if (!wp_nav->set_wp_destination_NED_m(stopping_point_ned_m, false)) {
        return false;
    }

    auto_yaw.set_mode_to_default(false);
    reached_notified = true;   // nothing to report while just holding

    // a target was received before switching into this mode: fly to it now
    if (have_target) {
        start_to_target();
    } else {
        gcs().send_text(MAV_SEVERITY_INFO, "%s: holding, waiting for node %u",
                        name(), (unsigned)SWARM_DROP_MASTER_NODE_ID);
    }

    return true;
}

// run the mode, called at 100hz or more
void ModeSwarmDrop::run()
{
    // if not armed or landed, keep motors safe
    if (is_disarmed_or_landed()) {
        make_safe_ground_handling(copter.is_tradheli() && motors->get_interlock());
        return;
    }

    // set motors to full range
    motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);

    // run waypoint controller (also sets the vertical target)
    copter.failsafe_terrain_set_status(wp_nav->update_wpnav());

    // run vertical position controller
    pos_control->D_update_controller();

    // attitude controller, yaw handled by auto_yaw (points along the track)
    attitude_control->input_thrust_vector_heading(pos_control->get_thrust_vector(), auto_yaw.get_heading());

    // report arrival once
    if (!reached_notified && wp_nav->reached_wp_destination()) {
        reached_notified = true;
        AP_Notify::events.waypoint_complete = 1;
        gcs().send_text(MAV_SEVERITY_INFO, "%s: target reached", name());
    }
}

// handle an incoming NODE_SERVICE message
void ModeSwarmDrop::handle_node_service(const mavlink_node_service_t &packet)
{
    // only obey node 0
    if (packet.node_id != SWARM_DROP_MASTER_NODE_ID) {
        return;
    }


    // sanity check the position
    if (!check_latlng(packet.lat, packet.lon) || !isfinite(packet.alt)) {
        gcs().send_text(MAV_SEVERITY_WARNING, "%s: invalid target", name());
        return;
    }

    // altitude in the message is metres relative to home
    const Location new_target(packet.lat, packet.lon, int32_t(packet.alt * 100.0f),
                              Location::AltFrame::ABOVE_HOME);

    // ignore repeats of the same target so a node can send it at a steady rate
    if (have_target && new_target.same_loc_as(target_loc) &&
        new_target.alt == target_loc.alt) {
        return;
    }

    target_loc = new_target;
    have_target = true;

    gcs().send_text(MAV_SEVERITY_INFO, "%s: node %u, target received",
                    name(), (unsigned)packet.node_id);

    // if we are flying in this mode, go now; otherwise go when the mode is entered
    if (copter.flightmode == this) {
        start_to_target();
    }
}

// send the stored target to the waypoint controller
void ModeSwarmDrop::start_to_target()
{
    // pick up any change to NODE_SPEED
    wp_nav->set_speed_NE_ms(constrain_float(g2.node_speed_ms, 0.5f, 20.0f));

    if (!wp_nav->set_wp_destination_loc(target_loc)) {
        // only fails if terrain data is missing or the EKF origin is not set
        gcs().send_text(MAV_SEVERITY_WARNING, "%s: failed to set target", name());
        return;
    }

    auto_yaw.set_mode_to_default(false);
    reached_notified = false;

    gcs().send_text(MAV_SEVERITY_INFO, "%s: flying to target at %.1f m/s",
                    name(), (double)g2.node_speed_ms.get());
}

// broadcast NODE_SERVICE with this vehicle's NODE_ID and current position.
// Called at 1Hz from Copter::one_hz_loop() regardless of flight mode.
//   drop_type  : 0
//   drop_state : 1 if payload dropped, otherwise 0
void ModeSwarmDrop::send_node_status() const
{
    Location loc;
    if (!AP::ahrs().get_location(loc)) {
        // no position estimate yet
        return;
    }
    int32_t alt_above_home_cm;
    if (!loc.get_alt_cm(Location::AltFrame::ABOVE_HOME, alt_above_home_cm)) {
        return;
    }

    //const bool busy = (copter.flightmode == this) && !reached_notified;

    const mavlink_node_service_t packet {
        lat : loc.lat,
        lon : loc.lng,
        alt : alt_above_home_cm * 0.01f,
        node_id : uint8_t(constrain_int16(g2.node_id, 0, 255)),
        drop_type : 0,
        drop_state : 0, // Yet to be implemented
    };
    gcs().send_to_active_channels(MAVLINK_MSG_ID_NODE_SERVICE, (const char *)&packet);
}

float ModeSwarmDrop::wp_distance_m() const
{
    return wp_nav->get_wp_distance_to_destination_m();
}

float ModeSwarmDrop::wp_bearing_deg() const
{
    return degrees(wp_nav->get_wp_bearing_to_destination_rad());
}

#endif  // MODE_SWARM_DROP_ENABLED
