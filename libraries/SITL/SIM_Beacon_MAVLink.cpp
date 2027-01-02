/*
   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */
/*
  Simulator for a ranging beacon system sending MAVLink RANGING_BEACON messages
*/

#include "SIM_Beacon_MAVLink.h"

#if AP_SIM_BEACON_MAVLINK_ENABLED

#include <AP_HAL/AP_HAL.h>
#include <SITL/SITL.h>
#include "SIM_Aircraft.h"

using namespace SITL;

const AP_Param::GroupInfo SIM::BeaconMAVLinkParms::var_info[] = {
    // @Param: SPREAD
    // @DisplayName: Beacon spread
    // @Description: North/south and east/west distance of the four simulated MAVLink beacons from home
    // @Units: m
    // @User: Advanced
    AP_GROUPINFO("SPREAD",   1, BeaconMAVLinkParms, spread, 500),

    // @Param: NOISE
    // @DisplayName: Beacon range noise
    // @Description: 1-sigma noise added to the simulated MAVLink beacon ranges, also reported as the range accuracy
    // @Units: m
    // @User: Advanced
    AP_GROUPINFO("NOISE",    2, BeaconMAVLinkParms, noise, 1),

    // @Param: RATE
    // @DisplayName: Beacon rate
    // @Description: Rate at which the range to each simulated MAVLink beacon is sent. The beacons are sent in turn, evenly spaced
    // @Units: Hz
    // @Range: 0.1 10
    // @User: Advanced
    AP_GROUPINFO("RATE",     3, BeaconMAVLinkParms, rate_hz, 2),

    // @Param: ALT_TYPE
    // @DisplayName: Beacon altitude type
    // @Description: Altitude frame of the simulated MAVLink beacon altitudes
    // @Values: 0:WGS84,1:MSL
    // @User: Advanced
    AP_GROUPINFO("ALT_TYPE", 4, BeaconMAVLinkParms, alt_type, RANGING_BEACON_ALT_TYPE_WGS84),

    AP_GROUPEND
};

uint16_t Beacon_MAVLink::reading_interval_ms() const
{
    const float rate_hz = _sitl->bcn_mavlink.rate_hz;
    if (!is_positive(rate_hz)) {
        return 1000;
    }
    // one beacon is sent per reading. Keep readings well apart: the EKF fuses at
    // most one range per fusion step and drops the others received in that step
    const uint16_t min_interval_ms = 25;
    return MAX(uint16_t(1000 / (rate_hz * num_beacons)), min_interval_ms);
}

// beacons arranged in a square around home (NED metres)
Vector3f Beacon_MAVLink::beacon_position(uint8_t i) const
{
    const float s = _sitl->bcn_mavlink.spread;
    switch (i) {
    case 0: return Vector3f{ s, -s, 0};  // NW
    case 1: return Vector3f{ s,  s, 0};  // NE
    case 2: return Vector3f{-s, -s, 0};  // SW
    case 3: return Vector3f{-s,  s, 0};  // SE
    }
    return Vector3f{};
}

void Beacon_MAVLink::send_data(const Vector3f &pos_ned)
{
    // send the beacons in turn, as a ranging radio measures one beacon at a time
    send_range(next_beacon, pos_ned);
    next_beacon = (next_beacon + 1) % num_beacons;
}

void Beacon_MAVLink::send_range(uint8_t i, const Vector3f &pos_ned)
{
    const Vector3f bcn_ned = beacon_position(i);
    const float noise_m = _sitl->bcn_mavlink.noise;
    const float range_m = MAX((pos_ned - bcn_ned).length() + Aircraft::rand_normal(0, noise_m), 0.1);

    Location bcn_loc = _sitl->state.home;
    bcn_loc.offset(bcn_ned.x, bcn_ned.y);
    float bcn_alt_m = bcn_loc.alt * 0.01 - bcn_ned.z;
    if (_sitl->bcn_mavlink.alt_type == RANGING_BEACON_ALT_TYPE_WGS84) {
        // home altitude is AMSL; the ellipsoid is the undulation below it
        bcn_alt_m -= _sitl->gps[0].undulation;
    }

    mavlink_message_t msg;
    mavlink_msg_ranging_beacon_pack_status(
        system_id,
        component_id,
        &mav_status,
        &msg,
        AP_HAL::micros64(),                 // time_usec
        0,                                  // target_system (broadcast)
        0,                                  // target_component (broadcast)
        i,                                  // beacon_id
        uint32_t(range_m * 1000),           // range (mm)
        bcn_loc.lat,                        // lat
        bcn_loc.lng,                        // lon
        bcn_alt_m,                          // alt (m)
        uint8_t(_sitl->bcn_mavlink.alt_type.get()),  // alt_type
        UINT32_MAX,                         // hacc_est (unknown)
        UINT32_MAX,                         // vacc_est (unknown)
        0,                                  // carrier_freq
        uint32_t(noise_m * 1000),           // range_accuracy (mm)
        sequence++,                         // sequence
        0                                   // status
    );

    uint8_t buf[MAVLINK_MAX_PACKET_LEN];
    const uint16_t buf_len = mavlink_msg_to_send_buffer(buf, &msg);
    write_to_autopilot((char*)buf, buf_len);
}

#endif  // AP_SIM_BEACON_MAVLINK_ENABLED
