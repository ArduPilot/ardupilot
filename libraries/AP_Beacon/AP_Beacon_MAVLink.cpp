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

#include "AP_Beacon_config.h"

#if AP_BEACON_MAVLINK_ENABLED

#include "AP_Beacon_MAVLink.h"

#include <AP_AHRS/AP_AHRS.h>
#include <AP_Common/Location.h>
#include <AP_GPS/AP_GPS.h>
#include <AP_HAL/AP_HAL.h>
#include <GCS_MAVLink/GCS.h>

bool AP_Beacon_MAVLink::healthy()
{
    return (AP_HAL::millis() - last_update_ms) < 1000;
}

// handle mavlink message
void AP_Beacon_MAVLink::handle_msg(const mavlink_message_t &msg)
{
    if (msg.msgid != MAVLINK_MSG_ID_RANGING_BEACON) {
        return;
    }

    mavlink_ranging_beacon_t bcn_range;
    mavlink_msg_ranging_beacon_decode(&msg, &bcn_range);

    if (!handle_range_msg(bcn_range)) {
        return;
    }

    last_update_ms = AP_HAL::millis();
}

// convert the beacon altitude to the canonical altitude frame used by the EKF origin
float AP_Beacon_MAVLink::beacon_alt_m(const mavlink_ranging_beacon_t &bcn_range) const
{
    float alt_m = bcn_range.alt;
#if AP_GPS_ENABLED
    // the canonical altitude is AMSL unless the GPS is set to report ellipsoid height.
    // Without a known undulation the altitude is used as reported, as the GPS does.
    const bool beacon_alt_ellipsoid = bcn_range.alt_type == RANGING_BEACON_ALT_TYPE_WGS84;
    const AP_GPS &gps = AP::gps();
    float undulation_m;
    if (beacon_alt_ellipsoid != gps.height_is_ellipsoid() && gps.get_undulation(undulation_m)) {
        // undulation is the height of AMSL above the ellipsoid
        alt_m += beacon_alt_ellipsoid ? undulation_m : -undulation_m;
    }
#endif
    return alt_m;
}

bool AP_Beacon_MAVLink::handle_range_msg(const mavlink_ranging_beacon_t &bcn_range)
{
    if (bcn_range.beacon_id >= AP_BEACON_MAX_BEACONS) {
        return false;
    }

    if (bcn_range.range == UINT32_MAX ||
        bcn_range.lat == INT32_MAX ||
        bcn_range.lon == INT32_MAX ||
        isnan(bcn_range.alt)) {
        return false;
    }

    // beacon positions are relative to the beacon origin; without one use the
    // AHRS origin for this boot
    Location origin;
    if (!_frontend.get_origin(origin)) {
        Location ahrs_origin;
        if (!AP::ahrs().get_origin(ahrs_origin)) {
            return false;
        }
        set_beacon_origin(ahrs_origin);
        if (!_frontend.get_origin(origin)) {
            return false;
        }
    }

    const Location beacon_loc {
        bcn_range.lat,
        bcn_range.lon,
        int32_t(beacon_alt_m(bcn_range) * 100),
        Location::AltFrame::ABSOLUTE
    };

    const float range_m = bcn_range.range * 0.001f;
    const float range_accuracy_m = (bcn_range.range_accuracy == UINT32_MAX) ? 0.0f : bcn_range.range_accuracy * 0.001f;

    set_beacon_position(bcn_range.beacon_id, origin.get_distance_NED(beacon_loc));
    set_beacon_distance(bcn_range.beacon_id, range_m, range_accuracy_m);

    return true;
}

#endif // AP_BEACON_MAVLINK_ENABLED
