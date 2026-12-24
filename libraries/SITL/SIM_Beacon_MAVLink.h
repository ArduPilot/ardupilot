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
  Driver: AP_Beacon/AP_Beacon_MAVLink.cpp

  Four beacons are placed SIM_BCN_SPREAD metres north/south and east/west of home,
  at home altitude.

  Use:
./Tools/autotest/sim_vehicle.py -v ArduPlane -A "--serial5=sim:beacon_mavlink" --map --console
param set SERIAL5_PROTOCOL 2   # MAVLink2
param set BCN_TYPE 4           # MAVLink
param set AHRS_EKF_TYPE 3
param set EK3_SRC1_POSXY 4     # beacon
reboot
*/

#pragma once

#include "SIM_SerialBeacon.h"

#if AP_SIM_BEACON_MAVLINK_ENABLED

#include <GCS_MAVLink/GCS_MAVLink.h>

namespace SITL {

class Beacon_MAVLink : public SerialBeacon
{
public:
    using SerialBeacon::SerialBeacon;

protected:
    void send_data(const Vector3f &pos_ned) override;
    uint16_t reading_interval_ms() const override;

private:
    static constexpr uint8_t num_beacons = 4;
    static constexpr uint8_t system_id = 200;
    static constexpr uint8_t component_id = 200;

    // position of beacon i, in NED metres relative to home
    Vector3f beacon_position(uint8_t i) const;

    void send_range(uint8_t i, const Vector3f &pos_ned);

    mavlink_status_t mav_status;
    uint8_t sequence;
    uint8_t next_beacon;
};

}  // namespace SITL

#endif  // AP_SIM_BEACON_MAVLINK_ENABLED
