/*
  Implementation details for transfering waypoint information using
  the MISSION_ITEM protocol to and from a GCS.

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

#include "GCS_config.h"
#include <AP_Mission/AP_Mission_config.h>

#if HAL_GCS_ENABLED && AP_MISSION_ENABLED

#include "MissionItemProtocol_Waypoints.h"

#include <AP_Logger/AP_Logger.h>
#include <AP_Mission/AP_Mission.h>

#include "GCS.h"

MAV_MISSION_RESULT MissionItemProtocol_Waypoints::append_item(const mavlink_mission_item_int_t &mission_item_int)
{
    // sanity check for DO_JUMP command
    AP_Mission::Mission_Command cmd {};

    const MAV_MISSION_RESULT res = AP_Mission::mavlink_int_to_mission_cmd(mission_item_int, cmd);
    if (res != MAV_MISSION_ACCEPTED) {
        return res;
    }

    if (cmd.id == MAV_CMD_DO_JUMP) {
        if ((cmd.content.jump.target >= item_count() && cmd.content.jump.target > request_last) || cmd.content.jump.target == 0) {
            return MAV_MISSION_ERROR;
        }
    }

#if AP_MISSION_ATOMIC_UPLOAD
    if (!mission.stage_cmd(cmd)) {
#else
    if (!mission.add_cmd(cmd)) {
#endif
        return MAV_MISSION_ERROR;
    }
    return MAV_MISSION_ACCEPTED;
}

bool MissionItemProtocol_Waypoints::clear_all_items()
{
    return mission.clear();
}

MAV_MISSION_RESULT MissionItemProtocol_Waypoints::complete(const GCS_MAVLINK &_link)
{
#if AP_MISSION_ATOMIC_UPLOAD
    if (!mission.commit_upload()) {
        return MAV_MISSION_ERROR;
    }
#endif
#if AP_MISSION_ATOMIC_UPLOAD
    if (mission.install_running()) {
        return MAV_MISSION_ACCEPTED;
    }
#endif
    _link.send_text(MAV_SEVERITY_INFO, "Flight plan received");
#if HAL_LOGGING_ENABLED
    AP::logger().Write_EntireMission();
#endif
    return MAV_MISSION_ACCEPTED;
}

#if AP_MISSION_ATOMIC_UPLOAD
bool MissionItemProtocol_Waypoints::complete_pending() const
{
    return mission.install_running();
}

MAV_MISSION_RESULT MissionItemProtocol_Waypoints::complete_poll()
{
    switch (mission.install_update()) {
    case AP_Mission::InstallResult::RUNNING:
        return FINISHING;
    case AP_Mission::InstallResult::DONE:
        break;
    case AP_Mission::InstallResult::NONE:
    case AP_Mission::InstallResult::FAILED:
        mission.install_taken();
        return MAV_MISSION_ERROR;
    }
    mission.install_taken();
    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Flight plan received");
#if HAL_LOGGING_ENABLED
    AP::logger().Write_EntireMission();
#endif
    return MAV_MISSION_ACCEPTED;
}
#endif // AP_MISSION_ATOMIC_UPLOAD

MAV_MISSION_RESULT MissionItemProtocol_Waypoints::get_item(uint16_t seq, mavlink_mission_item_int_t &ret_packet)
{
    if (seq != 0 && // always allow HOME to be read
        seq >= mission.num_commands()) {
        return MAV_MISSION_INVALID_SEQUENCE;
    }

    AP_Mission::Mission_Command cmd;

    // retrieve mission from eeprom
    if (!mission.read_cmd_from_storage(seq, cmd)) {
        return MAV_MISSION_ERROR;
    }

    if (!AP_Mission::mission_cmd_to_mavlink_int(cmd, ret_packet)) {
        return MAV_MISSION_ERROR;
    }
    ret_packet.mission_type = MAV_MISSION_TYPE_MISSION;

    // set packet's current field to 1 if this is the command being executed
    if (cmd.id == (uint16_t)mission.get_current_nav_cmd().index) {
        ret_packet.current = 1;
    }

    return MAV_MISSION_ACCEPTED;
}

uint16_t MissionItemProtocol_Waypoints::item_count() const {
#if AP_MISSION_ATOMIC_UPLOAD
    if (receiving) {
        return mission.upload_count();
    }
#endif
    return mission.num_commands();
}

uint16_t MissionItemProtocol_Waypoints::max_items() const {
#if AP_MISSION_ATOMIC_UPLOAD
    return mission.upload_max();
#else
    return mission.num_commands_max();
#endif // AP_MISSION_ATOMIC_UPLOAD
}

MAV_MISSION_RESULT MissionItemProtocol_Waypoints::replace_item(const mavlink_mission_item_int_t &mission_item_int)
{
    AP_Mission::Mission_Command cmd {};

    const MAV_MISSION_RESULT res = AP_Mission::mavlink_int_to_mission_cmd(mission_item_int, cmd);
    if (res != MAV_MISSION_ACCEPTED) {
        return res;
    }

    // sanity check for DO_JUMP command
    if (cmd.id == MAV_CMD_DO_JUMP) {
        if ((cmd.content.jump.target >= item_count() && cmd.content.jump.target > request_last) || cmd.content.jump.target == 0) {
            return MAV_MISSION_ERROR;
        }
    }
#if AP_MISSION_ATOMIC_UPLOAD
    if (!mission.stage_cmd(cmd)) {
#else
    if (!mission.replace_cmd(cmd.index, cmd)) {
#endif
        return MAV_MISSION_ERROR;
    }
    return MAV_MISSION_ACCEPTED;
}

void MissionItemProtocol_Waypoints::timeout()
{
    link->send_text(MAV_SEVERITY_WARNING, "Mission upload timeout");
}

void MissionItemProtocol_Waypoints::truncate(const mavlink_mission_count_t &packet)
{
#if !AP_MISSION_ATOMIC_UPLOAD
    mission.truncate(packet.count);
#endif
}

#if AP_MISSION_ATOMIC_UPLOAD
MAV_MISSION_RESULT MissionItemProtocol_Waypoints::allocate_receive_resources(uint16_t count)
{
    return mission.begin_upload(count, false) ? MAV_MISSION_ACCEPTED : MAV_MISSION_NO_SPACE;
}

MAV_MISSION_RESULT MissionItemProtocol_Waypoints::allocate_update_resources()
{
    return mission.begin_upload(mission.num_commands(), true) ? MAV_MISSION_ACCEPTED : MAV_MISSION_NO_SPACE;
}

void MissionItemProtocol_Waypoints::free_upload_resources()
{
    mission.cancel_upload();
}
#endif

#endif  // HAL_GCS_ENABLED && AP_MISSION_ENABLED
