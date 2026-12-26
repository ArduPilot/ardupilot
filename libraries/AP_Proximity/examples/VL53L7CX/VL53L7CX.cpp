// SPDX-License-Identifier: GPL-3.0-or-later
#include <AP_HAL/AP_HAL.h>
#include <AP_Proximity/AP_Proximity.h>
#include <AP_Proximity/AP_Proximity_VL53L7CX.h>
#include <GCS_MAVLink/GCS_Dummy.h>
#include <AP_SerialManager/AP_SerialManager.h>
#include <stdlib.h>

const AP_HAL::HAL& hal = AP_HAL::get_HAL();
GCS_Dummy gcs_dummy;

#if HAL_PROXIMITY_ENABLED && AP_PROXIMITY_VL53L7CX_ENABLED
class ProximityTest : public AP_Proximity {
public:
    void start() {
        params[0].type.set(int8_t(Type::VL53L7CX));
        init();
    }
};
static ProximityTest proximity;
static AP_SerialManager serial_manager;
static GCS_MAVLINK *link0;
static uint32_t distance_period_ms = 100;

// Read-only bench endpoint. Do not dispatch vehicle commands to an example
// without a vehicle, mission manager, arming library or flight parameters.
static void service_gcs()
{
    const auto chan = link0->get_chan();
    mavlink_message_t msg;
    mavlink_status_t status;
    uint8_t c;
    for (unsigned n = 0; n < 512 && link0->get_uart()->read(c); n++) {
        if (mavlink_frame_char_buffer(link0->channel_buffer(), link0->channel_status(), c, &msg, &status) != MAVLINK_FRAMING_OK) {
            continue;
        }
        if (msg.msgid == MAVLINK_MSG_ID_PARAM_REQUEST_LIST || msg.msgid == MAVLINK_MSG_ID_PARAM_REQUEST_READ) {
            mavlink_param_request_read_t req{};
            if (msg.msgid == MAVLINK_MSG_ID_PARAM_REQUEST_READ) {
                mavlink_msg_param_request_read_decode(&msg, &req);
                if (req.param_index != 0 && (req.param_index != -1 || strncmp(req.param_id, "PRX1_TYPE", sizeof(req.param_id)) != 0)) {
                    continue;
                }
            } else {
                mavlink_param_request_list_t list;
                mavlink_msg_param_request_list_decode(&msg, &list);
                req.target_system = list.target_system;
                req.target_component = list.target_component;
            }
            if ((!req.target_system || req.target_system == mavlink_system.sysid) &&
                (!req.target_component || req.target_component == mavlink_system.compid)) {
                const char name[16] = "PRX1_TYPE";
                mavlink_msg_param_value_send(chan, name, float(proximity.get_type(0)), MAV_PARAM_TYPE_INT8, 1, 0);
            }
            continue;
        }
        if (msg.msgid != MAVLINK_MSG_ID_COMMAND_LONG && msg.msgid != MAVLINK_MSG_ID_COMMAND_INT) {
            continue;
        }
        mavlink_command_long_t cmd{};
        if (msg.msgid == MAVLINK_MSG_ID_COMMAND_LONG) {
            mavlink_msg_command_long_decode(&msg, &cmd);
        } else {
            mavlink_command_int_t packet;
            mavlink_msg_command_int_decode(&msg, &packet);
            cmd.command = packet.command;
            cmd.target_system = packet.target_system;
            cmd.target_component = packet.target_component;
            cmd.param1 = packet.param1;
            cmd.param2 = packet.param2;
        }
        if ((cmd.target_system && cmd.target_system != mavlink_system.sysid) ||
            (cmd.target_component && cmd.target_component != mavlink_system.compid)) {
            continue;
        }
        MAV_RESULT result = MAV_RESULT_UNSUPPORTED;
        const bool version = cmd.command == MAV_CMD_REQUEST_AUTOPILOT_CAPABILITIES ||
            (cmd.command == MAV_CMD_REQUEST_MESSAGE && is_equal(cmd.param1, float(MAVLINK_MSG_ID_AUTOPILOT_VERSION)));
        if (version) {
            result = MAV_RESULT_ACCEPTED;
        } else if (cmd.command == MAV_CMD_SET_MESSAGE_INTERVAL && is_equal(cmd.param1, float(MAVLINK_MSG_ID_DISTANCE_SENSOR))) {
            if (is_equal(cmd.param2, -1.0f)) {
                distance_period_ms = 0;
                result = MAV_RESULT_ACCEPTED;
            } else if (is_zero(cmd.param2) || (cmd.param2 >= 100000 && cmd.param2 <= 60000000)) {
                distance_period_ms = is_zero(cmd.param2) ? 100 : uint32_t(cmd.param2 / 1000);
                result = MAV_RESULT_ACCEPTED;
            } else {
                result = MAV_RESULT_DENIED;
            }
        }
        mavlink_msg_command_ack_send(chan, cmd.command, result, 0, 0, msg.sysid, msg.compid);
        if (version) {
            link0->send_autopilot_version();
        }
    }
}
#endif

void setup();
void loop();
void setup()
{
#if HAL_PROXIMITY_ENABLED && AP_PROXIMITY_VL53L7CX_ENABLED
    if (getenv("VL53L7CX_MAVLINK") != nullptr) {
        gcs().init();
        gcs().setup_console();
        link0 = gcs().chan(0);
        if (link0 == nullptr) {
            AP_HAL::panic("No MAVLink console");
        }
    } else {
        hal.console->printf("VL53L7CX: starting 8x8 ranging on I2C bus %u\n", unsigned(AP_PROXIMITY_VL53L7CX_BUS));
    }
    proximity.start();
#else
    hal.console->printf("Enable AP_PROXIMITY_VL53L7CX_ENABLED first\n");
#endif
}

void loop()
{
    hal.scheduler->delay(20);
#if HAL_PROXIMITY_ENABLED && AP_PROXIMITY_VL53L7CX_ENABLED
    proximity.update();
    static uint32_t last_ms;
    if (link0 != nullptr) {
        // Advertise a disarmed bench system for QGC discovery, not a flight vehicle.
        static uint32_t heartbeat_ms;
        if (AP_HAL::millis() - heartbeat_ms >= 1000) {
            heartbeat_ms = AP_HAL::millis();
            mavlink_msg_heartbeat_send(link0->get_chan(), MAV_TYPE_GENERIC,
                                       MAV_AUTOPILOT_ARDUPILOTMEGA, 0, 0,
                                       proximity.get_status() == AP_Proximity::Status::Good ?
                                       MAV_STATE_STANDBY : MAV_STATE_CALIBRATING);
        }
        service_gcs();
        if (distance_period_ms && AP_HAL::millis() - last_ms >= distance_period_ms) {
            last_ms = AP_HAL::millis();
            link0->send_proximity();
            const auto *sensor = static_cast<AP_Proximity_VL53L7CX *>(proximity.get_backend(0));
            if (sensor && proximity.get_status() == AP_Proximity::Status::Good) {
                const char name[10] = "PRX_FRAME";
                mavlink_msg_named_value_int_send(link0->get_chan(), last_ms, name, sensor->last_frame_ms());
            }
        }
        return;
    }
    if (AP_HAL::millis() - last_ms < 500) {
        return;
    }
    last_ms = AP_HAL::millis();
    hal.console->printf("%lu ms: %s\n", (unsigned long)last_ms,
        proximity.get_status() == AP_Proximity::Status::Good ? "Good" : "No data");
    for (uint8_t i = 0; i < proximity.get_obstacle_count(); i++) {
        float yaw, pitch, distance;
        if (proximity.get_obstacle_info(i, yaw, pitch, distance)) {
            hal.console->printf("  yaw %.1f pitch %.1f distance %.3f m\n", yaw, pitch, distance);
        }
    }
#endif
}
AP_HAL_MAIN();
