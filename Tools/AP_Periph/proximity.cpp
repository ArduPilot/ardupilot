#include "AP_Periph.h"

#if AP_PERIPH_PROXIMITY_ENABLED

/*
  proximity support
 */

#include <dronecan_msgs.h>

void AP_Periph_FW::can_proximity_update()
{
    if (proximity.get_type(0) == AP_Proximity::Type::None) {
        return;
    }

    uint32_t now = AP_HAL::millis();
    static uint32_t last_update_ms;
    if (g.proximity_max_rate > 0 &&
        now - last_update_ms < 1000U/g.proximity_max_rate) {
        // limit to max rate
        return;
    }
    last_update_ms = now;
    proximity.update();
    AP_Proximity::Status status = proximity.get_status();
    if (status <= AP_Proximity::Status::NoData) {
        // don't send any data
        return;
    }

    // only a Good status gets this far
    ardupilot_equipment_proximity_sensor_Proximity pkt {};
    pkt.sensor_id = proximity.get_address(0);
    pkt.reading_type = ARDUPILOT_EQUIPMENT_PROXIMITY_SENSOR_PROXIMITY_READING_TYPE_GOOD;

    auto send = [this](ardupilot_equipment_proximity_sensor_Proximity &msg) {
        uint8_t buffer[ARDUPILOT_EQUIPMENT_PROXIMITY_SENSOR_PROXIMITY_MAX_SIZE];
        const uint16_t total_size = ardupilot_equipment_proximity_sensor_Proximity_encode(&msg, buffer, !canfdout());
        canard_broadcast(ARDUPILOT_EQUIPMENT_PROXIMITY_SENSOR_PROXIMITY_SIGNATURE,
                         ARDUPILOT_EQUIPMENT_PROXIMITY_SENSOR_PROXIMITY_ID,
                         CANARD_TRANSFER_PRIORITY_LOW,
                         &buffer[0],
                         total_size);
    };

    bool sent = false;
    const uint8_t obstacle_count = proximity.get_obstacle_count();
    for (uint8_t i=0; i<obstacle_count; i++) {
        if (!proximity.get_obstacle_info(i, pkt.yaw, pkt.pitch, pkt.distance)) {
            // not a valid obstacle
            continue;
        }
        send(pkt);
        sent = true;
    }

    if (!sent) {
        // the sensor is working but has nothing in range.  Still send
        // a reading, with zero distance, so the autopilot knows the
        // sensor is there; otherwise it reports "No Data" (or "Not
        // Connected") and fails pre-arm.  Zero distances are not
        // treated as obstacles.
        pkt.yaw = 0;
        pkt.pitch = 0;
        pkt.distance = 0;
        send(pkt);
    }
}

#endif // AP_PERIPH_PROXIMITY_ENABLED
