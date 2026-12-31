#pragma once

#include <GCS_MAVLink/GCS_config.h>

#if HAL_GCS_ENABLED

#ifndef MAV_SYSTEM_ID
#define MAV_SYSTEM_ID 4
#endif

#include <GCS_MAVLink/GCS.h>

class GCS_MAVLINK_GenericVehicle : public GCS_MAVLINK
{

public:

    using GCS_MAVLINK::GCS_MAVLINK;

protected:

    void send_nav_controller_output() const override {}
    void send_pid_tuning() override {}

    bool try_send_message(enum ap_message id) override {
        if (id == MSG_WIND) {
            // in the default streams, but left to each vehicle to send
            return true;
        }
        return GCS_MAVLINK::try_send_message(id);
    }

    // no modes to report
    uint8_t send_available_mode(uint8_t index) const override { return 0; }

private:

    uint8_t base_mode() const override { return MAV_MODE_FLAG_CUSTOM_MODE_ENABLED; }
    MAV_STATE vehicle_system_status() const override { return MAV_STATE_ACTIVE; }

};

#endif  // HAL_GCS_ENABLED
