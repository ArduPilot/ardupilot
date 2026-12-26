/*
  MAVLink Gimbal Protocol v2 backend class
 */
#pragma once

#include "AP_Mount_config.h"

#if HAL_MOUNT_MAVLINK_ENABLED

#include "AP_Mount_Backend.h"

#include <AP_Math/AP_Math.h>
#include <AP_Common/AP_Common.h>
#include <GCS_MAVLink/GCS_MAVLink.h>

class AP_Mount_MAVLink : public AP_Mount_Backend
{

public:
    // Constructor
    using AP_Mount_Backend::AP_Mount_Backend;

    uint8_t get_mavlink_device_id() const override
    {
        return _instance == 0 ? MAV_COMP_ID_GIMBAL : MAV_COMP_ID_GIMBAL2 + (_instance - 1);
    }

    // Preserve the native device identity and attitude frame in cached status.
    void send_gimbal_device_attitude_status(mavlink_channel_t chan) override;

    // update mount position
    void update() override;
    MAV_RESULT handle_command_do_gimbal_manager_configure(const mavlink_command_int_t &packet,
                                                          const mavlink_message_t &msg) override;

    // return true if healthy
    bool healthy() const override;

    // has_pan_control
    bool has_pan_control() const override { return yaw_range_valid(); }

    // handle GIMBAL_DEVICE_INFORMATION message
    void handle_gimbal_device_information(const mavlink_message_t &msg) override;

    // handle GIMBAL_DEVICE_ATTITUDE_STATUS message
    void handle_gimbal_device_attitude_status(const mavlink_message_t &msg) override;

protected:

    // MVAVLink can send either rates or angles, and can also be
    // directly commanded to move to a retracted state
    uint8_t natively_supported_mount_target_types() const override {

        uint8_t supported_target = (
            (1U<<unsigned(MountTargetType::ANGLE)) |
            (1U<<unsigned(MountTargetType::RATE)) |
            (1U<<unsigned(MountTargetType::RETRACTED))
        );

        // remove in ArduPilot-4.9; was a temporary hack until we got
        // GIMBAL_DEVICE_CAP_FLAGS_CAN_POINT_LOCATION_GLOBAL
        if ((strncmp(vendor_name, "AVTA", 4) == 0) && (strncmp(model_name, "CM41", 4) != 0)){
            supported_target |= (1U<<unsigned(MountTargetType::LOCATION));
        }

        if (has_capability(GIMBAL_DEVICE_CAP_FLAGS_CAN_POINT_LOCATION_GLOBAL)) {
            supported_target |= (1U<<unsigned(MountTargetType::LOCATION));
        }

        return supported_target;
    };

    // get attitude as a quaternion.  returns true on success
    bool get_attitude_quaternion(Quaternion& att_quat) override;

private:

    // returns true if the camera is reporting that it has the
    // capability indicated by flag
    bool has_capability(GIMBAL_DEVICE_CAP_FLAGS flag) const {
        return device_capapability_flags & flag;
    }

    // search for gimbal in GCS_MAVLink routing table
    void find_gimbal();

    // request GIMBAL_DEVICE_INFORMATION from gimbal (holds vendor and model name, max lean angles)
    void request_gimbal_device_information() const;

    // start sending ATTITUDE and AUTOPILOT_STATE_FOR_GIMBAL_DEVICE to gimbal
    // returns true on success, false on failure to start sending
    bool start_sending_attitude_to_gimbal();

    // send GIMBAL_DEVICE_SET_ATTITUDE to gimbal to command gimbal to retract (aka relax)
    void send_target_retracted() override;

    // send GIMBAL_DEVICE_SET_ATTITUDE to gimbal to control rate
    void send_target_rates(const MountRateTarget &rate_rads) override;

    // send GIMBAL_DEVICE_SET_ATTITUDE to gimbal to control attitude
    void send_target_angles(const MountAngleTarget &angle_rad) override;

    // Send MAV_CMD_DO_SET_ROI to gimbal to point at a location
    void send_target_location(const Location &roi_loc) override;

    void send_target_message(uint32_t msgid, const char *pkt, uint8_t len);

    // true if the gimbal itself holds the gimbal manager's primary control
    bool gimbal_has_control() const;

    // resume the mode and target from before the gimbal's lease
    void end_survey();

    struct {
        uint32_t last_renewal_ms;    // time the gimbal last renewed its control lease
        Mode previous_mode;
        MountTargetType previous_target;
        bool active;                // the gimbal was given control, until something else takes it
    } _survey_lease;

    // internal variables
    bool _got_device_info;          // true once gimbal has provided device info
    bool _initialised;              // true once the gimbal has provided a GIMBAL_DEVICE_INFORMATION
    uint32_t _last_devinfo_req_ms;  // system time that GIMBAL_DEVICE_INFORMATION was last requested (used to throttle requests)
    uint32_t _last_target_send_ms;  // system time the retained gimbal target was last refreshed
    uint32_t _last_target_msgid;
    union {
        mavlink_command_int_t location;
        mavlink_gimbal_device_set_attitude_t attitude;
    } _last_target;
    class GCS_MAVLINK *_link;       // link we have found gimbal on; nullptr if not seen yet
    uint32_t _sysid;                // sysid of gimbal
    uint8_t _compid;                // component id of gimbal
    mavlink_gimbal_device_attitude_status_t _gimbal_device_attitude_status;  // copy of most recently received gimbal status
    uint32_t _last_attitude_status_ms;  // system time last attitude status was received (used for health reporting)
    char vendor_name[MAVLINK_MSG_GIMBAL_DEVICE_INFORMATION_FIELD_VENDOR_NAME_LEN];  // vendor name
    char model_name[MAVLINK_MSG_GIMBAL_DEVICE_INFORMATION_FIELD_MODEL_NAME_LEN];  // model name
    uint32_t device_capapability_flags;  // from GIMBAL_DEVICE_INFORMATION
};
#endif // HAL_MOUNT_MAVLINK_ENABLED
