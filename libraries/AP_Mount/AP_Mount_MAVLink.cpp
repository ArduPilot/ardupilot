#include "AP_Mount_config.h"

#if HAL_MOUNT_MAVLINK_ENABLED

#include "AP_Mount_MAVLink.h"

#include <AP_AHRS/AP_AHRS.h>
#include <AP_HAL/AP_HAL.h>
#include <AP_Scheduler/AP_Scheduler_config.h>
#include <GCS_MAVLink/GCS.h>

extern const AP_HAL::HAL& hal;

#define AP_MOUNT_MAVLINK_SEARCH_MS  60000    // search for gimbal for 1 minute after startup
#define AP_MOUNT_MAVLINK_LEASE_MS   3000     // gimbal control lease without renewal

// update mount position
void AP_Mount_MAVLink::update()
{
    AP_Mount_Backend::update();

    // exit immediately if not initialised
    if (!_initialised) {
        find_gimbal();
        return;
    }

    if (mnt_target.target_type == MountTargetType::SURVEY &&
        (!gimbal_has_control() || get_mode() != Mode::MAVLINK_TARGETING ||
         AP_HAL::millis() - _survey_lease.last_renewal_ms > AP_MOUNT_MAVLINK_LEASE_MS)) {
        // lease expired, another controller took over, or the mode changed
        end_survey();
    }

    update_mnt_target();

    // RC input, a GCS target or a mode change ends the gimbal's lease
    if (_survey_lease.active && mnt_target.target_type != MountTargetType::SURVEY) {
        _survey_lease.active = false;
        if (gimbal_has_control()) {
            mavlink_control_id = {};
            GCS_SEND_MESSAGE(MSG_GIMBAL_MANAGER_STATUS);
        }
        _last_target_msgid = 0;
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Mount%u: gimbal control ended", _instance + 1);
    }

    if (_params.target_rate_hz.get() <= 0) {
        _last_target_msgid = 0;
        return;
    }
    send_target_to_gimbal();
}

// resume the mode and target from before the gimbal's lease
void AP_Mount_MAVLink::end_survey()
{
    if (get_mode() == Mode::MAVLINK_TARGETING) {
        Mode mode = _survey_lease.previous_mode;
        if ((mode == Mode::GPS_POINT || mode == Mode::WPNEXT_OFFSET) && roi_cleared) {
            // the ROI was cleared during the lease
            mode = _params.default_mode;
        }
        set_mode(mode);
    }
    mnt_target.target_type = _survey_lease.previous_target;
    if (mnt_target.target_type == MountTargetType::RATE) {
        // don't resume a rate the GCS gave before the lease
        mnt_target.rate_rads.roll = 0;
        mnt_target.rate_rads.pitch = 0;
        mnt_target.rate_rads.yaw = 0;
    }
}

// return true if the gimbal itself holds the gimbal manager's primary control
bool AP_Mount_MAVLink::gimbal_has_control() const
{
    return mavlink_control_id.sysid == _sysid && mavlink_control_id.compid == _compid;
}

// handle gimbal manager configuration and the gimbal's control lease
MAV_RESULT AP_Mount_MAVLink::handle_command_do_gimbal_manager_configure(
    const mavlink_command_int_t &packet, const mavlink_message_t &msg)
{
    const bool from_gimbal = msg.sysid == _sysid && msg.compid == _compid;
    if (from_gimbal) {
        if (!_initialised) {
            return MAV_RESULT_TEMPORARILY_REJECTED;
        }
        const bool leased = mnt_target.target_type == MountTargetType::SURVEY;
        if (is_equal(packet.param1, -1.0f) && (!leased || !gimbal_has_control())) {
            // renewing a lease the gimbal no longer holds
            return MAV_RESULT_DENIED;
        }
        if (is_equal(packet.param1, -2.0f) && !leased &&
            get_mode() == Mode::RETRACT) {
            // a retracted mount stays retracted
            return MAV_RESULT_TEMPORARILY_REJECTED;
        }
    }
    const MAV_RESULT result = AP_Mount_Backend::handle_command_do_gimbal_manager_configure(packet, msg);
    if (result != MAV_RESULT_ACCEPTED) {
        return result;
    }
    if (from_gimbal && (is_equal(packet.param1, -2.0f) || is_equal(packet.param1, -1.0f)) &&
        gimbal_has_control()) {
        if (mnt_target.target_type != MountTargetType::SURVEY) {
            // the gimbal points itself until the lease ends, then the
            // previous mode and target resume
            _survey_lease.previous_mode = get_mode();
            _survey_lease.previous_target = mnt_target.target_type;
            roi_cleared = false;
            reset_rc_input_baseline();
            set_mode(Mode::MAVLINK_TARGETING);
            mnt_target.target_type = MountTargetType::SURVEY;
            _survey_lease.active = true;
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Mount%u: gimbal in control", _instance + 1);
        }
        _survey_lease.last_renewal_ms = AP_HAL::millis();
        // Renewal is also confirmation, even when the owner did not change.
        GCS_SEND_MESSAGE(MSG_GIMBAL_MANAGER_STATUS);
    }
    return result;
}

// Compare the final command so frame, mode and converted location changes
// are sent immediately, while an unchanged target is refreshed periodically.
void AP_Mount_MAVLink::send_target_message(uint32_t msgid, const char *pkt, uint8_t len)
{
    const int8_t target_rate_hz = _params.target_rate_hz.get();
    const uint32_t target_interval_ms =
        1000U / constrain_int16(target_rate_hz, 1, 50);
    const uint32_t now_ms = AP_HAL::millis();
    if (_last_target_msgid == msgid &&
        memcmp(&_last_target, pkt, len) == 0 &&
        now_ms - _last_target_send_ms < target_interval_ms) {
        return;
    }
    if (!_link->check_payload_size(len)) {
        return;
    }
    _link->send_message_target(msgid, pkt, _sysid);
    memcpy(&_last_target, pkt, len);
    _last_target_msgid = msgid;
    _last_target_send_ms = now_ms;
}

// return true if healthy
bool AP_Mount_MAVLink::healthy() const
{
    // unhealthy until gimbal has been found and replied with device info
    if (_link == nullptr || !_got_device_info) {
        return false;
    }

    // unhealthy if attitude information NOT received within the last second
    if (AP_HAL::millis() - _last_attitude_status_ms > 1000) {
        return false;
    }

    // check failure flags
    uint32_t critical_failure_flags = GIMBAL_DEVICE_ERROR_FLAGS_ENCODER_ERROR |
                                      GIMBAL_DEVICE_ERROR_FLAGS_POWER_ERROR |
                                      GIMBAL_DEVICE_ERROR_FLAGS_MOTOR_ERROR |
                                      GIMBAL_DEVICE_ERROR_FLAGS_SOFTWARE_ERROR |
                                      GIMBAL_DEVICE_ERROR_FLAGS_COMMS_ERROR;

    if ((_gimbal_device_attitude_status.failure_flags & critical_failure_flags) > 0) {
        return false;
    }

    // if we get this far return mount is healthy
    return true;
}

// get attitude as a quaternion.  returns true on success
bool AP_Mount_MAVLink::get_attitude_quaternion(Quaternion& att_quat)
{
    att_quat = _gimbal_device_attitude_status.q;

    // AP_Mount's backend contract requires roll/pitch in earth frame and yaw
    // in vehicle frame.  Prefer the explicit yaw-frame flags used by modern
    // gimbals, falling back to YAW_LOCK only for legacy implementations.
    const uint16_t flags = _gimbal_device_attitude_status.flags;
    const bool yaw_frame_explicit =
        (flags & (GIMBAL_DEVICE_FLAGS_YAW_IN_VEHICLE_FRAME |
                  GIMBAL_DEVICE_FLAGS_YAW_IN_EARTH_FRAME)) != 0;
    const bool yaw_is_earth_frame =
        (flags & GIMBAL_DEVICE_FLAGS_YAW_IN_EARTH_FRAME) != 0 ||
        (!yaw_frame_explicit &&
         (flags & GIMBAL_DEVICE_FLAGS_YAW_LOCK) != 0);
    if (yaw_is_earth_frame) {
        float roll_rad;
        float pitch_rad;
        float yaw_ef_rad;
        att_quat.to_euler(roll_rad, pitch_rad, yaw_ef_rad);
        att_quat.from_euler(roll_rad, pitch_rad,
                            wrap_PI(yaw_ef_rad - AP::ahrs().get_yaw_rad()));
    }
    return true;
}

void AP_Mount_MAVLink::send_gimbal_device_attitude_status(mavlink_channel_t chan)
{
    auto *out_link = gcs().chan(chan);
    if (_link == nullptr || out_link == nullptr || _last_attitude_status_ms == 0 ||
        AP_HAL::millis() - _last_attitude_status_ms > 1000) {
        return;
    }
    WITH_SEMAPHORE(comm_chan_lock(chan));
    if (out_link->sending_mavlink1() || !HAVE_PAYLOAD_SPACE(chan, GIMBAL_DEVICE_ATTITUDE_STATUS)) {
        return;
    }
    mavlink_gimbal_device_attitude_status_t status = _gimbal_device_attitude_status;
    status.target_system = 0;
    status.target_component = 0;
    status.gimbal_device_id = 0;
    mavlink_message_t msg;
    mavlink_msg_gimbal_device_attitude_status_encode_chan(_sysid, _compid, chan, &msg, &status);
    _mavlink_resend_uart(chan, &msg);
}

// search for gimbal in GCS_MAVLink routing table
void AP_Mount_MAVLink::find_gimbal()
{
    // do not look for gimbal for first 10 seconds so user may see banner
    uint32_t now_ms = AP_HAL::millis();
    if (now_ms < 10000) {
        return;
    }

    // search for gimbal for 60 seconds or until armed
    if ((now_ms > AP_MOUNT_MAVLINK_SEARCH_MS) && hal.util->get_soft_armed()) {
        return;
    }

    // search for a mavlink enabled gimbal
    if (_link == nullptr) {
        // we expect that instance 0 has compid = MAV_COMP_ID_GIMBAL, instance 1 has compid = MAV_COMP_ID_GIMBAL2, etc
        const uint8_t compid = get_mavlink_device_id();
        _link = GCS_MAVLINK::find_by_mavtype_and_compid(MAV_TYPE_GIMBAL, compid, _sysid);
        if (_link == nullptr) {
            // have not yet found a gimbal so return
            return;
        }

        _compid = compid;
    }

    // request GIMBAL_DEVICE_INFORMATION
    if (!_got_device_info) {
        if (now_ms - _last_devinfo_req_ms > 1000) {
            _last_devinfo_req_ms = now_ms;
            request_gimbal_device_information();
        }
        return;
    }

    // start sending autopilot attitude to gimbal
    if (start_sending_attitude_to_gimbal()) {
        _initialised = true;
    }
}

// handle GIMBAL_DEVICE_INFORMATION message
void AP_Mount_MAVLink::handle_gimbal_device_information(const mavlink_message_t &msg)
{
    // exit immediately if this is not our message
    if (msg.sysid != _sysid || msg.compid != _compid) {
        return;
    }

    mavlink_gimbal_device_information_t info;
    mavlink_msg_gimbal_device_information_decode(&msg, &info);

    // set parameter defaults from gimbal information
    if (!isnan(info.roll_min) && !isnan(info.roll_max)) {
        _params.roll_angle_min.set_default(degrees(info.roll_min));
        _params.roll_angle_max.set_default(degrees(info.roll_max));
    }
    if (!isnan(info.pitch_min) && !isnan(info.pitch_max)) {
        _params.pitch_angle_min.set_default(degrees(info.pitch_min));
        _params.pitch_angle_max.set_default(degrees(info.pitch_max));
    }
    if (!isnan(info.yaw_min) && !isnan(info.yaw_max)) {
        _params.yaw_angle_min.set_default(degrees(info.yaw_min));
        _params.yaw_angle_max.set_default(degrees(info.yaw_max));
    }

    const uint8_t fw_ver_major = info.firmware_version & 0x000000FF;
    const uint8_t fw_ver_minor = (info.firmware_version & 0x0000FF00) >> 8;
    const uint8_t fw_ver_revision = (info.firmware_version & 0x00FF0000) >> 16;
    const uint8_t fw_ver_build = (info.firmware_version & 0xFF000000) >> 24;

    strncpy(vendor_name, info.vendor_name, ARRAY_SIZE(vendor_name));
    strncpy(model_name, info.model_name, ARRAY_SIZE(model_name));

    // prefer the 32-bit extension, fall back to the 16-bit field:
    device_capapability_flags = (info.cap_flags2 != 0) ? info.cap_flags2 : info.cap_flags;

    // display gimbal info to user
    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Mount: %s %s fw:%u.%u.%u.%u",
            info.vendor_name,
            info.model_name,
            (unsigned)fw_ver_major,
            (unsigned)fw_ver_minor,
            (unsigned)fw_ver_revision,
            (unsigned)fw_ver_build);

    _got_device_info = true;
}

// handle GIMBAL_DEVICE_ATTITUDE_STATUS message
void AP_Mount_MAVLink::handle_gimbal_device_attitude_status(const mavlink_message_t &msg)
{
    // exit immediately if this is not our message
    if (msg.sysid != _sysid || msg.compid != _compid) {
        return;
    }

    // take copy of message so it can be forwarded onto GCS later
    mavlink_msg_gimbal_device_attitude_status_decode(&msg, &_gimbal_device_attitude_status);
    _last_attitude_status_ms = AP_HAL::millis();
}

// request GIMBAL_DEVICE_INFORMATION message
void AP_Mount_MAVLink::request_gimbal_device_information() const
{
    if (_link == nullptr) {
        return;
    }

    const mavlink_command_long_t pkt {
        MAVLINK_MSG_ID_GIMBAL_DEVICE_INFORMATION,  // param1
        0,  // param2
        0,  // param3
        0,  // param4
        0,  // param5
        0,  // param6
        0,  // param7
        MAV_CMD_REQUEST_MESSAGE,
        mavlink_msg_target_field(_sysid),
        _compid,
        0  // confirmation
    };

    _link->send_message_target(MAVLINK_MSG_ID_COMMAND_LONG, (const char*)&pkt, _sysid);
}

// start sending ATTITUDE and AUTOPILOT_STATE_FOR_GIMBAL_DEVICE to gimbal
bool AP_Mount_MAVLink::start_sending_attitude_to_gimbal()
{
    // better safe than sorry:
    if (_link == nullptr) {
        return false;
    }
    // Only one camera/gimbal unit per _link is supported; additional units
    // must use separate links because message intervals are link-wide.
    // Set the default AUTOPILOT_STATE_FOR_GIMBAL_DEVICE rate.  The receiver
    // can subsequently override this with MAV_CMD_SET_MESSAGE_INTERVAL.
    const int8_t requested_rate_hz = _params.attitude_rate_hz.get();
    int32_t attitude_interval_us = -1;
    if (requested_rate_hz > 0) {
        // Plane's default 50Hz loop cannot send at the default 50Hz
        // mount rate. Clamp the initial request so discovery can finish.
        uint16_t interval_ms = (1000U + requested_rate_hz - 1U) / requested_rate_hz;
#if AP_SCHEDULER_ENABLED
        interval_ms = _link->cap_message_interval(interval_ms);
#endif
        attitude_interval_us = interval_ms * 1000;
    }
    const MAV_RESULT res = _link->set_message_interval(
        MAVLINK_MSG_ID_AUTOPILOT_STATE_FOR_GIMBAL_DEVICE,
        attitude_interval_us);

    // return true on success
    return (res == MAV_RESULT_ACCEPTED);
}

// send GIMBAL_DEVICE_SET_ATTITUDE to gimbal to command gimbal to retract (aka relax)
void AP_Mount_MAVLink::send_target_retracted()
{
    // update the target angles.  These may be absolutely bogus, of
    // course, but may be useful in logs to see what the gimbal was
    // doing.  This is also preserving existing behaviour in a change...
    mnt_target.angle_rad.set(Vector3f{0,0,0}, false);

    const mavlink_gimbal_device_set_attitude_t pkt {
        {NAN, NAN, NAN, NAN},  // attitude
        0,   // angular velocity x
        0,  // angular velocity y
        0,    // angular velocity z
        GIMBAL_DEVICE_FLAGS_RETRACT,  // flags
        mavlink_msg_target_field(_sysid),
        _compid
    };

    send_target_message(MAVLINK_MSG_ID_GIMBAL_DEVICE_SET_ATTITUDE, (const char*)&pkt,
                        MAVLINK_MSG_ID_GIMBAL_DEVICE_SET_ATTITUDE_LEN);
}

// send GIMBAL_DEVICE_SET_ATTITUDE to gimbal to control rate
void AP_Mount_MAVLink::send_target_rates(const MountRateTarget &rate_rads)
{
    const float roll_rads = rate_rads.roll;
    const float pitch_rads = rate_rads.pitch;
    const float yaw_rads = rate_rads.yaw;
    const bool earth_frame = rate_rads.yaw_is_ef;

    // prepare flags
    const uint16_t flags = earth_frame ? (GIMBAL_DEVICE_FLAGS_ROLL_LOCK | GIMBAL_DEVICE_FLAGS_PITCH_LOCK | GIMBAL_DEVICE_FLAGS_YAW_LOCK) : 0;

    const mavlink_gimbal_device_set_attitude_t pkt {
        {NAN, NAN, NAN, NAN},  // attitude
        roll_rads,   // angular velocity x
        pitch_rads,  // angular velocity y
        yaw_rads,    // angular velocity z
        flags,
        mavlink_msg_target_field(_sysid),
        _compid
    };

    send_target_message(MAVLINK_MSG_ID_GIMBAL_DEVICE_SET_ATTITUDE, (const char*)&pkt,
                        MAVLINK_MSG_ID_GIMBAL_DEVICE_SET_ATTITUDE_LEN);
}

// send GIMBAL_DEVICE_SET_ATTITUDE to gimbal to control attitude
void AP_Mount_MAVLink::send_target_angles(const MountAngleTarget &angle_rad)
{
    const float roll_rad = angle_rad.roll;
    const float pitch_rad = angle_rad.pitch;
    const float yaw_rad = angle_rad.yaw;
    const bool earth_frame = angle_rad.yaw_is_ef;

    // exit immediately if not initialised
    if (!_initialised) {
        return;
    }

    // prepare flags
    const uint16_t flags = earth_frame ? (GIMBAL_DEVICE_FLAGS_ROLL_LOCK | GIMBAL_DEVICE_FLAGS_PITCH_LOCK | GIMBAL_DEVICE_FLAGS_YAW_LOCK) : 0;

    // convert euler angles to quaternion
    Quaternion q;
    q.from_euler(roll_rad, pitch_rad, yaw_rad);

    const mavlink_gimbal_device_set_attitude_t pkt {
        {q.q1, q.q2, q.q3, q.q4},
        NAN,  // angular velocity x
        NAN,  // angular velocity y
        NAN,  // angular velocity z
        flags,
        mavlink_msg_target_field(_sysid),
        _compid
    };

    send_target_message(MAVLINK_MSG_ID_GIMBAL_DEVICE_SET_ATTITUDE, (const char*)&pkt,
                        MAVLINK_MSG_ID_GIMBAL_DEVICE_SET_ATTITUDE_LEN);
}

// Send MAV_CMD_DO_SET_ROI_LOCATION  to gimbal
void AP_Mount_MAVLink::send_target_location(const Location &roi_loc)
{
    if (_link == nullptr) {
        return;
    }

    mavlink_command_int_t pkt {};
    pkt.target_system = mavlink_msg_target_field(_sysid);
    pkt.target_component = _compid;

    if (roi_loc.initialised()) {
        Location global_roi = roi_loc;
        if (!global_roi.change_alt_frame(Location::AltFrame::ABSOLUTE)) {
            // Do not leave a previous location target active while the new
            // target cannot be represented in the gimbal's global frame.
            pkt.command = MAV_CMD_DO_SET_ROI_NONE;
        } else {
            pkt.command = MAV_CMD_DO_SET_ROI_LOCATION;
            pkt.x = global_roi.lat,  // param5: latitude in degrees * 10^7
            pkt.y = global_roi.lng,  // param6: longitude in degrees * 10^7
            pkt.z = global_roi.alt * 0.01f;  // param7: AMSL altitude in meters
            pkt.frame = MAV_FRAME_GLOBAL;
        }
    } else {
        pkt.command = MAV_CMD_DO_SET_ROI_NONE;
    }

    send_target_message(MAVLINK_MSG_ID_COMMAND_INT, (const char*)&pkt, MAVLINK_MSG_ID_COMMAND_INT_LEN);
}

#endif // HAL_MOUNT_MAVLINK_ENABLED
