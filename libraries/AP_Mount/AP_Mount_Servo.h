/*
  Servo controlled mount backend class
 */
#pragma once

#include "AP_Mount_config.h"

#if HAL_MOUNT_SERVO_ENABLED

#include "AP_Mount_Backend.h"

#include <AP_Math/AP_Math.h>
#include <AP_Common/AP_Common.h>

class AP_Mount_Servo : public AP_Mount_Backend
{
public:
    // Constructor
    AP_Mount_Servo(AP_Mount &frontend, AP_Mount_Params &params, bool requires_stab, uint8_t instance):
        AP_Mount_Backend(frontend, params, instance),
        requires_stabilization(requires_stab),
        _roll_idx(SRV_Channel::k_none),
        _tilt_idx(SRV_Channel::k_none),
        _pan_idx(SRV_Channel::k_none)
    {
    }

    // init - performs any required initialisation for this instance
    void init() override;

    // update mount position - should be called periodically
    void update() override;

    // returns true if this mount can control its roll
    bool has_roll_control() const override;

    // returns true if this mount can control its tilt
    bool has_pitch_control() const override;

    // returns true if this mount can control its pan (required for multicopters)
    bool has_pan_control() const override;

protected:

    // get attitude as a quaternion.  returns true on success
    bool get_attitude_quaternion(Quaternion& att_quat) override;

    // servo only natively supports angles:
    uint8_t natively_supported_mount_target_types() const override {
        return NATIVE_ANGLES_ONLY;
    };

private:

    // called by the backend to set the servo angles:
    void send_target_angles(const MountAngleTarget& angle_rad) override;

    // update body-frame angle outputs from earth-frame targets
    void update_angle_outputs(const MountAngleTarget& angle_rad);

    // return the roll and pitch angles to subtract from the setpoint to stabilize the mount
    Vector2f get_stabilization_rad(const MountAngleTarget& angle_rad, float yaw_bf_rad) const;

    // move the setpoint towards the angle target, at no more than the slew rate
    // update_setpoint_yaw returns the new yaw setpoint in body-frame, within the travel limits
    float update_setpoint_yaw(const MountAngleTarget& target_rad, float max_step_rad);
    float get_next_setpoint_rad(float setpoint_rad, float target_rad, float min_rad, float max_rad, float max_step_rad) const;
    void update_setpoint_roll_pitch(const MountAngleTarget& target_rad, const Vector2f& stabilization_rad, float max_step_rad);

    ///  moves servo with the given function id to the specified angle.  all angles are in body-frame and degrees * 10
    void move_servo(uint8_t rc, int16_t angle, int16_t angle_min, int16_t angle_max);

    /// Servo gimbals require stabilization, BrushlessPWM gimbals self-stabilize
    const bool requires_stabilization;

    // SRV_Channel - different id numbers are used depending upon the instance number
    SRV_Channel::Function    _roll_idx;  // SRV_Channel mount roll function index
    SRV_Channel::Function    _tilt_idx;  // SRV_Channel mount tilt function index
    SRV_Channel::Function    _pan_idx;   // SRV_Channel mount pan  function index

    Vector3f _angle_bf_output_rad;  // final body frame output angle in radians

    // slew rate limit.  The setpoint is the angle target after the limit and before the stabilization
    MountAngleTarget _setpoint_rad;
    MountTargetType _setpoint_type; // type of the target that the setpoint follows
    uint32_t _setpoint_update_us;   // system time of the last setpoint update
    bool _setpoint_initialised;     // true after the first setpoint update
};
#endif // HAL_MOUNT_SERVO_ENABLED
