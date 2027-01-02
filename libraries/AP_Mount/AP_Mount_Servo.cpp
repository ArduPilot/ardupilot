#include "AP_Mount_config.h"

#if HAL_MOUNT_SERVO_ENABLED

#include "AP_Mount_Servo.h"

#include <AP_AHRS/AP_AHRS.h>
#include <GCS_MAVLink/GCS_MAVLink.h>

extern const AP_HAL::HAL& hal;

// init - performs any required initialisation for this instance
void AP_Mount_Servo::init()
{
    if (_instance == 0) {
        _roll_idx = SRV_Channel::k_mount_roll;
        _tilt_idx = SRV_Channel::k_mount_tilt;
        _pan_idx  = SRV_Channel::k_mount_pan;
    } else {
        // this must be the 2nd mount
        _roll_idx = SRV_Channel::k_mount2_roll;
        _tilt_idx = SRV_Channel::k_mount2_tilt;
        _pan_idx  = SRV_Channel::k_mount2_pan;
    }
    AP_Mount_Backend::init();
}

// update mount position - should be called periodically
void AP_Mount_Servo::update()
{
    AP_Mount_Backend::update();

    update_mnt_target();

    // A rate target moves the angle target.
    if (_setpoint_initialised && is_positive(_params.slew_rate_degs) && mnt_target.target_type == MountTargetType::RATE) {
        if (_setpoint_type != MountTargetType::RATE) {
            // Start from the angle that the mount has now, and not from a target that the mount did not
            // reach yet. Do this only at the start, because the travel limits of the mount apply to the
            // setpoint, and a locked yaw target must not change when the mount is at a travel limit.
            mnt_target.angle_rad.roll = _setpoint_rad.roll;
            mnt_target.angle_rad.pitch = _setpoint_rad.pitch;
            mnt_target.angle_rad.yaw = _setpoint_rad.yaw;
            mnt_target.angle_rad.yaw_is_ef = _setpoint_rad.yaw_is_ef;
        }
        // Limit the rate too, so that the angle target does not move ahead of the mount.
        const float rate_max_rads = radians(_params.slew_rate_degs);
        mnt_target.rate_rads.roll = constrain_float(mnt_target.rate_rads.roll, -rate_max_rads, rate_max_rads);
        mnt_target.rate_rads.pitch = constrain_float(mnt_target.rate_rads.pitch, -rate_max_rads, rate_max_rads);
        mnt_target.rate_rads.yaw = constrain_float(mnt_target.rate_rads.yaw, -rate_max_rads, rate_max_rads);
    }

    // have our base class call send_target_angles to command the gimbal:
    send_target_to_gimbal();
}

// called by the backend to set the servo angles:
void AP_Mount_Servo::send_target_angles(const MountAngleTarget& angle_rad)
{
    update_angle_outputs(mnt_target.angle_rad);

    // write the results to the servos
    move_servo(_roll_idx, degrees(_angle_bf_output_rad.x)*10, _params.roll_angle_min*10, _params.roll_angle_max*10);
    move_servo(_tilt_idx, degrees(_angle_bf_output_rad.y)*10, _params.pitch_angle_min*10, _params.pitch_angle_max*10);
    move_servo(_pan_idx,  degrees(_angle_bf_output_rad.z)*10, _params.yaw_angle_min*10, _params.yaw_angle_max*10);
}

// returns true if this mount can control its roll
bool AP_Mount_Servo::has_roll_control() const
{
    return SRV_Channels::function_assigned(_roll_idx) && roll_range_valid();
}

// returns true if this mount can control its tilt
bool AP_Mount_Servo::has_pitch_control() const
{
    return SRV_Channels::function_assigned(_tilt_idx) && pitch_range_valid();
}

// returns true if this mount can control its pan (required for multicopters)
bool AP_Mount_Servo::has_pan_control() const
{
    return SRV_Channels::function_assigned(_pan_idx) && yaw_range_valid();
}

// get attitude as a quaternion.  returns true on success
bool AP_Mount_Servo::get_attitude_quaternion(Quaternion& att_quat)
{
    // No feedback from gimbal so simply report demanded servo angles (which is
    // not the same as target angles).
    float roll_rad = 0.0f;
    float pitch_rad = 0.0f;
    float yaw_rad = 0.0f;
    if (has_roll_control()) {
        roll_rad = constrain_float(_angle_bf_output_rad.x, radians(_params.roll_angle_min), radians(_params.roll_angle_max));
    }
    if (has_pitch_control()) {
        pitch_rad = constrain_float(_angle_bf_output_rad.y, radians(_params.pitch_angle_min), radians(_params.pitch_angle_max));
    }
    if (has_pan_control()) {
        yaw_rad = constrain_float(_angle_bf_output_rad.z, radians(_params.yaw_angle_min), radians(_params.yaw_angle_max));
    }

    // convert to quaternion
    att_quat.from_euler(roll_rad, pitch_rad, yaw_rad);
    return true;
}

// private methods

// return the roll and pitch angles to subtract from the setpoint to stabilize the mount
Vector2f AP_Mount_Servo::get_stabilization_rad(const MountAngleTarget& angle_rad, float yaw_bf_rad) const
{
    // do no stabilization in retract or neutral:
    switch (mnt_target.target_type) {
    case MountTargetType::NEUTRAL:
    case MountTargetType::RETRACTED:
        return Vector2f{};
    case MountTargetType::ANGLE:
    case MountTargetType::RATE:
    case MountTargetType::LOCATION:
        break;
    }

    if (!requires_stabilization) {
        return Vector2f{};
    }

    const AP_AHRS &ahrs = AP::ahrs();

    // retrieve lean angles from ahrs
    Vector2f ahrs_angle_rad = {ahrs.get_roll_rad(), ahrs.get_pitch_rad()};

    // rotate ahrs roll and pitch angles to gimbal yaw
    if (has_pan_control()) {
        ahrs_angle_rad.rotate(-yaw_bf_rad);
    }

    // add roll and pitch lean angle correction for earth frame
    Vector2f stabilization_rad;
    if (angle_rad.roll_is_ef) {
        stabilization_rad.x += ahrs_angle_rad.x;
    }
    if (angle_rad.pitch_is_ef) {
        stabilization_rad.y += ahrs_angle_rad.y;
    }

    // lead filter
    const Vector3f &gyro = ahrs.get_gyro();

    if (!is_zero(_params.roll_stb_lead) && fabsf(ahrs.get_pitch_rad()) < M_PI/3.0f) {
        // Compute rate of change of euler roll angle
        float roll_rate = gyro.x + (ahrs.sin_pitch() / ahrs.cos_pitch()) * (gyro.y * ahrs.sin_roll() + gyro.z * ahrs.cos_roll());
        stabilization_rad.x += roll_rate * _params.roll_stb_lead;
    }

    if (!is_zero(_params.pitch_stb_lead)) {
        // Compute rate of change of euler pitch angle
        float pitch_rate = ahrs.cos_pitch() * gyro.y - ahrs.sin_roll() * gyro.z;
        stabilization_rad.y += pitch_rate * _params.pitch_stb_lead;
    }
    return stabilization_rad;
}

// move the yaw setpoint towards the target.  Returns the new setpoint in body-frame, within the travel limits
float AP_Mount_Servo::update_setpoint_yaw(const MountAngleTarget& target_rad, float max_step_rad)
{
    const float yaw_min_rad = radians(_params.yaw_angle_min);
    const float yaw_max_rad = radians(_params.yaw_angle_max);

    // Use the body-frame error, because a servo cannot turn through +-180 degrees.
    const float target_bf_rad = constrain_float(target_rad.get_bf_yaw(), yaw_min_rad, yaw_max_rad);
    float yaw_bf_rad = _setpoint_rad.get_bf_yaw();
    if (fabsf(yaw_bf_rad - _angle_bf_output_rad.z) > M_PI) {
        // the vehicle turned the setpoint through +-180 degrees
        yaw_bf_rad = _angle_bf_output_rad.z;
    }
    // the rotation of the vehicle must not move the setpoint past the travel limits
    yaw_bf_rad = constrain_float(yaw_bf_rad, yaw_min_rad, yaw_max_rad);
    yaw_bf_rad += constrain_float(target_bf_rad - yaw_bf_rad, -max_step_rad, max_step_rad);

    // Keep the setpoint in the frame of the target, so that the limit does
    // not act on the rotation of the vehicle.
    _setpoint_rad.yaw = yaw_bf_rad;
    _setpoint_rad.yaw_is_ef = false;
    if (target_rad.yaw_is_ef) {
        _setpoint_rad.yaw = _setpoint_rad.get_ef_yaw();
        _setpoint_rad.yaw_is_ef = true;
    }
    return yaw_bf_rad;
}

// return the new setpoint of a roll or pitch axis. min_rad and max_rad are the setpoints at the travel limits
float AP_Mount_Servo::get_next_setpoint_rad(float setpoint_rad, float target_rad, float min_rad, float max_rad, float max_step_rad) const
{
    // If the setpoint is past a travel limit and must move back, start from the travel limit, where
    // the servo is. Do not change a setpoint that is at the target, because the stabilization can
    // move the servo to a travel limit and back.
    if (target_rad > setpoint_rad) {
        setpoint_rad = MAX(setpoint_rad, MIN(target_rad, min_rad));
    } else {
        setpoint_rad = MIN(setpoint_rad, MAX(target_rad, max_rad));
    }
    return setpoint_rad + constrain_float(target_rad - setpoint_rad, -max_step_rad, max_step_rad);
}

// move the roll and pitch setpoints towards the target
void AP_Mount_Servo::update_setpoint_roll_pitch(const MountAngleTarget& target_rad, const Vector2f& stabilization_rad, float max_step_rad)
{
    if (_setpoint_type != mnt_target.target_type ||
        _setpoint_rad.roll_is_ef != target_rad.roll_is_ef ||
        _setpoint_rad.pitch_is_ef != target_rad.pitch_is_ef) {
        // The stabilization can start or stop here. Start from the output angle to prevent a step.
        // The yaw has no stabilization term, so it does not need this.
        _setpoint_rad.roll = _angle_bf_output_rad.x + stabilization_rad.x;
        _setpoint_rad.pitch = _angle_bf_output_rad.y + stabilization_rad.y;
    }
    // the travel limits apply to the output, which is the setpoint minus the stabilization
    _setpoint_rad.roll = get_next_setpoint_rad(_setpoint_rad.roll, target_rad.roll,
                                               radians(_params.roll_angle_min) + stabilization_rad.x,
                                               radians(_params.roll_angle_max) + stabilization_rad.x,
                                               max_step_rad);
    _setpoint_rad.pitch = get_next_setpoint_rad(_setpoint_rad.pitch, target_rad.pitch,
                                                radians(_params.pitch_angle_min) + stabilization_rad.y,
                                                radians(_params.pitch_angle_max) + stabilization_rad.y,
                                                max_step_rad);
    _setpoint_rad.roll_is_ef = target_rad.roll_is_ef;
    _setpoint_rad.pitch_is_ef = target_rad.pitch_is_ef;
    _setpoint_type = mnt_target.target_type;
}

// update body-frame angle outputs from earth-frame angle targets
void AP_Mount_Servo::update_angle_outputs(const MountAngleTarget& angle_rad)
{
    const uint32_t now_us = AP_HAL::micros();
    const float dt = MIN((now_us - _setpoint_update_us) * 1.0e-6f, 0.1f);
    _setpoint_update_us = now_us;

    // Without a limit, the setpoint is the target. Do not limit neutral and
    // retract, so that the mount gets there as fast as possible.
    // On an RC failsafe, the mount can go to neutral with an angle target.
    const bool neutral_on_rc_failsafe = get_mode() == Mode::RC_TARGETING &&
        option_set(Options::NEUTRAL_ON_RC_FS) && rc().in_rc_failsafe();
    const bool limit = _setpoint_initialised && is_positive(_params.slew_rate_degs) &&
        mnt_target.target_type != MountTargetType::NEUTRAL &&
        mnt_target.target_type != MountTargetType::RETRACTED &&
        !neutral_on_rc_failsafe;
    const float max_step_rad = radians(_params.slew_rate_degs) * dt;
    _setpoint_initialised = true;

    // The roll and pitch stabilization depends on the yaw of the mount, so update the yaw first.
    float yaw_bf_rad;
    if (limit) {
        yaw_bf_rad = update_setpoint_yaw(angle_rad, max_step_rad);
    } else {
        _setpoint_rad = angle_rad;
        _setpoint_type = mnt_target.target_type;
        yaw_bf_rad = constrain_float(angle_rad.get_bf_yaw(), radians(_params.yaw_angle_min), radians(_params.yaw_angle_max));
    }
    const Vector2f stabilization_rad = get_stabilization_rad(angle_rad, yaw_bf_rad);
    if (limit) {
        update_setpoint_roll_pitch(angle_rad, stabilization_rad, max_step_rad);
    }

    _angle_bf_output_rad.x = _setpoint_rad.roll - stabilization_rad.x;
    _angle_bf_output_rad.y = _setpoint_rad.pitch - stabilization_rad.y;
    _angle_bf_output_rad.z = yaw_bf_rad;

    // only have to adjust roll/pitch for body frame in self-stabilising brushless gimbals
    if (!requires_stabilization &&
        mnt_target.target_type != MountTargetType::NEUTRAL &&
        mnt_target.target_type != MountTargetType::RETRACTED) {
        //since this is a shared backend, must call this directly
        AP_Mount_Backend::adjust_mnt_target_if_RP_locked();
    }
}

// move_servo - moves servo with the given id to the specified angle.  all angles are in degrees * 10
void AP_Mount_Servo::move_servo(uint8_t function_idx, int16_t angle, int16_t angle_min, int16_t angle_max)
{
	SRV_Channels::move_servo((SRV_Channel::Function)function_idx, angle, angle_min, angle_max);
}
#endif // HAL_MOUNT_SERVO_ENABLED
