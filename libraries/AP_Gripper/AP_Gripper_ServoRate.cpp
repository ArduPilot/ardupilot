#include <AP_Gripper/AP_Gripper_ServoRate.h>

#if AP_GRIPPER_SERVO_RATE_ENABLED

#include <GCS_MAVLink/GCS.h>
#include <SRV_Channel/SRV_Channel.h>

bool AP_Gripper_ServoRate::hold()
{
    // check if we are already holding
    if (config.state == AP_Gripper::STATE_NEUTRAL) {
        return true;
    }

    config.state = AP_Gripper::STATE_NEUTRAL;

    // return the servo to the neutral position
    SRV_Channels::set_output_pwm(SRV_Channel::k_gripper, config.neutral_pwm);
    _last_grab_or_release = AP_HAL::millis();
    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Gripper load holding");
    return true;
}

#endif  // AP_GRIPPER_SERVO_RATE_ENABLED
