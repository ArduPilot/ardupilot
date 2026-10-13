#include <AP_HAL/AP_HAL.h>

#include "AC_CustomControl.h"

#if AP_COPTER_CUSTOMCONTROL_ENABLED

#include "AC_CustomControl_Backend.h"
// #include "AC_CustomControl_Empty.h"
#include "AC_CustomControl_PID.h"
#include "AC_CustomControl_INDI.h"
#include <GCS_MAVLink/GCS.h>
#include <AP_Logger/AP_Logger.h>
#include <AP_Scheduler/AP_Scheduler.h>

// table of user settable parameters
const AP_Param::GroupInfo AC_CustomControl::var_info[] = {
    // @Param: _TYPE
    // @DisplayName: Custom control type
    // @Description: Custom control type to be used
    // @Values: 0:None, 1:Empty, 2:PID, 3:INDI
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO_FLAGS("_TYPE", 1, AC_CustomControl, _controller_type, 0, AP_PARAM_FLAG_ENABLE),

    // @Param: _AXIS_MASK
    // @DisplayName: Custom Controller bitmask
    // @Description: Custom Controller bitmask to chose which axis to run
    // @Bitmask: 0:Roll, 1:Pitch, 2:Yaw
    // @User: Advanced
    AP_GROUPINFO("_AXIS_MASK", 2, AC_CustomControl, _custom_controller_mask, 0),

    // parameters for empty controller. only used as a template, no need for param table 
    // AP_SUBGROUPVARPTR(_backend, "1_", 6, AC_CustomControl, _backend_var_info[0]),

    // @Group: 2_
    // @Path: AC_CustomControl_PID.cpp
    AP_SUBGROUPVARPTR(_backend, "2_", 7, AC_CustomControl, _backend_var_info[1]),

#if AP_COPTER_CUSTOMCONTROL_INDI_ENABLED
    // @Group: 3_
    // @Path: AC_CustomControl_INDI.cpp
    AP_SUBGROUPVARPTR(_backend, "3_", 8, AC_CustomControl, _backend_var_info[2]),
#endif

    AP_GROUPEND
};

const struct AP_Param::GroupInfo *AC_CustomControl::_backend_var_info[CUSTOMCONTROL_MAX_TYPES];

AC_CustomControl::AC_CustomControl(AP_AHRS_View*& ahrs, AC_AttitudeControl*& att_control, AP_MotorsMulticopter*& motors) :
    _ahrs(ahrs),
    _att_control(att_control),
    _motors(motors)
{
    AP_Param::setup_object_defaults(this, var_info);
}

void AC_CustomControl::init(void)
{
    _dt = AP::scheduler().get_loop_period_s();

    switch (CustomControlType(_controller_type))
    {
        case CustomControlType::CONT_NONE:
            break;
        case CustomControlType::CONT_EMPTY: // This is template backend. Don't initialize it.
            // This is template backend. Don't initialize it.
            // _backend = NEW_NOTHROW AC_CustomControl_Empty(*this, _ahrs, _att_control, _motors, _dt);
            // _backend_var_info[get_type()] = AC_CustomControl_Empty::var_info;
            break;
        case CustomControlType::CONT_PID:
            _backend = NEW_NOTHROW AC_CustomControl_PID(*this, _ahrs, _att_control, _motors, _dt);
            _backend_var_info[get_type()] = AC_CustomControl_PID::var_info;
            break;
#if AP_COPTER_CUSTOMCONTROL_INDI_ENABLED
        case CustomControlType::CONT_INDI:
            _backend = NEW_NOTHROW AC_CustomControl_INDI(*this, _ahrs, _att_control, _motors, _dt);
            _backend_var_info[get_type()] = AC_CustomControl_INDI::var_info;
            break;
#endif
        default:
            return;
    }

    if (_backend && _backend_var_info[get_type()]) {
        AP_Param::load_object_from_eeprom(_backend, _backend_var_info[get_type()]);
    }
}

// run custom controller if it is activated by RC switch and appropriate type is selected
void AC_CustomControl::update(void)
{
    if (is_safe_to_run()) {
        Vector3f motor_out_rpy;

        motor_out_rpy = _backend->update();

        // a backend may hand axes back to the main controller. The main
        // rate PID ran this loop with a zero integrator, so seed it with
        // the custom output on the axes that just switched over to keep
        // the handover bumpless.
        const uint8_t fallback = _backend->get_fallback_mask() & _custom_controller_mask;
        const uint8_t newly = fallback & ~_fallback_mask;
        if (newly & (uint8_t)CustomControlOption::ROLL) {
            _att_control->get_rate_roll_pid().set_integrator(motor_out_rpy.x);
        }
        if (newly & (uint8_t)CustomControlOption::PITCH) {
            _att_control->get_rate_pitch_pid().set_integrator(motor_out_rpy.y);
        }
        if (newly & (uint8_t)CustomControlOption::YAW) {
            _att_control->get_rate_yaw_pid().set_integrator(motor_out_rpy.z);
        }
        if (fallback != _fallback_mask) {
            _fallback_mask = fallback;
            log_switch();
        }

        motor_set(motor_out_rpy, fallback);
    }
}

// choose which axis to apply custom controller output; axes in
// skip_mask are left to the main controller
void AC_CustomControl::motor_set(Vector3f rpy, uint8_t skip_mask) {
    const uint8_t mask = _custom_controller_mask & ~skip_mask;
    if (mask & (uint8_t)CustomControlOption::ROLL) {
        _motors->set_roll(rpy.x);
        _att_control->get_rate_roll_pid().set_integrator(0.0);
    }
    if (mask & (uint8_t)CustomControlOption::PITCH) {
        _motors->set_pitch(rpy.y);
        _att_control->get_rate_pitch_pid().set_integrator(0.0);
    }
    if (mask & (uint8_t)CustomControlOption::YAW) {
        _motors->set_yaw(rpy.z);
        _att_control->get_rate_yaw_pid().set_integrator(0.0);
    }
}

// move main controller's target to current states, reset filters,
// and move integrator to motor output
// to allow smooth transition to the primary controller
void AC_CustomControl::reset_main_att_controller(void)
{
    // reset attitude and rate target, if feedforward is enabled
    if (_att_control->get_bf_feedforward()) {
        _att_control->relax_attitude_controllers();
    }

    _att_control->get_rate_roll_pid().set_integrator(0.0);
    _att_control->get_rate_pitch_pid().set_integrator(0.0);
    _att_control->get_rate_yaw_pid().set_integrator(0.0);
}

void AC_CustomControl::set_custom_controller(bool enabled)
{
#if HAL_LOGGING_ENABLED
    // double logging switch makes the state change very clear in the log
    log_switch();
#endif  // HAL_LOGGING_ENABLED

    _custom_controller_active = false;

    // don't allow accidental main controller reset without active custom controller
    if (_controller_type == CustomControlType::CONT_NONE) {
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Custom controller is not enabled");
        return;
    }

    // controller type is out of range
    if (_controller_type > CUSTOMCONTROL_MAX_TYPES) {
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Custom controller type is out of range");
        return;
    }

    // backend is not created
    if (_backend == nullptr) {
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Reboot to enable selected custom controller");
        return;
    }

    if (_custom_controller_mask == 0 && enabled) {
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Axis mask is not set");
        return;
    }

    // reset main controller
    if (!enabled) {
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Custom controller is OFF");
        // don't reset if the empty backend is selected
        if (_controller_type > CustomControlType::CONT_EMPTY) {
            reset_main_att_controller();
        }
    }

    if (enabled && _controller_type > CustomControlType::CONT_NONE) {
        // reset custom controller filter, integrator etc.
        _backend->reset();
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Custom controller is ON");
    }

    _custom_controller_active = enabled;
    _fallback_mask = 0;

#if HAL_LOGGING_ENABLED
    // log successful switch
    log_switch();
#endif  // HAL_LOGGING_ENABLED
}

// check that RC switch is on, backend is not changed mid flight and controller type is selected
bool AC_CustomControl::is_safe_to_run(void) {
    if (_custom_controller_active && (_controller_type > CustomControlType::CONT_NONE)
        && (_controller_type <= CUSTOMCONTROL_MAX_TYPES) && _backend != nullptr)
    {
        return true;
    }

    return false;
}

#if HAL_LOGGING_ENABLED
// log when the custom controller is switch into
void AC_CustomControl::log_switch(void) {
    // @LoggerMessage: CC
    // @Description: Custom Controller data
    // @Field: TimeUS: Time since system startup
    // @Field: Type: controller type
    // @FieldValueEnum: Type: AC_CustomControl::CustomControlType
    // @Field: Act: true if controller is active
    // @Field: Fb: axes handed back to the main controller
    // @FieldBitmaskEnum: Fb: AC_CustomControl::CustomControlOption
    AP::logger().Write("CC", "TimeUS,Type,Act,Fb","QBBB",
                            AP_HAL::micros64(),
                            _controller_type,
                            _custom_controller_active,
                            _fallback_mask);
}
#endif  // HAL_LOGGING_ENABLED

void AC_CustomControl::set_notch_sample_rate(float sample_rate)
{
#if AP_FILTER_ENABLED
    if (_backend != nullptr) {
        _backend->set_notch_sample_rate(sample_rate);
    }
#endif
}

#endif  // AP_COPTER_CUSTOMCONTROL_ENABLED
