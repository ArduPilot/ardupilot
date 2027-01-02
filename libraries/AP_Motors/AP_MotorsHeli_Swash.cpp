/*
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

#include <stdlib.h>
#include <AP_HAL/AP_HAL.h>
#include <SRV_Channel/SRV_Channel.h>
#include <AP_Logger/AP_Logger.h>
#include <AP_Math/matrix3.h>
#include <GCS_MAVLink/GCS.h>

#include "AP_MotorsHeli_Swash.h"

extern const AP_HAL::HAL& hal;

const AP_Param::GroupInfo AP_MotorsHeli_Swash::var_info[] = {

    // @Param: TYPE
    // @DisplayName: Swashplate Type
    // @Description: H3 is generic, three-servo only. H3_120/H3_140 plates have Motor1 left side, Motor2 right side, Motor3 elevator in rear. HR3_120/HR3_140 have Motor1 right side, Motor2 left side, Motor3 elevator in front - use H3_120/H3_140 and reverse servo and collective directions as necessary. For all H3_90 swashplates use H4_90 and don't use servo output for the missing servo. For H4-90 Motors1&2 are left/right respectively, Motors3&4 are rear/front respectively. For H4-45 Motors1&2 are LF/RF, Motors3&4 are LR/RR 
    // @Values: 0:H3 Generic,1:H1 non-CPPM,2:H3_140,3:H3_120,4:H4_90,5:H4_45
    // @User: Standard
    AP_GROUPINFO("TYPE", 1, AP_MotorsHeli_Swash, _swashplate_type, SWASHPLATE_TYPE_H3_120),

    // @Param: COL_DIR
    // @DisplayName: Swashplate Collective Control Direction
    // @Description: Direction collective moves for positive pitch. 0 for Normal, 1 for Reversed
    // @Values: 0:Normal,1:Reversed
    // @User: Standard
    AP_GROUPINFO("COL_DIR", 2, AP_MotorsHeli_Swash, _swash_coll_dir, COLLECTIVE_DIRECTION_NORMAL),

    // @Param: LIN_SVO
    // @DisplayName: Linearize Swashplate Servo Mechanical Throw
    // @Description: This linearizes the swashplate servo's mechanical output to account for nonlinear output due to arm rotation.  This requires a specific setup procedure to work properly.  The servo arm must be centered on the mechanical throw at the servo trim position and the servo trim position kept as close to 1500 as possible. Leveling the swashplate can only be done through the pitch links.  See the ardupilot wiki for more details on setup.
    // @Values: 0:Disabled,1:Enabled
    // @User: Standard
    AP_GROUPINFO("LIN_SVO", 3, AP_MotorsHeli_Swash, _linear_swash_servo, 0),

    // @Param: PHANG
    // @DisplayName: Swashplate Phase Angle Compensation
    // @Description: Phase angle compensation can be used to correct control coupling issues.  If pitching the swash forward induces a roll, this can be correct the problem.
    // @Range: -30 30
    // @Units: deg
    // @User: Advanced
    // @Increment: 1
    AP_GROUPINFO("PHANG", 9, AP_MotorsHeli_Swash, _phase_angle, 0),
   
    // @Param: H3_ENABLE
    // @DisplayName: Enable Generic H3 Swashplate Settings
    // @Description: Automatically set when H3 generic swash type is selected. Do not set manually.
    // @Values: 0:Disabled,1:Enabled
    // @User: Advanced
    AP_GROUPINFO_FLAGS("H3_ENABLE", 4, AP_MotorsHeli_Swash, enable, 0, AP_PARAM_FLAG_ENABLE),

    // @Param: H3_SV1_POS
    // @DisplayName: Swashplate Servo 1 Position
    // @Description: Azimuth position on swashplate for servo 1 with the front of the heli being 0 deg
    // @Range: -180 180
    // @Units: deg
    // @User: Advanced
    AP_GROUPINFO("H3_SV1_POS", 5, AP_MotorsHeli_Swash, _servo1_pos, -60),

    // @Param: H3_SV2_POS
    // @DisplayName: Swashplate Servo 2 Position
    // @Description: Azimuth position on swashplate for servo 2 with the front of the heli being 0 deg
    // @Range: -180 180
    // @Units: deg
    // @User: Advanced
    AP_GROUPINFO("H3_SV2_POS", 6, AP_MotorsHeli_Swash, _servo2_pos, 60),

    // @Param: H3_SV3_POS
    // @DisplayName: Swashplate Servo 3 Position
    // @Description: Azimuth position on swashplate for servo 3 with the front of the heli being 0 deg
    // @Range: -180 180
    // @Units: deg
    // @User: Advanced
    AP_GROUPINFO("H3_SV3_POS", 7, AP_MotorsHeli_Swash, _servo3_pos, 180),

    // index 8 was previously used for H3 phase angle, but this has been moved to index 9 to allow the use for all swashplate types.
    
    AP_GROUPEND
};

AP_MotorsHeli_Swash::AP_MotorsHeli_Swash(uint8_t mot_0, uint8_t mot_1, uint8_t mot_2, uint8_t mot_3, uint8_t instance) :
    _motor_num{mot_0, mot_1, mot_2, mot_3},
    _instance(instance)
{
    AP_Param::setup_object_defaults(this, var_info);
}

// configure - configure the swashplate settings for any updated parameters
void AP_MotorsHeli_Swash::configure()
{

    _swash_type = static_cast<SwashPlateType>(_swashplate_type.get());
    _collective_direction = static_cast<CollectiveDirection>(_swash_coll_dir.get());
    _make_servo_linear = _linear_swash_servo != 0;
    enable.set_enable(_swash_type == SWASHPLATE_TYPE_H3);

    calculate_roll_pitch_collective_factors();

    // Calculate the swash to servo matrix and its inverse.
    Matrix3f swash_to_servo_matrix = Matrix3f(_collectiveFactor[0], _rollFactor[0], _pitchFactor[0],
                                      _collectiveFactor[1], _rollFactor[1], _pitchFactor[1],
                                      _collectiveFactor[2], _rollFactor[2], _pitchFactor[2]);
    _valid_swash_conv_inverse = swash_to_servo_matrix.inverse(_servo_to_swash_matrix);

}

// CCPM Mixers - calculate mixing scale factors by swashplate type
void AP_MotorsHeli_Swash::calculate_roll_pitch_collective_factors()
{
    // Clear existing setup
    for (uint8_t i = 0; i < _max_num_servos; i++) {
        _enabled[i] = false;
        _rollFactor[i] = 0.0;
        _pitchFactor[i] = 0.0;
        _collectiveFactor[i] = 0.0;
    }

    switch (_swash_type) {
        case SWASHPLATE_TYPE_H3:
            {
            // Three-servo roll/pitch mixer for adjustable servo position
            // can be any style swashplate, phase angle is adjustable
            add_servo_angle(CH_1, 1.0, _servo1_pos, 1.0);
            add_servo_angle(CH_2, 1.0, _servo2_pos, 1.0);
            add_servo_angle(CH_3, 1.0, _servo3_pos, 1.0);
            break;
            }
        case SWASHPLATE_TYPE_H1:
            {
            // CCPM mixing not being used, so H1 straight outputs. phase angle is adjustable
            add_servo_angle(CH_1, 1.0, -90.0, 0.0);
            add_servo_angle(CH_2, 1.0, 0.0, 0.0);
            add_servo_raw(CH_3, 0.0, 0.0, 1.0);
            break;
            }

        case SWASHPLATE_TYPE_H3_140:
            {
            // Three-servo roll/pitch mixer for H3-140
            // HR3-140 uses reversed servo and collective direction in heli setup
            // 1:1 pure input style, phase angle is adjustable
            add_servo_angle(CH_1, safe_sqrt(2),  -45.0, 1.0);
            add_servo_angle(CH_2, safe_sqrt(2),   45.0, 1.0);
            add_servo_angle(CH_3, 1.0, 180.0, 1.0);
            break;
            }

        case SWASHPLATE_TYPE_H3_120:
            {
            // three-servo roll/pitch mixer for H3-120
            // HR3-120 uses reversed servo and collective direction in heli setup
            // not a pure mixing swashplate, phase angle is adjustable
            add_servo_angle(CH_1, 1.0, -60.0, 1.0);
            add_servo_angle(CH_2, 1.0,  60.0, 1.0);
            add_servo_angle(CH_3, 1.0, 180.0, 1.0);
            break;
            }

        case SWASHPLATE_TYPE_H4_90:
            {
            // four-servo roll/pitch mixer for H4-90
            // 1:1 pure input style, phase angle is adjustable
            // servos 3 & 7 are elevator
            // can also be used for all versions of 90 deg three-servo swashplates
            add_servo_angle(CH_1, 1.0, -90.0, 1.0);
            add_servo_angle(CH_2, 1.0,  90.0, 1.0);
            add_servo_angle(CH_3, 1.0, 180.0, 1.0);
            add_servo_angle(CH_4, 1.0,   0.0, 1.0);
            break;
            }

        case SWASHPLATE_TYPE_H4_45:
            {
            // four-servo roll/pitch mixer for H4-45
            // 1:1 pure input style, phase angle is adjustable
            // for 45 deg plates servos 1&2 are LF&RF, 3&7 are LR&RR.
            add_servo_angle(CH_1, 1.0,  -45.0, 1.0);
            add_servo_angle(CH_2, 1.0,   45.0, 1.0);
            add_servo_angle(CH_3, 1.0, -135.0, 1.0);
            add_servo_angle(CH_4, 1.0,  135.0, 1.0);
            break;
            }
    }

}

void AP_MotorsHeli_Swash::add_servo_angle(uint8_t num, float scale, float angle, float collective)
{
    float phase_angle = constrain_float(_phase_angle, -30, 30);
    add_servo_raw(num,
                  scale * cosf(radians(angle + 90 - phase_angle)),
                  scale * cosf(radians(angle - phase_angle)),
                  collective);
}

void AP_MotorsHeli_Swash::add_servo_raw(uint8_t num, float roll, float pitch, float collective)
{
    if (num >= _max_num_servos) {
        // Indexing problem should never happen
        return;
    }

    _enabled[num] = true;
    _rollFactor[num] = roll * 0.45;
    _pitchFactor[num] = pitch * 0.45;
    _collectiveFactor[num] = collective;

    // Setup output function
    SRV_Channel::Function function = SRV_Channels::get_motor_function(_motor_num[num]);
    SRV_Channels::set_aux_channel_default(function, _motor_num[num]);

    // outputs are defined on a -500 to 500 range for swash servos
    SRV_Channels::set_range(function, 1000);

    // swash servos always use full endpoints as restricting them would lead to scaling errors
    SRV_Channels::set_output_min_max(function, 1000, 2000);

}

// calculates servo output
void AP_MotorsHeli_Swash::calculate(float roll, float pitch, float collective)
{

    // Collective control direction. Swash moves up for negative collective pitch, down for positive collective pitch
    if (_collective_direction == COLLECTIVE_DIRECTION_REVERSED) {
        collective = 1 - collective;
    }

    for (uint8_t i = 0; i < _max_num_servos; i++) {
        if (!_enabled[i]) {
            // This servo is not enabled
            continue;
        }

        _output[i] = (_rollFactor[i] * roll) + (_pitchFactor[i] * pitch) + _collectiveFactor[i] * collective;
        if (_swash_type == SWASHPLATE_TYPE_H1 && (i == CH_1 || i == CH_2)) {
            _output[i] += 0.5f;
        }

        // rescale from -1..1, so we can use the pwm calc that includes trim
        _output[i] = 2.0f * _output[i] - 1.0f;

        if (_make_servo_linear) {
            _output[i] = get_linear_servo_output(_output[i]);
        }

    }
}

// get_linear_servo_output - sets swashplate servo output to be linear
float AP_MotorsHeli_Swash::get_linear_servo_output(float input) const
{

    input = constrain_float(input, -1.0f, 1.0f);

    //servo output is calculated by normalizing input to 50 deg arm rotation as full input for a linear throw
    return safe_asin(0.766044f * input) * 1.145916;

}

// get_linear_servo_input - gets swashplate servo input when linearization is enabled.  This is the inverse of get_linear_servo_output()
float AP_MotorsHeli_Swash::get_linear_servo_input(float input) const
{
    //servo output is calculated by normalizing input to 50 deg arm rotation as full input for a linear throw
    return sinf(input / 1.145916f) / 0.766044f;

}

// Output calculated values to servos
void AP_MotorsHeli_Swash::output()
{
    for (uint8_t i = 0; i < _max_num_servos; i++) {
        if (_enabled[i]) {
            rc_write(_motor_num[i], _output[i]);
        }
    }
}

// convert input in -1 to +1 range to pwm output for swashplate servo.
// The value 0 corresponds to the trim value of the servo. Swashplate
// servo travel range is fixed to 1000 pwm and therefore the input is
// multiplied by 500 to get PWM output.
void AP_MotorsHeli_Swash::rc_write(uint8_t chan, float swash_in)
{
    uint16_t pwm = (uint16_t)(1500 + 500 * swash_in);
    SRV_Channel::Function function = SRV_Channels::get_motor_function(chan);
    SRV_Channels::set_output_pwm_trimmed(function, pwm);
}

// Get function output mask
uint32_t AP_MotorsHeli_Swash::get_output_mask() const
{
    uint32_t mask = 0;
    for (uint8_t i = 0; i < _max_num_servos; i++) {
        if (_enabled[i]) {
            mask |= 1U < _motor_num[i];
        }
    }
    return mask;
}

#if HAL_LOGGING_ENABLED
// get_actual_servo_input - retrieves the actual servo input for a swashplate servo.  This is the servo output pwm converted to a -1 to +1 range.
bool AP_MotorsHeli_Swash::get_actual_servo_input(uint8_t chan, float &input) const
{
    SRV_Channel::Function function = SRV_Channels::get_motor_function(chan);
    uint16_t pwm;
    if (!SRV_Channels::get_output_pwm_trimmed(function, pwm)) {
        return false;
    }
    input = (float)(pwm - 1500) / 500.0f;
    return true;
}

// Write SWSH log for this instance of swashplate
void AP_MotorsHeli_Swash::write_log(float col_ang_min, float col_ang_max, float cyc_ang_max, int16_t col_min, int16_t col_max, int16_t cyc_max) const
{

    if (!_valid_swash_conv_inverse || !is_positive(cyc_ang_max) || !is_positive((float)(col_max - col_min)) || !is_positive((float)cyc_max)) {
        // If the swash to servo matrix does not have a valid inverse, then we cannot convert the servo output to swashplate output for logging.
        // If the cyclic angle is not positive, then we cannot convert the servo output to swashplate output for logging.
        // If the collective range is not positive, then we cannot convert the servo output to swashplate output for logging.
        // If the cyclic range is not positive, then we cannot convert the servo output to swashplate output for logging.
        return;
    }
    // determine collective and cyclic blade pitch angle based on the swashplate output values.
    float col_ang_per_pwm = (col_ang_max - col_ang_min)  / ((float)(col_max - col_min) * 1e-3);
    float cyc_ang_per_pwm = cyc_ang_max / ((float)cyc_max / 4500.0f);
    Vector3f servo_vector;
    // only use first three servos for swashplate output calculations, even if a fourth servo is used for a four-servo swashplate.
    for (uint8_t i = 0; i < 3; i++) {
        if (_enabled[i]) {
            // if linear servo is being used, then convert the servo output back to a the pre-linearized input for swashplate output calculations.
            float servo_output;
            if (!get_actual_servo_input(_motor_num[i], servo_output)) {
                return;
            }
            if (_make_servo_linear) {
                servo_output = get_linear_servo_input(servo_output);
            }
            // convert servo output from -1 to 1 to 0 to 1.
            servo_vector[i] = (0.5f * (servo_output + 1.0f));
            // correct for H1 swashplate type where the servo outputs are not mixed and the servo outputs are 0.5 at neutral.
            if (_swash_type == SWASHPLATE_TYPE_H1 && (i == CH_1 || i == CH_2)) {
                servo_vector[i] -= 0.5f;
            }
        }
    }
    // convert servo output to swashplate output using the inverse of the swash to servo matrix.
    Vector3f swash_vector = _servo_to_swash_matrix * servo_vector;
    float col = swash_vector.x;
    if (_collective_direction == COLLECTIVE_DIRECTION_REVERSED) {
        col = col_ang_per_pwm - (col + (col_min - 1000) * 1e-3) * col_ang_per_pwm + col_ang_min;
    } else {
        col = (col - (col_min - 1000) * 1e-3) * col_ang_per_pwm + col_ang_min;
    }
    // convert swashplate cyclic output to blade pitch angle contribution from cyclic
    float rcyc = cyc_ang_per_pwm * swash_vector.y;
    float pcyc = cyc_ang_per_pwm * swash_vector.z;
    float tcyc = norm(rcyc, pcyc);

    // @LoggerMessage: SWSH
    // @Description: Helicopter swashplate logging
    // @Field: TimeUS: Time since system startup
    // @Field: I: Swashplate instance
    // @Field: Col: Blade pitch angle contribution from collective
    // @Field: TCyc: Total blade pitch angle contribution from cyclic
    // @Field: PCyc: Blade pitch angle contribution from pitch cyclic
    // @Field: RCyc: Blade pitch angle contribution from roll cyclic
    AP::logger().WriteStreaming("SWSH", "TimeUS,I,Col,TCyc,PCyc,RCyc", "s#dddd", "F-0000", "QBffff",
                                AP_HAL::micros64(),
                                _instance,
                                col,
                                tcyc,
                                pcyc,
                                rcyc);
}
#endif
