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

#pragma once

#include <AP_Gripper/AP_Gripper_Servo.h>

#if AP_GRIPPER_SERVO_RATE_ENABLED

// Rate-controlled servo gripper: the servo output drives the gripper
// at a rate (e.g. a continuous-rotation servo) rather than to a
// position, so a hold request returns the output to the neutral PWM
class AP_Gripper_ServoRate : public AP_Gripper_Servo {
public:

    AP_Gripper_ServoRate(struct AP_Gripper::Backend_Config &_config) :
        AP_Gripper_Servo(_config) { }

    // hold the gripper where it is, by commanding a neutral rate
    bool hold() override;
};

#endif  // AP_GRIPPER_SERVO_RATE_ENABLED
