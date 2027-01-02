/*
 *  Copyright (C) 2026 Pixon Technologies Corporation
 *
 *  This program is free software: you can redistribute it and/or modify
 *  it under the terms of the GNU General Public License as published by
 *  the Free Software Foundation, either version 3 of the License, or
 *  (at your option) any later version.
 *
 *  This program is distributed in the hope that it will be useful,
 *  but WITHOUT ANY WARRANTY; without even the implied warranty of
 *  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 *  GNU General Public License for more details.
 *
 *  You should have received a copy of the GNU General Public License
 *  along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */
#pragma once

#include "AP_InertialSensor_config.h"

#if AP_INERTIALSENSOR_I3G4250D_ENABLED

#include <AP_HAL/AP_HAL.h>
#include <AP_HAL/Device.h>

#include "AP_InertialSensor.h"
#include "AP_InertialSensor_Backend.h"

class AP_InertialSensor_I3G4250D : public AP_InertialSensor_Backend
{
public:
    virtual ~AP_InertialSensor_I3G4250D() { }

    static AP_InertialSensor_Backend *probe(AP_InertialSensor &imu,
                                            AP_HAL::OwnPtr<AP_HAL::Device> dev,
                                            enum Rotation rotation);

    void start() override;
    bool update() override;

private:
    AP_InertialSensor_I3G4250D(AP_InertialSensor &imu,
                               AP_HAL::OwnPtr<AP_HAL::Device> dev,
                               enum Rotation rotation);

    bool init();
    void fifo_reset();
    void read_fifo();

    AP_HAL::OwnPtr<AP_HAL::Device> _dev;
    const enum Rotation _rotation;
};

#endif  // AP_INERTIALSENSOR_I3G4250D_ENABLED
