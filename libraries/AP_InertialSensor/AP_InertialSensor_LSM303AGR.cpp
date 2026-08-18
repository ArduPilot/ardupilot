/*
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
/*
  Driver for the accelerometer half of the ST LSM303AGR on SPI. The
  magnetometer half is a separate device on its own chip select, handled by
  AP_Compass_IIS2MDC.

  The part reads over SPI only once CTRL_REG4_A's SPI_ENABLE bit selects the
  3 wire interface, which is why that register is written before the first
  read - see init(). There is no 4 wire mode.

  Datasheet: ST DocID027765 Rev 11
 */

#include <AP_HAL/AP_HAL.h>

#include "AP_InertialSensor_LSM303AGR.h"

#include <utility>

extern const AP_HAL::HAL &hal;

#define OUT_TEMP_L_A                        0x0C
#define OUT_TEMP_H_A                        0x0D
#define WHO_AM_I_A                          0x0F
#define WHO_AM_I_A_LSM303AGR                0x33
#define TEMP_CFG_REG_A                      0x1F
#define CTRL_REG1_A                         0x20
#define CTRL_REG4_A                         0x23
#define STATUS_REG_A                        0x27
#   define STATUS_REG_A_ZYXDA               (0x1 << 3)
#define OUT_X_L_A                           0x28

/*
  1.344 kHz, all three axes, and LPen clear so the output is high resolution -
  ODR[3:0] = 1001, DocID027765 Rev 11 table 35. The rate has to clear the main
  loop: AP_InertialSensor marks an accel unhealthy on any loop that brings no
  new sample. At the 400 Hz setting this part delivered 391 to 393 Hz against
  a 400 Hz loop, so about one loop in fifty failed the pre-arm health check
 */
#define CTRL_REG1_A_VALUE                   0x97
// block data update, +/- 8 g, high resolution, and the 3 wire SPI interface
#define CTRL_REG4_A_VALUE                   0xA9
// TEMP_EN[1:0] set, which is the only combination that enables the sensor
#define TEMP_CFG_REG_A_VALUE                0xC0

// bit 7 selects a read, bit 6 auto-increments the address over a burst
#define LSM303AGR_SPI_READ_FLAG             0xC0

#define LSM303AGR_ACCEL_ODR_HZ              1344

/*
  the poll rate, which is also the rate samples are published at. With the
  output data rate above it every poll finds a new sample, and a 400 Hz main
  loop gets about two
 */
#define LSM303AGR_POLL_HZ                   800
static_assert(LSM303AGR_ACCEL_ODR_HZ > LSM303AGR_POLL_HZ,
              "every poll has to find a new sample");

// 3.90 mg per count at +/- 8 g in high resolution mode
static constexpr float LSM303AGR_ACCEL_SCALE = 3.90f * 0.001f * GRAVITY_MSS;

/*
  the full scale CTRL_REG4_A_VALUE selects, less the half g of headroom the
  other backends leave. This has to track that register: the base class
  default assumes a part that reaches 16 g, which is above anything this one
  can report, so leaving it there means AP_InertialSensor's clip check can
  never fire and a saturated sample reaches the EKF with nothing counted
  against it
 */
static constexpr float LSM303AGR_ACCEL_CLIP_LIMIT = (8.0f - 0.5f) * GRAVITY_MSS;

/*
  the temperature sensor reads one count per degree C - datasheet table 4,
  TSDr - with the eight significant bits in OUT_TEMP_H_A. The datasheet gives
  that slope but never says where the scale is anchored; its characteristics
  are simply quoted at 25 C. So the reference below is the convention the rest
  of this ST family uses rather than something DocID027765 Rev 11 states.

  The reading is uncalibrated either way, so it is worth no more than the
  relative trend it shows.
 */
static constexpr float LSM303AGR_TEMP_REF_C = 25.0f;

/*
  the periodic callback runs at the poll rate and the temperature refreshes at
  the output data rate, so reading it on every hundredth pass is 8 Hz and
  cannot return a sample already seen
 */
#define LSM303AGR_TEMP_DECIMATION           100
static constexpr float LSM303AGR_TEMP_SAMPLE_HZ =
    LSM303AGR_POLL_HZ / float(LSM303AGR_TEMP_DECIMATION);

AP_InertialSensor_LSM303AGR::AP_InertialSensor_LSM303AGR(AP_InertialSensor &imu,
                                                         AP_HAL::OwnPtr<AP_HAL::Device> dev,
                                                         enum Rotation rotation)
    : AP_InertialSensor_Backend(imu)
    , _dev(std::move(dev))
    , _rotation(rotation)
    , _temp_filter(LSM303AGR_TEMP_SAMPLE_HZ, 1)
{
}

AP_InertialSensor_Backend *AP_InertialSensor_LSM303AGR::probe(AP_InertialSensor &imu,
                                                              AP_HAL::OwnPtr<AP_HAL::Device> dev,
                                                              enum Rotation rotation)
{
    if (!dev) {
        return nullptr;
    }

    AP_InertialSensor_LSM303AGR *sensor =
        NEW_NOTHROW AP_InertialSensor_LSM303AGR(imu, std::move(dev), rotation);

    if (!sensor || !sensor->init()) {
        delete sensor;
        return nullptr;
    }

    return sensor;
}

bool AP_InertialSensor_LSM303AGR::init()
{
    WITH_SEMAPHORE(_dev->get_semaphore());

    _dev->set_read_flag(LSM303AGR_SPI_READ_FLAG);

    /*
      this has to come before the first read. The part only drives its output
      pad once SPI_ENABLE selects the 3 wire interface, so until this lands a
      read returns whatever the floating line happens to be. Left unchecked
      like the writes below it: the WHO_AM_I read is what proves it landed
     */
    _dev->write_register(CTRL_REG4_A, CTRL_REG4_A_VALUE);

    uint8_t whoami = 0;
    if (!_dev->read_registers(WHO_AM_I_A, &whoami, 1) ||
        whoami != WHO_AM_I_A_LSM303AGR) {
        return false;
    }

    _dev->setup_checked_registers(3, 20);

    // written again so it joins the checked set, and so the full scale and
    // resolution are settled before the output data rate starts a conversion
    _dev->write_register(CTRL_REG4_A, CTRL_REG4_A_VALUE, true);

    _clip_limit = LSM303AGR_ACCEL_CLIP_LIMIT;

    // the temperature output is only released once CTRL_REG4_A's block data
    // update bit is set, which the value above does, so this follows it
    _dev->write_register(TEMP_CFG_REG_A, TEMP_CFG_REG_A_VALUE, true);

    // this starts the measurements
    _dev->write_register(CTRL_REG1_A, CTRL_REG1_A_VALUE, true);

    /*
      a write is not acknowledged on SPI, so wait for a sample rather than
      assume the two registers above took
     */
    for (uint8_t tries = 0; tries < 5; tries++) {
        hal.scheduler->delay(10);

        uint8_t status = 0;
        if (_dev->read_registers(STATUS_REG_A, &status, 1) &&
            (status & STATUS_REG_A_ZYXDA)) {
            /*
              seed the temperature here instead of leaving it to the periodic
              callback. update() publishes whatever this holds from the first
              call onwards, and the gyro calibration averages the temperature
              it reads when it starts into INS_GYRn_CALTEMP - early enough to
              catch an unseeded zero and halve the figure it records.

              The reading is available by now for the same reason the sample
              above is: the temperature refreshes at the output data rate, and
              the data ready bit says at least one of those cycles has passed
             */
            read_temperature();
            return true;
        }
    }

    return false;
}

/*
  the whole reading is in OUT_TEMP_H_A - the low register carries no
  significant bits - but block data update holds the pair until both have been
  read, so read both
 */
void AP_InertialSensor_LSM303AGR::read_temperature()
{
    static_assert(OUT_TEMP_L_A + 1 == OUT_TEMP_H_A, "temperature read must be contiguous");

    uint8_t traw[2];
    if (_dev->read_registers(OUT_TEMP_L_A, traw, sizeof(traw))) {
        _temperature = _temp_filter.apply(int8_t(traw[1]) + LSM303AGR_TEMP_REF_C);
    }
}

void AP_InertialSensor_LSM303AGR::start()
{
    if (!_imu.register_accel(accel_instance, LSM303AGR_POLL_HZ,
                             _dev->get_bus_id_devtype(DEVTYPE_ACC_LSM303AGR))) {
        return;
    }

    set_accel_orientation(accel_instance, _rotation);

    // slower than the output data rate, so every pass reads the newest sample
    // and the ones the part produced in between are dropped - the FIFO is unused
    _dev->register_periodic_callback(1000000UL / LSM303AGR_POLL_HZ,
                                     FUNCTOR_BIND_MEMBER(&AP_InertialSensor_LSM303AGR::read_sensor, void));
}

void AP_InertialSensor_LSM303AGR::read_sensor()
{
    struct PACKED {
        uint8_t status;
        int16_t x;
        int16_t y;
        int16_t z;
    } data;

    // STATUS_REG_A sits directly below the output registers, so the status and
    // all six data bytes come back in one auto-incrementing burst
    static_assert(STATUS_REG_A + 1 == OUT_X_L_A, "sample read must be contiguous");

    if (!_dev->read_registers(STATUS_REG_A, (uint8_t *)&data, sizeof(data))) {
        return;
    }

    if (data.status & STATUS_REG_A_ZYXDA) {
        /*
          in high resolution mode the output is 12 bits left justified in the
          16, so it needs an arithmetic shift down rather than a scale.

          z is negated because the accelerometer triad as drawn on the
          datasheet (figure 2) is left handed, so the board's rotation cannot
          be reasoned about from the datasheet axes alone
         */
        Vector3f accel(data.x >> 4, data.y >> 4, -(data.z >> 4));
        accel *= LSM303AGR_ACCEL_SCALE;

        _rotate_and_correct_accel(accel_instance, accel);
        // the FIFO is unused and the poll above is not locked to the output
        // rate, so the interval between samples varies
        _notify_new_accel_raw_sample(accel_instance, accel, AP_HAL::micros64());
    }

    if (++_temp_counter >= LSM303AGR_TEMP_DECIMATION) {
        _temp_counter = 0;
        read_temperature();
    }

    AP_HAL::Device::checkreg reg;
    if (!_dev->check_next_register(reg)) {
        log_register_change(_dev->get_bus_id(), reg);
        _inc_accel_error_count(accel_instance);
    }
}

bool AP_InertialSensor_LSM303AGR::update()
{
    update_accel(accel_instance);

    /*
      the gyro sharing this instance number is a separate part with its own
      temperature output, and _imu._temperature holds one figure per instance,
      so whichever backend publishes overwrites the other. This one does it
      because the die it measures is the one this instance's accelerometer is
      on
     */
    _publish_temperature(accel_instance, _temperature);

    return true;
}
