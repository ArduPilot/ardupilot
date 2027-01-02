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
/*
  Driver for the ST I3G4250D three axis gyroscope on SPI.

  Register compatible with the L3GD20 half of AP_InertialSensor_LSM9DS0, with
  two differences that matter and are called out where they are relied on: the
  output data rates are those of the L3G4200D (100/200/400/800 Hz), and
  CTRL_REG4 has no block data update bit.

  Datasheet: ST DS10938 Rev 3
 */

#include "AP_InertialSensor_I3G4250D.h"

#if AP_INERTIALSENSOR_I3G4250D_ENABLED

#include <AP_HAL/AP_HAL.h>

#include <utility>

extern const AP_HAL::HAL &hal;

#define WHO_AM_I                            0x0F
#define WHO_AM_I_I3G4250D                   0xD3

#define CTRL_REG1                           0x20
#   define CTRL_REG1_DR_800Hz_BW_50Hz       (0xE << 4)
#   define CTRL_REG1_PD                     (0x1 << 3)
#   define CTRL_REG1_ZEN                    (0x1 << 2)
#   define CTRL_REG1_YEN                    (0x1 << 1)
#   define CTRL_REG1_XEN                    (0x1 << 0)
#define CTRL_REG2                           0x21
#define CTRL_REG3                           0x22
#   define CTRL_REG3_I2_DRDY                (0x1 << 3)
#define CTRL_REG4                           0x23
#   define CTRL_REG4_FS_2000DPS             (0x2 << 4)
#define CTRL_REG5                           0x24
#   define CTRL_REG5_FIFO_EN                (0x1 << 6)
#define OUT_X_L                             0x28
#define FIFO_CTRL_REG                       0x2E
#   define FIFO_CTRL_REG_FM_BYPASS          (0x0 << 5)
#   define FIFO_CTRL_REG_FM_STREAM          (0x2 << 5)
#define FIFO_SRC_REG                        0x2F
#   define FIFO_SRC_REG_OVRN                (0x1 << 6)
#   define FIFO_SRC_REG_EMPTY               (0x1 << 5)
#   define FIFO_SRC_REG_FSS_MASK            0x1F

// not in the register map; named only by the note in DS10938 Rev 3
// section 5.2.3, which sets this bit to keep the part in SPI mode
#define I2C_DISABLE_REG                     0x05
#   define I2C_DISABLE                      (0x1 << 5)

/*
  bit 7 of the address selects a read and bit 6 auto-increments the address
  across a burst, so the sample read below issues 0xE8 (DS10938 Rev 3 section
  5.2). The address itself is six bits, which is enough for the whole map
 */
#define I3G4250D_SPI_READ_FLAG              0xC0

// the fastest output data rate the part has (DS10938 Rev 3 table 21)
#define I3G4250D_ODR_HZ                     800

// the most samples taken from the FIFO in one pass. One or two are waiting
// at the poll rate below, so this only matters when catching up
#define I3G4250D_MAX_SAMPLES                8

// the full scale is fixed at +/- 2000 dps, where a digit is 70 mdps
static constexpr float I3G4250D_GYRO_SCALE = 70.0f * 0.001f * DEG_TO_RAD;

AP_InertialSensor_I3G4250D::AP_InertialSensor_I3G4250D(AP_InertialSensor &imu,
                                                       AP_HAL::OwnPtr<AP_HAL::Device> dev,
                                                       enum Rotation rotation)
    : AP_InertialSensor_Backend(imu)
    , _dev(std::move(dev))
    , _rotation(rotation)
{
}

AP_InertialSensor_Backend *AP_InertialSensor_I3G4250D::probe(AP_InertialSensor &imu,
                                                             AP_HAL::OwnPtr<AP_HAL::Device> dev,
                                                             enum Rotation rotation)
{
    if (!dev) {
        return nullptr;
    }

    AP_InertialSensor_I3G4250D *sensor =
        NEW_NOTHROW AP_InertialSensor_I3G4250D(imu, std::move(dev), rotation);

    if (!sensor || !sensor->init()) {
        delete sensor;
        return nullptr;
    }

    return sensor;
}

bool AP_InertialSensor_I3G4250D::init()
{
    WITH_SEMAPHORE(_dev->get_semaphore());

    _dev->set_read_flag(I3G4250D_SPI_READ_FLAG);

    uint8_t whoami = 0;
    if (!_dev->read_registers(WHO_AM_I, &whoami, 1) ||
        whoami != WHO_AM_I_I3G4250D) {
        return false;
    }

    /*
      on a bus shared with other SPI slaves the datasheet gives this
      sequence to keep the part in SPI mode, for a more robust SPI. The
      LSM9DS0 backend does the same for its L3GD20. Read, set the bit, and
      read back
     */
    bool i2c_off = false;
    for (uint8_t tries = 0; tries < 10 && !i2c_off; tries++) {
        uint8_t v = 0;
        uint8_t check = 0;
        i2c_off = _dev->read_registers(I2C_DISABLE_REG, &v, 1) &&
                  _dev->write_register(I2C_DISABLE_REG, v | I2C_DISABLE) &&
                  _dev->read_registers(I2C_DISABLE_REG, &check, 1) &&
                  check == (v | I2C_DISABLE);
    }
    if (!i2c_off) {
        return false;
    }

    _dev->setup_checked_registers(6, 20);

    // 800 Hz output, out of power-down, all three axes on. The BW bits set the
    // cutoff of the second low-pass filter, which CTRL_REG5 below leaves out of
    // the data path, as the LSM9DS0 backend does
    _dev->write_register(CTRL_REG1,
                         CTRL_REG1_DR_800Hz_BW_50Hz |
                         CTRL_REG1_PD |
                         CTRL_REG1_ZEN |
                         CTRL_REG1_YEN |
                         CTRL_REG1_XEN, true);

    // high-pass filter settings at their defaults. The top two bits are a
    // factory value that must not be changed and both boot to zero, so writing
    // zero leaves them alone
    _dev->write_register(CTRL_REG2, 0, true);

    // data ready on DRDY/INT2
    _dev->write_register(CTRL_REG3, CTRL_REG3_I2_DRDY, true);

    // +/- 2000 dps. Bit 7 is block data update on the L3GD20 but a fixed 0
    // here
    _dev->write_register(CTRL_REG4, CTRL_REG4_FS_2000DPS, true);

    // FIFO on, filled ahead of the high-pass filter and the second low-pass
    // filter (HPen = 0, Out_Sel = 00)
    _dev->write_register(CTRL_REG5, CTRL_REG5_FIFO_EN, true);

    fifo_reset();

    /*
      the part boots into power-down and SPI does not acknowledge a write, so
      wait for a sample to reach the FIFO rather than assume the registers
      above took. Registering a gyro that never produces one would present
      itself as a mid-flight IMU failure instead of a sensor that was never
      there
     */
    for (uint8_t tries = 0; tries < 5; tries++) {
        hal.scheduler->delay(10);

        uint8_t fifo_src = 0;
        if (_dev->read_registers(FIFO_SRC_REG, &fifo_src, 1) &&
            !(fifo_src & FIFO_SRC_REG_EMPTY)) {
            return true;
        }
    }

    return false;
}

/*
  passing through bypass mode empties the FIFO. In stream mode it then keeps
  the newest 32 samples
 */
void AP_InertialSensor_I3G4250D::fifo_reset()
{
    _dev->write_register(FIFO_CTRL_REG, FIFO_CTRL_REG_FM_BYPASS);
    _dev->write_register(FIFO_CTRL_REG, FIFO_CTRL_REG_FM_STREAM, true);

    notify_gyro_fifo_reset(gyro_instance);
}

void AP_InertialSensor_I3G4250D::start()
{
    if (!_imu.register_gyro(gyro_instance, I3G4250D_ODR_HZ,
                            _dev->get_bus_id_devtype(DEVTYPE_GYR_I3G4250D))) {
        return;
    }

    set_gyro_orientation(gyro_instance, _rotation);

    _dev->register_periodic_callback(1000000UL / I3G4250D_ODR_HZ,
                                     FUNCTOR_BIND_MEMBER(&AP_InertialSensor_I3G4250D::read_fifo, void));
}

void AP_InertialSensor_I3G4250D::read_fifo()
{
    struct PACKED {
        int16_t x;
        int16_t y;
        int16_t z;
    } data[I3G4250D_MAX_SAMPLES];

    uint8_t fifo_src = 0;
    uint8_t num_samples = 0;

    if (!_dev->read_registers(FIFO_SRC_REG, &fifo_src, 1)) {
        _inc_gyro_error_count(gyro_instance);
        return;
    }

    if (fifo_src & FIFO_SRC_REG_OVRN) {
        // samples have been lost. Expected on the first pass, as the FIFO
        // fills in the 40 ms after init()
        fifo_reset();
    } else if (!(fifo_src & FIFO_SRC_REG_EMPTY)) {
        num_samples = MIN(fifo_src & FIFO_SRC_REG_FSS_MASK, I3G4250D_MAX_SAMPLES);
    }

    // the address wraps from OUT_Z_H back to OUT_X_L, so one burst takes
    // several samples, oldest first (DS10938 Rev 3 section 3.2.4)
    if (num_samples > 0 &&
        !_dev->read_registers(OUT_X_L, (uint8_t *)data, num_samples * sizeof(data[0]))) {
        _inc_gyro_error_count(gyro_instance);
        num_samples = 0;
    }

    for (uint8_t i = 0; i < num_samples; i++) {
        /*
          the axes are published as the part reports them, so the whole
          transform to the body frame is the rotation the board asks for. Note
          that this differs from AP_InertialSensor_LSM9DS0, which negates y and
          z for the register compatible L3GD20 before rotating: a board moving
          between the two backends cannot carry its rotation across unchanged
         */
        Vector3f gyro(data[i].x, data[i].y, data[i].z);
        gyro *= I3G4250D_GYRO_SCALE;

        _rotate_and_correct_gyro(gyro_instance, gyro);
        _notify_new_gyro_raw_sample(gyro_instance, gyro);
    }

    AP_HAL::Device::checkreg reg;
    if (!_dev->check_next_register(reg)) {
        log_register_change(_dev->get_bus_id(), reg);
        _inc_gyro_error_count(gyro_instance);
    }
}

bool AP_InertialSensor_I3G4250D::update()
{
    update_gyro(gyro_instance);

    /*
      this part has a temperature output in OUT_TEMP (0x26) and deliberately
      does not publish it. _imu._temperature holds one figure per instance, so
      on a board that pairs this gyro with a separate accelerometer the two
      backends share an instance number and the second to publish overwrites
      the first. The accelerometer's reading is the better of the two to keep:
      this one is 8 bits with no defined reference point, which is a known
      trait of the L3GD20 family it belongs to.

      AP_InertialSensor_LSM9DS0, an L3GD20 beside an LSM303D, likewise
      publishes only the temperature of its accelerometer half.

      Note what that leaves broken rather than fixed. The base class reads
      _imu.get_temperature(instance) for both the accelerometer and the gyro
      of an instance, so a temperature calibration on this gyro would be
      driven by a different die somewhere else on the board. AP's data model
      assumes gyro[i] and accel[i] are one chip; where they are not, the
      INS_TCALn correction of one of the two follows the wrong die, whichever
      backend publishes.
     */

    return true;
}

#endif  // AP_INERTIALSENSOR_I3G4250D_ENABLED
