/*
 * This file is free software: you can redistribute it and/or modify it
 * under the terms of the GNU General Public License as published by the
 * Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This file is distributed in the hope that it will be useful, but
 * WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License along
 * with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

#include <utility>
#include <AP_HAL/AP_HAL.h>
#include <AP_Math/AP_Math.h>
#include <AP_HAL/utility/sparse-endian.h>

#include "AP_InertialSensor_ADIS16607.h"

#if defined(ADIS16607_SYNC_INPUT_CLOCK_HZ)
#if (ADIS16607_SYNC_INPUT_CLOCK_HZ < 1000) || (ADIS16607_SYNC_INPUT_CLOCK_HZ > 8000)
#error "Invalid ADIS16607 sync input clock range!"
#endif

#ifndef ADIS16607_SYNC_INPUT_BITMASK
#error "Use ADIS16607_SYNC_INPUT_BITMASK macro to define sync clock IMU instances."
#endif

#else
#if defined(ADIS16607_SYNC_INPUT_BITMASK)
#error "Use ADIS16607_SYNC_INPUT_CLOCK_HZ macro to define sync clock frequency."
#endif  // defined(ADIS16607_SYNC_INPUT_BITMASK)
#endif  // defined(ADIS16607_SYNC_INPUT_CLOCK_HZ)

/*
  device registers
 */
#define REG_DEV_ID              0x00
#define DEV_ID_16607            0x6000

#define REG_REV_ID              0x01

#define REG_DIAG_STAT           0x05
// FAULT_GYRO, FAULT_XL, FAULT_PWR, FAULT_DIGITAL, FAULT_BL and FAULT_FW.
// Bit 0 (FIFO_THRESH_MET) is not a fault, bits 1 and 2 concern the sync input.
#define DIAG_STAT_FAULT_MASK    0x3F00U

#define REG_FIFO_DATA           0x29
#define REG_FIFO_CH_INDEX       0x2A
#define REG_FIFO_WORD_CNT       0x2B
#define REG_WRITE_LOCK          0x2D
#define REG_USER_GPIO_CFG1      0x2F
#define REG_SPI_FULLDUPLEX_KEY  0x31
#define REG_SPI_HALFDUPLEX_KEY  0x32

#define REG_USER_DATA_CFG               0x34
#define USER_DATA_CFG_X_ACCEL_EN        (1U<<0)
#define USER_DATA_CFG_Y_ACCEL_EN        (1U<<1)
#define USER_DATA_CFG_Z_ACCEL_EN        (1U<<2)
#define USER_DATA_CFG_X_GYRO_EN         (1U<<3)
#define USER_DATA_CFG_Y_GYRO_EN         (1U<<4)
#define USER_DATA_CFG_Z_GYRO_EN         (1U<<5)
#define USER_DATA_CFG_TEMPERATURE_EN    (1U<<12)
#define USER_DATA_CFG_TIME_STAMP_EN     (1U<<13)
#define USER_DATA_CFG_DATA_CNTR_EN      (1U<<14)
#define USER_DATA_CFG_WORD_SIZE_16      (0U<<15)
#define USER_DATA_CFG_WORD_SIZE_32      (1U<<15)

#define REG_USER_FIFO_CFG               0x35
#define USER_FIFO_CFG_CLEAR_FIFO_B      (1U<<15)

#define REG_SOFT_RESET          0x36
#define REG_MSC_CTRL            0x39

#define REG_DEC_RATE            0x3A
#define DEC_RATE_9560HZ         0
#define DEC_RATE_4780HZ         1
#define DEC_RATE_3186HZ         2
#define DEC_RATE_2390HZ         3
#define DEC_RATE_1912HZ         4
#define DEC_RATE_1195HZ         7

#define REG_MODEL_ID            0x41
#define MODEL_ID_16607_2        0x17B8  // ±480°/sec gyro
#define MODEL_ID_16607_3        0x17B9  // ±2000°/sec gyro

#define REG_DIGITAL_STATUS      0x4E

#define ADIS16607_FIFO_BUFFER_LEN   4
#define ADIS16607_FIFO_THRESHOLD    0x400U
#define ADIS16607_FIFO_CHANNEL_MAX_INDEX 28 // Data Counter Data
#define ADIS16607_FIFO_MAX_WORDS    1024U
// A full FIFO overwrites its oldest words. Normally it holds a few samples;
// a backlog of more than half of it means the callback was delayed, and the
// FIFO may overflow while it is being read.
#define ADIS16607_FIFO_BACKLOG_WORDS (ADIS16607_FIFO_MAX_WORDS / 2)
// bits [7:0] of the *_LOW data words are always zero
#define ADIS16607_LOW_WORD_ZERO_MASK 0x00FFU
#define ADIS16607_DIAG_CHECK_MS     50
// longer than one main loop period at the lowest loop rate (50 Hz)
#define ADIS16607_LOOP_STALL_MS     40

extern const AP_HAL::HAL& hal;

AP_InertialSensor_ADIS16607::AP_InertialSensor_ADIS16607(AP_InertialSensor &imu,
                                                         AP_HAL::OwnPtr<AP_HAL::Device> _dev,
                                                         enum Rotation _rotation)
    : AP_InertialSensor_Backend(imu)
    , dev(std::move(_dev))
    , rotation(_rotation)
{
}

AP_InertialSensor_ADIS16607::~AP_InertialSensor_ADIS16607()
{
    if (fifo_buffer != nullptr) {
        hal.util->free_type(fifo_buffer, ADIS16607_FIFO_BUFFER_LEN * ADIS16607_FIFO_SAMPLE_SIZE + 2, AP_HAL::Util::MEM_DMA_SAFE);
    }
}

AP_InertialSensor_Backend *
AP_InertialSensor_ADIS16607::probe(AP_InertialSensor &imu,
                                   AP_HAL::OwnPtr<AP_HAL::Device> dev,
                                   enum Rotation rotation)
{
    if (!dev) {
        return nullptr;
    }
    AP_InertialSensor_ADIS16607 *sensor = NEW_NOTHROW AP_InertialSensor_ADIS16607(imu, std::move(dev), rotation);

    if (!sensor || !sensor->init()) {
        delete sensor;
        return nullptr;
    }

    return sensor;
}

void AP_InertialSensor_ADIS16607::start()
{
    // pre-fetch instance numbers for checking fast sampling settings
    if (!_imu.get_gyro_instance(gyro_instance) || !_imu.get_accel_instance(accel_instance)) {
        return;
    }

    backend_rate_hz = 1000;
    if (enable_fast_sampling(accel_instance) && (get_fast_sampling_rate() > 1) && (dev->bus_type() == AP_HAL::Device::BUS_TYPE_SPI)) {
        // constrain the gyro rate to be at least the loop rate
        uint8_t loop_limit = 1;
        if (get_loop_rate_hz() > 1000) {
            loop_limit = 2;
        }
        if (get_loop_rate_hz() > 2000) {
            loop_limit = 4;
        }
        // constrain the gyro rate to be a 2^N multiple
        uint8_t fast_sampling_rate = constrain_int16(get_fast_sampling_rate(), loop_limit, 8);
        backend_rate_hz *= fast_sampling_rate;
    }

    uint16_t gpio_cfg1 = 0x0000;
#if defined (ADIS16607_SYNC_INPUT_CLOCK_HZ) && defined (ADIS16607_SYNC_INPUT_BITMASK)
    if (ADIS16607_SYNC_INPUT_BITMASK & (1U << accel_instance)) {
        calc_sample_and_dec_rate();

        // Configure GPIO2 as SYNC
        gpio_cfg1 = 0x0040;
    } else
#endif
    {
        switch (backend_rate_hz) {
        case 2000:
            expected_sample_rate_hz = 2390;
            dec_rate = DEC_RATE_2390HZ;
            break;
        case 4000:
            expected_sample_rate_hz = 4780;
            dec_rate = DEC_RATE_4780HZ;
            break;
        case 8000:
            expected_sample_rate_hz = 9560;
            dec_rate = DEC_RATE_9560HZ;
            break;
        default:
            expected_sample_rate_hz = 1195;
            dec_rate = DEC_RATE_1195HZ;
            break;
        }
    }

    if (!_imu.register_accel(accel_instance, expected_sample_rate_hz, dev->get_bus_id_devtype(DEVTYPE_INS_ADIS16607)) ||
        !_imu.register_gyro(gyro_instance, expected_sample_rate_hz, dev->get_bus_id_devtype(DEVTYPE_INS_ADIS16607))) {
        return;
    }

    {
        WITH_SEMAPHORE(dev->get_semaphore());

        // Enable SPI Writes to Register Map
        write_reg16(REG_WRITE_LOCK, 0xAAAA, false);
        write_reg16(REG_WRITE_LOCK, 0x5555, false);

        // Configure GPIO pins
        const bool gpio_cfg_ok = write_reg16(REG_USER_GPIO_CFG1, gpio_cfg1, true);

        /**
         * Bring rate down
         * The actual decimation rate, D, is the DEC_RATE+1. Note that when changing the decimation rate, it is
         * recommended to first reset DEC_RATE to 0x000 before entering the new value. This
         * allows the decimation accumulator to reset.
         */
        const bool rate_ok = write_reg16(REG_DEC_RATE, 0, true) && write_reg16(REG_DEC_RATE, dec_rate, true);

        // discard samples taken at the old rate
        write_reg16(REG_USER_FIFO_CFG, USER_FIFO_CFG_CLEAR_FIFO_B | (ADIS16607_FIFO_THRESHOLD << 0), false);

        // Write lock
        write_reg16(REG_WRITE_LOCK, 0x5555, false);
        write_reg16(REG_WRITE_LOCK, 0xAAAA, false);

        if (!rate_ok || !gpio_cfg_ok) {
            DEV_PRINTF("ADIS16607: Rate/GPIO config error\n");
            return;
        }

        uint16_t value;
        if (!read_reg16(REG_WRITE_LOCK, value) || value != 1U) {
            DEV_PRINTF("ADIS16607: Register lock failed\n");
            return;
        }

        // Read DIAG_STAT twice to ensure clearing possible false errors. A
        // failed read is not a fault: the IMU is already registered, and
        // check_diag_stat() keeps checking once it is sampling.
        if (read_reg16(REG_DIAG_STAT, value) && value != 0x0000 &&
            read_reg16(REG_DIAG_STAT, value) && value != 0x0000) {
            DEV_PRINTF("ADIS16607: Diag status error\n");
            return;
        }
    }

    // setup sensor rotations from probe()
    set_gyro_orientation(gyro_instance, rotation);
    set_accel_orientation(accel_instance, rotation);

    fifo_buffer = hal.util->malloc_type(ADIS16607_FIFO_BUFFER_LEN * ADIS16607_FIFO_SAMPLE_SIZE + 2, AP_HAL::Util::MEM_DMA_SAFE);

    if (fifo_buffer == nullptr) {
        AP_HAL::panic("ADIS16607: Unable to allocate FIFO buffer");
    }

    periodic_handle = dev->register_periodic_callback((1000000UL / backend_rate_hz),
                                                      FUNCTOR_BIND_MEMBER(&AP_InertialSensor_ADIS16607::read_sensor_fifo, void));
}

#if defined (ADIS16607_SYNC_INPUT_CLOCK_HZ) && defined (ADIS16607_SYNC_INPUT_BITMASK)
/**
 * @brief Calculate the DEC_RATE and expected_sample_rate_hz parameters
 *        when using an external synchronization clock.
 */
void AP_InertialSensor_ADIS16607::calc_sample_and_dec_rate()
{
    const uint16_t sync_clk = ADIS16607_SYNC_INPUT_CLOCK_HZ;

    if (backend_rate_hz >= sync_clk) {
        dec_rate = 0;
        expected_sample_rate_hz = sync_clk;
    } else {
        int16_t min_error = INT16_MAX;
        for (uint8_t i = 0; i < 9; i++) {
            uint16_t error_abs = abs((sync_clk / (i + 1)) - backend_rate_hz);
            if (error_abs < min_error) {
                min_error = error_abs;
                dec_rate = i;
                expected_sample_rate_hz = (uint16_t)(sync_clk / (i + 1));
            } else {
                break;
            }
        }
    }
}
#endif

/**
 * @brief Check dev ID
 */
bool AP_InertialSensor_ADIS16607::check_dev_id()
{
    // Lock the SPI mode
    write_reg16(REG_SPI_HALFDUPLEX_KEY, 0xB4B4, false);

    uint16_t dev_id;
    if (!read_reg16(REG_DEV_ID, dev_id) || dev_id != DEV_ID_16607) {
        return false;
    }

    accel_scale = GRAVITY_MSS / 200000.0f;  // Accel: Dynamic Range ±40g. 24-bit data format 200000.0 LSB/g
    _clip_limit = 39.5f * GRAVITY_MSS;

    return true;
}

bool AP_InertialSensor_ADIS16607::init()
{
    WITH_SEMAPHORE(dev->get_semaphore());

    uint8_t tries = 5;
    do {
        // Enable SPI Writes to Register Map 
        write_reg16(REG_WRITE_LOCK, 0xAAAA, false);
        write_reg16(REG_WRITE_LOCK, 0x5555, false);
        // Perform software reset
        write_reg16(REG_SOFT_RESET, 0x01);
        // Wait 200 ms for part to come out of reset and bootloader to complete.
        hal.scheduler->delay(200);
    } while (!check_dev_id() && --tries);

    if (tries == 0) {
        return false;
    }

    /**
     * Ensure that the "BOOTLOAD_BUSY" bit (Bit 0) is low
     * Otherwise, REG_DIAG_STAT may not be able to be cleared in some case.
     */
    uint16_t value;
    tries = 10;
    while ((!read_reg16(REG_DIGITAL_STATUS, value) || (value & 0x01)) && --tries) {
        hal.scheduler->delay(10);
    }

    if (tries == 0) {
        return false;
    }

    // DEV_ID is the same for all models, MODEL_ID gives the gyro range
    uint16_t model_id;
    if (!read_reg16(REG_MODEL_ID, model_id)) {
        return false;
    }
    switch (model_id) {
    case MODEL_ID_16607_2:
        gyro_scale = radians(1.0 / 16000.0);    // Gyro: ADIS16607-2, ±480°/sec, 24-bit data format 16000.0 LSB/°/sec
        break;
    case MODEL_ID_16607_3:
        gyro_scale = radians(1.0 / 4000.0);     // Gyro: ADIS16607-3, ±2000°/sec, 24-bit data format 4000.0 LSB/°/sec
        break;
    default:
        // an unknown gyro range would give wrongly scaled rates
        DEV_PRINTF("ADIS16607: unsupported MODEL_ID 0x%04x\n", unsigned(model_id));
        return false;
    }

    // Ensure DIAG_STAT is 0x0000 for clear possible false errors
    tries = 10;
    while ((!read_reg16(REG_DIAG_STAT, value) || value != 0x0000) && --tries) {
        hal.scheduler->delay(10);
    }

    if (tries == 0) {
        return false;
    }

    // Ensure again that the "BOOTLOAD_BUSY" bit (Bit 0) is low
    tries = 10;
    while ((!read_reg16(REG_DIGITAL_STATUS, value) || (value & 0x01)) && --tries) {
        hal.scheduler->delay(10);
    }

    if (tries == 0) {
        return false;
    }

    // Init USER_DATA_CFG register if we use burst read mode
    const uint16_t user_data_cfg = USER_DATA_CFG_X_ACCEL_EN | USER_DATA_CFG_Y_ACCEL_EN | USER_DATA_CFG_Z_ACCEL_EN |
                                   USER_DATA_CFG_X_GYRO_EN | USER_DATA_CFG_Y_GYRO_EN | USER_DATA_CFG_Z_GYRO_EN |
                                   USER_DATA_CFG_TEMPERATURE_EN | USER_DATA_CFG_DATA_CNTR_EN | USER_DATA_CFG_WORD_SIZE_32;

    if (!write_reg16(REG_USER_DATA_CFG, user_data_cfg, true)) {
        return false;
    }

    // Filter BW. fC=500Hz.
    if (!write_reg16(REG_MSC_CTRL, 0x100, true)) {
        return false;
    }

    // Clear FIFO data
    if (!write_reg16(REG_USER_FIFO_CFG, USER_FIFO_CFG_CLEAR_FIFO_B | (ADIS16607_FIFO_THRESHOLD << 0), false)) {
        return false;
    }

    // Write lock
    write_reg16(REG_WRITE_LOCK, 0x5555, false);
    write_reg16(REG_WRITE_LOCK, 0xAAAA, false);

    if (!read_reg16(REG_WRITE_LOCK, value) || value != 1U) {
        return false;
    }

    // If DIAG_STAT is not 0x0000, read twice.
    if (!read_reg16(REG_DIAG_STAT, value) || value != 0x0000) {
        if (!read_reg16(REG_DIAG_STAT, value) || value != 0x0000) {
            return false;
        }
    }

    dev->set_speed(AP_HAL::Device::SPEED_HIGH);

    return true;
}

/**
 * @brief Read a 16 bit register value, false if the SPI transfer failed
 */
bool AP_InertialSensor_ADIS16607::read_reg16(uint8_t regnum, uint16_t &value) const
{
    uint8_t seq[4] = {0};

    seq[0] = (regnum | 0x80);
    if (!dev->transfer(&seq[0], 1, &seq[1], 3)) {
        return false;
    }
    value = (seq[2]<<8U) | seq[3];

    return true;
}

/**
 * @brief Write a 16 bit register value
 */
bool AP_InertialSensor_ADIS16607::write_reg16(uint8_t regnum, uint16_t value, bool confirm) const
{
    const uint8_t retries = 8;
    uint8_t seq[3] = {0};

    for (uint8_t i = 0; i < retries; i++) {
        seq[0] = regnum;
        seq[1] = (value>>8) & 0xFF;
        seq[2] = value & 0xFF;
        dev->transfer(seq, sizeof(seq), nullptr, 0);

        uint16_t readback;
        if (!confirm || (read_reg16(regnum, readback) && readback == value)) {
            return true;
        }
    }

    return false;
}

/**
 * @brief Clear the FIFO and resynchronise to its sample blocks
 */
void AP_InertialSensor_ADIS16607::reset_fifo(void)
{
    // Write unlock
    write_reg16(REG_WRITE_LOCK, 0xAAAA, false);
    write_reg16(REG_WRITE_LOCK, 0x5555, false);
    write_reg16(REG_USER_FIFO_CFG, USER_FIFO_CFG_CLEAR_FIFO_B | (ADIS16607_FIFO_THRESHOLD << 0));
    // Write lock
    write_reg16(REG_WRITE_LOCK, 0x5555, false);
    write_reg16(REG_WRITE_LOCK, 0xAAAA, false);
    need_sync = true;
}

/**
 * @brief Handle a rejected sample: a corrupt read is counted, an overflow is not
 * @param backlog the FIFO held a backlog when this read started
 */
void AP_InertialSensor_ADIS16607::handle_corrupt_data(bool backlog)
{
    if (backlog) {
        // the FIFO overwrote its oldest words while being read
        reset_fifo();
        return;
    }
    _inc_accel_error_count(accel_instance);
    _inc_gyro_error_count(gyro_instance);
    need_sync = true;
}

/**
 * @brief Check DIAG_STAT for sensor faults
 */
void AP_InertialSensor_ADIS16607::check_diag_stat(void)
{
    // DIAG_STAT is cleared on read, so a fault flag on two consecutive
    // reads means the fault is still present. A single flag is taken as
    // transient, like the double read at startup.
    uint16_t diag_stat;
    if (!read_reg16(REG_DIAG_STAT, diag_stat)) {
        // a failed read says nothing about the sensor: keep the current state
        return;
    }
    const uint16_t faults = diag_stat & DIAG_STAT_FAULT_MASK;
    const bool fault = (faults != 0) && (last_diag_faults != 0);
    if (fault && !sensor_fault) {
        // count each fault period once
        _inc_accel_error_count(accel_instance);
        _inc_gyro_error_count(gyro_instance);
    }
    sensor_fault = fault;
    last_diag_faults = faults;
}

/**
 * @brief Check if another IMU can be used while this one reports a fault
 */
bool AP_InertialSensor_ADIS16607::other_imu_usable(void) const
{
    // The main loop updates the health of the other IMUs, but it waits in
    // wait_for_sample() until some IMU publishes. If it has stopped, the
    // others have stopped too and their health is out of date.
    if (AP_HAL::millis() - last_update_ms > ADIS16607_LOOP_STALL_MS) {
        return false;
    }

    bool gyro_usable = false;
    bool accel_usable = false;
    for (uint8_t i = 0; i < INS_MAX_INSTANCES; i++) {
        gyro_usable |= (i != gyro_instance) && _imu.use_gyro(i);
        accel_usable |= (i != accel_instance) && _imu.use_accel(i);
    }
    return gyro_usable && accel_usable;
}

/**
 * @brief Check and publish FIFO samples
 * @return false if a sample is corrupt; it and the rest of the block are dropped
 */
bool AP_InertialSensor_ADIS16607::accumulate_samples(const adis_fifo_data *fifo, const uint8_t num)
{
    for (uint8_t i = 0; i < num; i++) {
        const adis_fifo_data &data = fifo[i];

        // The low 8 bits of each *_LOW word are always zero. Anything else
        // means a corrupt transfer (no CRC in half-duplex SPI mode) or a
        // read that is not aligned to the sample block.
        const uint16_t low_words = be16toh(data.ax_low) | be16toh(data.ay_low) | be16toh(data.az_low) |
                                   be16toh(data.gx_low) | be16toh(data.gy_low) | be16toh(data.gz_low);
        if ((low_words & ADIS16607_LOW_WORD_ZERO_MASK) != 0) {
            return false;
        }

        // DATA_CNTR increments once per output sample. The FIFO is only
        // discontinuous after a reset or resync (done_first_read is cleared
        // then), so a gap here means corrupt or misaligned data.
        const uint16_t data_counter = be16toh(data.counter);
        if (done_first_read && (uint16_t(last_counter + 1) != data_counter)) {
            return false;
        }
        done_first_read = true;
        last_counter = data_counter;

        if (sensor_fault && other_imu_usable()) {
            // DIAG_STAT reports a fault: keep draining the FIFO but do not
            // publish, so the frontend sees this sensor as unhealthy. The
            // last usable IMU has to publish or the main loop would stop.
            continue;
        }

        Vector3f accel{float(accel_scale * (int32_t((be16toh(data.ax_high) << 16) | be16toh(data.ax_low)) >> 8)),
                    float(accel_scale * (int32_t((be16toh(data.ay_high) << 16) | be16toh(data.ay_low)) >> 8)),
                    float(accel_scale * (int32_t((be16toh(data.az_high) << 16) | be16toh(data.az_low)) >> 8))};
        Vector3f gyro{float(gyro_scale * (int32_t((be16toh(data.gx_high) << 16) | be16toh(data.gx_low)) >> 8)),
                    float(gyro_scale * (int32_t((be16toh(data.gy_high) << 16) | be16toh(data.gy_low)) >> 8)),
                    float(gyro_scale * (int32_t((be16toh(data.gz_high) << 16) | be16toh(data.gz_low)) >> 8))};

        _rotate_and_correct_accel(accel_instance, accel);
        _notify_new_accel_raw_sample(accel_instance, accel);

        _rotate_and_correct_gyro(gyro_instance, gyro);
        _notify_new_gyro_raw_sample(gyro_instance, gyro);

        temp_sum += float(int16_t(be16toh(data.temp)) * 0.005f) + 25.0f;
        temp_count++;

        // Publish average temperature at about 20Hz.
        if (temp_count == 50) {
            _publish_temperature(accel_instance, temp_sum/temp_count);
            temp_sum = 0;
            temp_count = 0;
        }
    }

    return true;
}

/**
 * @brief Read the sensor FIFO value
 */
void AP_InertialSensor_ADIS16607::read_sensor_fifo(void)
{
    const uint32_t now_ms = AP_HAL::millis();
    if (now_ms - last_diag_check_ms >= ADIS16607_DIAG_CHECK_MS) {
        last_diag_check_ms = now_ms;
        check_diag_stat();
    }

    uint16_t fifo_word_num;
    if (!read_reg16(REG_FIFO_WORD_CNT, fifo_word_num)) {
        return;
    }

    if (fifo_word_num > ADIS16607_FIFO_MAX_WORDS) {
        // Bits [15:11] are reserved and the FIFO holds 1024 words, so the
        // read is corrupt (e.g. DOUT stuck high reads 0xFFFF)
        handle_corrupt_data(false);
        return;
    }

    if (fifo_word_num < WORD_PER_SAMPLE) {
        return;
    }

    if (fifo_word_num == ADIS16607_FIFO_MAX_WORDS) {
        // FIFO full, data may be discontinuous. Reset FIFO
        reset_fifo();
        return;
    }

    const bool backlog = fifo_word_num > ADIS16607_FIFO_BACKLOG_WORDS;

    uint8_t *buffer = (uint8_t *)fifo_buffer;

    if (need_sync) {
        // samples are lost while resyncing, DATA_CNTR starts again
        done_first_read = false;

        uint16_t val;
        uint16_t ch;
        if (!read_reg16(REG_FIFO_DATA, val) || !read_reg16(REG_FIFO_CH_INDEX, ch)) {
            return;
        }
        fifo_word_num--;

        if (ch == 0) {
            // Read one block of FIFO data
            buffer[0] = REG_FIFO_DATA | 0x80;
            memset(&buffer[1], 0, (ADIS16607_FIFO_SAMPLE_SIZE - 1));
            if (!dev->transfer_fullduplex(buffer, ADIS16607_FIFO_SAMPLE_SIZE)) {
                return;
            }
            buffer[0] = uint8_t(val >> 8);
            buffer[1] = uint8_t(val & 0xFF);
            need_sync = false;
            if (!accumulate_samples((adis_fifo_data *)&buffer[0], 1)) {
                handle_corrupt_data(backlog);
                return;
            }
            fifo_word_num -= (WORD_PER_SAMPLE - 1);
        } else if (ch == ADIS16607_FIFO_CHANNEL_MAX_INDEX) {
            need_sync = false;
        } else {
            // Read to end of FIFO block (data discarded; the read advances the FIFO)
            while (fifo_word_num != 0) {
                if (!read_reg16(REG_FIFO_DATA, val) || !read_reg16(REG_FIFO_CH_INDEX, ch)) {
                    return;
                }
                fifo_word_num--;
                if (ch == ADIS16607_FIFO_CHANNEL_MAX_INDEX) {
                    need_sync = false;
                    break;
                }
            }
        }
    }

    uint16_t total_block = fifo_word_num / WORD_PER_SAMPLE;
    while (total_block) {
        const uint16_t read_block = MIN(total_block, ADIS16607_FIFO_BUFFER_LEN);
        buffer[0] = REG_FIFO_DATA | 0x80;
        memset(&buffer[1], 0, (read_block * ADIS16607_FIFO_SAMPLE_SIZE + 1));

        if (!dev->transfer_fullduplex(buffer, (read_block * ADIS16607_FIFO_SAMPLE_SIZE + 2))) {
            need_sync = true;
            return;
        }

        if (!accumulate_samples((adis_fifo_data *)&buffer[2], read_block)) {
            handle_corrupt_data(backlog);
            return;
        }
        total_block -= read_block;
    }
}

bool AP_InertialSensor_ADIS16607::update()
{
    last_update_ms = AP_HAL::millis();
    update_accel(accel_instance);
    update_gyro(gyro_instance);
    return true;
}
