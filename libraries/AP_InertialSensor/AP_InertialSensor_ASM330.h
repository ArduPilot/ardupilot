#pragma once

#include <AP_HAL/AP_HAL.h>
#include <AP_HAL/SPIDevice.h>

#include "AP_InertialSensor.h"
#include "AP_InertialSensor_Backend.h"

/* enable debug to see a register dump on startup */
#define AP_INERTIALSENSOR_ASM330_DEBUG_ENABLED 0

class AP_InertialSensor_ASM330 : public AP_InertialSensor_Backend
{
public:
    virtual ~AP_InertialSensor_ASM330() { }
    void start(void) override;
    bool update() override;

#if AP_INERTIALSENSOR_GYRO_NOISE_CHECK_ENABLED
    // the ASM330LHH's typical rate noise density in DocID031239, 0.005 deg/s/sqrt(Hz), times
    // the root of the gyro's 1137Hz cutoff at the 3333Hz ODR in its LPF2 table, LPF1 off
    float expected_gyro_noise_dps() const override {
        return 0.005f * sqrtf(gyro_noise_bandwidth_hz());
    }
    // the gyro's 1137Hz cutoff at the 3333Hz ODR it is set to
    float gyro_noise_bandwidth_hz() const override {
        return 1137.0f;
    }
#endif

    static AP_InertialSensor_Backend *probe(AP_InertialSensor &imu,
                                            AP_HAL::OwnPtr<AP_HAL::Device> dev,
                                            enum Rotation rotation);
private:
    AP_InertialSensor_ASM330(AP_InertialSensor &imu,
                             AP_HAL::OwnPtr<AP_HAL::Device> dev,
                             enum Rotation rotation);

    static AP_InertialSensor_Backend *detect(AP_InertialSensor &imu);

    struct PACKED sensor_raw_data {
        int16_t x;
        int16_t y;
        int16_t z;
    };

    bool init_sensor();
    bool hardware_init();

    uint8_t register_read(uint8_t reg);
    void register_write(uint8_t reg, uint8_t val, bool checked=false);

    bool chip_reset();
    void fifo_reset();

    void common_init();
    void fifo_init();
    void gyro_init();
    void accel_init();

    uint16_t get_count_fifo_unread_data();

    void poll_data();

    void update_transaction_g(struct sensor_raw_data raw_data);
    void update_transaction_x(struct sensor_raw_data raw_data);

    #if AP_INERTIALSENSOR_ASM330_DEBUG_ENABLED
    void dump_registers();
    #endif

    AP_HAL::OwnPtr<AP_HAL::Device> dev;

    // Angular rate sensitivity @ 2000dps is 70.0 mdps/LSB from ASM330LHH DataSheet.
    static constexpr float gyro_scale = (70.0f / 1000.0f) * DEG_TO_RAD;
    // Linear acceleration sensitivity @ 16g is 0.488 mG/LSB from ASM330LHH DataSheet.
    static constexpr float accel_scale = (0.488 / 1000.0f) * GRAVITY_MSS;

    enum Rotation rot;

    float temperature_degc;
    uint8_t temperature_counter;
    LowPassFilter2pFloat temperature_filter{100.0f, 1.0f};
};
