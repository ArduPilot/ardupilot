#pragma once
/*
  driver for the invensensev3 range of IMUs
  These are the ICM-4 series of IMUs
 */

#include <stdint.h>

#include <AP_HAL/AP_HAL.h>
#include <AP_HAL/utility/OwnPtr.h>
#include <AP_Math/AP_Math.h>
#include <Filter/LowPassFilter2p.h>

#include "AP_InertialSensor.h"
#include "AP_InertialSensor_Backend.h"

class AP_InertialSensor_Invensensev3 : public AP_InertialSensor_Backend
{
public:
    virtual ~AP_InertialSensor_Invensensev3();

    static AP_InertialSensor_Backend *probe(AP_InertialSensor &imu,
                                            AP_HAL::OwnPtr<AP_HAL::Device> dev,
                                            enum Rotation rotation);

    /* update accel and gyro state */
    bool update() override;
    void accumulate() override;

    void start() override;
    // get a startup banner to output to the GCS
    bool get_output_banner(char* banner, uint8_t banner_len) override;

    enum class Invensensev3_Type : uint8_t {
        ICM40609 = 0, // No HiRes
        ICM42688, // HiRes 19bit
        ICM42605, // No HiRes
        ICM40605, // No HiRes
        IIM42652, // HiRes 19bit
        IIM42653, // HiRes 19bit
        ICM42670, // HiRes 19bit
        ICM45686, // HiRes 20bit
        ICM56686  // HiRes 20bit, ICM-456xy user-bank +4; distinct IREG SRC offsets
    };

    // acclerometers on Invensense sensors will return values up to 32G
    const uint16_t multiplier_accel = INT16_MAX/(32*GRAVITY_MSS);

protected:
    void set_primary(bool _is_primary) override;

private:
    AP_InertialSensor_Invensensev3(AP_InertialSensor &imu,
                                   AP_HAL::OwnPtr<AP_HAL::Device> dev,
                                   enum Rotation rotation);

    /* Initialize sensor*/
    bool hardware_init();
    bool check_whoami();

    void set_filter_and_scaling(void);
    void set_filter_and_scaling_icm42670(void);
    void set_filter_and_scaling_icm456xy(void);
    void fifo_reset();
    uint16_t calculate_fast_sampling_backend_rate(uint16_t base_backend_rate, uint16_t max_backend_rate) const;

    /* Read samples from FIFO */
    void read_fifo();

    bool block_read(uint8_t reg, uint8_t *buf, uint32_t size);
    uint8_t register_read(uint8_t reg);
    void register_write(uint8_t reg, uint8_t val, bool checked=false);

    uint8_t register_read_bank(uint8_t bank, uint8_t reg);
    void register_write_bank(uint8_t bank, uint8_t reg, uint8_t val);
    // map an ICM-456xy register address to the current device. The ICM-56686
    // uses the same programming model but its register block from PWR_MGMT0
    // upwards sits 4 higher; WHO_AM_I and the IREG window are common.
    uint8_t reg456(uint8_t reg) const;

    uint8_t register_read_bank_icm456xy(uint16_t bank_addr, uint16_t reg);
    void register_write_bank_icm456xy(uint16_t bank_addr, uint16_t reg, uint8_t val);

    bool accumulate_samples(const struct FIFOData *data, uint8_t n_samples);
    bool accumulate_highres_samples(const struct FIFODataHighRes *data, uint8_t n_samples);

    // get the gyro backend rate in Hz at which the FIFO is being read
    uint16_t get_gyro_backend_rate_hz() const override {
        return backend_rate_hz;
    }

    // The EKF clamp acts on residual gyro bias after ArduPilot's
    // startup calibration has removed the static ZRO. Residual drift
    // over a flight is therefore dominated by ZRO temperature drift
    // (temp coefficient x in-flight temperature swing). The v3 family
    // has a wide spread in this coefficient, so the override is tiered:
    //
    //   tier  parts                    ZRO drift   limit / init
    //   ----  -----------------------  ----------  ------------------
    //   low   ICM-42688-P, ICM-45686,  0.005/C     radians(2.0) / 1.0
    //         ICM-56686
    //   mid   ICM-42605, ICM-40609-D,  0.01-0.02/C radians(3.0) / 1.5
    //         ICM-42670-P, IIM-42652
    //   none  ICM-40605, IIM-42653,    0.04/C or   base default
    //         (anything else)          unknown     (0.5 rad/s / 2.5)
    //
    // See datasheets DS-000347, DS-000489, DS-000292, DS-000330,
    // DS-000451, DS-000440, DS-000529, DS-000563.
    float gyro_bias_limit_rads() const override;
    float gyro_bias_init_dps() const override;

#if AP_INERTIALSENSOR_GYRO_NOISE_CHECK_ENABLED
    // The raw gyro noise expected at rest is the datasheet's rate noise density times the
    // root of the noise bandwidth: the narrower of the gyro AAF and the UI filter at ODR/4, or
    // on the ICM-456xy, whose UI filter is bypassed at reset and whose AAF's bandwidth is not
    // stated, the Nyquist frequency. Densities in deg/s/sqrt(Hz), at the 4000 dps range the
    // driver sets on the ICM-56686, where 16 and 20 bit samples differ:
    //
    //   ICM-42688-P  0.0028           DS-000347
    //   ICM-42605    0.0038           DS-000292
    //   IIM-42652    0.0038           DS-000440
    //   ICM-45686    0.0038           DS-000577
    //   ICM-40609-D  0.0045           DS-000330
    //   IIM-42653    0.005            DS-000529
    //   ICM-56686    0.0045, 0.0025   DS-000563
    //
    // None is given for the ICM-40605, which has no datasheet to hand, or the ICM-42670-P,
    // whose fixed AAF's bandwidth DS-000451 does not state.
    float expected_gyro_noise_dps() const override;
    float gyro_noise_bandwidth_hz() const override {
        return gyro_noise_bw_hz;
    }

    // the gyro's noise bandwidth as configured, Hz
    uint16_t gyro_noise_bw_hz;
#endif

    // reset FIFO configure1 register
    uint8_t fifo_config1;

    // temp scaling for FIFO temperature
    float temp_sensitivity;
    static constexpr float temp_zero = 25; // degC
    
    const enum Rotation rotation;

    static constexpr float SCALE_RANGE_16BIT = 32768; // 2^15;
    // HiRes support is either 20bit (19bit accel) or 19bit (18bit accel)
    static constexpr float SCALE_RANGE_20BIT = 524288; // 2^19;
    static constexpr float SCALE_RANGE_19BIT = 262144; // 2^18;

    /*
      gyro as 16.4 LSB/DPS at scale factor of +/- 2000dps (FS_SEL==0)
    */
    static constexpr float GYRO_SCALE_2000DPS = radians(1) / (SCALE_RANGE_16BIT / 2000.0);
    /*
      gyro as 8.2 LSB/DPS at scale factor of +/- 4000dps (FS_SEL==0)
    */
    static constexpr float GYRO_SCALE_4000DPS = radians(1) / (SCALE_RANGE_16BIT / 4000.0);
    /*
      highres gyro is always 131 LSB/DPS modified by the data size transmitted
    */
    static constexpr float GYRO_SCALE_HIGHRES_2000DPS = radians(1) / (SCALE_RANGE_20BIT / 2000.0);
    static constexpr float GYRO_SCALE_HIGHRES_4000DPS = radians(1) / (SCALE_RANGE_20BIT / 4000.0);
    /*
      Accel scale 16g (2048 LSB/g)
    */
    static constexpr float ACCEL_SCALE_16G = (GRAVITY_MSS / (SCALE_RANGE_16BIT / 16));
    /*
      Accel scale 32g (1024 LSB/g)
    */
    static constexpr float ACCEL_SCALE_32G = (GRAVITY_MSS / (SCALE_RANGE_16BIT / 32));
    /*
      highres accel is 16384 LSB/g on ICM45686 and ICM56686, and
      8192 LSB/g on all others
    */
    static constexpr float ACCEL_SCALE_HIGHRES_16G = (GRAVITY_MSS / (SCALE_RANGE_20BIT / 16));
    static constexpr float ACCEL_SCALE_HIGHRES_32G = (GRAVITY_MSS / (SCALE_RANGE_20BIT / 32));

    float accel_scale = ACCEL_SCALE_16G;
    float gyro_scale = GYRO_SCALE_2000DPS;

    // are we doing more than 1kHz sampling?
    bool fast_sampling;
#if HAL_INS_HIGHRES_SAMPLE
    bool highres_sampling;
#endif

    // what rate are we generating samples into the backend for gyros and accels?
    uint16_t backend_rate_hz;
    // pre-calculated backend period
    uint32_t backend_period_us;

    AP_HAL::OwnPtr<AP_HAL::Device> dev;
    AP_HAL::Device::PeriodicHandle periodic_handle;

    // which sensor type this is
    enum Invensensev3_Type inv3_type;

    // True only for ICM-45686/56686. Other types (default fifo_reset writes
    // INTF_CONFIG0=0xC0, FIFO_HOLD_LAST_DATA_EN) treat 0x8000 as a real
    // full-scale sample. Set in start() for those types.
    bool fifo_invalid_marker;

    // buffer for fifo read
    void* fifo_buffer;

    float temp_filtered;
    LowPassFilter2pFloat temp_filter;
    uint32_t sampling_rate_hz;
};
