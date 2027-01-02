#pragma once

#include "AP_Baro_config.h"

#if AP_BARO_ICP101XX_ENABLED

#include "AP_Baro_HALDev.h"

class AP_Baro_ICP101XX : public AP_Baro_HALDev
{
public:
    void update() override;

    static AP_Baro_Backend *probe(AP_HAL::Device &dev) {
        // probe_sensor will have deleted this allocation if it returns nullptr:
        return probe_sensor(NEW_NOTHROW AP_Baro_ICP101XX(dev));
    }

    DevTypes device_type() const override { return DEVTYPE_BARO_ICP101XX; }

private:
    using AP_Baro_HALDev::AP_Baro_HALDev;

    bool init() override;
    bool send_cmd16(uint16_t cmd);
    bool read_measure_results(uint8_t *buf, uint8_t len);
    bool read_response(uint16_t cmd, uint8_t *buf, uint8_t len);
    bool send_command(uint16_t cmd);
    bool send_command(uint16_t cmd, uint8_t *data, uint8_t len);
    int8_t cal_crc(uint8_t seed, uint8_t data);
    bool start_measure(uint16_t mode);
    bool read_calibration_data(void);
    void convert_data(uint32_t Praw, uint32_t Traw);
    void calculate_conversion_constants(const float p_Pa[3], const float p_LUT[3],
                                        float &A, float &B, float &C);
    float get_pressure(uint32_t p_LSB, uint32_t T_LSB);
    void timer(void);
    
    // calibration data
    int16_t sensor_constants[4];

    // time last read command was sent
    uint32_t last_measure_us;

    // accumulation structure, protected by _sem
    struct {
        float tsum;
        float psum;
        uint32_t count;
    } accum;

    // conversion constants. Thanks to invensense for including python
    // sample code in the datasheet!
    const float p_Pa_calib[3] = {45000.0, 80000.0, 105000.0};
    const float LUT_lower = 3.5 * (1U<<20);
    const float LUT_upper = 11.5 * (1U<<20);
    const float quadr_factor = 1 / 16777216.0;
    const float offst_factor = 2048.0;
    uint32_t measure_interval = 0;
};

#endif  // AP_BARO_ICP101XX_ENABLED
