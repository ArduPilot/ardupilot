#pragma once

#include "AP_Baro_config.h"

#if AP_BARO_DPS280_ENABLED

#include "AP_Baro_HALDev.h"

#ifndef HAL_BARO_DPS280_I2C_ADDR
 #define HAL_BARO_DPS280_I2C_ADDR  0x76
#endif
#ifndef HAL_BARO_DPS280_I2C_ADDR2
 #define HAL_BARO_DPS280_I2C_ADDR2 0x77
#endif

namespace AP_HAL {
    class Device;
};

class AP_Baro_DPS280 : public AP_Baro_HALDev {
public:

    /* AP_Baro public interface: */
    void update() override;

    static AP_Baro_Backend *probe(AP_Baro &baro, AP_HAL::Device &dev) {
        // probe_sensor will have deleted this allocation if it returns nullptr:
        return probe_sensor(NEW_NOTHROW AP_Baro_DPS280(dev));
    }

protected:
    using AP_Baro_HALDev::AP_Baro_HALDev;

    bool init() override;
    bool read_calibration(void);
    void timer(void);
    void calculate_PT(int32_t UT, int32_t UP, float &pressure, float &temperature);

    void fix_config_bits16(int16_t &v, uint8_t bits) const;
    void fix_config_bits32(int32_t &v, uint8_t bits) const;
    virtual void set_config_registers(void);
    void check_health();
    virtual DevTypes device_type(void) const { return DEVTYPE_BARO_DPS280; }

    uint8_t instance;

    uint32_t count;
    uint8_t err_count;
    float pressure_sum;
    float temperature_sum;
    float last_temperature;
    bool pending_reset;

    struct dps280_cal {
        int16_t C0;  // 12bit
        int16_t C1;  // 12bit
        int32_t C00; // 20bit
        int32_t C10; // 20bit
        int16_t C01; // 16bit
        int16_t C11; // 16bit
        int16_t C20; // 16bit
        int16_t C21; // 16bit
        int16_t C30; // 16bit
        uint8_t temp_source;
    } calibration;
};

class AP_Baro_DPS310 : public AP_Baro_DPS280 {
    // like DPS280 but workaround for temperature bug
public:
    using AP_Baro_DPS280::AP_Baro_DPS280;
    static AP_Baro_Backend *probe(AP_Baro &baro, AP_HAL::Device &dev) {
        // probe_sensor will have deleted this allocation if it returns nullptr:
        return probe_sensor(NEW_NOTHROW AP_Baro_DPS310(dev));
    }
    DevTypes device_type(void) const override { return DEVTYPE_BARO_DPS310; }
    void set_config_registers() override;
};


#endif  // AP_BARO_DPS280_ENABLED
