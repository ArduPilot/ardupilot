#pragma once

#include "AP_Baro_config.h"

#if AP_BARO_LPS2XH_ENABLED

#include "AP_Baro_HALDev.h"

#define HAL_BARO_LPS25H_I2C_BUS 0

#ifndef HAL_BARO_LPS25H_I2C_ADDR
# define HAL_BARO_LPS25H_I2C_ADDR 0x5D
#endif

namespace AP_HAL {
    class Device;
};

class AP_Baro_LPS2XH : public AP_Baro_HALDev
{
public:
    enum LPS2XH_TYPE {
        BARO_LPS22H = 0,
        BARO_LPS25H = 1,
    };

    using AP_Baro_HALDev::AP_Baro_HALDev;

    /* AP_Baro public interface: */
    void update() override;

    static AP_Baro_Backend *probe(AP_HAL::Device &dev) {
        // probe_sensor will have deleted this allocation if it returns nullptr:
        return probe_sensor(NEW_NOTHROW AP_Baro_LPS2XH(dev));
    }

    static AP_Baro_Backend *probe_InvensenseIMU(AP_HAL::Device &dev, uint8_t imu_address);

    DevTypes device_type() const override { return DEVTYPE_BARO_LPS2XH; }

private:
    virtual ~AP_Baro_LPS2XH(void) {};

    bool init(void) override;
    void _timer(void);
    void _update_temperature(void);
    void _update_pressure(void);
    bool _imu_i2c_init(uint8_t imu_address);

    bool _check_whoami(void);

    float _pressure_sum;
    uint32_t _pressure_count;
    float _temperature;

    uint32_t CallTime = 0;

    enum LPS2XH_TYPE _lps2xh_type;
};

#endif  // AP_BARO_LPS2XH_ENABLED
