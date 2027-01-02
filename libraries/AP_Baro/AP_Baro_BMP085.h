#pragma once

#include "AP_Baro_config.h"

#if AP_BARO_BMP085_ENABLED

#include "AP_Baro_HALDev.h"

#include <Filter/Filter.h>

#ifndef HAL_BARO_BMP085_I2C_ADDR
#define HAL_BARO_BMP085_I2C_ADDR        (0x77)
#endif

namespace AP_HAL {
    class Device;
    class DigitalSource;
};

class AP_Baro_BMP085 : public AP_Baro_HALDev {
public:

    /* AP_Baro public interface: */
    void update() override;

    static AP_Baro_Backend *probe(AP_HAL::Device &dev) {
        // probe_sensor will have deleted this allocation if it returns nullptr:
        return probe_sensor(NEW_NOTHROW AP_Baro_BMP085(dev));
    }

    DevTypes device_type() const override { return DEVTYPE_BARO_BMP085; }

private:

    using AP_Baro_HALDev::AP_Baro_HALDev;

    bool init() override;

    void _cmd_read_pressure();
    void _cmd_read_temp();
    bool _read_pressure();
    void _read_temp();
    void _calculate();
    bool _data_ready();

    void _timer(void);

    uint16_t _read_prom_word(uint8_t word);
    bool     _read_prom(uint16_t *prom);


    AP_HAL::DigitalSource *_eoc;

    bool _has_sample;

    // Boards with no EOC pin: use times instead
    uint32_t _last_press_read_command_time;
    uint32_t _last_temp_read_command_time;

    // State machine
    uint8_t _state;

    // Internal calibration registers
    int16_t ac1, ac2, ac3, b1, b2, mb, mc, md;
    uint16_t ac4, ac5, ac6;

    int32_t _raw_pressure;
    int32_t _raw_temp;
    int32_t _temp;
    AverageIntegralFilter<int32_t, int32_t, 10> _pressure_filter;

    uint8_t _vers;
    uint8_t _type;
};

#endif  // AP_BARO_BMP085_ENABLED
