#pragma once

#include "AP_Compass_config.h"

#if AP_COMPASS_LSM9DS1_ENABLED

#include <AP_Common/AP_Common.h>
#include <AP_HAL/AP_HAL.h>
#include <AP_HAL/Device.h>
#include <AP_Math/AP_Math.h>

#include "AP_Compass_Backend.h"

class AP_Compass_LSM9DS1 : public AP_Compass_Backend
{
public:
    static AP_Compass_Backend *probe(AP_HAL::Device &dev,
                                     enum Rotation rotation);

    static constexpr const char *name = "LSM9DS1";

    virtual ~AP_Compass_LSM9DS1() {}

private:
    AP_Compass_LSM9DS1(AP_HAL::Device &dev,
                       enum Rotation rotation);
    bool init();
    bool _check_id(void) WARN_IF_UNUSED;
    bool _configure(void) WARN_IF_UNUSED;
    bool _set_scale(void) WARN_IF_UNUSED;
    void _update(void);

    uint8_t _register_read(uint8_t reg);
    void _register_write(uint8_t reg, uint8_t val);
    void _register_modify(uint8_t reg, uint8_t clearbits, uint8_t setbits);
    bool _block_read(uint8_t reg, uint8_t *buf, uint32_t size) WARN_IF_UNUSED;
    void _dump_registers();

    AP_HAL::Device *_dev;
    float _scaling;
    enum Rotation _rotation;

    struct PACKED sample_regs {
        uint8_t status;
        int16_t val[3];
    };
};

#endif
