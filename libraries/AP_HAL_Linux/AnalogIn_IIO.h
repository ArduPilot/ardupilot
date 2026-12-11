#pragma once

#include "AP_HAL_Linux.h"

#include <fcntl.h>
#include <unistd.h>

#define IIO_ANALOG_IN_COUNT 8
#ifndef IIO_ANALOG_IN_DIR
#define IIO_ANALOG_IN_DIR "/sys/bus/iio/devices/iio:device0/"
#endif

/*
  if set, the IIO device is found by its name attribute (e.g. "dln2-adc")
  instead of IIO_ANALOG_IN_DIR, and raw values are scaled to volts with
  the device's "scale" attribute times AP_HAL_LINUX_ANALOGIN_IIO_SCALE_UNIT
 */

// IIO ABI: scale is millivolts per LSB. Some drivers (dln2-adc) report
// volts per LSB; their boards set this to 1.0
#ifndef AP_HAL_LINUX_ANALOGIN_IIO_SCALE_UNIT
#define AP_HAL_LINUX_ANALOGIN_IIO_SCALE_UNIT 0.001f
#endif

#ifndef AP_HAL_LINUX_ANALOGIN_IIO_VOLTAGE_SCALING
#define AP_HAL_LINUX_ANALOGIN_IIO_VOLTAGE_SCALING 1.0
#endif  // defined(AP_HAL_LINUX_ANALOGIN_IIO_VOLTAGE_SCALING)

class AnalogSource_IIO : public AP_HAL::AnalogSource {
public:
    friend class AnalogIn_IIO;
    AnalogSource_IIO(int16_t pin, float initial_value, float voltage_scaling);
    float read_average() override;
    float read_latest() override;
    bool set_pin(uint8_t p) override;
    float voltage_average() override;
    float voltage_latest() override;
    float voltage_average_ratiometric() override { return voltage_average(); }
private:
    float       _value;
    float       _latest;
    float       _sum_value;
    float       _voltage_scaling;
    uint8_t     _sum_count;
    int16_t     _pin;
    int         _pin_fd;
    int         fd_analog_sources[IIO_ANALOG_IN_COUNT];
    HAL_Semaphore _semaphore;

    void init_pins(void);
    void select_pin(void);

    static const char *analog_sources[];
    static bool find_device(char *dir, size_t len, float &scale);
};

class AnalogIn_IIO : public AP_HAL::AnalogIn {
public:
    AnalogIn_IIO();
    void init() override;
    AP_HAL::AnalogSource* channel(int16_t n) override;

    // we don't yet know how to get the board voltage
    float board_voltage(void) override { return 5.0f; }
};
