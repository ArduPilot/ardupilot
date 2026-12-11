#include "AnalogIn_IIO.h"

#include <AP_HAL/AP_HAL.h>

#include <glob.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

extern const AP_HAL::HAL &hal;

const char* AnalogSource_IIO::analog_sources[] = {
    "in_voltage0_raw",
    "in_voltage1_raw",
    "in_voltage2_raw",
    "in_voltage3_raw",
    "in_voltage4_raw",
    "in_voltage5_raw",
    "in_voltage6_raw",
    "in_voltage7_raw",
};

AnalogSource_IIO::AnalogSource_IIO(int16_t pin, float initial_value, float voltage_scaling) :
    _value(initial_value),
    _sum_value(0),
    _voltage_scaling(voltage_scaling),
    _sum_count(0),
    _pin(pin),
    _pin_fd(-1)
{
    init_pins();
    select_pin();
}

/*
  find the IIO device whose name attribute is AP_HAL_LINUX_ANALOGIN_IIO_NAME.
  On success dir ends with '/' and scale is volts per LSB.
 */
bool AnalogSource_IIO::find_device(char *dir, size_t len, float &scale)
{
#ifndef AP_HAL_LINUX_ANALOGIN_IIO_NAME
    return false;
#else
    const char *want = AP_HAL_LINUX_ANALOGIN_IIO_NAME;
    glob_t g {};
    bool found = false;
    if (glob("/sys/bus/iio/devices/iio:device*", 0, nullptr, &g) == 0) {
        for (size_t i = 0; i < g.gl_pathc && !found; i++) {
            char path[128], name[64] {};
            snprintf(path, sizeof(path), "%s/name", g.gl_pathv[i]);
            FILE *f = fopen(path, "r");
            if (f == nullptr) {
                continue;
            }
            if (fgets(name, sizeof(name), f) != nullptr) {
                name[strcspn(name, "\n")] = '\0';
                if (strcmp(name, want) == 0) {
                    snprintf(dir, len, "%s/", g.gl_pathv[i]);
                    found = true;
                }
            }
            fclose(f);
        }
    }
    globfree(&g);
    if (!found) {
        return false;
    }

    char path[160];
    snprintf(path, sizeof(path), "%sscale", dir);
    FILE *f = fopen(path, "r");
    if (f != nullptr) {
        float s;
        if (fscanf(f, "%f", &s) == 1 && s > 0) {
            scale = s * AP_HAL_LINUX_ANALOGIN_IIO_SCALE_UNIT;
        }
        fclose(f);
    }
    return true;
#endif  // AP_HAL_LINUX_ANALOGIN_IIO_NAME
}

void AnalogSource_IIO::init_pins(void)
{
    static_assert(ARRAY_SIZE(AnalogSource_IIO::analog_sources) == ARRAY_SIZE(fd_analog_sources), "AnalogIn_IIO channels count mismatch");

    char dir[128];
    if (!find_device(dir, sizeof(dir), _voltage_scaling)) {
#ifdef AP_HAL_LINUX_ANALOGIN_IIO_NAME
        // named device not present: leave every channel closed
        for (unsigned int i = 0; i < ARRAY_SIZE(fd_analog_sources); i++) {
            fd_analog_sources[i] = -1;
        }
        return;
#endif
        strncpy(dir, IIO_ANALOG_IN_DIR, sizeof(dir) - 1);
        dir[sizeof(dir) - 1] = '\0';
    }

    char buf[200];
    for (unsigned int i = 0; i < ARRAY_SIZE(AnalogSource_IIO::analog_sources); i++) {
        // Construct the path by appending strings
        strncpy(buf, dir, sizeof(buf) - 1);
        buf[sizeof(buf) - 1] = '\0';
        strncat(buf, AnalogSource_IIO::analog_sources[i], sizeof(buf) - strlen(buf) - 1);

        fd_analog_sources[i] = open(buf, O_RDONLY | O_NONBLOCK | O_CLOEXEC);
    }
}

/*
  selects a different file descriptor among in the fd_analog_sources array
 */
void AnalogSource_IIO::select_pin(void)
{
    if (0 <= _pin && (size_t)_pin < ARRAY_SIZE(fd_analog_sources)) {
        _pin_fd = fd_analog_sources[_pin];
    } else {
        _pin_fd = -1;
    }
}

float AnalogSource_IIO::read_average()
{
    read_latest();
    WITH_SEMAPHORE(_semaphore);

    if (_sum_count == 0) {
        return _value;
    }

    _value = _sum_value / _sum_count;
    _sum_value = 0;
    _sum_count = 0;

    return _value;
}

float AnalogSource_IIO::read_latest()
{
    char sbuf[10];

    if (_pin_fd == -1) {
        _latest = 0;
        return 0;
    }

    memset(sbuf, 0, sizeof(sbuf));
    if (pread(_pin_fd, sbuf, sizeof(sbuf) - 1, 0) < 0) {
        _latest = 0;
        return 0;
    }
    WITH_SEMAPHORE(_semaphore);

    _latest = atoi(sbuf) * _voltage_scaling;
    _sum_value += _latest;
    _sum_count++;

    return _latest;
}

// output is in volts
float AnalogSource_IIO::voltage_average()
{
    return read_average();
}

float AnalogSource_IIO::voltage_latest()
{
    read_latest();
    return _latest;
}

bool AnalogSource_IIO::set_pin(uint8_t pin)
{
    if (_pin == pin) {
        return true;
    }

    WITH_SEMAPHORE(_semaphore);

    _pin = pin;
    _sum_value = 0;
    _sum_count = 0;
    _latest = 0;
    _value = 0;
    select_pin();
    return true;
}

AnalogIn_IIO::AnalogIn_IIO()
{}

void AnalogIn_IIO::init()
{}


AP_HAL::AnalogSource* AnalogIn_IIO::channel(int16_t pin) {
    return NEW_NOTHROW AnalogSource_IIO(pin, 0.0f, AP_HAL_LINUX_ANALOGIN_IIO_VOLTAGE_SCALING);
}
