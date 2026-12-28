#pragma once

#include "AP_Mins50_config.h"

#if AP_MINS50_ENABLED
namespace AP_HAL {
    class UARTDriver;
}
#include <AP_Common/AP_Common.h>

class AP_Mins50 {
public:
    AP_Mins50();

    CLASS_NO_COPY(AP_Mins50);

    static AP_Mins50 *get_singleton();

    void init();
    void update();

    bool is_serial_connected() const;
    void capture_yaw_reference();

private:
    enum class State : uint8_t {
        IDLE,
        WAIT_READ,
    };

    void send_read_yaw();
    void read_yaw_reply();
    void publish_yaw(uint16_t raw);

    AP_HAL::UARTDriver *_uart;
    State _state;
    uint32_t _sent_ms;
    uint8_t _buf[8];
    uint8_t _buf_len;
    bool _ref_pending;
    bool _relative_valid;
    float _ref_yaw_deg;

    static AP_Mins50 *_singleton;
};

namespace AP {
    AP_Mins50 &mins50();
};

#endif  // AP_MINS50_ENABLED