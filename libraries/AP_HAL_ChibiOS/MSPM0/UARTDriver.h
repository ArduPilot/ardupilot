// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <AP_HAL/UARTDriver.h>

namespace MSPM0 {

class UARTDriver : public AP_HAL::UARTDriver {
public:
    bool is_initialized() override { return baud != 0; }
    bool tx_pending() override;
    uint32_t txspace() override;
    uint32_t get_baud_rate() const override { return baud; }
    uint64_t receive_time_constraint_us(uint16_t nbytes) override;


protected:
    void _begin(uint32_t rate, uint16_t rx_space, uint16_t tx_space) override;
    void _end() override;
    void _flush() override;
    uint32_t _available() override;
    bool _discard_input() override;
    size_t _write(const uint8_t *buffer, size_t size) override;
    ssize_t _read(uint8_t *buffer, uint16_t count) override;

private:
    uint32_t baud;
};
}
