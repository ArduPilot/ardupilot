// SPDX-License-Identifier: GPL-3.0-or-later

#include <AP_HAL/AP_HAL.h>
#include "Board.h"
#include "UARTDriver.h"
#include <algorithm>

#include "native.h"
#include "NativeHealth.h"

void MSPM0::UARTDriver::_begin(uint32_t rate, uint16_t, uint16_t)
{
    if (rate) { rate = 230400U; } // shared UART0 GPS RX / XDS110 TX
    if (!rate || rate == baud) {
        return;
    }
    _end();
    const SerialConfig cfg{rate};
    if (sdStart(&SD1, &cfg) == MSG_OK) {
        baud = rate;
    }
}

void MSPM0::UARTDriver::_end()
{
    if (baud) {
        sdStop(&SD1);
        baud = 0;
    }
}

size_t MSPM0::UARTDriver::_write(const uint8_t *buffer, size_t size)
{
    return baud && size ? sdWriteTimeout(&SD1, buffer, size, TIME_IMMEDIATE) : 0;
}

ssize_t MSPM0::UARTDriver::_read(uint8_t *buffer, uint16_t count)
{
    if (!baud || !count) {
        return 0;
    }
    mspm0_serial_poll();
    return sdReadTimeout(&SD1, buffer, count, TIME_IMMEDIATE);
}

bool MSPM0::UARTDriver::tx_pending()
{
    const InterruptLock lock;
    return baud && (oqGetFullI(&SD1.oqueue) || mspm0_serial_busy());
}

uint32_t MSPM0::UARTDriver::txspace()
{
    const InterruptLock lock;
    return baud ? oqGetEmptyI(&SD1.oqueue) : 0;
}

uint32_t MSPM0::UARTDriver::_available()
{
    mspm0_serial_poll();
    const InterruptLock lock;
    return baud ? iqGetFullI(&SD1.iqueue) : 0;
}

bool MSPM0::UARTDriver::_discard_input()
{
    uint8_t discard[64];
    for (unsigned i = 0; i < 40 && _read(discard, sizeof(discard)) > 0; i++) {}
    return true;
}

void MSPM0::UARTDriver::_flush()
{
    const uint32_t start = AP_HAL::millis();
    while (tx_pending() && AP_HAL::millis() - start < 1200U) {}
}

uint64_t MSPM0::UARTDriver::receive_time_constraint_us(uint16_t nbytes)
{
    if (baud == 0) {
        return 0;
    }
    const InterruptLock lock;
    return gps_time_bound(mspm0_serial_last_rx(), baud, nbytes,
                          iqGetFullI(&SD1.iqueue), dma_pending_locked());
}
