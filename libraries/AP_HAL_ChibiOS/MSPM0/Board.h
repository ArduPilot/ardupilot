// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wcast-align"
#include <ti/driverlib/driverlib.h>
#pragma GCC diagnostic pop

namespace MSPM0 {

// MCLK and bus clock: 40 MHz from HFXT, or 32 MHz SYSOSC if the crystal failed.
uint32_t core_clock_hz();
constexpr uint32_t can_clock_hz = 40000000;

class InterruptLock {
public:
    InterruptLock() : mask(__get_PRIMASK()) { __disable_irq(); }
    ~InterruptLock() { __set_PRIMASK(mask); }

    InterruptLock(const InterruptLock &) = delete;
    InterruptLock &operator=(const InterruptLock &) = delete;

private:
    const uint32_t mask;
};

void board_init();
void check_interrupt_stack();
bool is_periph_task(const void *task);
bool start_can_clock();
void watchdog_init();
void watchdog_pat();
bool was_watchdog_reset();
size_t free_memory();

}
