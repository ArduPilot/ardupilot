// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <AP_HAL/Scheduler.h>
#include "ChRT.h"

namespace MSPM0 {

class Scheduler : public AP_HAL::Scheduler {
public:
    void start(AP_HAL::HAL::Callbacks &callbacks);
    void init() override {}
    void delay(uint16_t ms) override;
    void delay_microseconds(uint16_t us) override;
    void register_timer_process(AP_HAL::MemberProc proc) override;
    void register_io_process(AP_HAL::MemberProc proc) override;
    void register_timer_failsafe(AP_HAL::Proc proc, uint32_t period_us) override;
    void set_system_initialized() override { initialized = true; }
    bool is_system_initialized() override { return initialized; }
    bool in_main_thread() const override;
    uint32_t main_task_stack_min_free_bytes() const;
    void reboot(bool hold_in_bootloader) override;

private:
    [[noreturn]] static void run_task(void *context);
    void run();

    AP_HAL::HAL::Callbacks *app;
    thread_t * main_task;
    AP_HAL::MemberProc timers[4];
    AP_HAL::MemberProc io[4];
    AP_HAL::Proc failsafe;
    uint32_t failsafe_period;
    bool initialized;
};

}
