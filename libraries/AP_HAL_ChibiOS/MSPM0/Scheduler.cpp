// SPDX-License-Identifier: GPL-3.0-or-later

#include <AP_HAL/AP_HAL.h>
#include "Board.h"
#include "BootComms.h"
#include "Scheduler.h"
#include "Storage.h"
#include "I2CDevice.h"
extern const AP_HAL::HAL &hal;

namespace {

thread_t *periph_thread;
extern "C" uint8_t __main_thread_stack_base__[];
extern "C" [[noreturn]] void mspm0_enter_psp(void *, void (*)(void *));

void add_callback(AP_HAL::MemberProc (&callbacks)[4], AP_HAL::MemberProc proc)
{
    for (auto &slot : callbacks) {
        if (slot == proc) {
            return;
        }
        if (!slot) {
            slot = proc;
            return;
        }
    }
    AP_HAL::panic("MSPM0 callback table full");
}

}

void MSPM0::Scheduler::start(AP_HAL::HAL::Callbacks &callbacks)
{
    app = &callbacks;
    __disable_irq();
    memset(__main_thread_stack_base__, 0x55, 6144);
    mspm0_enter_psp(this, run_task);
}

bool MSPM0::is_periph_task(const void *task)
{
    return task == periph_thread;
}

void MSPM0::Scheduler::run_task(void *context)
{
    auto *scheduler = static_cast<Scheduler *>(context);
    chSysInit();
    periph_thread = scheduler->main_task = chThdGetSelfX();
    scheduler->run();
    AP_HAL::panic("AP_Periph returned");
}

void MSPM0::Scheduler::run()
{
    hal.storage->init();
    static_cast<MSPM0::I2CBus *>(hal.i2c_mgr)->init();
    app->setup();
    set_system_initialized();

    uint32_t next_failsafe = AP_HAL::micros();
    uint32_t last_led = AP_HAL::millis();
    bool firmware_ok = false;
    for (;;) {
        app->loop();
        for (const auto &proc : timers) {
            if (proc) {
                proc();
            }
        }
        for (const auto &proc : io) {
            if (proc) {
                proc();
            }
        }
        const uint32_t now = AP_HAL::micros();
        if (failsafe && int32_t(now - next_failsafe) >= 0) {
            next_failsafe = now + failsafe_period;
            failsafe();
        }
        // Fast blink is visible even if the node cannot send diagnostics.
        const bool can_ok = hal.can[0] && hal.can[0]->is_initialized();
        if (AP_HAL::millis() - last_led >= (can_ok ? 500U : 100U)) {
            last_led = AP_HAL::millis();
            check_interrupt_stack();
            hal.gpio->toggle(0);
        }
        if (!firmware_ok && AP_HAL::millis() >= MSPM0_BOOT_FWOK_MS) {
            // Running fine for 30 s: a later watchdog reset no longer keeps the
            // bootloader resident.
            DL_SYSCTL_setShutdownStorageByte(MSPM0_BOOT_STATE_BYTE, MSPM0_BOOT_STATE_FWOK);
            firmware_ok = true;
        }
        hal.storage->_timer_tick();
        watchdog_pat();
        chThdSleep(1);
    }
}

void MSPM0::Scheduler::delay(uint16_t ms)
{
    if (ms != 0) {
        chThdSleep(TIME_MS2I(ms) + 1);
    }
}

void MSPM0::Scheduler::delay_microseconds(uint16_t us)
{
    const uint32_t start = AP_HAL::micros();
    if (us >= 2000U) {
        chThdSleep(TIME_MS2I(us / 1000U) - 1);
    }
    while (AP_HAL::micros() - start < us) {}
}

void MSPM0::Scheduler::register_timer_process(AP_HAL::MemberProc proc) { add_callback(timers, proc); }
void MSPM0::Scheduler::register_io_process(AP_HAL::MemberProc proc) { add_callback(io, proc); }

void MSPM0::Scheduler::register_timer_failsafe(AP_HAL::Proc proc, uint32_t period_us)
{
    failsafe = proc;
    failsafe_period = period_us;
}

uint32_t MSPM0::Scheduler::main_task_stack_min_free_bytes() const
{
    unsigned n = 0;
    while (n < 6144 && __main_thread_stack_base__[n] == 0x55) {
        n++;
    }
    return n;
}

bool MSPM0::Scheduler::in_main_thread() const
{
    return __get_IPSR() == 0 && (main_task == nullptr || chThdGetSelfX() == main_task);
}

// A hold keeps the bootloader resident as a DroneCAN node until a firmware update,
// RestartNode or power cycle, as the ArduPilot bootloader does.
void MSPM0::Scheduler::reboot(bool hold_in_bootloader)
{
    static_cast<MSPM0::Storage *>(hal.storage)->flush();
    DL_SYSCTL_setShutdownStorageByte(MSPM0_BOOT_REQUEST_BYTE,
                                     hold_in_bootloader ? MSPM0_BOOT_REQUEST_HOLD : MSPM0_BOOT_REQUEST_NONE);
    DL_SYSCTL_resetDevice(DL_SYSCTL_RESET_BOOT);
    for (;;) {
        __WFI();
    }
}

bool MSPM0::BinarySemaphore::wait(uint32_t timeout_us)
{
    const uint32_t start = AP_HAL::micros();
    do {
        {
            const InterruptLock lock;
            if (signalled) {
                signalled = false;
                return true;
            }
        }
        if (AP_HAL::micros() - start >= timeout_us) {
            return false;
        }
        chThdSleep(1);
    } while (true);
}

bool MSPM0::BinarySemaphore::wait_blocking()
{
    while (!wait(1000000U)) {}
    return true;
}

void MSPM0::BinarySemaphore::signal()
{
    signalled = true;
}
