// SPDX-License-Identifier: GPL-3.0-or-later

#include <AP_HAL/AP_HAL.h>
#include "Board.h"
#include "BootComms.h"
#include "CanPins.h"
#include "ChRT.h"
#include <errno.h>
#include <malloc.h>

#include "native.h"
namespace {
uint8_t reset_cause;

// Prefer the cause forwarded by the bootloader. An older bootloader leaves the byte
// at zero and does not read RSTCAUSE, so read the read-to-clear register directly.
void read_reset_cause()
{
    const uint8_t forwarded = DL_SYSCTL_getShutdownStorageByte(MSPM0_BOOT_CAUSE_BYTE);
    DL_SYSCTL_setShutdownStorageByte(MSPM0_BOOT_CAUSE_BYTE, 0);
    reset_cause = (forwarded & MSPM0_BOOT_CAUSE_VALID) ? (forwarded & MSPM0_BOOT_CAUSE_MASK) :
                  uint8_t(DL_SYSCTL_getResetCause());
}

}

// Remembered for the bootloader so it can rejoin the bus with the same node ID.
extern "C" void mspm0_boot_set_node_id(uint8_t node_id)
{
    DL_SYSCTL_setShutdownStorageByte(MSPM0_BOOT_NODE_BYTE, node_id);
}

bool MSPM0::was_watchdog_reset()
{
    return reset_cause == DL_SYSCTL_RESET_CAUSE_SYSRST_WWDT0_VIOLATION;
}

static uintptr_t heap_limit();
static constexpr uint32_t guard_word = 0xCA11AB1EU;

void MSPM0::board_init()
{
    read_reset_cause();
    auto guard = reinterpret_cast<volatile uint32_t *>(heap_limit());
    for (unsigned i = 0; i < 4; i++) {
        guard[i] = guard_word;
    }
    __disable_irq();
    halInit();
}

void AP_HAL::init() {}
uint64_t AP_HAL::micros64() { return mspm0_time_us(); }
uint64_t AP_HAL::millis64() { return micros64() / 1000U; }
uint32_t AP_HAL::micros() { return micros64(); }
uint32_t AP_HAL::millis() { return millis64(); }

uint8_t mspm0_take_crash()
{
    const uint8_t code = DL_SYSCTL_getShutdownStorageByte(MSPM0_BOOT_REQUEST_BYTE);
    if (!MSPM0_IS_CRASH(code)) {
        return 0;
    }
    DL_SYSCTL_setShutdownStorageByte(MSPM0_BOOT_REQUEST_BYTE, MSPM0_BOOT_REQUEST_NONE);
    return code;
}

enum class Crash : uint8_t { panic, assertion, overflow, interrupt_stack };

[[noreturn]] static void halt_with_reason(Crash reason, thread_t * task = nullptr)
{
    __disable_irq();
    uint8_t context = 3; // exception
    if (task != nullptr || __get_IPSR() == 0) {
        if (task == nullptr) {
            task = chThdGetSelfX();
        }
        context = !task ? 0 : (MSPM0::is_periph_task(task) ? 1 : 2);
    }
    DL_SYSCTL_setShutdownStorageByte(MSPM0_BOOT_REQUEST_BYTE,
        uint8_t(MSPM0_CRASH_TAG | (uint8_t(reason) << 2) | context));
    __DSB();
    for (;;) {
        __WFI();
    }
}

void MSPM0::check_interrupt_stack()
{
    auto guard = reinterpret_cast<volatile uint32_t *>(heap_limit());
    for (unsigned i = 0; i < 4; i++) {
        if (guard[i] != guard_word) {
            halt_with_reason(Crash::interrupt_stack);
        }
    }
}

// Newlib abort/exit use the same retained reason and watchdog as panic.
extern "C" void _exit(int)
{
    halt_with_reason(Crash::panic);
}

void AP_HAL::panic(const char *errormsg, ...)
{
    halt_with_reason(Crash::panic);
}

extern "C" void mspm0_ch_halt(const char *reason)
{
    halt_with_reason(reason && strcmp(reason, "stack overflow") == 0 ? Crash::overflow : Crash::assertion);
}

// Newlib allocation is restricted to the main task. Keep the MSP's exception
// stack separate even when the task heap is exhausted.
extern "C" char __heap_start__, __StackTop;
static char *heap_cursor = &__heap_start__;

static uintptr_t heap_limit()
{
    return reinterpret_cast<uintptr_t>(&__StackTop) - 2048U;
}

// Unclaimed heap above the sbrk cursor plus blocks freed back to newlib.
size_t MSPM0::free_memory()
{
    const uintptr_t current = reinterpret_cast<uintptr_t>(heap_cursor);
    const size_t unclaimed = heap_limit() > current ? heap_limit() - current : 0;
    return unclaimed + size_t(mallinfo().fordblks);
}

extern "C" void *_sbrk(ptrdiff_t increment)
{
    char *&cursor = heap_cursor;
    const uintptr_t current = reinterpret_cast<uintptr_t>(cursor);
    const uintptr_t base = reinterpret_cast<uintptr_t>(&__heap_start__);
    const uintptr_t limit = heap_limit();
    if ((increment >= 0 && uintptr_t(increment) > limit - current) ||
        (increment < 0 && uintptr_t(-(increment + 1)) + 1 > current - base)) {
        errno = ENOMEM;
        return reinterpret_cast<void *>(-1);
    }
    cursor = reinterpret_cast<char *>(current + increment);
    return reinterpret_cast<void *>(current);
}

void MSPM0::watchdog_init()
{
    static const WDGConfig cfg{18};
    wdgStart(&WDGD1, &cfg);
}

void MSPM0::watchdog_pat()
{
    if (WDGD1.state == WDG_READY) {
        wdgReset(&WDGD1);
    }
}

void stm32_watchdog_init() { MSPM0::watchdog_init(); }
void stm32_watchdog_pat() { MSPM0::watchdog_pat(); }
