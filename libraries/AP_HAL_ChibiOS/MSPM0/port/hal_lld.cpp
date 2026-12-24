// SPDX-License-Identifier: GPL-3.0-or-later
#include "native.h"
#include "CanPins.h"
// MCLK frequency, set in hal_lld_init() before ChibiOS configures SysTick.
extern "C" {
uint32_t mspm0_core_clock_hz = 32000000;
}

namespace {

// TIMG12 counts the bus clock through its clock divider (1 to 8), set so the count
// rate is 8 MHz whether MCLK is the 40 MHz crystal (/5) or the 32 MHz SYSOSC (/4).
// The prescaler is not relied on. The 32-bit counter wraps every 537 s and the
// main loop reads it far more often than that.
constexpr uint32_t timer_ticks_per_us = 8;
constexpr uint32_t hfxt_hz = 40000000;
constexpr uint32_t sysosc_hz = 32000000;
static_assert(hfxt_hz / 5U == timer_ticks_per_us * 1000000U && sysosc_hz / 4U == timer_ticks_per_us * 1000000U,
              "Timer divider does not give 8 MHz");

uint32_t last_timer;
uint64_t elapsed_ticks;
bool timer_started;
}
// Start the 40 MHz crystal on HFXIN/HFXOUT (PA5/PA6). It clocks MCAN and, when it
// is good, MCLK. HFXT startup is set to 10 x 64 us; allow up to 50 ms.
static bool start_hfxt()
{
    if (!(DL_SYSCTL_getClockStatus() & DL_SYSCTL_CLK_STATUS_HFCLK_GOOD)) {
        DL_GPIO_initPeripheralAnalogFunction(IOMUX_PINCM10);
        DL_GPIO_initPeripheralAnalogFunction(IOMUX_PINCM11);
        DL_SYSCTL_setHFCLKSourceHFXTParams(DL_SYSCTL_HFXT_RANGE_32_48_MHZ, 10, false);
        DL_SYSCTL_enableHFCLKStartupMonitor();
    }
    for (uint32_t ms = 0; ms < 50U; ++ms) {
        if (DL_SYSCTL_getClockStatus() & DL_SYSCTL_CLK_STATUS_HFCLK_GOOD) {
            return true;
        }
        delay_cycles(sysosc_hz / 1000U);
    }
    return (DL_SYSCTL_getClockStatus() & DL_SYSCTL_CLK_STATUS_HFCLK_GOOD) != 0;
}

void hal_lld_init(void)
{
    DL_SYSCTL_setSYSOSCFreq(DL_SYSCTL_SYSOSC_FREQ_BASE);
    DL_FactoryRegion_initTrimTable();
    DL_GPIO_reset(GPIOA);
    DL_GPIO_reset(GPIOB);
    DL_GPIO_reset(GPIOC);
    DL_GPIO_enablePower(GPIOA);
    DL_GPIO_enablePower(GPIOB);
    DL_GPIO_enablePower(GPIOC);
    delay_cycles(32);
    // The GPIO reset above released the bootloader's pin state. Hold the node off the
    // bus again until CANIface::init() has configured MCAN.
    mspm0_can_pins_quiet();

    // Run MCLK and ULPCLK from the crystal so UART baud rates and timestamps share its
    // accuracy. Two flash wait states are valid for any MCLK up to 80 MHz. ULPCLK
    // stays at MCLK / 1 = 40 MHz, its maximum. Without the crystal, stay on SYSOSC;
    // CAN cannot run in that case either.
    if (start_hfxt()) {
        DL_SYSCTL_setFlashWaitState(DL_SYSCTL_FLASH_WAIT_STATE_2);
        DL_SYSCTL_setULPCLKDivider(DL_SYSCTL_ULPCLK_DIV_1);
        DL_SYSCTL_switchMCLKfromSYSOSCtoHSCLK(DL_SYSCTL_HSCLK_SOURCE_HFCLK);
        mspm0_core_clock_hz = hfxt_hz;
    } else {
        mspm0_core_clock_hz = sysosc_hz;
    }

    DL_TimerG_reset(TIMG12);
    DL_TimerG_enablePower(TIMG12);
    delay_cycles(32);

    const DL_Timer_ClockConfig clock = {
        DL_TIMER_CLOCK_BUSCLK,
        mspm0_core_clock_hz == hfxt_hz ? DL_TIMER_CLOCK_DIVIDE_5 : DL_TIMER_CLOCK_DIVIDE_4,
        0
    };
    const DL_Timer_TimerConfig config = {
        DL_TIMER_TIMER_MODE_PERIODIC_UP, UINT32_MAX, DL_TIMER_STOP,
        DL_TIMER_INTERM_INT_DISABLED, 0
    };
    DL_TimerG_setClockConfig(TIMG12, &clock);
    DL_TimerG_enableClock(TIMG12);
    DL_TimerG_initTimerMode(TIMG12, &config);
    DL_TimerG_setTimerCount(TIMG12, 0);
    DL_TimerG_startCounter(TIMG12);
    timer_started = true;
}

uint32_t MSPM0::core_clock_hz()
{
    return mspm0_core_clock_hz;
}

bool MSPM0::start_can_clock()
{
    return (DL_SYSCTL_getClockStatus() & DL_SYSCTL_CLK_STATUS_HFCLK_GOOD) != 0;
}

uint64_t mspm0_time_us(void)
{
    if (!timer_started) {
        return 0;
    }
    const MSPM0::InterruptLock lock;
    const uint32_t current = DL_TimerG_getTimerCount(TIMG12);
    elapsed_ticks += uint32_t(current - last_timer);
    last_timer = current;
    return elapsed_ticks / timer_ticks_per_us;
}


void boardInit(void) {}
