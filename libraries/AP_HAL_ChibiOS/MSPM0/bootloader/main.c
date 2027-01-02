// SPDX-License-Identifier: GPL-3.0-or-later

#include <ti/driverlib/driverlib.h>
#include <string.h>
#include "BootComms.h"
#include "CanPins.h"
#include "ImageUpdate.h"
#include "mcan.h"
#include "node.h"

static volatile uint32_t milliseconds;

void SysTick_Handler(void)
{
    milliseconds++;
}

uint32_t bl_millis(void)
{
    return milliseconds;
}

// Same unique ID as MSPM0::Util::get_system_id_unformatted() in the application,
// so a dynamic node ID allocator hands out the same node ID to both.
void bl_unique_id(uint8_t id[16])
{
    const uint32_t words[4] = {0x4d305447U, FACTORYVALUE->DEVICEID, FACTORYVALUE->USERID, FACTORYVALUE->TRACEID};
    memcpy(id, words, sizeof(words));
}

void bl_restart(void)
{
    DL_SYSCTL_resetDevice(DL_SYSCTL_RESET_BOOT);
    for (;;) {
    }
}

__attribute__((naked, noreturn)) static void jump_to_application(uint32_t stack, uint32_t reset)
{
    __asm volatile("msr msp, r0\n"
                   "cpsie i\n"
                   "bx r1\n");
}

// Watchdog for the resident bootloader: LFCLK / 1 with an 18-bit period is 8 s and
// the loop pats it. It freezes while a debugger halts the core.
static void watchdog_start(void)
{
    DL_WWDT_enablePower(WWDT0);
    delay_cycles(32);
    DL_WWDT_setCoreHaltBehavior(WWDT0, DL_WWDT_CORE_HALT_STOP);
    // A warm reset may retain the locked WWDT configuration.
    // Reprogramming an active watchdog causes an immediate violation.
    if (DL_WWDT_isRunning(WWDT0)) {
        DL_WWDT_restart(WWDT0);
        return;
    }
    DL_WWDT_initWatchdogMode(WWDT0, DL_WWDT_CLOCK_DIVIDE_1, DL_WWDT_TIMER_PERIOD_18_BITS,
                             DL_WWDT_RUN_IN_SLEEP, DL_WWDT_WINDOW_PERIOD_0, DL_WWDT_WINDOW_PERIOD_0);
}

// Stay resident as a DroneCAN node until a firmware update, RestartNode or power cycle,
// as the ArduPilot bootloader does. A completed update restarts into the normal boot
// path, which installs the committed stage.
__attribute__((noreturn)) static void run_can_bootloader(uint8_t reason)
{
    watchdog_start();
    SysTick_Config(32000U);   // 1 ms at the 32 MHz SYSOSC
    __enable_irq();

    uint8_t node_id = DL_SYSCTL_getShutdownStorageByte(MSPM0_BOOT_NODE_BYTE);
    while (!bl_mcan_init(bl_millis)) {
        // No crystal or MCAN fault: keep the transceiver quiet and retry.
        mspm0_can_pins_quiet();
        DL_WWDT_restart(WWDT0);
        const uint32_t start = bl_millis();
        while (bl_millis() - start < 1000U) {
        }
    }
    const uint8_t code = DL_SYSCTL_getShutdownStorageByte(MSPM0_BOOT_REQUEST_BYTE);
    bl_node_init(node_id, MSPM0_IS_CRASH(code) ? (uint16_t)((code << 8) | reason) : reason);
    for (;;) {
        DL_WWDT_restart(WWDT0);
        bl_mcan_recover();
        bl_node_poll();
        if (bl_node_id() != node_id) {
            node_id = bl_node_id();
            DL_SYSCTL_setShutdownStorageByte(MSPM0_BOOT_NODE_BYTE, node_id);
        }
    }
}

int main(void)
{
    // RSTCAUSE is read-to-clear. CPURST leaves the application peripheral
    // state live. On G3519 a trim read at 0x41c40000 can then hard fault.
    // Request BOOTRST before touching the clock or factory region. BOOTRST
    // has a distinct cause, so the next entry proceeds normally. Leave the
    // retained boot request and watchdog handshake untouched on this pass.
    const uint8_t cause = (uint8_t)DL_SYSCTL_getResetCause();
    if (cause == DL_SYSCTL_RESET_CAUSE_CPURST_SW_TRIGGERED ||
        cause == DL_SYSCTL_RESET_CAUSE_CPURST_DEBUG_TRIGGERED) {
        DL_SYSCTL_resetDevice(DL_SYSCTL_RESET_BOOT);
        for (;;) {}
    }
    DL_SYSCTL_setSYSOSCFreq(DL_SYSCTL_SYSOSC_FREQ_BASE);
    DL_FactoryRegion_initTrimTable();

    // Keep the transceiver silent and CANTX recessive until MCAN is configured.
    DL_GPIO_enablePower(MSPM0_CAN_SILENT_PORT);
    DL_GPIO_enablePower(MSPM0_CAN_TX_PORT);
    delay_cycles(32);
    mspm0_can_pins_quiet();

    // Forward the saved reset cause to the application.
    const uint8_t request = DL_SYSCTL_getShutdownStorageByte(MSPM0_BOOT_REQUEST_BYTE);
    const uint8_t state = DL_SYSCTL_getShutdownStorageByte(MSPM0_BOOT_STATE_BYTE);
    if (!MSPM0_IS_CRASH(request)) {
        DL_SYSCTL_setShutdownStorageByte(MSPM0_BOOT_REQUEST_BYTE, MSPM0_BOOT_REQUEST_NONE);
    }
    DL_SYSCTL_setShutdownStorageByte(MSPM0_BOOT_CAUSE_BYTE,
                                     (uint8_t)(MSPM0_BOOT_CAUSE_VALID | (cause & MSPM0_BOOT_CAUSE_MASK)));

    if (request == MSPM0_BOOT_REQUEST_HOLD) {
        run_can_bootloader(BL_REASON_HOLD);
    }
    if (cause == DL_SYSCTL_RESET_CAUSE_SYSRST_WWDT0_VIOLATION && state == MSPM0_BOOT_STATE_PENDING) {
        // The application was reset by its watchdog before running 30 s. Stay here
        // so a fixed firmware can be loaded over CAN.
        run_can_bootloader(BL_REASON_WATCHDOG);
    }

    uint32_t vectors[2];
    if (!mspm0_select_application(vectors)) {
        run_can_bootloader(BL_REASON_BAD_FIRMWARE);
    }

    DL_SYSCTL_setShutdownStorageByte(MSPM0_BOOT_STATE_BYTE, MSPM0_BOOT_STATE_PENDING);
    __disable_irq();
    SysTick->CTRL = 0;
    NVIC->ICER[0] = UINT32_MAX;
    NVIC->ICPR[0] = UINT32_MAX;
    SCB->VTOR = MSPM0_APP_START;
    __DSB();
    __ISB();
    jump_to_application(vectors[0], vectors[1]);
}
