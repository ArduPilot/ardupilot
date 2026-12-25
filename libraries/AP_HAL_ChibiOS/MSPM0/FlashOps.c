// SPDX-License-Identifier: GPL-3.0-or-later

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wcast-align"
#include <ti/driverlib/driverlib.h>
#pragma GCC diagnostic pop
#include <string.h>
#include "FlashOps.h"

static volatile bool reading_flash;
static volatile bool flash_read_error;

void NMI_Handler(void)
{
    if (reading_flash && DL_SYSCTL_getRawNonMaskableInterruptStatus(DL_SYSCTL_NMI_FLASH_DED)) {
        flash_read_error = true;
        DL_SYSCTL_clearNonMaskableInterruptStatus(DL_SYSCTL_NMI_FLASH_DED);
        return;
    }
    NVIC_SystemReset();
}

// Only the main task issues commands. Vectors, code and constants are in
// bank 0. Leave IRQs enabled while the journal operates on bank 1.
static uint32_t erase_address;
static int erase_result;

static void poll_erase(void)
{
    const DL_FLASHCTL_COMMAND_STATUS status = DL_FlashCTL_getCommandStatus(FLASHCTL);
    if (status == DL_FLASHCTL_COMMAND_STATUS_PASSED || status == DL_FLASHCTL_COMMAND_STATUS_FAILED) {
        DL_FlashCTL_protectSector(FLASHCTL, erase_address, DL_FLASHCTL_REGION_SELECT_MAIN);
        erase_result = status == DL_FLASHCTL_COMMAND_STATUS_PASSED ? 1 : -1;
    }
}

// An overlapping image update must preserve the journal command result.
static void drain_erase(void)
{
    while (erase_address && !erase_result) {
        poll_erase();
    }
}

int mspm0_flash_param_erase_step(uint32_t address)
{
    if (address < MSPM0_PARAMS_START || address >= MSPM0_ACTIVE_MANIFEST ||
        address % MSPM0_FLASH_SECTOR != 0) {
        return -1;
    }
    if (erase_address) {
        if (!erase_result) {
            poll_erase();
        }
        if (!erase_result) {
            return 0;
        }
        const bool same = erase_address == address;
        erase_address = 0;
        if (same) {
            return erase_result;
        }
    }
    erase_address = address;
    erase_result = 0;
    DL_FlashCTL_executeClearStatus(FLASHCTL);
    DL_FlashCTL_unprotectSector(FLASHCTL, address, DL_FLASHCTL_REGION_SELECT_MAIN);
    DL_FlashCTL_eraseMemory(FLASHCTL, address, DL_FLASHCTL_COMMAND_SIZE_SECTOR);
    return 0;
}

bool mspm0_flash_read(uint32_t address, void *data, size_t length)
{
    if (address >= MSPM0_FLASH_END || length > MSPM0_FLASH_END - address) {
        return false;
    }
    drain_erase();
    const uint32_t irq = __get_PRIMASK();
    __disable_irq();
    const DL_SYSCTL_ERROR_BEHAVIOR previous = DL_SYSCTL_getFlashDEDErrorBehavior();
    flash_read_error = false;
    reading_flash = true;
    DL_SYSCTL_clearNonMaskableInterruptStatus(DL_SYSCTL_NMI_FLASH_DED);
    DL_SYSCTL_setFlashDEDErrorBehavior(DL_SYSCTL_ERROR_BEHAVIOR_NMI);
    memcpy(data, (const void *)(uintptr_t)address, length);
    __DSB();
    const bool ok = !flash_read_error &&
                    DL_SYSCTL_getRawNonMaskableInterruptStatus(DL_SYSCTL_NMI_FLASH_DED) == 0;
    DL_SYSCTL_clearNonMaskableInterruptStatus(DL_SYSCTL_NMI_FLASH_DED);
    DL_SYSCTL_setFlashDEDErrorBehavior(previous);
    reading_flash = false;
    __set_PRIMASK(irq);
    return ok;
}

bool mspm0_flash_erase_sector(uint32_t address)
{
    if (address >= MSPM0_FLASH_END || address % MSPM0_FLASH_SECTOR != 0) {
        return false;
    }
    drain_erase();
    const uint32_t irq = __get_PRIMASK();
    if (address < MSPM0_STAGE_START) {
        __disable_irq();
    }
    DL_FlashCTL_executeClearStatus(FLASHCTL);
    DL_FlashCTL_unprotectSector(FLASHCTL, address, DL_FLASHCTL_REGION_SELECT_MAIN);
    const DL_FLASHCTL_COMMAND_STATUS result = DL_FlashCTL_eraseMemoryFromRAM(
        FLASHCTL, address, DL_FLASHCTL_COMMAND_SIZE_SECTOR);
    DL_FlashCTL_protectSector(FLASHCTL, address, DL_FLASHCTL_REGION_SELECT_MAIN);
    __set_PRIMASK(irq);
    return result == DL_FLASHCTL_COMMAND_STATUS_PASSED;
}

bool mspm0_flash_program_word(uint32_t address, const uint32_t data[2])
{
    if (address >= MSPM0_FLASH_END || address % 8U != 0) {
        return false;
    }
    drain_erase();
    const uint32_t irq = __get_PRIMASK();
    if (address < MSPM0_STAGE_START) {
        __disable_irq();
    }
    DL_FlashCTL_executeClearStatus(FLASHCTL);
    DL_FlashCTL_unprotectSector(FLASHCTL, address, DL_FLASHCTL_REGION_SELECT_MAIN);
    const DL_FLASHCTL_COMMAND_STATUS result =
        DL_FlashCTL_programMemoryFromRAM64WithECCGenerated(FLASHCTL, address, data);
    DL_FlashCTL_protectSector(FLASHCTL, address, DL_FLASHCTL_REGION_SELECT_MAIN);
    __set_PRIMASK(irq);
    return result == DL_FLASHCTL_COMMAND_STATUS_PASSED;
}
