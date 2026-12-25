// SPDX-License-Identifier: GPL-3.0-or-later
#include <native.h>
#include "FlashOps.h"

// EFLD1 only exposes the six journal slots. Neither firmware bank nor
// manifest sectors can be selected by a relative offset in this device.
EFlashDriver EFLD1;
namespace {
constexpr uint32_t size = MSPM0_PARAMS_SLOTS * MSPM0_PARAMS_SLOT_SIZE;
constexpr uint32_t sectors = size / MSPM0_FLASH_SECTOR;
static_assert(MSPM0_PARAMS_START + size == MSPM0_ACTIVE_MANIFEST, "flash partition");
const flash_descriptor_t descriptor = {
    FLASH_ATTR_ERASED_IS_ONE | FLASH_ATTR_ECC_CAPABLE, 8, sectors, nullptr,
    MSPM0_FLASH_SECTOR, nullptr, size
};

bool valid(flash_offset_t offset, size_t count)
{
    return offset < size && count > 0 && count <= size - offset;
}
}

void efl_lld_init(void) { eflObjectInit(&EFLD1); }
void efl_lld_start(EFlashDriver *driver) { driver->erase_address = 0; }
void efl_lld_stop(EFlashDriver *driver) { osalDbgAssert(driver->state != FLASH_ERASE, "erase active"); }
const flash_descriptor_t *efl_lld_get_descriptor(void *) { return &descriptor; }

flash_error_t efl_lld_read(void *, flash_offset_t offset, size_t count, uint8_t *data)
{
    if (EFLD1.state == FLASH_ERASE) {
        return FLASH_BUSY_ERASING;
    }
    if (EFLD1.state != FLASH_READY || !data || !valid(offset, count)) {
        return FLASH_ERROR_READ;
    }
    return mspm0_flash_read(MSPM0_PARAMS_START + offset, data, count) ? FLASH_NO_ERROR : FLASH_ERROR_READ;
}

flash_error_t efl_lld_program(void *, flash_offset_t offset, size_t count, const uint8_t *data)
{
    if (EFLD1.state == FLASH_ERASE) {
        return FLASH_BUSY_ERASING;
    }
    if (EFLD1.state != FLASH_READY || !data || !valid(offset, count) || ((offset | count) & 7U)) {
        return FLASH_ERROR_PROGRAM;
    }
    for (size_t i = 0; i < count; i += 8) {
        uint32_t words[2];
        memcpy(words, data + i, sizeof(words));
        if (!mspm0_flash_program_word(MSPM0_PARAMS_START + offset + i, words)) {
            return FLASH_ERROR_PROGRAM;
        }
    }
    return FLASH_NO_ERROR;
}

flash_error_t efl_lld_start_erase_all(void *) { return FLASH_ERROR_UNIMPLEMENTED; }

flash_error_t efl_lld_start_erase_sector(void *, flash_sector_t sector)
{
    if (EFLD1.state == FLASH_ERASE) {
        return FLASH_BUSY_ERASING;
    }
    if (EFLD1.state != FLASH_READY || sector >= sectors) {
        return FLASH_ERROR_ERASE;
    }
    EFLD1.erase_address = MSPM0_PARAMS_START + sector * MSPM0_FLASH_SECTOR;
    const int r = mspm0_flash_param_erase_step(EFLD1.erase_address);
    if (r == 0) {
        EFLD1.state = FLASH_ERASE;
    }
    return r < 0 ? FLASH_ERROR_ERASE : FLASH_NO_ERROR;
}

flash_error_t efl_lld_query_erase(void *, uint32_t *msec)
{
    if (EFLD1.state != FLASH_ERASE) {
        return EFLD1.state == FLASH_READY ? FLASH_NO_ERROR : FLASH_ERROR_HW_FAILURE;
    }
    const int result = mspm0_flash_param_erase_step(EFLD1.erase_address);
    if (result == 0) {
        if (msec) {
            *msec = 1;
        }
        return FLASH_BUSY_ERASING;
    }
    EFLD1.state = FLASH_READY;
    return result > 0 ? FLASH_NO_ERROR : FLASH_ERROR_ERASE;
}

flash_error_t efl_lld_verify_erase(void *instance, flash_sector_t sector)
{
    if (sector >= sectors) {
        return FLASH_ERROR_VERIFY;
    }
    for (uint32_t i = 0; i < MSPM0_FLASH_SECTOR; i += 8) {
        uint64_t word;
        const auto result = efl_lld_read(instance, sector * MSPM0_FLASH_SECTOR + i,
                                         sizeof(word), reinterpret_cast<uint8_t *>(&word));
        if (result != FLASH_NO_ERROR) {
            return result;
        }
        if (word != UINT64_MAX) {
            return FLASH_ERROR_VERIFY;
        }
    }
    return FLASH_NO_ERROR;
}
