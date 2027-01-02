// SPDX-License-Identifier: GPL-3.0-or-later

#include "FlashJournal.h"
#include "FlashOps.h"

#include <cassert>
#include <cstring>
#include <cstdio>

namespace {
uint8_t flash[MSPM0_FLASH_END - MSPM0_PARAMS_START];
uint8_t initial_flash[sizeof(flash)];
int operations_until_power_loss = -1;

bool check_bounds(uint32_t address, size_t length)
{
    return address >= MSPM0_PARAMS_START &&
           address <= MSPM0_FLASH_END && length <= MSPM0_FLASH_END - address;
}

bool power_lost()
{
    if (operations_until_power_loss < 0) {
        return false;
    }
    return operations_until_power_loss-- == 0;
}
}

bool mspm0_flash_read(uint32_t address, void *data, size_t length)
{
    assert(check_bounds(address, length));
    memcpy(data, flash + address - MSPM0_PARAMS_START, length);
    return true;
}

int mspm0_flash_param_erase_step(uint32_t address)
{
    static uint32_t pending;
    if (!pending) {
        pending = address;
        return 0;
    }
    assert(pending == address);
    pending = 0;
    return mspm0_flash_erase_sector(address) ? 1 : -1;
}

bool mspm0_flash_erase_sector(uint32_t address)
{
    assert(check_bounds(address, MSPM0_FLASH_SECTOR));
    assert(address % MSPM0_FLASH_SECTOR == 0);
    if (power_lost()) {
        memset(flash + address - MSPM0_PARAMS_START, 0xFF, MSPM0_FLASH_SECTOR / 2);
        return false;
    }
    memset(flash + address - MSPM0_PARAMS_START, 0xFF, MSPM0_FLASH_SECTOR);
    return true;
}

bool mspm0_flash_program_word(uint32_t address, const uint32_t data[2])
{
    assert(check_bounds(address, 8));
    assert(address % 8 == 0);
    uint8_t *const dest = flash + address - MSPM0_PARAMS_START;
    for (unsigned i = 0; i < 8; ++i) {
        assert(dest[i] == 0xFF);
    }
    if (power_lost()) {
        memcpy(dest, data, 4);
        return false;
    }
    memcpy(dest, data, 8);
    return true;
}

#ifdef MSPM0_CHIBIOS
#include <native.h>
#endif
int main()
{
#ifdef MSPM0_CHIBIOS
    eflInit();
    assert(eflStart(&EFLD1, nullptr) == HAL_RET_SUCCESS);
    const auto *desc = flashGetDescriptor(&EFLD1);
    assert(desc->size == MSPM0_ACTIVE_MANIFEST - MSPM0_PARAMS_START);
    uint8_t word[8] {};
    assert(flashRead(&EFLD1, desc->size - 1, 8, word) == FLASH_ERROR_READ);
    assert(flashProgram(&EFLD1, 1, 8, word) == FLASH_ERROR_PROGRAM);
    assert(flashProgram(&EFLD1, desc->size, 8, word) == FLASH_ERROR_PROGRAM);
    assert(flashStartEraseSector(&EFLD1, desc->sectors_count) == FLASH_ERROR_ERASE);
    assert(flashStartEraseSector(&EFLD1, 0) == FLASH_NO_ERROR);
    assert(flashRead(&EFLD1, 0, 8, word) == FLASH_BUSY_ERASING);
    assert(flashProgram(&EFLD1, 0, 8, word) == FLASH_BUSY_ERASING);
    assert(flashQueryErase(&EFLD1, nullptr) == FLASH_NO_ERROR);
    assert(flashVerifyErase(&EFLD1, 0) == FLASH_NO_ERROR);
    puts("PASS: ChibiOS EFL parameter partition, alignment, busy state and erase");
#endif
    memset(flash, 0xFF, sizeof(flash));
    uint8_t loaded[MSPM0::FlashJournal::payload_size];
    uint8_t prior[sizeof(loaded)] {};
    uint8_t next[sizeof(loaded)];
    memset(next, 0xA5, sizeof(next));
    MSPM0::FlashJournal journal;
    journal.load(loaded);
    assert(memcmp(loaded, prior, sizeof(loaded)) == 0);

    for (uint8_t i = 0; i < MSPM0_PARAMS_SLOTS + 2; ++i) {
        prior[0] = i;
        assert(journal.save(prior));
        MSPM0::FlashJournal check;
        check.load(loaded);
        assert(memcmp(loaded, prior, sizeof(loaded)) == 0);
    }
    memcpy(initial_flash, flash, sizeof(flash));

    unsigned failures = 0;
    for (int step = 0; step < 600; ++step) {
        memcpy(flash, initial_flash, sizeof(flash));
        MSPM0::FlashJournal before_reset;
        before_reset.load(loaded);
        operations_until_power_loss = step;
        const bool saved = before_reset.save(next);
        operations_until_power_loss = -1;

        MSPM0::FlashJournal after_reset;
        after_reset.load(loaded);
        assert(memcmp(loaded, saved ? next : prior, sizeof(loaded)) == 0);
        if (saved) {
            break;
        }
        ++failures;
    }
    assert(failures == MSPM0_PARAMS_SLOT_SIZE / MSPM0_FLASH_SECTOR + sizeof(next) / 8 + 2);
    flash[2 * MSPM0_PARAMS_SLOT_SIZE + 17] ^= 1U;
    MSPM0::FlashJournal corrupt;
    corrupt.load(loaded);
    assert(memcmp(loaded, prior, sizeof(loaded)) == 0);

    // An aborted incremental save leaves the previous snapshot active.
    MSPM0::FlashJournal stepped;
    stepped.load(loaded);
    stepped.begin_save();
    for (int i = 0; i < 12; ++i) {
        assert(stepped.save_step(next) == MSPM0::FlashJournal::StepResult::busy);
    }
    assert(stepped.saving() && stepped.saved_bytes() > 0);
    stepped.abort_save();
    assert(!stepped.saving());
    MSPM0::FlashJournal after_abort;
    after_abort.load(loaded);
    assert(memcmp(loaded, prior, sizeof(loaded)) == 0);

    // A change above saved_bytes() during an incremental save is captured by it.
    stepped.begin_save();
    unsigned steps = 0;
    MSPM0::FlashJournal::StepResult result;
    while ((result = stepped.save_step(next)) == MSPM0::FlashJournal::StepResult::busy) {
        if (++steps == 7) {
            assert(stepped.saved_bytes() < sizeof(next) - 1);
            next[sizeof(next) - 1] = 0x5A;
        }
    }
    assert(result == MSPM0::FlashJournal::StepResult::done);
    MSPM0::FlashJournal after_step;
    after_step.load(loaded);
    assert(memcmp(loaded, next, sizeof(loaded)) == 0);
    printf("PASS: blank flash, slot rotation, rollback at %u interrupted writes, CRC rejection, "
           "aborted and incremental saves (%u steps)\n", failures, steps + 1);
}
