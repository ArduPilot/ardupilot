// SPDX-License-Identifier: GPL-3.0-or-later

#include <AP_HAL/AP_HAL.h>
#include "Storage.h"
#include "native.h"

static_assert(HAL_STORAGE_SIZE == MSPM0::FlashJournal::payload_size, "Wrong parameter storage size");

void MSPM0::Storage::init()
{
    if (eflStart(&EFLD1, nullptr) != MSG_OK) {
        AP_HAL::panic("EFL start");
    }
    journal.load(data);
}

bool MSPM0::Storage::erase()
{
    memset(data, 0, sizeof(data));
    dirty = true;
    return flush();
}

void MSPM0::Storage::read_block(void *dst, uint16_t offset, size_t n)
{
    if (offset <= sizeof(data) && n <= sizeof(data) - offset) {
        memcpy(dst, data + offset, n);
    } else {
        memset(dst, 0, n);
    }
}

void MSPM0::Storage::write_block(uint16_t offset, const void *src, size_t n)
{
    if (offset > sizeof(data) || n > sizeof(data) - offset || memcmp(data + offset, src, n) == 0) {
        return;
    }
    // A save in progress has already programmed bytes below saved_bytes(). If the
    // change reaches into them the slot would not match the data, so restart.
    if (journal.saving() && offset < journal.saved_bytes()) {
        journal.abort_save();
    }
    memcpy(data + offset, src, n);
    dirty = true;
    next_flush_ms = AP_HAL::millis() + 350U;
}

// Called once per main loop pass. Each call does one erase or a short program run.
void MSPM0::Storage::_timer_tick()
{
    if (journal.saving()) {
        step();
        return;
    }
    if (dirty && int32_t(AP_HAL::millis() - next_flush_ms) >= 0) {
        next_flush_ms = AP_HAL::millis() + 1000U;
        dirty = false;
        journal.begin_save();
        step();
    }
}

void MSPM0::Storage::step()
{
    switch (journal.save_step(data)) {
    case FlashJournal::StepResult::busy:
        break;
    case FlashJournal::StepResult::done:
        write_failed = false;
        break;
    case FlashJournal::StepResult::failed:
        write_failed = true;
        dirty = true;
        break;
    }
}

// Blocking save, used before reboot and by erase().
bool MSPM0::Storage::flush()
{
    if (dirty) {
        dirty = false;
        if (!journal.saving()) {
            journal.begin_save();
        }
    }
    while (journal.saving()) {
        step();
    }
    return !write_failed;
}
