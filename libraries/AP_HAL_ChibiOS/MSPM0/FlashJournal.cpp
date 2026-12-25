// SPDX-License-Identifier: GPL-3.0-or-later

#include "FlashJournal.h"
#include "FlashOps.h"
#include "ImageCRC.h"
#include <string.h>

#ifdef MSPM0_CHIBIOS
#include "native.h"
#endif

namespace {

#ifdef MSPM0_CHIBIOS
bool journal_read(uint32_t address, void *data, size_t length)
{
    return flashRead(&EFLD1, address - MSPM0_PARAMS_START, length,
                     static_cast<uint8_t *>(data)) == FLASH_NO_ERROR;
}

bool journal_program(uint32_t address, const uint32_t *data)
{
    return flashProgram(&EFLD1, address - MSPM0_PARAMS_START, 8,
                        reinterpret_cast<const uint8_t *>(data)) == FLASH_NO_ERROR;
}

int journal_erase_step(uint32_t address)
{
    if (EFLD1.state != FLASH_ERASE) {
        const uint32_t sector = (address - MSPM0_PARAMS_START) / MSPM0_FLASH_SECTOR;
        // Return to the main loop before querying a newly issued command.
        return flashStartEraseSector(&EFLD1, sector) == FLASH_NO_ERROR ? 0 : -1;
    }
    const auto result = flashQueryErase(&EFLD1, nullptr);
    return result == FLASH_BUSY_ERASING ? 0 : (result == FLASH_NO_ERROR ? 1 : -1);
}
#else
// The host simulator has no RTOS.
constexpr auto journal_read = mspm0_flash_read;
constexpr auto journal_program = mspm0_flash_program_word;
constexpr auto journal_erase_step = mspm0_flash_param_erase_step;
#endif


constexpr uint32_t commit_marker = 0x4D30504DU;
constexpr uint32_t header_size = 16;
static_assert(header_size + MSPM0::FlashJournal::payload_size <= MSPM0_PARAMS_SLOT_SIZE,
              "Parameter snapshot does not fit");
static_assert(MSPM0_PARAMS_START + MSPM0_PARAMS_SLOTS * MSPM0_PARAMS_SLOT_SIZE <= MSPM0_FLASH_END,
              "Parameter partitions exceed MAIN flash");

uint32_t slot_address(unsigned slot)
{
    return MSPM0_PARAMS_START + slot * MSPM0_PARAMS_SLOT_SIZE;
}

// Inverted encoding allows a logical zero to remain in the erased state.
void invert_words(uint32_t (&words)[2])
{
    words[0] = ~words[0];
    words[1] = ~words[1];
}

// Word programs per save step: 16 x 8 bytes keeps each step well under a millisecond.
constexpr uint32_t program_step_bytes = 128;

bool payload_crc(uint32_t address, uint32_t &crc_out, uint8_t *data)
{
    uint32_t crc = UINT32_MAX;
    for (unsigned offset = 0; offset < MSPM0::FlashJournal::payload_size; offset += 8U) {
        uint32_t word[2];
        if (!journal_read(address + header_size + offset, word, sizeof(word))) {
            return false;
        }
        invert_words(word);
        crc = mspm0_crc32(crc, word, sizeof(word));
        if (data != nullptr) {
            memcpy(data + offset, word, sizeof(word));
        }
    }
    crc_out = ~crc;
    return true;
}

bool snapshot(uint32_t address, uint32_t expected_crc, uint8_t *data)
{
    uint32_t crc;
    return payload_crc(address, crc, data) && crc == expected_crc;
}

}

void MSPM0::FlashJournal::load(uint8_t (&data)[payload_size])
{
    active_slot = -1;
    for (unsigned slot = 0; slot < MSPM0_PARAMS_SLOTS; ++slot) {
        uint32_t header[4];
        const uint32_t address = slot_address(slot);
        if (!journal_read(address, header, sizeof(header)) ||
            header[2] != commit_marker || header[3] != ~header[0] ||
            (active_slot >= 0 && int32_t(header[0] - generation) <= 0) ||
            !snapshot(address, header[1], nullptr)) {
            continue;
        }
        active_slot = slot;
        generation = header[0];
    }
    uint32_t header[2];
    if (active_slot < 0 || !journal_read(slot_address(active_slot), header, sizeof(header)) ||
        !snapshot(slot_address(active_slot), header[1], data)) {
        memset(data, 0, sizeof(data));
    }
}

bool MSPM0::FlashJournal::save(const uint8_t (&data)[payload_size])
{
    begin_save();
    for (;;) {
        switch (save_step(data)) {
        case StepResult::busy:
            break;
        case StepResult::done:
            return true;
        case StepResult::failed:
            return false;
        }
    }
}

void MSPM0::FlashJournal::begin_save()
{
    target = (active_slot + 1) % MSPM0_PARAMS_SLOTS;
    phase = Phase::erase;
    offset = 0;
}

// The slot header {generation, crc} and the commit word are both programmed after
// the payload, so a slot interrupted at any step has no commit marker and is ignored.
MSPM0::FlashJournal::StepResult MSPM0::FlashJournal::save_step(const uint8_t (&data)[payload_size])
{
    const uint32_t address = slot_address(target);
    switch (phase) {
    case Phase::idle:
        return StepResult::failed;

    case Phase::erase: {
        const int result = journal_erase_step(address + offset);
        if (!result) {
            return StepResult::busy;
        }
        if (result < 0) {
            break;
        }
        offset += MSPM0_FLASH_SECTOR;
        if (offset >= MSPM0_PARAMS_SLOT_SIZE) {
            phase = Phase::program;
            offset = 0;
        }
        return StepResult::busy;

    }
    case Phase::program: {
        const uint32_t end = offset + program_step_bytes < uint32_t(payload_size) ?
                             offset + program_step_bytes : uint32_t(payload_size);
        for (; offset < end; offset += 8U) {
            uint32_t word[2];
            memcpy(word, data + offset, sizeof(word));
            invert_words(word);
            if (word[0] == UINT32_MAX && word[1] == UINT32_MAX) {
                continue;
            }
            uint32_t readback[2];
            if (!journal_program(address + header_size + offset, word) ||
                !journal_read(address + header_size + offset, readback, sizeof(readback)) ||
                memcmp(readback, word, sizeof(word)) != 0) {
                phase = Phase::idle;
                return StepResult::failed;
            }
        }
        if (offset >= payload_size) {
            phase = Phase::verify;
            offset = 0;
            verify_crc = UINT32_MAX;
        }
        return StepResult::busy;
    }

    case Phase::verify:
        for (unsigned n = 0; n < program_step_bytes && offset < payload_size; n += 8U, offset += 8U) {
            uint32_t word[2];
            if (!journal_read(address + header_size + offset, word, sizeof(word))) {
                phase = Phase::idle;
                return StepResult::failed;
            }
            invert_words(word);
            if (memcmp(word, data + offset, sizeof(word)) != 0) {
                phase = Phase::idle;
                return StepResult::failed;
            }
            verify_crc = mspm0_crc32(verify_crc, word, sizeof(word));
        }
        if (offset == payload_size) {
            phase = Phase::commit;
        }
        return StepResult::busy;

    case Phase::commit: {
        const uint32_t next = generation + 1;
        const uint32_t crc = ~verify_crc;
        const uint32_t header[2] = {next, crc};
        const uint32_t commit[2] = {commit_marker, ~next};
        if (!journal_program(address, header) ||
            !journal_program(address + 8U, commit)) {
            break;
        }
        phase = Phase::idle;
        active_slot = target;
        generation = next;
        return StepResult::done;
    }
    }
    phase = Phase::idle;
    return StepResult::failed;
}
