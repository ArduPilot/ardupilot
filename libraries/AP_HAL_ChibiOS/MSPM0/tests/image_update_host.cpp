// SPDX-License-Identifier: GPL-3.0-or-later

#include "ImageUpdate.h"
#include "ImageCRC.h"

#include <cassert>
#include <cstdio>
#include <cstring>

namespace {
uint8_t flash[MSPM0_FLASH_END];
uint8_t snapshot[sizeof(flash)];
int operations_until_failure = -1;

bool fail_operation()
{
    if (operations_until_failure == 0) {
        operations_until_failure = -1;
        return true;
    }
    if (operations_until_failure > 0) {
        --operations_until_failure;
    }
    return false;
}

MSPM0_ImageHeader make_image(uint8_t *data, size_t length, uint8_t fill)
{
    memset(data, fill, length);
    const uint32_t vectors[2] = {MSPM0_APP_STACK_TOP, (MSPM0_APP_START + 256U) | 1U};
    memcpy(data, vectors, sizeof(vectors));
    return {uint32_t(length), ~mspm0_crc32(UINT32_MAX, data, length),
            MSPM0_APP_START, MSPM0_IMAGE_MAGIC};
}

void check_params()
{
    for (uint32_t addr = MSPM0_PARAMS_START; addr < MSPM0_ACTIVE_MANIFEST; ++addr) {
        assert(flash[addr] == 0x7B);
    }
}
}

bool mspm0_flash_read(uint32_t address, void *data, size_t length)
{
    assert(address <= sizeof(flash) && length <= sizeof(flash) - address);
    memcpy(data, flash + address, length);
    return true;
}

bool mspm0_flash_erase_sector(uint32_t address)
{
    assert(address >= MSPM0_APP_START && address < MSPM0_FLASH_END);
    assert(address % MSPM0_FLASH_SECTOR == 0);
    assert(address < MSPM0_PARAMS_START || address >= MSPM0_ACTIVE_MANIFEST);
    const bool fail = fail_operation();
    memset(flash + address, 0xFF, fail ? MSPM0_FLASH_SECTOR / 2 : MSPM0_FLASH_SECTOR);
    return !fail;
}

bool mspm0_flash_program_word(uint32_t address, const uint32_t data[2])
{
    assert(address >= MSPM0_APP_START && address < MSPM0_FLASH_END);
    assert(address % 8 == 0);
    assert(address < MSPM0_PARAMS_START || address >= MSPM0_ACTIVE_MANIFEST);
    for (unsigned i = 0; i < 8; ++i) {
        assert(flash[address + i] == 0xFF);
    }
    const bool fail = fail_operation();
    memcpy(flash + address, data, fail ? 4 : 8);
    return !fail;
}

int main()
{
    assert(~mspm0_crc32(UINT32_MAX, "123456789", 9) == 0xCBF43926U);
    memset(flash, 0xFF, sizeof(flash));
    memset(flash + MSPM0_PARAMS_START, 0x7B, MSPM0_ACTIVE_MANIFEST - MSPM0_PARAMS_START);
    uint32_t vectors[2];
    assert(!mspm0_select_application(vectors));

    uint8_t before[1392];
    const auto active = make_image(before, sizeof(before), 0xA5);
    memcpy(flash + MSPM0_ACTIVE_MANIFEST, &active, sizeof(active));
    memcpy(flash + MSPM0_APP_START, before, sizeof(before));
    assert(mspm0_select_application(vectors));

    uint8_t next[1521];
    const auto stage = make_image(next, sizeof(next), 0x5A);
    assert(mspm0_stage_clear());
    assert(!mspm0_stage_write(MSPM0_APP_CAPACITY, next, 1));
    assert(mspm0_stage_write(0, next, 240U));
    uint32_t offset = 240;
    while (offset < sizeof(next)) {
        const auto count = sizeof(next) - offset >= 256 ? 256 : sizeof(next) - offset;
        assert(mspm0_stage_write(offset, next + offset, count));
        offset += count;
    }

    auto corrupted = stage;
    corrupted.crc ^= 1U;
    assert(!mspm0_stage_commit(&corrupted));
    assert(mspm0_select_application(vectors));
    assert(memcmp(flash + MSPM0_APP_START, before, sizeof(before)) == 0);
    assert(mspm0_stage_commit(&stage));
    memcpy(snapshot, flash, sizeof(flash));

    flash[MSPM0_STAGE_START + 300] ^= 1U;
    assert(mspm0_select_application(vectors));
    assert(memcmp(flash + MSPM0_APP_START, before, sizeof(before)) == 0);

    constexpr int operations = (sizeof(next) + 7) / 8 + 2 + 2 + 2;
    for (int interruption = 0; interruption < operations; ++interruption) {
        memcpy(flash, snapshot, sizeof(flash));
        operations_until_failure = interruption;
        (void)mspm0_select_application(vectors);

        operations_until_failure = -1;
        assert(mspm0_select_application(vectors));
        assert(memcmp(flash + MSPM0_APP_START, next, sizeof(next)) == 0);
        assert(memcmp(flash + MSPM0_ACTIVE_MANIFEST, &stage, sizeof(stage)) == 0);
        check_params();
    }
    printf("PASS: staged image length/CRC/vector checks, %d interrupted installs, parameters preserved\n",
           operations);
}
