// SPDX-License-Identifier: GPL-3.0-or-later

#include "ImageUpdate.h"
#include "ImageCRC.h"
#include <string.h>

_Static_assert(MSPM0_BOOT_LIMIT == MSPM0_APP_START, "Boot and application overlap");
_Static_assert(MSPM0_APP_START + MSPM0_APP_CAPACITY == MSPM0_STAGE_START, "Application and staging overlap");
_Static_assert(MSPM0_STAGE_START + MSPM0_APP_CAPACITY == MSPM0_PARAMS_START, "Staging and parameters overlap");
_Static_assert(MSPM0_PARAMS_START + MSPM0_PARAMS_SLOTS * MSPM0_PARAMS_SLOT_SIZE == MSPM0_ACTIVE_MANIFEST,
               "Parameters and active manifest overlap");
_Static_assert(MSPM0_ACTIVE_MANIFEST + MSPM0_FLASH_SECTOR == MSPM0_STAGE_MANIFEST &&
               MSPM0_STAGE_MANIFEST + MSPM0_FLASH_SECTOR == MSPM0_FLASH_END, "Invalid manifest sectors");
_Static_assert(sizeof(MSPM0_ImageHeader) == 16U, "Invalid image header size");

bool mspm0_image_header_valid(const MSPM0_ImageHeader *header)
{
    return header->size >= 192U && header->size <= MSPM0_APP_CAPACITY &&
           header->origin == MSPM0_APP_START && header->magic == MSPM0_IMAGE_MAGIC;
}

static bool check_image(uint32_t address, const MSPM0_ImageHeader *header, uint32_t vectors[2])
{
    if (!mspm0_image_header_valid(header) ||
        !mspm0_flash_read(address, vectors, 2U * sizeof(uint32_t))) {
        return false;
    }
    const uint32_t reset = vectors[1] & ~1U;
    if (vectors[0] != MSPM0_APP_STACK_TOP || (vectors[1] & 1U) == 0 ||
        reset < header->origin + 192U || reset >= header->origin + header->size) {
        return false;
    }

    uint8_t block[128];
    uint32_t remainder = header->size;
    uint32_t crc = UINT32_MAX;
    while (remainder != 0) {
        const uint32_t len = remainder > sizeof(block) ? sizeof(block) : remainder;
        if (!mspm0_flash_read(address, block, len)) {
            return false;
        }
        crc = mspm0_crc32(crc, block, len);
        address += len;
        remainder -= len;
    }
    return ~crc == header->crc;
}

bool mspm0_stage_clear(void)
{
    return mspm0_flash_erase_sector(MSPM0_STAGE_MANIFEST);
}

bool mspm0_stage_write(uint32_t offset, const uint8_t *data, size_t length)
{
    if (offset % 8U != 0 || offset > MSPM0_APP_CAPACITY || length > MSPM0_APP_CAPACITY - offset) {
        return false;
    }
    uint32_t address = MSPM0_STAGE_START + offset;
    while (length != 0) {
        if (address % MSPM0_FLASH_SECTOR == 0 && !mspm0_flash_erase_sector(address)) {
            return false;
        }
        uint32_t word[2] = {UINT32_MAX, UINT32_MAX};
        const size_t len = length >= 8U ? 8U : length;
        memcpy(word, data, len);
        if (!mspm0_flash_program_word(address, word)) {
            return false;
        }
        data += len;
        address += 8;
        length -= len;
    }
    return true;
}

static bool commit_header(uint32_t address, const MSPM0_ImageHeader *header)
{
    const uint32_t first[2] = {header->size, header->crc};
    const uint32_t last[2] = {header->origin, header->magic};
    return mspm0_flash_program_word(address, first) &&
           mspm0_flash_program_word(address + 8U, last);
}

bool mspm0_stage_commit(const MSPM0_ImageHeader *header)
{
    uint32_t vectors[2];
    return check_image(MSPM0_STAGE_START, header, vectors) &&
           commit_header(MSPM0_STAGE_MANIFEST, header);
}

static bool copy_staged_image(const MSPM0_ImageHeader *header)
{
    uint32_t word[2];
    for (uint32_t offset = 0; offset < header->size; offset += sizeof(word)) {
        const uint32_t dst = MSPM0_APP_START + offset;
        if ((offset % MSPM0_FLASH_SECTOR == 0 && !mspm0_flash_erase_sector(dst)) ||
            !mspm0_flash_read(MSPM0_STAGE_START + offset, word, sizeof(word)) ||
            !mspm0_flash_program_word(dst, word)) {
            return false;
        }
    }
    return true;
}

bool mspm0_select_application(uint32_t vectors[2])
{
    MSPM0_ImageHeader active;
    const bool valid_active = mspm0_flash_read(MSPM0_ACTIVE_MANIFEST, &active, sizeof(active)) &&
                              check_image(MSPM0_APP_START, &active, vectors);
    MSPM0_ImageHeader staged;
    uint32_t staged_vectors[2];
    if (!mspm0_flash_read(MSPM0_STAGE_MANIFEST, &staged, sizeof(staged)) ||
        !check_image(MSPM0_STAGE_START, &staged, staged_vectors)) {
        return valid_active;
    }
    if (valid_active && active.size == staged.size && active.crc == staged.crc) {
        // A reset after committing the active image needs no second copy.
        (void)mspm0_stage_clear();
        return true;
    }

    if (!copy_staged_image(&staged) || !check_image(MSPM0_APP_START, &staged, vectors) ||
        !mspm0_flash_erase_sector(MSPM0_ACTIVE_MANIFEST) ||
        !commit_header(MSPM0_ACTIVE_MANIFEST, &staged)) {
        return false;
    }
    // Keep a valid staging image until the primary CRC and manifest are committed.
    (void)mspm0_stage_clear();
    return true;
}
