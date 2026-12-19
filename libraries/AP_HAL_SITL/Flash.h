/*
   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program.  If not, see <http://www.gnu.org/licenses/>.

   Spare flash pages, emulated in a file so they keep their contents
   across reboots, and mapped at a fixed address below 4GB so a page's
   address fits the interface's 32 bits. Writes follow an STM32H7's rules:
   whole 32-byte flash words, each written only once after an erase. The
   mapping is read-only except where erasepage() and write() are storing,
   so a stray store into flash faults here as it would misbehave on a
   board.
 */
#pragma once

#include <AP_HAL/AP_HAL.h>

#if CONFIG_HAL_BOARD == HAL_BOARD_SITL

#include <AP_HAL_Empty/AP_HAL_Empty_Namespace.h>
#include "AP_HAL_SITL_Namespace.h"

#if AP_HAL_FLASH_SPARE_PAGES_ENABLED

class HALSITL::Flash : public AP_HAL::Flash
{
public:
    uint32_t getpageaddr(uint32_t page) override;
    uint32_t getpagesize(uint32_t page) override
    {
        return SECTOR_SIZE;
    }
    uint32_t getnumpages(void) override;
    bool erasepage(uint32_t page) override;
    bool write(uint32_t addr, const void *buf, uint32_t count) override;
    void keep_unlocked(bool set) override {}
    bool ispageerased(uint32_t page) override;
    bool get_spare_pages(uint32_t &first_page, uint32_t &num_pages) override;

    // delete the file, as SITL's -w wipes storage
    static void wipe();

private:
    // map the file on first use; false if it could not be
    bool init();

    // let erasepage() and write() store into count bytes of the mapping
    // from offset ofs, or stop them
    bool allow_writes(uint32_t ofs, uint32_t count, bool allow);

    static constexpr uint32_t SECTOR_SIZE = 128 * 1024;   // as an H7 sector
    static constexpr uint32_t NUM_SECTORS = 8;
    static constexpr uint32_t WRITE_SIZE = 32;            // an H7 flash word
    static constexpr uintptr_t BASE_ADDR = 0x60000000;    // below 4GB, clear of a Linux process's own mappings

    uint8_t *mem;       // the mapped file, or nullptr
    bool init_done;     // init() has been tried
    HAL_Semaphore sem;  // one caller at a time, as on a board
};

#endif  // AP_HAL_FLASH_SPARE_PAGES_ENABLED

namespace HALSITL {
// the flash SITL's HAL hands out: the spare pages emulated where a build
// uses them, otherwise the Empty HAL's
#if AP_HAL_FLASH_SPARE_PAGES_ENABLED
using FlashDriver = Flash;
#else
using FlashDriver = Empty::Flash;
#endif
}

#endif  // CONFIG_HAL_BOARD == HAL_BOARD_SITL
