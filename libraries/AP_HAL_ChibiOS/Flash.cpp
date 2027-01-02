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

   flash pages the firmware leaves unused
 */

#include "Flash.h"

#if AP_HAL_FLASH_SPARE_PAGES_ENABLED

#include "Storage.h"
#include "hwdef/common/stm32_util.h"

// a board reserves spare flash, or crash dumps leave the flash after the
// firmware spare, except on an STM32H7, whose bootloader erases the whole
// firmware for an ECC error there
#if defined(HAL_SPARE_FLASH_START) || (!AP_CRASHDUMP_FLASH_ENABLED && !defined(STM32H7))
#define HAVE_SPARE_FLASH 1
#else
#define HAVE_SPARE_FLASH 0
#endif

#if HAVE_SPARE_FLASH
extern "C" {
    // the flash after the firmware, up to storage or the end of the flash
    extern uint32_t __crash_log_base__;
    extern uint32_t __crash_log_end__;
}

// pages parameter storage keeps, by the flash driver's numbering
static bool is_storage_page(uint32_t page)
{
#if defined(STORAGE_FLASH_PAGE) && !defined(HAL_USE_EMPTY_STORAGE)
#if AP_FLASH_STORAGE_DOUBLE_PAGE
    const uint32_t storage_pages = 4;
#else
    const uint32_t storage_pages = 2;
#endif
    const uint32_t first_storage_page = STORAGE_FLASH_PAGE;
    return page >= first_storage_page && page < first_storage_page + storage_pages;
#else
    return false;
#endif
}
#endif  // HAVE_SPARE_FLASH

/*
  A board that reserves flash with SPARE_FLASH_KB has its spare pages
  there, and its bootloader keeps them apart from the firmware. Otherwise
  the linker gives the flash after the firmware to crash dumps, and where
  they are kept elsewhere, the whole pages of it are spare; the bootloader
  counts those as firmware. On an STM32H7 it checks them for ECC errors
  with the firmware and erases the firmware too if it finds one, as a
  power cut during an erase or a write leaves, so there an H7 has spare
  pages only where it reserves them. On a board that runs from external
  flash that
  region is in the external flash, where none of these pages lie, so there
  are none. Pages parameter storage uses are left out by number too, as on
  some boards the linker and the driver place them differently. Pages the
  hardware write-protects, and those above the first 1MB of the STM32F427
  revisions whose upper bank is unreliable, are not spare.
 */
bool ChibiOS::Flash::get_spare_pages(uint32_t &first_page, uint32_t &num_pages)
{
#if !HAVE_SPARE_FLASH
    return false;
#else
#ifdef HAL_SPARE_FLASH_START
    const uintptr_t start = HAL_SPARE_FLASH_START;
    uintptr_t end = start + HAL_SPARE_FLASH_SIZE_KB * 1024U;
#else
    const uintptr_t start = reinterpret_cast<uintptr_t>(&__crash_log_base__);
    uintptr_t end = reinterpret_cast<uintptr_t>(&__crash_log_end__);
#endif
#ifdef STM32F427xx
    static constexpr uintptr_t F427_RELIABLE_END = 0x08100000;
    if (check_limit_flash_1M() && end > F427_RELIABLE_END) {
        end = F427_RELIABLE_END;
    }
#endif
    num_pages = 0;
    for (uint32_t page = 0; page < getnumpages(); page++) {
        const uintptr_t addr = getpageaddr(page);
        if (addr >= start && addr + getpagesize(page) <= end &&
            !is_storage_page(page) && !stm32_flash_ispageprotected(page)) {
            if (num_pages == 0) {
                first_page = page;
            }
            num_pages++;
        } else if (num_pages > 0) {
            break;
        }
    }
    return num_pages > 0;
#endif  // HAVE_SPARE_FLASH
}

#endif  // AP_HAL_FLASH_SPARE_PAGES_ENABLED
