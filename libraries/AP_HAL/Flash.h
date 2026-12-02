/*
  interface to flash read/write
 */
#pragma once

#include <stdint.h>
#include "AP_HAL_Boards.h"
#include "AP_HAL_Namespace.h"

class AP_HAL::Flash {
public:
    virtual uint32_t getpageaddr(uint32_t page) = 0;
    virtual uint32_t getpagesize(uint32_t page) = 0;
    virtual uint32_t getnumpages(void) = 0;
    virtual bool erasepage(uint32_t page) = 0;
    virtual bool write(uint32_t addr, const void *buf, uint32_t count) = 0;
    virtual void keep_unlocked(bool set) = 0;
    virtual bool ispageerased(uint32_t page) = 0;

#if AP_HAL_FLASH_SPARE_PAGES_ENABLED
    // the run of whole pages the running firmware leaves unused - past
    // it and clear of storage and crash dumps - for one library to keep
    // data in; false if there are none. A firmware update can erase them,
    // or give them to a larger firmware, so data kept there must check it
    // is still whole. An STM32H7 has them only where the board reserves
    // them, as its bootloader then checks them for the ECC errors an
    // interrupted erase or write leaves, and erases them alone.
    virtual bool get_spare_pages(uint32_t &first_page, uint32_t &num_pages) { return false; }
#endif
};
