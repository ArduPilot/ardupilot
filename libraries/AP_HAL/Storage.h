#pragma once

#include <stdint.h>
#include "AP_HAL_Boards.h"
#include "AP_HAL_Namespace.h"

class AP_HAL::Storage {
public:
    virtual void init() = 0;
    virtual bool erase();
    virtual void read_block(void *dst, uint16_t src, size_t n) = 0;
    virtual void write_block(uint16_t dst, const void* src, size_t n) = 0;
    virtual void _timer_tick(void) {};
    virtual bool healthy(void) { return true; }
#if defined(STM32H7) && defined(STORAGE_FLASH_PAGE) && !defined(HAL_BOOTLOADER_BUILD)
    virtual bool request_recovery(void) { return false; }
#endif
    virtual bool get_storage_ptr(void *&ptr, size_t &size) { return false; }
};
