/*
 * driver for Page EEPROM persistent memory devices
 */

#pragma once

#include <AP_Common/AP_Common.h>
#include <AP_HAL/AP_HAL.h>

#if defined(HAL_WITH_PAGE_EEPROM) && HAL_WITH_PAGE_EEPROM
class AP_PageEEPROM {
public:
    // initialise the driver
    bool init(void);

    // get size in bytes
    uint32_t get_size(void) const { return (id == UINT8_MAX) ? 0 : pg_eeprom_ids[id].size_kbyte * 1024UL; }

    // read from device
    // retries PAGE_EEPROM_RETRIES times until two successive reads return matching CRC
    bool read(uint32_t offset, uint8_t * const buf, uint32_t size);

    // write to device; verifies only the first 32 bytes
    bool write(uint32_t offset, uint8_t const * const buf, uint32_t size);

private:
    AP_HAL::SPIDevice *dev;
    AP_HAL::Semaphore *dev_sem;

    struct pg_eeprom_id {
        uint8_t id1;
        uint8_t id2;
        uint8_t memory_density;
        uint16_t size_kbyte;
        uint16_t size_page_byte;
    };
    static const struct pg_eeprom_id pg_eeprom_ids[];
    uint8_t id = UINT8_MAX;

    bool send_offset(uint8_t cmd, uint32_t offset) const;

    uint8_t read_status(void);
    bool busy(void);

    // false if still busy after PAGE_EEPROM_WRITE_TIMEOUT_US
    bool wait_ready(void);
};
#endif // HAL_WITH_PAGE_EEPROM
