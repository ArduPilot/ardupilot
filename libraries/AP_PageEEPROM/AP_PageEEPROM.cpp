/*
 * driver for SPI Page EEPROM persistent memory devices (ST M95P08)
 */

#include "AP_PageEEPROM.h"
#include <AP_Math/crc.h>
#include <AP_Math/AP_Math.h>

#if defined(HAL_WITH_PAGE_EEPROM) && HAL_WITH_PAGE_EEPROM
extern const AP_HAL::HAL &hal;

// SPI opcodes
static const uint8_t PageEEPROM_READ        = 0x03;
static const uint8_t PageEEPROM_WREN        = 0x06;
static const uint8_t PageEEPROM_WRITE       = 0x02;
static const uint8_t PageEEPROM_READ_STATUS = 0x05;
static const uint8_t PageEEPROM_JEDID       = 0x9f;

// status register
static const uint8_t PageEEPROM_STATUS_BUSY = 0x01;

#define PAGE_EEPROM_RETRIES 10
#define PAGE_EEPROM_DELAY_MS 10
// tPW is 4.5 ms max (DS13999)
#define PAGE_EEPROM_WRITE_TIMEOUT_US 10000

/*
 * list of supported devices
 */
const AP_PageEEPROM::pg_eeprom_id AP_PageEEPROM::pg_eeprom_ids[] = {
    { 0x20, 0x00, 0x14, 1024, 512 },  // M95P08-I
};

// initialise the driver
bool AP_PageEEPROM::init(void)
{
    dev = hal.spi->get_device_ptr("pg_eeprom");
    if (!dev) {
        DEV_PRINTF("No Page EEPROM device\n");
        return false;
    }

    dev_sem = dev->get_semaphore();

    struct st_jedid {
        uint8_t id1;
        uint8_t id2;
        uint8_t memory_density;
    };

    uint8_t jedid[sizeof(st_jedid)];

    {
        WITH_SEMAPHORE(dev_sem);
        // a write started before a reset may still be running
        wait_ready();
        if (!dev->read_registers(PageEEPROM_JEDID, jedid, sizeof(jedid))) {
            return false;
        }
    }

    for (uint8_t i = 0; i < ARRAY_SIZE(pg_eeprom_ids); i++) {
        const st_jedid *st = (const st_jedid *) jedid;
        if (pg_eeprom_ids[i].id1 == st->id1 &&
            pg_eeprom_ids[i].id2 == st->id2 &&
            pg_eeprom_ids[i].memory_density == st->memory_density) {
            id = i;
            break;
        }
    }

    if (id == UINT8_MAX) {
        DEV_PRINTF("Unknown Page EEPROM device\n");
        return false;
    }

    return true;
}

/*
 * send a command and offset
 */
bool AP_PageEEPROM::send_offset(uint8_t cmd, uint32_t offset) const
{
    uint8_t b[4] = { cmd,
                     uint8_t((offset>>16)&0xFF),
                     uint8_t((offset>>8)&0xFF),
                     uint8_t(offset&0xFF)
    };
    return dev->transfer(b, sizeof(b), nullptr, 0);
}

// read from device
bool AP_PageEEPROM::read(uint32_t offset, uint8_t *buf, uint32_t size)
{
    // reads past the end roll over to 0
    if ((size > get_size()) ||
        (offset > (get_size() - size))) {
        return false;
    }
    const uint8_t maxread = 128;
    while (size > maxread) {
        if (!read(offset, buf, maxread)) {
            return false;
        }
        offset += maxread;
        buf += maxread;
        size -= maxread;
    }

    for (uint8_t r=0; r<PAGE_EEPROM_RETRIES; r++) {
        if (r != 0) {
            hal.scheduler->delay(PAGE_EEPROM_DELAY_MS);
        }
        /*
          transfer each block twice and compare with a crc. This is to
          prevent transient errors from causing parameter corruption
         */
        bool ok;
        {
            WITH_SEMAPHORE(dev_sem);
            dev->set_chip_select(true);
            ok = send_offset(PageEEPROM_READ, offset) &&
                 dev->transfer(nullptr, 0, buf, size);
            dev->set_chip_select(false);
        }

        uint32_t crc1 = crc_crc32(0, buf, size);

        {
            WITH_SEMAPHORE(dev_sem);
            dev->set_chip_select(true);
            ok = ok && send_offset(PageEEPROM_READ, offset) &&
                 dev->transfer(nullptr, 0, buf, size);
            dev->set_chip_select(false);
        }

        uint32_t crc2 = crc_crc32(0, buf, size);

        if (ok && crc1 == crc2) {
            return true;
        }
    }

    return false;
}

// write to device
bool AP_PageEEPROM::write(uint32_t offset, const uint8_t *buf, uint32_t size)
{
    // Don't allow writes outside of the Page EEPROM memory
    if ((size > get_size()) ||
        (offset > (get_size() - size))) {
        return false;
    }

    const uint16_t page_size = pg_eeprom_ids[id].size_page_byte;

    for (uint8_t r=0; r<PAGE_EEPROM_RETRIES; r++) {
        if (r != 0) {
            hal.scheduler->delay(PAGE_EEPROM_DELAY_MS);
        }

        // PGWR wraps within a 512-byte page: write one page at a time
        uint32_t pos = offset;
        const uint8_t *src = buf;
        uint32_t remaining = size;
        bool ready = true;
        while (remaining > 0 && ready) {
            uint32_t chunk = MIN(remaining, page_size - (pos % page_size));

            {
                // the bus is shared: hold it only for the commands, not the write time
                WITH_SEMAPHORE(dev_sem);
                dev->set_chip_select(true);
                dev->transfer(&PageEEPROM_WREN, 1, nullptr, 0);
                dev->set_chip_select(false);

                dev->set_chip_select(true);
                send_offset(PageEEPROM_WRITE, pos);
                dev->transfer(src, chunk, nullptr, 0);
                dev->set_chip_select(false);
            }

            ready = wait_ready();

            pos += chunk;
            src += chunk;
            remaining -= chunk;
        }
        if (!ready) {
            continue;
        }

        // verify the first 32 bytes of every write
        uint8_t rbuf[32];
        const uint8_t nverify = MIN(size, sizeof(rbuf));

        WITH_SEMAPHORE(dev_sem);
        dev->set_chip_select(true);
        const bool ok = send_offset(PageEEPROM_READ, offset) &&
                        dev->transfer(nullptr, 0, rbuf, nverify);
        dev->set_chip_select(false);

        if (ok && memcmp(buf, rbuf, nverify) == 0) {
            return true;
        }
    }

    return false;
}

uint8_t AP_PageEEPROM::read_status(void)
{
    WITH_SEMAPHORE(dev_sem);
    uint8_t status;
    // a failed read reports busy, so wait_ready() times out
    if (!dev->transfer(&PageEEPROM_READ_STATUS, 1, &status, 1)) {
        return PageEEPROM_STATUS_BUSY;
    }
    return status;
}

bool AP_PageEEPROM::busy(void)
{
    return (read_status() & PageEEPROM_STATUS_BUSY) != 0;
}

bool AP_PageEEPROM::wait_ready(void)
{
    const uint32_t t = AP_HAL::micros();
    while (busy()) {
        if (AP_HAL::micros() - t > PAGE_EEPROM_WRITE_TIMEOUT_US) {
            return false;
        }
        hal.scheduler->delay_microseconds(100);
    }
    return true;
}
#endif // HAL_WITH_PAGE_EEPROM
