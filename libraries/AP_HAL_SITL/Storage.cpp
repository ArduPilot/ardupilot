#include "Storage.h"

#include <AP_Vehicle/AP_Vehicle_Type.h>
#include <AP_HAL/AP_HAL.h>
#include "AP_HAL_SITL.h"

#include <assert.h>
#include <sys/types.h>
#include <sys/stat.h>
#include <fcntl.h>
#include <unistd.h>
#include <stdio.h>
#include <string.h>

#ifndef HAL_STORAGE_FILE
#if APM_BUILD_TYPE(APM_BUILD_Replay)
#define HAL_STORAGE_FILE "eeprom-replay.bin"
#elif APM_BUILD_TYPE(APM_BUILD_AP_Periph)
#define HAL_STORAGE_FILE "eeprom-periph.bin"
#else
#define HAL_STORAGE_FILE "eeprom.bin"
#endif
#endif

using namespace HALSITL;

extern HAL_SITL& hal;

/*
  emulate flash sector sizes
 */
#ifndef HAL_FLASH_SECTOR_SIZE
#if HAL_STORAGE_SIZE <= 16384
#define HAL_FLASH_SECTOR_SIZE (16*1024)
#elif HAL_STORAGE_SIZE <= 32768
#define HAL_FLASH_SECTOR_SIZE (32*1024)
#else
#define HAL_FLASH_SECTOR_SIZE (128*1024)
#endif
#endif

#ifndef HAL_FLASH_MIN_WRITE_SIZE
#define HAL_FLASH_MIN_WRITE_SIZE 1
#endif

#ifndef HAL_FLASH_ALLOW_UPDATE
#define HAL_FLASH_ALLOW_UPDATE 1
#endif

void Storage::_storage_open(void)
{
    if (_initialisedType != StorageBackend::None) {
        // don't reinit
        return;
    }

    _dirty_mask.clearall();

#define HAL_RAMTRON_ALLOW_FALLBACK 0

#if STORAGE_USE_FRAM
    if (hal.get_storage_fram_enabled()) {
        if (fram.init() && fram.read(0, _buffer, HAL_STORAGE_SIZE)) {
//        _save_backup();  // FIXME
            _initialisedType = StorageBackend::FRAM;
            return;
        }

#if !HAL_RAMTRON_ALLOW_FALLBACK
        AP_HAL::panic("Unable to init RAMTRON storage");
#endif
    }
#endif

#if STORAGE_USE_FLASH
    if (hal.get_storage_flash_enabled()) {
        // load from storage backend
        _flash_load();
        _initialisedType = StorageBackend::Flash;
        return;
    }
#endif // STORAGE_USE_FLASH

#if STORAGE_USE_POSIX
    if (hal.get_storage_posix_enabled()) {
        // if we have failed filesystem init don't try again (this is
        // initialised to zero in the constructor)
        if (log_fd == -1) {
            return;
        }

        log_fd = open(HAL_STORAGE_FILE, O_RDWR|O_CREAT, 0644);
        if (log_fd == -1) {
            hal.console->printf("open failed of " HAL_STORAGE_FILE "\n");
            return;
        }

        fcntl(log_fd, F_SETFD, FD_CLOEXEC);

        int ret = read(log_fd, _buffer, HAL_STORAGE_SIZE);
        if (ret < 0) {
            hal.console->printf("read failed for " HAL_STORAGE_FILE "\n");
            close(log_fd);
            log_fd = -1;
            return;
        }
        // pre-fill to full size
        if (lseek(log_fd, ret, SEEK_SET) != ret ||
            write(log_fd, &_buffer[ret], HAL_STORAGE_SIZE-ret) != HAL_STORAGE_SIZE-ret) {
            hal.console->printf("setup failed for " HAL_STORAGE_FILE "\n");
            close(log_fd);
            log_fd = -1;
            return;
        }
        _initialisedType = StorageBackend::SDCard;  // AKA POSIX
        return;
    }
#endif

//    ::printf("No storage backend enabled");
}

/*
  Mark lines dirty while holding _sem. The buffer update and dirty-bit
  changes must be serialized with flushing so a concurrent write cannot
  be lost when _timer_tick() takes a snapshot and clears its dirty bit.
*/
void Storage::_mark_dirty(uint16_t loc, uint16_t length)
{
    if (length == 0) {
        return;
    }
    uint16_t end = loc + length - 1;
    for (uint16_t line=loc>>STORAGE_LINE_SHIFT;
         line <= end>>STORAGE_LINE_SHIFT;
         line++) {
        _dirty_mask.set(line);
    }
}

void Storage::read_block(void *dst, uint16_t loc, size_t n)
{
    WITH_SEMAPHORE(_sem);
    if (loc >= sizeof(_buffer)-(n-1)) {
        return;
    }
    _storage_open();
    memcpy(dst, &_buffer[loc], n);
}

void Storage::write_block(uint16_t loc, const void *src, size_t n)
{
    WITH_SEMAPHORE(_sem);
    if (loc >= sizeof(_buffer)-(n-1)) {
        return;
    }
    if (memcmp(src, &_buffer[loc], n) != 0) {
        _storage_open();
        memcpy(&_buffer[loc], src, n);
        _mark_dirty(loc, n);
    }
}

void Storage::_timer_tick(void)
{
    // Serialize flushes without blocking buffer access during backend IO.
    WITH_SEMAPHORE(_timer_sem);
    uint8_t snapshot[STORAGE_LINE_SIZE];
    uint16_t i;
    StorageBackend backend;
    {
        WITH_SEMAPHORE(_sem);
        backend = _initialisedType;
        if (backend == StorageBackend::None) {
            return;
        }
        if (_dirty_mask.empty()) {
            _last_empty_ms = AP_HAL::millis();
            return;
        }

        // Write out one dirty line per tick.
        for (i=0; i<STORAGE_NUM_LINES; i++) {
            if (_dirty_mask.get(i)) {
                break;
            }
        }
        if (i == STORAGE_NUM_LINES) {
            return;
        }

        memcpy(snapshot, &_buffer[STORAGE_LINE_SIZE*i], sizeof(snapshot));
#if STORAGE_USE_FLASH
        if (backend == StorageBackend::Flash) {
            // Compaction and error recovery may write the whole storage image.
            memcpy(_flash_buffer, _buffer, sizeof(_buffer));
        }
#endif
        // A concurrent write must queue the line again, even while IO is pending.
        _dirty_mask.clear(i);
    }

    bool written = false;
    switch (backend) {
#if STORAGE_USE_FRAM
    case StorageBackend::FRAM:
        written = fram.write(STORAGE_LINE_SIZE*i, snapshot, sizeof(snapshot));
        break;
#endif
#if STORAGE_USE_POSIX
    case StorageBackend::SDCard:
        written = log_fd != -1 &&
            pwrite(log_fd, snapshot, sizeof(snapshot), STORAGE_LINE_SIZE*i) == sizeof(snapshot);
        break;
#endif
#if STORAGE_USE_FLASH
    case StorageBackend::Flash:
        written = _flash.write(STORAGE_LINE_SIZE*i, STORAGE_LINE_SIZE);
        break;
#endif
    default:
        break;
    }
    if (!written) {
        WITH_SEMAPHORE(_sem);
        _dirty_mask.set(i);
    }
}

#if STORAGE_USE_FLASH

/*
  load all data from flash
 */
void Storage::_flash_load(void)
{
    if (!_flash.init()) {
        AP_HAL::panic("unable to init flash storage");
    }
    memcpy(_buffer, _flash_buffer, sizeof(_buffer));
}

/*
  emulate writing to flash
 */
static int flash_fd = -1;

static uint32_t sitl_flash_getpageaddr(uint32_t page)
{
    return page * HAL_FLASH_SECTOR_SIZE;
}

static void sitl_flash_open(void)
{
    if (flash_fd == -1) {
        flash_fd = open("flash.dat", O_RDWR, 0644);
        if (flash_fd == -1) {
            flash_fd = open("flash.dat", O_RDWR|O_CREAT, 0644);
            if (flash_fd == -1) {
                AP_HAL::panic("Failed to open flash.dat");
            }
            if (ftruncate(flash_fd, 2*HAL_FLASH_SECTOR_SIZE) != 0) {
                AP_HAL::panic("Failed to create flash.dat");
            }
            uint8_t fill[HAL_FLASH_SECTOR_SIZE*2];
            memset(fill, 0xff, sizeof(fill));
            if (pwrite(flash_fd, fill, sizeof(fill), 0) != (ssize_t)sizeof(fill)) {
                AP_HAL::panic("Failed to fill flash.dat");
            }
        }
    }
}

static bool sitl_flash_write(uint32_t addr, const uint8_t *data, uint32_t length)
{
    sitl_flash_open();
    uint8_t old[length];
    if (pread(flash_fd, old, length, addr) != (ssize_t)length) {
        AP_HAL::panic("Failed to read flash.dat at %u len=%u", unsigned(addr), unsigned(length));
    }
#if defined(HAL_FLASH_MIN_WRITE_SIZE) && HAL_FLASH_MIN_WRITE_SIZE == 32
    if ((length % HAL_FLASH_MIN_WRITE_SIZE) != 0 || (addr % HAL_FLASH_MIN_WRITE_SIZE) != 0) {
        AP_HAL::panic("Attempt to write flash at %u length %u", addr, length);
    }
    // emulate H7 requirement that writes be to untouched bytes
    for (uint32_t i=0; i<length; i+= 32) {
        if (memcmp(&old[i], &data[i], 32) == 0) {
            continue;
        }
        for (uint32_t j=0; j<32; j++) {
            if (old[i+j] != 0xFF) {
                AP_HAL::panic("Attempt to write modified flash at %u length %u", addr+i+j, length);
            }
        }
    }
#endif
    // check that we are only ever clearing bits (real flash storage can only ever clear bits,
    // except for an erase
    for (uint32_t i=0; i<length; i++) {
#if HAL_FLASH_ALLOW_UPDATE
        // emulating flash that allows setting any bit from 1 to 0
        if (data[i] & ~old[i]) {
            AP_HAL::panic("Attempt to set flash byte 0x%02x from 0x%02x at %u", data[i], old[i], addr+i);
        }
#else
        // emulating flash that only allows update if whole byte is 0xFF
        if (data[i] != old[i] && old[i] != 0xFF) {
            AP_HAL::panic("Attempt to set flash byte 0x%02x from 0x%02x at %u", data[i], old[i], addr+i);
        }
#endif
    }
    return pwrite(flash_fd, data, length, addr) == (ssize_t)length;
}

static bool sitl_flash_read(uint32_t addr, uint8_t *data, uint32_t length)
{
    sitl_flash_open();
    return pread(flash_fd, data, length, addr) == (ssize_t)length;
}

static bool sitl_flash_erasepage(uint32_t page)
{
    uint8_t fill[HAL_FLASH_SECTOR_SIZE];
    memset(fill, 0xff, sizeof(fill));
    sitl_flash_open();
    bool ret = pwrite(flash_fd, fill, sizeof(fill), page * HAL_FLASH_SECTOR_SIZE) == sizeof(fill);
    printf("erase %u -> %u\n", page, ret);
    return ret;
}

/*
  callback to write data to flash
 */
bool Storage::_flash_write_data(uint8_t sector, uint32_t offset, const uint8_t *data, uint16_t length)
{
    size_t base_address = sitl_flash_getpageaddr(sector);
    bool ret = sitl_flash_write(base_address+offset, data, length);
    if (!ret && _flash_erase_ok()) {
        // we are getting flash write errors while disarmed. Try
        // re-writing all of flash
        uint32_t now = AP_HAL::millis();
        if (now - _last_re_init_ms > 5000) {
            _last_re_init_ms = now;
            bool ok = _flash.re_initialise();
            hal.console->printf("Storage: failed at %u:%u for %u - re-init %u\n",
                                (unsigned)sector, (unsigned)offset, (unsigned)length, (unsigned)ok);
        }
    }
    return ret;
}

/*
  callback to read data from flash
 */
bool Storage::_flash_read_data(uint8_t sector, uint32_t offset, uint8_t *data, uint16_t length)
{
    size_t base_address = sitl_flash_getpageaddr(sector);
    return sitl_flash_read(base_address+offset, data, length);
}

/*
  callback to erase flash sector
 */
bool Storage::_flash_erase_sector(uint8_t sector)
{
    return sitl_flash_erasepage(sector);
}

/*
  callback to check if erase is allowed
 */
bool Storage::_flash_erase_ok(void)
{
    // only allow erase while disarmed
    return !hal.util->get_soft_armed();
}

#endif // STORAGE_USE_FLASH

bool Storage::sync()
{
    // Fault injection: "fail" never confirms persistence, a number is how many
    // calls fail before it is confirmed, as when a flush is slow.
    static unsigned faulted;
    if (const char *fault = getenv("SITL_STORAGE_SYNC_FAULT")) {
        if (strcmp(fault, "fail") == 0 || faulted++ < strtoul(fault, nullptr, 10)) {
            return false;
        }
    }
    // Fault injection for restart tests. Exit without normal teardown
    // immediately after the requested successful durability barrier.
    static unsigned barriers;
    const auto persisted = []() {
        const char *cut = getenv("SITL_STORAGE_CUT_AFTER");
        if (cut && ++barriers == strtoul(cut, nullptr, 10)) {
            _exit(86);
        }
        return true;
    };
    // _timer_tick uses the same recursive semaphore. Bound retries on IO error.
    WITH_SEMAPHORE(_timer_sem);
    for (unsigned n = 0; n <= STORAGE_NUM_LINES; n++) {
        {
            WITH_SEMAPHORE(_sem);
            if (_dirty_mask.empty()) {
#if STORAGE_USE_POSIX
                if (_initialisedType == StorageBackend::SDCard) {
                    return log_fd >= 0 && fsync(log_fd) == 0 && persisted();
                }
#endif
#if STORAGE_USE_FLASH
                if (_initialisedType == StorageBackend::Flash) {
                    return flash_fd >= 0 && fsync(flash_fd) == 0 && persisted();
                }
#endif
                return _initialisedType == StorageBackend::FRAM && persisted();
            }
        }
        _timer_tick();
    }
    return false;
}

/*
  consider storage healthy if we have nothing to write sometime in the
  last 2 seconds
 */
bool Storage::healthy(void)
{
    WITH_SEMAPHORE(_sem);
    if (_initialisedType == StorageBackend::None) {
        return false;
    }
    return AP_HAL::millis() - _last_empty_ms < 2000;
}

/*
  get storage size and ptr
 */
bool Storage::get_storage_ptr(void *&ptr, size_t &size)
{
    WITH_SEMAPHORE(_sem);
    if (_initialisedType==StorageBackend::None) {
        return false;
    }
    // The caller receives a live buffer, not a snapshot protected by _sem.
    ptr = _buffer;
    size = sizeof(_buffer);
    return true;
}
