/*
   Please contribute your ideas! See https://ardupilot.org/dev for details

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
 */
/*
  Management for hal.storage to allow for backwards compatible mapping
  of storage offsets to available storage
 */
#pragma once

#include <AP_HAL/AP_HAL.h>
#include <AP_BoardConfig/AP_BoardConfig_config.h>

/*
  use just one area per storage type for boards with 4k of
  storage. Use larger areas for other boards
 */
#if HAL_STORAGE_SIZE >= 32768
#define STORAGE_NUM_AREAS 18
#elif HAL_STORAGE_SIZE >= 16384
#define STORAGE_NUM_AREAS 15
#elif HAL_STORAGE_SIZE >= 15360 && defined(HAL_NUM_CAN_IFACES)
#define STORAGE_NUM_AREAS 12
#elif HAL_STORAGE_SIZE >= 15360
#define STORAGE_NUM_AREAS 11
#elif HAL_STORAGE_SIZE >= 8192
#define STORAGE_NUM_AREAS 10
#elif HAL_STORAGE_SIZE >= 4096
#define STORAGE_NUM_AREAS 4
#elif HAL_STORAGE_SIZE > 0
#define STORAGE_NUM_AREAS 1
#else
#error "Unsupported storage size"
#endif

/*
  The StorageManager holds the layout of non-volatile storage
 */
class StorageManager {
    friend class StorageAccess;
public:
    enum StorageType {
        StorageParam   = 0,
        StorageFence   = 1,
        StorageRally   = 2,
        StorageMission = 3,
        StorageKeys    = 4,
        StorageBindInfo= 5,
        StorageCANDNA  = 6,
        StorageParamBak = 7
    };

    // erase whole of storage
    static void erase(void);

    static bool storage_failed(void) {
        return last_io_failed;
    }

private:
    static bool last_io_failed;

    struct StorageArea {
        StorageType type;
        uint16_t    offset;
        uint16_t    length;
    };

    // available layouts
    static const StorageArea layout[STORAGE_NUM_AREAS];
};

#ifndef AP_STORAGE_FILE_MAX_KB
// largest microSD-backed storage file; the whole file is held in RAM
#define AP_STORAGE_FILE_MAX_KB 512
#endif

/*
  A StorageAccess object allows access to one type of storage

  NOTE: this object may be declared on the stack, so it will not be
  zero initialised
 */
class StorageAccess {
public:
    // constructor
    StorageAccess(StorageManager::StorageType _type);

    // return total size of this accessor
    uint32_t size(void) const { return total_size; }

    // base access via block functions
    bool read_block(void *dst, uint32_t src, size_t n) const;
    bool write_block(uint32_t dst, const void* src, size_t n) const;

    // helper functions
    uint8_t  read_byte(uint32_t loc) const;
    uint8_t  read_uint8(uint32_t loc) const { return read_byte(loc); }
    uint16_t read_uint16(uint32_t loc) const;
    uint32_t read_uint32(uint32_t loc) const;
    float read_float(uint32_t loc) const;

    void write_byte(uint32_t loc, uint8_t value) const;
    void write_uint8(uint32_t loc, uint8_t value) const { return write_byte(loc, value); }
    void write_uint16(uint32_t loc, uint16_t value) const;
    void write_uint32(uint32_t loc, uint32_t value) const;
    void write_float(uint32_t loc, float value) const;

    // copy from one storage area to another
    bool copy_area(const StorageAccess &source) const;

    bool sync() const;

    // attach a storage file from microSD
    bool attach_file(const char *fname, uint16_t size_kbyte);

private:
    const StorageManager::StorageType type;
    uint32_t total_size;

#if AP_SDCARD_STORAGE_ENABLED
    /*
      support for storage regions on microSD. Only the StorageMission
      for now
     */
    struct FileStorage {
        HAL_Semaphore sem;
        int fd;
        uint8_t *buffer;
        uint32_t bufsize;
        uint32_t last_clean_ms;
        uint32_t last_io_fail_ms;
        // each bit of the dirty mask covers 1k of data
        uint32_t *dirty_mask;
        uint16_t dirty_words;
    } *file;

    void flush_file(void);
#endif
};
