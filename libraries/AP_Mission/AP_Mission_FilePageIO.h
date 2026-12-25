#pragma once

#include <AP_HAL/AP_HAL.h>
#include <AP_BoardConfig/AP_BoardConfig_config.h>
#include "AP_Mission_config.h"

#if AP_MISSION_PAGED_STORAGE

#include "AP_Mission_FileBackend.h"

// mission page cache file access through AP_Filesystem
class AP_Mission_FilePageIO final : public AP_Mission_PageIO {
public:
    ~AP_Mission_FilePageIO();

    // open the file; false if it cannot be opened
    bool open(const char *filename, bool create = true);
    // current length of the file
    int32_t length();
    // append zeros, or content from prefill when given, until the file is size bytes
    bool extend(uint32_t size, const AP_Mission_Backend *prefill);

    bool read(uint32_t offset, void *dst, uint32_t n) override;
    bool write(uint32_t offset, const void *src, uint32_t n) override;
    bool sync() override;

private:
    int _fd = -1;
};

#endif // AP_MISSION_PAGED_STORAGE
