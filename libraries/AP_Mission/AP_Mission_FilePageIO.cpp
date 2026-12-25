#include "AP_Mission_FilePageIO.h"

#if AP_MISSION_PAGED_STORAGE

#include <AP_Filesystem/AP_Filesystem.h>
#include <AP_Math/AP_Math.h>
#include <string.h>

AP_Mission_FilePageIO::~AP_Mission_FilePageIO()
{
    if (_fd != -1) {
        AP::FS().close(_fd);
    }
}

bool AP_Mission_FilePageIO::open(const char *filename, bool create)
{
    _fd = AP::FS().open(filename, create ? O_RDWR | O_CREAT : O_RDWR);
    return _fd != -1;
}

int32_t AP_Mission_FilePageIO::length()
{
    return AP::FS().lseek(_fd, 0, SEEK_END);
}

bool AP_Mission_FilePageIO::extend(uint32_t size, const AP_Mission_Backend *prefill)
{
    int32_t have = length();
    if (have < 0) {
        return false;
    }
    uint8_t chunk[256] {};
    while (uint32_t(have) < size) {
        const uint32_t n = MIN(uint32_t(sizeof(chunk)), size - uint32_t(have));
        memset(chunk, 0, sizeof(chunk));
        if (prefill != nullptr && uint32_t(have) < prefill->size()) {
            prefill->read(have, chunk, MIN(n, prefill->size() - uint32_t(have)));
        }
        if (!write(have, chunk, n)) {
            return false;
        }
        have += n;
    }
    return sync();
}

bool AP_Mission_FilePageIO::read(uint32_t offset, void *dst, uint32_t n)
{
    return seekable(offset, n) && AP::FS().lseek(_fd, offset, SEEK_SET) == int32_t(offset) &&
           AP::FS().read(_fd, dst, n) == int32_t(n);
}

bool AP_Mission_FilePageIO::write(uint32_t offset, const void *src, uint32_t n)
{
    return seekable(offset, n) && AP::FS().lseek(_fd, offset, SEEK_SET) == int32_t(offset) &&
           AP::FS().write(_fd, src, n) == int32_t(n);
}

bool AP_Mission_FilePageIO::sync()
{
    return AP::FS().fsync(_fd) == 0;
}

#endif // AP_MISSION_PAGED_STORAGE
