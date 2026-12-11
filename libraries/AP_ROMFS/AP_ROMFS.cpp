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
*/
/*
  implement a file store for embedded firmware images
 */

#include "AP_ROMFS.h"
#include "tinf.h"
#include <AP_Math/crc.h>

#include <AP_Common/AP_Common.h>
#include <AP_HAL/AP_HAL_Boards.h>
#include "AP_ROMFS_config.h"

#include <string.h>

#if AP_ROMFS_ENABLED
#include <ap_romfs_embedded.h>
#else
const AP_ROMFS::embedded_file AP_ROMFS::files[] = {};
#endif

#if AP_PARAM_METADATA_ENABLED
// replaced by the table the build generates for each vehicle binary
WEAK const AP_ROMFS::embedded_file *AP_ROMFS::vehicle_files(uint16_t &count)
{
    count = 0;
    return nullptr;
}
#endif

/*
  get a file by index, the board's files followed by the vehicle's
*/
const AP_ROMFS::embedded_file *AP_ROMFS::file_at(uint16_t idx)
{
    if (idx < ARRAY_SIZE(files)) {
        return &files[idx];
    }
#if AP_PARAM_METADATA_ENABLED
    uint16_t count;
    const embedded_file *vfiles = vehicle_files(count);
    idx -= ARRAY_SIZE(files);
    if (idx < count) {
        return &vfiles[idx];
    }
#endif
    return nullptr;
}

/*
  find an embedded file
*/
const AP_ROMFS::embedded_file *AP_ROMFS::find_file(const char *name)
{
    const embedded_file *f;
    for (uint16_t i=0; (f = file_at(i)) != nullptr; i++) {
        if (strcmp(name, f->filename) == 0) {
            return f;
        }
    }
    return nullptr;
}

/*
  Find the named file and return its decompressed data and size. Caller must
  call AP_ROMFS::free() on the return value after use to free it. The data is
  guaranteed to be null-terminated such that it can be treated as a string.
*/
const uint8_t *AP_ROMFS::find_decompress(const char *name, uint32_t &size)
{
    const struct embedded_file *f = find_file(name);
    if (f == nullptr) {
        return nullptr;
    }

#ifdef HAL_ROMFS_UNCOMPRESSED
    size = f->decompressed_size;
    return f->contents;
#else
    // add one byte for null termination; ArduPilot's malloc will zero it.
    uint8_t *decompressed_data = (uint8_t *)malloc(f->decompressed_size+1);
    if (!decompressed_data) {
        return nullptr;
    }

    if (f->decompressed_size == 0) {
        // empty file, avoid decompression problems
        size = 0;
        return decompressed_data;
    }

    TINF_DATA *d = (TINF_DATA *)malloc(sizeof(TINF_DATA));
    if (!d) {
        ::free(decompressed_data);
        return nullptr;
    }
    uzlib_uncompress_init(d, NULL, 0);

    d->source = f->contents;
    d->source_limit = f->contents + f->compressed_size;
    d->dest = decompressed_data;
    d->destSize = f->decompressed_size;

    int res = uzlib_uncompress(d);

    ::free(d);
    
    if (res != TINF_OK) {
        ::free(decompressed_data);
        return nullptr;
    }

    if (crc32_small(0, decompressed_data, f->decompressed_size) != f->crc) {
        ::free(decompressed_data);
        return nullptr;
    }
    
    size = f->decompressed_size;
    return decompressed_data;
#endif
}

// free decompressed file data
void AP_ROMFS::free(const uint8_t *data)
{
#ifndef HAL_ROMFS_UNCOMPRESSED
    ::free(const_cast<uint8_t *>(data));
#endif
}

/*
  directory listing interface. Start with ofs=0. Returns pathnames
  that match dirname prefix. Ends with nullptr return when no more
  files found
*/
const char *AP_ROMFS::dir_list(const char *dirname, uint16_t &ofs)
{
    const size_t dlen = strlen(dirname);
    const embedded_file *f;
    for ( ; (f = file_at(ofs)) != nullptr; ofs++) {
        if (strncmp(dirname, f->filename, dlen) == 0) {
            if (dlen != 0 && f->filename[dlen] != '/') {
                // only a partial match, or the name of a file rather than
                // of a directory holding it, skip
                continue;
            }
            /*
              prevent duplicate directories: compare through the
              separator, as a file such as "sub.txt" sorts just before
              "sub/" and must not be taken for it
             */
            const char *start_name = f->filename + (dlen > 0 ? dlen + 1 : 0);
            const char *slash = strchr(start_name, '/');
            if (ofs > 0 && slash != nullptr) {
                const size_t prefix_len = (slash - f->filename) + 1;
                // strncmp, not memcmp: the previous name may be shorter
                if (strncmp(f->filename, file_at(ofs-1)->filename, prefix_len) == 0) {
                    continue;
                }
            }
            // found one
            ofs++;
            return f->filename;
        }
    }
    return nullptr;
}

/*
  find a compressed file and return its size
*/
bool AP_ROMFS::find_size(const char *name, uint32_t &size)
{
    const struct embedded_file *f = find_file(name);
    if (f == nullptr) {
        return false;
    }
    size = f->decompressed_size;
    return true;
}

