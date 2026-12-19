/*
  implement a file store for embedded firmware images
 */
#pragma once

#include <stdint.h>

#include "AP_ROMFS_config.h"

class AP_ROMFS {
public:
    //  Find the named file and return its decompressed data and size. Caller
    //  must call AP_ROMFS::free() on the return value after use to free it.
    //  The data is guaranteed to be null-terminated such that it can be
    //  treated as a string.
    static const uint8_t *find_decompress(const char *name, uint32_t &size);

    // free decompressed file data
    static void free(const uint8_t *data);

    // get the size of a file without decompressing
    static bool find_size(const char *name, uint32_t &size);

    /*
      directory listing interface. Start with ofs=0. Returns pathnames
      that match dirname prefix. Ends with nullptr return when no more
      files found
    */
    static const char *dir_list(const char *dirname, uint16_t &ofs);

private:
    struct embedded_file {
        const char *filename;
        uint32_t compressed_size;
        uint32_t decompressed_size;
        uint32_t crc;
        const uint8_t *contents;
    };

    // find an embedded file
    static const AP_ROMFS::embedded_file *find_file(const char *name);

    // get a file by index, the board's files followed by the vehicle's
    static const AP_ROMFS::embedded_file *file_at(uint16_t idx);

    static const struct embedded_file files[];

#if AP_PARAM_METADATA_ENABLED
    // files linked into each vehicle binary rather than shared by the
    // board, such as the parameter metadata.  The build generates this,
    // a weak default has no files
    static const embedded_file *vehicle_files(uint16_t &count);
#endif
};
