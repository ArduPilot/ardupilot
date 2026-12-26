#pragma once

/*
  Byte-addressed storage the mission is kept in. Internal storage and
  microSD files both present this interface, with 32-bit offsets.
 */

#include <stdint.h>
#include <stddef.h>

class AP_Mission_Backend {
public:
    virtual uint32_t size() const = 0;
    virtual bool read(uint32_t offset, void *dst, size_t n) const = 0;
    virtual bool write(uint32_t offset, const void *src, size_t n) = 0;
    // persist everything written so far
    virtual bool flush() { return true; }
};
