#pragma once

/*
  Mission storage on StorageManager: internal storage, or a microSD file
  held in RAM. Reads and writes are memory accesses.
 */

#include "AP_Mission_Backend.h"
#include <StorageManager/StorageManager.h>

class AP_Mission_InternalBackend final : public AP_Mission_Backend {
public:
    explicit AP_Mission_InternalBackend(StorageAccess &storage) : _storage(storage) {}

    uint32_t size() const override { return _storage.size(); }
    bool read(uint32_t offset, void *dst, size_t n) const override {
        return _storage.read_block(dst, offset, n);
    }
    bool write(uint32_t offset, const void *src, size_t n) override {
        return _storage.write_block(offset, src, n);
    }
    bool flush() override { return _storage.sync(); }

private:
    StorageAccess &_storage;
};
