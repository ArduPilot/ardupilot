// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <AP_HAL/Storage.h>
#include "FlashJournal.h"

namespace MSPM0 {

class Storage : public AP_HAL::Storage {
public:
    void init() override;
    bool erase() override;
    void read_block(void *dst, uint16_t offset, size_t n) override;
    void write_block(uint16_t offset, const void *src, size_t n) override;
    bool healthy() override { return !write_failed; }
    void _timer_tick() override;
    bool flush();

private:
    void step();

    uint8_t data[FlashJournal::payload_size];
    FlashJournal journal;
    uint32_t next_flush_ms;
    bool dirty;
    bool write_failed;
};

}
