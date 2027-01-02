// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace MSPM0 {

class FlashJournal {
public:
    enum : size_t { payload_size = 4096 };
    enum class StepResult : uint8_t { busy, done, failed };

    // These functions are also used by the host flash simulator.
    void load(uint8_t (&data)[payload_size]);
    bool save(const uint8_t (&data)[payload_size]);

    // Incremental save. Each step starts or polls an erase or a short run of
    // word programs, so the caller's loop keeps running between steps. The data
    // array is read as programming advances and the CRC is taken from flash at the
    // end, so the caller must abort the save if bytes below saved_bytes() change.
    void begin_save();
    StepResult save_step(const uint8_t (&data)[payload_size]);
    void abort_save() { phase = Phase::idle; }
    bool saving() const { return phase != Phase::idle; }
    uint32_t saved_bytes() const
    {
        return phase == Phase::program ? offset : (phase == Phase::erase ? 0U : uint32_t(payload_size));
    }

private:
    enum class Phase : uint8_t { idle, erase, program, verify, commit };

    uint32_t generation = 0;
    int8_t active_slot = -1;
    Phase phase = Phase::idle;
    uint8_t target = 0;
    uint32_t offset = 0;
    uint32_t verify_crc = 0;
};

}
