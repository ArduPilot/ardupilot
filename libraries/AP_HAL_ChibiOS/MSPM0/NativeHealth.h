// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <stdint.h>

namespace MSPM0 {
struct RxHealth {
    uint32_t uart_overruns;
    uint32_t dma_overruns;
    uint32_t dma_unstable;
};
RxHealth rx_health();
uint32_t dma_pending_locked();

inline uint64_t gps_time_bound(uint64_t last, uint32_t baud, uint16_t message,
                               uint32_t queued, uint32_t pending)
{
    if (!baud) {
        return 0;
    }
    // 8N1. Divide once so fractional byte times accumulate correctly.
    const uint64_t shift = (uint64_t(message) + queued + pending) * 10000000ULL / baud;
    return last > shift ? last - shift : 0;
}

enum class CanFailure : uint8_t { none, missing, bitrate, clock, ram, controller };
CanFailure last_can_failure();

struct CanStartup {
    uint32_t failures = 0;
    uint32_t last_attempt = 0;
    CanFailure reason = CanFailure::none;
    bool ready = false;

    template <typename Interface>
    bool attempt(Interface *iface, uint32_t bitrate, uint32_t now)
    {
        if (ready || (failures && now - last_attempt < 1000U)) {
            return ready;
        }
        last_attempt = now;
        ready = iface && iface->init(bitrate);
        if (!ready) {
            reason = iface ? last_can_failure() : CanFailure::missing;
            ++failures;
        }
        return ready;
    }
};
}
