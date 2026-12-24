// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <stdint.h>

namespace MSPM0 {
namespace CompassIdentity {

// Keep the original IIS2MDC identity even when a BMM350 probes first.
constexpr uint8_t sensor_id(uint8_t address)
{
    return address == 0x1E ? 0 :
           (address >= 0x14 && address <= 0x17 ? address - 0x14 + 1 : UINT8_MAX);
}

constexpr const char *name(uint8_t address)
{
    return address == 0x1E ? "IIS2MDC" :
           (sensor_id(address) != UINT8_MAX ? "BMM350" : "unknown");
}

} // namespace CompassIdentity
} // namespace MSPM0
