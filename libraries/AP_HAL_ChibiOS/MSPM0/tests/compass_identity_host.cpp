// SPDX-License-Identifier: GPL-3.0-or-later
#include "CompassIdentity.h"

#include <cassert>
#include <cstdio>
#include <cstring>

int main()
{
    using namespace MSPM0::CompassIdentity;
    assert(sensor_id(0x1E) == 0);
    assert(strcmp(name(0x1E), "IIS2MDC") == 0);
    for (unsigned address = 0; address < 128; address++) {
        if (address >= 0x14 && address <= 0x17) {
            assert(sensor_id(address) == address - 0x14 + 1);
            assert(strcmp(name(address), "BMM350") == 0);
            assert(sensor_id(address) != sensor_id(0x1E));
        } else if (address != 0x1E) {
            assert(sensor_id(address) == UINT8_MAX);
        }
    }
    puts("PASS: compass identities by address, independent of probe order");
}
