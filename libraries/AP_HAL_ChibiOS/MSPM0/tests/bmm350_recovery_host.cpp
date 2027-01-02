// SPDX-License-Identifier: GPL-3.0-or-later
#include "BMM350Recovery.h"
#include <cassert>
#include <cstdio>

using Recovery = MSPM0::BMM350Recovery;
using Result = Recovery::Result;

struct Sensor {
    uint32_t calls = 0, writes = 0, fail_at = 0;
    uint8_t id = 0x33, otp = 0, status = 1, pmu = 0;
    bool bad_power = false;
    uint8_t illegal_at = 0, busy_reads = 0, checks = 0;
    bool read_registers(uint8_t reg, uint8_t *data, uint8_t len)
    {
        if (++calls == fail_at) {
            return false;
        }
        assert(len == (reg == 0x52 ? 4 : 3));
        data[0] = data[1] = 0xff;
        switch (reg) {
        case 0: data[2] = id; break;
        case 0x55: data[2] = status; break;
        case 0x52: data[2] = 0x80; data[3] = otp; break;
        case 7:
            data[2] = (pmu << 5) | ((pmu == 1 && !bad_power) ? 8 : 0);
            if (++checks == illegal_at) {
                data[2] |= 0x10;
            }
            if (busy_reads) {
                --busy_reads;
                data[2] |= 1;
            }
            break;
        default: assert(false);
        }
        return true;
    }
    bool write_register(uint8_t reg, uint8_t value)
    {
        if (++calls == fail_at) {
            return false;
        }
        writes++;
        switch (reg) {
        case 0x7e: assert(value == 0xb6); pmu = 0; break;
        case 0x50: otp = value & 31; break;
        case 0x06: pmu = value; break;
        case 0x2e: assert(value == 0x86); break;
        case 0x04: assert(value == 0x24); break;
        case 0x05: assert(value == 7); break;
        default: assert(false);
        }
        return true;
    }
};

static Result run(Recovery &r, Sensor &s, uint32_t &now)
{
    for (unsigned i = 0; i < 600; i++, now++) {
        const unsigned calls = s.calls;
        const Result result = r.step(s, now);
        assert(s.calls - calls <= 1);
        if (result != Result::pending) {
            return result;
        }
    }
    assert(false);
    return Result::failed;
}

int main()
{
    struct Manager {
        int *get_device_ptr(uint8_t bus, uint8_t addr, unsigned hz, bool smbus, unsigned timeout_ms)
        {
            assert(bus == 0 && addr == 0x14 && hz == 400000 && !smbus && timeout_ms == 1);
            return nullptr;
        }
    } manager;
    Recovery::open_device(manager, 0, 0x14);
    // Saved priority 2 present alone must leave room for priority 1.
    assert(Recovery::can_discover(1, 2, 2, [](unsigned i) { return i == 1; }));
    assert(Recovery::can_discover(1, 2, 2, [](unsigned i) { return i == 0; }));
    assert(!Recovery::can_discover(1, 2, 2, [](unsigned) { return true; }));
    assert(!Recovery::can_discover(2, 2, 2, [](unsigned) { return false; }));
    puts("PASS: 1 ms device timeout, saved priority gap, full slots and backend limit");
    Recovery r;
    Sensor s;
    uint32_t now = UINT32_MAX - 15;
    r.begin(now);
    assert(run(r, s, now) == Result::ready && !r.active());
    for (unsigned i = 0; i < 32; i++) {
        assert(r.otp[i] == 0x8000 + i);
    }
    const unsigned transactions = s.calls;
    assert(s.checks == 6);
    for (unsigned cmd = 1; cmd <= 6; ++cmd) {
        s = Sensor{};
        s.illegal_at = cmd;
        r.begin(now);
        assert(run(r, s, now) == Result::failed && s.checks == cmd);
        now += 1000;
        assert(run(r, s, now) == Result::ready);
    }
    s = Sensor{};
    s.busy_reads = 4;
    r.begin(now);
    assert(run(r, s, now) == Result::ready);
    s = Sensor{};
    s.busy_reads = 5;
    r.begin(now);
    assert(run(r, s, now) == Result::failed && s.checks == 5);
    now += 1000;
    assert(run(r, s, now) == Result::ready);
    puts("PASS: all six illegal PMU commands rejected, bounded busy polling and recovery");
    for (unsigned i = 1; i <= transactions; i++) {
        s = Sensor{};
        s.fail_at = i;
        r.begin(now);
        assert(run(r, s, now) == Result::failed && r.active());
        assert(r.step(s, now + 999) == Result::pending && s.calls == i);
        now += 1000;
        assert(run(r, s, now) == Result::ready && !r.active());
    }
    s = Sensor{};
    s.id = 0;
    r.begin(now);
    assert(run(r, s, now) == Result::failed && s.writes == 0);
    s.id = 0x33;
    s.status = 0;
    now += 1000;
    assert(run(r, s, now) == Result::failed);
    s.status = 0xe0;
    now += 1000;
    assert(run(r, s, now) == Result::failed);
    s.status = 1;
    s.bad_power = true;
    now += 1000;
    assert(run(r, s, now) == Result::failed);
    s.bad_power = false;
    now += 1000;
    assert(run(r, s, now) == Result::ready);
    printf("PASS: BMM350 recovery after failures at %u transaction positions, chip ID, OTP, PMU, backoff and timer wrap\n", transactions);
}
