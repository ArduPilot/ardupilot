// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <stdint.h>

namespace MSPM0 {
// One bus transaction per step. The AP_Periph main loop also services CAN
// and GPS, so never sleep or poll in a loop while waiting for the PMU.
class BMM350Recovery {
public:
    enum class Result : uint8_t { pending, failed, ready };
    uint16_t otp[32] {};
    static constexpr uint8_t pmu_illegal = 0x10;
    static constexpr uint8_t pmu_busy = 0x01;

    // Use the same bounded device handle for boot and late discovery.
    // Recovery runs outside the periodic callback's time budget.
    template <class Manager>
    static auto open_device(Manager &manager, uint8_t bus, uint8_t address)
        -> decltype(manager.get_device_ptr(bus, address, 400000, false, 1))
    {
        return manager.get_device_ptr(bus, address, 400000, false, 1);
    }

    // Priority numbers can have gaps. Only actual registrations occupy slots.
    template <class Registered>
    static bool can_discover(unsigned backends, unsigned capacity,
                             unsigned slots, Registered registered)
    {
        if (backends < capacity) {
            for (unsigned i = 0; i < slots; i++) {
                if (!registered(i)) {
                    return true;
                }
            }
        }
        return false;
    }

    bool active() const { return phase != Phase::idle; }

    void begin(uint32_t now)
    {
        index = 0;
        advance(Phase::identify, now);
    }

    template <class Device>
    Result step(Device &dev, uint32_t now)
    {
        if (!active() || int32_t(now - due) < 0) {
            return Result::pending;
        }
        uint8_t buf[4] {};
        switch (phase) {
        case Phase::idle:
            break;
        case Phase::identify:
        case Phase::verify:
            // Only reset a device which has returned the Bosch chip ID.
            if (!dev.read_registers(0x00, buf, 3) || buf[2] != 0x33) {
                return fail(now);
            }
            advance(phase == Phase::identify ? Phase::reset : Phase::otp_command, now);
            break;
        case Phase::reset:
            if (!dev.write_register(0x7e, 0xb6)) {
                return fail(now);
            }
            advance(Phase::verify, now, 25);
            break;
        case Phase::otp_command:
            if (!dev.write_register(0x50, 0x20 | index)) {
                return fail(now);
            }
            polls = 0;
            advance(Phase::otp_status, now, 1);
            break;
        case Phase::otp_status:
            if (!dev.read_registers(0x55, buf, 3) || (buf[2] & 0xe0)) {
                return fail(now);
            }
            if (buf[2] & 1) {
                advance(Phase::otp_data, now);
            } else if (++polls >= 3) {
                return fail(now);
            } else {
                due = now + 1;
            }
            break;
        case Phase::otp_data:
            if (!dev.read_registers(0x52, buf, 4)) {
                return fail(now);
            }
            otp[index] = (uint16_t(buf[2]) << 8) | buf[3];
            if (++index == 32) {
                index = 0;
                advance(Phase::configure, now);
            } else {
                advance(Phase::otp_command, now);
            }
            break;
        case Phase::configure: {
            // Mirror the BMM350 startup sequence after soft reset (suspended).
            static constexpr struct Command {
                uint8_t reg, value, wait_ms;
            } commands[] = {
                {0x50, 0x80, 0},  // OTP off
                {0x06, 0x07, 20}, // bit reset
                {0x06, 0x05, 24}, // flux guide reset
                {0x06, 0x01, 39}, // normal
                {0x2e, 0x86, 0},  // data ready
                {0x04, 0x24, 0},  // 100 Hz, 4 averages
                {0x06, 0x02, 21}, // apply averaging
                {0x05, 0x07, 0},  // XYZ
                {0x06, 0x00, 7},  // suspend
                {0x06, 0x01, 39}  // normal
            };
            const auto &cmd = commands[index++];
            final_command = index == sizeof(commands) / sizeof(commands[0]);
            if (!dev.write_register(cmd.reg, cmd.value)) {
                return fail(now);
            }
            if (cmd.reg == 0x06) {
                expected = cmd.value;
                polls = 0;
                advance(Phase::check, now, cmd.wait_ms);
            }
            break;
        }
        case Phase::check:
            // PMU_CMD_STATUS_0 can echo the requested command even when
            // cmd_is_illegal is set. Reject it before testing busy or mode.
            if (!dev.read_registers(0x07, buf, 3) || (buf[2] & pmu_illegal)) {
                return fail(now);
            }
            if (buf[2] & pmu_busy) {
                if (++polls >= 5) {
                    return fail(now);
                }
                due = now + 1;
                return Result::pending;
            }
            if ((buf[2] >> 5) != expected) {
                return fail(now);
            }
            if (final_command) {
                if (!(buf[2] & 0x08)) {
                    return fail(now);
                }
                phase = Phase::idle;
                return Result::ready;
            }
            advance(Phase::configure, now);
            break;
        }
        return Result::pending;
    }

private:
    enum class Phase : uint8_t { idle, identify, reset, verify, otp_command,
                                 otp_status, otp_data, configure, check };
    Phase phase = Phase::idle;
    uint32_t due = 0;
    uint8_t index = 0;
    uint8_t polls = 0;
    uint8_t expected = 0;
    bool final_command = false;
    void advance(Phase next, uint32_t now, uint8_t wait = 0)
    {
        phase = next;
        due = now + wait;
    }
    Result fail(uint32_t now)
    {
        begin(now + 1000U);
        return Result::failed;
    }
};
}
