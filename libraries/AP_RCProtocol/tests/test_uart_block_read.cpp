/*
   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */
/*
  test that the frontend reads the added UART a byte at a time while
  searching and for a backend that doesn't ask for blocks, in blocks for
  one that does, and never searches with a block
 */
#include <AP_gtest.h>
#include <AP_HAL/AP_HAL.h>
#include <AP_Math/crc.h>
#include <AP_RCProtocol/AP_RCProtocol.h>
#include <AP_RCProtocol/AP_RCProtocol_CRSF.h>
#include <AP_RCProtocol/AP_RCProtocol_GHST.h>
#include <AP_SerialManager/AP_SerialManager.h>
#include <GCS_MAVLink/GCS_Dummy.h>
#include <RC_Channel/RC_Channel.h>

const AP_HAL::HAL& hal = AP_HAL::get_HAL();

// minimal vehicle singletons the decoder needs, as in RCProtocolTest
class RC_Channel_Test : public RC_Channel {};

class RC_Channels_Test : public RC_Channels
{
public:
    RC_Channel_Test obj_channels[NUM_RC_CHANNELS];

    const RC_Channel_Test *channel(const uint8_t chan) const override
    {
        if (chan >= NUM_RC_CHANNELS) {
            return nullptr;
        }
        return &obj_channels[chan];
    }
    RC_Channel_Test *channel(const uint8_t chan) override
    {
        if (chan >= NUM_RC_CHANNELS) {
            return nullptr;
        }
        return &obj_channels[chan];
    }

protected:
    int8_t flight_mode_channel_number() const override
    {
        return 5;
    }
};

#define RC_CHANNELS_SUBCLASS RC_Channels_Test
#define RC_CHANNEL_SUBCLASS RC_Channel_Test

#include <RC_Channel/RC_Channels_VarInfo.h>

static RC_Channels_Test rchannels;
static GCS_Dummy _gcs;
static AP_SerialManager serial_manager;

// a UART holding the bytes it is given, that records the longest read made of it
class UART_Test final : public AP_HAL::UARTDriver
{
public:
    void receive(const uint8_t *bytes, uint16_t count)
    {
        ASSERT_LE(count, sizeof(buf));
        memcpy(buf, bytes, count);
        len = count;
        ofs = 0;
    }
    bool is_initialized() override
    {
        return true;
    }
    bool tx_pending() override
    {
        return false;
    }
    uint32_t txspace() override
    {
        return 128;
    }

    uint16_t longest_read;
    // called once, after the next read
    void (*after_read)();

protected:
    void _begin(uint32_t baud, uint16_t rxSpace, uint16_t txSpace) override {}
    size_t _write(const uint8_t *buffer, size_t size) override
    {
        return size;
    }
    ssize_t _read(uint8_t *buffer, uint16_t count) override
    {
        longest_read = MAX(longest_read, count);
        const uint16_t n = MIN(count, uint16_t(len - ofs));
        memcpy(buffer, &buf[ofs], n);
        ofs += n;
        if (after_read != nullptr) {
            auto *fn = after_read;
            after_read = nullptr;
            fn();
        }
        return n;
    }
    void _end() override {}
    void _flush() override {}
    uint32_t _available() override
    {
        return len - ofs;
    }
    bool _discard_input() override
    {
        ofs = len;
        return true;
    }

private:
    uint8_t buf[255];
    uint16_t len;
    uint16_t ofs;
};

static uint64_t now_us;

class RCProtocolUART : public ::testing::Test
{
protected:
    void SetUp() override
    {
        // ArduPilot objects rely on zeroed allocation, so create them with new
        rc = new AP_RCProtocol();
        uart = new UART_Test();
        rc->init();
        rc->add_uart(uart);
        // telemetry is only allocated while disarmed, and needs a whole vehicle to run
        hal.util->set_soft_armed(true);
        now_us = AP_HAL::micros64() + 1000000;
    }

    void TearDown() override
    {
        set_protocols(1);
        hal.util->set_soft_armed(false);
        delete rc;
        delete uart;
    }

    // set RC_PROTOCOLS
    static void set_protocols(uint32_t mask)
    {
        AP_Param::set_object_value(&rchannels, RC_Channels::var_info, "_PROTOCOLS", mask);
    }

    // give the frontend bytes to read, 4ms after the last
    void receive(const uint8_t *bytes, uint16_t count)
    {
        now_us += 4000;
        hal.scheduler->stop_clock(now_us);
        uart->receive(bytes, count);
        rc->update();
    }

    // repeat the bytes until a protocol is detected, which has to be the one
    // expected and to be found reading a byte at a time
    void detect(const uint8_t *bytes, uint16_t count, AP_RCProtocol::rcprotocol_t expected)
    {
        uart->longest_read = 0;
        // each serial config is tried for a second
        for (uint16_t i = 0; i < 2500 && rc->protocol_detected() == AP_RCProtocol::NONE; i++) {
            receive(bytes, count);
        }
        ASSERT_EQ(rc->protocol_detected(), expected);
        EXPECT_EQ(uart->longest_read, 1);
        uart->longest_read = 0;
    }

    // give the detected protocol the bytes, all of which have to be read and be new input
    void expect_input(const uint8_t *bytes, uint16_t count)
    {
        rc->new_input();
        receive(bytes, count);
        EXPECT_EQ(uart->available(), 0U);
        EXPECT_TRUE(rc->new_input());
    }

    AP_RCProtocol *rc;
    UART_Test *uart;
};

#if AP_RCPROTOCOL_CRSF_ENABLED
// an RC frame with every channel at value
struct CRSFFrame {
    explicit CRSFFrame(uint16_t value)
    {
        bytes[0] = AP_CRSF_Protocol::CRSF_ADDRESS_FLIGHT_CONTROLLER;
        bytes[1] = sizeof(bytes) - 2;  // type, channels and CRC
        bytes[2] = AP_CRSF_Protocol::CRSF_FRAMETYPE_RC_CHANNELS_PACKED;
        for (uint8_t pos = 0; pos < 16 * 11; pos++) {
            if (value & (1U << (pos % 11))) {
                bytes[3 + pos / 8] |= 1U << (pos % 8);
            }
        }
        bytes[sizeof(bytes) - 1] = crc8_dvb_s2_update(0, &bytes[2], sizeof(bytes) - 3);
    }
    uint8_t bytes[26] {};
};

TEST_F(RCProtocolUART, crsf_read_in_blocks)
{
    // two frames that decode to 1000us and 1500us
    const CRSFFrame frames[2] { CRSFFrame(192), CRSFFrame(992) };
    detect(frames[0].bytes, sizeof(frames), AP_RCProtocol::CRSF);
    for (uint8_t i = 0; i < 20; i++) {
        expect_input(frames[0].bytes, sizeof(frames[0]));
        EXPECT_EQ(rc->read(0), 1000);
        // the last frame of a block has to get through too
        expect_input(frames[0].bytes, sizeof(frames));
        EXPECT_EQ(rc->read(0), 1500);
    }
    EXPECT_EQ(uart->longest_read, sizeof(frames));
}
#endif  // AP_RCPROTOCOL_CRSF_ENABLED

#if AP_RCPROTOCOL_GHST_ENABLED
struct GHSTFrame {
    GHSTFrame()
    {
        bytes[0] = AP_RCProtocol_GHST::GHST_ADDRESS_FLIGHT_CONTROLLER;
        bytes[1] = sizeof(bytes) - 2;  // type, payload and CRC
        bytes[2] = AP_RCProtocol_GHST::GHST_UL_RC_CHANS_HS4_5TO8;
        memset(&bytes[3], 0x80, 10);
        bytes[sizeof(bytes) - 1] = crc8_dvb_s2_update(0, &bytes[2], sizeof(bytes) - 3);
    }
    uint8_t bytes[14] {};
};

// GHST times its replies from the bytes still unread in the UART, so must not be read in blocks
TEST_F(RCProtocolUART, ghst_read_by_byte)
{
    const GHSTFrame frame;
    detect(frame.bytes, sizeof(frame), AP_RCProtocol::GHST);
    for (uint8_t i = 0; i < 20; i++) {
        expect_input(frame.bytes, sizeof(frame));
    }
    EXPECT_EQ(uart->longest_read, 1);
}
#endif  // AP_RCPROTOCOL_GHST_ENABLED

#if AP_RCPROTOCOL_CRSF_ENABLED && AP_RCPROTOCOL_GHST_ENABLED
// a block read for CRSF must not reach GHST if CRSF is disabled before the block is processed
TEST_F(RCProtocolUART, block_not_searched)
{
    const CRSFFrame crsf(992);
    // GHST is detected on its third frame
    const GHSTFrame ghst[4];
    detect(crsf.bytes, sizeof(crsf), AP_RCProtocol::CRSF);
    expect_input(crsf.bytes, sizeof(crsf));
    // longer than GHST's 10ms frame timeout, to drop what it was given during the search
    now_us += 20000;
    uart->after_read = []() { set_protocols(1U << (AP_RCProtocol::GHST + 1)); };
    receive(ghst[0].bytes, sizeof(ghst));
    EXPECT_EQ(uart->longest_read, sizeof(ghst));
    EXPECT_EQ(rc->protocol_detected(), AP_RCProtocol::NONE);

    // and GHST is then found a byte at a time
    detect(ghst[0].bytes, sizeof(ghst), AP_RCProtocol::GHST);
}
#endif  // AP_RCPROTOCOL_CRSF_ENABLED && AP_RCPROTOCOL_GHST_ENABLED

AP_GTEST_MAIN()
