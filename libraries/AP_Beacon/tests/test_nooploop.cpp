#include <AP_gtest.h>

#include <AP_Beacon/AP_Beacon_config.h>

#if AP_BEACON_NOOPLOOP_ENABLED

#include <unistd.h>
#include <vector>
#include <AP_Beacon/AP_Beacon.h>
#include <AP_Beacon/AP_Beacon_Nooploop.h>
#include <AP_HAL/UARTDriver.h>
#include <AP_SerialManager/AP_SerialManager.h>

const AP_HAL::HAL& hal = AP_HAL::get_HAL();

// a uart which returns the bytes queued in rx
class DummyUart: public AP_HAL::UARTDriver {
public:
    bool is_initialized() override { return true; }
    bool tx_pending() override { return false; }
    uint32_t txspace() override { return 1024; }

    std::vector<uint8_t> rx;
    size_t rx_pos;

protected:
    uint32_t _available() override { return rx.size() - rx_pos; }
    void _begin(uint32_t baud, uint16_t rxSpace, uint16_t txSpace) override {}
    void _end() override {}
    void _flush() override {}
    ssize_t _read(uint8_t *buf, uint16_t count) override {
        uint16_t n = 0;
        while (n < count && rx_pos < rx.size()) {
            buf[n++] = rx[rx_pos++];
        }
        return n;
    }
    bool _discard_input() override { return false; }
    size_t _write(const uint8_t *buffer, size_t size) override { return size; }
};

// gives the test the uart the backend would have found on a beacon port
class TestNooploop final : public AP_Beacon_Nooploop {
public:
    using AP_Beacon_Nooploop::AP_Beacon_Nooploop;
    void set_uart(AP_HAL::UARTDriver *u) { uart = u; }
};

static AP_SerialManager serial_manager;
static AP_Beacon beacon;
static DummyUart test_uart;

static void put_int24(uint8_t *p, int32_t v)
{
    p[0] = v & 0xff;
    p[1] = (v >> 8) & 0xff;
    p[2] = (v >> 16) & 0xff;
}

static void add_checksum(std::vector<uint8_t> &f)
{
    uint8_t sum = 0;
    for (size_t i = 0; i < f.size() - 1; i++) {
        sum += f[i];
    }
    f.back() = sum;
}

// SETTING_FRAME0 with four anchors
static std::vector<uint8_t> setting_frame0()
{
    std::vector<uint8_t> f(128);
    f[0] = 0x54;
    for (uint8_t i = 0; i < 4; i++) {
        put_int24(&f[37 + i * 9], 1000 * i);
    }
    add_checksum(f);
    return f;
}

// NODE_FRAME2 of len bytes claiming nodes; node i at distance dist_mm + i
// for each node block which fits in the frame
static std::vector<uint8_t> node_frame2(uint8_t nodes, uint16_t len, int32_t dist_mm)
{
    std::vector<uint8_t> f(len);
    f[0] = 0x55;
    f[1] = 0x04;
    f[2] = len & 0xff;
    f[3] = len >> 8;
    if (len > 119) {
        f[118] = nodes;
    }
    for (uint16_t i = 0; 119 + i * 13 + 5 < len; i++) {
        f[119 + i * 13 + 1] = i;
        put_int24(&f[119 + i * 13 + 2], dist_mm + i);
    }
    add_checksum(f);
    return f;
}

static void wait_for_timeout()
{
    usleep((AP_BEACON_TIMEOUT_MS + 20) * 1000);
}

class NooploopTest : public ::testing::Test {
protected:
    void SetUp() override {
        // allocated like the real driver, which relies on zeroed memory
        drv = NEW_NOTHROW TestNooploop(beacon);
        ASSERT_NE(drv, nullptr);
        drv->set_uart(&test_uart);
        // the driver records no frame as a zero time
        while (AP_HAL::millis() == 0) {
            usleep(100);
        }
    }
    void TearDown() override { delete drv; }

    void feed(const std::vector<uint8_t> &frame) {
        test_uart.rx = frame;
        test_uart.rx_pos = 0;
        drv->update();
    }

    // the anchor positions and one good frame
    void start() {
        feed(setting_frame0());
        feed(node_frame2(4, 120 + 4 * 13, 1000));
        ASSERT_TRUE(drv->healthy());
        ASSERT_FLOAT_EQ(beacon.beacon_distance(0), 1.0f);
    }

    TestNooploop *drv;
};

TEST_F(NooploopTest, IgnoredUntilAnchorsKnown)
{
    feed(node_frame2(4, 120 + 4 * 13, 5000));
    EXPECT_FALSE(drv->healthy());
    EXPECT_FALSE(is_equal(beacon.beacon_distance(0), 5.0f));
}

TEST_F(NooploopTest, GoodFrame)
{
    start();
    feed(node_frame2(4, 120 + 4 * 13, 2000));
    for (uint8_t i = 0; i < 4; i++) {
        EXPECT_FLOAT_EQ(beacon.beacon_distance(i), 2.0f + i * 0.001f);
    }
}

TEST_F(NooploopTest, ShortFrameRejected)
{
    // a frame too short to hold the fixed fields would reuse the previous frame
    start();
    wait_for_timeout();
    feed({0x55, 0x04, 0x04, 0x00, 0x5D});
    EXPECT_FALSE(drv->healthy());
}

TEST_F(NooploopTest, LengthMismatchRejected)
{
    start();
    wait_for_timeout();
    // more nodes than the frame holds, and fewer
    feed(node_frame2(20, 120 + 1 * 13, 2000));
    feed(node_frame2(2, 120 + 4 * 13, 2000));
    EXPECT_FALSE(drv->healthy());
    EXPECT_FLOAT_EQ(beacon.beacon_distance(0), 1.0f);
}

TEST_F(NooploopTest, BadChecksumRejected)
{
    start();
    auto f = node_frame2(4, 120 + 4 * 13, 2000);
    f.back()++;
    feed(f);
    EXPECT_FLOAT_EQ(beacon.beacon_distance(0), 1.0f);
}

TEST_F(NooploopTest, FrameLongerThanBuffer)
{
    // 12 nodes do not fit in the driver's buffer, the frame is still used
    start();
    feed(node_frame2(12, 120 + 12 * 13, 3000));
    EXPECT_TRUE(drv->healthy());
    for (uint8_t i = 0; i < 4; i++) {
        EXPECT_FLOAT_EQ(beacon.beacon_distance(i), 3.0f + i * 0.001f);
    }
}

TEST_F(NooploopTest, LastNodeInBuffer)
{
    // node 10 ends past the buffer, but its id and distance are in it
    start();
    auto f = node_frame2(12, 120 + 12 * 13, 3000);
    f[119 + 10 * 13 + 1] = 2;
    add_checksum(f);
    feed(f);
    EXPECT_FLOAT_EQ(beacon.beacon_distance(2), 3.010f);
}

#endif  // AP_BEACON_NOOPLOOP_ENABLED

AP_GTEST_MAIN()
