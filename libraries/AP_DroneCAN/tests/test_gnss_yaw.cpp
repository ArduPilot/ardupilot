#include <AP_gtest.h>
#include <AP_HAL/AP_HAL.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

#if HAL_ENABLE_DRONECAN_DRIVERS
#include <AP_DroneCAN/AP_DroneCAN.h>
#if AP_DRONECAN_SEND_GPS
#include <AP_GPS/AP_GPS.h>
#include <vector>

namespace
{

class MockCANIface : public AP_HAL::CANIface
{
public:
    bool init(const uint32_t bitrate) override { return true; }
    bool is_initialized() const override { return true; }

    bool set_event_handle(AP_HAL::BinarySemaphore *sem_handle) override
    {
        return sem_handle != nullptr;
    }

    bool select(bool &read_select, bool &write_select,
                const AP_HAL::CANFrame *const pending_tx, uint64_t blocking_deadline) override
    {
        read_select = false;
        write_select = true;
        return true;
    }

    int16_t send(const AP_HAL::CANFrame &frame, uint64_t tx_deadline, CanIOFlags flags) override
    {
        sent_frames.push_back(frame);
        return 1;
    }

    int16_t receive(AP_HAL::CANFrame &out_frame, uint64_t &out_ts_monotonic, CanIOFlags &out_flags) override
    {
        return 0;
    }

    std::vector<AP_HAL::CANFrame> sent_frames;

protected:
    int8_t get_iface_num() const override { return 0; }
    bool add_to_rx_queue(const CanRxItem &rx_item) override { return true; }
};

static AP_GPS &get_gps()
{
    static AP_GPS gps;
    return gps;
}

static AP_DroneCAN &get_dronecan()
{
    static AP_DroneCAN dronecan(0);
    return dronecan;
}

static MockCANIface &get_mock_can()
{
    static MockCANIface mock_can;
    return mock_can;
}

} // namespace

class AP_GPS_Test
{
public:
    static void reset()
    {
        AP_GPS &gps = get_gps();
        gps._force_disable_gps_yaw = false;
        gps.primary_instance = 0;
        gps.state[0] = {};
    }

    static void set_yaw(bool have_yaw, float yaw_deg, uint32_t time_ms,
                        bool have_acc, float acc_deg)
    {
        AP_GPS &gps = get_gps();
        gps.state[0].have_gps_yaw = have_yaw;
        gps.state[0].gps_yaw = yaw_deg;
        gps.state[0].gps_yaw_time_ms = time_ms;
        gps.state[0].have_gps_yaw_accuracy = have_acc;
        gps.state[0].gps_yaw_accuracy = acc_deg;
    }

    static void force_disable_yaw(bool disable)
    {
        get_gps()._force_disable_gps_yaw = disable;
    }
};

class AP_DroneCAN_Test
{
public:
    static void setup()
    {
        static uint32_t canard_mem_pool[1024];
        static bool dronecan_ready;
        AP_DroneCAN &dronecan = get_dronecan();
        MockCANIface &mock_can = get_mock_can();

        if (!dronecan_ready) {
            dronecan.canard_iface.init(canard_mem_pool, sizeof(canard_mem_pool), 10);
            ASSERT_TRUE(dronecan.add_interface(&mock_can));
            dronecan_ready = true;
        }
        dronecan._gnss.last_lib_yaw_time_ms = 0;
        mock_can.sent_frames.clear();
        AP_GPS_Test::reset();
    }

    static void send_yaw_and_flush()
    {
        AP_DroneCAN &dronecan = get_dronecan();
        dronecan.gnss_send_yaw();
        dronecan.canard_iface.processTx(false);
    }

    static uint32_t last_yaw_time_ms()
    {
        return get_dronecan()._gnss.last_lib_yaw_time_ms;
    }
};

namespace
{

static bool decode_heading_frame(const AP_HAL::CANFrame &frame, ardupilot_gnss_Heading &out)
{
    const uint8_t dlen = AP_HAL::CANFrame::dlcToDataLength(frame.dlc);
    if (dlen < 2) {
        return false;
    }
    CanardRxTransfer rx{};
    rx.payload_head = frame.data;
    rx.payload_len = dlen - 1; // strip single-frame tail byte
#if CANARD_ENABLE_TAO_OPTION
    rx.tao = true;
#endif
    return !ardupilot_gnss_Heading_decode(&rx, &out);
}

TEST(DroneCAN_GNSSYaw, NoBroadcastWithoutGpsYaw)
{
    AP_DroneCAN_Test::setup();

    AP_DroneCAN_Test::send_yaw_and_flush();
    EXPECT_TRUE(get_mock_can().sent_frames.empty());
    EXPECT_EQ(AP_DroneCAN_Test::last_yaw_time_ms(), 0U);
}

TEST(DroneCAN_GNSSYaw, BroadcastsOncePerUniqueTimestampAndDoesNotFlood)
{
    AP_DroneCAN_Test::setup();
    MockCANIface &mock_can = get_mock_can();

    AP_GPS_Test::set_yaw(true, 90.0f, 1000U, true, 2.5f);
    AP_DroneCAN_Test::send_yaw_and_flush();

    ASSERT_EQ(mock_can.sent_frames.size(), 1U);
    EXPECT_EQ(AP_DroneCAN_Test::last_yaw_time_ms(), 1000U);

    ardupilot_gnss_Heading heading{};
    ASSERT_TRUE(decode_heading_frame(mock_can.sent_frames[0], heading));
    EXPECT_TRUE(heading.heading_valid);
    EXPECT_TRUE(heading.heading_accuracy_valid);
    EXPECT_NEAR(heading.heading_rad, radians(90.0f), 1e-2f);
    EXPECT_NEAR(heading.heading_accuracy_rad, radians(2.5f), 1e-2f);

    // Repeated calls at loop rate with unchanged yaw_time_ms must not flood the bus.
    for (int i = 0; i < 10; i++) {
        AP_DroneCAN_Test::send_yaw_and_flush();
    }
    EXPECT_EQ(mock_can.sent_frames.size(), 1U);
    EXPECT_EQ(AP_DroneCAN_Test::last_yaw_time_ms(), 1000U);

    // Advancing yaw_time_ms triggers exactly one new broadcast.
    AP_GPS_Test::set_yaw(true, 180.0f, 1200U, true, 0.0f);
    AP_DroneCAN_Test::send_yaw_and_flush();

    ASSERT_EQ(mock_can.sent_frames.size(), 2U);
    EXPECT_EQ(AP_DroneCAN_Test::last_yaw_time_ms(), 1200U);

    ASSERT_TRUE(decode_heading_frame(mock_can.sent_frames[1], heading));
    EXPECT_TRUE(heading.heading_valid);
    EXPECT_FALSE(heading.heading_accuracy_valid);
    EXPECT_NEAR(heading.heading_rad, radians(180.0f), 1e-2f);
    EXPECT_NEAR(heading.heading_accuracy_rad, 0.0f, 1e-3f);

    // Another call with the same updated timestamp must not broadcast again.
    AP_DroneCAN_Test::send_yaw_and_flush();
    EXPECT_EQ(mock_can.sent_frames.size(), 2U);
}

TEST(DroneCAN_GNSSYaw, StopsBroadcastingWhenYawDisabledOrLost)
{
    AP_DroneCAN_Test::setup();
    MockCANIface &mock_can = get_mock_can();

    AP_GPS_Test::set_yaw(true, 45.0f, 500U, false, 0.0f);
    AP_DroneCAN_Test::send_yaw_and_flush();
    ASSERT_EQ(mock_can.sent_frames.size(), 1U);

    // Default fallback accuracy is 10 deg when have_gps_yaw_accuracy is false.
    ardupilot_gnss_Heading heading{};
    ASSERT_TRUE(decode_heading_frame(mock_can.sent_frames[0], heading));
    EXPECT_TRUE(heading.heading_valid);
    EXPECT_TRUE(heading.heading_accuracy_valid);
    EXPECT_NEAR(heading.heading_rad, radians(45.0f), 1e-2f);
    EXPECT_NEAR(heading.heading_accuracy_rad, radians(10.0f), 1e-2f);

    // Disabling GPS yaw must suppress any further broadcasts.
    AP_GPS_Test::force_disable_yaw(true);
    AP_DroneCAN_Test::send_yaw_and_flush();
    EXPECT_EQ(mock_can.sent_frames.size(), 1U);
    EXPECT_EQ(AP_DroneCAN_Test::last_yaw_time_ms(), 500U);

    AP_GPS_Test::force_disable_yaw(false);
    AP_GPS_Test::set_yaw(false, 270.0f, 900U, true, 1.0f);
    AP_DroneCAN_Test::send_yaw_and_flush();
    EXPECT_EQ(mock_can.sent_frames.size(), 1U);
    EXPECT_EQ(AP_DroneCAN_Test::last_yaw_time_ms(), 500U);
}

} // namespace
#endif // AP_DRONECAN_SEND_GPS
#endif // HAL_ENABLE_DRONECAN_DRIVERS

AP_GTEST_MAIN()
