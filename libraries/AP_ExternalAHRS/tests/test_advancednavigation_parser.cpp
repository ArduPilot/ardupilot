#define AP_MATH_ALLOW_DOUBLE_FUNCTIONS 1

#include <AP_gtest.h>
#include <AP_ExternalAHRS/AP_ExternalAHRS_AdvancedNavigation_Parser.h>

const AP_HAL::HAL& hal = AP_HAL::get_HAL();

#if AP_EXTERNAL_AHRS_ADVANCEDNAVIGATION_ENABLED

using Parser = AP_ExternalAHRS_AdvancedNavigation_Parser;

namespace
{
// reference packets with the LRC and CRC worked out independently of the driver
const uint8_t REQUEST_DEVICE_INFORMATION[] { 0x9A, 0x01, 0x01, 0x93, 0xD1, 0x03 };
// acknowledges a packet timer period packet with crc 0x1234 as successful
const uint8_t ACKNOWLEDGE_PACKET_TIMER_PERIOD[] { 0xA5, 0x00, 0x04, 0x94, 0xC3, 0xB4, 0x34, 0x12, 0x00 };

constexpr uint16_t PARSE_BUFFER_SIZE = 2 * sizeof(Parser::Packet);

class ANPPParserTest : public ::testing::Test
{
protected:
    void load_all(const uint8_t *data, uint16_t length)
    {
        ASSERT_EQ(parser.load(data, length), length);
    }

    void load_all(const Parser::Packet &packet)
    {
        load_all(packet.base(), packet.size());
    }

    Parser parser {};
};

Parser::Packet make_packet(Parser::PacketId id, const void *payload, uint8_t length)
{
    Parser::Packet packet {};
    memcpy(packet.payload.bytes, payload, length);
    packet.encode(id, length);
    return packet;
}

// floating point literals are single precision in ArduPilot builds, so the
// coordinates are built from integers to keep them exact
double radians_from_deg_e7(int32_t deg_e7)
{
    return double(deg_e7) / 10000000 * DEG_TO_RAD_DOUBLE;
}

Parser::SystemState make_system_state()
{
    Parser::SystemState system_state {};
    system_state.system_status = 0x0102;
    system_state.filter_status = 0x0304;
    system_state.unix_time_seconds = 1700000000;
    system_state.llh[0] = radians_from_deg_e7(-338688000);
    system_state.llh[1] = radians_from_deg_e7(1512093000);
    system_state.llh[2] = 58.5;
    system_state.velocity_ned[0] = 1.5f;
    system_state.rph[2] = 0.25f;
    return system_state;
}
}

TEST(ANPPPacket, EncodesReferenceRequest)
{
    Parser::Packet packet {};
    packet.payload.request = Parser::PacketId::DEVICE_INFORMATION_ID;
    packet.encode(Parser::PacketId::REQUEST_ID, sizeof(packet.payload.request));

    ASSERT_EQ(packet.size(), sizeof(REQUEST_DEVICE_INFORMATION));
    EXPECT_EQ(memcmp(packet.base(), REQUEST_DEVICE_INFORMATION, packet.size()), 0);
    EXPECT_TRUE(packet.header.check_lrc());
}

TEST(ANPPPacket, PayloadComplete)
{
    const uint8_t payload[Parser::MAXIMUM_PACKET_SIZE] {};

    EXPECT_FALSE(make_packet(Parser::PacketId::SYSTEM_STATE_ID, payload, sizeof(Parser::SystemState) - 1).payload_complete());
    EXPECT_TRUE(make_packet(Parser::PacketId::SYSTEM_STATE_ID, payload, sizeof(Parser::SystemState)).payload_complete());
    // newer firmware may append fields
    EXPECT_TRUE(make_packet(Parser::PacketId::SYSTEM_STATE_ID, payload, sizeof(Parser::SystemState) + 8).payload_complete());

    EXPECT_FALSE(make_packet(Parser::PacketId::ACKNOWLEDGE_ID, payload, sizeof(Parser::Acknowledge) - 1).payload_complete());
    EXPECT_TRUE(make_packet(Parser::PacketId::ACKNOWLEDGE_ID, payload, sizeof(Parser::Acknowledge)).payload_complete());
}

TEST_F(ANPPParserTest, EmptyBufferHasNoPacket)
{
    EXPECT_EQ(parser.parse(), nullptr);
}

TEST_F(ANPPParserTest, ParsesReferenceAcknowledge)
{
    load_all(ACKNOWLEDGE_PACKET_TIMER_PERIOD, sizeof(ACKNOWLEDGE_PACKET_TIMER_PERIOD));

    const Parser::Packet *packet = parser.parse();
    ASSERT_NE(packet, nullptr);
    EXPECT_EQ(packet->id(), Parser::PacketId::ACKNOWLEDGE_ID);

    ASSERT_TRUE(packet->payload_complete());
    const Parser::Acknowledge &acknowledge = packet->payload.acknowledge;
    EXPECT_EQ(acknowledge.id_acknowledged, Parser::PacketId::PACKET_TIMER_PERIOD_ID);
    EXPECT_EQ(acknowledge.crc_acknowledged, 0x1234);
    EXPECT_EQ(acknowledge.result, Parser::Acknowledge::Result::SUCCESS);

    EXPECT_EQ(parser.parse(), nullptr);
}

TEST_F(ANPPParserTest, RoundTripsSystemState)
{
    const Parser::SystemState sent = make_system_state();
    load_all(make_packet(Parser::PacketId::SYSTEM_STATE_ID, &sent, sizeof(sent)));

    const Parser::Packet *packet = parser.parse();
    ASSERT_NE(packet, nullptr);
    EXPECT_EQ(packet->id(), Parser::PacketId::SYSTEM_STATE_ID);
    ASSERT_TRUE(packet->payload_complete());
    EXPECT_EQ(memcmp(&sent, &packet->payload.system_state, sizeof(sent)), 0);
}

TEST_F(ANPPParserTest, ShortPacketAfterFullPacketIsIncomplete)
{
    const Parser::SystemState full = make_system_state();
    load_all(make_packet(Parser::PacketId::SYSTEM_STATE_ID, &full, sizeof(full)));
    ASSERT_NE(parser.parse(), nullptr);

    // the tail of the payload still holds the previous packet, so it must not be used
    const uint8_t short_payload[10] {};
    load_all(make_packet(Parser::PacketId::SYSTEM_STATE_ID, short_payload, sizeof(short_payload)));

    const Parser::Packet *packet = parser.parse();
    ASSERT_NE(packet, nullptr);
    EXPECT_EQ(packet->id(), Parser::PacketId::SYSTEM_STATE_ID);
    EXPECT_FALSE(packet->payload_complete());
}

TEST_F(ANPPParserTest, WaitsForPacketSplitAcrossLoads)
{
    const Parser::SystemState sent = make_system_state();
    const Parser::Packet packet = make_packet(Parser::PacketId::SYSTEM_STATE_ID, &sent, sizeof(sent));

    for (size_t i = 0; i < packet.size() - 1; i++) {
        load_all(&packet.base()[i], 1);
        ASSERT_EQ(parser.parse(), nullptr) << "parsed after " << i + 1 << " bytes";
    }
    load_all(&packet.base()[packet.size() - 1], 1);

    const Parser::Packet *parsed = parser.parse();
    ASSERT_NE(parsed, nullptr);
    EXPECT_EQ(parsed->id(), Parser::PacketId::SYSTEM_STATE_ID);
}

TEST_F(ANPPParserTest, SkipsNoiseBeforePacket)
{
    const uint8_t noise[] { 0xFF, 0x12, 0x34, 0x56, 0x78, 0x9A, 0xBC };
    load_all(noise, sizeof(noise));
    load_all(REQUEST_DEVICE_INFORMATION, sizeof(REQUEST_DEVICE_INFORMATION));

    const Parser::Packet *packet = parser.parse();
    ASSERT_NE(packet, nullptr);
    EXPECT_EQ(packet->id(), Parser::PacketId::REQUEST_ID);
    EXPECT_EQ(parser.parse(), nullptr);
}

TEST_F(ANPPParserTest, SkipsPacketWithBadCrc)
{
    uint8_t corrupted[sizeof(ACKNOWLEDGE_PACKET_TIMER_PERIOD)];
    memcpy(corrupted, ACKNOWLEDGE_PACKET_TIMER_PERIOD, sizeof(corrupted));
    corrupted[sizeof(corrupted) - 1] ^= 0x01;

    load_all(corrupted, sizeof(corrupted));
    load_all(REQUEST_DEVICE_INFORMATION, sizeof(REQUEST_DEVICE_INFORMATION));

    const Parser::Packet *packet = parser.parse();
    ASSERT_NE(packet, nullptr);
    EXPECT_EQ(packet->id(), Parser::PacketId::REQUEST_ID);
    EXPECT_EQ(parser.parse(), nullptr);
}

TEST_F(ANPPParserTest, FindsPacketInsideFalseHeader)
{
    // a header that passes the LRC check but whose payload fails the CRC
    Parser::PacketHeader false_header {};
    false_header.id = uint8_t(Parser::PacketId::SYSTEM_STATE_ID);
    false_header.length = 200;
    false_header.crc = 0x1234;
    false_header.lrc = false_header.calculate_lrc();

    load_all(reinterpret_cast<const uint8_t *>(&false_header), sizeof(false_header));
    load_all(REQUEST_DEVICE_INFORMATION, sizeof(REQUEST_DEVICE_INFORMATION));

    // the parser can't tell the header is false until its payload is complete
    EXPECT_EQ(parser.parse(), nullptr);

    const uint8_t padding[200] {};
    load_all(padding, sizeof(padding));

    const Parser::Packet *packet = parser.parse();
    ASSERT_NE(packet, nullptr);
    EXPECT_EQ(packet->id(), Parser::PacketId::REQUEST_ID);
}

TEST_F(ANPPParserTest, ParsesBackToBackPackets)
{
    const Parser::SystemState system_state = make_system_state();
    load_all(REQUEST_DEVICE_INFORMATION, sizeof(REQUEST_DEVICE_INFORMATION));
    load_all(make_packet(Parser::PacketId::SYSTEM_STATE_ID, &system_state, sizeof(system_state)));
    load_all(ACKNOWLEDGE_PACKET_TIMER_PERIOD, sizeof(ACKNOWLEDGE_PACKET_TIMER_PERIOD));

    const Parser::PacketId expected[] { Parser::PacketId::REQUEST_ID, Parser::PacketId::SYSTEM_STATE_ID, Parser::PacketId::ACKNOWLEDGE_ID };
    for (const Parser::PacketId id : expected) {
        const Parser::Packet *packet = parser.parse();
        ASSERT_NE(packet, nullptr);
        EXPECT_EQ(packet->id(), id);
    }
    EXPECT_EQ(parser.parse(), nullptr);
}

TEST_F(ANPPParserTest, ParsesMaximumLengthPacket)
{
    uint8_t payload[Parser::MAXIMUM_PACKET_SIZE];
    for (size_t i = 0; i < sizeof(payload); i++) {
        payload[i] = uint8_t(i);
    }
    const Parser::Packet sent = make_packet(Parser::PacketId::SYSTEM_STATE_ID, payload, sizeof(payload));
    load_all(sent);

    const Parser::Packet *packet = parser.parse();
    ASSERT_NE(packet, nullptr);
    ASSERT_EQ(packet->size(), sent.size());
    EXPECT_EQ(memcmp(packet->base(), sent.base(), sent.size()), 0);
}

TEST_F(ANPPParserTest, LoadIsLimitedToFreeSpace)
{
    uint8_t noise[PARSE_BUFFER_SIZE + 100];
    memset(noise, 0xFF, sizeof(noise));

    EXPECT_EQ(parser.load(noise, sizeof(noise)), PARSE_BUFFER_SIZE);
    EXPECT_EQ(parser.load(noise, sizeof(noise)), 0);

    // parsing discards the noise, which frees the buffer for the next packet
    EXPECT_EQ(parser.parse(), nullptr);
    load_all(REQUEST_DEVICE_INFORMATION, sizeof(REQUEST_DEVICE_INFORMATION));

    const Parser::Packet *packet = parser.parse();
    ASSERT_NE(packet, nullptr);
    EXPECT_EQ(packet->id(), Parser::PacketId::REQUEST_ID);
}

TEST(ANPPPayload, RawGnssGpsMessage)
{
    Parser::RawGnss raw_gnss {};
    // GPS week 2300, 123.456s into the week; GPS time is 18 leap seconds ahead of UTC
    raw_gnss.unix_time = 315964800U - 18U + 2300U * 604800U + 123U;
    raw_gnss.unix_microseconds = 456789;
    raw_gnss.llh[0] = radians_from_deg_e7(-338688000);
    raw_gnss.llh[1] = radians_from_deg_e7(1512093000);
    raw_gnss.llh[2] = 100.0;
    raw_gnss.velocity_ned[0] = 1.0f;
    raw_gnss.velocity_ned[1] = -2.0f;
    raw_gnss.velocity_ned[2] = 0.5f;
    raw_gnss.llh_standard_deviation[0] = 3.0f;
    raw_gnss.llh_standard_deviation[1] = 4.0f;
    raw_gnss.llh_standard_deviation[2] = 6.0f;
    raw_gnss.status = uint16_t(Parser::RawGnss::GnssFixType::RTK_FIXED) |
                      uint16_t(Parser::RawGnss::GnssStatusFlags::GNSS_VELOCITY_VALID) |
                      uint16_t(Parser::RawGnss::GnssStatusFlags::GNSS_TIME_VALID);

    AP_ExternalAHRS::gps_data_message_t message {};
    raw_gnss.get_gps_message(message, 20.5f);

    EXPECT_EQ(message.gps_week, 2300);
    EXPECT_EQ(message.ms_tow, 123456U);
    EXPECT_EQ(message.fix_type, AP_GPS_FixType::RTK_FIXED);
    EXPECT_FLOAT_EQ(message.horizontal_pos_accuracy, 5.0f);
    EXPECT_FLOAT_EQ(message.vertical_pos_accuracy, 6.0f);
    EXPECT_FLOAT_EQ(message.ned_vel_north, 1.0f);
    EXPECT_FLOAT_EQ(message.ned_vel_east, -2.0f);
    EXPECT_FLOAT_EQ(message.ned_vel_down, 0.5f);
    EXPECT_NEAR(message.latitude, -338688000, 1);
    EXPECT_NEAR(message.longitude, 1512093000, 1);
    EXPECT_EQ(message.msl_altitude, 7950);
}

TEST(ANPPPayload, RawGnssTimeBeforeGpsEpochIsIgnored)
{
    Parser::RawGnss raw_gnss {};
    raw_gnss.status = uint16_t(Parser::RawGnss::GnssStatusFlags::GNSS_TIME_VALID);
    AP_ExternalAHRS::gps_data_message_t message {};
    raw_gnss.get_gps_message(message, 0);

    EXPECT_EQ(message.gps_week, 0);
    EXPECT_EQ(message.ms_tow, 0U);
}

TEST(ANPPPayload, RawGnssTimeNeedsTimeValid)
{
    Parser::RawGnss raw_gnss {};
    raw_gnss.unix_time = 315964800U - 18U + 2300U * 604800U + 123U;
    raw_gnss.status = uint16_t(Parser::RawGnss::GnssFixType::FIX_3D) |
                      uint16_t(Parser::RawGnss::GnssStatusFlags::GNSS_VELOCITY_VALID);

    AP_ExternalAHRS::gps_data_message_t message {};
    raw_gnss.get_gps_message(message, 0);

    EXPECT_EQ(message.gps_week, 0);
    EXPECT_EQ(message.ms_tow, 0U);
    EXPECT_EQ(message.fix_type, AP_GPS_FixType::FIX_3D);
}

TEST(ANPPPayload, RawGnssFixNeedsVelocityValid)
{
    Parser::RawGnss raw_gnss {};
    raw_gnss.llh[0] = radians_from_deg_e7(-338688000);
    raw_gnss.llh[1] = radians_from_deg_e7(1512093000);
    raw_gnss.velocity_ned[0] = 1.0f;
    raw_gnss.status = uint16_t(Parser::RawGnss::GnssFixType::FIX_3D);

    AP_ExternalAHRS::gps_data_message_t message {};
    raw_gnss.get_gps_message(message, 0);

    EXPECT_EQ(message.fix_type, AP_GPS_FixType::NONE);
    EXPECT_FLOAT_EQ(message.ned_vel_north, 0.0f);
}

TEST(ANPPPayload, RawGnssWithoutUsableFixReportsNoFix)
{
    Parser::RawGnss raw_gnss {};
    raw_gnss.unix_time = 315964800U - 18U + 2300U * 604800U;
    raw_gnss.llh[0] = radians_from_deg_e7(-338688000);
    raw_gnss.llh[1] = radians_from_deg_e7(1512093000);
    raw_gnss.llh_standard_deviation[0] = INFINITY;
    raw_gnss.llh_standard_deviation[1] = INFINITY;
    raw_gnss.llh_standard_deviation[2] = INFINITY;
    raw_gnss.status = uint16_t(Parser::RawGnss::GnssFixType::FIX_3D) |
                      uint16_t(Parser::RawGnss::GnssStatusFlags::GNSS_VELOCITY_VALID) |
                      uint16_t(Parser::RawGnss::GnssStatusFlags::GNSS_TIME_VALID);

    AP_ExternalAHRS::gps_data_message_t message {};
    raw_gnss.get_gps_message(message, 20.5f);

    EXPECT_EQ(message.gps_week, 2300);
    EXPECT_EQ(message.fix_type, AP_GPS_FixType::NONE);
    EXPECT_EQ(message.latitude, 0);
    EXPECT_EQ(message.longitude, 0);
    EXPECT_FLOAT_EQ(message.horizontal_pos_accuracy, 0.0f);
}

TEST(ANPPPayload, RawGnssFixTypes)
{
    const struct {
        Parser::RawGnss::GnssFixType fix;
        AP_GPS_FixType expected;
    } cases[] {
        { Parser::RawGnss::GnssFixType::NONE, AP_GPS_FixType::NONE },
        { Parser::RawGnss::GnssFixType::FIX_2D, AP_GPS_FixType::FIX_2D },
        { Parser::RawGnss::GnssFixType::FIX_3D, AP_GPS_FixType::FIX_3D },
        { Parser::RawGnss::GnssFixType::SBAS, AP_GPS_FixType::DGPS },
        { Parser::RawGnss::GnssFixType::DGPS, AP_GPS_FixType::DGPS },
        { Parser::RawGnss::GnssFixType::OMNISTAR, AP_GPS_FixType::DGPS },
        { Parser::RawGnss::GnssFixType::RTK_FLOAT, AP_GPS_FixType::RTK_FLOAT },
        { Parser::RawGnss::GnssFixType::RTK_FIXED, AP_GPS_FixType::RTK_FIXED },
    };
    for (const auto &c : cases) {
        Parser::RawGnss raw_gnss {};
        // the other status bits must not affect the fix type
        raw_gnss.status = uint16_t(c.fix) | uint16_t(Parser::RawGnss::GnssStatusFlags::GNSS_HEADING_VALID);
        EXPECT_EQ(raw_gnss.get_fix_type(), c.fix);
        EXPECT_EQ(raw_gnss.get_ap_fix_type(), c.expected);
    }
}

TEST(ANPPPayload, RawGnssValidity)
{
    Parser::RawGnss raw_gnss {};
    EXPECT_FALSE(raw_gnss.velocity_valid());
    EXPECT_FALSE(raw_gnss.fix_valid());

    raw_gnss.status = uint16_t(Parser::RawGnss::GnssStatusFlags::GNSS_VELOCITY_VALID);
    EXPECT_TRUE(raw_gnss.velocity_valid());
    EXPECT_TRUE(raw_gnss.fix_valid());

    raw_gnss.velocity_ned[2] = NAN;
    EXPECT_FALSE(raw_gnss.velocity_valid());
    EXPECT_FALSE(raw_gnss.fix_valid());

    raw_gnss.velocity_ned[2] = 0;
    raw_gnss.llh_standard_deviation[2] = NAN;
    EXPECT_TRUE(raw_gnss.position_valid());
    EXPECT_FALSE(raw_gnss.fix_valid());

    raw_gnss.llh_standard_deviation[2] = 0;
    raw_gnss.llh[0] = NAN;
    EXPECT_FALSE(raw_gnss.position_valid());
    EXPECT_FALSE(raw_gnss.fix_valid());
}

TEST(ANPPPayload, RawGnssYawNeedsHeadingValid)
{
    Parser::RawGnss raw_gnss {};
    EXPECT_FALSE(raw_gnss.has_yaw());

    raw_gnss.status = uint16_t(Parser::RawGnss::GnssStatusFlags::GNSS_HEADING_VALID);
    EXPECT_TRUE(raw_gnss.has_yaw());

    raw_gnss.yaw_sd = NAN;
    EXPECT_FALSE(raw_gnss.has_yaw());
}

TEST(ANPPPayload, RawSensorsValidityIsPerSensor)
{
    Parser::RawSensors raw_sensors {};
    EXPECT_TRUE(raw_sensors.imu_valid());
    EXPECT_TRUE(raw_sensors.mag_valid());
    EXPECT_TRUE(raw_sensors.baro_valid());

    raw_sensors.magnetometers[1] = NAN;
    EXPECT_TRUE(raw_sensors.imu_valid());
    EXPECT_FALSE(raw_sensors.mag_valid());
    EXPECT_TRUE(raw_sensors.baro_valid());

    raw_sensors.pressure = NAN;
    EXPECT_TRUE(raw_sensors.imu_valid());
    EXPECT_FALSE(raw_sensors.baro_valid());

    raw_sensors.gyroscopes[2] = NAN;
    EXPECT_FALSE(raw_sensors.imu_valid());
}

TEST(ANPPPayload, SystemStateLocationUsesGeoidHeight)
{
    Parser::SystemState system_state = make_system_state();

    const Location loc = system_state.get_location(18.5f);
    EXPECT_NEAR(loc.lat, -338688000, 1);
    EXPECT_NEAR(loc.lng, 1512093000, 1);
    EXPECT_EQ(loc.alt, 4000);

    system_state.llh_standard_deviation[0] = 3.0f;
    system_state.llh_standard_deviation[1] = 4.0f;
    system_state.llh_standard_deviation[2] = 7.0f;
    EXPECT_FLOAT_EQ(system_state.get_horizontal_position_accuracy(), 5.0f);
    EXPECT_FLOAT_EQ(system_state.get_vertical_position_accuracy(), 7.0f);
}

TEST(ANPPPayload, SystemStateValidity)
{
    Parser::SystemState system_state = make_system_state();
    EXPECT_TRUE(system_state.orientation_valid());
    EXPECT_TRUE(system_state.velocity_valid());
    EXPECT_TRUE(system_state.position_valid());

    system_state.rph[0] = NAN;
    system_state.velocity_ned[1] = NAN;
    system_state.llh[2] = NAN;
    EXPECT_FALSE(system_state.orientation_valid());
    EXPECT_FALSE(system_state.velocity_valid());
    EXPECT_FALSE(system_state.position_valid());
}

TEST(ANPPPayload, VelocityStandardDeviation)
{
    Parser::VelocityStandardDeviation velocity_sd { { 3.0f, 4.0f, 1.0f } };
    EXPECT_TRUE(velocity_sd.is_valid());
    EXPECT_FLOAT_EQ(velocity_sd.get_horizontal_velocity_accuracy(), 5.0f);

    velocity_sd.sd[2] = NAN;
    EXPECT_FALSE(velocity_sd.is_valid());
}

TEST(ANPPPayload, FilterFixType)
{
    const uint16_t filter_status = (uint16_t(Parser::RawGnss::GnssFixType::RTK_FLOAT) << Parser::SystemState::GNSS_FIX_TYPE_SHIFT) |
                                   uint16_t(Parser::SystemState::FilterStatusFlags::ORIENTATION_FILTER_INITIALISED) |
                                   uint16_t(Parser::SystemState::FilterStatusFlags::EVENT1_FLAG);
    EXPECT_EQ(Parser::get_filter_fix_type(filter_status), Parser::RawGnss::GnssFixType::RTK_FLOAT);
    EXPECT_EQ(Parser::get_filter_fix_type(0xFF8F), Parser::RawGnss::GnssFixType::NONE);
}

TEST(ANPPPayload, SatelliteCount)
{
    Parser::Satellites satellites {};
    satellites.gps_satellites = 10;
    satellites.glonass_satellites = 6;
    satellites.beidou_satellites = 5;
    satellites.galileo_satellites = 7;
    satellites.sbas_satellites = 2;
    EXPECT_EQ(satellites.get_satellite_count(), 30);
}

TEST(ANPPPayload, PayloadSize)
{
    EXPECT_EQ(Parser::get_payload_size(Parser::PacketId::SYSTEM_STATE_ID), sizeof(Parser::SystemState));
    EXPECT_EQ(Parser::get_payload_size(Parser::PacketId::RAW_GNSS_ID), sizeof(Parser::RawGnss));
    EXPECT_EQ(Parser::get_payload_size(Parser::PacketId::GEOID_HEIGHT_ID), sizeof(Parser::GeoidHeight));
    EXPECT_EQ(Parser::get_payload_size(Parser::PacketId::ACKNOWLEDGE_ID), sizeof(Parser::Acknowledge));
    EXPECT_EQ(Parser::get_payload_size(Parser::PacketId::DEVICE_INFORMATION_ID), sizeof(Parser::DeviceInfo));
    EXPECT_EQ(Parser::get_payload_size(Parser::PacketId::PACKET_TIMER_PERIOD_ID), unsigned(Parser::MAXIMUM_PACKET_SIZE));
}

TEST(ANPPPayload, Names)
{
    EXPECT_STREQ(Parser::get_device_name(Parser::DeviceId::CERTUS_MINI_D20), "Certus Mini D");
    EXPECT_STREQ(Parser::get_device_name(Parser::DeviceId(9999)), "Unknown Device ID");
    EXPECT_STREQ(Parser::get_acknowledge_result_name(Parser::Acknowledge::Result::RANGE_ERROR), "Range error");
    EXPECT_STREQ(Parser::get_acknowledge_result_name(Parser::Acknowledge::Result(200)), "Unknown error");
}

#endif // AP_EXTERNAL_AHRS_ADVANCEDNAVIGATION_ENABLED

AP_GTEST_MAIN()
