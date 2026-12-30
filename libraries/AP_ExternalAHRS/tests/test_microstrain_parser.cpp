#include <AP_gtest.h>
#include <AP_ExternalAHRS/MicroStrain_common.h>

#include <initializer_list>
#include <string.h>

const AP_HAL::HAL& hal = AP_HAL::get_HAL();

#if AP_MICROSTRAIN_ENABLED

class MicroStrainParser : public AP_MicroStrain
{
public:
    using AP_MicroStrain::DescriptorSet;
    using AP_MicroStrain::imu_data;
    using AP_MicroStrain::gnss_data;
    using AP_MicroStrain::filter_data;
    using AP_MicroStrain::filter_status;

    // start a new payload
    void begin(DescriptorSet _set)
    {
        set = _set;
        len = 0;
    }

    void put_u8(uint8_t v)
    {
        ASSERT_LT(len, sizeof(payload));
        payload[len++] = v;
    }

    void put_u16(uint16_t v)
    {
        put_u8(v >> 8);
        put_u8(v & 0xFF);
    }

    void put_floats(std::initializer_list<float> values)
    {
        for (const float f : values) {
            uint32_t v;
            memcpy(&v, &f, sizeof(v));
            put_u16(v >> 16);
            put_u16(v & 0xFFFF);
        }
    }

    void put_doubles(std::initializer_list<double> values)
    {
        for (const double d : values) {
            uint64_t v;
            memcpy(&v, &d, sizeof(v));
            for (int8_t shift = 48; shift >= 0; shift -= 16) {
                put_u16((v >> shift) & 0xFFFF);
            }
        }
    }

    // a field with a descriptor the parser does not use
    void put_unknown_field(uint8_t field_len)
    {
        put_u8(field_len);
        put_u8(0xFE);
        for (uint8_t i = 2; i < field_len; i++) {
            put_u8(0);
        }
    }

    // send the payload with a valid checksum, returns true if the packet was accepted
    bool send()
    {
        const uint8_t header[] { SYNC_ONE, SYNC_TWO, uint8_t(set), len };
        uint8_t ck1 = 0;
        uint8_t ck2 = 0;
        DescriptorSet received {};
        for (const uint8_t b : header) {
            ck1 += b;
            ck2 += ck1;
            EXPECT_FALSE(handle_byte(b, received));
        }
        for (uint8_t i = 0; i < len; i++) {
            ck1 += payload[i];
            ck2 += ck1;
            EXPECT_FALSE(handle_byte(payload[i], received));
        }
        EXPECT_FALSE(handle_byte(ck1, received));
        return handle_byte(ck2, received) && received == set;
    }

private:
    DescriptorSet set;
    uint8_t payload[255];
    uint8_t len;
};

using DescriptorSet = MicroStrainParser::DescriptorSet;

static const DescriptorSet all_sets[] {
    DescriptorSet::IMUData,
    DescriptorSet::GNSSRecv1,
    DescriptorSet::FilterData,
};

TEST(MicroStrainParser, ValidIMU)
{
    MicroStrainParser p {};
    p.begin(DescriptorSet::IMUData);
    p.put_u16(0x0617);
    p.put_floats({1000});
    p.put_u16(0x0E06);
    p.put_floats({0.1, 0.2, 0.3});
    p.put_u16(0x0E04);
    p.put_floats({0, 0, -1});
    p.put_u16(0x0E05);
    p.put_floats({1, 2, 3});
    p.put_u16(0x120A);
    p.put_floats({1, 0, 0, 0});
    ASSERT_TRUE(p.send());

    EXPECT_FLOAT_EQ(p.imu_data.pressure, 100000);
    EXPECT_FLOAT_EQ(p.imu_data.mag.z, 300);
    EXPECT_FLOAT_EQ(p.imu_data.accel.z, -GRAVITY_MSS);
    EXPECT_FLOAT_EQ(p.imu_data.gyro.y, 2);
    EXPECT_FLOAT_EQ(p.imu_data.quat.q1, 1);
}

TEST(MicroStrainParser, ValidGNSS)
{
    MicroStrainParser p {};
    p.begin(DescriptorSet::GNSSRecv2);
    p.put_u16(0x0ED3);
    p.put_doubles({1.5});
    p.put_u16(2300);
    p.put_u16(3);
    p.put_u16(0x080B);
    p.put_u8(0);    // 3D fix
    p.put_u8(19);
    p.put_u16(0);
    p.put_u16(0);
    p.put_u16(0x2C03);
    p.put_doubles({-35.5, 149.25, 600, 584});
    p.put_floats({0.5, 0.75});
    p.put_u16(31);
    p.put_u16(0x2007);
    p.put_floats({1, 2, 3, 4, 5, 6, 7});
    p.put_u16(127);
    p.put_u16(0x2405);
    p.put_floats({1, 2, 3, 4, 5, 6, 0.25, 8});
    p.put_u16(31);
    ASSERT_TRUE(p.send());

    const auto &gnss = p.gnss_data[1];
    EXPECT_EQ(gnss.tow_ms, 1500U);
    EXPECT_EQ(gnss.week, 2300);
    EXPECT_EQ(gnss.fix_type, AP_GPS_FixType::FIX_3D);
    EXPECT_EQ(gnss.satellites, 19);
    EXPECT_EQ(gnss.lat, -355000000);
    EXPECT_EQ(gnss.lon, 1492500000);
    EXPECT_EQ(gnss.msl_altitude, 58400);
    EXPECT_FLOAT_EQ(gnss.vertical_position_accuracy, 0.75);
    EXPECT_FLOAT_EQ(gnss.hdop, 3);
    EXPECT_FLOAT_EQ(gnss.vdop, 4);
    EXPECT_FLOAT_EQ(gnss.ned_velocity_down, 3);
    EXPECT_FLOAT_EQ(gnss.speed_accuracy, 0.25);
}

TEST(MicroStrainParser, ValidFilter)
{
    MicroStrainParser p {};
    p.begin(DescriptorSet::FilterData);
    p.put_u16(0x0ED3);
    p.put_doubles({1.5});
    p.put_u16(2300);
    p.put_u16(3);
    // unlike the GNSS position this has no MSL altitude
    p.put_u16(0x1C01);
    p.put_doubles({-35.5, 149.25, 600});
    p.put_u16(1);
    p.put_u16(0x1002);
    p.put_floats({1, 2, 3});
    p.put_u16(1);
    p.put_u16(0x1403);
    p.put_floats({1, 0, 0, 0});
    p.put_u16(1);
    p.put_u16(0x1008);
    p.put_floats({4, 5, 6});
    p.put_u16(1);
    p.put_u16(0x1009);
    p.put_floats({7, 8, 9});
    p.put_u16(1);
    p.put_u16(0x0810);
    p.put_u16(4);
    p.put_u16(3);
    p.put_u16(2);
    ASSERT_TRUE(p.send());

    EXPECT_EQ(p.filter_data.tow_ms, 1500U);
    EXPECT_EQ(p.filter_data.week, 2300);
    EXPECT_EQ(p.filter_data.lat, -355000000);
    EXPECT_EQ(p.filter_data.lon, 1492500000);
    EXPECT_EQ(p.filter_data.hae_altitude, 60000);
    EXPECT_FLOAT_EQ(p.filter_data.ned_velocity_down, 3);
    EXPECT_FLOAT_EQ(p.filter_data.attitude_quat.q1, 1);
    EXPECT_FLOAT_EQ(p.filter_data.ned_position_uncertainty.z, 6);
    EXPECT_FLOAT_EQ(p.filter_data.ned_velocity_uncertainty.z, 9);
    EXPECT_EQ(p.filter_status.state, 4);
    EXPECT_EQ(p.filter_status.mode, 3);
    EXPECT_EQ(p.filter_status.flags, 2);
}

// a length of zero does not advance to another field, parsing must still finish
TEST(MicroStrainParser, ZeroLengthField)
{
    for (const auto set : all_sets) {
        MicroStrainParser p {};
        p.begin(set);
        p.put_unknown_field(4);
        p.put_u16(0x00FE);
        EXPECT_TRUE(p.send());
    }
}

// a length which takes a uint8_t offset back to the start, parsing must still finish
TEST(MicroStrainParser, WrappingField)
{
    for (const auto set : all_sets) {
        MicroStrainParser p {};
        p.begin(set);
        p.put_unknown_field(250);
        p.put_u16(0x06FE);
        EXPECT_TRUE(p.send());
    }
}

// a field which runs past the end of a full payload must not be used
TEST(MicroStrainParser, FieldPastEndOfPayload)
{
    MicroStrainParser p {};

    p.begin(DescriptorSet::IMUData);
    p.put_unknown_field(249);
    p.put_u16(0x0E05);
    p.put_floats({1});
    ASSERT_TRUE(p.send());
    EXPECT_TRUE(p.imu_data.gyro.is_zero());

    p.begin(DescriptorSet::GNSSRecv1);
    p.put_unknown_field(245);
    p.put_u16(0x2C03);
    p.put_doubles({-35.5});
    ASSERT_TRUE(p.send());
    EXPECT_EQ(p.gnss_data[0].lat, 0);

    p.begin(DescriptorSet::FilterData);
    p.put_unknown_field(245);
    p.put_u16(0x1C01);
    p.put_doubles({-35.5});
    ASSERT_TRUE(p.send());
    EXPECT_EQ(p.filter_data.lat, 0);
}

// a field too short for its descriptor is skipped, the field after it is still used
TEST(MicroStrainParser, ShortField)
{
    MicroStrainParser p {};

    p.begin(DescriptorSet::IMUData);
    p.put_u16(0x0605);
    p.put_floats({1});
    p.put_u16(0x0617);
    p.put_floats({1000});
    ASSERT_TRUE(p.send());
    EXPECT_TRUE(p.imu_data.gyro.is_zero());
    EXPECT_FLOAT_EQ(p.imu_data.pressure, 100000);

    p.begin(DescriptorSet::GNSSRecv1);
    p.put_u16(0x0A03);
    p.put_doubles({-35.5});
    p.put_u16(0x040B);
    p.put_u8(0);
    p.put_u8(19);
    ASSERT_TRUE(p.send());
    EXPECT_EQ(p.gnss_data[0].lat, 0);
    EXPECT_EQ(p.gnss_data[0].satellites, 19);

    p.begin(DescriptorSet::FilterData);
    p.put_u16(0x0A01);
    p.put_doubles({-35.5});
    p.put_u16(0x0810);
    p.put_u16(4);
    p.put_u16(3);
    p.put_u16(2);
    ASSERT_TRUE(p.send());
    EXPECT_EQ(p.filter_data.lat, 0);
    EXPECT_EQ(p.filter_status.state, 4);
}

#endif // AP_MICROSTRAIN_ENABLED

AP_GTEST_MAIN()
