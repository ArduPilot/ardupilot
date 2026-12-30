/*
 * Copyright (C) 2016  Intel Corporation. All rights reserved.
 *
 * This file is free software: you can redistribute it and/or modify it
 * under the terms of the GNU General Public License as published by the
 * Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This file is distributed in the hope that it will be useful, but
 * WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License along
 * with this program.  If not, see <http://www.gnu.org/licenses/>.
 */
#include <AP_gtest.h>

#include <AP_GPS/AP_GPS_Clock.h>
#include <AP_GPS/AP_GPS_DroneCAN.h>
#include <AP_GPS/AP_GPS_NMEA.h>
#include <AP_GPS/AP_GPS_Blended.h>
#include <memory>
#include <string>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

class AP_GPS_NMEA_Test
{
public:
    int32_t parse_decimal_100(const char *p) const
    {
        return AP_GPS_NMEA::_parse_decimal_100(p);
    }

    // drivers are always heap allocated, which zeroes them; a stack
    // instance would leave members like _last_KSXT_pos_ms uninitialised
    static AP_GPS_NMEA *make(AP_GPS::GPS_State &state);

    // feed a sentence body, adding '$', the checksum and line ending
    static void feed(AP_GPS_NMEA &nmea, const std::string &body, bool with_checksum=true)
    {
        uint8_t cs = 0;
        for (char c : body) {
            cs ^= uint8_t(c);
        }
        char tail[8];
        snprintf(tail, sizeof(tail), "*%02X\r\n", cs);
        const std::string s = "$" + body + (with_checksum ? tail : "\r\n");
        for (char c : s) {
            nmea._decode(c);
        }
    }
    static const double *ksxt_fields(const AP_GPS_NMEA &nmea) { return nmea._ksxt.fields; }
    static bool is_rmc(const AP_GPS_NMEA &nmea) { return nmea._sentence_type == AP_GPS_NMEA::_GPS_SENTENCE_RMC; }
    // the RMC term number that lands on a given GGA term in the dispatch switch
    static uint16_t rmc_term_aliasing_gga(uint8_t gga_term)
    {
        return AP_GPS_NMEA::_GPS_SENTENCE_GGA - AP_GPS_NMEA::_GPS_SENTENCE_RMC + gga_term;
    }
    static std::string phd_bytes(const AP_GPS_NMEA &nmea) { return std::string((const char *)&nmea._phd, sizeof(nmea._phd)); }
    static std::string ksxt_bytes(const AP_GPS_NMEA &nmea) { return std::string((const char *)&nmea._ksxt, sizeof(nmea._ksxt)); }
#if AP_GPS_NMEA_UNICORE_ENABLED
    static std::string agrica_bytes(const AP_GPS_NMEA &nmea) { return std::string((const char *)&nmea._agrica, sizeof(nmea._agrica)); }
#endif
};

TEST(AP_GPS_NMEA, parse_decimal_100)
{
    AP_GPS_NMEA_Test test;

    /* Positive numbers with possible round/truncate */
    ASSERT_EQ(100, test.parse_decimal_100("1.0"));
    ASSERT_EQ(100, test.parse_decimal_100("1.00"));
    ASSERT_EQ(100, test.parse_decimal_100("1.001"));
    ASSERT_EQ(101, test.parse_decimal_100("1.006"));

    /* Positive numbers with possible round/truncate with + signal */
    ASSERT_EQ(100, test.parse_decimal_100("+1.0"));
    ASSERT_EQ(100, test.parse_decimal_100("+1.00"));
    ASSERT_EQ(100, test.parse_decimal_100("+1.001"));
    ASSERT_EQ(101, test.parse_decimal_100("+1.006"));

    /* Positive numbers in (0, 1) range, with possible round/truncate */
    ASSERT_EQ(0, test.parse_decimal_100("0.0"));
    ASSERT_EQ(0, test.parse_decimal_100("0.00"));
    ASSERT_EQ(0, test.parse_decimal_100("0.001"));
    ASSERT_EQ(1, test.parse_decimal_100("0.006"));

    /* Negative numbers in (-1, 0) range, with possible round/truncate */
    ASSERT_EQ(0, test.parse_decimal_100("-0.0"));
    ASSERT_EQ(0, test.parse_decimal_100("-0.00"));
    ASSERT_EQ(0, test.parse_decimal_100("-0.001"));
    ASSERT_EQ(-1, test.parse_decimal_100("-0.006"));
    ASSERT_EQ(-50, test.parse_decimal_100("-0.50"));

    /* Negative numbers with possible round/truncate */
    ASSERT_EQ(-100, test.parse_decimal_100("-1.0"));
    ASSERT_EQ(-100, test.parse_decimal_100("-1.00"));
    ASSERT_EQ(-100, test.parse_decimal_100("-1.001"));
    ASSERT_EQ(-101, test.parse_decimal_100("-1.006"));

    /* Integer numbers */
    ASSERT_EQ(100, test.parse_decimal_100("1"));
    ASSERT_EQ(-100, test.parse_decimal_100("-1"));
}

static AP_GPS gps;

#if GPS_MAX_RECEIVERS > 1

class AP_GPS_Test
{
public:
    static void setup()
    {
#if AP_GPS_BLENDED_ENABLED
        const uint8_t blended = GPS_BLENDED_INSTANCE;
        gps.drivers[blended] = new AP_GPS_Blended(gps, gps.params[blended], gps.state[blended], gps.timing[blended]);
#endif
        for (uint8_t i = 0; i < GPS_MAX_RECEIVERS; i++) {
            gps.params[i].type.set(AP_GPS::GPS_TYPE_SBF);
            gps.state[i].num_sats = 20;
            gps.state[i].last_gps_time_ms = AP_HAL::millis();
        }
    }

    static void teardown()
    {
#if AP_GPS_BLENDED_ENABLED
        delete gps.drivers[GPS_BLENDED_INSTANCE];
        gps.drivers[GPS_BLENDED_INSTANCE] = nullptr;
#endif
    }

    static uint8_t select(AP_GPS_FixType first, AP_GPS_FixType second, uint8_t primary, uint8_t auto_switch = 1)
    {
        gps.state[0].status = first;
        gps.state[1].status = second;
        gps.primary_instance = primary;
        gps._auto_switch.set(auto_switch);
        gps._primary.set(0);
        gps.update_primary();
        return gps.primary_instance;
    }

#if AP_GPS_BLENDED_ENABLED
    static AP_GPS_FixType blend(AP_GPS_FixType first, AP_GPS_FixType second)
    {
        gps._blend_mask.set(1); // Horizontal position accuracy.
        for (uint8_t i = 0; i < GPS_MAX_RECEIVERS; i++) {
            gps.state[i].last_gps_time_ms = 1;
            gps.state[i].have_horizontal_accuracy = true;
            gps.state[i].horizontal_accuracy = 0.25f;
            gps.state[i].location.lat = 100000000;
            gps.state[i].location.lng = 200000000;
        }
        EXPECT_EQ(select(first, second, 0, 2), GPS_BLENDED_INSTANCE);
        return gps.state[GPS_BLENDED_INSTANCE].status;
    }
#endif
};

TEST(AP_GPS, primary_fix_priority)
{
    AP_GPS_Test::setup();
    const AP_GPS_FixType ordered[] = {
        AP_GPS_FixType::NO_GPS, AP_GPS_FixType::NONE, AP_GPS_FixType::FIX_2D,
        AP_GPS_FixType::FIX_3D, AP_GPS_FixType::DGPS, AP_GPS_FixType::PPP,
        AP_GPS_FixType::RTK_FLOAT, AP_GPS_FixType::RTK_FIXED, AP_GPS_FixType::STATIC,
    };
    // Check every pair in both receiver positions and from either primary.
    for (uint8_t i = 0; i < ARRAY_SIZE(ordered); i++) {
        for (uint8_t j = 0; j < ARRAY_SIZE(ordered); j++) {
            for (uint8_t primary = 0; primary < 2; primary++) {
                EXPECT_EQ(AP_GPS_Test::select(ordered[i], ordered[j], primary),
                          i == j ? primary : (i > j ? 0 : 1));
            }
#if AP_GPS_BLENDED_ENABLED
            if (i >= 3 && j >= 3) {
                // Also check recovery from a blended solution.
                EXPECT_EQ(AP_GPS_Test::select(ordered[i], ordered[j], GPS_BLENDED_INSTANCE), i >= j ? 0 : 1);
            }
#endif
        }
    }
    // Explicit primary selection must still override quality ranking.
    EXPECT_EQ(AP_GPS_Test::select(AP_GPS_FixType::PPP, AP_GPS_FixType::RTK_FIXED, 1, 0), 0);
    EXPECT_EQ(AP_GPS_Test::select(AP_GPS_FixType::PPP, AP_GPS_FixType::RTK_FIXED, 1, 4), 0);
    AP_GPS_Test::teardown();
}

#if AP_GPS_BLENDED_ENABLED
TEST(AP_GPS, blended_fix_priority)
{
    AP_GPS_Test::setup();
    const AP_GPS_FixType statuses[] = {
        AP_GPS_FixType::RTK_FIXED, AP_GPS_FixType::RTK_FLOAT,
        AP_GPS_FixType::PPP, AP_GPS_FixType::DGPS, AP_GPS_FixType::FIX_3D,
    };
    for (const auto status : statuses) {
        const auto expected = (status == AP_GPS_FixType::RTK_FIXED || status == AP_GPS_FixType::RTK_FLOAT) ?
                              status : AP_GPS_FixType::PPP;
        EXPECT_EQ(AP_GPS_Test::blend(AP_GPS_FixType::PPP, status), expected);
        EXPECT_EQ(AP_GPS_Test::blend(status, AP_GPS_FixType::PPP), expected);
    }
    AP_GPS_Test::teardown();
}
#endif

#endif

// NMEA parser tests don't need more than one receiver
static AP_GPS::Params nmea_params;

AP_GPS_NMEA *AP_GPS_NMEA_Test::make(AP_GPS::GPS_State &state)
{
    AP_GPS_NMEA *nmea = NEW_NOTHROW AP_GPS_NMEA(gps, nmea_params, state, nullptr);
    EXPECT_NE(nullptr, nmea);
    return nmea;
}

static const char *KSXT_21_FIELDS = "KSXT,20211016083433.00,116.31296102,39.95817066,49.4911,223.57,-11.32,330.19,0.024,,1,3,28,27,,,,-0.012,0.021,0.020,,";

TEST(AP_GPS_NMEA, ksxt_fields)
{
    AP_GPS::GPS_State state {};
    std::unique_ptr<AP_GPS_NMEA> nmea_ptr {AP_GPS_NMEA_Test::make(state)};
    AP_GPS_NMEA &nmea = *nmea_ptr;

    AP_GPS_NMEA_Test::feed(nmea, KSXT_21_FIELDS);
    const double *f = AP_GPS_NMEA_Test::ksxt_fields(nmea);
    EXPECT_NEAR(116.31296102, f[1], 1e-4);
    EXPECT_NEAR(39.95817066, f[2], 1e-4);
    EXPECT_NEAR(0.020, f[18], 1e-4);

#if AP_GPS_NMEA_UNICORE_ENABLED
    // a 22nd field must not be written past the end of _ksxt.fields
    const std::string agrica = AP_GPS_NMEA_Test::agrica_bytes(nmea);
    AP_GPS_NMEA_Test::feed(nmea, std::string(KSXT_21_FIELDS) + ",12345.678");
    EXPECT_EQ(agrica, AP_GPS_NMEA_Test::agrica_bytes(nmea));
#endif
}

// a sentence with many terms must not alias into the fields of another
// sentence type (issue #35181)
TEST(AP_GPS_NMEA, long_sentences_do_not_alias)
{
    const char *heads[] = { "GPRMC", "GPGGA", "GPVTG", "GPHDT", "PHD", "GPTHS", "KSXT" };
    for (const char *head : heads) {
        for (uint16_t terms = 1; terms <= 300; terms++) {
            AP_GPS::GPS_State state {};
            std::unique_ptr<AP_GPS_NMEA> nmea_ptr {AP_GPS_NMEA_Test::make(state)};
            AP_GPS_NMEA &nmea = *nmea_ptr;
            const std::string phd = AP_GPS_NMEA_Test::phd_bytes(nmea);
            const std::string ksxt = AP_GPS_NMEA_Test::ksxt_bytes(nmea);
#if AP_GPS_NMEA_UNICORE_ENABLED
            const std::string agrica = AP_GPS_NMEA_Test::agrica_bytes(nmea);
#endif
            std::string body = head;
            for (uint16_t i = 0; i < terms; i++) {
                body += ",7";
            }
            // fields are stored before the checksum is checked
            AP_GPS_NMEA_Test::feed(nmea, body, false);
            if (strcmp(head, "PHD") != 0) {
                EXPECT_EQ(phd, AP_GPS_NMEA_Test::phd_bytes(nmea)) << head << " terms=" << terms;
            }
            if (strcmp(head, "KSXT") != 0) {
                EXPECT_EQ(ksxt, AP_GPS_NMEA_Test::ksxt_bytes(nmea)) << head << " terms=" << terms;
            }
#if AP_GPS_NMEA_UNICORE_ENABLED
            EXPECT_EQ(agrica, AP_GPS_NMEA_Test::agrica_bytes(nmea)) << head << " terms=" << terms;
#endif
        }
    }
}

TEST(AP_GPS_NMEA, long_rmc_keeps_position)
{
    const std::string rmc = "GPRMC,123519,A,4807.038,N,01131.000,E,022.4,084.4,230394,003.1,W";

    AP_GPS::GPS_State state {};
    std::unique_ptr<AP_GPS_NMEA> nmea_ptr {AP_GPS_NMEA_Test::make(state)};
    AP_GPS_NMEA &nmea = *nmea_ptr;
    AP_GPS_NMEA_Test::feed(nmea, rmc);
    const int32_t lat = state.location.lat;
    const int32_t lng = state.location.lng;
    EXPECT_NE(0, lat);

    // pad with empty terms up to the RMC terms that alias onto GGA
    // latitude, N/S and longitude (GGA terms 2..4)
    std::string body = rmc;
    for (uint16_t i = 12; i < AP_GPS_NMEA_Test::rmc_term_aliasing_gga(2); i++) {
        body += ",";
    }
    body += ",1234.000,S,05000.000";
    AP_GPS_NMEA_Test::feed(nmea, body);
    EXPECT_EQ(lat, state.location.lat);
    EXPECT_EQ(lng, state.location.lng);
}

TEST(AP_GPS_NMEA, term_number_does_not_wrap)
{
    AP_GPS::GPS_State state {};
    std::unique_ptr<AP_GPS_NMEA> nmea_ptr {AP_GPS_NMEA_Test::make(state)};
    AP_GPS_NMEA &nmea = *nmea_ptr;

    // 65536 terms would wrap a uint16_t term number back to 0 and
    // re-detect the sentence type from the next term
    std::string body = "GPRMC";
    body.append(65536, ',');
    body += KSXT_21_FIELDS;
    AP_GPS_NMEA_Test::feed(nmea, body, false);
    EXPECT_TRUE(AP_GPS_NMEA_Test::is_rmc(nmea));
}

TEST(GPSClock, RateAndHoldover)
{
    for (int32_t error : {-6631, 0, 2500, 12000}) {
        AP_GPS_Clock observer {};
        int32_t ppm = 0;
        uint32_t raw = UINT32_MAX - 10000000;
        for (uint32_t i = 0; i < 500; i++) {
            // Periodic queueing delay, and a raw counter wrap during acquisition.
            const uint32_t arrival = raw + (i % 5 == 0 ? 8000 : 0);
            observer.update(100000 + i*200, arrival, ppm);
            raw += 200000 + error/5;
        }
        EXPECT_NEAR(ppm, error > 10000 ? 0 : error, 5);
        const int32_t held = ppm;
        EXPECT_FALSE(observer.update(300000, raw + 100000000, ppm));
        EXPECT_FALSE(observer.update(300000, raw + 100000001, ppm));
        EXPECT_FALSE(observer.update(0, raw + 100200000, ppm));
        EXPECT_EQ(ppm, held);
    }
}

#if AP_GPS_DRONECAN_ENABLED && AP_CLOCK_DRIFT_CORRECTION_ENABLED
TEST(GPSClock, Fix2PublicationDelay)
{
    AP_GPS_Fix2Timing timing {};
    AP_GPS_Clock observer {};
    int32_t ppm = 0;
    for (uint32_t i = 0; i <= 600; i++) {
        // A 5 Hz receiver on a board running 400 ppm slow. Whole-second
        // publication delays would reset the observer twice per second.
        const uint64_t gnss_us = 1700000000000000ULL + i*200000;
        const uint32_t delay_us = i % 5 == 0 ? 65000 : 8000;
        const uint64_t arrival_us = 1000000 + i*199920 + delay_us;
        const uint64_t sample_us = timing.sample_us(arrival_us, gnss_us + delay_us, gnss_us);
        observer.update(i*200, sample_us, ppm);
    }
    EXPECT_TRUE(observer.stable_estimate(ppm));
    EXPECT_EQ(ppm, -400);
}

TEST(GPSClock, Fix2TimestampValidity)
{
    AP_GPS_Fix2Timing timing {};
    EXPECT_EQ(timing.sample_us(1000, 0, 100000), 0U);
    EXPECT_EQ(timing.sample_us(5000, 110000, 100000), 0U);
    EXPECT_EQ(timing.sample_us(200000, 200000, 100000), 100000U);
    EXPECT_EQ(timing.sample_us(200000, 200001, 100000), 0U);
    EXPECT_EQ(timing.sample_us(200000, 100000, 100000), 0U);
    EXPECT_EQ(timing.sample_us(200000, 99999, 100000), 0U);

    // A node without a synchronised publication timestamp uses CAN arrival.
    AP_GPS_Fix2Timing unsynced {};
    for (uint32_t i = 1; i < 5; i++) {
        EXPECT_EQ(unsynced.sample_us(i*200000, 0, i*200000), 0U);
    }
    EXPECT_EQ(unsynced.sample_us(1000000, 0, 1000000), 1000000U);
    EXPECT_EQ(unsynced.sample_us(1200000, 1210000, 1200000), 1200000U);
}
#endif

TEST(GPSClock, DelayAfterAcquisition)
{
    for (int32_t error : {-8000, 8000}) {
        AP_GPS_Clock observer {};
        int32_t ppm = 0;
        for (uint32_t i = 0; i < 900; i++) {
            // After lock, introduce variable delay smaller than the drift
            // per sample at both ends of each window.
            const uint32_t delay = i < 250 || i % 25 == 12 ? 0 : (i / 25) * 40;
            observer.update(i*200, i*(200000 + error/5) + delay, ppm);
            if (i >= 250) {
                EXPECT_EQ(ppm, error);
                EXPECT_EQ(observer.raw_age_us(100000), uint32_t(100000 + error/10));
            }
        }
    }
}

TEST(GPSClock, PersistenceRequiresFreshFit)
{
    AP_GPS_Clock observer {};
    observer.init(-2500);
    EXPECT_EQ(observer.raw_age_us(100000), 99750U);
    int32_t ppm = 0;
    for (uint32_t i = 0; i < 600; i++) {
        observer.update(i*200, i*200500, ppm);
        EXPECT_FALSE(observer.stable_estimate(ppm));
    }
    // The rate has already settled. A full fit is useful even without a change.
    EXPECT_EQ(ppm, 2500);
    EXPECT_FALSE(observer.update(120000, 120300000, ppm));
    EXPECT_TRUE(observer.stable_estimate(ppm));
    EXPECT_EQ(ppm, 2500);
    EXPECT_FALSE(observer.update(120000, 120300000, ppm));
    EXPECT_FALSE(observer.stable_estimate(ppm));
    EXPECT_FALSE(observer.update(125000, 125312500, ppm));
    EXPECT_FALSE(observer.stable_estimate(ppm));
}

AP_GTEST_MAIN()
