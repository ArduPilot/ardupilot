#include <AP_gtest.h>

#include <cstring>
#include <memory>
#include <vector>

// reach private members to set vehicle state without running a vehicle
#define private public
#define protected public
#include <AP_AHRS/AP_AHRS.h>
#include <AP_Baro/AP_Baro.h>
#include <AP_GPS/AP_GPS.h>
#include <AP_Frsky_Telem/AP_Frsky_SPort.h>
#include <AP_Frsky_Telem/AP_Frsky_D.h>
#undef private
#undef protected

#include <AP_BattMonitor/AP_BattMonitor.h>
#include <AP_Mission/AP_Mission.h>
#include <GCS_MAVLink/GCS_Dummy.h>

const AP_HAL::HAL& hal = AP_HAL::get_HAL();

static AP_AHRS ahrs{AP_AHRS::FLAG_ALWAYS_USE_EKF};
static AP_Baro baro;
static AP_GPS gps;
static AP_BattMonitor battery{0, nullptr, nullptr};
static GCS_Dummy _gcs;

#if AP_MISSION_ENABLED
class DummyMissionHolder {
public:
    bool start_command(const AP_Mission::Mission_Command& cmd) { return false; }
    bool verify_command(const AP_Mission::Mission_Command& cmd) { return false; }
    void exit_mission() {}
    AP_Mission mission{
        FUNCTOR_BIND_MEMBER(&DummyMissionHolder::start_command, bool, const AP_Mission::Mission_Command &),
        FUNCTOR_BIND_MEMBER(&DummyMissionHolder::verify_command, bool, const AP_Mission::Mission_Command &),
        FUNCTOR_BIND_MEMBER(&DummyMissionHolder::exit_mission, void)};
};
static DummyMissionHolder mission_holder;
#endif

class CaptureUart final : public AP_HAL::UARTDriver {
public:
    std::vector<uint8_t> tx, rx;
    bool is_initialized() override { return true; }
    bool tx_pending() override { return false; }
    uint32_t txspace() override { return 1024; }
    void _begin(uint32_t, uint16_t, uint16_t) override {}
    size_t _write(const uint8_t *b, size_t n) override { tx.insert(tx.end(), b, b+n); return n; }
    ssize_t _read(uint8_t *b, uint16_t n) override {
        uint16_t i = 0;
        for (; i<n && !rx.empty(); i++) { b[i] = rx.front(); rx.erase(rx.begin()); }
        return i;
    }
    void _end() override {}
    void _flush() override {}
    uint32_t _available() override { return rx.size(); }
    bool _discard_input() override { rx.clear(); return true; }
};

// set the altitude while home is not set: height above home is then the baro altitude
static void set_altitude_amsl(float alt_m)
{
    ahrs.state.location = Location{525000000, 48000000, int32_t(lroundf(alt_m*100)), Location::AltFrame::ABSOLUTE};
    ahrs.state.location_ok = true;
    baro.sensors[0].altitude = alt_m;
}

// home is 584m above sea level and the vehicle is height_m above home
static void set_height_above_home(float height_m)
{
    const Location home{-353632610, 1491652300, 58400, Location::AltFrame::ABSOLUTE};
    Location loc = home;
    loc.alt += lroundf(height_m * 100);

    ahrs._home = home;
    ahrs._home_is_set = true;
    ahrs.state.location = loc;
    ahrs.state.location_ok = true;

    // no EKF origin in this test, so the AHRS takes height from the GPS
    ahrs._gps_use.set(GPSUse::EnableWithHeight);
    gps.state[0].status = AP_GPS_FixType::FIX_3D;
    gps.state[0].location = loc;
}

// poll the SPort vario sensor and decode the ALT frame (signed cm)
static int32_t sport_alt_cm()
{
    // UARTDriver relies on zeroed memory, as ArduPilot's operator new provides
    static CaptureUart &uart = *new CaptureUart;
    static AP_Frsky_SPort &sport = *new AP_Frsky_SPort{&uart};
    uart.tx.clear();
    sport._SPort.vario_refresh = true;
    sport._SPort.vario_call = 0;        // next vario poll returns ALT
    EXPECT_TRUE(uart.tx.empty());
    sport.send();                       // no input: recalculates altitude
    uart.rx = {0x7E, 0x00};             // poll the vario sensor
    sport.send();
    std::vector<uint8_t> frame;
    for (size_t i=0; i<uart.tx.size(); i++) {
        uint8_t c = uart.tx[i];
        if (c == 0x7D) {
            c = uart.tx[++i] ^ 0x20;
        }
        frame.push_back(c);
    }
    EXPECT_EQ(frame.size(), 8U);
    int32_t value = 0;
    memcpy(&value, &frame.at(3), 4);
    return value;
}

// last value sent with a FrSky D hub data ID, as the signed 16 bits on the wire
static int16_t d_value(const std::vector<uint8_t> &tx, uint8_t id)
{
    int16_t ret = INT16_MIN;
    for (size_t i=0; i+1<tx.size(); i++) {
        if (tx[i] != 0x5E || tx[i+1] != id) {
            continue;
        }
        uint8_t v[2];
        size_t j = i+2;
        for (uint8_t k=0; k<2; k++, j++) {
            v[k] = tx[j];
            if (v[k] == 0x5D) {
                v[k] = tx[++j] ^ 0x60;
            }
        }
        ret = int16_t(v[0] | (v[1]<<8));
    }
    return ret;
}

TEST(AP_Frsky_Telem, sport_altitude_keeps_sign)
{
    set_altitude_amsl(12.34f);
    EXPECT_NEAR(sport_alt_cm(), 1234, 1);
    set_altitude_amsl(-0.50f);
    EXPECT_NEAR(sport_alt_cm(), -50, 1);
    set_altitude_amsl(-12.34f);
    EXPECT_NEAR(sport_alt_cm(), -1234, 1);
    set_altitude_amsl(-150.0f);
    EXPECT_NEAR(sport_alt_cm(), -15000, 1);
}

TEST(AP_Frsky_Telem, d_altitude_keeps_sign)
{
    set_altitude_amsl(-42.25f);
    gps.state[0].status = AP_GPS_FixType::FIX_3D;

    std::unique_ptr<CaptureUart> uart(new CaptureUart);
    std::unique_ptr<AP_Frsky_D> frsky_d(new AP_Frsky_D{uart.get()});
    hal.scheduler->delay(1100);
    frsky_d->send();

    // whole metres are signed, the fraction is a magnitude
    EXPECT_EQ(d_value(uart->tx, 0x10), -42);     // nav alt BP
    EXPECT_NEAR(d_value(uart->tx, 0x21), 25, 1); // nav alt AP
    EXPECT_EQ(d_value(uart->tx, 0x01), -42);     // GPS alt BP
    EXPECT_NEAR(d_value(uart->tx, 0x09), 25, 1); // GPS alt AP
}

// sets home, so keep this after the tests that need home unset
TEST(AP_Frsky_Telem, sport_altitude_is_above_home)
{
    for (const float height_m : {0.0f, 50.0f, 120.0f, -20.0f}) {
        set_height_above_home(height_m);
        EXPECT_NEAR(sport_alt_cm(), height_m * 100, 1) << "height " << height_m;
    }
}

AP_GTEST_MAIN()
