#include <AP_gtest.h>

#include <AP_SerialManager/AP_SerialManager.h>
#include <AP_SmartRTL/AP_SmartRTL.h>
#include <GCS_MAVLink/GCS_Dummy.h>

#include <functional>

const AP_HAL::HAL& hal = AP_HAL::get_HAL();

static AP_SerialManager serial_manager;
static GCS_Dummy _gcs;

// example mode, so that the background cleanup is run from here instead of by the IO thread
static AP_SmartRTL smart_rtl{true};

// the clock is stopped between updates so that the cleanup is not interrupted when it has used up its time
static void advance_clock_ms(uint32_t ms)
{
    static uint64_t now_us = AP_HAL::micros64();
    now_us += ms * 1000ULL;
    hal.scheduler->stop_clock(now_us);
}

// arm, fly along the track for the duration given and then ask for the path home.  The track is a function which
// returns the vehicle's position in meters at the time in seconds since arming
// returns false if SmartRTL deactivated
static bool fly(const std::function<Vector3p(float)> &track, float duration)
{
    advance_clock_ms(1000);
    smart_rtl.init();
    smart_rtl.set_home(true, track(0));

    // the position is saved at 3hz and there are many cleanups between each
    const uint16_t updates = duration * 3;
    for (uint16_t i = 1; i <= updates; i++) {
        advance_clock_ms(333);
        smart_rtl.update(true, track(i / 3.0f));
        for (uint8_t j = 0; j < 100; j++) {
            smart_rtl.run_background_cleanup();
        }
        if (!smart_rtl.is_active()) {
            return false;
        }
    }

    while (!smart_rtl.request_thorough_cleanup()) {
        smart_rtl.run_background_cleanup();
    }

    // the path must always lead from the vehicle to home
    const float accuracy = SMARTRTL_ACCURACY_DEFAULT;
    EXPECT_EQ(smart_rtl.get_point(0), track(0).tofloat());
    EXPECT_LE((smart_rtl.get_point(smart_rtl.get_num_points()-1) - track(updates / 3.0f).tofloat()).length(), accuracy);

    return true;
}

// climb to 10m and then fly a level circle which passes through the top of the climb
static std::function<Vector3p(float)> takeoff_and_circle(float radius, float speed)
{
    return [radius, speed](float t) {
        const float climb_time = 10.0f;
        if (t < climb_time) {
            return Vector3p{radius, 0.0f, -t};
        }
        const float angle = (t - climb_time) * speed / radius;
        return Vector3p{radius * cosf(angle), radius * sinf(angle), -climb_time};
    };
}

// return the furthest that the path home strays from a circle
static float path_distance_from_circle(float radius)
{
    float ret = 0.0f;
    for (uint16_t i = 1; i < smart_rtl.get_num_points(); i++) {
        const Vector3f start = smart_rtl.get_point(i-1);
        const Vector3f end = smart_rtl.get_point(i);
        for (uint8_t j = 0; j <= 10; j++) {
            const Vector3f point = start + (end - start) * (j * 0.1f);
            ret = MAX(ret, fabsf(point.xy().length() - radius));
        }
    }
    return ret;
}

// laps are removed from the path, no matter how many of them are flown
TEST(AP_SmartRTL, circle_does_not_fill_path)
{
    for (const float radius : {5.0f, 10.0f, 20.0f, 50.0f}) {
        for (const float speed : {2.0f, 3.5f, 8.0f}) {
            EXPECT_TRUE(fly(takeoff_and_circle(radius, speed), 3000)) << "radius:" << radius << " speed:" << speed;
        }
    }
}

// the path home stays where the vehicle has been, no matter how many laps are flown
TEST(AP_SmartRTL, circle_does_not_move_path)
{
    for (const float radius : {5.0f, 10.0f}) {
        for (const float speed : {5.0f, 8.0f, 10.0f}) {
            ASSERT_TRUE(fly(takeoff_and_circle(radius, speed), 9000)) << "radius:" << radius << " speed:" << speed;
            EXPECT_LE(path_distance_from_circle(radius), SMARTRTL_ACCURACY_DEFAULT) << "radius:" << radius << " speed:" << speed;
        }
    }
}

// repeated legs of the same line are removed from the path
TEST(AP_SmartRTL, retraced_line)
{
    const float line_length = 100.0f;
    const auto patrol = [line_length](float t) {
        const float distance = fmodf(t * 5, 2 * line_length);
        return Vector3p{MIN(distance, 2 * line_length - distance), 0.0f, 0.0f};
    };

    for (uint16_t duration = 10; duration <= 600; duration += 10) {
        ASSERT_TRUE(fly(patrol, duration)) << "duration:" << duration;
        float path_length = 0.0f;
        for (uint16_t i = 1; i < smart_rtl.get_num_points(); i++) {
            path_length += (smart_rtl.get_point(i) - smart_rtl.get_point(i-1)).length();
        }
        // the path home may include the last turn but none of those before it
        EXPECT_LE(path_length, 2 * line_length) << "duration:" << duration;
    }
}

// a path which never comes back on itself is not cut short
TEST(AP_SmartRTL, no_loops)
{
    // climb steeply enough that each lap is clear of the one below
    const auto spiral = [](float t) {
        return Vector3p{10 * cosf(t * 0.35f), 10 * sinf(t * 0.35f), t * -0.2f};
    };
    ASSERT_TRUE(fly(spiral, 300));
    // about 17 laps, simplified to no less than 6 sides each
    EXPECT_GE(smart_rtl.get_num_points(), 100);
}

AP_GTEST_MAIN()
