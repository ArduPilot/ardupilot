#include <AP_gtest.h>

#include <AP_Math/AP_Math.h>
#include <AP_Math/SplineCurve.h>

const AP_HAL::HAL& hal = AP_HAL::get_HAL();

// the speed at the origin allows for the speed at the destination of the same spline, whatever the object was last used for
TEST(SplineCurve, origin_speed_uses_own_destination_speed)
{
    const Vector3p start{0, -60, -20};
    const Vector3p origin{0, 0, -20};
    const Vector3f fast{0, 60, 0};
    const Vector3f stopped{};

    const auto origin_speed = [&](const Vector3f &last_destination_vel, const Vector3p &destination, const Vector3f &destination_vel) {
        SplineCurve spline{};
        // Copter's default limits, half of the horizontal acceleration is used along the track
        spline.set_speed_accel(10.0f, 2.5f, 1.5f, 2.5f, 1.0f);
        spline.set_origin_and_destination(start, origin, fast, last_destination_vel);
        spline.set_origin_and_destination(origin, destination, fast, destination_vel);
        return spline.get_origin_speed_max();
    };

    for (const Vector3f &last_destination_vel : {fast, stopped}) {
        // 15 m in which to stop
        EXPECT_FLOAT_EQ(origin_speed(last_destination_vel, Vector3p{0, 15, -20}, stopped), sqrtf(2.0f * 1.25f * 15.0f));
        // 20 m that carry straight on at full speed
        EXPECT_FLOAT_EQ(origin_speed(last_destination_vel, Vector3p{0, 20, -20}, fast), 10.0f);
    }
}

AP_GTEST_MAIN()
