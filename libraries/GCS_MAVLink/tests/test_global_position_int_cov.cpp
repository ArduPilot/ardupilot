#include <AP_gtest.h>

#include <AP_NavEKF3/AP_NavEKF3_PosVelCovariance.h>
#include <GCS_MAVLink/GlobalPositionIntCov.h>

TEST(GlobalPositionIntCov, StateOrderAndAltitudeSign)
{
    float P[24][24];
    for (uint8_t i = 0; i < 24; i++) {
        for (uint8_t j = 0; j < 24; j++) {
            P[i][j] = i * 100 + j;
        }
    }

    float cov[36] {};
    EKF3::copy_pos_vel_covariance(P, cov);
    GlobalPositionIntCov::use_altitude_up(cov);

    const float expected[] = {
        707,  708, -709,  704,  705,  706,
        807,  808, -809,  804,  805,  806,
       -907, -908,  909, -904, -905, -906,
        407,  408, -409,  404,  405,  406,
        507,  508, -509,  504,  505,  506,
        607,  608, -609,  604,  605,  606,
    };
    for (uint8_t i = 0; i < 36; i++) {
        EXPECT_FLOAT_EQ(cov[i], expected[i]) << "covariance index " << unsigned(i);
    }
}

TEST(GlobalPositionIntCov, GPSPositionAccuracy)
{
    float cov[36];
    for (uint8_t i = 0; i < 36; i++) {
        cov[i] = i + 1;
    }

    GlobalPositionIntCov::use_gps_position_accuracy(cov, 2, 3);

    const float expected[] = {
        2, 0, 0,  0,  0,  0,
        0, 2, 0,  0,  0,  0,
        0, 0, 9,  0,  0,  0,
        0, 0, 0, 22, 23, 24,
        0, 0, 0, 28, 29, 30,
        0, 0, 0, 34, 35, 36,
    };
    for (uint8_t i = 0; i < 36; i++) {
        EXPECT_FLOAT_EQ(cov[i], expected[i]) << "covariance index " << unsigned(i);
    }
}

AP_GTEST_MAIN()
