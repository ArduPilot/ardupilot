// test ArduPilot's own sincosf_fast(), whichever the board uses
#include <AP_HAL/AP_HAL_Boards.h>
#undef AP_MATH_SINCOSF_FAST_ENABLED
#define AP_MATH_SINCOSF_FAST_ENABLED 1

#include <AP_gtest.h>

#include <AP_Math/AP_Math.h>

#include <fenv.h>
#include <float.h>
#include <string.h>

const AP_HAL::HAL& hal = AP_HAL::get_HAL();

// libm's results, called through pointers so that GCC cannot merge a pair into one sincosf() call
static float (*volatile libm_sinf)(float) = sinf;
static float (*volatile libm_cosf)(float) = cosf;

// largest error of a result against double precision, absolute and in units in the last place (ulp)
struct SinCosError {
    double sin_abs;
    double cos_abs;
    double sin_ulp;
    double cos_ulp;
    // results that were not finite, which MAX() would otherwise drop
    uint32_t non_finite;
};

// the error of the float result against the exact value, in ulp of the exact value rounded to float
static double ulp_error(float result, double exact)
{
    const float rounded = fabsf(float(exact));
    const double ulp = double(nextafterf(rounded, INFINITY)) - double(rounded);
    return fabs(double(result) - exact) / ulp;
}

static void accumulate(float angle_rad, SinCosError &worst)
{
    float sin_a, cos_a;
    sincosf_fast(angle_rad, &sin_a, &cos_a);
    if (!isfinite(sin_a) || !isfinite(cos_a)) {
        worst.non_finite++;
        return;
    }
    const double sin_exact = sin(double(angle_rad));
    const double cos_exact = cos(double(angle_rad));
    worst.sin_abs = MAX(worst.sin_abs, fabs(double(sin_a) - sin_exact));
    worst.cos_abs = MAX(worst.cos_abs, fabs(double(cos_a) - cos_exact));
    worst.sin_ulp = MAX(worst.sin_ulp, ulp_error(sin_a, sin_exact));
    worst.cos_ulp = MAX(worst.cos_ulp, ulp_error(cos_a, cos_exact));
}

static uint32_t float_bits(float f)
{
    uint32_t u;
    memcpy(&u, &f, sizeof(u));
    return u;
}

static float bits_float(uint32_t u)
{
    float f;
    memcpy(&f, &u, sizeof(f));
    return f;
}

// the results for -angle that are not exactly the mirror of those for angle
static uint32_t mirror_mismatches(float angle_rad)
{
    float sin_pos, cos_pos, sin_neg, cos_neg;
    sincosf_fast(angle_rad, &sin_pos, &cos_pos);
    sincosf_fast(-angle_rad, &sin_neg, &cos_neg);
    return (float_bits(sin_neg) != (float_bits(sin_pos) ^ 0x80000000U)) + (float_bits(cos_neg) != float_bits(cos_pos));
}

/*
  every float angle from 1e-4 to pi, against the bounds sincosf_fast()'s
  description gives, and that each negative angle gives exactly the mirror
  of its magnitude's results, so the same bounds hold from -pi to -1e-4
 */
TEST(SinCosFastTest, DocumentedBounds)
{
    SinCosError worst {};
    uint32_t mismatches = 0;
    const float pi_high = bits_float(0x40490fdb);
    for (float angle_rad = 1.0e-4f; angle_rad <= pi_high; angle_rad = nextafterf(angle_rad, INFINITY)) {
        accumulate(angle_rad, worst);
        mismatches += mirror_mismatches(angle_rad);
    }
    EXPECT_EQ(mismatches, 0U);
    EXPECT_EQ(worst.non_finite, 0U);
    EXPECT_LE(worst.sin_abs, 7.0e-8);
    EXPECT_LE(worst.cos_abs, 7.8e-8);
    EXPECT_LE(worst.sin_ulp, 1.4);
    EXPECT_LE(worst.cos_ulp, 1.5);
}

// below 1e-4, one float in 61 from the smallest subnormal float, to the same bounds and mirrored
TEST(SinCosFastTest, SmallAngles)
{
    SinCosError worst {};
    uint32_t mismatches = 0;
    const uint32_t end_bits = float_bits(1.0e-4f);
    for (uint32_t bits = 1; bits < end_bits; bits += 61) {
        accumulate(bits_float(bits), worst);
        mismatches += mirror_mismatches(bits_float(bits));
    }
    EXPECT_EQ(mismatches, 0U);
    EXPECT_EQ(worst.non_finite, 0U);
    EXPECT_LE(worst.sin_abs, 7.0e-8);
    EXPECT_LE(worst.cos_abs, 7.8e-8);
    EXPECT_LE(worst.sin_ulp, 1.4);
    EXPECT_LE(worst.cos_ulp, 1.5);

    float sin_a, cos_a;
    sincosf_fast(0.0f, &sin_a, &cos_a);
    EXPECT_EQ(float_bits(sin_a), float_bits(0.0f));
    EXPECT_EQ(float_bits(cos_a), float_bits(1.0f));
    sincosf_fast(-0.0f, &sin_a, &cos_a);
    EXPECT_EQ(float_bits(sin_a), float_bits(-0.0f));
    EXPECT_EQ(float_bits(cos_a), float_bits(1.0f));
}

/*
  the fast path is taken across -pi to pi: in each of its three ranges of
  either sign some results differ from sinf()'s and cosf()'s, which they
  could not if every angle went to libm
 */
TEST(SinCosFastTest, FastPathTaken)
{
    // the function's two branch points, pi/4 and 3pi/4
    const float quarter_pi_rad = 0.785398163f;
    const float three_quarter_pi_rad = 2.35619449f;
    const float pi_high = bits_float(0x40490fdb);
    uint32_t differ[2][3] {};
    for (float magnitude_rad = 1.0e-4f; magnitude_rad <= pi_high; magnitude_rad += 1.0e-4f) {
        const uint8_t range = magnitude_rad <= quarter_pi_rad ? 0 : (magnitude_rad < three_quarter_pi_rad ? 1 : 2);
        for (uint8_t negative = 0; negative < 2; negative++) {
            const float angle_rad = negative ? -magnitude_rad : magnitude_rad;
            float sin_a, cos_a;
            sincosf_fast(angle_rad, &sin_a, &cos_a);
            if (float_bits(sin_a) != float_bits(libm_sinf(angle_rad)) || float_bits(cos_a) != float_bits(libm_cosf(angle_rad))) {
                differ[negative][range]++;
            }
        }
    }
    for (const auto &sign : differ) {
        for (const uint32_t count : sign) {
            EXPECT_GT(count, 0U);
        }
    }
}

// outside -pi to pi the results are sinf()'s and cosf()'s
TEST(SinCosFastTest, OutsideFastRange)
{
    const float pi_high = bits_float(0x40490fdb);
    const float angles_rad[] {
        nextafterf(pi_high, INFINITY), 4.0f, 100.0f, 1.0e6f, FLT_MAX, INFINITY,
        nextafterf(-pi_high, -INFINITY), -4.0f, -1.0e30f, -FLT_MAX, -INFINITY,
    };
    for (const float angle_rad : angles_rad) {
        float sin_a, cos_a;
        sincosf_fast(angle_rad, &sin_a, &cos_a);
        EXPECT_EQ(float_bits(sin_a), float_bits(libm_sinf(angle_rad))) << "angle " << angle_rad;
        EXPECT_EQ(float_bits(cos_a), float_bits(libm_cosf(angle_rad))) << "angle " << angle_rad;
    }

    // a quiet NaN raises no invalid operation exception, which SITL would trap
    float sin_a, cos_a;
    feclearexcept(FE_INVALID);
    sincosf_fast(NAN, &sin_a, &cos_a);
    EXPECT_EQ(fetestexcept(FE_INVALID), 0);
    EXPECT_TRUE(isnan(sin_a));
    EXPECT_TRUE(isnan(cos_a));
}

AP_GTEST_MAIN()
