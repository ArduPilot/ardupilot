#pragma once

#include <cmath>
#include <limits>
#include <stdint.h>
#include <type_traits>

#include <AP_Common/AP_Common.h>
#include <AP_Param/AP_Param.h>

#include "definitions.h"
#include "crc.h"
#include "matrix3.h"
#include "polygon.h"
#include "quaternion.h"
#include "rotations.h"
#include "vector2.h"
#include "vector3.h"
#include "spline5.h"
#include "location.h"
#include "control.h"

static const float NaNf = nanf("0x4152");

#if HAL_WITH_EKF_DOUBLE
typedef Vector2<double> Vector2F;
typedef Vector3<double> Vector3F;
typedef Matrix3<double> Matrix3F;
typedef QuaternionD QuaternionF;
#else
typedef Vector2<float> Vector2F;
typedef Vector3<float> Vector3F;
typedef Matrix3<float> Matrix3F;
typedef Quaternion QuaternionF;
#endif

// define AP_Param type AP_Vector3f
AP_PARAMDEFV(Vector3f, Vector3f, AP_PARAM_VECTOR3F);

/*
 * Check whether two floats are equal
 */
template <typename Arithmetic1, typename Arithmetic2>
typename std::enable_if<std::is_integral<typename std::common_type<Arithmetic1, Arithmetic2>::type>::value ,bool>::type
is_equal(const Arithmetic1 v_1, const Arithmetic2 v_2);

template <typename Arithmetic1, typename Arithmetic2>
typename std::enable_if<std::is_floating_point<typename std::common_type<Arithmetic1, Arithmetic2>::type>::value, bool>::type
is_equal(const Arithmetic1 v_1, const Arithmetic2 v_2);

/* 
 * @brief: Check whether a float is zero
 */
template <typename T>
inline bool is_zero(const T fVal1) {
    static_assert(std::is_floating_point<T>::value || std::is_base_of<T,AP_Float>::value,
                  "Template parameter not of type float");
    return is_zero(static_cast<float>(fVal1));
}

/* 
 * @brief: Check whether a float is greater than zero
 */
template <typename T>
inline bool is_positive(const T fVal1) {
    static_assert(std::is_floating_point<T>::value || std::is_base_of<T,AP_Float>::value,
                  "Template parameter not of type float");
    return (static_cast<float>(fVal1) >= FLT_EPSILON);
}


/* 
 * @brief: Check whether a float is less than zero
 */
template <typename T>
inline bool is_negative(const T fVal1) {
    static_assert(std::is_floating_point<T>::value || std::is_base_of<T,AP_Float>::value,
                  "Template parameter not of type float");
    return (static_cast<float>(fVal1) <= (-1.0 * FLT_EPSILON));
}

/*
 * @brief: Check whether a double is greater than zero
 */
inline bool is_positive(const double fVal1) {
    return (fVal1 >= static_cast<double>(FLT_EPSILON));
}

/*
 * @brief: Check whether a double is less than zero
 */
inline bool is_negative(const double fVal1) {
    return (fVal1 <= static_cast<double>((-1.0 * FLT_EPSILON)));
}

/*
 * A variant of asin() that checks the input ranges and ensures a valid angle
 * as output. If nan is given as input then zero is returned.
 */
template <typename T>
float safe_asin(const T v);

/*
 * A variant of sqrt() that checks the input ranges and ensures a valid value
 * as output. If a negative number is given then 0 is returned.  The reasoning
 * is that a negative number for sqrt() in our code is usually caused by small
 * numerical rounding errors, so the real input should have been zero
 */
template <typename T>
float safe_sqrt(const T v);

// use ArduPilot's own sincosf_fast(), in place of sinf() and cosf()
#ifndef AP_MATH_SINCOSF_FAST_ENABLED
#define AP_MATH_SINCOSF_FAST_ENABLED 0
#endif

// sine and cosine of an angle in radians, with sincosf()'s arguments; fast from -pi to pi when enabled
#if AP_MATH_SINCOSF_FAST_ENABLED
void sincosf_fast(float angle_rad, float *sin_out, float *cos_out);
#else
static inline void sincosf_fast(float angle_rad, float *sin_out, float *cos_out)
{
    *sin_out = sinf(angle_rad);
    *cos_out = cosf(angle_rad);
}
#endif

// matrix multiplication of two NxN matrices
template <typename T>
void mat_mul(const T *A, const T *B, T *C, uint16_t n);

// matrix inverse
template <typename T>
bool mat_inverse(const T *x, T *y, uint16_t dim) WARN_IF_UNUSED;

// matrix identity
template <typename T>
void mat_identity(T *x, uint16_t dim);

/*
 * Constrain an angle to be within the range: -180 to 180 degrees. The second
 * parameter changes the units. Default: 1 == degrees, 10 == dezi,
 * 100 == centi.
 */
template <typename T>
T wrap_180(const T angle);

/*
 * Wrap an angle in centi-degrees. See wrap_180().
 */
template <typename T>
T wrap_180_cd(const T angle);

/*
 * Constrain an euler angle to be within the range: 0 to 360 degrees. The
 * second parameter changes the units. Default: 1 == degrees, 10 == dezi,
 * 100 == centi.
 */
float wrap_360(const float angle);
#if AP_MATH_ALLOW_DOUBLE_FUNCTIONS
double wrap_360(const double angle);
#endif
int wrap_360(const int angle);

int wrap_360_cd(const int angle);
long wrap_360_cd(const long angle);
float wrap_360_cd(const float angle);
#if AP_MATH_ALLOW_DOUBLE_FUNCTIONS
double wrap_360_cd(const double angle);
#endif


/*
  wrap an angle in radians to 0..2PI
 */
float wrap_2PI(const float radian);
double wrap_2PI(const double radian);

/*
  wrap an angle in radians to -PI ~ PI (equivalent to +- 180 degrees)
 */
template <typename T>
T wrap_PI(const T radian);

/*
 * Constrain a value to be within the range: low and high
 */
template <typename T>
T constrain_value(const T amt, const T low, const T high);

template <typename T>
T constrain_value_line(const T amt, const T low, const T high, uint32_t line);

// Helper trait to check if T is either the exact type or its AP_Param wrapper
template <typename T, typename Exact, typename APParam>
struct is_valid_constrain_type {
    static constexpr bool value =
        std::is_same<typename std::decay<T>::type, Exact>::value ||
        std::is_same<typename std::decay<T>::type, APParam>::value;
};

// Specialization for types without AP_Param equivalents
template <typename T, typename Exact>
struct is_exact_type {
    static constexpr bool value = std::is_same<typename std::decay<T>::type, Exact>::value;
};

// Trait for ftype: allows float, double, or AP_Float since ftype can be either float or double
template <typename T>
struct is_valid_ftype {
    static constexpr bool value =
        std::is_same<typename std::decay<T>::type, float>::value ||
        std::is_same<typename std::decay<T>::type, double>::value ||
        std::is_same<typename std::decay<T>::type, AP_Float>::value;
};

// the clang static analyser (scan-build) ignores gcc's
// -fsingle-precision-constant, so there an expression such as x * 0.5 is
// a double; constrain_float accepts a double only in that case
#ifdef __clang_analyzer__
static constexpr bool constrain_float_accepts_double = true;
#else
static constexpr bool constrain_float_accepts_double = false;
#endif

// Type-safe constrain functions - only the first argument (value) must match the type
template <typename T, typename U, typename V>
inline float constrain_float_impl(T amt, U low, V high, uint32_t line) {
    static_assert(is_valid_constrain_type<T, float, AP_Float>::value ||
                  (constrain_float_accepts_double && std::is_same<typename std::decay<T>::type, double>::value),
                  "constrain_float: first argument must be float or AP_Float");
    return constrain_value_line(float(amt), float(low), float(high), line);
}

#define constrain_float(amt, low, high) constrain_float_impl(amt, low, high, uint32_t(__AP_LINE__))

template <typename T, typename U, typename V>
inline ftype constrain_ftype_impl(T amt, U low, V high, uint32_t line) {
    static_assert(is_valid_ftype<T>::value, "constrain_ftype: first argument must be float, double, or AP_Float");
    return constrain_value_line(ftype(amt), ftype(low), ftype(high), line);
}

#define constrain_ftype(amt, low, high) constrain_ftype_impl(amt, low, high, uint32_t(__AP_LINE__))

template <typename T>
inline int8_t constrain_int8(T amt, const int8_t low, const int8_t high) {
    static_assert(is_valid_constrain_type<T, int8_t, AP_Int8>::value, "constrain_int8: first argument must be int8_t or AP_Int8");
    return constrain_value(int8_t(amt), low, high);
}

template <typename T>
inline uint8_t constrain_uint8(T amt, const uint8_t low, const uint8_t high) {
    static_assert(is_exact_type<T, uint8_t>::value, "constrain_uint8: first argument must be uint8_t");
    return constrain_value(uint8_t(amt), low, high);
}

template <typename T>
inline int16_t constrain_int16(T amt, const int16_t low, const int16_t high) {
    static_assert(is_valid_constrain_type<T, int16_t, AP_Int16>::value, "constrain_int16: first argument must be int16_t or AP_Int16");
    return constrain_value(int16_t(amt), low, high);
}

template <typename T>
inline uint16_t constrain_uint16(T amt, const uint16_t low, const uint16_t high) {
    static_assert(is_exact_type<T, uint16_t>::value, "constrain_uint16: first argument must be uint16_t");
    return constrain_value(uint16_t(amt), low, high);
}

template <typename T>
inline int32_t constrain_int32(T amt, const int32_t low, const int32_t high) {
    static_assert(is_valid_constrain_type<T, int32_t, AP_Int32>::value, "constrain_int32: first argument must be int32_t or AP_Int32");
    return constrain_value(int32_t(amt), low, high);
}

template <typename T>
inline uint32_t constrain_uint32(T amt, const uint32_t low, const uint32_t high) {
    static_assert(is_exact_type<T, uint32_t>::value, "constrain_uint32: first argument must be uint32_t");
    return constrain_value(uint32_t(amt), low, high);
}

template <typename T>
inline int64_t constrain_int64(T amt, const int64_t low, const int64_t high) {
    static_assert(is_exact_type<T, int64_t>::value, "constrain_int64: first argument must be int64_t");
    return constrain_value(int64_t(amt), low, high);
}

template <typename T>
inline uint64_t constrain_uint64(T amt, const uint64_t low, const uint64_t high) {
    static_assert(is_exact_type<T, uint64_t>::value, "constrain_uint64: first argument must be uint64_t");
    return constrain_value(uint64_t(amt), low, high);
}

template <typename T>
inline double constrain_double(T amt, const double low, const double high) {
    static_assert(is_exact_type<T, double>::value, "constrain_double: first argument must be double");
    return constrain_value(double(amt), low, high);
}

// degrees -> radians
static inline constexpr double radians(double deg)
{
    return deg * DEG_TO_RAD;
}

static inline constexpr float radians(float deg)
{
    return deg * DEG_TO_RAD;
}

static inline constexpr float radians(int deg)
{
    return deg * DEG_TO_RAD;
}

// centidegrees -> radians
static inline constexpr float cd_to_rad(float cdeg)
{
    return cdeg * CDEG_TO_RAD;
}

// radians -> centidegrees
static inline constexpr float rad_to_cd(float rad)
{
    return rad * RAD_TO_CDEG;
}

// radians -> degrees
static inline constexpr float degrees(float rad)
{
    return rad * RAD_TO_DEG;
}

template<typename T>
ftype sq(const T val)
{
    ftype v = static_cast<ftype>(val);
    return v*v;
}
static inline constexpr float sq(const float val)
{
    return val*val;
}

/*
 * Variadic template for calculating the square norm of a vector of any
 * dimension.
 */
template<typename T, typename... Params>
ftype sq(const T first, const Params... parameters)
{
    return sq(first) + sq(parameters...);
}

/*
 * Variadic template for calculating the norm (pythagoras) of a vector of any
 * dimension.
 */
template<typename T, typename U, typename... Params>
ftype norm(const T first, const U second, const Params... parameters)
{
    return sqrtF(sq(first, second, parameters...));
}

inline float norm(const float first, const float second) {
    return sqrtf(sq(first) + sq(second));
}
inline float norm(const float first, const float second, const float third) {
    return sqrtf(sq(first) + sq(second) + sq(third));
}

#undef MIN
template<typename A, typename B>
static inline auto MIN(const A &one, const B &two) -> decltype(one < two ? one : two)
{
    return one < two ? one : two;
}

#undef MAX
template<typename A, typename B>
static inline auto MAX(const A &one, const B &two) -> decltype(one > two ? one : two)
{
    return one > two ? one : two;
}

/*
  time and frequency conversions on uint32_t
  - the *_to_hz and hz_to_* helpers divide by their argument: it must not be 0
  - usec_to_nsec() wraps for usec >= 4294968 (about 4.29 seconds)
 */
inline constexpr uint32_t hz_to_nsec(uint32_t freq)
{
    return AP_NSEC_PER_SEC / freq;
}

inline constexpr uint32_t nsec_to_hz(uint32_t nsec)
{
    return AP_NSEC_PER_SEC / nsec;
}

inline constexpr uint32_t usec_to_nsec(uint32_t usec)
{
    return usec * AP_NSEC_PER_USEC;
}

inline constexpr uint32_t nsec_to_usec(uint32_t nsec)
{
    return nsec / AP_NSEC_PER_USEC;
}

inline constexpr uint32_t hz_to_usec(uint32_t freq)
{
    return AP_USEC_PER_SEC / freq;
}

inline constexpr uint32_t usec_to_hz(uint32_t usec)
{
    return AP_USEC_PER_SEC / usec;
}

/*
  linear interpolation based on a variable in a range
  return value will be in the range [output_low,output_high]

  Either polarity is supported, so input_low can be higher than input_high

  Read this as, "Take the value 'input_value' as a value between
  'input_low' and 'input_high'.  Return a value between 'output_low'
  and 'output_high' proportonal to the position of 'input_value'
  between 'input_low' and 'input_high'"
 */
float linear_interpolate(float output_low, float output_high,
                         float input_value,
                         float input_low, float input_high);

/* cubic "expo" curve generator 
 * alpha range: [0,1] min to max expo
 * input range: [-1,1]
 */
float expo_curve(float alpha, float input);

/* throttle curve generator
 * thr_mid: output at mid stick
 * alpha: expo coefficient
 * thr_in: [0-1]
 */
float throttle_curve(float thr_mid, float alpha, float thr_in);

/* simple 16 bit random number generator */
uint16_t get_random16(void);

// generate a random float between -1 and 1, for use in SITL
float rand_float(void);

// generate a random Vector3f with each value between -1.0 and 1.0
Vector3f rand_vec3f(void);

// return true if two rotations are equal
bool rotation_equal(enum Rotation r1, enum Rotation r2) WARN_IF_UNUSED;

/*
 * return a velocity correction (in m/s in NED) for a sensor's position given it's position offsets
 * this correction should be added to the sensor NED measurement
 * sensor_offset_bf is in meters in body frame (Foward, Right, Down)
 * rot_ef_to_bf is a rotation matrix to rotate from earth-frame (NED) to body frame
 * angular_rate is rad/sec
 */
Vector3F get_vel_correction_for_sensor_offset(const Vector3F &sensor_offset_bf, const Matrix3F &rot_ef_to_bf, const Vector3F &angular_rate);

/*
  calculate a low pass filter alpha value
 */
float calc_lowpass_alpha_dt(float dt, float cutoff_freq);

#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
// fill an array of float with NaN, used to invalidate memory in SITL
void fill_nanf(float *f, uint16_t count);
void fill_nanf(double *f, uint16_t count);
#endif

// from https://embeddedartistry.com/blog/2018/07/12/simple-fixed-point-conversion-in-c/
// Convert to/from 16-bit fixed-point and float
float fixed2float(const uint16_t input, const uint8_t fractional_bits = 8);
uint16_t float2fixed(const float input, const uint8_t fractional_bits = 8);

/*
  calculate turn rate in deg/sec given a bank angle and airspeed for a
  fixed wing aircraft
 */
float fixedwing_turn_rate(float bank_angle_deg, float airspeed);

// convert degrees fahrenheit to Kelvin
float degF_to_Kelvin(float temp_f);

/*
  constraining conversion functions to prevent undefined behaviour
 */
int16_t float_to_int16(const float v);
uint16_t float_to_uint16(const float v);
int32_t float_to_int32(const float v);
uint32_t float_to_uint32(const float v);
uint32_t double_to_uint32(const double v);
int32_t double_to_int32(const double v);

/*
  Convert from float to int32_t without breaking Wstrict-aliasing due to type punning
*/
int32_t float_to_int32_le(const float& value) WARN_IF_UNUSED;

/*
  Convert from uint32_t to float without breaking Wstrict-aliasing due to type punning
*/
float int32_to_float_le(const uint32_t& value) WARN_IF_UNUSED;

/*
  Convert from uint64_t to double without breaking Wstrict-aliasing due to type punning
*/
double uint64_to_double_le(const uint64_t& value) WARN_IF_UNUSED;

/*
  get a twos-complement value from the first 'length' bits of a uint32_t
  With thanks to betaflight
 */
int32_t get_twos_complement(uint32_t raw, uint8_t length) WARN_IF_UNUSED;
