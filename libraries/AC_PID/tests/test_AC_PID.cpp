/*
  Tests that AC_PID gives the same result as the AC_PID_Basic and PID classes that it replaced.
  The maths of the removed classes is kept here as the reference.
 */

// some results are checked for being identical
#pragma GCC diagnostic ignored "-Wfloat-equal"

#include <AP_gtest.h>

#include <AP_HAL/AP_HAL.h>
#include <AP_Math/AP_Math.h>
#include <AC_PID/AC_PID.h>
#include <AP_InternalError/AP_InternalError.h>

const AP_HAL::HAL& hal = AP_HAL::get_HAL();

// gains and filter frequencies common to all of the controllers
struct Gains {
    float kp;
    float ki;
    float kd;
    float kff;
    float kimax;
    float filt_T_hz;
    float filt_E_hz;
    float filt_D_hz;
};

// repeatable pseudo random numbers
class Random {
public:
    // random float in the range -1 to 1
    float get()
    {
        state = state * 1664525U + 1013904223U;
        return ((state >> 8) / float(1U << 23)) - 1.0f;
    }
    // true with the given probability
    bool chance(float probability)
    {
        return (get() * 0.5f + 0.5f) < probability;
    }
private:
    uint32_t state = 42;
};

// AC_PID must be allocated on the heap to get zeroed memory
static AC_PID *new_pid(const Gains &g)
{
    AC_PID *pid = NEW_NOTHROW AC_PID(g.kp, g.ki, g.kd, g.kff, g.kimax, g.filt_T_hz, g.filt_E_hz, g.filt_D_hz);
    EXPECT_NE(pid, nullptr);
    return pid;
}

/*
  the removed AC_PID_Basic class
 */
class AC_PID_Basic_Reference {
public:
    AC_PID_Basic_Reference(const Gains &g) :
        _kp(g.kp), _ki(g.ki), _kd(g.kd), _kff(g.kff), _kimax(g.kimax), _filt_E_hz(g.filt_E_hz), _filt_D_hz(g.filt_D_hz) {}

    float update_all(float target, float measurement, float dt, bool limit)
    {
        return update_all(target, measurement, dt, (limit && is_negative(_integrator)), (limit && is_positive(_integrator)));
    }

    float update_all(float target, float measurement, float dt, bool limit_neg, bool limit_pos)
    {
        _target = target;

        if (_reset_filter) {
            _reset_filter = false;
            _error = _target - measurement;
            _derivative = 0.0f;
        } else {
            float error_last = _error;
            _error += calc_lowpass_alpha_dt(dt, _filt_E_hz) * ((_target - measurement) - _error);

            if (is_positive(dt)) {
                float derivative = (_error - error_last) / dt;
                _derivative += calc_lowpass_alpha_dt(dt, _filt_D_hz) * (derivative - _derivative);
            }
        }

        update_i(dt, limit_neg, limit_pos);

        const float P_out = _error * _kp;
        const float D_out = _derivative * _kd;

        return P_out + _integrator + D_out + _target * _kff;
    }

    void update_i(float dt, bool limit_neg, bool limit_pos)
    {
        if (!is_zero(_ki)) {
            if (!((limit_neg && is_negative(_error)) || (limit_pos && is_positive(_error)))) {
                _integrator += ((float)_error * _ki) * dt;
                _integrator = constrain_float(_integrator, -_kimax, _kimax);
            }
        } else {
            _integrator = 0.0f;
        }
    }

    float get_p() const { return _error * _kp; }
    float get_i() const { return _integrator; }
    float get_d() const { return _derivative * _kd; }
    float get_ff() const { return _target * _kff; }
    float get_error() const { return _error; }
    void reset_filter() { _reset_filter = true; }
    void set_integrator(float i) { _integrator = constrain_float(i, -_kimax, _kimax); }

    float _kp;
    float _ki;
    float _kd;
    float _kff;
    float _kimax;
    float _filt_E_hz;
    float _filt_D_hz;

private:
    float _target = 0;
    float _error = 0;
    float _derivative = 0;
    float _integrator = 0;
    bool _reset_filter = true;
};

/*
  the removed PID class
 */
class PID_Reference {
public:
    PID_Reference(float kp, float ki, float kd, int16_t imax) :
        _kp(kp), _ki(ki), _kd(kd), _imax(imax) {}

    float get_pid(float error, float scaler = 1.0)
    {
        uint32_t tnow = AP_HAL::millis();
        uint32_t dt = tnow - _last_t;
        float output            = 0;
        float delta_time;

        if (_last_t == 0 || dt > 1000) {
            dt = 0;
            reset_I();
        }
        _last_t = tnow;
        last_dt_ms = dt;

        delta_time = (float)dt * 0.001f;

        P = error * _kp;
        output += P;

        if ((fabsf(_kd) > 0) && (dt > 0)) {
            float derivative;

            if (isnan(_last_derivative)) {
                derivative = 0;
                _last_derivative = 0;
            } else {
                derivative = (error - _last_error) / delta_time;
            }

            float RC = 1/(2*M_PI*_fCut);
            derivative = _last_derivative +
                         ((delta_time / (RC + delta_time)) *
                          (derivative - _last_derivative));

            _last_error             = error;
            _last_derivative    = derivative;

            D = _kd * derivative;
            output                          += D;
        }

        output *= scaler;
        D *= scaler;
        P *= scaler;

        if ((fabsf(_ki) > 0) && (dt > 0)) {
            _integrator             += (error * _ki) * scaler * delta_time;
            if (_integrator < -_imax) {
                _integrator = -_imax;
            } else if (_integrator > _imax) {
                _integrator = _imax;
            }
            I = _integrator;
            output                          += _integrator;
        }

        return output;
    }

    void reset_I()
    {
        _integrator = 0;
        _last_derivative = NAN;
        I = 0;
    }

    void reset()
    {
        P = 0;
        I = 0;
        D = 0;
        reset_I();
    }

    // logged components
    float P = 0;
    float I = 0;
    float D = 0;

    // time step used by the last update, added for this test
    uint32_t last_dt_ms = 0;

private:
    float _kp;
    float _ki;
    float _kd;
    int16_t _imax;

    float _integrator = 0;
    float _last_error = 0;
    float _last_derivative = NAN;
    uint32_t _last_t = 0;

    static const uint8_t _fCut = 20;
};

/*
  AC_PID::update_all as it was before the direction limits were added.
  The slew limit and notch filters are not included, they must be disabled.
 */
class AC_PID_Reference {
public:
    AC_PID_Reference(const Gains &g) :
        _kp(g.kp), _ki(g.ki), _kd(g.kd), _kimax(g.kimax), _filt_T_hz(g.filt_T_hz), _filt_E_hz(g.filt_E_hz), _filt_D_hz(g.filt_D_hz) {}

    float update_all(float target, float measurement, float dt, bool limit, float pd_scale, float i_scale)
    {
        if (_reset_filter) {
            _reset_filter = false;
            _target = target;
            _error = _target - measurement;
            _derivative = 0.0f;
        } else {
            _target += calc_lowpass_alpha_dt(dt, _filt_T_hz) * (target - _target);

            const float error_last = _error;
            float error = _target - measurement;
            _error += calc_lowpass_alpha_dt(dt, _filt_E_hz) * (error - _error);

            if (is_positive(dt)) {
                float derivative = (_error - error_last) / dt;
                _derivative += calc_lowpass_alpha_dt(dt, _filt_D_hz) * (derivative - _derivative);
            }
        }

        update_i(dt, limit, i_scale);

        float P_out = (_error * _kp);
        float D_out = (_derivative * _kd);
        float I_out = _integrator;

        // slew limit disabled
        P_out *= 1.0f;
        D_out *= 1.0f;

        P_out *= pd_scale;
        D_out *= pd_scale;

        if (is_positive(_kpdmax)) {
            const float PD_sum_abs = fabsf(P_out + D_out);
            if (PD_sum_abs > _kpdmax) {
                const float pd_limit_scale = _kpdmax / PD_sum_abs;
                P_out *= pd_limit_scale;
                D_out *= pd_limit_scale;
            }
        }

        return P_out + D_out + I_out;
    }

    void update_i(float dt, bool limit, float i_scale)
    {
        if (!is_zero(_ki) && is_positive(dt)) {
            if (!limit || ((is_positive(_integrator) && is_negative(_error)) || (is_negative(_integrator) && is_positive(_error)))) {
                _integrator += ((float)_error * _ki) * i_scale * dt;
                _integrator = constrain_float(_integrator, -_kimax, _kimax);
            }
        } else {
            _integrator = 0.0f;
        }
    }

    void reset_filter() { _reset_filter = true; }
    void reset_I() { _integrator = 0.0; }
    float get_i() const { return _integrator; }

    float _kp;
    float _ki;
    float _kd;
    float _kimax;
    float _kpdmax = 0;
    float _filt_T_hz;
    float _filt_E_hz;
    float _filt_D_hz;

private:
    float _integrator = 0;
    float _target = 0;
    float _error = 0;
    float _derivative = 0;
    bool _reset_filter = true;
};

// p, i, d, ff, imax, filt T, filt E, filt D
static const Gains basic_gains[] = {
    { 5.0, 0.0, 0.0, 0.0, 10.0, 0.0, 5.0, 5.0 },    // AC_PosControl vertical velocity defaults
    { 8.0, 0.0, 0.0, 0.0, 10.0, 0.0, 5.0, 5.0 },    // AC_PosControl vertical velocity defaults for Sub
    { 2.0, 2.0, 0.2, 0.1, 4.0, 0.0, 0.0, 10.0 },    // AC_Autorotation forward speed defaults
    { 5.0, 1.0, 0.05, 0.5, 10.0, 0.0, 5.0, 5.0 },   // all terms
    { 3.0, 4.0, 0.1, 0.25, 0.5, 0.0, 20.0, 0.0 },   // low integrator limit, no D filter
    { 1.5, 0.5, 0.02, 0.0, 2.0, 0.0, 0.0, 0.0 },    // no filters
    { 0.0, 3.0, 0.0, 1.0, 1.0, 0.0, 2.0, 2.0 },     // I and FF only
};

// largest difference found between AC_PID_Basic and AC_PID, relative to the magnitude of the output
static float basic_max_difference;

// largest difference found in the integrator with the single limit, as a ratio to the largest single update
static float basic_max_i_steps;

// when and how the integrator is limited
enum class LimitType {
    NONE,
    RANDOM,
    ALWAYS,
};

/*
  run AC_PID_Basic and AC_PID side by side on the same inputs.
  if directional is true the limit_neg and limit_pos method is used as by AC_PosControl,
  if false the single limit method is used as by AC_Autorotation
 */
static void compare_to_basic(const Gains &g, bool directional, LimitType limit_type)
{
    AC_PID_Basic_Reference reference{g};
    AC_PID *pid = new_pid(g);

    Random random;
    float target = 0.0;
    float measurement = 0.0;

    // largest change of the integrator in a single update
    float max_i_step = 0.0;

    for (uint32_t i = 0; i < 20000; i++) {
        // 400Hz with some jitter
        const float dt = 0.0025f * (1.0f + 0.2f * random.get());

        // smoothly varying target with an occasional step, noisy lagged measurement
        target += random.get() * 0.05f;
        if (random.chance(0.005f)) {
            target = random.get() * 5.0f;
        }
        measurement += (target - measurement) * 0.01f + random.get() * 0.02f;

        if (random.chance(0.002f)) {
            // as done in AC_PosControl::D_init_controller and AC_Autorotation::init
            reference.reset_filter();
            reference.set_integrator(0.0f);
            pid->reset_filter();
            pid->set_integrator(0.0f);
        }

        if (i == 10000) {
            // gain change as done by in flight tuning
            reference._kp *= 1.5f;
            pid->set_kP(reference._kp);
        }

        bool limit_neg = false;
        bool limit_pos = false;
        switch (limit_type) {
        case LimitType::NONE:
            break;
        case LimitType::RANDOM:
            limit_neg = random.chance(0.3f);
            limit_pos = random.chance(0.3f);
            break;
        case LimitType::ALWAYS:
            limit_neg = true;
            limit_pos = true;
            break;
        }

        float expected;
        float result;
        if (directional) {
            expected = reference.update_all(target, measurement, dt, limit_neg, limit_pos);
            result = pid->update_all_limit_dir(target, measurement, dt, limit_neg, limit_pos);
            result += pid->get_ff();
        } else {
            const bool limit = limit_neg || limit_pos;
            expected = reference.update_all(target, measurement, dt, limit);
            result = pid->update_all(target, measurement, dt, limit);
            result += pid->get_ff();
        }
        max_i_step = MAX(max_i_step, fabsf(reference.get_error() * reference._ki * dt));

        /*
          The results are not always identical:
          the disabled target low-pass filter of AC_PID, target += 1.0 * (new_target - target), rounds
          differently to the direct use of the target in AC_PID_Basic, this is then amplified by the derivative.
          AC_PID sums P + D + I, AC_PID_Basic summed P + I + D.
         */
        const float tolerance = 1e-5f * MAX(fabsf(expected), 1.0f);

        /*
          With the single limit there is also a difference in the integrator:
          while limited the integrator of AC_PID_Basic could take one step away from zero before being held,
          the integrator of AC_PID is held at zero.
          This never results in a difference of more than a single update of the integrator.
         */
        float i_difference = 0.0;
        if (!directional && (limit_type != LimitType::NONE)) {
            i_difference = reference.get_i() - pid->get_i();
            ASSERT_LE(fabsf(i_difference), max_i_step + tolerance) << "iteration " << i;
            basic_max_i_steps = MAX(basic_max_i_steps, fabsf(i_difference) / MAX(max_i_step, 1e-6f));
        }

        ASSERT_NEAR(expected, result + i_difference, tolerance) << "iteration " << i;
        basic_max_difference = MAX(basic_max_difference, fabsf(expected - (result + i_difference)) / MAX(fabsf(expected), 1.0f));

        ASSERT_NEAR(reference.get_error(), pid->get_error(), tolerance);
        ASSERT_NEAR(reference.get_p(), pid->get_p(), tolerance);
        ASSERT_NEAR(reference.get_i(), pid->get_i() + i_difference, tolerance);
        ASSERT_NEAR(reference.get_d(), pid->get_d(), tolerance);
        ASSERT_NEAR(reference.get_ff(), pid->get_ff(), tolerance);

        const AP_PIDInfo &info = pid->get_pid_info();
        ASSERT_NEAR(target, info.target, tolerance);
        ASSERT_EQ(measurement, info.actual);
        ASSERT_EQ(pid->get_error(), info.error);
        ASSERT_EQ(pid->get_p(), info.P);
        ASSERT_EQ(pid->get_i(), info.I);
        ASSERT_EQ(pid->get_d(), info.D);
        ASSERT_EQ(pid->get_ff(), info.FF);
    }

    delete pid;
}

// AC_PosControl use of AC_PID_Basic
TEST(AC_PID, BasicDirectionalLimit)
{
    for (const auto &g : basic_gains) {
        compare_to_basic(g, true, LimitType::NONE);
        compare_to_basic(g, true, LimitType::RANDOM);
        compare_to_basic(g, true, LimitType::ALWAYS);
    }
}

// AC_Autorotation use of AC_PID_Basic
TEST(AC_PID, BasicSingleLimit)
{
    for (const auto &g : basic_gains) {
        compare_to_basic(g, false, LimitType::NONE);
        compare_to_basic(g, false, LimitType::RANDOM);
        compare_to_basic(g, false, LimitType::ALWAYS);
    }
    printf("AC_PID_Basic max difference: %g\n", basic_max_difference);
    printf("AC_PID_Basic max single limit integrator difference: %g updates\n", basic_max_i_steps);
}

// While limited the integrator of AC_PID_Basic took one step from zero and was then held, AC_PID stays at zero
TEST(AC_PID, BasicLimitFromZero)
{
    const Gains g { 1.0, 1.0, 0.0, 0.0, 10.0, 0.0, 0.0, 0.0 };
    AC_PID_Basic_Reference reference{g};
    AC_PID *pid = new_pid(g);

    for (uint8_t i = 0; i < 10; i++) {
        const float expected = reference.update_all(1.0, 0.0, 0.1, true);
        float result = pid->update_all(1.0, 0.0, 0.1, true);
        result += pid->get_ff();
        // error * I gain * dt
        EXPECT_FLOAT_EQ(expected - result, 0.1);
    }
    EXPECT_FLOAT_EQ(reference.get_i(), 0.1);
    EXPECT_FLOAT_EQ(pid->get_i(), 0.0);

    delete pid;
}

// A non-finite input is reported as a internal error and gives no output, including feed forward
TEST(AC_PID, InvalidInput)
{
    const Gains g { 1.0, 1.0, 0.1, 0.5, 10.0, 0.0, 0.0, 0.0 };

    for (const bool directional : {false, true}) {
        for (const bool invalid_target : {false, true}) {
            for (const float invalid : {float(NAN), float(INFINITY), -float(INFINITY)}) {
                AC_PID *pid = new_pid(g);

                // valid update giving a none zero feed forward
                if (directional) {
                    pid->update_all_limit_dir(2.0, 1.0, 0.1, false, false);
                } else {
                    pid->update_all(2.0, 1.0, 0.1);
                }
                EXPECT_FLOAT_EQ(pid->get_ff(), 1.0);

                const float target = invalid_target ? invalid : 2.0;
                const float measurement = invalid_target ? 1.0 : invalid;

#if CONFIG_HAL_BOARD == HAL_BOARD_SITL && defined(HAL_DEBUG_BUILD)
                // internal errors panic in SITL debug builds
                if (directional) {
                    EXPECT_EXIT(pid->update_all_limit_dir(target, measurement, 0.1, false, false), testing::KilledBySignal(SIGABRT), "AP_InternalError::error_t::invalid arguments");
                } else {
                    EXPECT_EXIT(pid->update_all(target, measurement, 0.1), testing::KilledBySignal(SIGABRT), "AP_InternalError::error_t::invalid arguments");
                }
#else
                const uint32_t error_count = AP::internalerror().count();
                if (directional) {
                    EXPECT_EQ(pid->update_all_limit_dir(target, measurement, 0.1, false, false), 0.0f);
                } else {
                    EXPECT_EQ(pid->update_all(target, measurement, 0.1), 0.0f);
                }
                EXPECT_EQ(pid->get_ff(), 0.0f);
                EXPECT_EQ(AP::internalerror().count(), error_count + 1);
                EXPECT_TRUE(AP::internalerror().errors() & uint32_t(AP_InternalError::error_t::invalid_arg_or_result));
#endif
                delete pid;
            }
        }
    }
}

/*
  The PID of AP_Landing_Deepstall, this must be kept the same as
  AP_Landing_Deepstall::reset_pid and AP_Landing_Deepstall::update_pid
 */
class Deepstall_PID {
public:
    Deepstall_PID(float kp, float ki, float kd, float imax) :
        pid(new_pid(Gains{kp, ki, kd, 0.0, imax, 0.0, 0.0, 20.0})) {}

    ~Deepstall_PID() { delete pid; }

    void reset_pid()
    {
        pid->reset_I();
        pid->reset_filter();
    }

    float update_pid(float error)
    {
        const uint64_t now_us = AP_HAL::micros64();
        const uint64_t dt_us = now_us - last_pid_us;
        float dt = 0.0;
        if (last_pid_us == 0 || dt_us > 1000000) {
            pid->reset_I();

        } else if (dt_us == 0) {
            const float output = error * pid->kP();
            pid->set_target_rate(output);
            return output;

        } else {
            dt = uint32_t(dt_us) / 1.0e6f;
        }
        last_pid_us = now_us;

        const bool valid_dt = is_positive(dt);
        if (!valid_dt) {
            pid->reset_filter();
        }
        const float output = pid->update_error(error, dt);
        if (!valid_dt) {
            pid->reset_filter();
        }

        pid->set_target_rate(output);

        return output;
    }

    AC_PID *pid;

private:
    uint64_t last_pid_us = 0;
};

// largest difference found between the PID class and AC_PID, relative to the magnitude of the output
static float deepstall_max_difference;

// Clock shared by all of the deepstall cases, the Linux HAL does not allow the clock to be moved backwards
static uint64_t deepstall_now_us = 5000000;

static void deepstall_advance_clock(uint32_t dt_us)
{
    deepstall_now_us += dt_us;
    hal.scheduler->stop_clock(deepstall_now_us);
    // the tests are meaningless if the clock is not being set
    ASSERT_EQ(AP_HAL::micros64(), deepstall_now_us);
}

static void compare_to_pid(float kp, float ki, float kd, int16_t imax, uint32_t period_ms)
{
    PID_Reference reference{kp, ki, kd, imax};
    Deepstall_PID deepstall{kp, ki, kd, float(imax)};

    Random random;
    float error = 0.0;

    for (uint32_t i = 0; i < 20000; i++) {
        // loop time with jitter, in whole milliseconds as PID only used time to millisecond resolution
        uint32_t dt_us = 1000 * MAX(uint32_t(period_ms * (1.0f + 0.3f * random.get())), 1U);
        if (random.chance(0.002f)) {
            // not run for more than a second, results in a reset
            dt_us += 1500000;
        }
        // a second update at the same time, P only with the integrator and derivative left untouched
        const bool duplicate = (i > 0) && random.chance(0.01f);
        if (duplicate) {
            dt_us = 0;
        }
        const AP_PIDInfo last_info = deepstall.pid->get_pid_info();
        deepstall_advance_clock(dt_us);

        if (random.chance(0.002f)) {
            // as done at the start of a landing
            reference.reset();
            deepstall.reset_pid();
        }

        // yaw rate error in radians per second
        error += random.get() * 0.02f;
        if (random.chance(0.005f)) {
            error = random.get() * 0.5f;
        }

        const float expected = reference.get_pid(error);
        const float result = deepstall.update_pid(error);

        /*
          The disabled error low-pass filter of AC_PID, error += 1.0 * (new_error - error), rounds
          differently to the direct use of the error in PID, so the results are not always identical.
          The difference is then amplified by the derivative.
         */
        const float tolerance = 1e-5f * MAX(fabsf(expected), 1.0f);
        ASSERT_NEAR(expected, result, tolerance) << "iteration " << i;
        deepstall_max_difference = MAX(deepstall_max_difference, fabsf(expected - result) / MAX(fabsf(expected), 1.0f));

        // logged values
        const AP_PIDInfo &info = deepstall.pid->get_pid_info();
        ASSERT_EQ(result, info.target);
        if (duplicate) {
            // only the logged target is updated, PID also updated the logged P
            ASSERT_EQ(result, error * kp);
            ASSERT_EQ(info.P, last_info.P);
            ASSERT_EQ(info.I, last_info.I);
            ASSERT_EQ(info.D, last_info.D);
            continue;
        }
        ASSERT_NEAR(reference.P, info.P, tolerance);
        if (reference.last_dt_ms > 0) {
            // PID did not update the logged I and D without a time step, leaving the D of the previous update.
            // AC_PID logs what was output.
            ASSERT_NEAR(reference.I, info.I, tolerance);
            ASSERT_NEAR(reference.D, info.D, tolerance);
        } else {
            ASSERT_EQ(info.I, 0.0f);
            ASSERT_EQ(info.D, 0.0f);
        }
    }
}

// AP_Landing_Deepstall use of PID
TEST(AC_PID, DeepstallPID)
{
    for (const uint32_t period_ms : {20, 10, 3}) {
        // P only
        compare_to_pid(0.5, 0.0, 0.0, 0, period_ms);
        // P and I
        compare_to_pid(0.5, 0.2, 0.0, 10, period_ms);
        // all terms
        compare_to_pid(0.5, 0.2, 0.05, 10, period_ms);
        // low integrator limit
        compare_to_pid(1.0, 5.0, 0.01, 1, period_ms);
        // I gain with the default zero limit
        compare_to_pid(1.0, 1.0, 0.1, 0, period_ms);
        // D only
        compare_to_pid(0.0, 0.0, 0.2, 0, period_ms);
    }
    printf("Deepstall max difference: %g\n", deepstall_max_difference);
}

// without the D term there is no amplification of rounding, the P and I results are much closer
TEST(AC_PID, DeepstallPIDNoD)
{
    PID_Reference reference{0.5, 0.2, 0.0, 10};
    Deepstall_PID deepstall{0.5, 0.2, 0.0, 10.0};

    Random random;
    for (uint32_t i = 0; i < 20000; i++) {
        deepstall_advance_clock(20000);
        const float error = random.get();
        const float expected = reference.get_pid(error);
        ASSERT_NEAR(expected, deepstall.update_pid(error), 1e-6f * MAX(fabsf(expected), 1.0f)) << "iteration " << i;
    }
}

/*
  check AC_PID::update_all is unchanged by the addition of direction limits
 */
static void compare_to_original(const Gains &g, float pdmax)
{
    AC_PID_Reference reference{g};
    reference._kpdmax = pdmax;
    AC_PID *pid = new_pid(g);
    pid->set_pdmax(pdmax);

    Random random;
    float target = 0.0;
    float measurement = 0.0;

    for (uint32_t i = 0; i < 20000; i++) {
        const float dt = 0.0025f * (1.0f + 0.2f * random.get());

        target += random.get() * 0.05f;
        if (random.chance(0.005f)) {
            target = random.get() * 5.0f;
        }
        measurement += (target - measurement) * 0.01f + random.get() * 0.02f;

        if (random.chance(0.002f)) {
            reference.reset_filter();
            pid->reset_filter();
        }

        const bool limit = random.chance(0.3f);
        const float pd_scale = random.chance(0.5f) ? 1.0f : 0.75f + 0.25f * random.get();
        const float i_scale = random.chance(0.5f) ? 1.0f : 0.75f + 0.25f * random.get();

        const float expected = reference.update_all(target, measurement, dt, limit, pd_scale, i_scale);
        const float result = pid->update_all(target, measurement, dt, limit, pd_scale, i_scale);

        ASSERT_EQ(expected, result) << "iteration " << i;
        ASSERT_EQ(reference.get_i(), pid->get_i());
    }

    delete pid;
}

TEST(AC_PID, UpdateAllUnchanged)
{
    // p, i, d, ff, imax, filt T, filt E, filt D
    const Gains gains[] = {
        { 0.135, 0.135, 0.0036, 0.0, 0.5, 20.0, 0.0, 20.0 },   // Copter rate roll defaults
        { 0.18, 0.018, 0.0, 0.0, 0.5, 20.0, 2.5, 0.0 },        // Copter rate yaw defaults
        { 0.5, 1.0, 0.0, 0.0, 0.8, 0.0, 0.0, 20.0 },           // no target or error filter
        { 0.08, 0.15, 0.002, 0.345, 0.666, 3.0, 0.0, 12.0 },   // Plane rate defaults
        { 1.0, 0.5, 0.01, 0.1, 0.25, 10.0, 10.0, 10.0 },       // all filters
    };
    for (const auto &g : gains) {
        compare_to_original(g, 0.0);
        compare_to_original(g, 0.05);
    }
}

// While limited an error too small to have a sign must not change the integrator, as in the original
TEST(AC_PID, UpdateAllUnchangedSmallError)
{
    // no filters, the error is the difference of the target and measurement
    const Gains g { 0.5, 1.0, 0.0, 0.0, 0.8, 0.0, 0.0, 0.0 };
    AC_PID_Reference reference{g};
    AC_PID *pid = new_pid(g);

    const float errors[] = { 0.0, 1e-8, 5e-8, FLT_EPSILON, 1e-6, 0.01, 1.0 };

    Random random;
    uint32_t small_error_limited = 0;
    for (uint32_t i = 0; i < 50000; i++) {
        float error = errors[i % ARRAY_SIZE(errors)];
        if (random.chance(0.5f)) {
            error = -error;
        }
        if (random.chance(0.01f)) {
            // integrator returned to exactly zero
            reference.reset_I();
            pid->reset_I();
        }
        const bool limit = random.chance(0.5f);
        if (limit && (fabsf(error) < FLT_EPSILON)) {
            small_error_limited++;
        }

        const float expected = reference.update_all(0.0, -error, 0.0025, limit, 1.0, 1.0);
        const float result = pid->update_all(0.0, -error, 0.0025, limit, 1.0, 1.0);

        ASSERT_EQ(expected, result) << "iteration " << i;
        ASSERT_EQ(reference.get_i(), pid->get_i()) << "iteration " << i;
    }
    EXPECT_GT(small_error_limited, 1000U);

    delete pid;
}

AP_GTEST_PANIC()
AP_GTEST_MAIN()
