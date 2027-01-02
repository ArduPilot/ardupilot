#include <AP_gtest.h>

#include <AP_Math/AP_Math.h>
#include <AP_Math/vector2.h>
#include <AP_Math/vector3.h>
#include <AP_Math/SCurve.h>

// Test inputs and expected outputs for each code path in calculate_path.
//
// With Sm=62.8319, Jm=10: tj ≈ 0.25, Jm*tj ≈ 2.5
// At = MIN(Am, (Vm-V0)/(2*tj), (L - 4*V0*tj)/(4*tj²))
//    ≈ MIN(Am, (Vm-V0)/0.5, (L-V0)/0.25)
//
// Paths exercised:
//   B: V0 >= Vm
//   C: At <= 0 (requires L < V0 approx), a small change at full snap limited by the length
//   D: At<Jm*tj, V0==0, solution=0
//   E: At<Jm*tj, V0==0, solution=2
//   F: At<Jm*tj, V0>0, solution=0
//   G: At<Jm*tj, V0>0, solution=2
// When At<Jm*tj the jerk time is shortened at full snap, so the expected values of paths C to G are the shortest
// of the jerk times that meet the speed, acceleration and length limits, computed in double precision.
//   H: At>=Jm*tj, solution=5
//   I: At>=Jm*tj, solution=7
struct PathTest {
    const char *name;
    float Sm, Jm, V0, Am, Vm, L;
    float exp_Jm, exp_tj, exp_t2, exp_t4, exp_t6;
};

static const PathTest path_tests[] = {

    // ---- Path B: V0 >= Vm ----
    {"B1_exact",  62.8319, 10, 10,   5,  10,  100,    0, 0, 0, 0, 0},
    {"B2_just",   62.8319, 10, 5.1,  5,  5,   100,    0, 0, 0, 0, 0},
    {"B3_mid",    62.8319, 10, 20,   5,  10,  100,    0, 0, 0, 0, 0},
    {"B4_low",    62.8319, 10, 3,    5,  2,   100,    0, 0, 0, 0, 0},
    {"B5_round",  62.8319, 10, 9.99996f, 5,  10, 100,  0, 0, 0, 0, 0},

    // ---- Path C: At <= 0, solution=0 ----
    {"C1_just",   62.8319, 10, 5,    5,  10,  4.9,    8.985248f, 0.22463103f, 0, 0, 0},
    {"C2_deep",   62.8319, 10, 8,    5,  10,  5,      6.1390386f, 0.15347585f, 0, 0, 0},
    {"C3_v3",     62.8319, 10, 3,    5,  10,  2.9,    8.552201f, 0.21380486f, 0, 0, 0},
    {"C4_hiV0",   62.8319, 10, 9,    5,  10,  8,      8.522532f, 0.21306315f, 0, 0, 0},

    // ---- Path D: At<Jm*tj, V0==0, solution=0 ----
    {"D1_tiny",   62.8319, 10, 0,    5,  10,  0.01,   3.55656075f, 0.08891395f, 0, 0, 0},
    {"D2_short",  62.8319, 10, 0,    5,  10,  0.1,    6.32455873f, 0.15811385f, 0, 0, 0},
    {"D3_nearE",  62.8319, 10, 0,    5,  10,  0.2,    7.52121019f, 0.18803012f, 0, 0, 0},
    {"D4_lowAm",  62.8319, 10, 0,    1,  10,  0.005,  2.99069929f, 0.07476743f, 0, 0, 0},

    // ---- Path E: At<Jm*tj, V0==0, solution=2 ----
    {"E1_deep",   62.8319, 10, 0,    2,    10,  50,    8.94427586f, 0.22360672f, 0, 4.55278635f, 0},
    {"E2_nearD",  62.8319, 10, 0,    2,    10,  5,     8.94427586f, 0.22360672f, 0, 1.57640016f, 0},
    {"E3_nearI",  62.8319, 10, 0,    2.4,  10,  50,    9.79796314f, 0.24494889f, 0, 3.67676854f, 0},
    {"E4_lowAm",  62.8319, 10, 0,    1,    10,  50,    6.32455778f, 0.15811382f, 0, 9.52690887f, 0},

    // ---- Path F: At<Jm*tj, V0>0, solution=0 ----
    {"F1_nearC",  62.8319, 10, 5,    5,  10,  5.1,    9.27497f, 0.23187408f, 0, 0, 0},
    {"F2_mid",    62.8319, 10, 1,    5,  10,  1.5,    9.628433f, 0.24071065f, 0, 0, 0},
    {"F3_v2",     62.8319, 10, 2,    5,  10,  2.3,    9.230978f, 0.23077428f, 0, 0, 0},
    {"F4_amBind", 62.8319, 10, 0.5,  2,  10,  0.8,    8.732199f, 0.2183048f, 0, 0, 0},

    // ---- Path G: At<Jm*tj, V0>0, solution=2 ----
    {"G1_deep",   62.8319, 10, 1,    2,  10,  50,     8.944275f, 0.2236067f, 0, 4.0527864f, 0},
    {"G2_mod",    62.8319, 10, 0.5,  2,  10,  10,     8.944275f, 0.2236067f, 0, 2.2415676f, 0},
    {"G3_nearF",  62.8319, 10, 2,    2,  10,  10,     8.944275f, 0.2236067f, 0, 1.5853719f, 0},
    {"G4_loV0",   62.8319, 10, 0.1,  2,  10,  50,     8.944275f, 0.2236067f, 0, 4.5027866f, 0},

    // ---- Path H: At>=Jm*tj, solution=5 ----
    {"H1_nearI",  62.8319, 10, 0,    5,  3.7, 100,    10.0f, 0.24999982f, 0.24598742f, 0, 0.24598742f},
    {"H2_mid",    62.8319, 10, 0,    5,  3.5, 100,    10.0f, 0.24999982f, 0.22966957f, 0, 0.22966957f},
    {"H3_shortL", 62.8319, 10, 0,    5,  10,  1.5,    10.0f, 0.24999982f, 0.12905994f, 0, 0.12905994f},
    {"H4_v0p",    62.8319, 10, 2,    5,  5.5, 100,    10.0f, 0.24999982f, 0.22966957f, 0, 0.22966957f},

    // ---- Path I: At>=Jm*tj, solution=7 ----
    {"I1_nearH",  62.8319, 10, 0,    5,  3.8, 100,    10.0f, 0.24999982f, 0.25000018f, 0.010000169f, 0.25000018f},
    {"I2_deep",   62.8319, 10, 0,    5,  10,  100,    10.0f, 0.24999982f, 0.25000018f, 1.25000024f, 0.25000018f},
    {"I3_v0p",    62.8319, 10, 2,    5,  10,  100,    10.0f, 0.24999982f, 0.25000018f, 0.85000020f, 0.25000018f},
    {"I4_lowAm",  62.8319, 10, 0,    3,  5,   100,    10.0f, 0.24999982f, 0.05000019f, 1.11666679f, 0.05000019f},

    // ---- t2 rounding: Vm = V0 + 2*Jm*tj^2 gives Am = Jm*tj, where Am/Jm - tj can round below zero ----
    {"H5_t2_round", 1,     1,  0,    100, 4.93480253, 1000, 1.0f, 1.57079637f, 0, 0, 0},
};

// Segment state used to integrate through the profile
struct SegState {
    float A, V, P;
};

// Integrate an increasing-jerk segment (raised cosine from 0 to Jm)
static SegState seg_incr_jerk(SegState s, float tj, float Jm)
{
    if (tj <= 0) return s;
    const float Alpha = Jm * 0.5f;
    const float Beta = M_PI / tj;
    const float AT = Alpha * tj;
    const float VT = Alpha * (sq(tj) * 0.5f - 2.0f / sq(Beta));
    const float PT = Alpha * ((-1.0f / sq(Beta)) * tj + (1.0f / 6.0f) * powf(tj, 3.0f));
    return {s.A + AT,
            s.V + s.A * tj + VT,
            s.P + s.V * tj + 0.5f * s.A * sq(tj) + PT};
}

// Integrate a constant-jerk segment
static SegState seg_const_jerk(SegState s, float t, float J)
{
    if (t <= 0) return s;
    return {s.A + J * t,
            s.V + s.A * t + 0.5f * J * sq(t),
            s.P + s.V * t + 0.5f * s.A * sq(t) + (1.0f / 6.0f) * J * powf(t, 3.0f)};
}

// Integrate a decreasing-jerk segment (raised cosine from Jm to 0)
static SegState seg_decr_jerk(SegState s, float tj, float Jm)
{
    if (tj <= 0) return s;
    const float Alpha = Jm * 0.5f;
    const float Beta = M_PI / tj;
    const float AT = Alpha * tj;
    const float VT = Alpha * (sq(tj) * 0.5f - 2.0f / sq(Beta));
    const float PT = Alpha * ((-1.0f / sq(Beta)) * tj + (1.0f / 6.0f) * powf(tj, 3.0f));
    const float A2T = Jm * tj;
    const float V2T = Jm * sq(tj);
    const float P2T = Alpha * ((-1.0f / sq(Beta)) * 2.0f * tj + (4.0f / 3.0f) * powf(tj, 3.0f));
    return {(s.A - AT) + A2T,
            (s.V - VT) + (s.A - AT) * tj + V2T,
            (s.P - PT) + (s.V - VT) * tj + 0.5f * (s.A - AT) * sq(tj) + P2T};
}

// Integrate a 3-segment jerk block: incr, const, decr
static SegState seg_jerk_block(SegState s, float tj, float Jm, float Tcj, float &peak_A)
{
    s = seg_incr_jerk(s, tj, Jm);
    peak_A = MAX(peak_A, fabsf(s.A));
    s = seg_const_jerk(s, Tcj, Jm);
    peak_A = MAX(peak_A, fabsf(s.A));
    s = seg_decr_jerk(s, tj, Jm);
    peak_A = MAX(peak_A, fabsf(s.A));
    return s;
}

TEST(SCurveCalcPath, coverage_and_outputs)
{
    float Jm_out, tj_out, t2_out, t4_out, t6_out;

    for (const auto &t : path_tests) {
        SCurve::calculate_path(t.Sm, t.Jm, t.V0, t.Am, t.Vm, t.L,
                               Jm_out, tj_out, t2_out, t4_out, t6_out);

        EXPECT_FLOAT_EQ(Jm_out, t.exp_Jm) << "Jm mismatch: " << t.name;
        EXPECT_FLOAT_EQ(tj_out, t.exp_tj) << "tj mismatch: " << t.name;
        EXPECT_FLOAT_EQ(t2_out, t.exp_t2) << "t2 mismatch: " << t.name;
        EXPECT_FLOAT_EQ(t4_out, t.exp_t4) << "t4 mismatch: " << t.name;
        EXPECT_FLOAT_EQ(t6_out, t.exp_t6) << "t6 mismatch: " << t.name;
    }
}

// when the length sets the time the peak acceleration is held, the change must cover exactly the length, including at high
// speed and low acceleration, where the hold is a small difference of large terms
TEST(SCurveCalcPath, hold_covers_length)
{
    const float V0s[] = {0.0f, 2.0f, 8.0f, 25.0f};
    const float dVs[] = {0.5f, 5.0f, 20.0f};
    const float Ams[] = {0.3f, 1.0f, 3.0f};
    const float Ls[] = {1.0f, 10.0f, 30.0f, 100.0f, 1000.0f};
    // jerk times of 0.025 s, where every acceleration here is held at the full jerk, and 3.14 s, where none is
    const float Sms[] = {62.8319f, 0.5f};
    uint16_t length_holds = 0;
    for (const float Sm : Sms) {
        for (const float V0 : V0s) {
            for (const float dV : dVs) {
                for (const float Am : Ams) {
                    for (const float L : Ls) {
                        float Jm_out, tj_out, t2_out, t4_out, t6_out;
                        SCurve::calculate_path(Sm, 1.0f, V0, Am, V0 + dV, L, Jm_out, tj_out, t2_out, t4_out, t6_out);
                        if (is_zero(Jm_out)) {
                            continue;
                        }

                        // distance of the change from V0 with the jerk pulses the code chose and a hold of x, in double precision
                        const double A = (double)Jm_out * ((double)tj_out + t2_out);
                        const double u = 2.0 * tj_out + t2_out;
                        auto dist = [&](double x) { return (2.0 * u + x) * (V0 + 0.5 * A * (u + x)); };

                        // the hold that reaches the speed, and the hold that covers the length by bisection
                        const double t4_v = (double)dV / A - u;
                        double t4_p = 0.0;
                        if (dist(0.0) < L) {
                            double lo = 0.0;
                            double hi = 1.0;
                            while (dist(hi) < L) {
                                hi *= 2.0;
                            }
                            for (uint8_t i = 0; i < 200; i++) {
                                const double mid = 0.5 * (lo + hi);
                                if (dist(mid) > L) {
                                    hi = mid;
                                } else {
                                    lo = mid;
                                }
                            }
                            t4_p = 0.5 * (lo + hi);
                        }
                        const double t4_exp = MAX(0.0, MIN(t4_v, t4_p));
                        if ((t4_p < t4_v) && is_positive(t4_p)) {
                            length_holds++;
                        }

                        // only changes that hold the peak acceleration, not those that lower it to fit and leave a rounding gap
                        const double speed = V0 + A * (u + t4_exp);
                        if (!is_positive(t4_out) && (t4_exp * speed < 1.0e-3 * L)) {
                            continue;
                        }

                        // the error in the hold, as a distance at the speed reached, must be within single precision rounding of L
                        EXPECT_NEAR(t4_out * speed, t4_exp * speed, 1.0e-6 * L)
                            << "Sm " << Sm << " V0 " << V0 << " dV " << dV << " Am " << Am << " L " << L;
                        EXPECT_LE(dist(t4_out), L * (1.0 + 1.0e-6))
                            << "Sm " << Sm << " V0 " << V0 << " dV " << dV << " Am " << Am << " L " << L;
                    }
                }
            }
        }
    }
    // the grid must exercise holds set by the length
    EXPECT_GT(length_holds, 20);
}

// when the length sets the peak acceleration of a change at speed, the change must cover exactly the length,
// including at high speed and low jerk, where the root of the cubic is a small difference of large terms
TEST(SCurveCalcPath, peak_accel_covers_length)
{
    const float V0s[] = {0.0f, 2.0f, 8.0f, 25.0f, 45.0f, 60.0f};
    const float Lscales[] = {1.01f, 1.1f, 1.5f, 3.0f, 10.0f, 100.0f};
    // jerk times of 0.025 s and 0.2 s at a jerk of 1 m/s^3, and 0.0025 s at 0.2 m/s^3
    const struct {
        float Sm, Jm;
    } limits[] = {{62.8319f, 1.0f}, {7.853982f, 1.0f}, {125.6637f, 0.2f}};
    uint16_t length_set = 0;
    for (const auto &lim : limits) {
        const float Sm = lim.Sm;
        const float Jm = lim.Jm;
        const double tj = (double)Jm * M_PI / (2.0 * Sm);
        for (const float V0 : V0s) {
            for (const float Lscale : Lscales) {
                // from the shortest length that allows the full jerk pulse, with acceleration and speed limits that do not bind
                const float L = Lscale * (4.0 * V0 * tj + 4.0 * Jm * tj * tj * tj);
                if (L < 0.001f) {
                    // calculate_path rejects a length this short from rest as an invalid input
                    continue;
                }
                const float Am = 1000.0f;
                const float Vm = V0 + 1000.0f;
                float Jm_out, tj_out, t2_out, t4_out, t6_out;
                SCurve::calculate_path(Sm, Jm, V0, Am, Vm, L, Jm_out, tj_out, t2_out, t4_out, t6_out);

                // distance of the change from V0 with the peak acceleration A and no hold, in double precision
                auto dist = [&](double A) { const double u = tj + A / Jm; return u * (2.0 * V0 + A * u); };

                // the peak acceleration that covers L, by bisection
                double lo = 0.0;
                double hi = 1.0;
                while (dist(hi) < L) {
                    hi *= 2.0;
                }
                for (uint8_t i = 0; i < 200; i++) {
                    const double mid = 0.5 * (lo + hi);
                    if (dist(mid) > L) {
                        hi = mid;
                    } else {
                        lo = mid;
                    }
                }
                const double A_exp = 0.5 * (lo + hi);
                if (A_exp < Jm * tj * (1.0 + 1.0e-4)) {
                    // the full jerk pulse barely fits, so the change is at the boundary of the shorter pulse
                    continue;
                }
                length_set++;

                const double A_out = (double)Jm_out * ((double)tj_out + t2_out);
                EXPECT_TRUE(is_zero(t4_out)) << "Sm " << Sm << " V0 " << V0 << " L " << L;
                EXPECT_NEAR(A_out, A_exp, 2.0e-6 * A_exp) << "Sm " << Sm << " V0 " << V0 << " L " << L;
                EXPECT_NEAR(dist(A_out), L, 4.0e-6 * L) << "Sm " << Sm << " V0 " << V0 << " L " << L;
            }
        }
    }
    // the grid must exercise peak accelerations set by the length
    EXPECT_GT(length_set, 60);
}

// Verify that calculate_path outputs, when applied through add_segments logic,
// produce a full path that:
// - total distance == 2*L (add_segments calls calculate_path with L*0.5)
// - peak velocity <= Vm
// - peak acceleration <= Am
// - output jerk <= input Jm
// - final velocity == V0 (returns to initial speed)
// - final acceleration == 0
//
// add_segments builds:
//   Accel half:  jerk_block(tj, +Jm, t2) + const(t4, 0) + jerk_block(tj, -Jm, t6)
//   Coast:       const(t_coast, 0) where t_coast fills remaining distance at Vm
//   Decel half:  jerk_block(tj, -Jm, t6) + const(t4, 0) + jerk_block(tj, +Jm, t2)
TEST(SCurveCalcPath, constraints)
{
    const float tol = 1.0e-3f;
    float Jm_out, tj_out, t2_out, t4_out, t6_out;

    for (const auto &t : path_tests) {
        SCurve::calculate_path(t.Sm, t.Jm, t.V0, t.Am, t.Vm, t.L,
                               Jm_out, tj_out, t2_out, t4_out, t6_out);

        // skip zero-output cases (path B)
        if (is_zero(Jm_out) && is_zero(tj_out)) {
            continue;
        }

        // jerk limit: output Jm must not exceed input Jm
        EXPECT_LE(Jm_out, t.Jm + tol) << "Jm exceeded: " << t.name;

        // --- Accel half ---
        float peak_A = 0.0f;
        SegState s = {0.0f, t.V0, 0.0f};

        // accel up: jerk_block(tj, +Jm, t2)
        s = seg_jerk_block(s, tj_out, Jm_out, t2_out, peak_A);
        float peak_V = s.V;

        // coast within accel half: const(t4, 0)
        s = seg_const_jerk(s, t4_out, 0.0f);
        peak_V = MAX(peak_V, s.V);

        // accel down: jerk_block(tj, -Jm, t6)
        s = seg_jerk_block(s, tj_out, -Jm_out, t6_out, peak_A);

        // end of accel half: acceleration should be ~0
        EXPECT_NEAR(s.A, 0.0f, tol) << "accel half final A non-zero: " << t.name;

        const float accel_half_P = s.P;
        const float cruise_V = s.V;

        // --- Coast segment (fill remaining distance at cruise velocity) ---
        const float L_total = 2.0f * t.L;
        const float coast_dist = MAX(0.0f, L_total - 2.0f * accel_half_P);
        float t_coast = 0.0f;
        if (cruise_V > 0.0f) {
            t_coast = coast_dist / cruise_V;
        }
        s = seg_const_jerk(s, t_coast, 0.0f);
        peak_V = MAX(peak_V, s.V);

        // --- Decel half (mirror of accel) ---
        // decel down: jerk_block(tj, -Jm, t6)
        s = seg_jerk_block(s, tj_out, -Jm_out, t6_out, peak_A);

        // coast within decel half: const(t4, 0)
        s = seg_const_jerk(s, t4_out, 0.0f);

        // decel up: jerk_block(tj, +Jm, t2)
        s = seg_jerk_block(s, tj_out, Jm_out, t2_out, peak_A);

        // --- Check constraints ---

        // total distance must match 2*L
        EXPECT_NEAR(s.P, L_total, tol) << "distance mismatch: " << t.name
            << " P=" << s.P << " expected=" << L_total;

        // final velocity must return to V0
        EXPECT_NEAR(s.V, t.V0, tol) << "final velocity mismatch: " << t.name
            << " V=" << s.V << " V0=" << t.V0;

        // final acceleration must be zero
        EXPECT_NEAR(s.A, 0.0f, tol) << "final accel non-zero: " << t.name;

        // peak velocity must not exceed Vm
        EXPECT_LE(peak_V, t.Vm + tol) << "velocity exceeded Vm: " << t.name
            << " peak_V=" << peak_V << " Vm=" << t.Vm;

        // peak acceleration must not exceed Am
        EXPECT_LE(peak_A, t.Am + tol) << "accel exceeded Am: " << t.name
            << " peak_A=" << peak_A << " Am=" << t.Am;
    }
}

// the positive root of 8 * Sm / pi * tj^4 + 4 * V0 * tj = L in double precision, by bisection, so the expected values
// do not come from the closed form in calculate_path
static double full_snap_length_root(double Sm, double V0, double L)
{
    const double pi = 3.141592653589793;
    auto f = [&](double t) { return 8.0 * Sm / pi * t * t * t * t + 4.0 * V0 * t - L; };
    double lo = 0.0;
    double hi = 1.0;
    while (f(hi) < 0.0) {
        hi *= 2.0;
    }
    for (uint8_t i = 0; i < 200; i++) {
        const double mid = 0.5 * (lo + hi);
        if (f(mid) > 0.0) {
            hi = mid;
        } else {
            lo = mid;
        }
    }
    return 0.5 * (lo + hi);
}

// a change too small for the full jerk pulse shortens the jerk time at full snap to the longest that meets the speed,
// acceleration and length limits, from rest or at speed
TEST(SCurveCalcPath, full_snap_small_changes)
{
    const double pi = 3.141592653589793;
    float Jm_out, tj_out, t2_out, t4_out, t6_out;

    // small speed changes from 5 m/s at the Copter defaults, jerk 1 m/s^3 and jerk time 0.2 s:
    // the jerk time, peak jerk and duration of each
    const float Sm_copter = M_PI * 1.0f / (2.0f * 0.2f);
    const struct {
        float dV, tj, Jm, time;
    } table[] = {
        {0.005f, 0.0794f, 0.397f, 0.317f},
        {0.010f, 0.1000f, 0.500f, 0.400f},
        {0.020f, 0.1260f, 0.630f, 0.504f},
        {0.050f, 0.1710f, 0.855f, 0.684f},
        {0.080f, 0.2000f, 1.000f, 0.800f},
    };
    for (const auto &r : table) {
        SCurve::calculate_path(Sm_copter, 1.0f, 5.0f, 2.5f, 5.0f + r.dV, 100.0f, Jm_out, tj_out, t2_out, t4_out, t6_out);
        EXPECT_NEAR(tj_out, r.tj, 5.0e-5f) << "dV " << r.dV;
        EXPECT_NEAR(Jm_out, r.Jm, 5.0e-4f) << "dV " << r.dV;
        EXPECT_NEAR(4.0f * tj_out + 2.0f * t2_out + t4_out, r.time, 5.0e-4f) << "dV " << r.dV;
        // the change reaches the requested speed
        EXPECT_NEAR(Jm_out * (tj_out + t2_out) * (2.0f * tj_out + t2_out + t4_out), r.dV, 2.0e-6f * 5.0f) << "dV " << r.dV;
    }

    // at 5 m/s over 2 m the full jerk pulse needs 4 m, so the length sets the jerk time: tj^4 + tj = 0.1
    SCurve::calculate_path(Sm_copter, 1.0f, 5.0f, 2.5f, 10.0f, 2.0f, Jm_out, tj_out, t2_out, t4_out, t6_out);
    EXPECT_NEAR(tj_out, full_snap_length_root(Sm_copter, 5.0, 2.0), 1.0e-6f);
    EXPECT_NEAR(tj_out, 0.0999f, 5.0e-5f);

    // a grid of speeds, lengths, accelerations, speed changes and snaps against the limits computed in double precision
    const float V0s[] = {0.0f, 0.01f, 0.3f, 2.0f, 8.0f, 25.0f};
    const float Ls[] = {0.001f, 0.05f, 1.0f, 10.0f, 300.0f};
    const float Ams[] = {0.3f, 2.0f, 20.0f};
    const float dVs[] = {0.0005f, 0.05f, 3.0f};
    const float Sms[] = {0.5f, Sm_copter, 62.8319f};
    uint16_t short_cases = 0;
    for (const float Sm : Sms) {
        // jerk time 0.25 s at full jerk
        const float Jm = 2.0f * Sm * 0.25f / M_PI;
        for (const float V0 : V0s) {
            for (const float L : Ls) {
                for (const float Am : Ams) {
                    for (const float dV : dVs) {
                        const float Vm = V0 + dV;
                        SCurve::calculate_path(Sm, Jm, V0, Am, Vm, L, Jm_out, tj_out, t2_out, t4_out, t6_out);

                        // jerk time of each limit at full snap
                        const double tj_max = (double)Jm * pi / (2.0 * Sm);
                        const double tj_speed = cbrt(pi * ((double)Vm - V0) / (4.0 * Sm));
                        const double tj_accel = sqrt(pi * Am / (2.0 * Sm));
                        const double tj_length = full_snap_length_root(Sm, V0, L);
                        const double tj = MIN(MIN(tj_speed, tj_accel), tj_length);
                        if (tj > tj_max * (1.0 - 1.0e-4)) {
                            // the full jerk pulse fits, or nearly
                            continue;
                        }
                        short_cases++;
                        const double Jm_exp = 2.0 * Sm * tj / pi;
                        double t4_exp = 0.0;
                        if ((tj_accel < tj_speed) && (tj_accel < tj_length)) {
                            // the acceleration limit sets the jerk time so the peak acceleration is held
                            const double A = Jm_exp * tj;
                            const double t4_v = (Vm - V0) / A - 2.0 * tj;
                            const double t4_p = (sqrt(pow(A * 2.0 * tj - 2.0 * V0, 2.0) + 8.0 * A * L) - (3.0 * A * 2.0 * tj + 2.0 * V0)) / (2.0 * A);
                            t4_exp = MAX(0.0, MIN(t4_v, t4_p));
                        }
                        EXPECT_NEAR(tj_out, tj, 2.0e-6 * tj) << "Sm " << Sm << " V0 " << V0 << " L " << L << " Am " << Am << " dV " << dV;
                        EXPECT_NEAR(Jm_out, Jm_exp, 2.0e-6 * Jm_exp) << "Sm " << Sm << " V0 " << V0 << " L " << L << " Am " << Am << " dV " << dV;
                        EXPECT_NEAR(t4_out, t4_exp, 2.0e-5 * MAX(1.0, t4_exp)) << "Sm " << Sm << " V0 " << V0 << " L " << L << " Am " << Am << " dV " << dV;
                        EXPECT_TRUE(is_zero(t2_out) && is_zero(t6_out));

                        // the change stays within the jerk, acceleration, speed and length limits
                        const double tj_o = tj_out;
                        const double A_out = (double)Jm_out * tj_o;
                        const double dV_out = A_out * (2.0 * tj_o + t4_out);
                        const double dist_out = (4.0 * tj_o + t4_out) * V0 + A_out * (4.0 * tj_o * tj_o + 3.0 * tj_o * t4_out + 0.5 * (double)t4_out * t4_out);
                        EXPECT_LE(Jm_out, Jm * (1.0f + 2.0e-6f));
                        EXPECT_LE(A_out, Am * (1.0 + 4.0e-6));
                        EXPECT_LE(dV_out, dV + 4.0e-6 * Vm);
                        EXPECT_LE(dist_out, L * (1.0 + 4.0e-6) + 1.0e-9);
                    }
                }
            }
        }
    }
    // the grid must exercise the full snap branch
    EXPECT_GT(short_cases, 100);
}

// ---------------------------------------------------------------------------
// calculate_track: arc speed limit must come from the arc length, not the chord
// ---------------------------------------------------------------------------

// Runaway guard for every drive loop below. All of them complete in well under this: the
// straight and arc legs in roughly 8k iterations, the longest circle (3.5 turns) in roughly
// 20k, so it only bounds a regression that never reports completion. 50000 iterations is
// 125 s of simulated time at 400 Hz.
static const uint32_t MAX_DRIVE_ITERS = 50000;

// drive a prepared leg to completion, returning the peak horizontal and vertical
// target speed and the final target position and velocity
struct LegPeak { float speed_xy; float speed_z; Vector3p final_pos; Vector3f final_vel; bool finished; };
static LegPeak drive_leg(SCurve &leg, const Vector3p &origin)
{
    SCurve prev, next;
    prev.init();
    next.init();
    const float dt = 0.0025f;
    LegPeak r {};
    Vector3p pos;
    Vector3f vel, accel;
    bool done = false;
    for (uint32_t i = 0; i < MAX_DRIVE_ITERS && !done; i++) {
        pos = origin;
        vel.zero();
        accel.zero();
        done = leg.advance_target_along_track(prev, next, 2.0f, 2.0f, false, dt, pos, vel, accel);
        r.speed_xy = MAX(r.speed_xy, vel.xy().length());
        r.speed_z = MAX(r.speed_z, fabsf(vel.z));
    }
    r.final_pos = pos;
    r.final_vel = vel;
    r.finished = done;
    return r;
}

// A level straight leg reaches the full horizontal speed, has no vertical motion, and
// finishes at the destination. Covers the set_straight_geometry / generate_path path
// for a non-arc segment.
TEST(SCurveTrack, straight_leg)
{
    const Vector3p origin{0, 0, -50};
    const Vector3p dest{50, 0, -50};    // 50 m north, level
    const float speed_xy = 5.0f;

    SCurve leg;
    leg.calculate_track(origin, dest, 0.0f,   // arc angle 0 -> straight segment
                        speed_xy, 3.0f, 2.0f,
                        2.0f, 2.0f, 2.0f,
                        60.0f, 10.0f);

    const LegPeak p = drive_leg(leg, origin);
    EXPECT_TRUE(p.finished);
    EXPECT_NEAR(p.speed_xy, speed_xy, 0.05f);   // reaches the horizontal speed
    EXPECT_LE(p.speed_z, 0.02f);                // stays level
    EXPECT_NEAR((float)p.final_pos.x, 50.0f, 0.05f);
    EXPECT_NEAR((float)p.final_pos.y, 0.0f, 0.05f);
    EXPECT_NEAR((float)p.final_pos.z, -50.0f, 0.05f);
}

// A leg that ends at speed, as before a spline, can reach its destination while it is still decelerating, because
// slowing to a speed can take longer than stopping. It must finish at the destination, not at the end of the deceleration.
TEST(SCurveTrack, end_at_speed_finishes_at_destination)
{
    const Vector3p origin{0, 0, -20};
    for (const float length : {10.0f, 20.0f, 40.0f, 50.0f, 67.0f, 100.0f, 250.0f}) {
        for (const float end_speed : {1.0f, 2.0f, 3.6f, 6.0f, 9.0f}) {
            SCurve leg;
            leg.calculate_track(origin, origin + Vector3p{length, 0, 0}, 0.0f,
                                10.0f, 2.5f, 1.5f, 2.5f, 1.0f, 0.0f,
                                1.0f * M_PI / (2.0f * 0.2f), 1.0f);
            leg.set_destination_speed_max(end_speed);
            const LegPeak p = drive_leg(leg, origin);
            EXPECT_TRUE(p.finished);
            // within the 0.025 m the target moves in one step at 10 m/s
            EXPECT_NEAR((float)p.final_pos.x, length, 0.026f) << "length " << length << " end speed " << end_speed;
        }
    }
}

// Slowing to a speed can take more than half of a leg. At the Copter defaults a leg reaches 10 m/s in 33.5 m and slows to
// 3 m/s in 35.8 m, so a 70 m leg has the room and must end at the speed it was asked for.
TEST(SCurveTrack, end_speed_needs_over_half_the_leg)
{
    const Vector3p origin{0, 0, -20};
    for (const float end_speed : {2.0f, 3.0f, 4.0f}) {
        SCurve leg;
        leg.calculate_track(origin, origin + Vector3p{70, 0, 0}, 0.0f,
                            10.0f, 2.5f, 1.5f, 2.5f, 1.0f, 0.0f,
                            1.0f * M_PI / (2.0f * 0.2f), 1.0f);
        leg.set_destination_speed_max(end_speed);
        const LegPeak p = drive_leg(leg, origin);
        EXPECT_TRUE(p.finished);
        EXPECT_NEAR((float)p.final_pos.x, 70.0f, 0.026f) << "end speed " << end_speed;
        EXPECT_NEAR(p.final_vel.x, end_speed, 0.01f) << "end speed " << end_speed;
    }
}

// A deceleration must end at exactly the speed it was built for, not that speed plus rounding. A leftover speed at or above
// FLT_EPSILON is read back by the next rebuild as the end speed, and set_limits then built a slower deceleration from it.
// Built with -fsingle-precision-constant, so the positions are parsed from text to keep their precision.
TEST(SCurveTrack, end_speed_is_exact)
{
    // exact comparison, written without operator== because of -Werror=float-equal
    const auto same = [](float a, float b) { return !(a < b) && !(a > b); };
    const auto D = [](const char *s) { return strtod(s, nullptr); };

    // Copter-like limits, two speed changes in flight
    {
        SCurve leg;
        const Vector3p o{D("43.919134178744315"), D("79.678509886099491"), D("9.3472712559428022")};
        const Vector3p d{D("57.572972257399798"), D("79.19995664888387"), D("5.7281734056564")};
        leg.calculate_track(o, d, 0.0f, 2.54898977f, 3.77411056f, 0.266805112f, 0.26658535f, 0.263412654f, 0.26658535f, 37.8979568f, 5.52082872f);
        (void)leg.set_origin_speed_max(1.76666296f);
        {
            // fly the leg for 0.538603723 s in one step
            SCurve prev, next;
            prev.init();
            next.init();
            Vector3p pos = o;
            Vector3f vel, accel;
            IGNORE_RETURN(leg.advance_target_along_track(prev, next, 2.0f, 2.0f, false, 0.538603723f, pos, vel, accel));
        }
        leg.set_speed_max(0.951031685f, 1.408126f, 0.0995453671f);
        leg.set_speed_max(0.365971208f, 0.541867912f, 0.0383065417f);
        const LegPeak r = drive_leg(leg, o);
        EXPECT_TRUE(r.finished);
        EXPECT_TRUE(same(r.final_vel.length(), 0.0f)) << r.final_vel.length();
    }

    // Rover-like limits rebuilt by set_limits
    {
        SCurve leg;
        const Vector3p o{D("23.364666539583332"), D("11.805637979502926"), D("1.3774012258180846")};
        const Vector3p d{D("52.039745422494576"), D("162.40600123338879"), D("1.3774012258180846")};
        leg.calculate_track(o, d, -1.32064068f, 11.8814688f, 1.0f, 1.0f, 2.25298285f, 1.0f, 2.25298285f, 15.0f, 0.189074069f);
        (void)leg.set_origin_speed_max(6.77859306f);
        EXPECT_TRUE(leg.set_limits(23.4002304f, 1.0f, 1.0f, 3.84185433f, 1.0f, 2.25298285f, 37.7397079f, 0.0713034794f));
        const LegPeak r = drive_leg(leg, o);
        EXPECT_TRUE(r.finished);
        EXPECT_TRUE(same(r.final_vel.length(), 0.0f)) << r.final_vel.length();
    }

    // set_origin_speed_max rebuilds the deceleration to rest, and set_limits must then match a leg built afresh
    {
        const Vector3p o{D("67.522837144070536"), D("2.3853601168310923"), D("1.9226049282256297")};
        const Vector3p d{D("299.45881435829295"), D("169.53398665828192"), D("1.9226049282256297")};
        SCurve leg;
        leg.calculate_track(o, d, 0.660789609f, 4.37520075f, 0.491488934f, 0.837170303f, 8.81429005f, 3.98010612f, 8.81429005f, 16.6979694f, 7.23654795f);
        const float origin_speed = leg.set_origin_speed_max(2.79468346f);
        SCurve copy = leg;
        const LegPeak r = drive_leg(copy, o);
        EXPECT_TRUE(r.finished);
        EXPECT_TRUE(same(r.final_vel.length(), 0.0f)) << r.final_vel.length();

        EXPECT_TRUE(leg.set_limits(7.97012711f, 0.491488934f, 0.837170303f, 22.3665962f, 3.98010612f, 8.81429005f, 7.32093239f, 12.8396845f));
        SCurve fresh;
        fresh.calculate_track(o, d, 0.660789609f, 7.97012711f, 0.491488934f, 0.837170303f, 22.3665962f, 3.98010612f, 8.81429005f, 7.32093239f, 12.8396845f);
        (void)fresh.set_origin_speed_max(origin_speed);
        uint32_t steps_leg = 0, steps_fresh = 0;
        for (SCurve *s : {&leg, &fresh}) {
            SCurve prev, next;
            prev.init();
            next.init();
            Vector3p pos;
            Vector3f vel, accel;
            uint32_t &steps = (s == &leg) ? steps_leg : steps_fresh;
            bool done = false;
            while (!done && steps < MAX_DRIVE_ITERS) {
                pos = o;
                done = s->advance_target_along_track(prev, next, 2.0f, 2.0f, false, 0.0025f, pos, vel, accel);
                steps++;
            }
        }
        EXPECT_EQ(steps_leg, steps_fresh);
    }

    // end speeds along the x axis at the Copter defaults, each slowed to within the length of the leg
    const Vector3p origin{0, 0, -20};
    for (const float length : {100.0f, 250.0f}) {
        for (const float end_speed : {0.37f, 1.3f, 2.9f, 4.1f, 6.7f, 9.3f}) {
            SCurve leg;
            leg.calculate_track(origin, origin + Vector3p{length, 0, 0}, 0.0f,
                                10.0f, 2.5f, 1.5f, 2.5f, 1.0f, 0.0f,
                                1.0f * M_PI / (2.0f * 0.2f), 1.0f);
            (void)leg.set_origin_speed_max(3.3f);
            leg.set_destination_speed_max(end_speed);
            const LegPeak r = drive_leg(leg, origin);
            EXPECT_TRUE(r.finished);
            EXPECT_TRUE(same(r.final_vel.x, end_speed)) << "length " << length << " end speed " << end_speed << " ended at " << r.final_vel.x;
        }
    }
}

// A leg into a spline ends at speed. With 20 m left there is no room to slow to 1 m/s at the Copter defaults, and the leg
// must still finish at its destination without an internal error.
TEST(SCurveTrack, late_speed_change_ends_at_destination)
{
    const Vector3p origin{0, 0, -20};
    SCurve leg;
    leg.calculate_track(origin, origin + Vector3p{50, 0, 0}, 0.0f,
                        10.0f, 2.5f, 1.5f, 2.5f, 1.0f, 0.0f,
                        1.0f * M_PI / (2.0f * 0.2f), 1.0f);
    leg.set_destination_speed_max(10.0f);

    SCurve prev, next;
    prev.init();
    next.init();
    Vector3p pos = origin;
    Vector3f vel, accel;
    for (uint32_t i = 0; i < MAX_DRIVE_ITERS && pos.x < 30.0f; i++) {
        pos = origin;
        IGNORE_RETURN(leg.advance_target_along_track(prev, next, 2.0f, 2.0f, false, 0.0025f, pos, vel, accel));
    }
    leg.set_speed_max(1.0f, 2.5f, 1.5f);

    const LegPeak p = drive_leg(leg, origin);
    EXPECT_TRUE(p.finished);
    EXPECT_NEAR((float)p.final_pos.x, 50.0f, 0.026f);
}

// set_speed_max on a started 100 m leg at the Copter defaults ending at its 10 m/s cruise, as before a spline. It must end
// at the destination: at the new speed if that fits, else at its old end speed.
TEST(SCurveTrack, set_speed_max_ends_at_destination)
{
    const float speed_xy = 10.0f, speed_up = 2.5f, speed_down = 1.5f;
    const float accel_xy = 2.5f, accel_z = 1.0f;
    const float jerk_max = 1.0f, snap_max = jerk_max * M_PI / (2.0f * 0.2f);
    const float length = 100.0f;
    const Vector3p origin{0, 0, -20};
    const float dt = 0.0025f;

    const struct {
        float new_speed;    // speed limit set during the leg
        float dist_left;    // distance left when the new speed limit is set
        float end_speed;    // expected speed at the destination
    } cases[] = {
        { 5.0f, 50.0f,  5.0f },
        { 5.0f, 40.0f,  5.0f },
        { 5.0f, 35.0f, 10.0f },     // slowing to 5 m/s needs 35.1 m, so the old end speed is kept
        { 5.0f, 30.0f, 10.0f },
        { 1.0f, 35.0f,  1.0f },
        { 1.0f, 30.0f, 10.0f },
    };

    for (const auto &c : cases) {
        SCurve leg, prev, next;
        prev.init();
        next.init();
        leg.calculate_track(origin, origin + Vector3p{length, 0, 0}, 0.0f,
                            speed_xy, speed_up, speed_down,
                            accel_xy, accel_z, 0.0f,
                            snap_max, jerk_max);
        leg.set_destination_speed_max(speed_xy);

        bool changed = false, done = false;
        Vector3p pos;
        Vector3f vel, accel;
        for (uint32_t i = 0; i < MAX_DRIVE_ITERS && !done; i++) {
            pos = origin;
            vel.zero();
            accel.zero();
            done = leg.advance_target_along_track(prev, next, 2.0f, 5.0f, true, dt, pos, vel, accel);
            if (!changed && (float)(pos.x - origin.x) >= length - c.dist_left) {
                leg.set_speed_max(c.new_speed, speed_up, speed_down);
                changed = true;
            }
        }
        EXPECT_TRUE(done) << "new speed " << c.new_speed << " left " << c.dist_left;
        EXPECT_NEAR((float)(pos.x - origin.x), length, 0.01f) << "new speed " << c.new_speed << " left " << c.dist_left;
        EXPECT_NEAR(vel.length(), c.end_speed, 0.01f) << "new speed " << c.new_speed << " left " << c.dist_left;
    }
}

// set_speed_max cutting a 100 m leg at the Copter defaults to 9.9 m/s with 15 m of its 10 m/s cruise left. The cut needs
// about 8 m, so the leg must cruise at 9.9 m/s before its deceleration and still end at its destination at rest.
TEST(SCurveTrack, set_speed_max_small_cut_short_cruise)
{
    const float speed_xy = 10.0f, speed_up = 2.5f, speed_down = 1.5f;
    const float accel_xy = 2.5f, accel_z = 1.0f;
    const float jerk_max = 1.0f, snap_max = jerk_max * M_PI / (2.0f * 0.2f);
    const float length = 100.0f, new_speed = 9.9f;
    const float pos_cut = 51.5f;    // the deceleration to rest needs 33.5 m, so 15 m of cruise are left here
    const float pos_check = 64.0f;  // after the cut and before the deceleration
    const Vector3p origin{0, 0, -20};
    const float dt = 0.0025f;

    SCurve leg, prev, next;
    prev.init();
    next.init();
    leg.calculate_track(origin, origin + Vector3p{length, 0, 0}, 0.0f,
                        speed_xy, speed_up, speed_down,
                        accel_xy, accel_z, 0.0f,
                        snap_max, jerk_max);

    bool cut = false, checked = false, done = false;
    Vector3p pos;
    Vector3f vel, accel;
    for (uint32_t i = 0; i < MAX_DRIVE_ITERS && !done; i++) {
        pos = origin;
        vel.zero();
        accel.zero();
        done = leg.advance_target_along_track(prev, next, 2.0f, 5.0f, false, dt, pos, vel, accel);
        const float flown = (float)(pos.x - origin.x);
        if (!cut && (flown >= pos_cut)) {
            leg.set_speed_max(new_speed, speed_up, speed_down);
            cut = true;
        }
        if (!checked && (flown >= pos_check)) {
            EXPECT_NEAR(vel.length(), new_speed, 0.01f);
            checked = true;
        }
    }
    EXPECT_TRUE(checked);
    EXPECT_TRUE(done);
    EXPECT_NEAR((float)(pos.x - origin.x), length, 0.001f);
    EXPECT_NEAR(vel.length(), 0.0f, 0.01f);
}

// speed changes during a leg at the Copter defaults, where stopping from 10 m/s needs 33.5 m. The leg must end at its
// destination, the target must not step, and a change that does not fit must leave the path as it was.
TEST(SCurveTrack, set_speed_max_fits_the_leg)
{
    const float speed_xy = 10.0f, speed_up = 2.5f, speed_down = 1.5f;
    const float accel_xy = 2.5f, accel_z = 1.0f;
    const float jerk_max = 1.0f, snap_max = jerk_max * M_PI / (2.0f * 0.2f);
    const Vector3p origin{0, 0, -20};
    const float dt = 0.0025f;

    struct Case {
        float length;       // leg length
        float end_speed;    // speed asked for at the destination
        float pos1, speed1; // position and new limit of the first change
        float pos2, speed2; // and of the second
        float pos_check;    // position where the speed is checked, zero for no check
        float speed_check;  // expected speed there
    };
    const auto fly = [&](const Case &c) {
        SCurve leg, prev, next;
        prev.init();
        next.init();
        leg.calculate_track(origin, origin + Vector3p{c.length, 0, 0}, 0.0f,
                            speed_xy, speed_up, speed_down,
                            accel_xy, accel_z, 0.0f,
                            snap_max, jerk_max);
        leg.set_destination_speed_max(c.end_speed);

        uint8_t changes = 0;
        bool checked = is_zero(c.pos_check), done = false;
        float x = 0.0f, v = 0.0f, max_pos_step = 0.0f, max_speed_step = 0.0f;
        for (uint32_t i = 0; i < MAX_DRIVE_ITERS && !done; i++) {
            Vector3p pos = origin;
            Vector3f vel, accel;
            done = leg.advance_target_along_track(prev, next, 2.0f, 5.0f, false, dt, pos, vel, accel);
            const float x_new = (float)(pos.x - origin.x);
            if (!done) {
                // the last step is cut short by the end of the leg
                max_pos_step = MAX(max_pos_step, fabsf(x_new - x - vel.x * dt));
            }
            max_speed_step = MAX(max_speed_step, fabsf(vel.x - v));
            x = x_new;
            v = vel.x;
            if (changes == 0 && x >= c.pos1) {
                leg.set_speed_max(c.speed1, speed_up, speed_down);
                changes++;
            } else if (changes == 1 && x >= c.pos2) {
                leg.set_speed_max(c.speed2, speed_up, speed_down);
                changes++;
            }
            if (!checked && x >= c.pos_check) {
                EXPECT_NEAR(v, c.speed_check, 0.01f) << "length " << c.length << " speeds " << c.speed1 << " " << c.speed2;
                checked = true;
            }
        }
        EXPECT_TRUE(done && checked) << "length " << c.length << " end speed " << c.end_speed << " speeds " << c.speed1 << " " << c.speed2;
        // a leg that ends at speed finishes within one step of its destination
        EXPECT_NEAR(x, c.length, is_zero(c.end_speed) ? 0.001f : v * dt + 0.001f) << "length " << c.length << " end speed " << c.end_speed << " speeds " << c.speed1 << " " << c.speed2;
        EXPECT_LT(max_pos_step, 0.001f) << "length " << c.length << " end speed " << c.end_speed << " speeds " << c.speed1 << " " << c.speed2;
        EXPECT_LT(max_speed_step, accel_xy * dt * 1.01f) << "length " << c.length << " end speed " << c.end_speed << " speeds " << c.speed1 << " " << c.speed2;
    };

    // with 20 m of cruise left, slowing to 5 m/s needs 35.1 m and stopping from there 11.7 m, which fit in the 53.5 m left
    fly({100.0f, 0.0f, 46.5f, 5.0f, 200.0f, 0.0f, 85.0f, 5.0f});
    // the change to 3 m/s waits for the end of the acceleration. The change to 8 m/s needs 84.4 m, so the first is kept
    fly({79.5f, 0.0f, 22.0f, 3.0f, 27.0f, 8.0f, 72.0f, 3.0f});
    // the change back to the speed the leg accelerates to removes the waiting change
    fly({100.0f, 0.0f, 22.0f, 3.0f, 27.0f, 10.0f, 50.0f, 10.0f});
    // the change to 3 m/s does not fit before the spline, but it still cancels the waiting change to 12 m/s
    fly({68.0f, 10.0f, 12.0f, 12.0f, 13.0f, 3.0f, 50.0f, 10.0f});

    // legs that end at speed, including those too short to slow to it
    for (const float length : {20.0f, 40.0f, 50.0f, 67.0f, 120.0f}) {
        for (const float end_speed : {0.0f, 1.0f, 3.6f, 10.0f}) {
            for (const float speed1 : {2.0f, 5.0f, 15.0f}) {
                for (const float speed2 : {3.0f, 8.0f, 20.0f}) {
                    for (const float part : {0.05f, 0.3f, 0.6f, 0.9f}) {
                        fly({length, end_speed, part * length, speed1, (part + 0.08f) * length, speed2, 0.0f, 0.0f});
                    }
                }
            }
        }
    }
}

// A stop asked for while a speed change waits for the end of the acceleration, as Dijkstra's avoidance can on a leg into a
// spline, at the Copter defaults. The leg must end at its destination, and be no slower than a leg that was always going to stop.
TEST(SCurveTrack, stop_while_speed_change_waits)
{
    const float speed_xy = 8.0f, speed_up = 2.5f, speed_down = 1.5f;
    const float jerk_max = 1.0f, snap_max = jerk_max * M_PI / (2.0f * 0.2f);
    const Vector3p origin{0, 0, -20};

    for (const float length : {30.0f, 40.0f, 50.0f, 60.0f, 80.0f, 100.0f, 120.0f}) {
        for (const float new_speed : {3.0f, 5.0f, 10.0f, 12.0f}) {
            // the first leg ends at speed until the stop is asked for, the second always ends at rest
            SCurve legs[2], prev, next;
            prev.init();
            next.init();
            for (SCurve &leg : legs) {
                leg.calculate_track(origin, origin + Vector3p{length, 0, 0}, 0.0f,
                                    speed_xy, speed_up, speed_down,
                                    2.5f, 1.0f, 0.0f,
                                    snap_max, jerk_max);
            }
            legs[0].set_destination_speed_max(speed_xy);

            bool changed = false, stopped = false, done = false;
            float x = 0.0f, max_lag = 0.0f;
            for (uint32_t i = 0; i < MAX_DRIVE_ITERS && !done; i++) {
                Vector3p pos[2] {origin, origin};
                Vector3f vel, accel;
                done = legs[0].advance_target_along_track(prev, next, 2.0f, 5.0f, false, 0.0025f, pos[0], vel, accel);
                IGNORE_RETURN(legs[1].advance_target_along_track(prev, next, 2.0f, 5.0f, false, 0.0025f, pos[1], vel, accel));
                x = (float)(pos[0].x - origin.x);
                max_lag = MAX(max_lag, (float)(pos[1].x - pos[0].x));
                if (!changed && x >= 12.0f) {
                    for (SCurve &leg : legs) {
                        leg.set_speed_max(new_speed, speed_up, speed_down);
                    }
                    changed = true;
                }
                if (!stopped && x >= 13.0f) {
                    legs[0].set_destination_speed_max(0.0f);
                    stopped = true;
                }
            }
            EXPECT_TRUE(done && stopped) << "length " << length << " new speed " << new_speed;
            EXPECT_NEAR(x, length, 0.001f) << "length " << length << " new speed " << new_speed;
            EXPECT_LT(max_lag, 0.001f) << "length " << length << " new speed " << new_speed;
        }
    }
}

// At short jerk times the speed before the last segment of the deceleration, about 0.15 * Jm * tj^2, is below the rounding
// of the speeds that lead to it. It must not go negative, which fails the path check and leaves a leg of zero length.
TEST(SCurveTrack, short_jerk_time_keeps_the_leg)
{
    const Vector3p origin{0, 0, -20};
    const struct {
        float length, speed, accel, snap, jerk, end_speed;
    } cases[] = {
        {229.556915f, 11.1405869f, 0.97537744f, 39.7616959f, 0.14228864f, 0.0f},
        {134.473923f, 13.698967f, 0.703397274f, 31.285265f, 0.141632318f, 0.0f},
        {779.187195f, 21.3199081f, 0.570448399f, 31.6322536f, 0.13322632f, 2.0293653f},
    };
    for (const auto &c : cases) {
        SCurve leg;
        leg.calculate_track(origin, origin + Vector3p{c.length, 0, 0}, 0.0f,
                            c.speed, 2.5f, 1.5f, c.accel, 1.0f, c.accel,
                            c.snap, c.jerk);
        leg.set_destination_speed_max(c.end_speed);
        const LegPeak r = drive_leg(leg, origin);
        EXPECT_TRUE(r.finished);
        EXPECT_NEAR((float)(r.final_pos.x - origin.x), c.length, c.end_speed * 0.0025f + 0.001f) << "length " << c.length;
    }
}

// A climbing arc must take its speed limit from the path it actually flies (the arc
// length), not the shorter chord. This 180-degree arc of radius 20 m spans ~62.8 m
// horizontally but only 40 m of chord; combined with a 10 m altitude change and a
// tight 1 m/s vertical limit, the chord basis would wrongly throttle the leg to
// ~4.1 m/s. Using the arc length lets it reach the full 5 m/s horizontal speed while
// the vertical rate stays within its limit.
TEST(SCurveTrack, climbing_arc_limit_from_arc_length)
{
    const Vector3p origin{20, 0, -50};
    const Vector3p dest{-20, 0, -40};   // 40 m chord, 10 m altitude change
    const float speed_xy = 5.0f, speed_up = 1.0f, speed_down = 1.0f;

    SCurve leg;
    leg.calculate_track(origin, dest, M_PI,
                        speed_xy, speed_up, speed_down,
                        2.0f, 2.0f, 2.0f,   // accel xy, z, corner
                        60.0f, 10.0f);      // snap, jerk

    const LegPeak p = drive_leg(leg, origin);
    EXPECT_TRUE(p.finished);

    // reaches the full horizontal budget (the chord basis would cap it near 4.1 m/s)
    EXPECT_NEAR(p.speed_xy, speed_xy, 0.15f);
    // vertical rate stays within its limit
    EXPECT_LE(p.speed_z, speed_down + 0.02f);
}

// The direction of travel at the destination must be the direction the leg is flown in at its end, with the length of the
// path: the origin to destination vector of a straight leg and the end tangent of an arc, in both directions of turn,
// beyond a half circle and with a climb.
TEST(SCurveTrack, destination_direction)
{
    const Vector3p origin{5, -3, -20};
    const Vector3f delta_ne{30.0f, 12.0f, 0.0f};
    for (const float angle_deg : {0.0f, 30.0f, -30.0f, 90.0f, -90.0f, 180.0f, -180.0f, 270.0f, -270.0f}) {
        for (const float climb_d : {0.0f, 10.0f, -10.0f}) {
            const Vector3f delta = delta_ne + Vector3f{0.0f, 0.0f, climb_d};
            SCurve leg;
            leg.calculate_track(origin, origin + delta.topostype(), radians(angle_deg),
                                5.0f, 2.5f, 1.5f, 2.5f, 1.0f, 5.0f, 60.0f, 10.0f);
            // end at speed so that the last velocity has a direction
            leg.set_destination_speed_max(1.0f);
            const LegPeak r = drive_leg(leg, origin);
            EXPECT_TRUE(r.finished);

            const Vector3f direction = leg.get_destination_direction();
            EXPECT_LT((direction.normalized() - r.final_vel.normalized()).length(), 1.0e-3f) << "angle " << angle_deg << " climb " << climb_d;

            // arc length from the chord and the angle
            const float angle = radians(fabsf(angle_deg));
            const float length_ne = is_zero(angle) ? delta.xy().length() : angle * delta.xy().length() / (2.0f * sinf(0.5f * angle));
            EXPECT_NEAR(direction.length(), norm(length_ne, climb_d), 1.0e-3f) << "angle " << angle_deg << " climb " << climb_d;
        }
    }
}

// The projected velocity must equal the derivative of the projected position, including for a
// climbing arc. Regression: the arc velocity/acceleration previously used a unit horizontal tangent
// where the horizontal fraction arc.length_ne/seg_length was required, tilting a climbing arc's
// reported velocity too far toward horizontal (and inflating the centripetal term).
TEST(SCurveTrack, arc_velocity_matches_position_derivative)
{
    const Vector3p origin{20, 0, -50};
    const Vector3p dest{0, 20, -20};   // 90-degree arc, radius 20 (~31.4 m arc), climbing 30 m
    SCurve leg;
    leg.calculate_track(origin, dest, M_PI_2,
                        10.0f, 5.0f, 5.0f, 3.0f, 3.0f, 3.0f, 60.0f, 10.0f);

    SCurve prev, next;
    prev.init();
    next.init();
    const float dt = 0.0025f;
    Vector3p pos, pos_prev;
    Vector3f vel, accel;
    bool have_prev = false;
    float max_err = 0.0f;
    for (uint32_t i = 0; i < MAX_DRIVE_ITERS; i++) {
        pos = origin;
        vel.zero();
        accel.zero();
        const bool done = leg.advance_target_along_track(prev, next, 2.0f, 2.0f, false, dt, pos, vel, accel);
        if (have_prev && vel.length() > 3.0f) {
            const Vector3f fd = (pos - pos_prev).tofloat() / dt;   // derivative of the reported position
            max_err = MAX(max_err, (fd - vel).length());
        }
        pos_prev = pos;
        have_prev = true;
        if (done) {
            break;
        }
    }
    // finite difference matches the reported velocity to O(dt); a large gap means the reported
    // velocity is not tangent to the path actually flown
    EXPECT_LT(max_err, 0.05f);
}

// ---------------------------------------------------------------------------
// calculate_circle_track: full-circle / multi-turn arc geometry
// ---------------------------------------------------------------------------

// result of driving one circle leg to completion, sampling the target path
struct CircleResult {
    float max_radius_err;   // largest deviation of the target from radius R
    float peak_speed_ne;    // largest horizontal target speed (what the centripetal clamp bounds)
    Vector3p final_pos;     // target position at completion
    float first_east;       // east position ~1 s after start (direction check)
    bool finished;          // leg reported completion
};

// build a circle leg and advance it to completion, exactly as AC_WPNav drives a leg
static CircleResult run_circle(const Vector3p &origin, const Vector2f &center,
                               float total_angle_rad, float climb_d_m,
                               float speed_xy, float accel_c)
{
    SCurve prev, leg, next;
    prev.init();
    next.init();
    leg.calculate_circle_track(origin, center, total_angle_rad, climb_d_m,
                               speed_xy, 3.0f, 2.0f,   // speed xy, up, down
                               2.0f, 2.0f, accel_c,    // accel xy, z, corner
                               60.0f, 10.0f);          // snap, jerk

    const float R = (center - origin.xy().tofloat()).length();
    const float dt = 0.0025f;

    CircleResult r {};
    Vector3p pos;
    Vector3f vel, accel;
    bool done = false;
    for (uint32_t i = 0; i < MAX_DRIVE_ITERS && !done; i++) {
        // target_pos must be reset to the leg origin before each advance (see AC_WPNav)
        pos = origin;
        vel.zero();
        accel.zero();
        done = leg.advance_target_along_track(prev, next, 2.0f, accel_c, false, dt, pos, vel, accel);
        r.max_radius_err = MAX(r.max_radius_err, fabsf((pos.xy().tofloat() - center).length() - R));
        r.peak_speed_ne = MAX(r.peak_speed_ne, vel.xy().length());
        if (i == 400) {
            r.first_east = pos.y;
        }
    }
    r.final_pos = pos;
    r.finished = done;
    return r;
}

TEST(SCurveCircle, geometry)
{
    const Vector3p origin{10, 0, -50};   // 10 m north of center, 50 m up
    const Vector2f center{0, 0};
    const float R = 10.0f;
    const float accel_c = 2.0f;
    // horizontal speed is clamped so centripetal accel v^2/R stays within accel_c
    const float vmax_expect = MIN(5.0f, safe_sqrt(accel_c * R));

    struct Case { const char *name; float turns; float climb; };
    const Case cases[] = {
        {"full_cw",    1.0f,   0.0f},
        {"half_cw",    0.5f,   0.0f},
        {"multi_cw",   3.5f,   0.0f},
        {"climb_cw",   2.0f,  -5.0f},
        {"full_ccw",  -1.0f,   0.0f},
        {"multi_ccw", -2.5f,   0.0f},
    };

    for (const auto &c : cases) {
        const float angle = c.turns * M_2PI;
        const CircleResult r = run_circle(origin, center, angle, c.climb, 5.0f, accel_c);

        EXPECT_TRUE(r.finished) << c.name;

        // target never leaves the circle
        EXPECT_LT(r.max_radius_err, 0.05f) << "radius drift: " << c.name
            << " err=" << r.max_radius_err;

        // never exceeds the clamped speed (verifies the centripetal limit)
        EXPECT_LE(r.peak_speed_ne, vmax_expect + 0.05f) << "overspeed: " << c.name
            << " peak=" << r.peak_speed_ne;

        // reaches the commanded net climb
        EXPECT_NEAR((float)r.final_pos.z, (float)origin.z + c.climb, 0.10f) << "climb: " << c.name;

        // NE endpoint matches the swept angle applied to the entry offset
        Vector2f rel = origin.xy().tofloat() - center;
        rel.rotate(angle);
        const Vector2f end_expect = center + rel;
        EXPECT_NEAR((float)r.final_pos.x, end_expect.x, 0.15f) << "end north: " << c.name;
        EXPECT_NEAR((float)r.final_pos.y, end_expect.y, 0.15f) << "end east: " << c.name;

        // direction: positive angle sweeps toward +east, negative toward -east
        if (angle > 0) {
            EXPECT_GT(r.first_east, 0.0f) << "expected CW: " << c.name;
        } else {
            EXPECT_LT(r.first_east, 0.0f) << "expected CCW: " << c.name;
        }
    }
}

// Regression test: AC_WPNav's corner-blending mechanism used to corrupt the position target of
// the leg immediately following a fractional-turn circle. This replicates exactly what
// AC_WPNav does when a plain WP leg follows a circle leg: the finished circle is preserved as
// the new leg's _scurve_prev_leg for corner blending (see AC_WPNav::set_wp_destination_NED_m),
// and advance_target_along_track() unconditionally calls prev_leg.move_to_pos_vel_accel() every
// tick, which subtracts get_origin_to_destination() to cancel a finished leg's contribution
// to zero.
TEST(SCurveCircle, prev_leg_handoff)
{
    const Vector3p O{10, 0, -50};
    const Vector2f center{0, 0};
    const float turns = 0.5f;          // fractional turns -> destination != origin

    SCurve circle;
    circle.calculate_circle_track(O, center, turns * M_2PI, 0.0f,
                                  5.0f, 3.0f, 2.0f,
                                  2.0f, 2.0f, 2.0f,
                                  60.0f, 10.0f);

    // drive the circle leg to completion (mirrors run_circle() above)
    {
        SCurve prev, next;
        prev.init();
        next.init();
        Vector3p pos;
        Vector3f vel, accel;
        bool done = false;
        for (uint32_t i = 0; i < MAX_DRIVE_ITERS && !done; i++) {
            pos = O;
            vel.zero();
            accel.zero();
            done = circle.advance_target_along_track(prev, next, 2.0f, 2.0f, false, 0.0025f, pos, vel, accel);
        }
        ASSERT_TRUE(done);
    }

    // the orbit destination (AC_WPNav derives this from the leg's get_origin_to_destination();
    // computed independently here from the endpoint rotation so the test does not trust
    // seg_delta)
    Vector2f origin_to_end_ne = O.xy().tofloat() - center;
    origin_to_end_ne.rotate(turns * M_2PI);
    const Vector3p D(center.x + origin_to_end_ne.x, center.y + origin_to_end_ne.y, O.z);

    // new leg: origin = D (AC_WPNav sets _origin_ned_m = _destination_ned_m), a straight hop north
    SCurve new_leg;
    new_leg.calculate_track(D, D + Vector3p(20, 0, 0), 0.0f,
                            5.0f, 3.0f, 2.0f,
                            2.0f, 2.0f, 2.0f,
                            60.0f, 10.0f);

    // AC_WPNav preserves the finished circle as _scurve_prev_leg for the new leg
    SCurve scurve_next_leg;
    scurve_next_leg.init();

    Vector3p target_pos = D;
    Vector3f target_vel, target_accel;
    // one tick into a 20 m leg definitely isn't finished; this also exercises the return value
    EXPECT_FALSE(new_leg.advance_target_along_track(circle, scurve_next_leg, 2.0f, 2.0f, false, 0.0025f, target_pos, target_vel, target_accel));

    // the first tick of the new leg must start at (essentially) its own origin D
    EXPECT_NEAR((float)target_pos.x, (float)D.x, 0.05f);
    EXPECT_NEAR((float)target_pos.y, (float)D.y, 0.05f);
    EXPECT_NEAR((float)target_pos.z, (float)D.z, 0.05f);
}

// set_limits() must reject zero-length paths (paths without full segment count)
TEST(SCurveSetLimits, rejects_zero_length)
{
    SCurve path, fresh;
    const Vector3p origin{0, 0, -50};
    const Vector3p dest{50, 0, -50};
    const float speed_xy = 5.0f, speed_up = 3.0f, speed_down = 2.0f;
    const float accel_xy = 2.0f, accel_z = 2.0f, accel_c = 2.0f;
    const float snap_max = 60.0f, jerk_max = 10.0f;

    // path with zero length (never calculated)
    path.init();
    EXPECT_FALSE(path.set_limits(speed_xy, speed_up, speed_down,
                                 accel_xy, accel_z, accel_c,
                                 snap_max, jerk_max))
        << "set_limits should reject zero-length path";

    // fresh path for comparison
    fresh.calculate_track(origin, dest, 0.0f, speed_xy, speed_up, speed_down,
                          accel_xy, accel_z, accel_c, snap_max, jerk_max);
    EXPECT_TRUE(fresh.finished() == false)
        << "fresh path should not be finished";
}

// set_limits() must reject paths that have already started (time > 0)
TEST(SCurveSetLimits, rejects_started_path)
{
    SCurve path, fresh;
    const Vector3p origin{0, 0, -50};
    const Vector3p dest{50, 0, -50};
    const float speed_xy = 5.0f, speed_up = 3.0f, speed_down = 2.0f;
    const float accel_xy = 2.0f, accel_z = 2.0f, accel_c = 2.0f;
    const float snap_max = 60.0f, jerk_max = 10.0f;

    // calculate initial path
    path.calculate_track(origin, dest, 0.0f, speed_xy, speed_up, speed_down,
                         accel_xy, accel_z, accel_c, snap_max, jerk_max);
    EXPECT_TRUE(path.finished() == false);

    // advance the path's internal time by one tick
    SCurve prev, next;
    prev.init();
    next.init();
    Vector3p pos = origin;
    Vector3f vel, accel;
    bool tick_finished = path.advance_target_along_track(prev, next, 2.0f, 2.0f, false, 0.0025f, pos, vel, accel);
    EXPECT_FALSE(tick_finished)
        << "single tick should not finish path";

    // set_limits should now reject because time > 0
    EXPECT_FALSE(path.set_limits(speed_xy, speed_up, speed_down,
                                 accel_xy, accel_z, accel_c,
                                 snap_max, jerk_max))
        << "set_limits should reject path after it has started";
}

// set_limits() with identical parameters should produce a path equivalent to calculate_track()
// when called on a fresh path (guard not triggered)
TEST(SCurveSetLimits, matches_calculate_track)
{
    const Vector3p origin{0, 0, -50};
    const Vector3p dest{50, 0, -50};
    const float speed_xy = 5.0f, speed_up = 3.0f, speed_down = 2.0f;
    const float accel_xy = 2.0f, accel_z = 2.0f, accel_c = 2.0f;
    const float snap_max = 60.0f, jerk_max = 10.0f;

    // path using calculate_track()
    SCurve fresh;
    fresh.calculate_track(origin, dest, 0.0f, speed_xy, speed_up, speed_down,
                          accel_xy, accel_z, accel_c, snap_max, jerk_max);

    // path using set_limits() after calculate_track()
    SCurve modified;
    modified.calculate_track(origin, dest, 0.0f, speed_xy, speed_up, speed_down,
                             accel_xy, accel_z, accel_c, snap_max, jerk_max);
    EXPECT_TRUE(modified.set_limits(speed_xy, speed_up, speed_down,
                                    accel_xy, accel_z, accel_c,
                                    snap_max, jerk_max))
        << "set_limits should succeed on fresh path";

    // drive both paths to completion and verify they produce the same peak speeds and position
    const LegPeak fresh_peak = drive_leg(fresh, origin);
    const LegPeak modified_peak = drive_leg(modified, origin);

    EXPECT_TRUE(fresh_peak.finished);
    EXPECT_TRUE(modified_peak.finished);
    EXPECT_NEAR(fresh_peak.speed_xy, modified_peak.speed_xy, 0.01f)
        << "peak horizontal speed mismatch";
    EXPECT_NEAR(fresh_peak.speed_z, modified_peak.speed_z, 0.01f)
        << "peak vertical speed mismatch";
    EXPECT_NEAR((float)fresh_peak.final_pos.x, (float)modified_peak.final_pos.x, 0.01f)
        << "final x position mismatch";
    EXPECT_NEAR((float)fresh_peak.final_pos.y, (float)modified_peak.final_pos.y, 0.01f)
        << "final y position mismatch";
    EXPECT_NEAR((float)fresh_peak.final_pos.z, (float)modified_peak.final_pos.z, 0.01f)
        << "final z position mismatch";
}

// set_limits() must allow changes to speed/accel/jerk when path hasn't started, and the
// resulting behavior should match a fresh calculate_track() with the new parameters
TEST(SCurveSetLimits, speed_increase_matches_calculate_track)
{
    const Vector3p origin{0, 0, -50};
    const Vector3p dest{50, 0, -50};
    const float speed_xy_initial = 2.0f, speed_up = 3.0f, speed_down = 2.0f;
    const float speed_xy_new = 5.0f;
    const float accel_xy = 2.0f, accel_z = 2.0f, accel_c = 2.0f;
    const float snap_max = 60.0f, jerk_max = 10.0f;

    // path with initial low speed, then set_limits() with higher speed
    SCurve modified;
    modified.calculate_track(origin, dest, 0.0f, speed_xy_initial, speed_up, speed_down,
                             accel_xy, accel_z, accel_c, snap_max, jerk_max);
    EXPECT_TRUE(modified.set_limits(speed_xy_new, speed_up, speed_down,
                                    accel_xy, accel_z, accel_c,
                                    snap_max, jerk_max))
        << "set_limits should succeed with new higher speed";

    // path with fresh calculate_track() using the new speed
    SCurve fresh;
    fresh.calculate_track(origin, dest, 0.0f, speed_xy_new, speed_up, speed_down,
                          accel_xy, accel_z, accel_c, snap_max, jerk_max);

    // drive both and verify they reach the new higher speed
    const LegPeak modified_peak = drive_leg(modified, origin);
    const LegPeak fresh_peak = drive_leg(fresh, origin);

    EXPECT_TRUE(modified_peak.finished);
    EXPECT_TRUE(fresh_peak.finished);
    EXPECT_NEAR(modified_peak.speed_xy, speed_xy_new, 0.1f)
        << "modified path should reach new speed";
    EXPECT_NEAR(fresh_peak.speed_xy, speed_xy_new, 0.1f)
        << "fresh path should reach new speed";
    EXPECT_NEAR(modified_peak.speed_xy, fresh_peak.speed_xy, 0.05f)
        << "modified and fresh peaks should match";
}

AP_GTEST_MAIN()
int hal = 0; //weirdly the build will fail without this
