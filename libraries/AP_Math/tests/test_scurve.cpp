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
//   C: At <= 0 (requires L < V0 approx, sign fix path)
//   D: At<Jm*tj, V0==0, solution=0
//   E: At<Jm*tj, V0==0, solution=2
//   F: At<Jm*tj, V0>0, solution=0
//   G: At<Jm*tj, V0>0, solution=2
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

    // ---- Path C: At <= 0 (sign fix) ----
    {"C1_just",   62.8319, 10, 5,    5,  10,  4.9,    0, 0, 0, 0, 0},
    {"C2_deep",   62.8319, 10, 8,    5,  10,  5,      0, 0, 0, 0, 0},
    {"C3_v3",     62.8319, 10, 3,    5,  10,  2.9,    0, 0, 0, 0, 0},
    {"C4_hiV0",   62.8319, 10, 9,    5,  10,  8,      0, 0, 0, 0, 0},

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
    {"F1_nearC",  62.8319, 10, 5,    5,  10,  5.1,    1.60006297f, 0.24999982f, 0, 0, 0},
    {"F2_mid",    62.8319, 10, 1,    5,  10,  1.5,    8.00002861f, 0.24999982f, 0, 0, 0},
    {"F3_v2",     62.8319, 10, 2,    5,  10,  2.3,    4.80003214f, 0.24999982f, 0, 0, 0},
    {"F4_amBind", 62.8319, 10, 0.5,  2,  10,  0.8,    4.80001593f, 0.24999982f, 0, 0, 0},

    // ---- Path G: At<Jm*tj, V0>0, solution=2 ----
    {"G1_deep",   62.8319, 10, 1,    2,  10,  50,     8.00000572f, 0.24999982f, 0, 4.00000000f, 0},
    {"G2_mod",    62.8319, 10, 0.5,  2,  10,  10,     8.00000572f, 0.24999982f, 0, 2.16227818f, 0},
    {"G3_nearF",  62.8319, 10, 2,    2,  10,  10,     8.00000572f, 0.24999982f, 0, 1.50000060f, 0},
    {"G4_loV0",   62.8319, 10, 0.1,  2,  10,  50,     8.00000572f, 0.24999982f, 0, 4.44999981f, 0},

    // ---- Path H: At>=Jm*tj, solution=5 ----
    {"H1_nearI",  62.8319, 10, 0,    5,  3.7, 100,    10.0f, 0.24999982f, 0.24598742f, 0, 0.24598742f},
    {"H2_mid",    62.8319, 10, 0,    5,  3.5, 100,    10.0f, 0.24999982f, 0.22966957f, 0, 0.22966957f},
    {"H3_shortL", 62.8319, 10, 0,    5,  10,  1.5,    10.0f, 0.24999982f, 0.12905994f, 0, 0.12905994f},
    {"H4_v0p",    62.8319, 10, 2,    5,  5.5, 100,    10.0f, 0.24999982f, 0.22966957f, 0, 0.22966957f},

    // ---- Path I: At>=Jm*tj, solution=7 ----
    {"I1_nearH",  62.8319, 10, 0,    5,  3.8, 100,    10.0f, 0.24999982f, 0.25000018f, 0.01000018f, 0.25000018f},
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

        // skip zero-output cases (paths B, C)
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

// return the target position and velocity of a leg at its current time without advancing it
static void leg_target_now(SCurve &leg, const Vector3p &origin, Vector3p &pos, Vector3f &vel)
{
    SCurve prev, next;
    prev.init();
    next.init();
    Vector3f accel;
    pos = origin;
    vel.zero();
    accel.zero();
    IGNORE_RETURN(leg.advance_target_along_track(prev, next, 2.0f, 2.0f, false, 0.0f, pos, vel, accel));
}

// A straight leg before a spline must end at the destination at or below the spline's origin speed
// (AC_WPNav::set_spline_destination_next_NED_m), or the target steps back at the handoff. These legs are
// too short to slow from their cruise, so the cruise is lowered before the leg starts, and a started leg keeps its path.
TEST(SCurveTrack, destination_speed_before_spline)
{
    // Copter defaults
    const float speed_xy = 10.0f, speed_up = 2.5f, speed_down = 1.5f;
    const float accel_xy = 2.5f, accel_z = 1.0f, accel_c = 5.0f;
    const float jerk_max = 1.0f, snap_max = jerk_max * M_PI / (2.0f * 0.2f);
    const Vector3p origin{0, 0, -20};
    const float dt = 0.0025f;

    const struct {
        float length;       // leg length
        float origin_speed; // speed at the origin
        float dest_speed;   // speed requested at the destination
        float time_flown;   // time flown along the leg before the destination speed is set
        bool stops;         // started, so the leg keeps its path, which stops
    } cases[] = {
        {  10.0f, 0.0f, 0.5f, 0.0f, false },
        {  20.0f, 0.0f, 0.5f, 0.0f, false },
        {  20.0f, 0.0f, 2.0f, 0.0f, false },
        {  50.0f, 0.0f, 0.5f, 0.0f, false },
        {  50.0f, 0.0f, 2.0f, 0.0f, false },
        { 100.0f, 0.0f, 2.0f, 0.0f, false },    // long enough to slow from the full speed
        {  20.0f, 3.0f, 2.0f, 0.0f, false },
        {  50.0f, 0.0f, 2.0f, 1.0f, true },     // acceleration rising
        {  20.0f, 0.0f, 2.0f, 3.0f, true },     // acceleration falling
    };

    for (const auto &c : cases) {
        SCurve leg;
        leg.calculate_track(origin, origin + Vector3p{c.length, 0, 0}, 0.0f,
                            speed_xy, speed_up, speed_down,
                            accel_xy, accel_z, accel_c,
                            snap_max, jerk_max);
        if (is_positive(c.origin_speed)) {
            leg.set_origin_speed_max(c.origin_speed);
        }

        // fly part of the leg
        SCurve prev, next;
        prev.init();
        next.init();
        const uint32_t steps = lrintf(c.time_flown / dt);
        for (uint32_t i = 0; i < steps; i++) {
            Vector3p pos = origin;
            Vector3f vel, accel;
            IGNORE_RETURN(leg.advance_target_along_track(prev, next, 2.0f, 2.0f, false, dt, pos, vel, accel));
        }

        // the part of the leg already flown must not change
        Vector3p pos_before, pos_after;
        Vector3f vel_before, vel_after;
        leg_target_now(leg, origin, pos_before, vel_before);
        leg.set_destination_speed_max(c.dest_speed);
        leg_target_now(leg, origin, pos_after, vel_after);
        EXPECT_NEAR((float)(pos_after - pos_before).length(), 0.0f, 0.001f) << "length " << c.length << " time " << c.time_flown;
        EXPECT_NEAR((vel_after - vel_before).length(), 0.0f, 0.001f) << "length " << c.length << " time " << c.time_flown;

        const LegPeak p = drive_leg(leg, origin);
        EXPECT_TRUE(p.finished);
        EXPECT_NEAR((float)p.final_pos.x, c.length, 0.02f) << "length " << c.length << " dest speed " << c.dest_speed << " time " << c.time_flown;
        EXPECT_NEAR(p.final_vel.length(), c.stops ? 0.0f : c.dest_speed, 0.01f) << "length " << c.length << " dest speed " << c.dest_speed << " time " << c.time_flown;
    }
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

// set_speed_max raising the limit at the last moment before the deceleration starts, at Rover limits (AR_WPNav passes a
// fixed snap of 15 m/s^4). The room left for the deceleration is the difference of two positions far along the leg. On
// these legs rounding makes it a little shorter than the deceleration the leg already holds, which must still fit, so the
// leg ends at its destination at rest.
TEST(SCurveTrack, set_speed_max_at_deceleration_start)
{
    const float snap = 15.0f;
    const Vector3p origin{0, 0, 0};

    const struct {
        float speed;    // cruise speed
        float accel;    // acceleration and jerk limit
        float length;   // leg length
    } cases[] = {
        { 0.24f, 0.25f,  90.0f },
        { 0.31f, 0.82f, 289.5f },
        { 0.38f, 0.42f, 348.3f },
        { 0.59f, 0.56f, 260.7f },
        { 0.64f, 0.38f, 313.1f },
        { 0.65f, 0.91f, 326.6f },
    };

    for (const auto &c : cases) {
        // the deceleration starts once the acceleration and the cruise are flown, and the acceleration from rest covers
        // half its time at the cruise speed. This time and the leg's own differ by a few float steps of rounding, so the
        // call is made at each of the 16 float times around it
        float Jm, tj, t2, t4, t6;
        SCurve::calculate_path(snap, c.accel, 0.0f, c.accel, c.speed, c.length * 0.5f, Jm, tj, t2, t4, t6);
        const float t_accel = 4.0f * tj + t2 + t4 + t6;
        float t_call = t_accel + (c.length - c.speed * t_accel) / c.speed;
        for (uint8_t i = 0; i < 8; i++) {
            t_call = nextafterf(t_call, 0.0f);
        }

        for (uint8_t i = 0; i < 16; i++) {
            SCurve leg, prev, next;
            prev.init();
            next.init();
            leg.calculate_track(origin, origin + Vector3p{c.length, 0, 0}, 0.0f,
                                c.speed, 2.5f, 1.5f, c.accel, 1.0f, c.accel,
                                snap, c.accel);

            Vector3p pos = origin;
            Vector3f vel, acc;
            IGNORE_RETURN(leg.advance_target_along_track(prev, next, 2.0f, 5.0f, false, t_call, pos, vel, acc));
            leg.set_speed_max(c.speed * 1.5f, 2.5f, 1.5f);

            const LegPeak r = drive_leg(leg, origin);
            EXPECT_TRUE(r.finished) << "length " << c.length << " time " << t_call;
            EXPECT_NEAR((float)(r.final_pos.x - origin.x), c.length, 0.001f) << "length " << c.length << " time " << t_call;
            EXPECT_NEAR(r.final_vel.length(), 0.0f, 0.01f) << "length " << c.length << " time " << t_call;

            t_call = nextafterf(t_call, INFINITY);
        }
    }
}

// set_destination_speed_max during a 100 m leg at the Copter defaults, as AC_WPNav::force_stop_at_next_wp can call it at
// any point. The target must not move: in the cruise the deceleration starts no earlier than the target, so a leg without
// room for the new end speed keeps its own, and a deceleration that has started keeps the end speed it was built with.
TEST(SCurveTrack, destination_speed_in_flight)
{
    const float speed_xy = 10.0f, speed_up = 2.5f, speed_down = 1.5f;
    const float accel_xy = 2.5f, accel_z = 1.0f, accel_c = 5.0f;
    const float jerk_max = 1.0f, snap_max = jerk_max * M_PI / (2.0f * 0.2f);
    const float length = 100.0f;
    const Vector3p origin{0, 0, -20};
    const float dt = 0.0025f;

    const struct {
        float built_end_speed;  // end speed the leg is built with
        float dist_flown;       // distance flown when the destination speed is set
        float dest_speed;       // speed requested at the destination
        float end_speed;        // expected speed at the destination
    } cases[] = {
        { 10.0f, 80.0f, 0.0f, 10.0f },  // cruising before a spline with 20 m left, where a stop needs 33.5 m
        {  0.0f, 75.0f, 5.0f,  0.0f },  // the deceleration to rest started at 66.5 m
    };

    for (const auto &c : cases) {
        SCurve leg;
        leg.calculate_track(origin, origin + Vector3p{length, 0, 0}, 0.0f,
                            speed_xy, speed_up, speed_down,
                            accel_xy, accel_z, accel_c,
                            snap_max, jerk_max);
        if (is_positive(c.built_end_speed)) {
            leg.set_destination_speed_max(c.built_end_speed);
        }

        // fly the leg to the given distance
        SCurve prev, next;
        prev.init();
        next.init();
        for (uint32_t i = 0; i < MAX_DRIVE_ITERS; i++) {
            Vector3p pos = origin;
            Vector3f vel, accel;
            IGNORE_RETURN(leg.advance_target_along_track(prev, next, 2.0f, 2.0f, false, dt, pos, vel, accel));
            if ((float)(pos.x - origin.x) >= c.dist_flown) {
                break;
            }
        }

        // the target must not move
        Vector3p pos_before, pos_after;
        Vector3f vel_before, vel_after;
        leg_target_now(leg, origin, pos_before, vel_before);
        leg.set_destination_speed_max(c.dest_speed);
        leg_target_now(leg, origin, pos_after, vel_after);
        EXPECT_NEAR((float)(pos_after - pos_before).length(), 0.0f, 0.001f) << "flown " << c.dist_flown;
        EXPECT_NEAR((vel_after - vel_before).length(), 0.0f, 0.001f) << "flown " << c.dist_flown;

        const LegPeak p = drive_leg(leg, origin);
        EXPECT_TRUE(p.finished) << "flown " << c.dist_flown;
        EXPECT_NEAR((float)(p.final_pos.x - origin.x), length, 0.02f) << "flown " << c.dist_flown;
        EXPECT_NEAR(p.final_vel.length(), c.end_speed, 0.01f) << "flown " << c.dist_flown;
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

    // end speeds along the x axis at the Copter defaults, each below the speed the leg reaches (5.73 m/s on the 30 m leg)
    const Vector3p origin{0, 0, -20};
    for (const float length : {30.0f, 100.0f, 250.0f}) {
        for (const float end_speed : {0.37f, 1.3f, 2.9f, 4.1f, 6.7f, 9.3f}) {
            if (length < 50.0f && end_speed > 5.0f) {
                continue;
            }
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

// A deceleration that needs slightly more than the distance left must not be taken to fit. A tolerance of 1e-4 of the
// speed would accept this leg and end it 14 mm past its destination.
TEST(SCurveTrack, destination_speed_near_miss_ends_at_destination)
{
    const Vector3p origin{0, 0, -20};
    const float length = 204.169846f;
    SCurve leg;
    leg.calculate_track(origin, origin + Vector3p{length, 0, 0}, 0.0f,
                        22.3570576f, 2.5f, 1.5f, 1.3930496f, 1.0f, 0.0f,
                        12.8515406f, 8.12657356f);
    (void)leg.set_origin_speed_max(7.67189884f);
    leg.set_destination_speed_max(5.50360298f);
    const LegPeak r = drive_leg(leg, origin);
    EXPECT_TRUE(r.finished);
    EXPECT_NEAR((float)(r.final_pos.x - origin.x), length, 0.001f);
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

// A fast waypoint at the Copter defaults onto a 20 m leg at 90 degrees that ends at 2 m/s, as before a spline. The leg must
// finish before the next leg moves, the target must not jump, and the next leg must end at its destination at that speed.
TEST(SCurveTrack, fast_waypoint_switches_before_next_leg_moves)
{
    const float speed_xy = 10.0f, speed_up = 2.5f, speed_down = 1.5f;
    const float accel_xy = 2.5f, accel_z = 1.0f, accel_c = 5.0f;
    const float jerk_max = 1.0f, snap_max = jerk_max * M_PI / (2.0f * 0.2f);
    const float wp_radius = 2.0f, dest_speed = 2.0f;
    const Vector3p wp0{0, 0, -20}, wp1{100, 0, -20}, wp2{100, 20, -20};
    const float dt = 0.0025f;

    SCurve prev, leg, next;
    prev.init();
    leg.calculate_track(wp0, wp1, 0.0f, speed_xy, speed_up, speed_down, accel_xy, accel_z, accel_c, snap_max, jerk_max);
    next.calculate_track(wp1, wp2, 0.0f, speed_xy, speed_up, speed_down, accel_xy, accel_z, accel_c, snap_max, jerk_max);

    Vector3p origin = wp0, pos, pos_last = wp0;
    Vector3f vel, accel, vel_last;
    float pos_err_max = 0.0f, vel_step_max = 0.0f;
    bool fast_waypoint = true, switched = false, done = false;
    for (uint32_t i = 0; i < MAX_DRIVE_ITERS && !done; i++) {
        pos = origin;
        vel.zero();
        accel.zero();
        done = leg.advance_target_along_track(prev, next, wp_radius, accel_c, fast_waypoint, dt, pos, vel, accel);

        // the target moves at its velocity without jumps, apart from the last step, which stops at the destination
        if (!(done && switched)) {
            pos_err_max = MAX(pos_err_max, (float)(pos - pos_last - ((vel + vel_last) * (0.5f * dt)).topostype()).length());
        }
        vel_step_max = MAX(vel_step_max, (vel - vel_last).length());
        pos_last = pos;
        vel_last = vel;

        if (done && !switched) {
            // the turn starts before this leg ends, and the next leg has not moved (set_limits refuses a started leg)
            EXPECT_FALSE(leg.finished());
            SCurve next_copy = next;
            EXPECT_TRUE(next_copy.set_limits(speed_xy, speed_up, speed_down, accel_xy, accel_z, accel_c, snap_max, jerk_max));

            // promote the legs, then set the end speed as AC_WPNav does for a following spline
            prev = leg;
            leg = next;
            next.init();
            origin = wp1;
            fast_waypoint = false;
            leg.set_destination_speed_max(dest_speed);
            switched = true;
            done = false;
        }
    }
    EXPECT_TRUE(switched);
    EXPECT_TRUE(done);
    EXPECT_LT(pos_err_max, 1e-4f);
    EXPECT_LE(vel_step_max, accel_c * dt);
    EXPECT_NEAR((float)(pos - wp2).length(), 0.0f, 0.001f);
    EXPECT_NEAR(vel.length(), dest_speed, 0.01f);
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
