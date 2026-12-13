#include <AP_gtest.h>
#include <AC_AttitudeControl/AC_PosControl.h>
#include <AP_AHRS/AP_AHRS.h>
#include <AP_AHRS/AP_AHRS_View.h>
#include <AP_Motors/AP_MotorsMatrix.h>
#include <GCS_MAVLink/GCS_Dummy.h>

const AP_HAL::HAL& hal = AP_HAL::get_HAL();

static AP_AHRS ahrs{AP_AHRS::FLAG_ALWAYS_USE_EKF};
static AP_AHRS_View ahrs_view{ahrs, ROTATION_NONE};
static AP_MotorsMatrix motors;

class TestAttitudeControl : public AC_AttitudeControl {
public:
    using AC_AttitudeControl::AC_AttitudeControl;
    AC_PID& get_rate_roll_pid() override { return rate_pid; }
    AC_PID& get_rate_pitch_pid() override { return rate_pid; }
    AC_PID& get_rate_yaw_pid() override { return rate_pid; }
    const AC_PID& get_rate_roll_pid() const override { return rate_pid; }
    const AC_PID& get_rate_pitch_pid() const override { return rate_pid; }
    const AC_PID& get_rate_yaw_pid() const override { return rate_pid; }
    void rate_controller_run() override {}
    void update_althold_lean_angle_max(float) override {}
    void set_throttle_out(float, bool, float) override {}

private:
    AC_PID rate_pid{0.1, 0, 0, 0, 1, 0, 0, 0};
};

static TestAttitudeControl attitude_control{ahrs_view, motors};
static GCS_Dummy _gcs;

// Exercise reference reconciliation without running sensors, actuators or the scheduler.
class ConstraintPosControl : public AC_PosControl {
public:
    using AC_PosControl::AC_PosControl;
    using AC_PosControl::apply_velocity_constraint;

    void seed()
    {
        _p_pos_ne_m.set_kP(1);
        _p_pos_d_m.set_kP(1);
        _p_pos_ne_m.set_limits(0);
        _p_pos_d_m.set_limits(0, 0);
        _pos_estimate_ned_m = {10, 20, -15};
        _disturb_pos_ne_m = {0.25, -0.5};
        _pos_offset_ned_m = {2, -3, 4};
        _vel_offset_ned_ms = {0.5, -0.25, 0.3};
        _accel_offset_ned_mss = {0.4, -0.3, 0.2};
        _pos_terrain_d_m = -5;
        _vel_terrain_d_ms = -0.2;
        _accel_terrain_d_mss = 0.1;
        set_pos_vel_accel_NED_m({100, 80, -35}, {4, 1, -2}, {2, 3, -1});
        _pos_target_ned_m = _pos_desired_ned_m + _pos_offset_ned_m;
        _pos_target_ned_m.z += _pos_terrain_d_m;
        // Seed cached position errors just as the preparation stage does.
        _vel_target_ned_ms.xy() = _p_pos_ne_m.update_all(_pos_target_ned_m.xy(), _pos_estimate_ned_m.xy());
        _vel_target_ned_ms.z = _p_pos_d_m.update_all(_pos_target_ned_m.z, _pos_estimate_ned_m.z);
        _vel_target_ned_ms += _vel_desired_ned_ms + _vel_offset_ned_ms;
        _vel_target_ned_ms.z += _vel_terrain_d_ms;
    }

    const Vector3f &accel_desired() const { return _accel_desired_ned_mss; }

    void expect_reconciled(bool ne, bool d, const Vector3f &original, const Vector3f &permitted)
    {
        if (ne) {
            const Vector2f direction = (original.xy() - permitted.xy()).normalized();
            const Vector2f error = (_pos_target_ned_m.xy() - _pos_estimate_ned_m.xy() - _disturb_pos_ne_m.topostype()).tofloat();
            if (!is_positive(permitted.xy() * direction)) {
                EXPECT_LE(error * direction, 1.0e-5);
            }
            EXPECT_TRUE(_pos_desired_ned_m.xy() + _pos_offset_ned_m.xy() == _pos_target_ned_m.xy());
            EXPECT_LE((_accel_desired_ned_mss.xy() + _accel_offset_ned_mss.xy()) * direction, 1.0e-5);
            const Vector2f correction = _p_pos_ne_m.update_all(_pos_target_ned_m.xy(),
                                                            _pos_estimate_ned_m.xy() + _disturb_pos_ne_m.topostype());
            EXPECT_NEAR((correction + _vel_desired_ned_ms.xy() + _vel_offset_ned_ms.xy() - permitted.xy()).length(), 0, 1.0e-5);
        }
        if (d) {
            const float direction = original.z > permitted.z ? 1 : -1;
            if (!is_positive(permitted.z * direction)) {
                EXPECT_LE((_pos_target_ned_m.z - _pos_estimate_ned_m.z) * direction, 1.0e-5);
            }
            EXPECT_FLOAT_EQ(_pos_desired_ned_m.z + _pos_offset_ned_m.z + _pos_terrain_d_m, _pos_target_ned_m.z);
            EXPECT_LE((_accel_desired_ned_mss.z + _accel_offset_ned_mss.z + _accel_terrain_d_mss) * direction, 1.0e-5);
            const float correction = _p_pos_d_m.update_all(_pos_target_ned_m.z, _pos_estimate_ned_m.z);
            EXPECT_NEAR(correction + _vel_desired_ned_ms.z + _vel_offset_ned_ms.z + _vel_terrain_d_ms, permitted.z, 1.0e-5);
        }
        EXPECT_TRUE(_vel_target_ned_ms == permitted);
    }

    void expect_release_from_backup()
    {
        // Clear-space input shaping must start at the permitted velocity, with
        // no retained outward acceleration or position error causing a jump.
        _pos_offset_ned_m.zero();
        _vel_offset_ned_ms.zero();
        _accel_offset_ned_mss.zero();
        _disturb_pos_ne_m.zero();
        _pos_terrain_d_m = _vel_terrain_d_ms = _accel_terrain_d_mss = 0;
        _vel_target_ned_ms = {3, 0, 0};
        _accel_desired_ned_mss = {1, 0, 0};
        apply_velocity_constraint({-0.75, 0, 0});
        const Vector2p safe_pos = _pos_desired_ned_m.xy();
        const Vector2f safe_vel = _vel_desired_ned_ms.xy();
        _dt_s = 0.01;
        _jerk_max_ne_msss = 5;
        Vector2p target{100, 20};
        Vector2f vel;
        input_pos_vel_accel_NE_m(target, vel, Vector2f{}, false);
        EXPECT_TRUE(_vel_desired_ned_ms.xy() == safe_vel);
        EXPECT_NEAR(_pos_desired_ned_m.x, safe_pos.x + safe_vel.x * _dt_s, 1.0e-5);
        EXPECT_LE(_accel_desired_ned_mss.xy().length(), _jerk_max_ne_msss * _dt_s + 1.0e-6);
    }

    void init_shaping(const Vector3p &pos, const Vector3f &vel = {}, const Vector3f &accel = {})
    {
        _pos_offset_ned_m.zero();
        _vel_offset_ned_ms.zero();
        _accel_offset_ned_mss.zero();
        _disturb_pos_ne_m.zero();
        _limit_vector_ned.zero();
        _pos_terrain_d_m = _vel_terrain_d_ms = _accel_terrain_d_mss = 0;
        _dt_s = 0.01;
        _vel_max_ne_ms = _vel_max_up_ms = _vel_max_down_ms = 5;
        _accel_max_ne_mss = _accel_max_d_mss = 2;
        _jerk_max_ne_msss = _jerk_max_d_msss = 5;
        _p_pos_ne_m.set_kP(1);
        _p_pos_d_m.set_kP(1);
        _p_pos_ne_m.set_limits(5, 2);
        _p_pos_d_m.set_limits(-5, 5, 2, 0);
        _pos_estimate_ned_m = pos;
        set_pos_vel_accel_NED_m(pos, vel, accel);
        prepare_velocity();
    }

    // Same position-to-velocity arithmetic as the preparation stages, without
    // sensor/scheduler updates, offsets or AHRS gain scaling.
    void prepare_velocity(float ne_gain = 1.0f, float d_gain = 1.0f)
    {
        _pos_target_ned_m = _pos_desired_ned_m;
        _vel_target_ned_ms.xy() = _p_pos_ne_m.update_all(_pos_target_ned_m.xy(), _pos_estimate_ned_m.xy()) * ne_gain;
        _vel_target_ned_ms.z = _p_pos_d_m.update_all(_pos_target_ned_m.z, _pos_estimate_ned_m.z) * d_gain;
        _pos_desired_ned_m = _pos_target_ned_m;
        _vel_target_ned_ms += _vel_desired_ned_ms;
    }

    void shape_towards(Vector3p goal)
    {
        Vector2f vel_ne;
        float vel_d = 0;
        float pos_d = goal.z;
        input_pos_vel_accel_NE_m(goal.xy(), vel_ne, Vector2f{}, false);
        input_pos_vel_accel_D_m(pos_d, vel_d, 0, false);
        prepare_velocity();
    }

    void advance_estimate()
    {
        // Ideal velocity tracking isolates trajectory reconciliation from the
        // velocity/attitude loops and physical stopping overshoot.
        _pos_estimate_ned_m += (_vel_target_ned_ms * _dt_s).topostype();
    }

    const Vector3p &estimate() const { return _pos_estimate_ned_m; }
};

static ConstraintPosControl controller{ahrs_view, motors, attitude_control};

TEST(PosControlConstraint, InactivePreservesReference)
{
    controller.seed();
    const Vector3p pos = controller.get_pos_desired_NED_m();
    const Vector3p target = controller.get_pos_target_NED_m();
    const Vector3f vel = controller.get_vel_desired_NED_ms();
    const Vector3f accel = controller.accel_desired();
    const Vector3f error = controller.get_pos_error_NED_m();
    controller.apply_velocity_constraint(controller.get_vel_target_NED_ms());
    EXPECT_TRUE(controller.get_pos_desired_NED_m() == pos);
    EXPECT_TRUE(controller.get_pos_target_NED_m() == target);
    EXPECT_TRUE(controller.get_vel_desired_NED_ms() == vel);
    EXPECT_TRUE(controller.accel_desired() == accel);
    EXPECT_TRUE(controller.get_pos_error_NED_m() == error);
}

TEST(PosControlConstraint, HorizontalBackupPreservesVerticalReference)
{
    controller.seed();
    const Vector3p pos = controller.get_pos_desired_NED_m();
    const Vector3f vel = controller.get_vel_desired_NED_ms();
    const Vector3f accel = controller.accel_desired();
    Vector3f permitted = controller.get_vel_target_NED_ms();
    const Vector3f original = permitted;
    permitted.x = -0.75;
    permitted.y = 0;
    controller.apply_velocity_constraint(permitted);
    controller.expect_reconciled(true, false, original, permitted);
    EXPECT_FLOAT_EQ(controller.get_pos_desired_NED_m().z, pos.z);
    EXPECT_FLOAT_EQ(controller.get_vel_desired_NED_ms().z, vel.z);
    EXPECT_FLOAT_EQ(controller.accel_desired().z, accel.z);
}

TEST(PosControlConstraint, VerticalLimitPreservesHorizontalReference)
{
    controller.seed();
    const Vector3p pos = controller.get_pos_desired_NED_m();
    const Vector3f vel = controller.get_vel_desired_NED_ms();
    const Vector3f accel = controller.accel_desired();
    Vector3f permitted = controller.get_vel_target_NED_ms();
    const Vector3f original = permitted;
    permitted.z = 0;
    controller.apply_velocity_constraint(permitted);
    controller.expect_reconciled(false, true, original, permitted);
    EXPECT_TRUE(controller.get_pos_desired_NED_m().xy() == pos.xy());
    EXPECT_TRUE(controller.get_vel_desired_NED_ms().xy() == vel.xy());
    EXPECT_TRUE(controller.accel_desired().xy() == accel.xy());
}

TEST(PosControlConstraint, CombinedLimitAndRelease)
{
    controller.seed();
    const Vector3f original = controller.get_vel_target_NED_ms();
    const Vector3f permitted{-0.75, 0.5, 0.25};
    controller.apply_velocity_constraint(permitted);
    controller.expect_reconciled(true, true, original, permitted);
    controller.expect_release_from_backup();
}

TEST(PosControlConstraint, RoundoffEveryLoopPreservesShaping)
{
    controller.init_shaping({0, 0, -8});
    for (unsigned i = 0; i < 800; i++) {
        controller.shape_towards({2, 0, -10});
        const Vector3p pos = controller.get_pos_desired_NED_m();
        const Vector3f vel = controller.get_vel_desired_NED_ms();
        const Vector3f accel = controller.accel_desired();
        const Vector3f demand = controller.get_vel_target_NED_ms();
        controller.apply_velocity_constraint(demand + Vector3f{-2.0e-6, 0, 2.0e-6});
        EXPECT_TRUE(controller.get_pos_desired_NED_m() == pos);
        EXPECT_TRUE(controller.get_vel_desired_NED_ms() == vel);
        EXPECT_TRUE(controller.accel_desired() == accel);
        EXPECT_TRUE(controller.get_vel_target_NED_ms() == demand);
        controller.advance_estimate();
    }
    EXPECT_NEAR(controller.estimate().x, 2, 0.1);
    EXPECT_NEAR(controller.estimate().z, -10, 0.1);
}

TEST(PosControlConstraint, SmallCapRetainsGoalAndBrakingAcceleration)
{
    // The floor-release failure: upward velocity is capped by a distant ceiling,
    // although the goal is inside it. Braking must survive each capped loop.
    controller.init_shaping({0, 0, -9}, {3.3, 0, -3.3}, {-1, 0.5, 1});
    controller.shape_towards({2, 0, -10});
    const Vector3p pos = controller.get_pos_desired_NED_m();
    const Vector3f accel = controller.accel_desired();
    const Vector3f demand = controller.get_vel_target_NED_ms();
    controller.apply_velocity_constraint(demand + Vector3f{-0.0017, 0, 0.0017});
    EXPECT_NEAR(controller.get_pos_desired_NED_m().x, pos.x, 0.0001);
    EXPECT_NEAR(controller.get_pos_desired_NED_m().z, pos.z, 0.0001);
    EXPECT_TRUE(controller.accel_desired() == accel);
}

TEST(PosControlConstraint, StopPreservesTangentAndScaledCorrection)
{
    controller.init_shaping({0, 0, 0});
    controller.set_pos_vel_accel_NED_m({2, 3, -2}, {4, 1, -4}, {-1, 2, 1});
    controller.prepare_velocity(0.4, 0.6);
    Vector3f permitted = controller.get_vel_target_NED_ms();
    permitted.x = 0;
    permitted.z *= 0.5;
    controller.apply_velocity_constraint(permitted, 0.4, 0.6);
    EXPECT_NEAR(controller.get_pos_target_NED_m().x, 0, 1.0e-6);
    EXPECT_NEAR(controller.get_pos_target_NED_m().y, 3, 1.0e-6);
    EXPECT_NEAR(controller.get_pos_target_NED_m().z, -1, 1.0e-6);
    EXPECT_TRUE(controller.accel_desired() == Vector3f(-1, 2, 1));
    controller.prepare_velocity(0.4, 0.6);
    EXPECT_NEAR((controller.get_vel_target_NED_ms() - permitted).length(), 0, 1.0e-6);
}

TEST(PosControlConstraint, CappedApproachConvergesToInsideGoal)
{
    float unconstrained_max = 0;
    for (unsigned run = 0; run < 2; run++) {
        const bool constrained = run > 0;
        // Mirrored NE and D trajectories, moving rapidly toward an inside goal.
        controller.init_shaping({8, 0, -8}, {3.7, 0, -3.7}, {0.5, 0, -0.5});
        float maximum = 8;
        unsigned trims = 0;
        for (unsigned i = 0; i < 1200; i++) {
            controller.shape_towards({10, 0, -10});
            if (constrained) {
                Vector3f permitted = controller.get_vel_target_NED_ms();
                // AC_Avoid uses sqrt_controller(distance, kP, accel, dt).
                const float cap_ne = sqrt_controller(MAX(17 - controller.estimate().x, 0.0), 1, 0.75, 0.01);
                const float cap_u = sqrt_controller(MAX(17 + controller.estimate().z, 0.0), 1, 0.75, 0.01);
                permitted.x = MIN(permitted.x, cap_ne);
                permitted.z = MAX(permitted.z, -cap_u);
                if ((permitted - controller.get_vel_target_NED_ms()).length() > 1.0e-4) {
                    trims++;
                }
                controller.apply_velocity_constraint(permitted);
            }
            controller.advance_estimate();
            maximum = MAX(maximum, MAX(controller.estimate().x, -controller.estimate().z));
        }
        EXPECT_NEAR(controller.estimate().x, 10, 0.1);
        EXPECT_NEAR(controller.estimate().z, -10, 0.1);
        EXPECT_LT(controller.get_vel_desired_NED_ms().length(), 0.1);
        if (constrained) {
            EXPECT_GT(trims, 10U);
            EXPECT_LE(maximum, unconstrained_max + 0.05);
            EXPECT_LT(maximum, 17);
        } else {
            unconstrained_max = maximum;
        }
    }
}

TEST(PosControlConstraint, ReleaseAfterRepeatedBoundaryHold)
{
    controller.init_shaping({22, 0, -8});
    for (unsigned i = 0; i < 500; i++) {
        controller.shape_towards({60, 0, 0});
        Vector3f permitted = controller.get_vel_target_NED_ms();
        permitted.x = MIN(permitted.x, 0.0);
        permitted.z = MIN(permitted.z, 0.0);
        controller.apply_velocity_constraint(permitted);
        controller.advance_estimate();
    }
    for (unsigned i = 0; i < 800; i++) {
        controller.shape_towards({20, 0, -10});
        Vector3f permitted = controller.get_vel_target_NED_ms();
        permitted.x = MIN(permitted.x, 0.0);
        permitted.z = MIN(permitted.z, 0.0);
        controller.apply_velocity_constraint(permitted);
        controller.advance_estimate();
        if (i == 299) {
            EXPECT_LT(controller.estimate().x, 21);
            EXPECT_LT(controller.estimate().z, -9);
        }
    }
    EXPECT_NEAR(controller.estimate().x, 20, 0.1);
    EXPECT_NEAR(controller.estimate().z, -10, 0.1);
}

AP_GTEST_MAIN()
