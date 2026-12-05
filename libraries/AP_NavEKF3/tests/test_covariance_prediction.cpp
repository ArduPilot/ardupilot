#include <AP_gtest.h>

/*
  tests for AP_NavEKF3/AP_NavEKF3_CovariancePrediction.cpp

  EKF3_predict_covariance() is checked against F*P*F' + G*Q*G' computed
  densely in double precision, with F and G found by differencing the
  process model of derivation/generate_1.py, written out again here, so the
  reference depends on neither the structured code nor SymPy's
  differentiation and code generation. The model is at most quadratic in
  each state and input, so central differences are exact apart from
  rounding.
 */

#include <AP_NavEKF3/AP_NavEKF3_CovariancePrediction.h>

const AP_HAL::HAL& hal = AP_HAL::get_HAL();

// deterministic pseudo-random numbers, so a failure can be reproduced
class TestRandom
{
public:
    double uniform(double lo, double hi)
    {
        state ^= state << 13;
        state ^= state >> 7;
        state ^= state << 17;
        return lo + (hi - lo) * (state >> 11) * (1.0 / 9007199254740992.0);
    }
private:
    uint64_t state = 0x2545F4914F6CDD1DULL;
};

// the EKF3 state prediction of generate_1.py: x is the 24 states, u the IMU
// delta angle (0..2, rad) and delta velocity (3..5, m/s)
static void process_model(const double x[24], const double u[6], double dt, double out[24])
{
    const double q0 = x[0], q1 = x[1], q2 = x[2], q3 = x[3];
    // half the bias corrected delta angle, applied as a quaternion product
    const double hx = 0.5 * (u[0] - x[10]);
    const double hy = 0.5 * (u[1] - x[11]);
    const double hz = 0.5 * (u[2] - x[12]);
    out[0] = q0 - q1*hx - q2*hy - q3*hz;
    out[1] = q0*hx + q1 + q2*hz - q3*hy;
    out[2] = q0*hy - q1*hz + q2 + q3*hx;
    out[3] = q0*hz + q1*hy - q2*hx + q3;
    // body to earth rotation in the form the derivation uses
    const double R[3][3] = {
        { 1 - 2*(q2*q2 + q3*q3), 2*(q1*q2 - q0*q3), 2*(q1*q3 + q0*q2) },
        { 2*(q1*q2 + q0*q3), 1 - 2*(q1*q1 + q3*q3), 2*(q2*q3 - q0*q1) },
        { 2*(q1*q3 - q0*q2), 2*(q2*q3 + q0*q1), 1 - 2*(q1*q1 + q2*q2) },
    };
    const double dv[3] = { u[3] - x[13], u[4] - x[14], u[5] - x[15] };
    for (uint8_t i = 0; i < 3; i++) {
        out[4+i] = x[4+i] + R[i][0]*dv[0] + R[i][1]*dv[1] + R[i][2]*dv[2] + (i == 2 ? GRAVITY_MSS * dt : 0);
        out[7+i] = x[7+i] + x[4+i] * dt;
    }
    for (uint8_t i = 10; i < 24; i++) {
        out[i] = x[i];
    }
}

// Jacobians of the process model with respect to the states (F) and inputs (G)
static void jacobians(const double x[24], const double u[6], double dt, double F[24][24], double G[24][6])
{
    const double h = 1e-3;
    double xp[24], xm[24], up[6], um[6], fp[24], fm[24];
    for (uint8_t j = 0; j < 24; j++) {
        memcpy(xp, x, sizeof(xp));
        memcpy(xm, x, sizeof(xm));
        xp[j] += h;
        xm[j] -= h;
        process_model(xp, u, dt, fp);
        process_model(xm, u, dt, fm);
        for (uint8_t i = 0; i < 24; i++) {
            F[i][j] = (fp[i] - fm[i]) / (2*h);
        }
    }
    for (uint8_t k = 0; k < 6; k++) {
        memcpy(up, u, sizeof(up));
        memcpy(um, u, sizeof(um));
        up[k] += h;
        um[k] -= h;
        process_model(x, up, dt, fp);
        process_model(x, um, dt, fm);
        for (uint8_t i = 0; i < 24; i++) {
            G[i][k] = (fp[i] - fm[i]) / (2*h);
        }
    }
}

TEST(EKF3_CovariancePrediction, MatchesProcessModel)
{
    TestRandom rnd;
    // typical standard deviations of the states, to scale P
    const double sigma[24] = { 0.02, 0.02, 0.02, 0.02, 0.5, 0.5, 0.5, 3, 3, 3,
                               2e-4, 2e-4, 2e-4, 2e-3, 2e-3, 2e-3,
                               0.02, 0.02, 0.02, 0.01, 0.01, 0.01, 1, 1
                             };
    const uint8_t limits[] = { 9, 12, 15, 21, 23 };
    // results are compared scaled by the predicted standard deviations
    const double tolerance = sizeof(ftype) == sizeof(double) ? 1e-9 : 1e-5;

    for (uint16_t n = 0; n < 2000; n++) {
        const uint8_t stateIndexLim = limits[n % ARRAY_SIZE(limits)];
        const bool quatCovResetOnly = (n % 7) == 6;
        const ftype dt = rnd.uniform(0.0025, 0.012);

        // states: a unit quaternion and biases; the rest do not enter F or G
        double x[24] {};
        double qn = 0;
        for (uint8_t i = 0; i < 4; i++) {
            x[i] = rnd.uniform(-1, 1);
            qn += x[i] * x[i];
        }
        for (uint8_t i = 0; i < 4; i++) {
            x[i] = ftype(x[i] / sqrt(qn));
        }
        for (uint8_t i = 10; i < 16; i++) {
            x[i] = ftype(rnd.uniform(-1, 1) * (i < 13 ? 1e-5 : 3e-3));
        }
        double u[6];
        for (uint8_t i = 0; i < 6; i++) {
            u[i] = ftype(rnd.uniform(-1, 1) * (i < 3 ? 0.1 : 0.5));
        }
        const Vector3F delAngVar = Vector3F(rnd.uniform(1e-8, 1e-6), rnd.uniform(1e-8, 1e-6), rnd.uniform(1e-8, 1e-6));
        const Vector3F delVelVar = Vector3F(rnd.uniform(1e-5, 1e-3), rnd.uniform(1e-5, 1e-3), rnd.uniform(1e-5, 1e-3));

        // a symmetric positive definite P with the scales above
        static double L[24][24], Pd[24][24];
        for (uint8_t i = 0; i < 24; i++) {
            for (uint8_t j = 0; j < 24; j++) {
                L[i][j] = rnd.uniform(-1, 1) + (i == j ? 3 : 0);
            }
        }
        for (uint8_t i = 0; i < 24; i++) {
            for (uint8_t j = 0; j <= i; j++) {
                double s = 0;
                for (uint8_t k = 0; k < 24; k++) {
                    s += L[i][k] * L[j][k];
                }
                Pd[i][j] = Pd[j][i] = s;
            }
        }
        static ftype P[24][24], nextP[24][24];
        for (uint8_t i = 0; i < 24; i++) {
            for (uint8_t j = 0; j < 24; j++) {
                P[i][j] = sigma[i] * sigma[j] * Pd[i][j] / sqrt(Pd[i][i] * Pd[j][j]);
            }
        }

        // the reference, from the same (rounded) inputs
        static double F[24][24], G[24][6], FP[24][24], ref[24][24];
        jacobians(x, u, dt, F, G);
        const double var[6] = { delAngVar.x, delAngVar.y, delAngVar.z, delVelVar.x, delVelVar.y, delVelVar.z };
        for (uint8_t i = 0; i < 24; i++) {
            for (uint8_t j = 0; j < 24; j++) {
                double s = 0;
                for (uint8_t k = 0; k < 24; k++) {
                    s += F[i][k] * P[k][j];
                }
                FP[i][j] = s;
            }
        }
        for (uint8_t i = 0; i < 24; i++) {
            for (uint8_t j = 0; j < 24; j++) {
                double s = 0;
                for (uint8_t k = 0; k < 24; k++) {
                    s += FP[i][k] * F[j][k];
                }
                for (uint8_t k = 0; k < 6; k++) {
                    s += G[i][k] * G[j][k] * var[k];
                }
                ref[i][j] = s;
            }
        }

        const QuaternionF quat(x[0], x[1], x[2], x[3]);
        const Vector3F delAng = Vector3F(u[0], u[1], u[2]) - Vector3F(x[10], x[11], x[12]);
        const Vector3F delVel = Vector3F(u[3], u[4], u[5]) - Vector3F(x[13], x[14], x[15]);
        EKF3_predict_covariance(&P[0][0], &nextP[0][0], stateIndexLim, quatCovResetOnly, quat, delAng, delVel,
                                delAngVar, delVelVar, dt);

        const uint8_t last = quatCovResetOnly ? 3 : stateIndexLim;
        for (uint8_t i = 0; i <= last; i++) {
            for (uint8_t j = i; j <= last; j++) {
                const double scale = sqrt(ref[i][i] * ref[j][j]);
                ASSERT_NEAR(nextP[i][j], ref[i][j], tolerance * scale)
                        << "case " << n << " stateIndexLim " << unsigned(stateIndexLim)
                        << " quatCovResetOnly " << quatCovResetOnly << " nextP[" << unsigned(i) << "][" << unsigned(j) << "]";
            }
        }
    }
}

AP_GTEST_MAIN()
