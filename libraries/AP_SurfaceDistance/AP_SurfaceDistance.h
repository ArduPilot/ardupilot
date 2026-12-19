#pragma once

#include <AP_Math/AP_Math.h>
#include <Filter/LowPassFilter.h>
#include <AP_HAL/Semaphores.h>


class AP_SurfaceDistance {
private:
public:
    struct SurfDistParameters {
        AP_Float                glitch_alt; // Glitch detection threshold, in meters.
        AP_Int8                 glitch_num_samples; // Number of consecutive glitches before the value is deemed correct.
    };
    SurfDistParameters *parameters;

    AP_SurfaceDistance(Rotation rot, uint8_t i, SurfDistParameters *surf_dist_params) :
            parameters(surf_dist_params),
            rotation(rot),
            instance(i)
    {};

    void update();

    // check if the last healthy range finder reading is too old to be considered valid
    bool data_stale(void);

    // helper to check that rangefinder was last reported as enabled and healthy
    bool enabled_and_healthy(void) const;

    // get inertially interpolated rangefinder height
    bool get_rangefinder_height_interpolated_m(float& height_m) const;

    // move the terrain offset with EKF height resets, call before the flight mode is updated
    void handle_ekf_reset();

    bool enabled;                           // not to be confused with rangefinder enabled, this state is to be set by the vehicle.
    bool alt_healthy;                       // true if we can trust the altitude from the rangefinder
    float alt_m;                            // tilt compensated altitude (in cm) from rangefinder
    float ref_pos_u_m;                      // inertial alt at time of last rangefinder sample
    LowPassFilterFloat alt_m_filt {0.5};    // altitude filter
    float alt_glitch_protected_m;           // last glitch protected altitude
    int8_t glitch_count;                    // non-zero number indicates rangefinder is glitching
    uint32_t glitch_cleared_ms;             // system time glitch cleared
    float terrain_u_m;                      // filtered terrain offset (e.g. terrain's height above EKF origin)
    float ekf_reset_shift_u_m;              // sum of terrain offset moves made for EKF height resets

    // accessor functions for the params
    static const struct AP_Param::GroupInfo var_info[];

private:
#if HAL_LOGGING_ENABLED
    void Log_Write(void) const;
#endif

    // multi-thread access support
    HAL_Semaphore sem;

    const Rotation rotation;
    const uint8_t instance;
    uint8_t status;
    uint32_t last_healthy_ms;
    uint16_t ekf_pos_d_reset_count;         // EKF height reset count when last checked
    float last_pos_u_m;                     // EKF height when last checked
    bool last_pos_set;                      // true once last_pos_u_m has been set
};
