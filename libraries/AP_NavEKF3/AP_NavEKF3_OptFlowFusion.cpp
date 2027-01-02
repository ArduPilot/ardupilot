#include <AP_HAL/AP_HAL.h>

#include "AP_NavEKF3.h"

#include "AP_NavEKF3_core.h"

#if EK3_FEATURE_OPTFLOW_FUSION

#include <GCS_MAVLink/GCS.h>
#include <AP_DAL/AP_DAL.h>

#define P (const_cast<const Matrix24 &>(Pmut))

/********************************************************
*                   RESET FUNCTIONS                     *
********************************************************/

/********************************************************
*                   FUSE MEASURED_DATA                  *
********************************************************/

// select fusion of optical flow measurements
void NavEKF3_core::SelectFlowFusion()
{
    // Check if the magnetometer has been fused on that time step and the filter is running at faster than 200 Hz
    // If so, don't fuse measurements on this time step to reduce frame over-runs
    // Only allow one time slip to prevent high rate magnetometer data preventing fusion of other measurements
    if (magFusePerformed && dtIMUavg < 0.005f && !optFlowFusionDelayed) {
        optFlowFusionDelayed = true;
        return;
    } else {
        optFlowFusionDelayed = false;
    }

    of_elements ofDataDelayed;      // OF data at the fusion time horizon

    // Check for data at the fusion time horizon
    const bool flowDataToFuse = storedOF.recall(ofDataDelayed, imuDataDelayed.time_ms);

    // Perform Data Checks
    // Check if the optical flow data is still valid
    flowDataValid = ((imuSampleTime_ms - flowValidMeaTime_ms) < 1000);
    // check is the terrain offset estimate is still valid - if we are using range finder as the main height reference, the ground is assumed to be at 0
    gndOffsetValid = ((imuSampleTime_ms - gndHgtValidTime_ms) < 5000) || (activeHgtSource == AP_NavEKF_Source::SourceZ::RANGEFINDER);
    // Perform tilt check
    bool tiltOK = (prevTnb.c.z > frontend->DCM33FlowMin);
    // Constrain measurements to zero if takeoff is not detected and the height above ground
    // is insufficient to achieve acceptable focus. This allows the vehicle to be picked up
    // and carried to test optical flow operation
    if (!takeOffDetected && ((terrainState - stateStruct.position.z) < 0.5f)) {
        ofDataDelayed.flowRadXYcomp.zero();
        ofDataDelayed.flowRadXY.zero();
        flowDataValid = true;
    }

    // if have valid flow or range measurements, fuse data into a 1-state EKF to estimate terrain height
    if (((flowDataToFuse && (frontend->_flowUse == FLOW_USE_TERRAIN)) || rangeDataToFuse) && tiltOK) {
        // Estimate the terrain offset (runs a one state EKF)
        EstimateTerrainOffset(ofDataDelayed, flowDataToFuse);
    }

#if EK3_FEATURE_OPTFLOW_AGL_KF
    // the set at aiding start waits for a sample and a range it can use. 5 s is as long as relative
    // aiding lasts with no flow fused on either axis, apart from time the tilt check withholds flow
    // for in flight, and as long as the AGL KF waits for a range before it restarts from one. Withheld
    // time counts here, so a set still pending after a long banked turn lapses, and a velocity still
    // out on one axis by then is the lockout recovery's to put right. Ended ahead of the AGL KF
    // update, so a restart the set asked for ends with it
    const uint32_t FLOW_VEL_INIT_WAIT_MAX_MS = 5000;
    // odometry or an external velocity holding both axes has set the velocity already
    if (flowVelInitPending &&
        ((velAxisHeldSinceStart(0) && velAxisHeldSinceStart(1)) ||
         (imuSampleTime_ms - flowVelInitStart_ms > FLOW_VEL_INIT_WAIT_MAX_MS))) {
        flowVelInitPending = false;
        aglKfRestartRequested = false;
    }

    // Update the IMU-aided AGL KF every IMU step when enabled, regardless of flow/RF data presence.
    if (frontend->option_is_enabled(NavEKF3::Option::AglKfForOptflow)) {
        UpdateAglKf();
    }
#endif

    // Fuse optical flow data into the main filter
    const bool fuse_optflow = (frontend->_flowUse == FLOW_USE_NAV) && frontend->sources.useVelXYSource(AP_NavEKF_Source::SourceXY::OPTFLOW, core_index);
    if (flowDataToFuse && tiltOK) {
        // Set the flow noise used by the fusion processes
        R_LOS = sq(MAX(frontend->_flowNoise, 0.05f));
        // Fuse the optical flow X and Y axis data into the main filter sequentially
        FuseOptFlow(ofDataDelayed, fuse_optflow);
    } else if (flowDataToFuse && fuse_optflow && flowSampleTime_ms != 0) {
        // a gap longer than the flow valid time is missing flow, not withheld flow
        const uint32_t flowGap_ms = imuSampleTime_ms - flowSampleTime_ms;
        if (flowGap_ms < 1000) {
            flowWithheld_ms += flowGap_ms;
        }
    }
    if (flowDataToFuse) {
        flowSampleTime_ms = imuSampleTime_ms;
    }
}

/*
Estimation of terrain offset using a single state EKF
The filter can fuse motion compensated optical flow rates and range finder measurements
Equations generated using https://github.com/PX4/ecl/tree/master/EKF/matlab/scripts/Terrain%20Estimator
*/
void NavEKF3_core::EstimateTerrainOffset(const of_elements &ofDataDelayed, bool flowDataToFuse)
{
    // horizontal velocity squared
    ftype velHorizSq = sq(stateStruct.velocity.x) + sq(stateStruct.velocity.y);

    // don't fuse flow data unless available
    // don't fuse flow data if LOS rate is misaligned, without GPS, or insufficient velocity, as it is poorly observable
    // don't fuse flow data if it exceeds validity limits
    // don't update terrain offset if ground is being used as the zero height datum in the main filter
    bool cantFuseFlowData = (!flowDataToFuse
    || (frontend->_flowUse != FLOW_USE_TERRAIN)
    || !gpsIsInUse
    || PV_AidingMode == AID_RELATIVE 
    || velHorizSq < 25.0f 
    || (MAX(ofDataDelayed.flowRadXY[0],ofDataDelayed.flowRadXY[1]) > frontend->_maxFlowRate));

    if ((!rangeDataToFuse && cantFuseFlowData) || (activeHgtSource == AP_NavEKF_Source::SourceZ::RANGEFINDER)) {
        // skip update
        inhibitGndState = true;
    } else {
        inhibitGndState = false;

        // propagate ground position state noise each time this is called using the difference in position since the last observations and an RMS gradient assumption
        // limit distance to prevent intialisation after bad gps causing bad numerical conditioning
        ftype distanceTravelledSq = sq(stateStruct.position[0] - prevPosN) + sq(stateStruct.position[1] - prevPosE);
        distanceTravelledSq = MIN(distanceTravelledSq, 100.0f);
        prevPosN = stateStruct.position[0];
        prevPosE = stateStruct.position[1];

        // in addition to a terrain gradient error model, we also have the growth in uncertainty due to the copter's vertical velocity
        ftype timeLapsed = MIN(0.001f * (imuSampleTime_ms - timeAtLastAuxEKF_ms), 1.0f);
        ftype Pincrement = (distanceTravelledSq * sq(frontend->_terrGradMax)) + sq(timeLapsed)*P[6][6];
        Popt += Pincrement;
        timeAtLastAuxEKF_ms = imuSampleTime_ms;

        // fuse range finder data
        if (rangeDataToFuse) {
            // reset terrain state if rangefinder data not fused for 5 seconds
            const bool terrainRestart = (imuSampleTime_ms - gndHgtValidTime_ms > 5000);
            if (terrainRestart) {
                terrainState = MAX(rangeDataDelayed.rng * prevTnb.c.z, rngOnGnd) + stateStruct.position.z;
            }

            // predict range
            ftype predRngMeas = MAX((terrainState - stateStruct.position[2]),rngOnGnd) / prevTnb.c.z;
            // Copy required states to local variable names
            ftype q0 = stateStruct.quat[0]; // quaternion at optical flow measurement time
            ftype q1 = stateStruct.quat[1]; // quaternion at optical flow measurement time
            ftype q2 = stateStruct.quat[2]; // quaternion at optical flow measurement time
            ftype q3 = stateStruct.quat[3]; // quaternion at optical flow measurement time

            // Set range finder measurement noise variance. TODO make this a function of range and tilt to allow for sensor, alignment and AHRS errors
            ftype R_RNG = frontend->_rngNoise.get();

            // calculate Kalman gain
            ftype SK_RNG = sq(q0) - sq(q1) - sq(q2) + sq(q3);
            ftype K_RNG = Popt/(SK_RNG*(R_RNG + Popt/sq(SK_RNG)));

            // Calculate the innovation variance for data logging
            varInnovRng = (R_RNG + Popt/sq(SK_RNG));

            // constrain terrain height to be below the vehicle
            terrainState = MAX(terrainState, stateStruct.position[2] + rngOnGnd);

            // Calculate the measurement innovation
            innovRng = predRngMeas - rangeDataDelayed.rng;

            // calculate the innovation consistency test ratio
            auxRngTestRatio = sq(innovRng) / (sq(MAX(0.01f * (ftype)frontend->_rngInnovGate, 1.0f)) * varInnovRng);

#if EK3_FEATURE_OPTFLOW_AGL_KF
            // a restart is confirmed as the AGL KF's is, by a run of later samples that agree with it,
            // and a sample the gate below rejects does not agree
            if (terrainRestart) {
                rngHgtRestartConfirm = AGLKF_RESTART_CONFIRM_SAMPLES;
            } else if (rngHgtRestartConfirm != 0) {
                if ((auxRngTestRatio >= 1.0f) || (sq(innovRng) > sq(aglKfRestartConfirmSigma) * varInnovRng)) {
                    rngHgtRestartConfirm = AGLKF_RESTART_CONFIRM_SAMPLES;
                } else if (!rangeDataDelayed.repeated) {
                    rngHgtRestartConfirm--;
                }
            }
#endif

            // Check the innovation test ratio and don't fuse if too large
            if (auxRngTestRatio < 1.0f) {
                // correct the state
                terrainState -= K_RNG * innovRng;

                // constrain the state
                terrainState = MAX(terrainState, stateStruct.position[2] + rngOnGnd);

                // correct the covariance
                Popt = Popt - sq(Popt)/(SK_RNG*(R_RNG + Popt/sq(SK_RNG))*(sq(q0) - sq(q1) - sq(q2) + sq(q3)));

                // prevent the state variance from becoming negative
                Popt = MAX(Popt,0.0f);

                // record the time we last updated the terrain offset state
                gndHgtValidTime_ms = imuSampleTime_ms;
            }
        }

        if (!cantFuseFlowData) {

            Vector3F relVelSensor;          // velocity of sensor relative to ground in sensor axes
            Vector2F losPred;               // predicted optical flow angular rate measurement
            ftype q0 = stateStruct.quat[0]; // quaternion at optical flow measurement time
            ftype q1 = stateStruct.quat[1]; // quaternion at optical flow measurement time
            ftype q2 = stateStruct.quat[2]; // quaternion at optical flow measurement time
            ftype q3 = stateStruct.quat[3]; // quaternion at optical flow measurement time
            ftype K_OPT;
            ftype H_OPT;
            Vector2F auxFlowObsInnovVar;

            // predict range to centre of image
            ftype flowRngPred = MAX((terrainState - stateStruct.position.z),rngOnGnd) / prevTnb.c.z;

            // constrain terrain height to be below the vehicle
            terrainState = MAX(terrainState, stateStruct.position.z + rngOnGnd);

            // calculate relative velocity in sensor frame
            relVelSensor = prevTnb*stateStruct.velocity;

            // divide velocity by range, subtract body rates and apply scale factor to
            // get predicted sensed angular optical rates relative to X and Y sensor axes
            losPred.x =   relVelSensor.y / flowRngPred;
            losPred.y = - relVelSensor.x / flowRngPred;

            // calculate innovations
            auxFlowObsInnov = losPred - ofDataDelayed.flowRadXYcomp;

            // calculate observation jacobians 
            ftype t2 = q0*q0;
            ftype t3 = q1*q1;
            ftype t4 = q2*q2;
            ftype t5 = q3*q3;
            ftype t6 = stateStruct.position.z - terrainState;
            ftype t7 = 1.0f / (t6*t6);
            ftype t8 = q0*q3*2.0f;
            ftype t9 = t2-t3-t4+t5;

            // prevent the state variances from becoming badly conditioned
            Popt = MAX(Popt,1E-6f);

            // calculate observation noise variance from parameter
            ftype flow_noise_variance = sq(MAX(frontend->_flowNoise, 0.05f));

            // Fuse Y axis data

            // Calculate observation partial derivative
            H_OPT = t7*t9*(-stateStruct.velocity.z*(q0*q2*2.0-q1*q3*2.0)+stateStruct.velocity.x*(t2+t3-t4-t5)+stateStruct.velocity.y*(t8+q1*q2*2.0));

            // calculate innovation variance
            auxFlowObsInnovVar.y = H_OPT * Popt * H_OPT + flow_noise_variance;

            // calculate Kalman gain
            K_OPT = Popt * H_OPT / auxFlowObsInnovVar.y;

            // calculate the innovation consistency test ratio
            auxFlowTestRatio.y = sq(auxFlowObsInnov.y) / (sq(MAX(0.01f * (ftype)frontend->_flowInnovGate, 1.0f)) * auxFlowObsInnovVar.y);

            // don't fuse if optical flow data is outside valid range
            if (auxFlowTestRatio.y < 1.0f) {

                // correct the state
                terrainState -= K_OPT * auxFlowObsInnov.y;

                // constrain the state
                terrainState = MAX(terrainState, stateStruct.position.z + rngOnGnd);

                // update intermediate variables used when fusing the X axis
                t6 = stateStruct.position.z - terrainState;
                t7 = 1.0f / (t6*t6);

                // correct the covariance
                Popt = Popt - K_OPT * H_OPT * Popt;

                // prevent the state variances from becoming badly conditioned
                Popt = MAX(Popt,1E-6f);

                // record the time we last updated the terrain offset state
                gndHgtValidTime_ms = imuSampleTime_ms;
            }

            // fuse X axis data
            H_OPT = -t7*t9*(stateStruct.velocity.z*(q0*q1*2.0+q2*q3*2.0)+stateStruct.velocity.y*(t2-t3+t4-t5)-stateStruct.velocity.x*(t8-q1*q2*2.0));

            // calculate innovation variances
            auxFlowObsInnovVar.x = H_OPT * Popt * H_OPT + flow_noise_variance;

            // calculate Kalman gain
            K_OPT = Popt * H_OPT / auxFlowObsInnovVar.x;

            // calculate the innovation consistency test ratio
            auxFlowTestRatio.x = sq(auxFlowObsInnov.x) / (sq(MAX(0.01f * (ftype)frontend->_flowInnovGate, 1.0f)) * auxFlowObsInnovVar.x);

            // don't fuse if optical flow data is outside valid range
            if (auxFlowTestRatio.x < 1.0f) {

                // correct the state
                terrainState -= K_OPT * auxFlowObsInnov.x;

                // constrain the state
                terrainState = MAX(terrainState, stateStruct.position.z + rngOnGnd);

                // correct the covariance
                Popt = Popt - K_OPT * H_OPT * Popt;

                // prevent the state variances from becoming badly conditioned
                Popt = MAX(Popt,1E-6f);
            }
        }
    }
}

/*
 * Fuse angular motion compensated optical flow rates using explicit algebraic equations generated with Matlab symbolic toolbox.
 * The script file used to generate these and other equations in this filter can be found here:
 * https://github.com/PX4/ecl/blob/master/matlab/scripts/Inertial%20Nav%20EKF/GenerateNavFilterEquations.m
 * Requires a valid terrain height estimate.
 *
 * really_fuse should be true to actually fuse into the main filter, false to only calculate variances
*/
void NavEKF3_core::FuseOptFlow(const of_elements &ofDataDelayed, bool really_fuse)
{
    Vector24 H_LOS;
    Vector2 losPred;

    // Copy required states to local variable names
    ftype q0  = stateStruct.quat[0];
    ftype q1 = stateStruct.quat[1];
    ftype q2 = stateStruct.quat[2];
    ftype q3 = stateStruct.quat[3];
    ftype vn = stateStruct.velocity.x;
    ftype ve = stateStruct.velocity.y;
    ftype vd = stateStruct.velocity.z;
    ftype pd = stateStruct.position.z;

    // Default is the terrain estimator AGL (terrainState - pd, where pd is the main filter's vertical position)
    // constrain height above ground to be above range measured on ground
    ftype heightAboveGndEst = MAX((terrainState - pd), rngOnGnd);

#if EK3_FEATURE_OPTFLOW_SRTM
    // if ground offset (aka terrainState) is not valid, use SRTM altitude. terrain_srtm_alt
    // is positive up from the origin where pd and terrainState above are positive down
    terrain_srtm_alt_valid = (terrain_srtm_alt_ms != 0) &&
                             ((imuSampleTime_ms - terrain_srtm_alt_ms) < TERRAIN_SRTM_ALT_TIMEOUT_MS);
    if (!gndOffsetValid && terrain_srtm_alt_valid) {
        heightAboveGndEst = MAX((-pd) - terrain_srtm_alt, rngOnGnd);
    }
#endif

#if EK3_FEATURE_OPTFLOW_AGL_KF
    // AGL KF override: use the IMU-aided AGL KF estimate when enabled and valid,
    // instead of terrainState-pd which can drift when the main filter's vertical position
    // state is unreliable (e.g. poor altitude source, sensor outage, or ground effect).
    if (frontend->option_is_enabled(NavEKF3::Option::AglKfForOptflow) && aglKf.valid) {
        heightAboveGndEst = MAX(aglKf.hgt, rngOnGnd);
    }
#endif

    // calculate range from ground plain to centre of sensor fov assuming flat earth
    ftype range = constrain_ftype((heightAboveGndEst/prevTnb.c.z),rngOnGnd,1000.0f);

    // correct range for flow sensor offset body frame position offset
    // the corrected value is the predicted range from the sensor focal point to the
    // centre of the image on the ground assuming flat terrain
    Vector3F posOffsetBody = ofDataDelayed.body_offset - accelPosOffset;
    if (!posOffsetBody.is_zero()) {
        Vector3F posOffsetEarth = prevTnb.mul_transpose(posOffsetBody);
        range -= posOffsetEarth.z / prevTnb.c.z;
    }
    
    bool rangeIsEstimated = true;
#if APM_BUILD_TYPE(APM_BUILD_Rover)
    // override with user specified height (if given, for rover)
    if (ofDataDelayed.heightOverride > 0) {
        range = ofDataDelayed.heightOverride;
        rangeIsEstimated = false;
    }
#endif

    // a flow sensor cannot focus on the ground below its minimum altitude and returns values that are
    // not motion. Don't fuse them but still calculate the innovations so they can be reported.
    // On the ground before takeoff the flow is fused as zero instead, see SelectFlowFusion(),
    // so that relative aiding is not lost. Skipped if the altitude is a user specified override
    flowRngBelowAltMin = takeOffDetected && rangeIsEstimated && (range < ofDataDelayed.altMin);
    if (flowRngBelowAltMin) {
        really_fuse = false;
    }

#if EK3_FEATURE_OPTFLOW_AGL_KF
    if (really_fuse && flowVelInitPending && InitVelocityFromFlow(ofDataDelayed, range, posOffsetBody)) {
        // the velocity was solved from this sample, so fusing it as well would count it twice; it
        // still counts as flow fused for relative aiding's timeout
        prevFlowFuseTime_ms = imuSampleTime_ms;
        flowWithheld_ms = 0;
        return;
    }

    // an axis rejected for this long while the other passes is locked out, see below
    const uint32_t FLOW_AXIS_LOCKOUT_MS = 500;
    // neither axis can pass a sample through a dropout, a tilt past the flow limit, a dip below the
    // focus altitude or flow faster than EK3_FLOW_MAX, so neither is locked out there: without this
    // the first sample back that fails one axis would count the whole spell as a lockout and reset
    // at once. A spell is a gap longer than half a lockout, so at least half of any lockout was
    // tested, and longer than the 200 ms one dropped sample leaves at 10 Hz. A source slower than
    // 4 Hz has that gap at every sample, so a lockout of its flow is not recovered
    if (really_fuse && (fabsF(ofDataDelayed.flowRadXY.x) < frontend->_maxFlowRate) &&
        (fabsF(ofDataDelayed.flowRadXY.y) < frontend->_maxFlowRate)) {
        if ((imuSampleTime_ms - flowTestTime_ms) > FLOW_AXIS_LOCKOUT_MS / 2) {
            flowFuseTimeAxis_ms[0] = flowFuseTimeAxis_ms[1] = imuSampleTime_ms;
        }
        flowTestTime_ms = imuSampleTime_ms;
    }
#endif

    // Fuse X and Y axis measurements sequentially assuming observation errors are uncorrelated
    for (uint8_t obsIndex=0; obsIndex<=1; obsIndex++) { // fuse X axis data first

        // calculate relative velocity in sensor frame including the relative motion due to rotation
        const Vector3F relVelSensor = (prevTnb * stateStruct.velocity) + (ofDataDelayed.bodyRadXYZ % posOffsetBody);

        // divide velocity by range to get predicted angular LOS rates relative to X and Y axes
        losPred[0] =  relVelSensor.y/range;
        losPred[1] = -relVelSensor.x/range;

        // calculate observation jacobians and Kalman gains
        memset(&H_LOS[0], 0, sizeof(H_LOS));
        uint32_t kalman_mask = 0;
        if (obsIndex == 0) {
            // calculate X axis observation Jacobian
            ftype t2 = 1.0f / range;
            H_LOS[0] = t2*(q1*vd*2.0f+q0*ve*2.0f-q3*vn*2.0f);
            H_LOS[1] = t2*(q0*vd*2.0f-q1*ve*2.0f+q2*vn*2.0f);
            H_LOS[2] = t2*(q3*vd*2.0f+q2*ve*2.0f+q1*vn*2.0f);
            H_LOS[3] = -t2*(q2*vd*-2.0f+q3*ve*2.0f+q0*vn*2.0f);
            H_LOS[4] = -t2*(q0*q3*2.0f-q1*q2*2.0f);
            H_LOS[5] = t2*(q0*q0-q1*q1+q2*q2-q3*q3);
            H_LOS[6] = t2*(q0*q1*2.0f+q2*q3*2.0f);

            // calculate intermediate variables for the X observation innovation variance and Kalman gains
            ftype t3 = q1*vd*2.0f;
            ftype t4 = q0*ve*2.0f;
            ftype t11 = q3*vn*2.0f;
            ftype t5 = t3+t4-t11;
            ftype t6 = q0*q3*2.0f;
            ftype t29 = q1*q2*2.0f;
            ftype t7 = t6-t29;
            ftype t8 = q0*q1*2.0f;
            ftype t9 = q2*q3*2.0f;
            ftype t10 = t8+t9;
            ftype t12 = P[0][0]*t2*t5;
            ftype t13 = q0*vd*2.0f;
            ftype t14 = q2*vn*2.0f;
            ftype t28 = q1*ve*2.0f;
            ftype t15 = t13+t14-t28;
            ftype t16 = q3*vd*2.0f;
            ftype t17 = q2*ve*2.0f;
            ftype t18 = q1*vn*2.0f;
            ftype t19 = t16+t17+t18;
            ftype t20 = q3*ve*2.0f;
            ftype t21 = q0*vn*2.0f;
            ftype t30 = q2*vd*2.0f;
            ftype t22 = t20+t21-t30;
            ftype t23 = q0*q0;
            ftype t24 = q1*q1;
            ftype t25 = q2*q2;
            ftype t26 = q3*q3;
            ftype t27 = t23-t24+t25-t26;
            ftype t31 = P[1][1]*t2*t15;
            ftype t32 = P[6][0]*t2*t10;
            ftype t33 = P[1][0]*t2*t15;
            ftype t34 = P[2][0]*t2*t19;
            ftype t35 = P[5][0]*t2*t27;
            ftype t79 = P[4][0]*t2*t7;
            ftype t80 = P[3][0]*t2*t22;
            ftype t36 = t12+t32+t33+t34+t35-t79-t80;
            ftype t37 = t2*t5*t36;
            ftype t38 = P[6][1]*t2*t10;
            ftype t39 = P[0][1]*t2*t5;
            ftype t40 = P[2][1]*t2*t19;
            ftype t41 = P[5][1]*t2*t27;
            ftype t81 = P[4][1]*t2*t7;
            ftype t82 = P[3][1]*t2*t22;
            ftype t42 = t31+t38+t39+t40+t41-t81-t82;
            ftype t43 = t2*t15*t42;
            ftype t44 = P[6][2]*t2*t10;
            ftype t45 = P[0][2]*t2*t5;
            ftype t46 = P[1][2]*t2*t15;
            ftype t47 = P[2][2]*t2*t19;
            ftype t48 = P[5][2]*t2*t27;
            ftype t83 = P[4][2]*t2*t7;
            ftype t84 = P[3][2]*t2*t22;
            ftype t49 = t44+t45+t46+t47+t48-t83-t84;
            ftype t50 = t2*t19*t49;
            ftype t51 = P[6][3]*t2*t10;
            ftype t52 = P[0][3]*t2*t5;
            ftype t53 = P[1][3]*t2*t15;
            ftype t54 = P[2][3]*t2*t19;
            ftype t55 = P[5][3]*t2*t27;
            ftype t85 = P[4][3]*t2*t7;
            ftype t86 = P[3][3]*t2*t22;
            ftype t56 = t51+t52+t53+t54+t55-t85-t86;
            ftype t57 = P[6][5]*t2*t10;
            ftype t58 = P[0][5]*t2*t5;
            ftype t59 = P[1][5]*t2*t15;
            ftype t60 = P[2][5]*t2*t19;
            ftype t61 = P[5][5]*t2*t27;
            ftype t88 = P[4][5]*t2*t7;
            ftype t89 = P[3][5]*t2*t22;
            ftype t62 = t57+t58+t59+t60+t61-t88-t89;
            ftype t63 = t2*t27*t62;
            ftype t64 = P[6][4]*t2*t10;
            ftype t65 = P[0][4]*t2*t5;
            ftype t66 = P[1][4]*t2*t15;
            ftype t67 = P[2][4]*t2*t19;
            ftype t68 = P[5][4]*t2*t27;
            ftype t90 = P[4][4]*t2*t7;
            ftype t91 = P[3][4]*t2*t22;
            ftype t69 = t64+t65+t66+t67+t68-t90-t91;
            ftype t70 = P[6][6]*t2*t10;
            ftype t71 = P[0][6]*t2*t5;
            ftype t72 = P[1][6]*t2*t15;
            ftype t73 = P[2][6]*t2*t19;
            ftype t74 = P[5][6]*t2*t27;
            ftype t93 = P[4][6]*t2*t7;
            ftype t94 = P[3][6]*t2*t22;
            ftype t75 = t70+t71+t72+t73+t74-t93-t94;
            ftype t76 = t2*t10*t75;
            ftype t87 = t2*t22*t56;
            ftype t92 = t2*t7*t69;
            ftype t77 = R_LOS+t37+t43+t50+t63+t76-t87-t92;
            ftype t78;

            // calculate innovation variance for X axis observation and protect against a badly conditioned calculation
            if (t77 > R_LOS) {
                t78 = 1.0f/t77;
                faultStatus.bad_xflow = false;
            } else {
                t77 = R_LOS;
                t78 = 1.0f/R_LOS;
                faultStatus.bad_xflow = true;
                // stop fusing, but still run the axis lockout check below
                break;
            }
            flowVarInnov[0] = t77;

            // calculate innovation for X axis observation
            // flowInnovTime_ms will be updated when Y-axis innovations are calculated
            flowInnov[0] = losPred[0] - ofDataDelayed.flowRadXYcomp.x;

            // calculate Kalman gains for X-axis observation
            Kfusion[0] = t78*(t12-P[0][4]*t2*t7+P[0][1]*t2*t15+P[0][6]*t2*t10+P[0][2]*t2*t19-P[0][3]*t2*t22+P[0][5]*t2*t27);
            Kfusion[1] = t78*(t31+P[1][0]*t2*t5-P[1][4]*t2*t7+P[1][6]*t2*t10+P[1][2]*t2*t19-P[1][3]*t2*t22+P[1][5]*t2*t27);
            Kfusion[2] = t78*(t47+P[2][0]*t2*t5-P[2][4]*t2*t7+P[2][1]*t2*t15+P[2][6]*t2*t10-P[2][3]*t2*t22+P[2][5]*t2*t27);
            Kfusion[3] = t78*(-t86+P[3][0]*t2*t5-P[3][4]*t2*t7+P[3][1]*t2*t15+P[3][6]*t2*t10+P[3][2]*t2*t19+P[3][5]*t2*t27);
            Kfusion[4] = t78*(-t90+P[4][0]*t2*t5+P[4][1]*t2*t15+P[4][6]*t2*t10+P[4][2]*t2*t19-P[4][3]*t2*t22+P[4][5]*t2*t27);
            Kfusion[5] = t78*(t61+P[5][0]*t2*t5-P[5][4]*t2*t7+P[5][1]*t2*t15+P[5][6]*t2*t10+P[5][2]*t2*t19-P[5][3]*t2*t22);
            Kfusion[6] = t78*(t70+P[6][0]*t2*t5-P[6][4]*t2*t7+P[6][1]*t2*t15+P[6][2]*t2*t19-P[6][3]*t2*t22+P[6][5]*t2*t27);

            // values to calculate in Kfusion (others are set to zero, indices 0-6 ignored)
            kalman_mask = (1<<7) | (1<<8) | (1<<9);

            if (!inhibitDelAngBiasStates) {
                kalman_mask |= (1<<10) | (1<<11);
                if (recentYawFusion()) {
                    kalman_mask |= (1<<12);
                }
            }

            if (!inhibitDelVelBiasStates && !badIMUdata) {
                for (uint8_t index = 0; index < 3; index++) {
                    const uint8_t stateIndex = index + 13;
                    if (!dvelBiasAxisInhibit[index]) {
                        kalman_mask |= (1<<stateIndex);
                    }
                }
            }

            if (!inhibitMagStates) {
                kalman_mask |= (1<<16) | (1<<17) | (1<<18) | (1<<19) | (1<<20) | (1<<21);
            }

            if (!inhibitWindStates && !treatWindStatesAsTruth) {
                kalman_mask |= (1<<22) | (1<<23);
            }

            for (auto i=7; i<24; i++) { // 0-6 are already computed
                ftype res = 0;
                if (kalman_mask & (1<<i)) {
                    res = t78*(P[i][0]*t2*t5-P[i][4]*t2*t7+P[i][1]*t2*t15+P[i][6]*t2*t10+P[i][2]*t2*t19-P[i][3]*t2*t22+P[i][5]*t2*t27);
                }
                Kfusion[i] = res;
            }
        } else {

            // calculate Y axis observation Jacobian
            ftype t2 = 1.0f / range;
            H_LOS[0] = -t2*(q2*vd*-2.0f+q3*ve*2.0f+q0*vn*2.0f);
            H_LOS[1] = -t2*(q3*vd*2.0f+q2*ve*2.0f+q1*vn*2.0f);
            H_LOS[2] = t2*(q0*vd*2.0f-q1*ve*2.0f+q2*vn*2.0f);
            H_LOS[3] = -t2*(q1*vd*2.0f+q0*ve*2.0f-q3*vn*2.0f);
            H_LOS[4] = -t2*(q0*q0+q1*q1-q2*q2-q3*q3);
            H_LOS[5] = -t2*(q0*q3*2.0f+q1*q2*2.0f);
            H_LOS[6] = t2*(q0*q2*2.0f-q1*q3*2.0f);

            // calculate intermediate variables for the Y observation innovation variance and Kalman gains
            ftype t3 = q3*ve*2.0f;
            ftype t4 = q0*vn*2.0f;
            ftype t11 = q2*vd*2.0f;
            ftype t5 = t3+t4-t11;
            ftype t6 = q0*q3*2.0f;
            ftype t7 = q1*q2*2.0f;
            ftype t8 = t6+t7;
            ftype t9 = q0*q2*2.0f;
            ftype t28 = q1*q3*2.0f;
            ftype t10 = t9-t28;
            ftype t12 = P[0][0]*t2*t5;
            ftype t13 = q3*vd*2.0f;
            ftype t14 = q2*ve*2.0f;
            ftype t15 = q1*vn*2.0f;
            ftype t16 = t13+t14+t15;
            ftype t17 = q0*vd*2.0f;
            ftype t18 = q2*vn*2.0f;
            ftype t29 = q1*ve*2.0f;
            ftype t19 = t17+t18-t29;
            ftype t20 = q1*vd*2.0f;
            ftype t21 = q0*ve*2.0f;
            ftype t30 = q3*vn*2.0f;
            ftype t22 = t20+t21-t30;
            ftype t23 = q0*q0;
            ftype t24 = q1*q1;
            ftype t25 = q2*q2;
            ftype t26 = q3*q3;
            ftype t27 = t23+t24-t25-t26;
            ftype t31 = P[1][1]*t2*t16;
            ftype t32 = P[5][0]*t2*t8;
            ftype t33 = P[1][0]*t2*t16;
            ftype t34 = P[3][0]*t2*t22;
            ftype t35 = P[4][0]*t2*t27;
            ftype t80 = P[6][0]*t2*t10;
            ftype t81 = P[2][0]*t2*t19;
            ftype t36 = t12+t32+t33+t34+t35-t80-t81;
            ftype t37 = t2*t5*t36;
            ftype t38 = P[5][1]*t2*t8;
            ftype t39 = P[0][1]*t2*t5;
            ftype t40 = P[3][1]*t2*t22;
            ftype t41 = P[4][1]*t2*t27;
            ftype t82 = P[6][1]*t2*t10;
            ftype t83 = P[2][1]*t2*t19;
            ftype t42 = t31+t38+t39+t40+t41-t82-t83;
            ftype t43 = t2*t16*t42;
            ftype t44 = P[5][2]*t2*t8;
            ftype t45 = P[0][2]*t2*t5;
            ftype t46 = P[1][2]*t2*t16;
            ftype t47 = P[3][2]*t2*t22;
            ftype t48 = P[4][2]*t2*t27;
            ftype t79 = P[2][2]*t2*t19;
            ftype t84 = P[6][2]*t2*t10;
            ftype t49 = t44+t45+t46+t47+t48-t79-t84;
            ftype t50 = P[5][3]*t2*t8;
            ftype t51 = P[0][3]*t2*t5;
            ftype t52 = P[1][3]*t2*t16;
            ftype t53 = P[3][3]*t2*t22;
            ftype t54 = P[4][3]*t2*t27;
            ftype t86 = P[6][3]*t2*t10;
            ftype t87 = P[2][3]*t2*t19;
            ftype t55 = t50+t51+t52+t53+t54-t86-t87;
            ftype t56 = t2*t22*t55;
            ftype t57 = P[5][4]*t2*t8;
            ftype t58 = P[0][4]*t2*t5;
            ftype t59 = P[1][4]*t2*t16;
            ftype t60 = P[3][4]*t2*t22;
            ftype t61 = P[4][4]*t2*t27;
            ftype t88 = P[6][4]*t2*t10;
            ftype t89 = P[2][4]*t2*t19;
            ftype t62 = t57+t58+t59+t60+t61-t88-t89;
            ftype t63 = t2*t27*t62;
            ftype t64 = P[5][5]*t2*t8;
            ftype t65 = P[0][5]*t2*t5;
            ftype t66 = P[1][5]*t2*t16;
            ftype t67 = P[3][5]*t2*t22;
            ftype t68 = P[4][5]*t2*t27;
            ftype t90 = P[6][5]*t2*t10;
            ftype t91 = P[2][5]*t2*t19;
            ftype t69 = t64+t65+t66+t67+t68-t90-t91;
            ftype t70 = t2*t8*t69;
            ftype t71 = P[5][6]*t2*t8;
            ftype t72 = P[0][6]*t2*t5;
            ftype t73 = P[1][6]*t2*t16;
            ftype t74 = P[3][6]*t2*t22;
            ftype t75 = P[4][6]*t2*t27;
            ftype t92 = P[6][6]*t2*t10;
            ftype t93 = P[2][6]*t2*t19;
            ftype t76 = t71+t72+t73+t74+t75-t92-t93;
            ftype t85 = t2*t19*t49;
            ftype t94 = t2*t10*t76;
            ftype t77 = R_LOS+t37+t43+t56+t63+t70-t85-t94;
            ftype t78;

            // calculate innovation variance for Y axis observation and protect against a badly conditioned calculation
            if (t77 > R_LOS) {
                t78 = 1.0f/t77;
                faultStatus.bad_yflow = false;
            } else {
                t77 = R_LOS;
                t78 = 1.0f/R_LOS;
                faultStatus.bad_yflow = true;
                // stop fusing, but still run the axis lockout check below
                break;
            }
            flowVarInnov[1] = t77;

            // calculate innovation for Y observation
            flowInnov[1] = losPred[1] - ofDataDelayed.flowRadXYcomp.y;
            flowInnovTime_ms = dal.millis();

            // calculate Kalman gains for the Y-axis observation
            Kfusion[0] = -t78*(t12+P[0][5]*t2*t8-P[0][6]*t2*t10+P[0][1]*t2*t16-P[0][2]*t2*t19+P[0][3]*t2*t22+P[0][4]*t2*t27);
            Kfusion[1] = -t78*(t31+P[1][0]*t2*t5+P[1][5]*t2*t8-P[1][6]*t2*t10-P[1][2]*t2*t19+P[1][3]*t2*t22+P[1][4]*t2*t27);
            Kfusion[2] = -t78*(-t79+P[2][0]*t2*t5+P[2][5]*t2*t8-P[2][6]*t2*t10+P[2][1]*t2*t16+P[2][3]*t2*t22+P[2][4]*t2*t27);
            Kfusion[3] = -t78*(t53+P[3][0]*t2*t5+P[3][5]*t2*t8-P[3][6]*t2*t10+P[3][1]*t2*t16-P[3][2]*t2*t19+P[3][4]*t2*t27);
            Kfusion[4] = -t78*(t61+P[4][0]*t2*t5+P[4][5]*t2*t8-P[4][6]*t2*t10+P[4][1]*t2*t16-P[4][2]*t2*t19+P[4][3]*t2*t22);
            Kfusion[5] = -t78*(t64+P[5][0]*t2*t5-P[5][6]*t2*t10+P[5][1]*t2*t16-P[5][2]*t2*t19+P[5][3]*t2*t22+P[5][4]*t2*t27);
            Kfusion[6] = -t78*(-t92+P[6][0]*t2*t5+P[6][5]*t2*t8+P[6][1]*t2*t16-P[6][2]*t2*t19+P[6][3]*t2*t22+P[6][4]*t2*t27);

            // values to calculate in Kfusion (others are set to zero, indices 0-6 ignored)
            kalman_mask = (1<<7) | (1<<8) | (1<<9);

            if (!inhibitDelAngBiasStates) {
                kalman_mask |= (1<<10) | (1<<11);
                if (recentYawFusion()) {
                    kalman_mask |= (1<<12);
                }
            }

            if (!inhibitDelVelBiasStates && !badIMUdata) {
                for (uint8_t index = 0; index < 3; index++) {
                    const uint8_t stateIndex = index + 13;
                    if (!dvelBiasAxisInhibit[index]) {
                        kalman_mask |= (1<<stateIndex);
                    }
                }
            }

            if (!inhibitMagStates) {
                kalman_mask |= (1<<16) | (1<<17) | (1<<18) | (1<<19) | (1<<20) | (1<<21);
            }

            if (!inhibitWindStates && !treatWindStatesAsTruth) {
                kalman_mask |= (1<<22) | (1<<23);
            }

            for (auto i=7; i<24; i++) { // 0-6 are already computed
                ftype res = 0;
                if (kalman_mask & (1<<i)) {
                    res = -t78*(P[i][0]*t2*t5+P[i][5]*t2*t8-P[i][6]*t2*t10+P[i][1]*t2*t16-P[i][2]*t2*t19+P[i][3]*t2*t22+P[i][4]*t2*t27);
                }
                Kfusion[i] = res;
            }
        }

        // calculate the innovation consistency test ratio
        flowTestRatio[obsIndex] = sq(flowInnov[obsIndex]) / (sq(MAX(0.01f * (ftype)frontend->_flowInnovGate, 1.0f)) * flowVarInnov[obsIndex]);

        // Check the innovation for consistency and don't fuse if out of bounds or flow is too fast to be reliable
        if (really_fuse && (flowTestRatio[obsIndex]) < 1.0f && (ofDataDelayed.flowRadXY.x < frontend->_maxFlowRate) && (ofDataDelayed.flowRadXY.y < frontend->_maxFlowRate)) {
            // record the last time observations were accepted for fusion
            prevFlowFuseTime_ms = imuSampleTime_ms;
            flowWithheld_ms = 0;
#if EK3_FEATURE_OPTFLOW_AGL_KF
            // record per-axis acceptance so a single-axis lockout can be detected
            flowFuseTimeAxis_ms[obsIndex] = imuSampleTime_ms;
#endif
            flowPassTimeAxis_ms[obsIndex] = imuSampleTime_ms;
            // notify first time only
            if (!flowFusionActive) {
                flowFusionActive = true;
                GCS_SEND_TEXT(MAV_SEVERITY_INFO, "EKF3 IMU%u fusing optical flow",(unsigned)imu_index);
            }

            // correct the covariance P = (I - K*H)*P = P - K*H*P. take advantage of
            // the zero elements of H to reduce the number of operations.
            for (unsigned i = 0; i<=stateIndexLim; i++) {
                // j as the inner loop allows the compiler to hoist the KH product
                // to save computation, and do the inner indexing more efficiently.
                for (unsigned j = 0; j<=stateIndexLim; j++) {
                    ftype res = 0;
                    res += (Kfusion[i] * H_LOS[0]) * P[0][j];
                    res += (Kfusion[i] * H_LOS[1]) * P[1][j];
                    res += (Kfusion[i] * H_LOS[2]) * P[2][j];
                    res += (Kfusion[i] * H_LOS[3]) * P[3][j];
                    res += (Kfusion[i] * H_LOS[4]) * P[4][j];
                    res += (Kfusion[i] * H_LOS[5]) * P[5][j];
                    res += (Kfusion[i] * H_LOS[6]) * P[6][j];
                    KHP[i][j] = res;
                }
            }
            // a masked state's covariance with the others is still corrected, in KHP's
            // column only: copy it to the row, or symmetrising applies half of it
            for (uint16_t i = 7; i<=stateIndexLim; i++) {
                if (!(kalman_mask & (1U<<i))) {
                    for (uint16_t j = 0; j<=stateIndexLim; j++) {
                        KHP[i][j] = KHP[j][i];
                    }
                }
            }

            // finish fusion from KHP and Kfusion
            if (FinishFusion(flowInnov[obsIndex])) {
                // fault, record bad axis
                if (obsIndex == 0) {
                    faultStatus.bad_xflow = true;
                } else if (obsIndex == 1) {
                    faultStatus.bad_yflow = true;
                }

            }
        }
    }

#if EK3_FEATURE_OPTFLOW_AGL_KF
    // Recover from a single-axis flow innovation lockout. When one axis is rejected for longer than
    // FLOW_AXIS_LOCKOUT_MS while the other keeps passing, the rejected axis's velocity component
    // diverges undetected because the healthy axis keeps the shared flow-fusion timer fresh, so the
    // 5 s AID_RELATIVE timeout never fires. Re-anchor horizontal velocity to the flow measurement,
    // scaled by the height flowResetHeight() gives, so require one.
    const uint32_t FLOW_RESET_WINDOW_MS = 20000;
    const uint32_t FLOW_RESET_DEFER_REPORT_MS = 10000;
    const uint32_t FLOW_RESET_PAUSE_MIN_MS = 5000;
    const uint32_t FLOW_RESET_PAUSE_MAX_MS = 40000;
    // while odometry or an external velocity passes its own checks it holds the velocity, so a flow axis
    // that disagrees is the one at fault. Its timers run on, so it is still recovered if that source stops
    // for the 5 s setAidingMode() gives body odometry
    const uint32_t OTHER_VEL_SOURCE_TIMEOUT_MS = 5000;
    // flow about body X measures the velocity along body Y, and about Y along X, so look at that axis alone
    const uint8_t lockedVelAxis = (imuSampleTime_ms - flowFuseTimeAxis_ms[0]) > (imuSampleTime_ms - flowFuseTimeAxis_ms[1]) ? 1 : 0;
    const bool otherVelSourcePassing = (imuSampleTime_ms - otherVelPassTime_ms[lockedVelAxis]) < OTHER_VEL_SOURCE_TIMEOUT_MS;
    // where it holds the other axis alone, a reset of the locked one leaves that axis to it
    const bool otherVelSourceHoldsPassingAxis = (imuSampleTime_ms - otherVelPassTime_ms[1 - lockedVelAxis]) < OTHER_VEL_SOURCE_TIMEOUT_MS;
    FlowResetHeight resetHgt;
    if (really_fuse && !flowVelResetUnhealthy && !otherVelSourcePassing && flowResetHeight(resetHgt) &&
        PV_AidingMode == AID_RELATIVE && takeOffDetected &&
        (fabsF(ofDataDelayed.flowRadXY.x) < frontend->_maxFlowRate) &&
        (fabsF(ofDataDelayed.flowRadXY.y) < frontend->_maxFlowRate)) {
        const uint32_t stale0 = imuSampleTime_ms - flowFuseTimeAxis_ms[0];
        const uint32_t stale1 = imuSampleTime_ms - flowFuseTimeAxis_ms[1];
        // paused after a burst of resets, a lockout is left alone: not deferred, reset or latched
        const bool resetsPaused = (flowVelResetPauseStart_ms != 0) &&
                                  (imuSampleTime_ms - flowVelResetPauseStart_ms) < flowVelResetPause_ms;
        // one axis locked out, the other still passing
        const bool axisLockout = !resetsPaused &&
                                 (MAX(stale0, stale1) > FLOW_AXIS_LOCKOUT_MS) &&
                                 (MIN(stale0, stale1) < FLOW_AXIS_LOCKOUT_MS);
        const FlowResetRange rangeState = flowResetRangeState(ofDataDelayed, range, resetHgt);
        // a fast rotation can corrupt both axes at once, so reset only on a sample the other axis passed
        const bool otherAxisPassed = MIN(stale0, stale1) == 0;
        if (axisLockout && rangeState != FlowResetRange::Good) {
            // deferred, not refused: the axis timers are left alone so the first sample after a
            // range fusion returns still recovers, and nothing latches on a lockout this path
            // could not have acted on. Report it, because otherwise the divergence is silent. Each
            // reason has its own timer, as a range that goes stale and then restarts is two events
            uint32_t &deferReportTime_ms = flowVelResetDeferTime_ms[uint8_t(rangeState) - 1];
            if (deferReportTime_ms == 0 ||
                (imuSampleTime_ms - deferReportTime_ms) > FLOW_RESET_DEFER_REPORT_MS) {
                deferReportTime_ms = imuSampleTime_ms;
                GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "EKF3 IMU%u flow recovery deferred, range %s",
                              (unsigned)imu_index, rangeState == FlowResetRange::Stale ? "stale" :
                              (rangeState == FlowResetRange::Restarted ? "restarted" : "step"));
            }
        } else if (axisLockout &&
                   (frontend->_flowQualMin > 0) && (ofDataDelayed.quality < frontend->_flowQualMin)) {
            // the sensor reports this sample as poor, so re-anchoring to it is as likely to adopt a
            // sensor fault as to correct a state error. Stop recovering lockouts, and flow-only relative aiding.
            // the run start first: a sample on the sensor's bus thread may test the latch between the two
            flowQualRecoverStart_ms = 0;
            flowVelResetUnhealthy = true;
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "EKF3 IMU%u flow quality %u too low to recover",
                          (unsigned)imu_index, (unsigned)ofDataDelayed.quality);
        } else if (axisLockout && otherAxisPassed && ResetVelocityToFlow(ofDataDelayed, range, resetHgt.var, posOffsetBody,
                                                                         otherVelSourceHoldsPassingAxis && lockedVelAxis == 1,
                                                                         otherVelSourceHoldsPassingAxis && lockedVelAxis == 0)) {
            flowVelResetAxis_ms[(stale0 > stale1) ? 0 : 1] = imuSampleTime_ms;
            flowFuseTimeAxis_ms[0] = flowFuseTimeAxis_ms[1] = imuSampleTime_ms;
            if (flowVelResetCount < UINT8_MAX) {
                flowVelResetCount++;
            }
            flowVelResetTimes_ms[flowVelResetNext] = imuSampleTime_ms;
            flowVelResetNext = (flowVelResetNext + 1) % FLOW_RESET_MAX_IN_WINDOW;
            const uint32_t oldestReset_ms = flowVelResetTimes_ms[flowVelResetNext];
            if (!frontend->option_is_enabled(NavEKF3::Option::QuietFlowVelResets)) {
                GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "EKF3 IMU%u flow vel reset %u (axis lockout)",
                              (unsigned)imu_index, (unsigned)flowVelResetCount);
            }
            if (oldestReset_ms != 0 && (imuSampleTime_ms - oldestReset_ms) <= FLOW_RESET_WINDOW_MS) {
                // five within 20 s is most likely hard manoeuvring rather than a failed sensor, so
                // pause the resets rather than give up on flow, for longer at each burst unless this
                // one began after a quiet spell. Flow aiding carries on meanwhile, and a locked axis is
                // left as it was before this recovery
                if (flowVelResetPause_ms == 0 ||
                    (oldestReset_ms - (flowVelResetPauseStart_ms + flowVelResetPause_ms)) > 2 * flowVelResetPause_ms) {
                    flowVelResetPause_ms = FLOW_RESET_PAUSE_MIN_MS;
                } else {
                    flowVelResetPause_ms = MIN(flowVelResetPause_ms * 2, FLOW_RESET_PAUSE_MAX_MS);
                }
                flowVelResetPauseStart_ms = imuSampleTime_ms;
                memset(flowVelResetTimes_ms, 0, sizeof(flowVelResetTimes_ms));
                flowVelResetNext = 0;
                GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "EKF3 IMU%u flow vel resets paused %us",
                              (unsigned)imu_index, (unsigned)(flowVelResetPause_ms / 1000));
            }
        }
    }

    // Landed, the flow is scaled by the range finder's ground clearance and, before takeoff is
    // detected, taken as zero (above). Fused at its own noise, that zero makes the velocity far more
    // certain than an assumption is worth, so a velocity error of a few tenths of a m/s that a
    // touchdown left predicts several rad/s and the axis it lies along is rejected for as long as the
    // vehicle sits there, while an accel bias walks the velocity away; and the vehicle lifts off sure
    // of a zero, rejecting the flow that measures its first motion. That the vehicle is still is an
    // assumption, which its report that it has landed and a range finder reading the floor support
    // but a takeoff ramp or a moving deck can break, so for as long as it holds, keep the velocity's
    // variance at what the assumption is worth: the noise a synthetic zero velocity is fused with on
    // the ground, or the whole of the speed estimate if that is more, as an error built up through a
    // lockout is. Nothing is scaled by the height, so of the reset's range tests only a current range
    // is needed
    const ftype FLOW_FLOOR_RANGE_MARGIN_M = 0.1f;   // a range this far above the ground clearance reads takeoff, as detectOptFlowTakeoff() takes it
    if (really_fuse && motorsArmed && dal.get_vehicle_landed() && !takeOffDetected &&
        flowResetHeight(resetHgt) && (flowResetRangeState(ofDataDelayed, range, resetHgt) != FlowResetRange::Stale) &&
        (rngAtSensor_m * prevTnb.c.z < rngOnGnd + FLOW_FLOOR_RANGE_MARGIN_M)) {
        // within the NE velocity variance limit ConstrainVariances() applies
        const ftype landedVelVar = MIN(MAX(sq(MIN(frontend->_noaidHorizNoise, 1.0f)), stateStruct.velocity.xy().length_squared()), 1.0e3f);
        Pmut[4][4] = MAX(P[4][4], landedVelVar);
        Pmut[5][5] = MAX(P[5][5], landedVelVar);
    }
#endif

    // store optical flow rates for use in external calibration
    flowCalSample.timestamp_ms = imuSampleTime_ms;
    flowCalSample.flowRate.x = ofDataDelayed.flowRadXY.x;
    flowCalSample.flowRate.y = ofDataDelayed.flowRadXY.y;
    flowCalSample.bodyRate.x = ofDataDelayed.bodyRadXYZ.x;
    flowCalSample.bodyRate.y = ofDataDelayed.bodyRadXYZ.y;
    flowCalSample.losPred.x = losPred[0];
    flowCalSample.losPred.y = losPred[1];
}

#if EK3_FEATURE_OPTFLOW_AGL_KF
// Reset horizontal velocity to the velocity implied by the optical flow measurement, holding the
// vertical velocity state. Inverts the flow observation model losPred = {relVelSensor.y,
// -relVelSensor.x}/range for the two body axes flow constrains, then solves those two equations
// for north and east velocity. Along a body axis to keep, the horizontal velocity stays the filter's
// own, not one raw sample's. Returns false when the tilt makes that system ill conditioned.
bool NavEKF3_core::ResetVelocityToFlow(const of_elements &ofDataDelayed, ftype range, ftype hgtVar, const Vector3F &posOffsetBody, bool keepX, bool keepY)
{
    // for a rotation matrix this determinant equals prevTnb.c.z, so it is the usual flow tilt check
    const ftype det = prevTnb.a.x * prevTnb.b.y - prevTnb.a.y * prevTnb.b.x;
    if (fabsF(det) < frontend->DCM33FlowMin) {
        return false;
    }

    // body frame velocity the flow measured, less the body rates acting on the sensor lever arm,
    // leaving the two components of prevTnb * velocity that the flow observes
    const Vector3F rotVelSensor = ofDataDelayed.bodyRadXYZ % posOffsetBody;
    const ftype measBodyX = -ofDataDelayed.flowRadXYcomp.y * range - rotVelSensor.x;
    const ftype measBodyY =  ofDataDelayed.flowRadXYcomp.x * range - rotVelSensor.y;

    // move the known vertical state to the right hand side and solve for the horizontal velocity
    const Vector2F &velNE = stateStruct.velocity.xy();
    const ftype rhsX = keepX ? prevTnb.a.xy() * velNE : measBodyX - prevTnb.a.z * stateStruct.velocity.z;
    const ftype rhsY = keepY ? prevTnb.b.xy() * velNE : measBodyY - prevTnb.b.z * stateStruct.velocity.z;
    stateStruct.velocity.x = (rhsX * prevTnb.b.y - rhsY * prevTnb.a.y) / det;
    stateStruct.velocity.y = (rhsY * prevTnb.a.x - rhsX * prevTnb.b.x) / det;

    // both solved equations carry the range and the vertical velocity, so their errors are
    // correlated and the same M^-1 rotates the pair. range is the height/prevTnb.c.z and c.z is det,
    // so the height variance scales by 1/det^2 on the way in.
    const ftype flowVar = sq(MAX(frontend->_flowNoise, 0.05f) * range);
    const ftype rangeVar = hgtVar / sq(det);
    const ftype vertVar = P[6][6];
    const ftype fx = ofDataDelayed.flowRadXYcomp.x;
    const ftype fy = ofDataDelayed.flowRadXYcomp.y;
    const ftype measVarX = keepX ? sq(prevTnb.a.x) * P[4][4] + 2.0f * prevTnb.a.x * prevTnb.a.y * P[4][5] + sq(prevTnb.a.y) * P[5][5] :
                           flowVar + sq(fy) * rangeVar + sq(prevTnb.a.z) * vertVar;
    const ftype measVarY = keepY ? sq(prevTnb.b.x) * P[4][4] + 2.0f * prevTnb.b.x * prevTnb.b.y * P[4][5] + sq(prevTnb.b.y) * P[5][5] :
                           flowVar + sq(fx) * rangeVar + sq(prevTnb.b.z) * vertVar;
    const ftype measCovXY = (keepX || keepY) ? 0.0f : prevTnb.a.z * prevTnb.b.z * vertVar - fy * fx * rangeVar;
    zeroStatesVarCov(4, 5);
    Pmut[4][4] = (sq(prevTnb.b.y) * measVarX - 2.0f * prevTnb.b.y * prevTnb.a.y * measCovXY +
               sq(prevTnb.a.y) * measVarY) / sq(det);
    Pmut[5][5] = (sq(prevTnb.b.x) * measVarX - 2.0f * prevTnb.b.x * prevTnb.a.x * measCovXY +
               sq(prevTnb.a.x) * measVarY) / sq(det);
    Pmut[4][5] = Pmut[5][4] = ((prevTnb.b.y * prevTnb.a.x + prevTnb.a.y * prevTnb.b.x) * measCovXY -
                         prevTnb.b.y * prevTnb.b.x * measVarX -
                         prevTnb.a.y * prevTnb.a.x * measVarY) / sq(det);

    // propagate the reset through the output observer buffer
    for (uint8_t i = 0; i < imu_buffer_length; i++) {
        storedOutput[i].velocity.x = stateStruct.velocity.x;
        storedOutput[i].velocity.y = stateStruct.velocity.y;
    }
    outputDataNew.velocity.x = stateStruct.velocity.x;
    outputDataNew.velocity.y = stateStruct.velocity.y;
    outputDataDelayed.velocity.x = stateStruct.velocity.x;
    outputDataDelayed.velocity.y = stateStruct.velocity.y;
    return true;
}

// true if odometry or an external velocity holds the velocity along a body axis (0 X, 1 Y) in the
// relative aiding now running. The start zeroes the velocity, so a pass from before it counts for
// nothing, and nor does a first weak one after it, so give the source this long to pull it in
bool NavEKF3_core::velAxisHeldSinceStart(uint8_t axis) const
{
    const uint32_t OTHER_VEL_SOURCE_RECENT_MS = 500;
    return ((imuSampleTime_ms - flowVelInitStart_ms) >= OTHER_VEL_SOURCE_RECENT_MS) &&
           ((imuSampleTime_ms - otherVelPassTime_ms[axis]) < OTHER_VEL_SOURCE_RECENT_MS);
}

// InitVelocityFromFlow - relative aiding that starts in flight from none starts at zero
// horizontal velocity, with the variance of a stationary vehicle. A vehicle already moving, a
// thrown one say, then has its flow rejected on the axis its motion lies along until a lockout
// recovery or a timeout. Instead, set the velocity from the first flow sample that passes the
// lockout recovery's tests of the sample's rate and quality and of the range; its test that the
// other axis passed cannot apply, as neither has yet. An AGL KF found lagging a range it does not
// agree with is restarted once, from the next new range reading, as it may have coasted through a
// tumble on held or slant readings, and the samples that confirm the restart are waited for.
// range is the sensor-axis range the flow is scaled by (m) and posOffsetBody the sensor's lever arm (m).
// An axis another source holds is left to it. Returns true if it set the velocity
bool NavEKF3_core::InitVelocityFromFlow(const of_elements &ofDataDelayed, ftype range, const Vector3F &posOffsetBody)
{
    if (!frontend->option_is_enabled(NavEKF3::Option::AglKfForOptflow) || !aglKf.valid ||
        (PV_AidingMode != AID_RELATIVE) || flowVelResetUnhealthy ||
        (fabsF(ofDataDelayed.flowRadXY.x) >= frontend->_maxFlowRate) ||
        (fabsF(ofDataDelayed.flowRadXY.y) >= frontend->_maxFlowRate) ||
        ((frontend->_flowQualMin > 0) && (ofDataDelayed.quality < frontend->_flowQualMin))) {
        return false;
    }
    // MAVLink, MSP, CXOF and UPFLOW sensors send exactly zero flow, at normal quality, in the first
    // frame after a gap, which is what starts aiding again after an outage. Wait for a measured one
    if (ofDataDelayed.flowRadXY.is_zero()) {
        return false;
    }
    // a restart asked for is waited for, as the AGL KF goes on fusing held readings until it comes
    if (aglKfRestartRequested) {
        return false;
    }
    FlowResetHeight resetHgt;
    if (!flowResetHeight(resetHgt)) {
        return false;
    }
    const FlowResetRange rangeState = flowResetRangeState(ofDataDelayed, range, resetHgt);
    if ((rangeState == FlowResetRange::Step) && !flowVelInitRestartedAglKf) {
        flowVelInitRestartedAglKf = true;
        aglKfRestartRequested = true;
        return false;
    }
    if ((rangeState != FlowResetRange::Good) || !ResetVelocityToFlow(ofDataDelayed, range, resetHgt.var, posOffsetBody, velAxisHeldSinceStart(0), velAxisHeldSinceStart(1))) {
        return false;
    }
    flowVelInitPending = false;
    flowFuseTimeAxis_ms[0] = flowFuseTimeAxis_ms[1] = imuSampleTime_ms;
    if (flowVelResetCount < UINT8_MAX) {
        flowVelResetCount++;
    }
    if (!frontend->option_is_enabled(NavEKF3::Option::QuietFlowVelResets)) {
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "EKF3 IMU%u flow velocity set at aiding start", (unsigned)imu_index);
    }
    return true;
}

// The height above ground a flow velocity reset scales by: the AGL KF's while it scales the flow,
// else the main filter's terrain estimate, which the flow is then scaled by. False if a range has not
// measured the terrain estimate in the 5 s it stays valid: with no downward range finder it never
// has, and the flow is scaled by a height nothing checks, so a reset would adopt that height's error
bool NavEKF3_core::flowResetHeight(FlowResetHeight &resetHgt) const
{
    if (frontend->option_is_enabled(NavEKF3::Option::AglKfForOptflow) && aglKf.valid) {
        resetHgt.hgt = aglKf.hgt;
        resetHgt.var = aglKf.cov[0][0];
        resetHgt.rngTime_ms = aglKf.lastRngFuseTime_ms;
        resetHgt.restartUnconfirmed = (aglKfRestartConfirm != 0);
        return true;
    }
    if (!gndOffsetValid) {
        return false;
    }
    resetHgt.hgt = terrainState - stateStruct.position.z;
    if (activeHgtSource == AP_NavEKF_Source::SourceZ::RANGEFINDER) {
        // the ground is the height datum, and the main filter fuses the range as its height
        resetHgt.var = P[9][9];
        resetHgt.rngTime_ms = lastHgtPassTime_ms;
    } else {
        // the terrain estimator takes the vehicle's height as exact, so its variance is the height's
        resetHgt.var = Popt;
        resetHgt.rngTime_ms = gndHgtValidTime_ms;
    }
    // a change of height source is made one update and the height reset to the new source on the
    // next with height data, so until then the height is still the old source's
    resetHgt.restartUnconfirmed = (rngHgtRestartConfirm != 0) || (activeHgtSource != prevHgtSource);
    return true;
}

// true on a lane navigating on flow with a downward range finder to measure the height a flow
// velocity reset scales by, which the lockout recovery needs whether or not the AGL KF runs
bool NavEKF3_core::flowLockoutRecoveryConfigured() const
{
#if AP_RANGEFINDER_ENABLED
    const auto *rng = dal.rangefinder();
    return (frontend->_flowUse == FLOW_USE_NAV) &&
           frontend->sources.useVelXYSource(AP_NavEKF_Source::SourceXY::OPTFLOW, core_index) &&
           (rng != nullptr) && rng->has_orientation(ROTATION_PITCH_270);
#else
    return false;
#endif
}

// Whether the range under a flow sample is fit to scale a velocity reset to it, and if not why not.
// range is the sensor-axis range the flow is scaled by, from the height in resetHgt
NavEKF3_core::FlowResetRange NavEKF3_core::flowResetRangeState(const of_elements &ofDataDelayed, ftype range, const FlowResetHeight &resetHgt) const
{
    // the height stays valid for 5 s without a range fusion, long enough to coast metres low, so
    // require a range recent enough to have produced a median. The copies a backend sends while it
    // holds a reading, as NMEA does for 3 s, are fused too, so the reading itself must be recent
    const uint32_t FLOW_RESET_RANGE_MAX_AGE_MS = 500;
    if (((imuSampleTime_ms - resetHgt.rngTime_ms) >= FLOW_RESET_RANGE_MAX_AGE_MS) ||
        ((imuSampleTime_ms - rngNewReadingTime_ms) >= FLOW_RESET_RANGE_MAX_AGE_MS)) {
        return FlowResetRange::Stale;
    }
    // after a range outage the height restarts from one sample, which the test below then
    // compares with itself, so wait for the samples that follow to confirm it
    if (resetHgt.restartUnconfirmed) {
        return FlowResetRange::Restarted;
    }
    // after a step in the ground, a car bonnet say, the height the reset scales the flow by lags
    // the range for a while. The speed error that puts into the reset, the flow rate times the
    // height difference taken along the sensor axis as range is, may be no more than the flow noise
    // term the reset already allows for
    const ftype rngHgt = MAX(rangeDataDelayed.rng * prevTnb.c.z, rngOnGnd);
    const ftype stepSpdErr = ofDataDelayed.flowRadXYcomp.length() * fabsF(resetHgt.hgt - rngHgt) / prevTnb.c.z;
    if (!(stepSpdErr < MAX(frontend->_flowNoise, 0.05f) * range)) {
        return FlowResetRange::Step;
    }
    return FlowResetRange::Good;
}
#endif // EK3_FEATURE_OPTFLOW_AGL_KF

// retrieve latest corrected optical flow samples (used for calibration)
bool NavEKF3_core::getOptFlowSample(uint32_t& timestamp_ms, Vector2f& flowRate, Vector2f& bodyRate, Vector2f& losPred) const
{
    if (flowCalSample.timestamp_ms != 0) {
        timestamp_ms = flowCalSample.timestamp_ms;
        flowRate = flowCalSample.flowRate;
        bodyRate = flowCalSample.bodyRate;
        losPred = flowCalSample.losPred;
        return true;
    }
    return false;
}

/********************************************************
*                   MISC FUNCTIONS                      *
********************************************************/

#if EK3_FEATURE_OPTFLOW_AGL_KF
// 2-state AGL KF initialisation
// Start with generous uncertainty; the first valid RF measurement will hard-reset the state
void NavEKF3_core::AglKalmanFilter::InitialiseVariables(ftype initialHgt)
{
    hgt = initialHgt;    // assume sitting on ground at minimum range
    vel = 0.0f;
    cov[0][0] = 25.0f;   // 5 m initial std-dev in height
    cov[0][1] = 0.0f;
    cov[1][0] = 0.0f;
    cov[1][1] = 1.0f;    // 1 m/s initial std-dev in velocity
    valid = false;
    lastRngFuseTime_ms = 0;
}

/*
 * 2-state IMU-aided AGL Kalman filter
 *
 * State:       x  = [h_agl (m), v_agl (m/s)]'   (AGL is "up")
 * Transition:  F  = [[1, imuDt], [0, 1]]
 * Input:       u  = -velDotNED.z * imuDt             (gravity-included accel)
 * Noise:       Qvel = sq(EK3_ACC_P_NSE * imuDt)
 *              Qhgt = sq(EK3_TERR_GRAD) * horizDist²
 *
 * Prediction:  x(k+1) = F*x(k) + [0, u]'
 *              P(k+1) = F*P*F' + Q
 *
 * Observation: z = rng * prevTnb.c.z,  H = [1, 0],  R = sq(EK3_RNG_M_NSE)
 * Update:      innov = z - H*x,  innovVar = H*P*H' + R
 *              K = P*H' / innovVar
 *              x += K * innov
 *              P  = (I-KH)*P*(I-KH)' + K*R*K'
 */
void NavEKF3_core::UpdateAglKf()
{
    const ftype imuDt = imuDataDelayed.delVelDT;
    const uint32_t aglKfRngTimeout_ms = 5000;   // mark filter invalid / hard-reset after this gap without RF fusion

    // h_agl(k+1) = h_agl(k) + v_agl(k)*imuDt
    aglKf.hgt += aglKf.vel * imuDt;

    // v_agl(k+1) = v_agl(k) - velDotNED.z*imuDt
    // velDotNED.z is NED-down acceleration (positive = downward, includes gravity).
    // Negate: downward acceleration reduces AGL rate.
    aglKf.vel -= velDotNED.z * imuDt;

    // First-order decay of v_agl toward zero when RF is absent (tau = 2 s).
    // Without range measurements v_agl is unobservable; accumulated IMU bias
    // error will cause it to drift, pulling h_agl to the floor during
    // subsequent climbs.  The decay limits that drift.
    // At the aglKfRngTimeout_ms validity timeout (5 s), |v| is at most
    // exp(-5/2) ~ 8% of its value at last RF fusion, so the hard reset finds v near zero.
    if (!rangeDataToFuse) {
        const ftype tauV = 2.0f;
        aglKf.vel *= expf(-imuDt / tauV);
    }

    // AGL cannot go below the on-ground sensor reading
    aglKf.hgt = MAX(aglKf.hgt, rngOnGnd);

    // ----- Covariance prediction: P = F*P*F' + Q -----
    //
    // F = [[1, imuDt],   state-transition matrix
    //      [0,  1]]
    //
    // Process noise Q:
    //
    // Qhgt — terrain-induced AGL uncertainty during forward flight.
    //   As the vehicle moves horizontally by dist over terrain with unknown gradient "g",
    //   the true AGL changes by ~g * dist.  Since "g" is unknown, we treat it as zero-mean
    //   with std-dev terrGradMax, giving variance: Qhgt = terrGradMax² * horizDist²
    //   horizDist² = (vx²+vy²)*imuDt² is the squared horizontal distance travelled this step.
    //   Capped at 1 m² so a single large-velocity step can't blow up the covariance.
    //   The intended effect is that P[0][0] grows quickly during fast horizontal flight over rough terrain,
    //   allowing the RF measurement to pull h_agl back when the next reading arrives.
    //
    // Qvel — unmodelled vertical accelerations (IMU noise, vibration, model error).
    //   Uses the same accNoise parameter as CovariancePrediction (sq(imuDt*accNoise)),
    //   so the velocity uncertainty budget is consistent with the main EKF.
    //   The intended effect is that P[1][1] grows every step when RF is absent, reflecting accumulating IMU integration error in v_agl.
    //
    const ftype horizDistSq = MIN(sq(stateStruct.velocity.x * imuDt)
                                  + sq(stateStruct.velocity.y * imuDt), 1.0f);  // cap at 1 m²
    const ftype Qvel = sq(frontend->_accNoise * imuDt);   // matches CovariancePrediction: sq(imuDt*accNoise)
    const ftype Qhgt = sq(frontend->_terrGradMax) * horizDistSq;

    // Capture before overwrite (P is symmetric, so P[0][1] == P[1][0])
    const ftype P00 = aglKf.cov[0][0];
    const ftype P01 = aglKf.cov[0][1];   // == P[1][0]
    const ftype P11 = aglKf.cov[1][1];

    // Expanded F*P*F' + Q:
    aglKf.cov[0][0] = P00 + imuDt * (P01 + P01) + sq(imuDt) * P11 + Qhgt;
    aglKf.cov[0][1] = aglKf.cov[1][0] = P01 + imuDt * P11;
    aglKf.cov[1][1] = P11 + Qvel;

    // Cap covariance to prevent runaway during prolonged RF absence
    aglKf.cov[0][0] = MIN(aglKf.cov[0][0], 100.0f);  // 10 m std-dev cap
    aglKf.cov[1][1] = MIN(aglKf.cov[1][1], 100.0f);  // 10 m/s std-dev cap

    // mark invalid if RF has been absent too long
    if (!rangeDataToFuse) {
        if (imuSampleTime_ms - aglKf.lastRngFuseTime_ms > aglKfRngTimeout_ms) {
            aglKf.valid = false;
        }
        return;
    }

    // Only fuse when vehicle tilt is within acceptable limits
    if (prevTnb.c.z < frontend->DCM33FlowMin) {
        return;
    }

    // a restart asked for is taken from a new reading, never a copy of one a backend still holds,
    // which after a tumble can be a long slant range read seconds before
    if (aglKfRestartRequested && !rangeDataDelayed.repeated) {
        aglKfRestartRequested = false;
        RestartAglKf(rangeDataDelayed.rng * prevTnb.c.z);
        return;
    }

    // After the timeout of IMU-only propagation, vertical velocity drift makes the
    // prediction unreliable.  Re-initialise directly from the rangefinder.
    if (imuSampleTime_ms - aglKf.lastRngFuseTime_ms > aglKfRngTimeout_ms) {
        // Tilt-corrected AGL directly from rangefinder reading
        RestartAglKf(rangeDataDelayed.rng * prevTnb.c.z);
        return;  // skip measurement update this cycle (just used the reading for reset)
    }

    // Measurement update — fuse tilt-corrected rangefinder reading
    //
    // Observation model: z = h_agl,  H = [1, 0]
    //   z_meas = rng * cos(tilt) = rng * prevTnb.c.z
    //
    const ftype hgtMeas = MAX(rangeDataDelayed.rng * prevTnb.c.z, rngOnGnd);

    // Measurement noise variance R (reuse EK3_RNG_M_NSE)
    const ftype measNoiseVar = sq(frontend->_rngNoise);

    // Innovation and innovation covariance
    // hgtInnov = hgtMeas - H*x = hgtMeas - h_agl
    // innovVar = H*P*H' + R    = P[0][0] + R
    const ftype hgtInnov = hgtMeas - aglKf.hgt;
    const ftype innovVar = aglKf.cov[0][0] + measNoiseVar;

    // reject outliers (RF glitches, specular reflections, etc.)
    // gate is expressed as a multiplier on the 1-sigma bound.
    const ftype innovGate = MAX(0.01f * (ftype)frontend->_rngInnovGate, 1.0f);
    if (sq(hgtInnov) > sq(innovGate) * innovVar) {
        // Innovation too large, likely a glitch.  Inflate both height and velocity
        // uncertainty so the next valid reading can correct both states more aggressively.
        aglKf.cov[0][0] = MIN(aglKf.cov[0][0] * 2.0f, 100.0f);
        aglKf.cov[1][1] = MIN(aglKf.cov[1][1] * 2.0f, 100.0f);
        if (aglKfRestartConfirm != 0) {
            aglKfRestartConfirm = AGLKF_RESTART_CONFIRM_SAMPLES;
        }
        return;
    }
    // a restart is confirmed by a run of samples that agree with it, and any that does not starts the run
    // again. A repeated sample is a reading already tested, so one that agrees does not count again
    if (aglKfRestartConfirm != 0) {
        if (sq(hgtInnov) > sq(aglKfRestartConfirmSigma) * innovVar) {
            aglKfRestartConfirm = AGLKF_RESTART_CONFIRM_SAMPLES;
        } else if (!rangeDataDelayed.repeated) {
            aglKfRestartConfirm--;
        }
    }

    // Kalman gain:  K = P*H' / innovVar = [P[0][0]/innovVar, P[1][0]/innovVar]'
    // (H = [1, 0], so P*H' = first column of P)
    const ftype Kh = aglKf.cov[0][0] / innovVar;
    const ftype Kv = aglKf.cov[1][0] / innovVar;

    // State update:  x += K * hgtInnov
    aglKf.hgt += Kh * hgtInnov;
    aglKf.vel += Kv * hgtInnov;
    aglKf.hgt  = MAX(aglKf.hgt, rngOnGnd);  // enforce physical constraint after update

    // Covariance update P = (I-KH)*P*(I-KH)' + K*R*K'
    // With H = [1, 0], (I-KH) = [[1-Kh, 0], [-Kv, 1]]:
    //   P[0][0] = (1-Kh)²*Phh + Kh²*R
    //   P[0][1] = (1-Kh)*(Phv - Kv*Phh) + Kh*Kv*R
    //   P[1][1] = Pvv - 2*Kv*Phv + Kv²*innovVar
    const ftype oneMinusKh = 1.0f - Kh;
    const ftype Phh = aglKf.cov[0][0];
    const ftype Phv = aglKf.cov[0][1];
    const ftype Pvv = aglKf.cov[1][1];

    aglKf.cov[0][0] = MAX(sq(oneMinusKh) * Phh + sq(Kh) * measNoiseVar, 0.0f);
    aglKf.cov[0][1] = aglKf.cov[1][0] = oneMinusKh * (Phv - Kv * Phh) + Kh * Kv * measNoiseVar;
    aglKf.cov[1][1] = MAX(Pvv - 2.0f * Kv * Phv + sq(Kv) * innovVar, 0.0f);

    aglKf.lastRngFuseTime_ms = imuSampleTime_ms;
    aglKf.valid = true;
}

// RestartAglKf - restart the AGL KF from one range height (m, floored at the on-ground reading),
// assuming no vertical motion. The samples that follow have to confirm the restart before a flow
// velocity reset may scale by it
void NavEKF3_core::RestartAglKf(ftype hgt)
{
    aglKf.hgt = MAX(hgt, rngOnGnd);
    aglKf.vel = 0.0f;                          // assume stationary on reset
    aglKf.cov[0][0] = sq(frontend->_rngNoise); // initialise h uncertainty to RF noise
    aglKf.cov[0][1] = aglKf.cov[1][0] = 0.0f;
    aglKf.cov[1][1] = 1.0f;                    // 1 m/s velocity uncertainty after reset
    aglKf.lastRngFuseTime_ms = imuSampleTime_ms;
    aglKf.valid = true;
    aglKfRestartConfirm = AGLKF_RESTART_CONFIRM_SAMPLES;
}

#endif  // EK3_FEATURE_OPTFLOW_AGL_KF

#endif  //  EK3_FEATURE_OPTFLOW_FUSION
