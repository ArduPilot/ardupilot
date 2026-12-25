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
            if (imuSampleTime_ms - gndHgtValidTime_ms > 5000) {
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
                return;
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
                return;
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

    // store optical flow rates for use in external calibration
    flowCalSample.timestamp_ms = imuSampleTime_ms;
    flowCalSample.flowRate.x = ofDataDelayed.flowRadXY.x;
    flowCalSample.flowRate.y = ofDataDelayed.flowRadXY.y;
    flowCalSample.bodyRate.x = ofDataDelayed.bodyRadXYZ.x;
    flowCalSample.bodyRate.y = ofDataDelayed.bodyRadXYZ.y;
    flowCalSample.losPred.x = losPred[0];
    flowCalSample.losPred.y = losPred[1];
}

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
// 3-state AGL KF initialisation
// Start with generous uncertainty; the first valid RF measurement will hard-reset the state
void NavEKF3_core::AglKalmanFilter::InitialiseVariables(ftype initialHgt)
{
    hgt = initialHgt;    // assume sitting on ground at minimum range
    vel = 0.0f;
    bias = 0.0f;
    memset(cov, 0, sizeof(cov));
    cov[0][0] = 25.0f;   // 5 m initial std-dev in height
    cov[1][1] = 1.0f;    // 1 m/s initial std-dev in velocity
    cov[2][2] = 1.0f;    // 1 m/s/s initial std-dev in accel-Z bias (learn it quickly)
    valid = false;
    lastRngFuseTime_ms = 0;
}

// Cap one AGL KF variance by scaling its row and column rather than the diagonal
// alone: a diagonal-only clamp leaves the off-diagonals free to grow past
// sqrt(P[i][i]*P[j][j]), which drives the bias gain without bound.
static void aglKfCapVariance(ftype Pagl[3][3], uint8_t i, ftype maxVar)
{
    if (Pagl[i][i] <= maxVar) {
        return;
    }
    // a NaN variance also lands here; restart that state uncorrelated at the cap
    const bool isNaN = isnan(Pagl[i][i]);
    const ftype scale = isNaN ? 0.0f : sqrtF(maxVar / Pagl[i][i]);
    for (uint8_t j = 0; j < 3; j++) {
        Pagl[i][j] = isNaN ? 0.0f : Pagl[i][j] * scale;
        Pagl[j][i] = isNaN ? 0.0f : Pagl[j][i] * scale;
    }
    Pagl[i][i] = maxVar;
}

/*
 * 3-state IMU-aided AGL Kalman filter
 *
 * State:       x  = [h_agl (m), v_agl (m/s), b_az (m/s/s)]'   (AGL is "up")
 *              b_az is the residual accel-Z error left in velDotNED.z after the
 *              main filter's own bias estimate has been removed by
 *              correctDeltaVelocity(); estimating it here stops that residual
 *              accumulating into the AGL height.
 * Transition:  F  = [[1, imuDt, 0], [0, 1, imuDt], [0, 0, 1]]
 * Input:       u  = -velDotNED.z * imuDt        (main filter's accel bias estimate removed)
 * Noise:       Qvel = sq(EK3_ACC_P_NSE * imuDt)
 *              Qhgt = sq(EK3_TERR_GRAD) * horizDist^2
 *              Qbias = sq(EK3_AGL_ABIAS_P * imuDt)
 *
 * Prediction:  x(k+1) = F*x(k) + [0, u, 0]'
 *              P(k+1) = F*P*F' + Q
 *
 * Observation: z = rng * prevTnb.c.z,  H = [1, 0, 0],  R = sq(EK3_RNG_M_NSE)
 * Update:      innov = z - H*x,  innovVar = H*P*H' + R
 *              K = P*H' / innovVar
 *              x += K * innov
 *              P  = (I-KH)*P*(I-KH)' + K*R*K'   (b_az observable via successive RF updates)
 */
void NavEKF3_core::UpdateAglKf()
{
    const ftype imuDt = imuDataDelayed.delVelDT;
    const uint32_t aglKfRngTimeout_ms = 5000;   // mark filter invalid / hard-reset after this gap without RF fusion

    // h_agl(k+1) = h_agl(k) + v_agl(k)*imuDt
    aglKf.hgt += aglKf.vel * imuDt;

    // v_agl(k+1) = v_agl(k) + (aglKf.bias - velDotNED.z)*imuDt
    // velDotNED.z is NED-down acceleration (positive = downward, includes gravity).
    // Negate to get AGL (up) rate, and remove the estimated accel-Z bias aglKf.bias so the
    // error in the main filter's accel-bias estimate does not accumulate into the height.
    // aglKf.bias itself is a random walk with no deterministic prediction term.
    aglKf.vel += (aglKf.bias - velDotNED.z) * imuDt;

    // First-order decay of v_agl toward zero once range finder fusion has lapsed
    // (tau = 2 s): v_agl is then unobservable and IMU bias error makes it drift.
    // Keyed on time since the last fusion, as rangeDataToFuse is false on most steps.
    if (imuSampleTime_ms - aglKf.lastRngFuseTime_ms > aglKfRngGapMax_ms) {
        const ftype tauV = 2.0f;
        aglKf.vel *= expf(-imuDt / tauV);
    }

    // the floor below is fused as a measurement rather than clamped, so a NaN restarts from it here
    if (isnan(aglKf.hgt) || isnan(aglKf.vel)) {
        aglKf.hgt = rngOnGnd;
        aglKf.vel = 0.0f;
    }

#if EK3_FEATURE_RANGEFINDER_MEASUREMENTS
    // A range finder below its minimum delivers no reading, so after a touchdown nothing corrects
    // the velocity the landing left and the height coasts up off the ground. With the sensor
    // reporting out of range low and no sample arriving, stop the coast. A main filter moving
    // vertically faster than a resting vehicle, up or down, is a liftoff or touchdown still below
    // the sensor minimum, which is left to the IMU
    const uint32_t rngLowTime_ms = rngOutOfRangeLowTime_ms[rangeDataDelayed.sensor_idx];
    if ((rngLowTime_ms != 0) && (imuSampleTime_ms - rngLowTime_ms < rngFreshTime_ms) &&
        (imuSampleTime_ms - rngValidMeaTime_ms > rngOnGndNoDataTime_ms) &&
        (fabsF(stateStruct.velocity.z) < aglKfStillVelZMax_m_s)) {
        aglKf.vel = 0.0f;
    }
    // That test trusts the main filter, which can believe it is climbing on the ground after a
    // hard flight. A range last fused near the floor that has had no reading for a while is on
    // the ground whatever the filter says, so a height well above that last reading is a coast:
    // hold it on the floor until the range finder reads again or stops reporting too low.
    // Known limit: a range finder that reads Good on the ground and then reports too low from
    // liftoff while in range (one returning zero on a lost return) pins the height to the floor
    // until the 5 s timeout
    const bool rngLowNearFloor = (rngLowTime_ms != 0) && (imuSampleTime_ms - rngLowTime_ms < rngFreshTime_ms) &&
                                 (imuSampleTime_ms - rngValidMeaTime_ms > aglKfFloorHoldNoRngTime_ms) &&
                                 (aglKfLastRngHgt < rngOnGnd + aglKfFloorHoldNearFloor_m);
    if (!rngLowNearFloor) {
        aglKfHeldOnFloor = false;
    } else if (aglKf.hgt > aglKfLastRngHgt + aglKfFloorHoldCoast_m) {
        aglKfHeldOnFloor = true;
    }
    if (aglKfHeldOnFloor) {
        aglKf.hgt = rngOnGnd;
        aglKf.vel = 0.0f;
    }
#endif

    // ----- Covariance prediction: P = F*P*F' + Q -----
    //
    // F = [[1, imuDt, 0    ],   state [h, v, b]; v gains imuDt*b from the bias state
    //      [0,  1,   imuDt ],
    //      [0,  0,   1     ]]
    //
    // Process noise Q:
    //
    // Qhgt - terrain-induced AGL uncertainty during forward flight.
    //   As the vehicle moves horizontally by dist over terrain with unknown gradient "g",
    //   the true AGL changes by ~g * dist.  Since "g" is unknown, we treat it as zero-mean
    //   with std-dev terrGradMax, giving variance: Qhgt = terrGradMax^2 * horizDist^2
    //   horizDist^2 = (vx^2+vy^2)*imuDt^2 is the squared horizontal distance travelled this step.
    //   Capped at 1 m^2 so a single large-velocity step can't blow up the covariance.
    //   The intended effect is that P[0][0] grows quickly during fast horizontal flight over rough terrain,
    //   allowing the RF measurement to pull h_agl back when the next reading arrives.
    //
    // Qvel - unmodelled vertical accelerations (IMU noise, vibration, model error).
    //   Uses the same accNoise parameter as CovariancePrediction (sq(imuDt*accNoise)),
    //   so the velocity uncertainty budget is consistent with the main EKF.
    //   The intended effect is that P[1][1] grows every step when RF is absent, reflecting accumulating IMU integration error in v_agl.
    //
    // Qbias - random walk of the accel-Z bias state, from EK3_AGL_ABIAS_P rather than the main
    //   filter's EK3_ABIAS_P_NSE; its parameter description gives the response it sets.
    //
    const ftype horizDistSq = MIN(sq(stateStruct.velocity.x * imuDt)
                                  + sq(stateStruct.velocity.y * imuDt), 1.0f);  // cap at 1 m^2
    const ftype Qvel = sq(frontend->_accNoise * imuDt);   // matches CovariancePrediction: sq(imuDt*accNoise)
    const ftype Qhgt = sq(frontend->_terrGradMax) * horizDistSq;
    const ftype Qbias = sq(constrain_ftype(frontend->_aglKfAccelBiasPnse.get(), 0.0f, 1.0f) * imuDt);

    // Capture before overwrite (P is symmetric)
    const ftype P00 = aglKf.cov[0][0];
    const ftype P01 = aglKf.cov[0][1];
    const ftype P02 = aglKf.cov[0][2];
    const ftype P11 = aglKf.cov[1][1];
    const ftype P12 = aglKf.cov[1][2];
    const ftype P22 = aglKf.cov[2][2];

    // Expanded F*P*F' + Q:
    aglKf.cov[0][0] = P00 + imuDt * (P01 + P01) + sq(imuDt) * P11 + Qhgt;
    aglKf.cov[0][1] = aglKf.cov[1][0] = P01 + imuDt * (P11 + P02) + sq(imuDt) * P12;
    aglKf.cov[0][2] = aglKf.cov[2][0] = P02 + imuDt * P12;
    aglKf.cov[1][1] = P11 + imuDt * (P12 + P12) + sq(imuDt) * P22 + Qvel;
    aglKf.cov[1][2] = aglKf.cov[2][1] = P12 + imuDt * P22;
    aglKf.cov[2][2] = P22 + Qbias;

    // Cap covariance to prevent runaway during prolonged RF absence
    aglKfCapVariance(aglKf.cov, 0, 100.0f);  // 10 m std-dev cap
    aglKfCapVariance(aglKf.cov, 1, 100.0f);  // 10 m/s std-dev cap
    aglKfCapVariance(aglKf.cov, 2, 25.0f);   // 5 m/s/s std-dev cap on bias

    // AGL cannot go below the on-ground sensor reading. Fuse that floor as a reading with the range
    // finder's noise, so a downward velocity resting on it is corrected through the covariance.
    // Overwriting the height and clearing the velocity instead counted a touchdown twice: once at the
    // clear, and again as the impact decelerated the vehicle, which lifted the height off the ground.
    // Not on a step with a range sample, which is floored already, and not into the bias, as for any
    // reading at the floor
    if ((aglKf.hgt < rngOnGnd) && !rangeDataToFuse) {
        FuseAglKfHeight(rngOnGnd - aglKf.hgt, sq(frontend->_rngNoise), false);
    }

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

    // After the timeout of IMU-only propagation, vertical velocity drift makes the
    // prediction unreliable.  Re-initialise directly from the rangefinder.
    if (imuSampleTime_ms - aglKf.lastRngFuseTime_ms > aglKfRngTimeout_ms) {
        // Tilt-corrected AGL directly from rangefinder reading
        aglKf.hgt = MAX(rangeDataDelayed.rng * prevTnb.c.z, rngOnGnd);
        aglKf.vel = 0.0f;                          // assume stationary on reset
        // keep the learned aglKf.bias (it is slowly varying) but re-open its uncertainty
        // and drop the cross-covariances
        memset(aglKf.cov, 0, sizeof(aglKf.cov));
        aglKf.cov[0][0] = sq(frontend->_rngNoise); // initialise h uncertainty to RF noise
        aglKf.cov[1][1] = 1.0f;                    // 1 m/s velocity uncertainty after reset
        aglKf.cov[2][2] = 1.0f;                    // 1 m/s/s bias uncertainty after reset
        aglKf.lastRngFuseTime_ms = imuSampleTime_ms;
        aglKfLastRngHgt = aglKf.hgt;
        aglKf.valid = true;
        return;  // skip measurement update this cycle (just used the reading for reset)
    }

    // Measurement update - fuse tilt-corrected rangefinder reading
    //
    // Observation model: z = h_agl,  H = [1, 0, 0]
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
        // Innovation too large, likely a glitch.  Inflate the state uncertainties so the
        // next valid reading can correct them more aggressively.  Only the diagonals:
        // leaving the off-diagonals alone weakens the correlations, which is what keeps
        // the first accepted reading after a glitch out of the bias state.
        aglKf.cov[0][0] = MIN(aglKf.cov[0][0] * 2.0f, 100.0f);
        aglKf.cov[1][1] = MIN(aglKf.cov[1][1] * 2.0f, 100.0f);
        aglKf.cov[2][2] = MIN(aglKf.cov[2][2] * 2.0f, 25.0f);
        return;
    }

    // A measurement at the on-ground floor carries nothing about the bias; fusing it would only
    // shrink the bias variance and lock in whatever the start-up transient left there. The reading
    // is tested before the position offset correction, which can move it off the floor, and the
    // corrected height as well, which a tilted reading reaches only after the tilt correction.
    // A reading that rests above the floor on the ground would fit the bias to the ground, where
    // the residual is not the one in flight, so onGround closes the gate too. It cannot replace
    // the floor test: it clears before lift-off, and only some vehicles report it while armed
    const bool onFloor = rangeDataDelayed.onFloor || ((aglKf.hgt <= rngOnGnd) && (hgtMeas <= rngOnGnd));
    FuseAglKfHeight(hgtInnov, measNoiseVar, !(onFloor || onGround));

    aglKf.lastRngFuseTime_ms = imuSampleTime_ms;
    aglKfLastRngHgt = hgtMeas;
    aglKf.valid = true;
}

// FuseAglKfHeight - fuse one height observation into the AGL KF, given its innovation (observed
// height less the estimate, m) and its noise variance (m^2). With learnBias false the bias takes
// no part, for an observation that carries nothing about it
void NavEKF3_core::FuseAglKfHeight(ftype hgtInnov, ftype measNoiseVar, bool learnBias)
{
    const ftype innovVar = aglKf.cov[0][0] + measNoiseVar;

    // Kalman gain:  K = P*H' / innovVar = [P[0][0], P[1][0], P[2][0]]' / innovVar
    // (H = [1, 0, 0], so P*H' is the first column of P)
    const ftype Kh = aglKf.cov[0][0] / innovVar;
    const ftype Kv = aglKf.cov[1][0] / innovVar;
    const ftype Kb = learnBias ? aglKf.cov[2][0] / innovVar : 0.0f;

    // State update:  x += K * hgtInnov
    aglKf.hgt += Kh * hgtInnov;
    aglKf.vel += Kv * hgtInnov;
    aglKf.bias += Kb * hgtInnov;
    // the bias is an accelerometer error like the main filter's, so it gets the same limit
    // (in m/s/s here, so without the dtEkfAvg the delta-velocity states need)
    aglKf.bias  = constrain_ftype(aglKf.bias, -frontend->_accBiasLim, frontend->_accBiasLim);

    // Covariance update P = (I-KH)*P*(I-KH)' + K*R*K'  (Joseph form).
    // With H = [1, 0, 0], (I-KH) = [[1-Kh, 0, 0], [-Kv, 1, 0], [-Kb, 0, 1]]:
    //   P[0][0] = (1-Kh)^2*Phh + Kh^2*R
    //   P[0][1] = (1-Kh)*(Phv - Kv*Phh) + Kh*Kv*R
    //   P[0][2] = (1-Kh)*(Phb - Kb*Phh) + Kh*Kb*R
    //   P[1][1] = Pvv - 2*Kv*Phv + Kv^2*innovVar
    //   P[1][2] = Pvb - Kb*Phv - Kv*Phb + Kv*Kb*innovVar
    //   P[2][2] = Pbb - 2*Kb*Phb + Kb^2*innovVar
    // The h/v terms reduce to the original 2-state expressions when the bias terms are 0.
    const ftype oneMinusKh = 1.0f - Kh;
    const ftype Phh = aglKf.cov[0][0];
    const ftype Phv = aglKf.cov[0][1];
    const ftype Phb = aglKf.cov[0][2];
    const ftype Pvv = aglKf.cov[1][1];
    const ftype Pvb = aglKf.cov[1][2];
    const ftype Pbb = aglKf.cov[2][2];

    aglKf.cov[0][0] = MAX(sq(oneMinusKh) * Phh + sq(Kh) * measNoiseVar, 0.0f);
    aglKf.cov[0][1] = aglKf.cov[1][0] = oneMinusKh * (Phv - Kv * Phh) + Kh * Kv * measNoiseVar;
    aglKf.cov[0][2] = aglKf.cov[2][0] = oneMinusKh * (Phb - Kb * Phh) + Kh * Kb * measNoiseVar;
    aglKf.cov[1][1] = MAX(Pvv - 2.0f * Kv * Phv + sq(Kv) * innovVar, 0.0f);
    aglKf.cov[1][2] = aglKf.cov[2][1] = Pvb - Kb * Phv - Kv * Phb + Kv * Kb * innovVar;
    aglKf.cov[2][2] = MAX(Pbb - 2.0f * Kb * Phb + sq(Kb) * innovVar, 0.0f);
}

#endif  // EK3_FEATURE_OPTFLOW_AGL_KF

#endif  //  EK3_FEATURE_OPTFLOW_FUSION
