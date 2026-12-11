#include "Rover.h"

#include <AP_RangeFinder/AP_RangeFinder_Backend.h>

// check for new compass data - 10Hz
void Rover::update_compass(void)
{
    compass.read();
}

// update wheel encoders
void Rover::update_wheel_encoder()
{
    // exit immediately if not enabled
    if (g2.wheel_encoder.num_sensors() == 0) {
        return;
    }

    // update encoders
    g2.wheel_encoder.update();

    // save cumulative distances at current time (in meters) for reporting to GCS
    for (uint8_t i = 0; i < g2.wheel_encoder.num_sensors(); i++) {
        wheel_encoder_last_distance_m[i] = g2.wheel_encoder.get_distance(i);
    }

    // send wheel encoder delta angle and delta time to EKF
    // this should not be done at more than 50hz
    // initialise on first iteration
    if (!wheel_encoder_initialised) {
        wheel_encoder_initialised = true;
        for (uint8_t i = 0; i < g2.wheel_encoder.num_sensors(); i++) {
            wheel_encoder_last_angle_rad[i] = g2.wheel_encoder.get_delta_angle(i);
            wheel_encoder_last_reading_ms[i] = g2.wheel_encoder.get_last_reading_ms(i);
        }
        return;
    }

    // on each iteration send data from alternative wheel encoders
    wheel_encoder_last_index_sent++;
    if (wheel_encoder_last_index_sent >= g2.wheel_encoder.num_sensors()) {
        wheel_encoder_last_index_sent = 0;
    }

    // skip instances without a working sensor, such as an unconfigured
    // instance below the highest configured one, or a streamed sensor
    // whose data has stopped arriving
    if (!g2.wheel_encoder.healthy(wheel_encoder_last_index_sent)) {
        return;
    }

    uint8_t instance = wheel_encoder_last_index_sent;
    if (g2.wheel_encoder.streamed(instance)) {
        // one message updates every streamed wheel at once, and EKF3 keeps
        // only the newest of samples with the same time.  So send each new
        // message for one streamed wheel, taking turns whatever the message
        // rate, as that wheel's change since the previous message.  Each
        // wheel stamps the message itself, so its wheels' times may differ by
        // the 1ms the clock can tick while they are updated
        const uint32_t message_ms = g2.wheel_encoder.get_last_reading_ms(instance);
        if (int32_t(message_ms - wheel_encoder_last_stream_ms) <= 1) {
            return;
        }
        const bool stream_gap = message_ms - wheel_encoder_last_stream_ms > WHEELENCODER_STREAM_TIMEOUT_MS;
        wheel_encoder_last_stream_ms = message_ms;
        do {
            wheel_encoder_last_stream_index++;
            if (wheel_encoder_last_stream_index >= g2.wheel_encoder.num_sensors()) {
                wheel_encoder_last_stream_index = 0;
            }
        } while (!g2.wheel_encoder.streamed(wheel_encoder_last_stream_index));
        instance = wheel_encoder_last_stream_index;
        // re-baseline the other streamed wheels to this message, and this
        // wheel too rather than send a reading spanning a gap or one not
        // from this message, such as a rejected one
        const bool skip = stream_gap || abs(int32_t(g2.wheel_encoder.get_last_reading_ms(instance) - message_ms)) > 1;
        for (uint8_t i = 0; i < g2.wheel_encoder.num_sensors(); i++) {
            if (g2.wheel_encoder.streamed(i) && (i != instance || skip)) {
                wheel_encoder_last_angle_rad[i] = g2.wheel_encoder.get_delta_angle(i);
                wheel_encoder_last_reading_ms[i] = g2.wheel_encoder.get_last_reading_ms(i);
            }
        }
        if (skip) {
            return;
        }
    }

    // get current time, total delta angle (since startup) and update time from sensor
    const float curr_angle_rad = g2.wheel_encoder.get_delta_angle(instance);
    const uint32_t sensor_reading_ms = g2.wheel_encoder.get_last_reading_ms(instance);
    const uint32_t now_ms = AP_HAL::millis();

    // calculate angular change (in radians)
#if HAL_NAVEKF3_AVAILABLE
    const float delta_angle = curr_angle_rad - wheel_encoder_last_angle_rad[instance];
#endif
    wheel_encoder_last_angle_rad[instance] = curr_angle_rad;

    // calculate delta time using time between sensor readings or time since last send to ekf (whichever is shorter)
    uint32_t sensor_diff_ms = sensor_reading_ms - wheel_encoder_last_reading_ms[instance];
    if (g2.wheel_encoder.streamed(instance)) {
        // use the time between the readings sent, as an unchanged reading
        // means no new data rather than no movement
        wheel_encoder_last_reading_ms[instance] = sensor_reading_ms;
    } else if (sensor_diff_ms == 0 || sensor_diff_ms > 100) {
        // if no sensor update or time difference between sensor readings is too long use time since last send to ekf
        sensor_diff_ms = now_ms - wheel_encoder_last_reading_ms[instance];
        wheel_encoder_last_reading_ms[instance] = now_ms;
    } else {
        wheel_encoder_last_reading_ms[instance] = sensor_reading_ms;
    }
#if HAL_NAVEKF3_AVAILABLE
    const float delta_time = sensor_diff_ms * 0.001f;

    // EKF3 dates a sample at the middle of its interval and, of samples
    // due at once, keeps only the last one sent.  A streamed sample spans
    // its whole message interval, so straight after a local sample it
    // would date from before or too near that sample, and one of them would
    // be dropped.  So date it as far back as that local sample instead
    uint32_t timestamp_ms = wheel_encoder_last_reading_ms[instance];
    const uint32_t half_ms = uint32_t(500.0f * delta_time);
    if (!g2.wheel_encoder.streamed(instance)) {
        wheel_encoder_last_local_age_ms = now_ms - (timestamp_ms - half_ms);
    } else if (wheel_encoder_last_local_age_ms != 0) {
        timestamp_ms = now_ms - wheel_encoder_last_local_age_ms + half_ms;
        wheel_encoder_last_local_age_ms = 0;
    }

    /* delAng is the measured change in angular position from the previous measurement where a positive rotation is produced by forward motion of the vehicle (rad)
     * delTime is the time interval for the measurement of delAng (sec)
     * timeStamp_ms is the time when the rotation was last measured (msec)
     * posOffset is the XYZ body frame position of the wheel hub (m)
     */
    ahrs.ekf3.EKF3.writeWheelOdom(delta_angle,
                        delta_time,
                        timestamp_ms,
                        g2.wheel_encoder.get_pos_offset(instance),
                        g2.wheel_encoder.get_wheel_radius(instance));
#endif
}

#if AP_RANGEFINDER_ENABLED
// read the rangefinders
void Rover::read_rangefinders(void)
{
    rangefinder.update();
#if HAL_LOGGING_ENABLED
    Log_Write_Depth();
#endif
}
#endif
