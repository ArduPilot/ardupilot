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
#if AP_WHEELENCODER_MAVLINK_ENABLED
            wheel_encoder_last_sender_ms[i] = g2.wheel_encoder.get_sender_ms(i);
#endif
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
#if AP_WHEELENCODER_MAVLINK_ENABLED
    if (g2.wheel_encoder.streamed(instance)) {
        // one message updates every streamed wheel at once, and EKF3 keeps
        // only the newest of samples with the same time.  So send each new
        // message for one streamed wheel, taking turns whatever the message
        // rate, as that wheel's change since the previous message used; the
        // sender's time tells which message a reading is from.  EKF3 ignores a
        // sample spanning less than its step, up to 20ms at the default 50Hz
        // loop rate, so wait for a message newer than the previous one used
        // and at least 25ms after it by the sender's clock, which gives the
        // sample's interval, unless that clock went back, as on a restart
        const uint32_t message_ms = g2.wheel_encoder.get_last_reading_ms(instance);
        const uint32_t message_sender_ms = g2.wheel_encoder.get_sender_ms(instance);
        const int32_t since_sender_ms = int32_t(message_sender_ms - wheel_encoder_last_stream_sender_ms);
        if (int32_t(message_ms - wheel_encoder_last_stream_ms) <= 0 ||
            (since_sender_ms >= 0 && since_sender_ms < int32_t(WHEELENCODER_STREAM_MIN_MS))) {
            return;
        }
        wheel_encoder_last_stream_ms = message_ms;
        wheel_encoder_last_stream_sender_ms = message_sender_ms;
        do {
            wheel_encoder_last_stream_index++;
            if (wheel_encoder_last_stream_index >= g2.wheel_encoder.num_sensors()) {
                wheel_encoder_last_stream_index = 0;
            }
        } while (wheel_encoder_last_stream_index != instance &&
                 (!g2.wheel_encoder.streamed(wheel_encoder_last_stream_index) ||
                  !g2.wheel_encoder.healthy(wheel_encoder_last_stream_index)));
        instance = wheel_encoder_last_stream_index;
        // re-baseline the other streamed wheels to this message, and this
        // wheel too rather than send a reading not from this message, such
        // as a rejected one, or one spanning a gap in this wheel's readings
        // or a step in the sender's clock
        const uint32_t reading_ms = g2.wheel_encoder.get_last_reading_ms(instance);
        const uint32_t sender_ms = g2.wheel_encoder.get_sender_ms(instance);
        const uint32_t span_ms = reading_ms - wheel_encoder_last_reading_ms[instance];
        const int32_t mismatch_ms = int32_t((sender_ms - wheel_encoder_last_sender_ms[instance]) - span_ms);
        const bool skip = sender_ms != message_sender_ms ||
                          span_ms >= WHEELENCODER_STREAM_TIMEOUT_MS ||
                          abs(mismatch_ms) >= WHEELENCODER_CLOCK_MISMATCH_MS;
        for (uint8_t i = 0; i < g2.wheel_encoder.num_sensors(); i++) {
            if (g2.wheel_encoder.streamed(i) && (i != instance || skip)) {
                wheel_encoder_last_angle_rad[i] = g2.wheel_encoder.get_delta_angle(i);
                wheel_encoder_last_reading_ms[i] = g2.wheel_encoder.get_last_reading_ms(i);
                wheel_encoder_last_sender_ms[i] = g2.wheel_encoder.get_sender_ms(i);
                // wait for a message after the newest reading used
                if (int32_t(wheel_encoder_last_reading_ms[i] - wheel_encoder_last_stream_ms) > 0) {
                    wheel_encoder_last_stream_ms = wheel_encoder_last_reading_ms[i];
                    wheel_encoder_last_stream_sender_ms = wheel_encoder_last_sender_ms[i];
                }
            }
        }
        if (skip) {
            return;
        }
    }
#endif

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
        // means no new data rather than no movement, by the sender's clock,
        // as messages often arrive bunched together
        wheel_encoder_last_reading_ms[instance] = sensor_reading_ms;
#if AP_WHEELENCODER_MAVLINK_ENABLED
        const uint32_t sender_ms = g2.wheel_encoder.get_sender_ms(instance);
        sensor_diff_ms = sender_ms - wheel_encoder_last_sender_ms[instance];
        wheel_encoder_last_sender_ms[instance] = sender_ms;
#endif
    } else if (sensor_diff_ms == 0 || sensor_diff_ms > 100) {
        // if no sensor update or time difference between sensor readings is too long use time since last send to ekf
        sensor_diff_ms = now_ms - wheel_encoder_last_reading_ms[instance];
        wheel_encoder_last_reading_ms[instance] = now_ms;
    } else {
        wheel_encoder_last_reading_ms[instance] = sensor_reading_ms;
    }
#if HAL_NAVEKF3_AVAILABLE
    const float delta_time = sensor_diff_ms * 0.001f;
    const uint32_t half_ms = uint32_t(500.0f * delta_time);
    uint32_t sample_ms = wheel_encoder_last_reading_ms[instance] - half_ms;

#if AP_WHEELENCODER_MAVLINK_ENABLED
    // EKF3 dates a sample at the middle of its interval and, of samples
    // due in one EKF step, keeps only the last one sent.  A streamed sample
    // spans its whole message interval, so it can date before or near the
    // sample sent just before it.  So date a streamed sample, and one sent
    // after a streamed or moved sample, after the previous one by the time
    // since that was sent, up to 20ms (the EKF step at the default 50Hz
    // loop rate; it is never longer than this function's period), moving
    // it later only if needed.  Other samples are dated as measured
    const bool streamed = g2.wheel_encoder.streamed(instance);
    const uint32_t since_sent_ms = now_ms - wheel_encoder_last_ekf_sent_ms;
    const int32_t early_ms = int32_t(wheel_encoder_last_ekf_ms + MIN(since_sent_ms, 20U) - sample_ms);
    const bool move = (streamed || wheel_encoder_last_ekf_moved) && since_sent_ms < 1000 && early_ms > 0;
    if (move) {
        sample_ms += early_ms;
    }
    wheel_encoder_last_ekf_ms = sample_ms;
    wheel_encoder_last_ekf_sent_ms = now_ms;
    wheel_encoder_last_ekf_moved = streamed || move;
#endif

    /* delAng is the measured change in angular position from the previous measurement where a positive rotation is produced by forward motion of the vehicle (rad)
     * delTime is the time interval for the measurement of delAng (sec)
     * timeStamp_ms is the time when the rotation was last measured (msec)
     * posOffset is the XYZ body frame position of the wheel hub (m)
     */
    ahrs.ekf3.EKF3.writeWheelOdom(delta_angle,
                        delta_time,
                        sample_ms + half_ms,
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
