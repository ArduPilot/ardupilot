/*
   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */
/*
  one-time check of each gyro's raw noise at rest, run when INS_GYR_CAL is 2 or 3
 */
#pragma once

#include "AP_InertialSensor.h"

#if AP_INERTIALSENSOR_GYRO_NOISE_CHECK_ENABLED

class AP_InertialSensor::GyroNoiseCheck {
public:
    GyroNoiseCheck(AP_InertialSensor &imu) : _imu(imu) {}

    CLASS_NO_COPY(GyroNoiseCheck);

    // add a raw gyro sample in rad/s, from the backend's thread holding its semaphore
    void accumulate(uint8_t instance, const Vector3f &gyro);

    // close a second of samples, from the main thread holding the backend's semaphore
    void update_chunk(uint8_t instance, float sample_rate_hz);

    // run the check from the main thread, returning true on the call that finishes it
    bool update(bool choose_gyro);

    // stop the check without a result
    void abandon() { _finished = true; }

    // once, after the check has finished, each gyro's raw noise density, the gyros fit to fly on and whether to choose one
    bool take_result(float noise_density[INS_MAX_INSTANCES], uint8_t &flyable_mask, bool &choose_gyro);

private:
    AP_InertialSensor &_imu;

    // the samples of a gyro's current chunk, summed about its first sample so the variance
    // keeps its precision at any mean rate. Touched only holding the backend's semaphore
    struct Accumulator {
        Vector3f ref;       // the chunk's first sample, rad/s
        Vector3f sum;       // rad/s
        Vector3f sum_sq;    // (rad/s)^2
        Vector3f sum_cross; // (rad/s)^2: x*y, x*z and y*z
        uint32_t count;
        uint32_t start_ms;  // when the chunk's first sample arrived
        bool collecting;    // the backend may add samples
    } _accum[INS_MAX_INSTANCES];

    // the rest is read and written in the main thread only

    // the vehicle is disarmed and on battery power
    bool _collecting;

    // the vehicle moved during each gyro's current chunk
    bool _moved[INS_MAX_INSTANCES];

    static constexpr uint8_t CHUNKS = 10;

    // RMS raw noise of each accepted second, deg/s
    float _chunk_rms_dps[INS_MAX_INSTANCES][CHUNKS];
    uint8_t _chunk_count[INS_MAX_INSTANCES];

    // when each gyro last had a chunk accepted, or sampling last started
    uint32_t _last_chunk_ms[INS_MAX_INSTANCES];

    // when a battery was last seen, or the check first ran, as the monitors read only once the
    // scheduler runs; 0 before then
    uint32_t _battery_seen_ms;

    // the board has run without a battery, as at boot on USB: a healthy monitor read none, or no
    // monitor read anything for a while
    bool _without_battery;

    // a battery was connected after the board started on USB, so its noise may not show yet
    bool _started_on_usb;

    // the check has reported, or been abandoned
    bool _finished;

    // the result, until taken: each gyro's noise density in deg/s/sqrt(Hz), 0 for one not
    // measured or of unknown bandwidth, the gyros measured, healthy, in use and not noisy, and
    // whether the vehicle is to fly on a quieter one
    bool _result_ready;
    float _noise_density[INS_MAX_INSTANCES];
    uint8_t _flyable_mask;
    bool _choose_gyro;

    // what the battery monitors read of a battery
    enum class BatteryReading : uint8_t {
        UNKNOWN,    // no monitor has given a reading yet
        ABSENT,     // a monitor reads no battery and none reads one, as on USB power alone
        PRESENT,    // a monitor reads a battery, or there is no monitor to read one
    };
    BatteryReading read_battery() const;

    // whether the board runs from a battery, as the noise must be measured
    bool on_battery_power(uint32_t now_ms);

    // median of an instance's chunks, deg/s
    float median_rms_dps(uint8_t instance) const;

    // report each gyro's noise and keep the result
    void finish();
};

#endif  // AP_INERTIALSENSOR_GYRO_NOISE_CHECK_ENABLED
