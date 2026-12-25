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
  one-time check of each gyro's raw noise at rest

  With INS_GYR_CAL 2 or 3 the INS asks for the vehicle to be held still and level, and measures the
  noise of every gyro's raw samples, before the software filters, over ten seconds at rest:
  disarmed, still, and powered up from the battery, as a board can be quiet on USB power and
  noisy on the battery that flies it. It warns of a gyro well above the noise its driver expects of
  the part, and keeps each gyro's noise for the vehicle to recommend, or with 3 choose, the
  gyro it flies on.
 */
#include "AP_InertialSensor_GyroNoiseCheck.h"

#if AP_INERTIALSENSOR_GYRO_NOISE_CHECK_ENABLED

#include <AP_HAL/AP_HAL.h>
#include <AP_BattMonitor/AP_BattMonitor.h>
#include <GCS_MAVLink/GCS.h>
#include "AP_InertialSensor_Backend.h"

#if !AP_AHRS_NAVEKF3_ENABLED
#error "AP_INERTIALSENSOR_GYRO_NOISE_CHECK_ENABLED needs EKF3, whose primary its result chooses"
#endif

extern const AP_HAL::HAL& hal;

// a chunk is a second of samples; one that took longer to arrive spans a gap in them
static constexpr uint32_t CHUNK_MAX_MS = 1500;

// a chunk whose mean rate is above this was not at rest: the stillness bound of the log
// measurement behind NOISY_RATIO, as a board turned or carried by hand moves faster
static constexpr float STILL_RATE_RADS = 0.02f;

// an IMU axis reading under this fraction of its chunk's RMS did not vary. Rounding leaves a stuck
// axis at most 0.026 of it, modelled in float32 for 45-degree and other mounts, 1000 to 8000
// samples and 0.01 to 1.7 deg/s of noise, and a working axis 0.95 or more, as a gyro's datasheet
// gives each axis the same noise
static constexpr float AXIS_RMS_MIN_RATIO = 0.1f;

// a gyro with no chunk accepted for this long of sampling, once another has all its chunks,
// has stopped giving usable samples and is left out
static constexpr uint32_t STALL_MS = 3000;

// with no battery read for this long from the check's first run, past the monitors' first
// readings, the check takes the board to be without one, as a monitor that needs the battery to
// read, such as ESC telemetry, says nothing on USB alone
static constexpr uint32_t BATTERY_WAIT_MS = 3000;

/*
  add a raw sample, already rotated and corrected for offsets. Called for every sample of
  every gyro from the backend's thread, holding the backend's semaphore
 */
void AP_InertialSensor::GyroNoiseCheck::accumulate(uint8_t instance, const Vector3f &gyro)
{
    if (instance >= INS_MAX_INSTANCES) {
        return;
    }
    Accumulator &a = _accum[instance];
    if (!a.collecting) {
        return;
    }
    if (a.count == 0) {
        a.ref = gyro;
        a.start_ms = AP_HAL::millis();
    }
    const Vector3f d = gyro - a.ref;
    a.sum += d;
    a.sum_sq += Vector3f{d.x * d.x, d.y * d.y, d.z * d.z};
    a.sum_cross += Vector3f{d.x * d.y, d.x * d.z, d.y * d.z};
    a.count++;
}

/*
  start, stop and close an instance's chunks: once a second of samples has built up, keep
  its RMS about its own mean if the vehicle stayed still, the samples came without a gap, their
  variance is finite and each of the IMU's own axes varied, as a NaN or a stuck axis does not. A
  stuck axis would make its gyro read quieter than a working one. Called from the main thread
  holding the backend's semaphore, so the backend cannot add samples meanwhile
 */
void AP_InertialSensor::GyroNoiseCheck::update_chunk(uint8_t instance, float sample_rate_hz)
{
    if (instance >= INS_MAX_INSTANCES) {
        return;
    }
    Accumulator &a = _accum[instance];
    // a blocking gyro calibration calls this through update() without update() of the check,
    // so calibrating() is tested here
    if (!_collecting || _finished || _imu.calibrating()) {
        a = {};
        return;
    }
    if (!a.collecting) {
        a.collecting = true;
        _moved[instance] = false;
        return;
    }
    if (sample_rate_hz < 1 || a.count < sample_rate_hz) {
        return;
    }
    const uint32_t now_ms = AP_HAL::millis();
    const float n = a.count;
    const Vector3f mean = a.sum / n;
    // the samples' covariance, (rad/s)^2. Rounding can leave a variance a little below zero, so
    // its root is taken with safe_sqrt()
    const Matrix3f cov {
        a.sum_sq.x / n - mean.x * mean.x, a.sum_cross.x / n - mean.x * mean.y, a.sum_cross.y / n - mean.x * mean.z,
        a.sum_cross.x / n - mean.x * mean.y, a.sum_sq.y / n - mean.y * mean.y, a.sum_cross.z / n - mean.y * mean.z,
        a.sum_cross.y / n - mean.x * mean.z, a.sum_cross.z / n - mean.y * mean.z, a.sum_sq.z / n - mean.z * mean.z
    };
    const float chunk_rms_dps = degrees(safe_sqrt((cov.a.x + cov.b.y + cov.c.z) / 3));
    // the RMS along each of the IMU's own axes, taken through the rotations the backend applies,
    // as with the IMU mounted at 45 degrees a stuck axis still moves two of the vehicle's
    bool every_axis_varied = is_positive(chunk_rms_dps);
    for (uint8_t axis = 0; axis < 3; axis++) {
        Vector3f imu_axis;
        imu_axis[axis] = 1;
        imu_axis.rotate(_imu._gyro_orientation[instance]);
        imu_axis.rotate(_imu._board_orientation);
        const float axis_rms_dps = degrees(safe_sqrt(imu_axis * (cov * imu_axis)));
        every_axis_varied = every_axis_varied && axis_rms_dps >= AXIS_RMS_MIN_RATIO * chunk_rms_dps;
    }
    const bool still = !_moved[instance] && (a.ref + mean).length() < STILL_RATE_RADS;
    const bool unbroken = !AP_HAL::timeout_expired(a.start_ms, now_ms, CHUNK_MAX_MS);
    if (still && unbroken && every_axis_varied && isfinite(chunk_rms_dps) && _chunk_count[instance] < CHUNKS) {
        _chunk_rms_dps[instance][_chunk_count[instance]++] = chunk_rms_dps;
        _last_chunk_ms[instance] = now_ms;
    }
    a = {};
    a.collecting = true;
    _moved[instance] = false;
}

#if AP_BATTERY_ENABLED
/*
  a fuel monitor reports a fuel level or flow as a battery, at a fixed 1 V or the voltage of its
  sensor, and a current-only monitor reads no voltage, so neither says anything of the board's
  power
 */
static bool reads_no_board_voltage(AP_BattMonitor::Type type)
{
    return type == AP_BattMonitor::Type::FuelFlow ||
           type == AP_BattMonitor::Type::FuelLevel_PWM ||
           type == AP_BattMonitor::Type::FuelLevel_Analog ||
           type == AP_BattMonitor::Type::GENERATOR_FUEL ||
           type == AP_BattMonitor::Type::EFI ||
           type == AP_BattMonitor::Type::ANALOG_CURRENT_ONLY;
}
#endif

/*
  a battery is present if a configured battery monitor, other than a fuel or current-only
  monitor, reads one, and absent if none does and one reads less. On USB alone a TBS Lucid H7's
  monitor reads 0.8 V; a lithium cell is above 2.5 V even discharged. A monitor yet to report, or
  reporting no number, says nothing. One reading low decides it, rather than all, as a monitor
  that needs the battery to read is silent on USB: an unused input reading 0 V while the main
  monitor starts then refuses the check for that boot, which a measurement on USB would not undo
 */
AP_InertialSensor::GyroNoiseCheck::BatteryReading AP_InertialSensor::GyroNoiseCheck::read_battery() const
{
#if AP_BATTERY_ENABLED
    static constexpr float BATTERY_PRESENT_MIN_V = 2.0f;
    const AP_BattMonitor &battery = AP::battery();
    bool have_monitor = false;
    bool read_absent = false;
    for (uint8_t i = 0; i < battery.num_instances(); i++) {
        const AP_BattMonitor::Type type = battery.allocated_type(i);
        // a sum repeats monitors visited themselves, and reads no voltage with a current-only one
        if (type == AP_BattMonitor::Type::NONE || type == AP_BattMonitor::Type::Sum ||
            reads_no_board_voltage(type)) {
            continue;
        }
        have_monitor = true;
        const float voltage = battery.voltage(i);
        if (!battery.healthy(i) || !isfinite(voltage)) {
            continue;
        }
        if (voltage > BATTERY_PRESENT_MIN_V) {
            return BatteryReading::PRESENT;
        }
        read_absent = true;
    }
    if (have_monitor) {
        return read_absent ? BatteryReading::ABSENT : BatteryReading::UNKNOWN;
    }
#endif
    // with no battery monitor there is nothing to wait for
    return BatteryReading::PRESENT;
}

/*
  the board is powered as it flies with a battery connected, unless it started on USB and the
  battery came later: on a TBS Lucid H7 v1 the gyros then still read 0.25 deg/s, where started
  with the same battery connected, by power or by a reboot, they read 1.9. So it has to be
  started again with the battery there. A monitor reading no battery shows the board on USB
  alone at once, however soon the battery follows
 */
bool AP_InertialSensor::GyroNoiseCheck::on_battery_power(uint32_t now_ms)
{
    if (_battery_seen_ms == 0) {
        _battery_seen_ms = now_ms;
    }
    const BatteryReading reading = read_battery();
    if (reading != BatteryReading::PRESENT) {
        if (!_without_battery && (reading == BatteryReading::ABSENT ||
                                  AP_HAL::timeout_expired(_battery_seen_ms, now_ms, BATTERY_WAIT_MS))) {
            _without_battery = true;
            if (!_started_on_usb) {
                GCS_SEND_TEXT(MAV_SEVERITY_NOTICE, "Gyro noise check enabled, waiting for battery");
            }
        }
        return false;
    }
    _battery_seen_ms = now_ms;
    if (_without_battery && !_started_on_usb && hal.gpio->usb_connected()) {
        _started_on_usb = true;
        GCS_SEND_TEXT(MAV_SEVERITY_NOTICE, "Gyro noise check: power up on battery, then USB");
    }
    _without_battery = false;
    return !_started_on_usb;
}

/*
  start and stop sampling as the vehicle allows, and finish, while sampling, once every gyro
  has CHUNKS seconds or has stopped giving usable samples. choose_gyro is kept with the result,
  as INS_GYR_CAL is set back before the result is taken. Called from the main thread.
  Returns true on the call that finishes, and false before and after it
 */
bool AP_InertialSensor::GyroNoiseCheck::update(bool choose_gyro)
{
    if (_finished) {
        return false;
    }
    const uint32_t now_ms = AP_HAL::millis();
    const bool on_battery = on_battery_power(now_ms);
    const bool collect = !hal.util->get_soft_armed() && on_battery;
    if (collect && !_collecting) {
        // a gyro's wait for a chunk counts only while sampling
        for (uint32_t &last_ms : _last_chunk_ms) {
            last_ms = now_ms;
        }
        GCS_SEND_TEXT(MAV_SEVERITY_NOTICE, "Gyro noise check: hold vehicle still and level");
        // chunks from before a flight or a change of power are not one measurement with those after
        memset(_chunk_count, 0, sizeof(_chunk_count));
    }
    _collecting = collect;
    if (!_imu.is_still()) {
        for (bool &moved : _moved) {
            moved = true;
        }
    }
    if (!_collecting) {
        return false;
    }

    // with no gyro complete, a gyro waits this long for a chunk, three times what the whole
    // measurement takes, so a check no gyro can complete, as the vehicle was not kept still or
    // no gyro gives usable samples, still ends
    static constexpr uint32_t NO_RESULT_MS = 3 * CHUNKS * 1000U;
    bool any_complete = false;
    for (uint8_t i = 0; i < _imu.get_gyro_count(); i++) {
        if (_chunk_count[i] >= CHUNKS) {
            any_complete = true;
        }
    }
    const uint32_t wait_ms = any_complete ? STALL_MS : NO_RESULT_MS;
    for (uint8_t i = 0; i < _imu.get_gyro_count(); i++) {
        if (_chunk_count[i] < CHUNKS && !AP_HAL::timeout_expired(_last_chunk_ms[i], now_ms, wait_ms)) {
            return false;
        }
    }
    _collecting = false;
    _finished = true;
    _choose_gyro = choose_gyro;
    finish();
    return true;
}

/*
  median of an instance's chunks: it ignores up to four seconds spoilt by a knock or an ESC's
  start-up tones
 */
float AP_InertialSensor::GyroNoiseCheck::median_rms_dps(uint8_t instance) const
{
    float v[CHUNKS];
    memcpy(v, _chunk_rms_dps[instance], sizeof(v));
    for (uint8_t i = 1; i < CHUNKS; i++) {
        const float x = v[i];
        uint8_t j = i;
        while (j > 0 && v[j-1] > x) {
            v[j] = v[j-1];
            j--;
        }
        v[j] = x;
    }
    return 0.5f * (v[CHUNKS/2 - 1] + v[CHUNKS/2]);
}

/*
  report every gyro's noise, warning of one well above what its driver expects of the part,
  and keep each gyro's noise density, its RMS over the root of its noise bandwidth, so gyros
  sampled through different filters compare on the same footing
 */
void AP_InertialSensor::GyroNoiseCheck::finish()
{
    // noise above this multiple of what the driver expects is a fault. At rest the gyros of the
    // healthy boards among 67 read at most 2.7 times their part's expected noise, and a TBS
    // Lucid H7 v1 on battery 20 times, so 7 leaves a factor of about 2.7 either side
    static constexpr float NOISY_RATIO = 7.0f;

    for (uint8_t i = 0; i < _imu.get_gyro_count(); i++) {
        _noise_density[i] = 0;
        if (_chunk_count[i] < CHUNKS) {
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "IMU%u gyro noise not measured", unsigned(i));
            continue;
        }
        const float noise_dps = median_rms_dps(i);
        const AP_InertialSensor_Backend *backend = _imu._find_gyro_backend(i);
        const float expected_dps = backend != nullptr ? backend->expected_gyro_noise_dps() : 0;
        const float bandwidth_hz = backend != nullptr ? backend->gyro_noise_bandwidth_hz() : 0;
        const bool noisy = is_positive(expected_dps) && noise_dps > NOISY_RATIO * expected_dps;
        if (!is_positive(expected_dps)) {
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "IMU%u gyro noise %.3f dps", unsigned(i), double(noise_dps));
        } else if (noisy) {
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "IMU%u gyro noisy: %.3f dps, %.0fx expected",
                          unsigned(i), double(noise_dps), double(noise_dps / expected_dps));
        } else {
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "IMU%u gyro noise %.3f dps, %.1fx expected",
                          unsigned(i), double(noise_dps), double(noise_dps / expected_dps));
        }
        if (is_positive(bandwidth_hz)) {
            _noise_density[i] = noise_dps / sqrtf(bandwidth_hz);
            // a gyro warned of is not chosen: parts differ in expected noise, so one far above its
            // own can still be quieter than a working gyro of another part
            if (_imu.get_gyro_health(i) && _imu.use_gyro(i) && !noisy) {
                _flyable_mask |= 1U << i;
            }
        }
    }
    _result_ready = true;
}

/*
  once, after the check has finished, give each gyro's raw noise density at rest in
  deg/s/sqrt(Hz), 0 for one not measured or of unknown bandwidth, the mask of those measured,
  healthy, in use and not noisy, and whether to fly on a quieter one. False before then and
  after the first true
 */
bool AP_InertialSensor::GyroNoiseCheck::take_result(float noise_density[INS_MAX_INSTANCES], uint8_t &flyable_mask, bool &choose_gyro)
{
    if (!_result_ready) {
        return false;
    }
    memcpy(noise_density, _noise_density, sizeof(_noise_density));
    flyable_mask = _flyable_mask;
    choose_gyro = _choose_gyro;
    _result_ready = false;
    return true;
}

#endif  // AP_INERTIALSENSOR_GYRO_NOISE_CHECK_ENABLED
