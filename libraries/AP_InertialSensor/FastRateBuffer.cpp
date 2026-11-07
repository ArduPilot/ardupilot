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

#include <AP_AHRS/AP_AHRS.h>
#include "AP_InertialSensor_rate_config.h"
#include "AP_InertialSensor.h"
#include "AP_InertialSensor_Backend.h"

#if AP_INERTIALSENSOR_FAST_SAMPLE_WINDOW_ENABLED
#include "FastRateBuffer.h"
#include <stdio.h>
#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
#include <unistd.h>
#endif

extern const AP_HAL::HAL& hal;

#if CONFIG_HAL_BOARD == HAL_BOARD_CHIBIOS
// hal.console can be accessed from bus threads on ChibiOS
#define debug(fmt, args ...)  do {hal.console->printf("IMU: " fmt "\n", ## args); } while(0)
#else
#define debug(fmt, args ...)  do {printf("IMU: " fmt "\n", ## args); } while(0)
#endif

// enable the fast rate buffer and start pushing samples to it
void AP_InertialSensor::enable_fast_rate_buffer()
{
    if (fast_rate_buffer_enabled) {
        return;
    }
    if (fast_rate_buffer == nullptr) {
        fast_rate_buffer = NEW_NOTHROW FastRateBuffer();
    }
    fast_rate_buffer_enabled = fast_rate_buffer != nullptr;
}

// disable the fast rate buffer and stop pushing samples to it
void AP_InertialSensor::disable_fast_rate_buffer()
{
    fast_rate_buffer_enabled = false;
    if (fast_rate_buffer != nullptr) {
        fast_rate_buffer->reset();
    }
}

// get the number of available gyro samples in the fast rate buffer
uint32_t AP_InertialSensor::get_num_gyro_samples()
{
    if (!fast_rate_buffer_enabled || fast_rate_buffer == nullptr) {
        return 0;
    }
    return fast_rate_buffer->get_num_gyro_samples();
}

// set the rate at which samples are collected, unused samples are dropped
void AP_InertialSensor::set_rate_decimation(uint8_t rdec)
{
    if (!fast_rate_buffer_enabled || fast_rate_buffer == nullptr) {
        return;
    }
    fast_rate_buffer->set_rate_decimation(rdec);
}

// whether or not to push the current gyro sample
bool AP_InertialSensor::is_rate_loop_gyro_enabled(uint8_t instance) const
{
    if (!fast_rate_buffer_enabled || fast_rate_buffer == nullptr) {
        return false;
    }
    return fast_rate_buffer->use_rate_loop_gyro_samples() && instance == get_rate_loop_gyro_instance();
}

// the gyro instance whose samples are pushed to the rate loop
uint8_t AP_InertialSensor::get_rate_loop_gyro_instance() const
{
    return AP::ahrs().get_primary_gyro_index();
}

// whether or not to use the dynamic fifo
bool AP_InertialSensor::is_dynamic_fifo_enabled(uint8_t instance) const
{
    if (!fast_rate_buffer_enabled || fast_rate_buffer == nullptr) {
        return false;
    }
    return (_fast_sampling_mask & (1U<<instance)) != 0
            && fast_rate_buffer->use_rate_loop_gyro_samples();
}

// get the next available gyro sample from the fast rate buffer
bool AP_InertialSensor::get_next_gyro_sample(Vector3f& gyro)
{
    if (!fast_rate_buffer_enabled || fast_rate_buffer == nullptr) {
        return false;
    }

    return fast_rate_buffer->get_next_gyro_sample(gyro);
}


bool FastRateBuffer::get_next_gyro_sample(Vector3f& gyro)
{
    if (!use_rate_loop_gyro_samples()) {
        return false;
    }

    if (_rate_loop_gyro_window.available() == 0) {
        _notifier.wait_blocking();
    }

    WITH_SEMAPHORE(_mutex);

    return _rate_loop_gyro_window.pop(gyro);
}

void FastRateBuffer::reset()
{
    // the window and the counts are shared with the pushing thread: without
    // the mutex a push landing between the clear and the count copy leaves
    // the output count one behind, and every later rendezvous waits out its
    // whole bound for an output which has already been discarded
    WITH_SEMAPHORE(_mutex);

    _rate_loop_gyro_window.clear();
#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
    // the samples just discarded will never be popped, so the rate
    // loop will never write their outputs: bring the output count up to
    // the push count, or every later wait_for_rate_loop_gyro_consumption()
    // waits out its whole bound for outputs which are not coming
    _rate_loop_output_count.store(_rate_loop_push_count.load());
#endif
}

bool AP_InertialSensor::push_next_gyro_sample(const Vector3f& gyro)
{
    if (!fast_rate_buffer_enabled || fast_rate_buffer == nullptr) {
        return false;
    }

    if (++fast_rate_buffer->rate_decimation_count < fast_rate_buffer->rate_decimation) {
        return false;
    }
    /*
        tell the rate thread we have a new sample
    */
    {
        WITH_SEMAPHORE(fast_rate_buffer->_mutex);

        if (fast_rate_buffer->_rate_loop_gyro_window.push(gyro)) {
#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
            // SITL's lockstep waits for the rate loop's outputs for this
            // sample; see wait_for_rate_loop_gyro_consumption()
            fast_rate_buffer->count_rate_loop_push();
#endif
        } else {
            debug("dropped rate loop sample");
        }
        fast_rate_buffer->rate_decimation_count = 0;
    }
    // signal after releasing the mutex, or the higher-priority rate thread
    // wakes only to block on it and bounce back via priority inheritance
    fast_rate_buffer->_notifier.signal();
    return true;
}

#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
/*
  In SITL the rate thread is a real thread outside the lockstep
  barrier.  Without a rendezvous, a rate thread starved of host CPU
  leaves the simulation flying physics steps on stale motor outputs:
  on a loaded machine running many SITLs the vehicle departs
  controlled flight within seconds of takeoff (observed at -133
  degrees of roll and 848 deg/s at ground contact), and the rate
  thread's CPU-load governor flaps as a side effect.  Wait - bounded
  by real time, since blocking here freezes simulated time - for the
  rate thread to drain the sample we just pushed, extending the
  lockstep to cover the fast rate loop.
 */
void AP_InertialSensor::wait_for_rate_loop_gyro_consumption(void)
{
    if (!fast_rate_buffer_enabled || fast_rate_buffer == nullptr) {
        return;
    }
    // the rendezvous has to be the motor outputs, not the pop: the rate
    // thread takes a sample off the window before it runs the rate
    // controller and calls motors_output(), so an empty window does not
    // mean the outputs for the last sample are written.  Wait for the
    // rate loop to have written outputs for every sample pushed so far:
    // the window holds at most a handful, and anything it dropped was
    // accounted for by reset().  A target taken from the push count also
    // cannot be missed - unlike a snapshot of the output count, which
    // the rate thread could move between the push and the snapshot,
    // leaving us to wait out the whole bound for an event already past.
    const uint32_t target = fast_rate_buffer->rate_loop_push_count();
    // 100 * 100us: a generous real-time bound so a stopped or dying
    // rate thread cannot hang the simulation
    for (uint8_t i = 0; i < 100; i++) {
        // unsigned difference, so this still holds across a wrap of
        // either count
        if ((int32_t)(fast_rate_buffer->rate_loop_output_count() - target) >= 0) {
            break;
        }
        usleep(100);
    }
}

/*
  called by the rate thread once it has written the motor outputs for
  the sample it took, which is what wait_for_rate_loop_gyro_consumption
  waits for
 */
void AP_InertialSensor::rate_loop_outputs_written(void)
{
    if (!fast_rate_buffer_enabled || fast_rate_buffer == nullptr) {
        return;
    }
    fast_rate_buffer->count_rate_loop_output();
}
#endif  // CONFIG_HAL_BOARD == HAL_BOARD_SITL

void AP_InertialSensor::update_backend_filters()
{
    for (uint8_t i=0; i<_backend_count; i++) {
        _backends[i]->update_filters();
    }
}

void AP_InertialSensor_Backend::update_filters()
{
    WITH_SEMAPHORE(_sem);

    update_accel_filters(accel_instance);
    update_gyro_filters(gyro_instance);
}

#endif // AP_INERTIALSENSOR_FAST_SAMPLE_WINDOW_ENABLED
