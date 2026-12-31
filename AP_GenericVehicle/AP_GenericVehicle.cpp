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
#include "AP_GenericVehicle.h"

#include <AP_AdvancedFailsafe/AP_AdvancedFailsafe.h>

#define FORCE_VERSION_H_INCLUDE
#include "version.h"
#undef FORCE_VERSION_H_INCLUDE

const AP_HAL::HAL& hal = AP_HAL::get_HAL();

AP_GenericVehicle genericvehicle;
AP_Vehicle& vehicle = genericvehicle;

AP_GenericVehicle::AP_GenericVehicle()
{
}

#if AP_SCHEDULER_ENABLED
#define SCHED_TASK(func, rate_hz, max_time_micros, priority) SCHED_TASK_CLASS(AP_GenericVehicle, &genericvehicle, func, rate_hz, max_time_micros, priority)
#define FAST_TASK(func) FAST_TASK_CLASS(AP_GenericVehicle, &genericvehicle, func)
const AP_Scheduler::Task AP_GenericVehicle::scheduler_tasks[] {
#if AP_INERTIALSENSOR_ENABLED
    FAST_TASK_CLASS(AP_InertialSensor, &genericvehicle.ins, update),
#endif
#if AP_AHRS_ENABLED
    FAST_TASK(ahrs_update),
#endif
#if AP_COMPASS_ENABLED
    SCHED_TASK(update_compass,       10, 200, 39),
#endif  // AP_COMPASS_ENABLED
#if HAL_GCS_ENABLED
    SCHED_TASK_CLASS(GCS,            (GCS*)&genericvehicle._gcs,       update_receive,   300,  500,  57),
    SCHED_TASK_CLASS(GCS,            (GCS*)&genericvehicle._gcs,       update_send,      300,  750,  60),
#endif  // HAL_GCS_ENABLED
#if AP_BATTERY_ENABLED
    SCHED_TASK_CLASS(AP_BattMonitor, &genericvehicle.battery,   read,              10, 300, 66),
#endif  // AP_BATTERY_ENABLED
#if AP_INERTIALSENSOR_ENABLED
    SCHED_TASK_CLASS(AP_InertialSensor, &genericvehicle.ins,      periodic,          50,   50, 141),
#endif  // AP_INERTIALSENSOR_ENABLED
};
void AP_GenericVehicle::get_scheduler_tasks(const AP_Scheduler::Task *&tasks, uint8_t &task_count, uint32_t &log_bit) {
    tasks = scheduler_tasks;
    task_count = ARRAY_SIZE(scheduler_tasks);
    log_bit = log_bitx;
}
#endif  // AP_SCHEDULER_ENABLED

void AP_GenericVehicle::init_ardupilot()
{
#if AP_BATTERY_ENABLED
    battery.init();
#endif

#if AP_BARO_ENABLED
    barometer.init();
#endif

#if AP_COMPASS_ENABLED
    compass.init();
#endif

#if AP_AHRS_ENABLED
    ahrs.init();
#endif

#if AP_INERTIALSENSOR_ENABLED
#if AP_SCHEDULER_ENABLED
    ins.init(scheduler.get_loop_rate_hz());
#else
    ins.init(1000);
#endif  // AP_SCHEDULER_ENABLED
#endif  // AP_INERTIALSENSOR_ENABLED

#if AP_AHRS_ENABLED
    ahrs.reset();
#endif

#if AP_BARO_ENABLED
    barometer.set_log_baro_bit(-1);
    barometer.calibrate();
#endif
}

#if AP_AHRS_ENABLED
void AP_GenericVehicle::ahrs_update()
{
    // skip the INS update, as it has its own task
    ahrs.update(true);
}
#endif

#if AP_COMPASS_ENABLED
// read the compasses
void AP_GenericVehicle::update_compass()
{
    compass.read();
}
#endif

/*
 * AdvancedFailsafe compatability.  The following methods allow us to
 * not build and link in the AP_AdvancedFailsafe library while still
 * compiling for all boards:
 */
#if AP_ADVANCEDFAILSAFE_ENABLED
// dummy method to avoid linking AFS
bool AP_AdvancedFailsafe::gcs_terminate(bool should_terminate, const char *reason) {return false;}
AP_AdvancedFailsafe *AP::advancedfailsafe() { return nullptr; }
#endif  // AP_ADVANCEDFAILSAFE_ENABLED

AP_HAL_MAIN_CALLBACKS(&genericvehicle);
