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

#include "AP_GPS_SITL.h"

#if AP_SIM_GPS_ENABLED

#include <ctype.h>
#include <stdint.h>
#include <stdlib.h>
#include <stdio.h>
#include <sys/time.h>

extern const AP_HAL::HAL& hal;

/*
  return GPS time of week in milliseconds
 */
/*
  get timeval using simulation time
 */
static void simulation_timeval(struct timeval *tv)
{
    uint64_t now = AP_HAL::micros64();
    static uint64_t first_usec;
    static struct timeval first_tv;
    if (first_usec == 0) {
        first_usec = now;
        first_tv.tv_sec = AP::sitl()->start_time_UTC;
    }
    *tv = first_tv;
    tv->tv_sec += now / 1000000ULL;
    uint64_t new_usec = tv->tv_usec + (now % 1000000ULL);
    tv->tv_sec += new_usec / 1000000ULL;
    tv->tv_usec = new_usec % 1000000ULL;
}
static void gps_time(uint16_t *time_week, uint32_t *time_week_ms)
{
    struct timeval tv;
    simulation_timeval(&tv);
    const uint32_t epoch = 86400*(10*365 + (1980-1969)/4 + 1 + 6 - 2) - (GPS_LEAPSECONDS_MILLIS / 1000ULL);
    uint32_t epoch_seconds = tv.tv_sec - epoch;
    *time_week = epoch_seconds / AP_SEC_PER_WEEK;
    uint32_t t_ms = tv.tv_usec / 1000;
    // report the time the sample was taken, without rounding, so that
    // time_epoch_usec() does not step backwards at any SIM_GPSn_HZ
    *time_week_ms = (epoch_seconds % AP_SEC_PER_WEEK) * AP_MSEC_PER_SEC + t_ms;
}

bool AP_GPS_SITL::read(void)
{
    auto *sitl = AP::sitl();

    // with SIM_GPSn_TYPE 100 the samples come from the GPS simulation,
    // with the SIM_GPSn_ position, velocity, accuracy, delay, lock,
    // glitch and jamming errors applied.  SIM_GPSn_FIXTYPE, BYTELOS and
    // the heading parameters have no effect here, as this backend
    // reports a 3D fix or none, reads no serial data and reports no
    // yaw.  Otherwise the fix is the simulation state
    const SITL::SIM::GPSParms *sim_params = nullptr;
    if (state.instance < ARRAY_SIZE(sitl->gps) &&
        sitl->gps[state.instance].type == SITL::GPS::Type::DIRECT) {
        sim_params = &sitl->gps[state.instance];
    }

    const uint32_t now = AP_HAL::millis();
    // SIM_GPSn_HZ of zero or less would divide by zero; keep 5Hz then
    uint32_t interval_ms = 200U;
    if (sim_params != nullptr && sim_params->hertz.get() > 0) {
        interval_ms = 1000U/sim_params->hertz.get();
    }
    if (now - last_update_ms < interval_ms) {
        return false;
    }
    last_update_ms = now;

    SITL::GPS_Data d;
    if (sim_params != nullptr) {
        if (!model_in_use) {
            // SIM_GPSn_TYPE has just become 100: do not carry the
            // delay history or velocity glitch over from an earlier use
            model.restart();
            model_in_use = true;
        }
        d = model.sample(state.instance);
    } else {
        model_in_use = false;
        d = SITL::GPS_Model::truth(false);
        d.have_lock = true;
        d.num_sats = 15;
    }
    // GPS_Data holds the altitude as a float; report the simulation
    // altitude itself when no GPS simulation applies
    const double altitude = sim_params != nullptr ? double(d.altitude) : sitl->state.altitude;

    uint16_t time_week;
    uint32_t time_week_ms;

    gps_time(&time_week, &time_week_ms);

    state.time_week = time_week;
    state.time_week_ms = time_week_ms;
    state.status = d.have_lock ? AP_GPS_FixType::FIX_3D : AP_GPS_FixType::NONE;
    // without a lock, report 3 satellites as the simulated serial GPS devices do
    state.num_sats = d.have_lock ? d.num_sats : 3;

    state.location = Location{
        int32_t(d.latitude*1e7),
        int32_t(d.longitude*1e7),
        int32_t(altitude*100),
        Location::AltFrame::ABSOLUTE
    };

    state.hdop = 100;
    state.vdop = 100;

    state.have_vertical_velocity = true;
    state.velocity.x = d.speedN;
    state.velocity.y = d.speedE;
    state.velocity.z = d.speedD;

    velocity_to_speed_course(state);

    state.have_speed_accuracy = true;
    state.have_horizontal_accuracy = true;
    state.have_vertical_accuracy = true;
    state.horizontal_accuracy = d.horizontal_acc;
    state.vertical_accuracy = d.vertical_acc;
    state.speed_accuracy = d.speed_acc;

    state.last_gps_time_ms = now;

    return true;
}

#endif  // AP_SIM_GPS_ENABLED
