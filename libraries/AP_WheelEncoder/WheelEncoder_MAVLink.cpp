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

#include "AP_WheelEncoder_config.h"

#if AP_WHEELENCODER_MAVLINK_ENABLED

#include "WheelEncoder_MAVLink.h"

#include <AP_HAL/AP_HAL.h>

#define WHEELENCODER_MAVLINK_MAX_SPEED 100.0f    // m/s, any faster change is a corrupt reading
#define WHEELENCODER_MAVLINK_MIN_MS    10        // readings closer than this by the sender's clock are combined

bool AP_WheelEncoder_MAVLink::healthy() const
{
    // the first reading has no previous one to give a rate from
    return _state.total_count > 1 &&
           AP_HAL::millis() - _last_rate_ms < WHEELENCODER_STREAM_TIMEOUT_MS;
}

void AP_WheelEncoder_MAVLink::handle_msg(const mavlink_message_t &msg)
{
    if (msg.msgid != MAVLINK_MSG_ID_WHEEL_DISTANCE) {
        return;
    }

    mavlink_wheel_distance_t packet;
    mavlink_msg_wheel_distance_decode(&msg, &packet);

    const uint8_t instance = _state.instance;
    if (instance >= packet.count || instance >= ARRAY_SIZE(packet.distance)) {
        // sender is not reporting this wheel
        return;
    }

    const uint32_t now_ms = AP_HAL::millis();

    // the library stores distance as encoder counts, so convert using
    // this instance's counts per revolution and radius.  These cancel
    // when the frontend converts back to distance
    const float radius = _frontend.get_wheel_radius(instance);
    const int16_t cpr = int16_t(_frontend.get_counts_per_revolution(instance));
    const double distance_m = packet.distance[instance];
    // a distance beyond the count range (about 210km at the default
    // counts per revolution and radius) is rejected along with a corrupt
    // one, so the encoder reports unhealthy rather than a wrong distance
    const double max_distance_m = (is_positive(radius) && cpr != 0) ? double(INT32_MAX) * (M_2PI * radius) / abs(cpr) : 0;
    if (!isfinite(distance_m) || distance_m >= max_distance_m || distance_m <= -max_distance_m) {
        // count the error but keep the last good reading and its time,
        // so a sender of only bad readings is no longer healthy
        _state.error_count++;
        return;
    }
    const int32_t distance_count = lround(distance_m * cpr / (M_2PI * radius));

    // timestamp with our own clock, for health and to match the wheels'
    // readings to a message, but take intervals from the sender's clock, as
    // messages often arrive bunched together
    const uint64_t sender_ms = packet.time_usec / 1000;
    const uint32_t our_dt_ms = now_ms - _state.last_reading_ms;
    if (_state.total_count == 0 || our_dt_ms >= WHEELENCODER_STREAM_TIMEOUT_MS) {
        // the first reading, or the first after a gap, starts afresh with a
        // rate of zero.  The wheel is healthy from the next reading
        _state.dist_count_change = 0;
        _state.dt_ms = 0;
    } else {
        if (sender_ms < _last_sender_ms + WHEELENCODER_MAVLINK_MIN_MS) {
            // a repeated or out of order message, or one too soon to give a
            // good rate, whose change is included in the next one's
            return;
        }
        const uint64_t sender_dt_ms = sender_ms - _last_sender_ms;
        const int64_t count_change = int64_t(distance_count) - _state.distance_count;
        const float change_m = float(count_change) * (M_2PI * radius) / abs(cpr);
        if (fabsf(change_m) > WHEELENCODER_MAVLINK_MAX_SPEED * (our_dt_ms + WHEELENCODER_CLOCK_MISMATCH_MS) * 0.001f) {
            // too fast to be real, even if the message arrived early, as
            // from a corrupt reading or a count restarted without a gap:
            // treat it as a corrupt reading, so after the timeout the next
            // good one starts afresh
            _state.error_count++;
            return;
        }
        const int64_t mismatch_ms = int64_t(sender_dt_ms) - int64_t(our_dt_ms);
        if (mismatch_ms < WHEELENCODER_CLOCK_MISMATCH_MS && mismatch_ms > -WHEELENCODER_CLOCK_MISMATCH_MS) {
            _state.dist_count_change = int32_t(count_change);
            _state.dt_ms = uint32_t(sender_dt_ms);
            _last_rate_ms = now_ms;
        }
        // otherwise the message was delayed or the sender's clock stepped.
        // These look the same, so take the distance but keep the last rate
    }
    _state.distance_count = distance_count;
    _state.total_count++;
    _state.last_reading_ms = now_ms;
    _state.sender_ms = uint32_t(sender_ms);
    _last_sender_ms = sender_ms;
}

#endif  // AP_WHEELENCODER_MAVLINK_ENABLED
