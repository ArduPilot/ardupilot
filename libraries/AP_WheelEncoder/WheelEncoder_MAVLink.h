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
#pragma once

#include "AP_WheelEncoder_config.h"

#if AP_WHEELENCODER_MAVLINK_ENABLED

#include "WheelEncoder_Backend.h"

/*
  Wheel encoder fed by the WHEEL_DISTANCE MAVLink message, for vehicles
  whose encoders are read by an external board rather than by the
  autopilot's own pins.

  Each instance takes its distance from the matching index of the
  message's distance array, so the first instance reads distance[0] and
  so on. Only messages from components on this vehicle are accepted.
  Fill time_usec in microseconds from the sender's own steady clock,
  rising with each message: rates and EKF3 samples are taken over its
  intervals, as messages often arrive bunched together.  Use a 64-bit
  clock that never steps, not wall-clock time: a message whose time does
  not rise is ignored, and one whose interval is 100ms or more from ours
  gives no rate, but a smaller step reads as a false speed for one message.
  Send the distance since the sender started rather than a lifetime
  total, as larger distances lose precision, and a change faster than
  100m/s is rejected as corrupt.

  Send at 5Hz or more: the wheels take turns, one per message used
  (messages under 25ms apart are combined), and EKF3 only fuses samples
  dated within 100ms of its own time.  Alongside wheel encoders read by
  the autopilot, send at 25Hz or more: a streamed sample is dated after
  the sample sent before it, so up to about one message interval after
  the middle of the interval it measures, and a sample from an encoder
  read by the autopilot a few tens of milliseconds late.
*/
class AP_WheelEncoder_MAVLink : public AP_WheelEncoder_Backend
{
public:
    using AP_WheelEncoder_Backend::AP_WheelEncoder_Backend;

    // readings arrive through handle_msg, so there is nothing to poll
    void update() override {}

    // true if a reading has given a rate recently
    bool healthy() const override;

    // readings arrive at the sender's rate
    bool streamed() const override { return true; }

    void handle_msg(const mavlink_message_t &msg) override;

private:
    uint64_t _last_sender_ms;   // sender's time of the last reading
    uint32_t _last_rate_ms;     // our time of the last reading that gave a rate
};

#endif  // AP_WHEELENCODER_MAVLINK_ENABLED
