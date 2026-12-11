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

#include <AP_Param/AP_Param.h>

/*
    Rover tip-over warning

    Warns the operator when the pitch nears tipping the vehicle forward
    (nose down) or backward (nose up).  Warning only, it never changes
    the vehicle's outputs or mode.
*/
class TipCheck
{
public:

    // constructor
    TipCheck();

    CLASS_NO_COPY(TipCheck);

    // check the pitch and warn the operator, call at 10Hz
    void update();

    // parameter var table
    static const struct AP_Param::GroupInfo var_info[];

private:

    enum class Level : uint8_t {
        NORMAL  = 0,
        CAUTION = 1,
        WARNING = 2,
    };

    // parameters
    AP_Int8 enable;         // 1 to enable the tip-over warning
    AP_Float caution_deg;   // pitch in degrees at which the operator is cautioned
    AP_Float warn_deg;      // pitch in degrees at which the operator is warned

    // state
    Level level;            // current level
    uint32_t raise_ms;      // system time the pitch passed a higher level, 0 if not
};
