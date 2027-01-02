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

// tests for the share of the power channel's range that each user power table level has

#include <AP_gtest.h>

#include <AP_VideoTX/AP_VideoTX.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

#if AP_VIDEOTX_POWER_TABLE_ENABLED

// the input, 0 to 1, for a pulse width on a channel with the given range
static float channel_input(uint16_t pwm, uint16_t min, uint16_t max)
{
    return float(pwm - min) / float(max - min);
}

// four levels on a pot calibrated to 987-2011: a quarter of the travel each
TEST(VTXPowerLevel, PotEqualShares)
{
    const uint16_t min = 987, max = 2011;
    EXPECT_EQ(AP_VideoTX::get_power_table_level(channel_input(987, min, max), 4), 0);
    EXPECT_EQ(AP_VideoTX::get_power_table_level(channel_input(1240, min, max), 4), 0);
    EXPECT_EQ(AP_VideoTX::get_power_table_level(channel_input(1245, min, max), 4), 1);
    EXPECT_EQ(AP_VideoTX::get_power_table_level(channel_input(1497, min, max), 4), 1);
    EXPECT_EQ(AP_VideoTX::get_power_table_level(channel_input(1501, min, max), 4), 2);
    EXPECT_EQ(AP_VideoTX::get_power_table_level(channel_input(1753, min, max), 4), 2);
    EXPECT_EQ(AP_VideoTX::get_power_table_level(channel_input(1757, min, max), 4), 3);
    EXPECT_EQ(AP_VideoTX::get_power_table_level(channel_input(2011, min, max), 4), 3);
    // out of range input stays on the end levels
    EXPECT_EQ(AP_VideoTX::get_power_table_level(-0.2f, 4), 0);
    EXPECT_EQ(AP_VideoTX::get_power_table_level(1.2f, 4), 3);
    EXPECT_EQ(AP_VideoTX::get_power_table_level(0.5f, 0), 0);
}

// a 6-position switch with six entries still selects one entry per position,
// with the channel at its default range or calibrated to the switch's ends
TEST(VTXPowerLevel, SixPositionSwitch)
{
    const uint16_t positions[6] = {1165, 1295, 1425, 1555, 1685, 1815};
    for (uint8_t i = 0; i < 6; i++) {
        EXPECT_EQ(AP_VideoTX::get_power_table_level(channel_input(positions[i], 1100, 1900), 6), i);
        EXPECT_EQ(AP_VideoTX::get_power_table_level(channel_input(positions[i], 1165, 1815), 6), i);
    }
}

#endif  // AP_VIDEOTX_POWER_TABLE_ENABLED

AP_GTEST_MAIN()
