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

   Tests of the table a VTX declares and the default power levels
*/
#include <AP_gtest.h>

#include <AP_VideoTX/AP_VideoTX.h>

#if AP_VIDEOTX_DEVICE_TABLE_ENABLED

#include <AP_Math/AP_Math.h>
#include <string.h>

const AP_HAL::HAL& hal = AP_HAL::get_HAL();

using Table = AP_VideoTX_DeviceTable;

static Table::PowerLevel level(uint16_t value, const char *label)
{
    Table::PowerLevel p {};
    p.value = value;
    memcpy(p.label, label, MIN(strlen(label), size_t(Table::POWER_LABEL_LENGTH)));
    p.label_length = strlen(label);
    return p;
}

static bool get_band(const Table &table, uint8_t band, Table::Band &b)
{
    uint8_t num_channels;
    return table.get_band(band, b, num_channels);
}

static void set_levels(Table &table, const Table::PowerLevel *levels, uint8_t count)
{
    for (uint8_t i = 0; i < count; i++) {
        ASSERT_TRUE(table.set_power_level(i + 1, levels[i]));
    }
}

TEST(VTXDeviceTable, Size)
{
    Table table {};
    // betaflight's limits
    EXPECT_FALSE(table.set_size(9, 8, 8, false));
    EXPECT_FALSE(table.set_size(8, 9, 8, false));
    EXPECT_FALSE(table.set_size(8, 8, 9, false));
    EXPECT_TRUE(table.set_size(6, 8, 5, true));
    uint8_t bands, channels, levels;
    table.get_size(bands, channels, levels);
    EXPECT_EQ(6U, bands);
    EXPECT_EQ(8U, channels);
    EXPECT_EQ(5U, levels);
}

TEST(VTXDeviceTable, Bands)
{
    Table table {};
    ASSERT_TRUE(table.set_size(6, 8, 5, true));
    const Table::Band race { {'R', 'A', 'C', 'E', ' ', ' ', ' ', ' '}, 'R', true,
        {5658, 5695, 5732, 5769, 5806, 5843, 5880, 5917} };
    EXPECT_TRUE(table.set_band(5, race));
    Table::Band b;
    EXPECT_TRUE(get_band(table, 5, b));
    EXPECT_EQ(0, memcmp(&race, &b, sizeof(b)));

    // only declared bands can be set, any betaflight holds read
    EXPECT_FALSE(table.set_band(7, race));
    EXPECT_FALSE(table.set_band(0, race));
    EXPECT_TRUE(get_band(table, 8, b));
    EXPECT_FALSE(get_band(table, 9, b));
    EXPECT_FALSE(get_band(table, 0, b));

    // channels past the declared count are dropped
    ASSERT_TRUE(table.set_size(6, 4, 5, false));
    EXPECT_TRUE(table.set_band(5, race));
    EXPECT_TRUE(get_band(table, 5, b));
    EXPECT_EQ(5769U, b.freq_mhz[3]);
    EXPECT_EQ(0U, b.freq_mhz[4]);

    // a clearing size empties the table
    ASSERT_TRUE(table.set_size(6, 8, 5, true));
    EXPECT_TRUE(get_band(table, 5, b));
    EXPECT_EQ(0U, b.freq_mhz[0]);
    EXPECT_EQ(0, b.letter);
}

TEST(VTXDeviceTable, PowerLevels)
{
    Table table {};
    ASSERT_TRUE(table.set_size(6, 8, 5, true));
    EXPECT_TRUE(table.set_power_level(2, level(2, "RCE")));
    Table::PowerLevel p;
    EXPECT_TRUE(table.get_power_level(2, p));
    EXPECT_EQ(2U, p.value);
    EXPECT_EQ(0, memcmp(p.label, "RCE", 3));
    EXPECT_FALSE(table.set_power_level(6, level(30, "MAX")));
    EXPECT_FALSE(table.set_power_level(0, level(30, "MAX")));
    EXPECT_TRUE(table.get_power_level(8, p));
    EXPECT_FALSE(table.get_power_level(9, p));
}

// ExpressLRS and OpenVTx: dBm values, with sentinels for 0mW and race mode
TEST(VTXDeviceTable, PowerExpressLRS)
{
    Table table {};
    ASSERT_TRUE(table.set_size(6, 8, 5, true));
    // nothing uploaded yet
    EXPECT_EQ(-1, table.get_power_mw(1));
    EXPECT_FALSE(table.has_known_power());
    EXPECT_EQ(0U, table.get_power_level_for_mw(25));
    uint16_t powers[Table::MAX_POWER_LEVELS + 1];
    EXPECT_EQ(0U, table.get_switch_powers_mw(powers, 800));

    const Table::PowerLevel levels[] { level(1, "0  "), level(2, "RCE"), level(14, "25 "), level(20, "100"), level(26, "400") };
    set_levels(table, levels, ARRAY_SIZE(levels));
    EXPECT_TRUE(table.has_known_power());
    EXPECT_EQ(0, table.get_power_mw(1));
    // race mode is not a power
    EXPECT_EQ(-1, table.get_power_mw(2));
    EXPECT_EQ(25, table.get_power_mw(3));
    EXPECT_EQ(-1, table.get_power_mw(6));

    // the most powerful level not above the power asked for
    EXPECT_EQ(3U, table.get_power_level_for_mw(25));
    EXPECT_EQ(4U, table.get_power_level_for_mw(100));
    EXPECT_EQ(4U, table.get_power_level_for_mw(200));
    EXPECT_EQ(5U, table.get_power_level_for_mw(800));
    EXPECT_EQ(1U, table.get_power_level_for_mw(0));
    // below the least powerful: that, not the 0mW level
    EXPECT_EQ(3U, table.get_power_level_for_mw(10));

    // the RC power switch steps through pitmode then its powers
    ASSERT_EQ(4U, table.get_switch_powers_mw(powers, 800));
    const uint16_t want[] { 0, 25, 100, 400 };
    EXPECT_EQ(0, memcmp(want, powers, sizeof(want)));
    ASSERT_EQ(3U, table.get_switch_powers_mw(powers, 100));
    EXPECT_EQ(0, memcmp(want, powers, 3 * sizeof(powers[0])));
}

// betaflight's table for HDZero, which HDZero does not upload itself: dBm
// values, a "MAX" label and unused levels, which HDZero takes as 0mW
TEST(VTXDeviceTable, PowerHDZero)
{
    Table table {};
    ASSERT_TRUE(table.set_size(6, 8, 5, false));
    const Table::PowerLevel levels[] { level(14, "25 "), level(23, "200"), level(27, "500"), level(30, "MAX"), level(0, "0  ") };
    set_levels(table, levels, ARRAY_SIZE(levels));
    EXPECT_EQ(1000, table.get_power_mw(4));
    EXPECT_EQ(0, table.get_power_mw(5));
    EXPECT_EQ(1U, table.get_power_level_for_mw(25));
    EXPECT_EQ(3U, table.get_power_level_for_mw(800));
    EXPECT_EQ(4U, table.get_power_level_for_mw(1000));
    EXPECT_EQ(5U, table.get_power_level_for_mw(0));
    // a power below the least powerful never turns its RF off
    EXPECT_EQ(1U, table.get_power_level_for_mw(10));

    // the table for a race HDZero lists 25 and 200mW then three unused levels
    const Table::PowerLevel race[] { level(14, "25 "), level(23, "200"), level(0, "0  "), level(0, "0  "), level(0, "0  ") };
    set_levels(table, race, ARRAY_SIZE(race));
    uint16_t powers[Table::MAX_POWER_LEVELS + 1];
    ASSERT_EQ(3U, table.get_switch_powers_mw(powers, 800));
    const uint16_t want[] { 0, 25, 200 };
    EXPECT_EQ(0, memcmp(want, powers, sizeof(want)));
    EXPECT_EQ(3U, table.get_power_level_for_mw(0));
}

// a VTX which gives mW values and labels them in mW
TEST(VTXDeviceTable, PowerMilliwatts)
{
    Table table {};
    ASSERT_TRUE(table.set_size(5, 8, 7, true));
    const Table::PowerLevel levels[] { level(1, "1  "), level(25, "25 "), level(50, "50 "), level(100, "100"),
                                       level(150, "150"), level(200, "200"), level(250, "250")
                                     };
    set_levels(table, levels, ARRAY_SIZE(levels));
    EXPECT_EQ(250, table.get_power_mw(7));
    EXPECT_EQ(2U, table.get_power_level_for_mw(25));
    EXPECT_EQ(3U, table.get_power_level_for_mw(50));
    EXPECT_EQ(4U, table.get_power_level_for_mw(100));
    EXPECT_EQ(4U, table.get_power_level_for_mw(140));
    EXPECT_EQ(7U, table.get_power_level_for_mw(800));

    // all of them, in order, after pitmode
    uint16_t powers[Table::MAX_POWER_LEVELS + 1];
    ASSERT_EQ(8U, table.get_switch_powers_mw(powers, 800));
    const uint16_t want[] { 0, 1, 25, 50, 100, 150, 200, 250 };
    EXPECT_EQ(0, memcmp(want, powers, sizeof(want)));
    // a maximum below every level leaves pitmode and the least powerful
    ASSERT_EQ(2U, table.get_switch_powers_mw(powers, 0));
    EXPECT_EQ(1U, powers[1]);
}

// levels of the same power: the first, and once in the switch
TEST(VTXDeviceTable, PowerTies)
{
    Table table {};
    ASSERT_TRUE(table.set_size(0, 0, 4, true));
    const Table::PowerLevel levels[] { level(26, "400"), level(14, "25 "), level(20, "400"), level(14, "25 ") };
    set_levels(table, levels, ARRAY_SIZE(levels));
    EXPECT_EQ(2U, table.get_power_level_for_mw(25));
    EXPECT_EQ(1U, table.get_power_level_for_mw(400));
    uint16_t powers[Table::MAX_POWER_LEVELS + 1];
    ASSERT_EQ(3U, table.get_switch_powers_mw(powers, 800));
    const uint16_t want[] { 0, 25, 400 };
    EXPECT_EQ(0, memcmp(want, powers, sizeof(want)));
}

// a label cut to fit is not the power, and changes to the levels are counted
TEST(VTXDeviceTable, PowerCutLabel)
{
    Table table {};
    const uint8_t changes = table.get_power_levels_changes();
    ASSERT_TRUE(table.set_size(0, 0, 2, true));
    EXPECT_NE(changes, table.get_power_levels_changes());
    ASSERT_TRUE(table.set_power_level(1, level(20, "100")));
    const uint8_t uploaded = table.get_power_levels_changes();
    ASSERT_TRUE(table.set_power_level(2, level(30, "1000")));
    EXPECT_NE(uploaded, table.get_power_levels_changes());
    // a level sent again unchanged is not a change
    const uint8_t resent = table.get_power_levels_changes();
    ASSERT_TRUE(table.set_power_level(2, level(30, "1000")));
    EXPECT_EQ(resent, table.get_power_levels_changes());
    EXPECT_EQ(100, table.get_power_mw(1));
    EXPECT_EQ(1000, table.get_power_mw(2));
    EXPECT_EQ(1U, table.get_power_level_for_mw(100));
    // the same sizes again do not change the levels
    const uint8_t declared = table.get_power_levels_changes();
    ASSERT_TRUE(table.set_size(0, 0, 2, false));
    EXPECT_EQ(declared, table.get_power_levels_changes());
}

// no label: the value is dBm, read with the built-in levels' mW, if it is a power
TEST(VTXDeviceTable, PowerNoLabel)
{
    Table table {};
    ASSERT_TRUE(table.set_size(0, 0, 5, true));
    const Table::PowerLevel levels[] { level(26, ""), level(27, ""), level(46, ""), level(1000, ""), level(13, "") };
    set_levels(table, levels, ARRAY_SIZE(levels));
    EXPECT_EQ(400, table.get_power_mw(1));
    EXPECT_EQ(500, table.get_power_mw(2));
    // more than VTX_POWER holds, not a value, and below any VTX's power
    EXPECT_EQ(-1, table.get_power_mw(3));
    EXPECT_EQ(-1, table.get_power_mw(4));
    EXPECT_EQ(-1, table.get_power_mw(5));
    EXPECT_EQ(2U, table.get_power_level_for_mw(500));
}

// the levels taken for a VTX that gives an index without declaring them
TEST(VTXDeviceTable, DefaultPowerLevels)
{
    // CRSF gives a zero based index, of which 0 to 3 are known
    const uint16_t crsf[] { 25, 100, 400, 800 };
    for (uint8_t i = 0; i < 16; i++) {
        EXPECT_EQ(i < ARRAY_SIZE(crsf) ? crsf[i] : 0U, AP_VideoTX::get_default_power_mw(i + 1));
    }
    EXPECT_EQ(0U, AP_VideoTX::get_default_power_mw(0));
    EXPECT_EQ(0U, AP_VideoTX::get_default_power_index(0));
    EXPECT_EQ(1U, AP_VideoTX::get_default_power_index(10));
    EXPECT_EQ(1U, AP_VideoTX::get_default_power_index(99));
    EXPECT_EQ(2U, AP_VideoTX::get_default_power_index(100));
    EXPECT_EQ(3U, AP_VideoTX::get_default_power_index(500));
    EXPECT_EQ(4U, AP_VideoTX::get_default_power_index(2500));
}

AP_GTEST_MAIN()

#else

AP_GTEST_MAIN()

#endif  // AP_VIDEOTX_DEVICE_TABLE_ENABLED
