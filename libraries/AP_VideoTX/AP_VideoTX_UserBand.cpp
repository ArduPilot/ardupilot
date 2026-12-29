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

#include "AP_VideoTX.h"

#if AP_VIDEOTX_ENABLED && AP_VIDEOTX_TABLE_ENABLED

const AP_Param::GroupInfo AP_VideoTX::UserBand::var_info[] = {

    // @Param: REPL
    // @DisplayName: User band placement
    // @Description: Where this user band goes. -1 adds it after the factory bands, user band 1 as band 11 and user band 2 as band 12. 0 to 10 replaces the set channels of that factory band (numbered as in VTX_BAND). A channel that is set is commanded by frequency in either case. Other values add the band. If both user bands replace the same factory band, user band 2 takes precedence.
    // @Values: -1:Add as User Band,0:Replace Band A,1:Replace Band B,2:Replace Band E,3:Replace Airwave,4:Replace RaceBand,5:Replace Low RaceBand,6:Replace 1G3 Band A,7:Replace 1G3 Band B,8:Replace Band X,9:Replace 3G3 Band A,10:Replace 3G3 Band B
    // @User: Advanced
    AP_GROUPINFO("REPL", 1, AP_VideoTX::UserBand, replace, -1),

    // @Param: CH1
    // @DisplayName: User band channel 1 frequency
    // @Description: Frequency of channel 1 of this user band. 0 leaves the channel unset: unused in an added band, the factory frequency in a replaced band. -1 disables the channel. Other values outside 1000 to 6000 also disable it.
    // @Units: MHz
    // @Range: -1 6000
    // @User: Advanced
    AP_GROUPINFO("CH1", 2, AP_VideoTX::UserBand, frequency_mhz[0], 0),

    // @Param: CH2
    // @DisplayName: User band channel 2 frequency
    // @Description: Frequency of channel 2 of this user band. 0 leaves the channel unset: unused in an added band, the factory frequency in a replaced band. -1 disables the channel. Other values outside 1000 to 6000 also disable it.
    // @Units: MHz
    // @Range: -1 6000
    // @User: Advanced
    AP_GROUPINFO("CH2", 3, AP_VideoTX::UserBand, frequency_mhz[1], 0),

    // @Param: CH3
    // @DisplayName: User band channel 3 frequency
    // @Description: Frequency of channel 3 of this user band. 0 leaves the channel unset: unused in an added band, the factory frequency in a replaced band. -1 disables the channel. Other values outside 1000 to 6000 also disable it.
    // @Units: MHz
    // @Range: -1 6000
    // @User: Advanced
    AP_GROUPINFO("CH3", 4, AP_VideoTX::UserBand, frequency_mhz[2], 0),

    // @Param: CH4
    // @DisplayName: User band channel 4 frequency
    // @Description: Frequency of channel 4 of this user band. 0 leaves the channel unset: unused in an added band, the factory frequency in a replaced band. -1 disables the channel. Other values outside 1000 to 6000 also disable it.
    // @Units: MHz
    // @Range: -1 6000
    // @User: Advanced
    AP_GROUPINFO("CH4", 5, AP_VideoTX::UserBand, frequency_mhz[3], 0),

    // @Param: CH5
    // @DisplayName: User band channel 5 frequency
    // @Description: Frequency of channel 5 of this user band. 0 leaves the channel unset: unused in an added band, the factory frequency in a replaced band. -1 disables the channel. Other values outside 1000 to 6000 also disable it.
    // @Units: MHz
    // @Range: -1 6000
    // @User: Advanced
    AP_GROUPINFO("CH5", 6, AP_VideoTX::UserBand, frequency_mhz[4], 0),

    // @Param: CH6
    // @DisplayName: User band channel 6 frequency
    // @Description: Frequency of channel 6 of this user band. 0 leaves the channel unset: unused in an added band, the factory frequency in a replaced band. -1 disables the channel. Other values outside 1000 to 6000 also disable it.
    // @Units: MHz
    // @Range: -1 6000
    // @User: Advanced
    AP_GROUPINFO("CH6", 7, AP_VideoTX::UserBand, frequency_mhz[5], 0),

    // @Param: CH7
    // @DisplayName: User band channel 7 frequency
    // @Description: Frequency of channel 7 of this user band. 0 leaves the channel unset: unused in an added band, the factory frequency in a replaced band. -1 disables the channel. Other values outside 1000 to 6000 also disable it.
    // @Units: MHz
    // @Range: -1 6000
    // @User: Advanced
    AP_GROUPINFO("CH7", 8, AP_VideoTX::UserBand, frequency_mhz[6], 0),

    // @Param: CH8
    // @DisplayName: User band channel 8 frequency
    // @Description: Frequency of channel 8 of this user band. 0 leaves the channel unset: unused in an added band, the factory frequency in a replaced band. -1 disables the channel. Other values outside 1000 to 6000 also disable it.
    // @Units: MHz
    // @Range: -1 6000
    // @User: Advanced
    AP_GROUPINFO("CH8", 9, AP_VideoTX::UserBand, frequency_mhz[7], 0),

    AP_GROUPEND
};

#endif  // AP_VIDEOTX_ENABLED && AP_VIDEOTX_TABLE_ENABLED
