#include <AP_gtest.h>
#include <AP_HAL/AP_HAL.h>
#include <AP_HAL/CANIface.h>

const AP_HAL::HAL& hal = AP_HAL::get_HAL();

TEST(CANFrame, ClassicDataLength)
{
    AP_HAL::CANFrame frame;
    for (uint8_t dlc = 0; dlc <= 15; dlc++) {
        frame.dlc = dlc;
        EXPECT_EQ(frame.dataLength(), dlc <= 8 ? dlc : 8);
    }
}

#if HAL_CANFD_SUPPORTED
TEST(CANFrame, FDDataLength)
{
    const uint8_t lengths[] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64};
    AP_HAL::CANFrame frame;
    frame.setCanFD(true);
    for (uint8_t dlc = 0; dlc <= 15; dlc++) {
        frame.dlc = dlc;
        EXPECT_EQ(frame.dataLength(), lengths[dlc]);
    }
}
#endif

AP_GTEST_MAIN()
