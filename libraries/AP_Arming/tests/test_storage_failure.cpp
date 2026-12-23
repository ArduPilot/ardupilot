#include <AP_gtest.h>
#include <AP_Arming/AP_Arming.h>
#include <AP_HAL/Storage.h>
#include <AP_Logger/AP_Logger.h>
#include <GCS_MAVLink/GCS_Dummy.h>

const AP_HAL::HAL& hal = AP_HAL::get_HAL();
static GCS_Dummy gcs_dummy;
static AP_Logger logger;

class FailedStorage : public AP_HAL::Storage
{
public:
    void init() override {}
    void read_block(void *, uint16_t, size_t) override {}
    void write_block(uint16_t, const void *, size_t) override {}
    bool healthy() override
    {
        return false;
    }
};

class TestArming : public AP_Arming
{
public:
    bool pre_arm_checks(bool report) override
    {
        pre_arm_called = true;
        return system_checks(report);
    }

    bool arm_checks(Method) override
    {
        return true;
    }

    bool mandatory_checks(bool) override
    {
        return true;
    }

    bool pre_arm_called = false;
};

TEST(StorageFailure, BlocksNormalArmingButAllowsOverride)
{
    FailedStorage storage;
    auto &mutable_hal = AP_HAL::get_HAL_mutable();
    auto *previous_storage = mutable_hal.storage;
    mutable_hal.storage = &storage;

    static TestArming arming;
    EXPECT_FALSE(arming.arm(AP_Arming::Method::MAVLINK, true));
    EXPECT_TRUE(arming.pre_arm_called);
    arming.pre_arm_called = false;
    EXPECT_TRUE(arming.arm(AP_Arming::Method::MAVLINK, false));
    EXPECT_FALSE(arming.pre_arm_called);

    mutable_hal.storage = previous_storage;
}

AP_GTEST_MAIN()
