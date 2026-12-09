#define AP_PARAM_VEHICLE_NAME testvehicle

#include <AP_gtest.h>
#include <AP_HAL_Empty/Scheduler.h>
#include <AP_Math/AP_Math.h>
#include <AP_Param/AP_Param.h>
#include <AP_Vehicle/AP_Vehicle.h>
#include <GCS_MAVLink/GCS.h>

#include <functional>
#include <string.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

class Parameters
{
public:
    enum {
        k_param_first,
        k_param_second,
    };
    AP_Int32 first;
    AP_Int32 second;
};

class TestVehicle : public AP_Vehicle
{
public:
    TestVehicle()
    {
        unused_log_bitmask.set(-1);
    }
    void load_parameters() override {}
    void get_scheduler_tasks(const AP_Scheduler::Task *&tasks, uint8_t &count, uint32_t &log_bit) override
    {
        tasks = nullptr;
        count = 0;
        log_bit = 0;
    }
    bool set_mode(uint8_t, ModeReason) override
    {
        return true;
    }
    uint8_t get_mode() const override
    {
        return 0;
    }

    static const AP_Param::Info var_info[];
    Parameters g;
    AP_Param param_loader{var_info};

protected:
    void init_ardupilot() override {}
    const AP_UInt32 &get_log_bitmask() override
    {
        return unused_log_bitmask;
    }
    const LogStructure *get_log_structures() const override
    {
        return nullptr;
    }
    uint8_t get_num_log_structures() const override
    {
        return 0;
    }

private:
    AP_UInt32 unused_log_bitmask;
};
static TestVehicle testvehicle;

const AP_Param::Info TestVehicle::var_info[] = {
    GSCALAR(first,  "FIRST",  17),
    GSCALAR(second, "SECOND", 23),
    AP_VAREND
};

// Deferred saves send parameter values to GCS; this test has no links.
class TestGCS : public GCS
{
public:
    uint32_t custom_mode() const override
    {
        return 0;
    }
    MAV_TYPE frame_type() const override
    {
        return MAV_TYPE_GENERIC;
    }
    GCS_MAVLINK *chan(uint8_t) override
    {
        return nullptr;
    }
    const GCS_MAVLINK *chan(uint8_t) const override
    {
        return nullptr;
    }
    GCS_MAVLINK *new_gcs_mavlink_backend(AP_HAL::UARTDriver &) override
    {
        return nullptr;
    }
};
static TestGCS test_gcs;

// captures AP_Param's IO callback so the test can run the IO thread's
// work at a chosen moment
class LoadScheduler : public Empty::Scheduler
{
public:
    void register_io_process(AP_HAL::MemberProc proc) override
    {
        io = proc;
    }
    bool is_system_initialized() override
    {
        return false;
    }
    bool in_main_thread() const override
    {
        return true;
    }

    AP_HAL::MemberProc io;
};
static LoadScheduler scheduler;

// storage which can run a callback before a read of a chosen
// location, and records where values were written
class HookedStorage : public AP_HAL::Storage
{
public:
    void init() override {}
    void read_block(void *dst, uint16_t src, size_t size) override
    {
        if (on_read && src == hook_loc) {
            auto hook = on_read;
            on_read = nullptr;
            hook();
        }
        ASSERT_LE(size_t(src) + size, sizeof(bytes));
        memcpy(dst, &bytes[src], size);
    }
    void write_block(uint16_t dst, const void *src, size_t size) override
    {
        ASSERT_LE(size_t(dst) + size, sizeof(bytes));
        memcpy(&bytes[dst], src, size);
        if (size == sizeof(int32_t) && memcmp(src, &watch_value, size) == 0) {
            watch_loc = dst;
        }
    }

    std::function<void()> on_read;
    uint16_t hook_loc;
    int32_t watch_value;
    int32_t watch_loc = -1;

private:
    uint8_t bytes[HAL_STORAGE_SIZE] {};
};

class ParamLoad : public ::testing::Test
{
protected:
    void SetUp() override
    {
        AP_HAL::get_HAL_mutable().scheduler = &scheduler;
        AP_HAL::get_HAL_mutable().storage = &storage;
        AP_Param::erase_all();
        AP_Param::load_all();
        ASSERT_TRUE(bool(scheduler.io));
    }
    void TearDown() override
    {
        AP_HAL::get_HAL_mutable().storage = old_storage;
        AP_HAL::get_HAL_mutable().scheduler = old_scheduler;
    }

    AP_HAL::Scheduler *old_scheduler = hal.scheduler;
    AP_HAL::Storage *old_storage = hal.storage;
    HookedStorage storage;
};

// The IO thread unsets a parameter and re-uses its storage record for
// another parameter of the same type between load() finding the record
// and reading its value.  load() must not return the other parameter's
// value.
TEST_F(ParamLoad, UnsetSlotReusedDuringLoad)
{
    Parameters &g = testvehicle.g;

    storage.watch_value = 1234;
    g.first.set_and_save(1234);
    scheduler.io();
    ASSERT_GE(storage.watch_loc, 0);

    storage.hook_loc = storage.watch_loc;
    storage.on_read = [this, &g] {
        g.first.unset();
        storage.watch_value = 5678;
        g.second.set_and_save(5678);
        scheduler.io();
    };
    EXPECT_FALSE(g.first.load());
    EXPECT_EQ(g.first.get(), 17);
    // the second parameter re-used the first one's record
    EXPECT_EQ(storage.watch_loc, storage.hook_loc);
    EXPECT_TRUE(g.second.load());
    EXPECT_EQ(g.second.get(), 5678);
}

AP_GTEST_MAIN()
