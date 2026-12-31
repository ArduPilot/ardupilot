/*
  Check that one SD storage file cannot clear another file's failure.
 */
#include <AP_gtest.h>
#include <AP_BoardConfig/AP_BoardConfig.h>
#include <AP_Filesystem/AP_Filesystem.h>
#include <GCS_MAVLink/GCS_Dummy.h>
#include <StorageManager/StorageManager.h>

const AP_HAL::HAL& hal = AP_HAL::get_HAL();
GCS_Dummy _gcs;

#if CONFIG_HAL_BOARD == HAL_BOARD_SITL && AP_SDCARD_STORAGE_ENABLED && !AP_FILESYSTEM_LOCAL_IS_LITTLEFS
#include <AP_HAL_SITL/Scheduler.h>
#include <errno.h>
#include <stdlib.h>
#include <unistd.h>

// Simulate the result of the next sync in this test process.
static bool fail_sync;
static unsigned sync_count;
extern "C" int fsync(int fd)
{
    sync_count++;
    if (fail_sync) {
        fail_sync = false;
        errno = EIO;
        return -1;
    }
    return 0;
}

static void flush_at_ms(uint32_t time_ms)
{
    hal.scheduler->stop_clock(time_ms * 1000ULL);
    HALSITL::Scheduler::timer_event();
}

static void flush_after_ms(uint32_t delay_ms)
{
    hal.scheduler->stop_clock(AP_HAL::micros64() + delay_ms * 1000ULL);
    HALSITL::Scheduler::timer_event();
}

static bool attach_temp_file(StorageAccess &storage)
{
    char name[] = "storage_test_XXXXXX";
    const int fd = mkstemp(name);
    if (fd == -1) {
        return false;
    }
    close(fd);
    const bool ok = storage.attach_file(name, 4);
    unlink(name);
    return ok;
}

// Each attachment registers a permanent scheduler callback.
static StorageAccess mission(StorageManager::StorageMission);
static StorageAccess fence(StorageManager::StorageFence);
// Used only by FirstSyncSoonAfterBoot, so the fence file has never failed.
static StorageAccess boot_mission(StorageManager::StorageMission);
static StorageAccess boot_fence(StorageManager::StorageFence);

class StorageFailures : public ::testing::Test {
protected:
    void SetUp() override {
        static const bool attached = attach_temp_file(mission) && attach_temp_file(fence);
        ASSERT_TRUE(attached);
        ASSERT_FALSE(StorageManager::storage_failed());
        sync_count = 0;
    }
};

TEST_F(StorageFailures, IndependentRecovery)
{
    mission.write_byte(0, 1);
    fail_sync = true;
    flush_after_ms(2000);
    ASSERT_EQ(sync_count, 1U);
    ASSERT_TRUE(StorageManager::storage_failed());

    fence.write_byte(0, 2);
    flush_after_ms(100);
    EXPECT_EQ(sync_count, 2U);
    EXPECT_TRUE(StorageManager::storage_failed());

    // The fence sync does not shorten the mission retry delay, and the
    // retry does not need another write.
    flush_after_ms(1000);
    EXPECT_EQ(sync_count, 2U);
    EXPECT_TRUE(StorageManager::storage_failed());
    flush_after_ms(900);
    EXPECT_EQ(sync_count, 3U);
    EXPECT_FALSE(StorageManager::storage_failed());
}

TEST_F(StorageFailures, OverlappingFailures)
{
    mission.write_byte(0, 1);
    fail_sync = true;
    flush_after_ms(2000);
    fence.write_byte(0, 2);
    fail_sync = true;
    flush_after_ms(100);
    ASSERT_EQ(sync_count, 2U);
    ASSERT_TRUE(StorageManager::storage_failed());

    // A second failure on the same file must not count it twice.
    mission.write_byte(0, 3);
    fail_sync = true;
    flush_after_ms(1900);
    EXPECT_EQ(sync_count, 3U);
    fence.write_byte(0, 4);
    flush_after_ms(100);
    EXPECT_EQ(sync_count, 4U);
    EXPECT_TRUE(StorageManager::storage_failed());

    // The first block succeeds, but the file has not been synced yet.
    mission.write_byte(0, 5);
    mission.write_byte(1024, 6);
    flush_after_ms(1900);
    EXPECT_EQ(sync_count, 4U);
    EXPECT_TRUE(StorageManager::storage_failed());
    flush_after_ms(1);
    EXPECT_EQ(sync_count, 5U);
    EXPECT_FALSE(StorageManager::storage_failed());
}

TEST_F(StorageFailures, FirstSyncSoonAfterBoot)
{
    static const bool attached = attach_temp_file(boot_mission) && attach_temp_file(boot_fence);
    ASSERT_TRUE(attached);
    sync_count = 0;
    const uint64_t clock_us = AP_HAL::micros64();

    boot_mission.write_byte(0, 1);
    fail_sync = true;
    flush_at_ms(1000);
    EXPECT_EQ(sync_count, 1U);
    EXPECT_TRUE(StorageManager::storage_failed());

    // The mission failure does not delay the first fence sync.
    boot_fence.write_byte(0, 2);
    flush_at_ms(1100);
    EXPECT_EQ(sync_count, 2U);
    EXPECT_TRUE(StorageManager::storage_failed());

    // Syncing both files here lets the test be repeated in one process.
    boot_fence.write_byte(0, 3);
    flush_at_ms(3000);
    EXPECT_EQ(sync_count, 4U);
    EXPECT_FALSE(StorageManager::storage_failed());

    // The other tests need a clock which does not go back.
    hal.scheduler->stop_clock(clock_us);
}
#endif  // CONFIG_HAL_BOARD == HAL_BOARD_SITL && AP_SDCARD_STORAGE_ENABLED && !AP_FILESYSTEM_LOCAL_IS_LITTLEFS

AP_GTEST_MAIN()
