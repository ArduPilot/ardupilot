/*
  tests of the background write of a microSD storage file
 */
#include <AP_gtest.h>
#include <AP_BoardConfig/AP_BoardConfig.h>
#include <AP_Filesystem/AP_Filesystem.h>
#include <GCS_MAVLink/GCS_Dummy.h>
#include <StorageManager/StorageManager.h>

const AP_HAL::HAL& hal = AP_HAL::get_HAL();
GCS_Dummy _gcs;

#if CONFIG_HAL_BOARD == HAL_BOARD_SITL && AP_SDCARD_STORAGE_ENABLED

#include <AP_HAL_SITL/Scheduler.h>
#include <atomic>
#include <errno.h>
#include <fcntl.h>
#include <sys/syscall.h>
#include <thread>
#include <unistd.h>

#define TEST_FILE "test_storage_file.stg"

enum class WriteMode {
    NORMAL,
    STALL,
    FAIL,
};
static std::atomic<WriteMode> write_mode{WriteMode::NORMAL};
static std::atomic<bool> fail_fsync;
static std::atomic<uint32_t> good_syncs;
static std::atomic<bool> stalled;
static std::atomic<bool> release;

static bool wait_for(const std::atomic<bool> &flag, uint32_t timeout_ms)
{
    for (uint32_t i=0; i<timeout_ms && !flag; i++) {
        usleep(1000);
    }
    return flag;
}

// these replace the C library functions, to imitate a card which is slow or
// fails. A stalled write takes its data from the buffer when it is released
extern "C" ssize_t write(int fd, const void *buf, size_t count)
{
    if (count == 1024) {
        const WriteMode mode = write_mode.exchange(WriteMode::NORMAL);
        if (mode == WriteMode::FAIL) {
            errno = EIO;
            return -1;
        }
        if (mode == WriteMode::STALL) {
            stalled = true;
            wait_for(release, 10000);
        }
    }
    return syscall(SYS_write, fd, buf, count);
}

extern "C" int fsync(int fd)
{
    if (fail_fsync.exchange(false)) {
        errno = EIO;
        return -1;
    }
    const int ret = syscall(SYS_fsync, fd);
    if (ret == 0) {
        good_syncs++;
    }
    return ret;
}

class StorageFile : public ::testing::Test {
protected:
    void SetUp() override {
        write_mode = WriteMode::NORMAL;
        fail_fsync = false;
        stalled = false;
        release = false;
        if (storage == nullptr) {
            // attached once, as each attach takes an IO process slot
            unlink(TEST_FILE);
            storage = NEW_NOTHROW StorageAccess(StorageManager::StorageMission);
            ASSERT_NE(storage, nullptr);
            ASSERT_TRUE(storage->attach_file(TEST_FILE, 4));
            atexit([] { unlink(TEST_FILE); });
        }
        // start each test with no block left to write. The file may already
        // hold these values, so wait for the sync and not only for the values
        const uint32_t syncs_before = good_syncs;
        storage->write_uint32(100, 0);
        storage->write_uint32(2000, 0);
        ASSERT_TRUE(pump_until_synced(syncs_before, 6000));
        ASSERT_TRUE(flushed(100, 0, 5000));
        ASSERT_TRUE(flushed(2000, 0, 5000));
    }

    uint32_t stored_value(uint16_t ofs) {
        const int fd = open(TEST_FILE, O_RDONLY);
        uint32_t value = UINT32_MAX;
        EXPECT_EQ(pread(fd, &value, sizeof(value), ofs), ssize_t(sizeof(value)));
        close(fd);
        return value;
    }

    // run the IO processes until the file holds the value at the offset
    bool flushed(uint16_t ofs, uint32_t value, uint32_t timeout_ms) {
        const int fd = AP::FS().open(TEST_FILE, O_RDONLY);
        uint32_t stored = 0;
        bool ok = false;
        const uint32_t start_ms = AP_HAL::millis();
        do {
            HALSITL::Scheduler::timer_event();
            ok = AP::FS().lseek(fd, ofs, SEEK_SET) == ofs &&
                 AP::FS().read(fd, &stored, sizeof(stored)) == sizeof(stored);
            if (!ok) {
                break;
            }
            usleep(1000);
        } while (stored != value && AP_HAL::millis() - start_ms < timeout_ms);
        AP::FS().close(fd);
        return ok && stored == value;
    }

    // run the IO processes until another sync succeeds
    bool pump_until_synced(uint32_t syncs_before, uint32_t timeout_ms) {
        const uint32_t start_ms = AP_HAL::millis();
        while (good_syncs == syncs_before &&
               AP_HAL::millis() - start_ms < timeout_ms) {
            HALSITL::Scheduler::timer_event();
            usleep(1000);
        }
        return good_syncs != syncs_before;
    }

    // run the IO processes until the failure flag has the given state
    bool pump_until_failed(bool failed, uint32_t timeout_ms) {
        const uint32_t start_ms = AP_HAL::millis();
        while (StorageManager::storage_failed() != failed &&
               AP_HAL::millis() - start_ms < timeout_ms) {
            HALSITL::Scheduler::timer_event();
            usleep(1000);
        }
        return StorageManager::storage_failed() == failed;
    }

    // run the IO processes on another thread until one is stalled in write()
    std::thread stall_io() {
        write_mode = WriteMode::STALL;
        return std::thread([] {
            for (uint32_t i=0; i<5000 && !stalled; i++) {
                HALSITL::Scheduler::timer_event();
                usleep(1000);
            }
        });
    }

    static StorageAccess *storage;
};

StorageAccess *StorageFile::storage;

TEST_F(StorageFile, WriteBlockDoesNotWaitForCard)
{
    storage->write_uint32(100, 0x11111111);
    std::thread io = stall_io();
    EXPECT_TRUE(wait_for(stalled, 5000));

    std::atomic<bool> done{false};
    std::thread writer([&] {
        storage->write_uint32(2000, 0x22222222);
        done = true;
    });
    EXPECT_TRUE(wait_for(done, 1000));

    release = true;
    writer.join();
    io.join();
    EXPECT_TRUE(flushed(100, 0x11111111, 3000));
    EXPECT_TRUE(flushed(2000, 0x22222222, 3000));
}

TEST_F(StorageFile, ChangeDuringWriteIsKept)
{
    storage->write_uint32(100, 0x11111111);
    std::thread io = stall_io();
    EXPECT_TRUE(wait_for(stalled, 5000));

    std::atomic<bool> done{false};
    std::thread writer([&] {
        storage->write_uint32(100, 0x33333333);
        done = true;
    });
    // the change is made while the write is stalled
    EXPECT_TRUE(wait_for(done, 5000));
    release = true;
    writer.join();
    io.join();
    // the write under way stores the block as it was when it started
    EXPECT_EQ(stored_value(100), 0x11111111U);
    EXPECT_TRUE(flushed(100, 0x33333333, 3000));
}

TEST_F(StorageFile, FailedWriteIsRetried)
{
    storage->write_uint32(100, 0x44444444);
    write_mode = WriteMode::FAIL;
    EXPECT_FALSE(flushed(100, 0x44444444, 1500));
    EXPECT_TRUE(StorageManager::storage_failed());
    EXPECT_TRUE(flushed(100, 0x44444444, 4000));
    EXPECT_FALSE(StorageManager::storage_failed());
}

TEST_F(StorageFile, FailedSyncIsRetried)
{
    storage->write_uint32(100, 0x55555555);
    fail_fsync = true;
    EXPECT_TRUE(pump_until_failed(true, 3000));
    EXPECT_TRUE(pump_until_failed(false, 5000));
    EXPECT_TRUE(flushed(100, 0x55555555, 3000));
}

TEST_F(StorageFile, FailedSyncIsReportedUntilSyncSucceeds)
{
    storage->write_uint32(100, 0x66666666);
    fail_fsync = true;
    EXPECT_TRUE(pump_until_failed(true, 3000));

    // the retry now has a second block to write before it can sync
    storage->write_uint32(2000, 0x77777777);
    const uint32_t syncs_before = good_syncs;
    EXPECT_TRUE(pump_until_failed(false, 6000));
    EXPECT_GT(good_syncs, syncs_before);
    EXPECT_TRUE(flushed(100, 0x66666666, 3000));
    EXPECT_TRUE(flushed(2000, 0x77777777, 3000));
}

#endif  // CONFIG_HAL_BOARD == HAL_BOARD_SITL && AP_SDCARD_STORAGE_ENABLED

AP_GTEST_MAIN()
