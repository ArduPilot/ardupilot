#include <AP_gtest.h>
#include <AP_FlashStorage/AP_FlashStorage.h>

#include <algorithm>
#include <array>
#include <new>
#include <vector>

const AP_HAL::HAL& hal = AP_HAL::get_HAL();

class FlashStorageRecovery : public testing::Test
{
public:
    static constexpr uint32_t sector_size = 128U * 1024U;
    std::array<uint8_t, AP_FlashStorage::storage_size + 32> image {};
    std::vector<uint8_t> sectors[2] {std::vector<uint8_t>(sector_size, 0xFF),
            std::vector<uint8_t>(sector_size, 0xFF)
    };
    bool fail_erase = false;
    bool fail_read = false;
    bool fail_write = false;
    bool allow_erase = true;
    uint32_t erase_count = 0;

    bool write(uint8_t sector, uint32_t offset, const uint8_t *data, uint16_t length)
    {
        if (fail_write || sector >= 2 || offset > sector_size || length > sector_size - offset) {
            return false;
        }
        for (uint16_t i = 0; i < length; i++) {
            uint8_t &dst = sectors[sector][offset + i];
            if (dst != 0xFF && dst != data[i]) {
                return false;
            }
            dst = data[i];
        }
        return true;
    }

    bool read(uint8_t sector, uint32_t offset, uint8_t *data, uint16_t length)
    {
        if (fail_read || sector >= 2 || offset > sector_size || length > sector_size - offset) {
            return false;
        }
        memcpy(data, sectors[sector].data() + offset, length);
        return true;
    }

    bool erase(uint8_t sector)
    {
        erase_count++;
        if (fail_erase || sector >= 2) {
            return false;
        }
        std::fill(sectors[sector].begin(), sectors[sector].end(), 0xFF);
        return true;
    }

    bool erase_ok()
    {
        return allow_erase;
    }

    AP_FlashStorage storage {image.data(), sector_size,
                        FUNCTOR_BIND_MEMBER(&FlashStorageRecovery::write, bool, uint8_t, uint32_t, const uint8_t *, uint16_t),
                        FUNCTOR_BIND_MEMBER(&FlashStorageRecovery::read, bool, uint8_t, uint32_t, uint8_t *, uint16_t),
                        FUNCTOR_BIND_MEMBER(&FlashStorageRecovery::erase, bool, uint8_t),
                        FUNCTOR_BIND_MEMBER(&FlashStorageRecovery::erase_ok, bool)};
};

#if AP_FLASHSTORAGE_TYPE == AP_FLASHSTORAGE_TYPE_H7
TEST_F(FlashStorageRecovery, RestoresSnapshotIncludingPartialFinalRecord)
{
    std::fill(image.begin() + AP_FlashStorage::storage_size, image.end(), 0xD3);
    image[0] = 0x42;
    image[AP_FlashStorage::storage_size - 1] = 0x91;
    const auto expected = image;
    ASSERT_TRUE(storage.re_initialise());
    std::fill(image.begin(), image.begin() + AP_FlashStorage::storage_size, 0);
    ASSERT_TRUE(storage.init());
    EXPECT_EQ(image, expected);
}

TEST_F(FlashStorageRecovery, RebuildAfterSectorRotation)
{
    FlashStorageRecovery *fixture = this;
    alignas(AP_FlashStorage) uint8_t storage_memory[sizeof(AP_FlashStorage)];
    std::fill_n(storage_memory, sizeof(storage_memory), 1);
    AP_FlashStorage &compact_storage = *new (storage_memory) AP_FlashStorage {
        image.data(), 32U * 1024U,
             FUNCTOR_BIND(fixture, &FlashStorageRecovery::write, bool, uint8_t, uint32_t, const uint8_t *, uint16_t),
             FUNCTOR_BIND(fixture, &FlashStorageRecovery::read, bool, uint8_t, uint32_t, uint8_t *, uint16_t),
             FUNCTOR_BIND(fixture, &FlashStorageRecovery::erase, bool, uint8_t),
             FUNCTOR_BIND(fixture, &FlashStorageRecovery::erase_ok, bool)};
    ASSERT_TRUE(compact_storage.init());
    image[0] = 0x42;
    const auto second_sector_header = std::vector<uint8_t>(sectors[1].begin(), sectors[1].begin() + 128);
    for (unsigned i = 0; i < 1600; i++) {
        ASSERT_TRUE(compact_storage.write(0, 1)) << i;
    }
    ASSERT_FALSE(std::equal(second_sector_header.begin(), second_sector_header.end(), sectors[1].begin()));
    image.fill(0x42);
    ASSERT_TRUE(compact_storage.re_initialise());
    std::fill(image.begin(), image.begin() + AP_FlashStorage::storage_size, 0);
    ASSERT_TRUE(compact_storage.init());
    EXPECT_TRUE(std::all_of(image.begin(), image.begin() + AP_FlashStorage::storage_size,
    [](uint8_t value) {
        return value == 0x42;
    }));
    compact_storage.~AP_FlashStorage();
}
#endif

TEST_F(FlashStorageRecovery, FailedErasePreservesRecoveryImage)
{
    image[0] = 0x42;
    const auto expected = image;
    fail_erase = true;
    EXPECT_FALSE(storage.re_initialise());
    EXPECT_EQ(image, expected);
    EXPECT_EQ(erase_count, 1U);
}

TEST_F(FlashStorageRecovery, FailedWritePreservesRecoveryImage)
{
    image[0] = 0x42;
    const auto expected = image;
    fail_write = true;
    EXPECT_FALSE(storage.re_initialise());
    EXPECT_EQ(image, expected);
}

TEST_F(FlashStorageRecovery, DisallowedEraseLeavesFlashUntouched)
{
    allow_erase = false;
    EXPECT_FALSE(storage.re_initialise());
    EXPECT_EQ(erase_count, 0U);
}

TEST_F(FlashStorageRecovery, FailedHeaderReadDoesNotEraseStorage)
{
    fail_read = true;
    EXPECT_FALSE(storage.init());
    EXPECT_EQ(erase_count, 0U);
}

#if AP_FLASHSTORAGE_TYPE == AP_FLASHSTORAGE_TYPE_H7
TEST_F(FlashStorageRecovery, OversizedSnapshotDoesNotEraseStorage)
{
    FlashStorageRecovery *fixture = this;
    AP_FlashStorage compact_storage {
        image.data(), 16U * 1024U,
             FUNCTOR_BIND(fixture, &FlashStorageRecovery::write, bool, uint8_t, uint32_t, const uint8_t *, uint16_t),
             FUNCTOR_BIND(fixture, &FlashStorageRecovery::read, bool, uint8_t, uint32_t, uint8_t *, uint16_t),
             FUNCTOR_BIND(fixture, &FlashStorageRecovery::erase, bool, uint8_t),
             FUNCTOR_BIND(fixture, &FlashStorageRecovery::erase_ok, bool)};
    image.fill(0x42);
    EXPECT_FALSE(compact_storage.re_initialise());
    EXPECT_EQ(erase_count, 0U);
}
#endif

AP_GTEST_MAIN()
