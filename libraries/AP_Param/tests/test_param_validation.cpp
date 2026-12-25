#define AP_PARAM_VEHICLE_NAME testvehicle

#include <AP_gtest.h>
#include <AP_InternalError/AP_InternalError.h>
#include <AP_Param/AP_Param.h>
#include <AP_Vehicle/AP_Vehicle.h>

#include <string.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

namespace
{

class Parameters
{
public:
    enum {
        k_param_first = 1,
        k_param_second = 2,
        k_param_third = 3,
    };

    AP_Int32 first;
    AP_Int32 second;
    AP_Int32 third;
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
    GSCALAR(first,  "FIRST",  0),
    GSCALAR(second, "SECOND", 0),
    GSCALAR(third,  "THIRD",  0),
    AP_VAREND
};

class MemoryStorage : public AP_HAL::Storage
{
public:
    void init() override {}

    void read_block(void *dst, uint16_t src, size_t size) override
    {
        ASSERT_LE(size_t(src) + size, sizeof(bytes));
        memcpy(dst, &bytes[src], size);
    }

    void write_block(uint16_t dst, const void *src, size_t size) override
    {
        ASSERT_LE(size_t(dst) + size, sizeof(bytes));
        memcpy(&bytes[dst], src, size);
    }

    void clear(uint8_t fill = 0)
    {
        memset(bytes, fill, sizeof(bytes));
    }

private:
    static constexpr size_t kStorageSize = HAL_STORAGE_SIZE > 32768 ? HAL_STORAGE_SIZE : 32768;
    uint8_t bytes[kStorageSize] {};
};

} // namespace

class ParamValidation : public ::testing::Test
{
protected:
    void SetUp() override
    {
        old_storage = hal.storage;
        AP_HAL::get_HAL_mutable().storage = &storage;
        storage.clear(0);
        AP_Param::erase_all();
        ASSERT_TRUE(AP_Param::setup());
        reset_ram_values();
    }

    void TearDown() override
    {
        AP_HAL::get_HAL_mutable().storage = old_storage;
    }

    static void reset_ram_values()
    {
        testvehicle.g.first.set(0);
        testvehicle.g.second.set(0);
        testvehicle.g.third.set(0);
    }

    static void save_pair(int32_t v1 = 12345, int32_t v2 = -67890)
    {
        testvehicle.g.first.set(v1);
        testvehicle.g.first.save_sync(true, false);
        testvehicle.g.second.set(v2);
        testvehicle.g.second.save_sync(true, false);
    }

    static StorageAccess &primary()
    {
        return AP_Param::_storage;
    }

#if AP_PARAM_STORAGE_BAK_ENABLED
    static StorageAccess &backup()
    {
        return AP_Param::_storage_bak;
    }

    static bool validate(const StorageAccess &s, bool require_records = false)
    {
        return AP_Param::validate_storage(s, require_records);
    }
#endif

    static uint16_t eeprom_header_size()
    {
        return sizeof(AP_Param::EEPROM_header);
    }

    static uint16_t param_header_size()
    {
        return sizeof(AP_Param::Param_header);
    }

    static uint16_t sentinel_ofs()
    {
        return AP_Param::sentinel_offset;
    }

    static uint16_t sentinel_key()
    {
        return AP_Param::_sentinel_key;
    }

    static uint8_t sentinel_type()
    {
        return AP_Param::_sentinel_type;
    }

    static uint8_t sentinel_group()
    {
        return AP_Param::_sentinel_group;
    }

    static void write_param_header(StorageAccess &s, uint16_t ofs, uint8_t type, uint16_t key, uint32_t group_element)
    {
        AP_Param::Param_header phdr {};
        phdr.type = type;
        AP_Param::set_key(phdr, key);
        phdr.group_element = group_element;
        ASSERT_TRUE(s.write_block(ofs, &phdr, sizeof(phdr)));
    }

    static void write_raw_u32(StorageAccess &s, uint16_t ofs, uint32_t value)
    {
        ASSERT_TRUE(s.write_block(ofs, &value, sizeof(value)));
    }

    static uint32_t read_raw_u32(const StorageAccess &s, uint16_t ofs)
    {
        uint32_t value = 0;
        EXPECT_TRUE(s.read_block(&value, ofs, sizeof(value)));
        return value;
    }

    // Write a new record header over the current sentinel followed by fill
    // bytes where the new sentinel would live, simulating lowest-address-first
    // storage flush interrupted after committing the header line.
    static void simulate_header_without_sentinel(StorageAccess &s, uint16_t ofs, uint32_t tail_fill)
    {
        write_param_header(s, ofs, AP_PARAM_INT32, Parameters::k_param_third, 0);
        write_raw_u32(s, ofs + param_header_size(), tail_fill);
        write_raw_u32(s, ofs + param_header_size() + sizeof(int32_t), tail_fill);
    }

    AP_HAL::Storage *old_storage = nullptr;
    MemoryStorage storage;
};

TEST_F(ParamValidation, BadHeaderErasesWhenNoValidBackup)
{
    save_pair();

    write_raw_u32(primary(), 0, 0);
#if AP_PARAM_STORAGE_BAK_ENABLED
    write_raw_u32(backup(), 0, 0);
#endif

    EXPECT_TRUE(AP_Param::setup());

    reset_ram_values();
    EXPECT_FALSE(testvehicle.g.first.load());
    EXPECT_FALSE(testvehicle.g.second.load());
#if AP_PARAM_STORAGE_BAK_ENABLED
    EXPECT_TRUE(validate(primary()));
    EXPECT_TRUE(validate(backup()));
#endif
}

TEST_F(ParamValidation, InterruptedSaveHeaderWithoutSentinelPreservesParams)
{
    // Simulate a power cut after flushing the new header before the new
    // sentinel (both zero-filled and 0xFF-erased tails).
    for (const uint32_t fill : {0x00000000U, 0xFFFFFFFFU}) {
        AP_Param::erase_all();
        ASSERT_TRUE(AP_Param::setup());
        save_pair();
        const uint16_t ofs = sentinel_ofs();

        simulate_header_without_sentinel(primary(), ofs, fill);
#if AP_PARAM_STORAGE_BAK_ENABLED
        // Also leave backup without an exact sentinel so setup() has no
        // complete backup to restore.
        simulate_header_without_sentinel(backup(), ofs, fill);
        EXPECT_FALSE(validate(primary()));
        EXPECT_FALSE(validate(backup()));
#endif

#if AP_INTERNALERROR_ENABLED
        const uint32_t err_before = AP::internalerror().count();
#endif
        // Verify repeated boots neither erase readable records nor loop
        // params_restored.
        EXPECT_TRUE(AP_Param::setup());
        EXPECT_TRUE(AP_Param::load_all());
        EXPECT_TRUE(AP_Param::setup());
        EXPECT_TRUE(AP_Param::load_all());
#if AP_INTERNALERROR_ENABLED
        EXPECT_EQ(AP::internalerror().count(), err_before);
#endif

        reset_ram_values();
        EXPECT_TRUE(testvehicle.g.first.load());
        EXPECT_TRUE(testvehicle.g.second.load());
        EXPECT_EQ(testvehicle.g.first.get(), 12345);
        EXPECT_EQ(testvehicle.g.second.get(), -67890);
    }
}

TEST_F(ParamValidation, PartialWriteOldSentinelIntactPreservesParams)
{
    save_pair();
    const uint16_t ofs = sentinel_ofs();

    // Simulate power loss after writing value + new sentinel, before
    // overwriting the old sentinel with the new header.
    const uint32_t dummy_value = 0x04030201U;
    write_raw_u32(primary(), ofs + param_header_size(), dummy_value);
    write_param_header(primary(), ofs + param_header_size() + sizeof(dummy_value),
                       sentinel_type(), sentinel_key(), sentinel_group());

#if AP_INTERNALERROR_ENABLED
    const uint32_t err_before = AP::internalerror().count();
#endif
#if AP_PARAM_STORAGE_BAK_ENABLED
    EXPECT_TRUE(validate(primary()));
#endif
    EXPECT_TRUE(AP_Param::setup());
    EXPECT_TRUE(AP_Param::load_all());
#if AP_INTERNALERROR_ENABLED
    EXPECT_EQ(AP::internalerror().count(), err_before);
#endif

    reset_ram_values();
    EXPECT_TRUE(testvehicle.g.first.load());
    EXPECT_TRUE(testvehicle.g.second.load());
    EXPECT_EQ(testvehicle.g.first.get(), 12345);
    EXPECT_EQ(testvehicle.g.second.get(), -67890);
}

#if AP_PARAM_STORAGE_BAK_ENABLED

TEST_F(ParamValidation, CorruptFirstRecordRecoversSavedParamsFromBackup)
{
    ASSERT_GT(backup().size(), 0U);
    save_pair();
    ASSERT_TRUE(validate(primary()));
    ASSERT_TRUE(validate(backup()));

    // Keep EEPROM_header intact, zero out the first parameter record header
    // (STRG14.bak failure mode).
    write_raw_u32(primary(), eeprom_header_size(), 0);
    EXPECT_FALSE(validate(primary()));
    EXPECT_TRUE(validate(backup()));

#if AP_INTERNALERROR_ENABLED
    const uint32_t err_before = AP::internalerror().count();
#endif
    EXPECT_TRUE(AP_Param::setup());
    EXPECT_TRUE(validate(primary()));

    reset_ram_values();
    EXPECT_TRUE(AP_Param::load_all());
#if AP_INTERNALERROR_ENABLED
    EXPECT_EQ(AP::internalerror().count(), err_before + 1);
    EXPECT_NE(AP::internalerror().errors() & uint32_t(AP_InternalError::error_t::params_restored), 0U);
#endif
    EXPECT_EQ(testvehicle.g.first.get(), 12345);
    EXPECT_EQ(testvehicle.g.second.get(), -67890);

    // Subsequent boot must see valid primary storage and not raise another
    // params_restored error.
#if AP_INTERNALERROR_ENABLED
    const uint32_t err_after_recover = AP::internalerror().count();
#endif
    EXPECT_TRUE(AP_Param::setup());
    EXPECT_TRUE(AP_Param::load_all());
#if AP_INTERNALERROR_ENABLED
    EXPECT_EQ(AP::internalerror().count(), err_after_recover);
#endif
}

TEST_F(ParamValidation, ReservedKey0x1FFRecoversFromBackup)
{
    save_pair();

    // Corrupt the second record's key to the reserved sentinel key 0x1FF while
    // keeping a valid parameter type; scan()/load_all() stop here, so
    // validate_storage() must reject it and recover from backup.
    const uint16_t second_ofs = eeprom_header_size() + param_header_size() + sizeof(int32_t);
    write_param_header(primary(), second_ofs, AP_PARAM_INT32, sentinel_key(), 0);
    EXPECT_FALSE(validate(primary()));
    EXPECT_TRUE(validate(backup()));

#if AP_INTERNALERROR_ENABLED
    const uint32_t err_before = AP::internalerror().count();
#endif
    EXPECT_TRUE(AP_Param::setup());
    EXPECT_TRUE(validate(primary()));

    reset_ram_values();
    EXPECT_TRUE(AP_Param::load_all());
#if AP_INTERNALERROR_ENABLED
    EXPECT_EQ(AP::internalerror().count(), err_before + 1);
#endif
    EXPECT_EQ(testvehicle.g.first.get(), 12345);
    EXPECT_EQ(testvehicle.g.second.get(), -67890);

    // Also verify a partial sentinel (sentinel type with non-sentinel key/group)
    // is rejected and recovered from backup.
    write_param_header(primary(), second_ofs, sentinel_type(), Parameters::k_param_second, 0);
    EXPECT_FALSE(validate(primary()));
    EXPECT_TRUE(AP_Param::setup());
    EXPECT_TRUE(validate(primary()));
}

TEST_F(ParamValidation, InvalidAndOutOfRangeTypeRecoversFromBackup)
{
    // Test non-storable enum values (AP_PARAM_NONE, AP_PARAM_GROUP) and raw
    // 5-bit values outside enum ap_var_type (7, 8, 30) to verify range checks
    // run before casting to ap_var_type.
    for (const uint8_t bad_type : {uint8_t(AP_PARAM_NONE), uint8_t(AP_PARAM_GROUP),
                                   uint8_t(7), uint8_t(8), uint8_t(30)}) {
        AP_Param::erase_all();
        ASSERT_TRUE(AP_Param::setup());
        save_pair();

        write_param_header(primary(), eeprom_header_size(), bad_type, Parameters::k_param_first, 0);
        EXPECT_FALSE(validate(primary()));

        EXPECT_TRUE(AP_Param::setup());
        EXPECT_TRUE(validate(primary()));

        reset_ram_values();
        EXPECT_TRUE(testvehicle.g.first.load());
        EXPECT_EQ(testvehicle.g.first.get(), 12345);
    }
}

TEST_F(ParamValidation, InterruptedSavePrimaryOnlyRecoversCleanBackup)
{
    save_pair();
    const uint16_t ofs = sentinel_ofs();

    // Primary flushes before backup (lower addresses); power loss after
    // primary's header line flushes leaves backup cleanly terminated.
    simulate_header_without_sentinel(primary(), ofs, 0);
    EXPECT_FALSE(validate(primary()));
    EXPECT_TRUE(validate(backup()));

#if AP_INTERNALERROR_ENABLED
    const uint32_t err_before = AP::internalerror().count();
#endif
    EXPECT_TRUE(AP_Param::setup());
    EXPECT_TRUE(validate(primary()));

    reset_ram_values();
    EXPECT_TRUE(AP_Param::load_all());
#if AP_INTERNALERROR_ENABLED
    EXPECT_EQ(AP::internalerror().count(), err_before + 1);
#endif
    EXPECT_FALSE(testvehicle.g.third.load());
    EXPECT_EQ(testvehicle.g.first.get(), 12345);
    EXPECT_EQ(testvehicle.g.second.get(), -67890);
}

TEST_F(ParamValidation, DamagedBackupDoesNotOverwriteReadablePrimary)
{
    save_pair();
    const uint16_t ofs = sentinel_ofs();

    // Primary has an interrupted save (first and second are still readable),
    // while backup has a valid EEPROM header but a zeroed first record.
    simulate_header_without_sentinel(primary(), ofs, 0);
    write_raw_u32(backup(), eeprom_header_size(), 0);
    EXPECT_FALSE(validate(primary()));
    EXPECT_FALSE(validate(backup()));

#if AP_INTERNALERROR_ENABLED
    const uint32_t err_before = AP::internalerror().count();
#endif
    EXPECT_TRUE(AP_Param::setup());
    EXPECT_TRUE(AP_Param::load_all());
#if AP_INTERNALERROR_ENABLED
    EXPECT_EQ(AP::internalerror().count(), err_before);
#endif

    reset_ram_values();
    EXPECT_TRUE(testvehicle.g.first.load());
    EXPECT_TRUE(testvehicle.g.second.load());
    EXPECT_EQ(testvehicle.g.first.get(), 12345);
    EXPECT_EQ(testvehicle.g.second.get(), -67890);
}

TEST_F(ParamValidation, BadPrimaryHeaderRestoresIncompleteBackupOnceWithoutLoop)
{
    save_pair();
    const uint16_t ofs = sentinel_ofs();

    // Leave backup without a sentinel (e.g. nearly-full Copter backup or
    // earlier interrupted save), and corrupt primary's EEPROM header.
    simulate_header_without_sentinel(backup(), ofs, 0);
    write_raw_u32(primary(), 0, 0);
    EXPECT_FALSE(validate(backup()));

    // First boot restores backup despite missing sentinel because primary's
    // header itself is unreadable.
#if AP_INTERNALERROR_ENABLED
    const uint32_t err_before = AP::internalerror().count();
#endif
    EXPECT_TRUE(AP_Param::setup());
    EXPECT_TRUE(AP_Param::load_all());
#if AP_INTERNALERROR_ENABLED
    EXPECT_EQ(AP::internalerror().count(), err_before + 1);
#endif

    reset_ram_values();
    EXPECT_TRUE(testvehicle.g.first.load());
    EXPECT_TRUE(testvehicle.g.second.load());
    EXPECT_EQ(testvehicle.g.first.get(), 12345);
    EXPECT_EQ(testvehicle.g.second.get(), -67890);

    // Second boot must not keep restoring or raising params_restored on every
    // boot, and must keep all readable parameters.
#if AP_INTERNALERROR_ENABLED
    const uint32_t err_after_boot1 = AP::internalerror().count();
#endif
    EXPECT_TRUE(AP_Param::setup());
    EXPECT_TRUE(AP_Param::load_all());
#if AP_INTERNALERROR_ENABLED
    EXPECT_EQ(AP::internalerror().count(), err_after_boot1);
#endif

    reset_ram_values();
    EXPECT_TRUE(testvehicle.g.first.load());
    EXPECT_TRUE(testvehicle.g.second.load());
    EXPECT_EQ(testvehicle.g.first.get(), 12345);
    EXPECT_EQ(testvehicle.g.second.get(), -67890);
}

TEST_F(ParamValidation, InvalidPrimaryDoesNotOverwriteIncompleteBackup)
{
    save_pair();
    const uint16_t ofs = sentinel_ofs();

    // Primary first record is zeroed; backup lacks an exact sentinel but still
    // holds valid records at the front.
    const uint32_t bak_first_hdr = read_raw_u32(backup(), eeprom_header_size());
    ASSERT_NE(bak_first_hdr, 0U);
    write_raw_u32(primary(), eeprom_header_size(), 0);
    simulate_header_without_sentinel(backup(), ofs, 0);

    EXPECT_TRUE(AP_Param::setup());
    EXPECT_EQ(read_raw_u32(backup(), eeprom_header_size()), bak_first_hdr);
}

TEST_F(ParamValidation, EraseAllClearsPendingParamsRestoredOnVehicleChange)
{
    save_pair();

    // Simulate a layout mismatch between vehicles (e.g. Copter <-> Plane):
    // primary fails validation, backup passes and is restored in setup().
    write_raw_u32(primary(), eeprom_header_size(), 0);
    EXPECT_FALSE(validate(primary()));
    EXPECT_TRUE(validate(backup(), true));

#if AP_INTERNALERROR_ENABLED
    const uint32_t err_before = AP::internalerror().count();
#endif
    EXPECT_TRUE(AP_Param::setup());

    // Vehicle load_parameters() detects FORMAT_VERSION mismatch and calls
    // erase_all() before load_all(); params_restored must not be raised.
    AP_Param::erase_all();
    EXPECT_TRUE(AP_Param::load_all());
#if AP_INTERNALERROR_ENABLED
    EXPECT_EQ(AP::internalerror().count(), err_before);
#endif
}

TEST_F(ParamValidation, EmptyBackupDoesNotOverwriteReadablePrimary)
{
    save_pair();
    const uint16_t ofs = sentinel_ofs();

    // Primary has an interrupted save (first and second are still readable),
    // while backup has a valid header and an immediate sentinel (no records).
    simulate_header_without_sentinel(primary(), ofs, 0);
    write_param_header(backup(), eeprom_header_size(),
                       sentinel_type(), sentinel_key(), sentinel_group());
    EXPECT_TRUE(validate(backup(), false));
    EXPECT_FALSE(validate(backup(), true));

#if AP_INTERNALERROR_ENABLED
    const uint32_t err_before = AP::internalerror().count();
#endif
    EXPECT_TRUE(AP_Param::setup());
    EXPECT_TRUE(AP_Param::load_all());
#if AP_INTERNALERROR_ENABLED
    EXPECT_EQ(AP::internalerror().count(), err_before);
#endif

    reset_ram_values();
    EXPECT_TRUE(testvehicle.g.first.load());
    EXPECT_TRUE(testvehicle.g.second.load());
    EXPECT_EQ(testvehicle.g.first.get(), 12345);
    EXPECT_EQ(testvehicle.g.second.get(), -67890);
}

#endif // AP_PARAM_STORAGE_BAK_ENABLED

AP_GTEST_MAIN()
