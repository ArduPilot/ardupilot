#define AP_PARAM_VEHICLE_NAME testvehicle

#include <AP_gtest.h>
#include <AP_Math/AP_Math.h>
#include <AP_Param/AP_Param.h>
#include <AP_Vehicle/AP_Vehicle.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

class Parameters {
public:
    enum {
        k_param_dummy,
    };
    AP_Int8 dummy;
};

class TestVehicle : public AP_Vehicle {
public:
    TestVehicle()
    {
        unused_log_bitmask.set(-1);
    }

    void load_parameters() override {}
    void get_scheduler_tasks(const AP_Scheduler::Task *&tasks,
                             uint8_t &count,
                             uint32_t &log_bit) override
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

const AP_Param::Info TestVehicle::var_info[] {
    GSCALAR(dummy, "DUMMY", 0),
    AP_VAREND
};

#if AP_PARAM_DYNAMIC_ENABLED

TEST(DynamicParamName, ValidAsciiAndMaxLength)
{
    AP_Param::erase_all();
    AP_Param::load_all();

    ASSERT_TRUE(AP_Param::add_table(190, "ZAT_", 4));
    EXPECT_TRUE(AP_Param::add_param(190, 1, "OK", 111.0f));
    EXPECT_TRUE(AP_Param::add_param(190, 2, "EDGE12345678", 112.0f));

    enum ap_var_type ptype = AP_PARAM_NONE;
    AP_Param *p_ok = AP_Param::find("ZAT_OK", &ptype);
    ASSERT_NE(p_ok, nullptr);
    EXPECT_EQ(ptype, AP_PARAM_FLOAT);
    EXPECT_FLOAT_EQ(static_cast<AP_Float *>(p_ok)->get(), 111.0f);

    AP_Param *p_edge = AP_Param::find("ZAT_EDGE12345678", &ptype);
    ASSERT_NE(p_edge, nullptr);
    EXPECT_EQ(ptype, AP_PARAM_FLOAT);
    EXPECT_FLOAT_EQ(static_cast<AP_Float *>(p_edge)->get(), 112.0f);

    // 17 bytes total exceeds AP_MAX_NAME_SIZE
    EXPECT_FALSE(AP_Param::add_param(190, 3, "EDGE123456789", 113.0f));
}

TEST(DynamicParamName, RejectsNonAsciiAndControlCharacters)
{
    // Rejected prefixes must not claim the dynamic table key
    EXPECT_FALSE(AP_Param::add_table(191, nullptr, 4));
    EXPECT_FALSE(AP_Param::add_table(191, "ZP\xc3\xa9_", 4));
    EXPECT_FALSE(AP_Param::add_table(191, "ZP\x80_", 4));
    EXPECT_FALSE(AP_Param::add_table(191, "ZP\xff_", 4));
    EXPECT_FALSE(AP_Param::add_table(191, "ZP\n_", 4));
    EXPECT_FALSE(AP_Param::add_table(191, "ZP\x7f_", 4));
    EXPECT_FALSE(AP_Param::add_table(191, "12345678901234567", 4));
    EXPECT_FALSE(AP_Param::add_param(191, 1, "OK", 1.0f));

    // Key 191 remains usable for a valid ASCII prefix
    ASSERT_TRUE(AP_Param::add_table(191, "ZP_", 6));
    EXPECT_FALSE(AP_Param::add_param(191, 1, nullptr, 1.0f));
    EXPECT_FALSE(AP_Param::add_param(191, 1, "\xc3\xa9", 221.0f));
    EXPECT_FALSE(AP_Param::add_param(191, 2, "BAD\x80", 222.0f));
    EXPECT_FALSE(AP_Param::add_param(191, 3, "BAD\xff", 223.0f));
    EXPECT_FALSE(AP_Param::add_param(191, 4, "BAD\t", 224.0f));
    EXPECT_FALSE(AP_Param::add_param(191, 5, "BAD\x7f", 225.0f));

    enum ap_var_type ptype = AP_PARAM_NONE;
    EXPECT_EQ(AP_Param::find("ZP_\xc3\xa9", &ptype), nullptr);
    EXPECT_EQ(AP_Param::find("ZP_BAD\x80", &ptype), nullptr);

    // Valid suffix on the same slot still works
    EXPECT_TRUE(AP_Param::add_param(191, 6, "GOOD", 42.0f));
    EXPECT_NE(AP_Param::find("ZP_GOOD", &ptype), nullptr);
}

TEST(DynamicParamName, RejectsEmptyFullName)
{
    ASSERT_TRUE(AP_Param::add_table(192, "", 2));
    EXPECT_FALSE(AP_Param::add_param(192, 1, "", 1.0f));
    EXPECT_TRUE(AP_Param::add_param(192, 2, "FULL_NAME_OK", 2.0f));

    enum ap_var_type ptype = AP_PARAM_NONE;
    EXPECT_NE(AP_Param::find("FULL_NAME_OK", &ptype), nullptr);
}

#endif // AP_PARAM_DYNAMIC_ENABLED

AP_GTEST_MAIN()
