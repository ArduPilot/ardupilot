#include <AP_gtest.h>
#include <AP_HAL/utility/print_vprintf.h>
#include <stdlib.h>
#include <AP_Common/ExpandingString.h>
#include <AP_HAL/AP_HAL.h>

/**
 * This file test realloc failure on ExpandingString
 */

const AP_HAL::HAL& hal = AP_HAL::get_HAL();

static uint32_t count = 0;

void * WEAK mem_realloc(void *ptr, size_t old_size, size_t new_size)
{
    if (++count >= 3) {
        return nullptr;
    }

    if (new_size == 0) {
        free(ptr);
        return nullptr;
    }

    if (ptr == nullptr) {
        return malloc(new_size);
    }

    void *new_ptr = malloc(new_size);
    if (new_ptr != nullptr) {
        size_t copy_size = new_size > old_size ? old_size : new_size;
        memcpy(new_ptr, ptr, copy_size);
        free(ptr);
    }

    return new_ptr;
}


// Inject formatting failures without depending on the formatter's internal state.
int ap_picolibc_vsnprintf(char *str, size_t size, const char *fmt, va_list args)
{
    if (count < 2) {
        return -1;
    }
    return count == 2 ? int(size * 2) : int(size - 1);
}

TEST(ExpandingString, Tests)
{
    // Test vsnprintf failure.
    ExpandingString *test_string = NEW_NOTHROW ExpandingString();
    test_string->printf("Test\n");
    EXPECT_STREQ("", test_string->get_string());
    EXPECT_STREQ("", test_string->get_writeable_string());
    EXPECT_EQ(0u, test_string->get_length());
    EXPECT_FALSE(test_string->has_failed_allocation());
    delete test_string;
    // test failure on second printf expand()
    test_string = NEW_NOTHROW ExpandingString();
    test_string->printf("Test\n");
    EXPECT_STREQ("", test_string->get_string());
    EXPECT_STREQ("", test_string->get_writeable_string());
    EXPECT_EQ(0u, test_string->get_length());
    EXPECT_TRUE(test_string->has_failed_allocation());
    delete test_string;
    // Test realloc failure
    test_string = NEW_NOTHROW ExpandingString();
    test_string->printf("Test\n");
    EXPECT_STREQ(nullptr, test_string->get_string());
    EXPECT_STREQ(nullptr, test_string->get_writeable_string());
    EXPECT_EQ(0u, test_string->get_length());
    EXPECT_TRUE(test_string->has_failed_allocation());
    // test append failure
    EXPECT_FALSE(test_string->append("Test2\n", 6));
    // test failure on first printf realloc
    test_string->printf("Test\n");
    EXPECT_STREQ(nullptr, test_string->get_string());
    EXPECT_STREQ(nullptr, test_string->get_writeable_string());
    EXPECT_EQ(0u, test_string->get_length());
    EXPECT_TRUE(test_string->has_failed_allocation());
    delete test_string;
    // test failure on append realloc
    test_string = NEW_NOTHROW ExpandingString();
    EXPECT_FALSE(test_string->append("Test2\n", 6));
    EXPECT_TRUE(test_string->has_failed_allocation());
    EXPECT_STREQ(nullptr, test_string->get_string());
    EXPECT_EQ(0u, test_string->get_length());
    delete test_string;
}

TEST(ExpandingString, TestsFailure)
{


}
AP_GTEST_MAIN()
