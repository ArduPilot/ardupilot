/*
  stat() of ROMFS paths: files are regular files with their size, and a
  directory, which ROMFS only holds as the leading part of its files'
  names, is a directory.  Uses the fixtures SITL embeds under
  autotest_fixtures (see Tools/ardupilotwaf/boards.py)
 */

#include <AP_gtest.h>

#include <AP_Filesystem/AP_Filesystem.h>
#include <AP_HAL/AP_HAL.h>

#include <errno.h>
#include <sys/stat.h>

const AP_HAL::HAL& hal = AP_HAL::get_HAL();

#if AP_FILESYSTEM_ROMFS_ENABLED && CONFIG_HAL_BOARD == HAL_BOARD_SITL

static void expect_type(const char *path, mode_t type)
{
    struct stat st;
    ASSERT_EQ(AP::FS().stat(path, &st), 0) << path;
    EXPECT_EQ(st.st_mode & S_IFMT, type) << path;
}

static void expect_missing(const char *path)
{
    struct stat st;
    errno = 0;
    EXPECT_EQ(AP::FS().stat(path, &st), -1) << path;
    EXPECT_EQ(errno, ENOENT) << path;
}

TEST(ROMFSStat, FileIsRegular)
{
    struct stat st;
    ASSERT_EQ(AP::FS().stat("@ROMFS/autotest_fixtures.txt", &st), 0);
    EXPECT_GT(st.st_size, 0);
    expect_type("@ROMFS/autotest_fixtures.txt", S_IFREG);
    expect_type("@ROMFS/autotest_fixtures/nested/sub.txt", S_IFREG);
}

TEST(ROMFSStat, DirectoryIsDirectory)
{
    expect_type("@ROMFS", S_IFDIR);
    expect_type("@ROMFS/autotest_fixtures", S_IFDIR);
    expect_type("@ROMFS/autotest_fixtures/nested", S_IFDIR);
    // sub.txt sorts between the files of nested and those of sub/
    expect_type("@ROMFS/autotest_fixtures/nested/sub", S_IFDIR);
}

TEST(ROMFSStat, PartialNamesAreMissing)
{
    expect_missing("@ROMFS/autotest_fix");
    expect_missing("@ROMFS/autotest_fixtures/nested/su");
    expect_missing("@ROMFS/no_such_file");
}

#endif  // AP_FILESYSTEM_ROMFS_ENABLED && CONFIG_HAL_BOARD == HAL_BOARD_SITL

AP_GTEST_MAIN()
