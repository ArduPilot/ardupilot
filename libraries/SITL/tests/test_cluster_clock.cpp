/*
  test that the members of a SITL cluster keep their clocks in step

  Each member is a separate process, as the clock relies on the kernel
  releasing the file locks of a process which ends.
 */
#include <AP_gtest.h>

#include <AP_Math/AP_Math.h>
#include <SITL/SIM_ClusterClock.h>

const AP_HAL::HAL& hal = AP_HAL::get_HAL();

#if AP_SIM_CLUSTERCLOCK_ENABLED

#include <atomic>
#include <errno.h>
#include <fcntl.h>
#include <signal.h>
#include <stdio.h>
#include <sys/mman.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

static constexpr uint8_t NUM_MEMBERS = 3;
static constexpr int64_t FRAME_US = 1000;
// a member may be 20ms ahead, plus the frame it is working on
static constexpr int64_t MAX_AHEAD_US = 20000 + FRAME_US;

class ClusterClockTest : public ::testing::Test {
protected:
    void SetUp() override
    {
        elapsed = (std::atomic<int64_t> *)mmap(nullptr, NUM_MEMBERS * sizeof(elapsed[0]), PROT_READ | PROT_WRITE,
                                               MAP_SHARED | MAP_ANONYMOUS, -1, 0);
        ASSERT_NE(elapsed, MAP_FAILED);
        frozen = (std::atomic<bool> *)mmap(nullptr, NUM_MEMBERS * sizeof(frozen[0]), PROT_READ | PROT_WRITE,
                                           MAP_SHARED | MAP_ANONYMOUS, -1, 0);
        ASSERT_NE(frozen, MAP_FAILED);
        // do not disturb a cluster which is in use
        cluster_id = getpid();
        int fd;
        do {
            cluster_id++;
            snprintf(path, sizeof(path), "/tmp/ardupilot-sitl-cluster-v1-%u-%u", unsigned(getuid()), unsigned(cluster_id));
            fd = open(path, O_RDWR | O_CREAT | O_EXCL, 0600);
        } while (fd == -1 && errno == EEXIST);
        ASSERT_NE(fd, -1);
        close(fd);
    }

    void TearDown() override
    {
        for (uint8_t i = 0; i < NUM_MEMBERS; i++) {
            stop_member(i);
        }
        unlink(path);
        munmap(elapsed, NUM_MEMBERS * sizeof(elapsed[0]));
        munmap(frozen, NUM_MEMBERS * sizeof(frozen[0]));
    }

    // run a member which sleeps for frame_sleep_us in each frame, and whose
    // clock starts again from zero after restart_after_us
    void start_member(uint8_t index, uint64_t start_us, uint32_t frame_sleep_us, int64_t restart_after_us = -1)
    {
        elapsed[index] = 0;
        const pid_t parent = getpid();
        const pid_t pid = fork();
        ASSERT_NE(pid, -1);
        if (pid != 0) {
            pids[index] = pid;
            return;
        }
        static SITL::ClusterClock clock;
        if (!clock.init(cluster_id)) {
            _exit(1);
        }
        while (getppid() == parent) {
            if (frozen[index]) {
                // a simulator which sends no data; the time does not change
                clock.sync(start_us + elapsed[index]);
                usleep(1000);
                continue;
            }
            clock.sync(start_us + elapsed[index] + FRAME_US);
            elapsed[index] += FRAME_US;
            if (elapsed[index] == restart_after_us) {
                start_us = -restart_after_us;
            }
            if (frame_sleep_us != 0) {
                usleep(frame_sleep_us);
            }
        }
        _exit(0);
    }

    // kill() signals many processes if given a pid which is not positive
    void signal_member(uint8_t index, int sig)
    {
        ASSERT_GT(pids[index], 0);
        kill(pids[index], sig);
    }

    void stop_member(uint8_t index)
    {
        if (pids[index] > 0) {
            signal_member(index, SIGKILL);
            waitpid(pids[index], nullptr, 0);
            pids[index] = 0;
        }
    }

    static double now_s()
    {
        struct timespec ts;
        clock_gettime(CLOCK_MONOTONIC, &ts);
        return ts.tv_sec + ts.tv_nsec * 1e-9;
    }

    // wall-clock time a member takes to advance, or -1 if it does not
    double time_to_advance(uint8_t index, int64_t advance_us)
    {
        const double start = now_s();
        const int64_t target = elapsed[index] + advance_us;
        while (elapsed[index] < target) {
            if (now_s() - start > 20) {
                return -1;
            }
            usleep(100);
        }
        return now_s() - start;
    }

    // let each member in turn get as far ahead as it can, and check how far that is.
    // Only the change is known, as a member joins at the time of the others
    void check_in_step()
    {
        signal_member(0, SIGSTOP);
        usleep(300000);
        const int64_t furthest_behind = elapsed[0] - elapsed[1];
        signal_member(0, SIGCONT);

        const double start = now_s();
        const int64_t target = elapsed[1] + 500000;
        int64_t furthest_ahead = furthest_behind;
        while (elapsed[1] < target && now_s() - start < 20) {
            // read first, so that member 1 moving on does not add to the lead
            const int64_t fast = elapsed[0];
            furthest_ahead = MAX(furthest_ahead, fast - elapsed[1]);
        }
        EXPECT_GE(elapsed[1], target);
        EXPECT_LE(furthest_ahead - furthest_behind, 2 * MAX_AHEAD_US);
        // and they did not simply run in lockstep, which would prove nothing
        EXPECT_GT(furthest_ahead - furthest_behind, MAX_AHEAD_US);
    }

    std::atomic<int64_t> *elapsed;  // simulated time each member has run for
    std::atomic<bool> *frozen;      // set to stop the clock of a member which keeps running
    pid_t pids[NUM_MEMBERS] {};
    uint16_t cluster_id;
    char path[80];
};

TEST_F(ClusterClockTest, FastMemberWaitsForSlowMember)
{
    // the clocks themselves need not agree
    start_member(0, 0, 0);
    start_member(1, 500000000, 500);
    ASSERT_GE(time_to_advance(1, 50000), 0);
    check_in_step();
}

TEST_F(ClusterClockTest, KilledMemberIsDropped)
{
    start_member(0, 0, 0);
    start_member(1, 0, 500);
    ASSERT_GE(time_to_advance(1, 50000), 0);
    stop_member(1);
    const double taken_s = time_to_advance(0, 10 * MAX_AHEAD_US);
    EXPECT_GE(taken_s, 0);
    // sooner than a member which is only stopped
    EXPECT_LT(taken_s, 0.8);
}

TEST_F(ClusterClockTest, StoppedMemberIsDroppedAndRejoins)
{
    start_member(0, 0, 0);
    start_member(1, 0, 500);
    ASSERT_GE(time_to_advance(1, 50000), 0);

    signal_member(1, SIGSTOP);
    usleep(200000);
    const int64_t waiting_at = elapsed[0];
    usleep(200000);
    EXPECT_EQ(elapsed[0], waiting_at);
    EXPECT_GE(time_to_advance(0, 10 * MAX_AHEAD_US), 0);

    signal_member(1, SIGCONT);
    ASSERT_GE(time_to_advance(1, 50000), 0);
    check_in_step();
}

TEST_F(ClusterClockTest, SeveralStoppedMembersAreDroppedTogether)
{
    start_member(0, 0, 0);
    start_member(1, 0, 500);
    start_member(2, 0, 500);
    ASSERT_GE(time_to_advance(1, 50000), 0);
    ASSERT_GE(time_to_advance(2, 50000), 0);

    signal_member(1, SIGSTOP);
    signal_member(2, SIGSTOP);
    const double taken_s = time_to_advance(0, 10 * MAX_AHEAD_US);
    EXPECT_GE(taken_s, 0);
    // the SITL watchdog allows 2 seconds
    EXPECT_LT(taken_s, 1.8);
}

TEST_F(ClusterClockTest, FrozenClockIsDroppedAndRejoins)
{
    start_member(0, 0, 0);
    start_member(1, 0, 500);
    ASSERT_GE(time_to_advance(1, 50000), 0);

    frozen[1] = true;
    const double taken_s = time_to_advance(0, 10 * MAX_AHEAD_US);
    EXPECT_GE(taken_s, 0);
    // the SITL watchdog allows 2 seconds
    EXPECT_LT(taken_s, 1.8);

    frozen[1] = false;
    ASSERT_GE(time_to_advance(1, 50000), 0);
    check_in_step();
}

TEST_F(ClusterClockTest, PausedClusterStaysTogether)
{
    start_member(0, 0, 0);
    start_member(1, 0, 500);
    ASSERT_GE(time_to_advance(1, 50000), 0);

    signal_member(0, SIGSTOP);
    signal_member(1, SIGSTOP);
    usleep(1500000);
    const int64_t paused_at = elapsed[0];

    // the first to continue still waits for the other
    signal_member(0, SIGCONT);
    usleep(200000);
    EXPECT_LE(elapsed[0] - paused_at, MAX_AHEAD_US);

    signal_member(1, SIGCONT);
    ASSERT_GE(time_to_advance(1, 50000), 0);
    check_in_step();
}

TEST_F(ClusterClockTest, ClockGoingBackwardsRejoins)
{
    start_member(0, 0, 0);
    start_member(1, 500000000, 500, 100000);
    ASSERT_GE(time_to_advance(1, 200000), 0);
    check_in_step();
}

TEST_F(ClusterClockTest, NothingLeftOverFromKilledCluster)
{
    start_member(0, 0, 500);
    start_member(1, 0, 500);
    ASSERT_GE(time_to_advance(0, 50000), 0);
    ASSERT_GE(time_to_advance(1, 50000), 0);
    stop_member(0);
    stop_member(1);

    start_member(0, 0, 0);
    const double taken_s = time_to_advance(0, 10 * MAX_AHEAD_US);
    EXPECT_GE(taken_s, 0);
    EXPECT_LT(taken_s, 0.8);
}

TEST_F(ClusterClockTest, ExitsIfItCannotJoin)
{
    // hold every lock, so that there is no place left
    const int fd = open(path, O_RDWR);
    ASSERT_NE(fd, -1);
    struct flock lock {};
    lock.l_type = F_WRLCK;
    lock.l_whence = SEEK_SET;
    ASSERT_EQ(fcntl(fd, F_SETLK, &lock), 0);

    start_member(0, 0, 0);
    int status = 0;
    pid_t ended = 0;
    const double start = now_s();
    while (ended == 0 && now_s() - start < 20) {
        ended = waitpid(pids[0], &status, WNOHANG);
        usleep(1000);
    }
    ASSERT_EQ(ended, pids[0]);
    pids[0] = 0;
    close(fd);
    EXPECT_TRUE(WIFEXITED(status));
    EXPECT_EQ(WEXITSTATUS(status), 1);
    EXPECT_EQ(elapsed[0], 0);
}

#endif  // AP_SIM_CLUSTERCLOCK_ENABLED

AP_GTEST_MAIN()
