/*
   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */
#include "SIM_config.h"

#if AP_SIM_CLUSTERCLOCK_ENABLED

#include "SIM_ClusterClock.h"

#include <AP_Math/AP_Math.h>

#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>

using namespace SITL;

static uint64_t wall_time_us()
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec * 1000000ULL + ts.tv_nsec / 1000;
}

bool ClusterClock::init(uint16_t cluster_id)
{
    // the version number must change if the Member layout does
    char path[64];
    snprintf(path, sizeof(path), "/tmp/ardupilot-sitl-cluster-v1-%u-%u", unsigned(getuid()), unsigned(cluster_id));

    // closed on exec, so that a reboot leaves the cluster
    fd = open(path, O_RDWR | O_CREAT | O_CLOEXEC | O_NOFOLLOW, 0600);
    if (fd == -1) {
        ::fprintf(stderr, "cluster: open(%s) failed - %s\n", path, strerror(errno));
        return false;
    }
    const size_t size = sizeof(Member) * MAX_MEMBERS;
    void *mapping = MAP_FAILED;
    if (ftruncate(fd, size) == 0) {
        mapping = mmap(nullptr, size, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    }
    if (mapping == MAP_FAILED) {
        ::fprintf(stderr, "cluster: mapping %s failed - %s\n", path, strerror(errno));
        close(fd);
        fd = -1;
        return false;
    }
    members = (Member *)mapping;
    return true;
}

/*
  Each member holds a lock on the byte of its index. The kernel releases it
  when the process ends for any reason, so nothing is left to clean up.
  Byte MAX_MEMBERS is held while joining.
 */
bool ClusterClock::lock_byte(uint8_t index, short type)
{
    struct flock lock {};
    lock.l_type = type;
    lock.l_whence = SEEK_SET;
    lock.l_start = index;
    lock.l_len = 1;
    int ret;
    do {
        ret = fcntl(fd, F_SETLK, &lock);
    } while (ret == -1 && errno == EINTR);
    return ret == 0;
}

bool ClusterClock::is_alive(uint8_t index)
{
    struct flock lock {};
    lock.l_type = F_WRLCK;
    lock.l_whence = SEEK_SET;
    lock.l_start = index;
    lock.l_len = 1;
    return fcntl(fd, F_GETLK, &lock) == 0 && lock.l_type != F_UNLCK;
}

void ClusterClock::show_sign_of_life()
{
    __atomic_add_fetch(&members[our_index].sign_of_life, 1, __ATOMIC_RELAXED);
}

/*
  start, or start again, at the time of the member which is furthest ahead.
  Our own simulated clock is not changed.
 */
bool ClusterClock::join(uint64_t sim_time_us)
{
    const uint64_t start_us = wall_time_us();
    while (!lock_byte(MAX_MEMBERS, F_WRLCK)) {
        if (wall_time_us() - start_us > JOIN_TIMEOUT_US) {
            return false;
        }
        usleep(100);
    }
    for (uint8_t i=0; i<MAX_MEMBERS && our_index == -1; i++) {
        if (lock_byte(i, F_WRLCK)) {
            our_index = i;
        }
    }
    if (our_index == -1) {
        lock_byte(MAX_MEMBERS, F_UNLCK);
        return false;
    }

    int64_t time_us = 0;
    uint8_t count = 1;
    for (uint8_t i=0; i<MAX_MEMBERS; i++) {
        if (i == our_index ||
            __atomic_load_n(&members[i].state, __ATOMIC_ACQUIRE) != State::RUNNING ||
            !is_alive(i)) {
            continue;
        }
        count++;
        time_us = MAX(time_us, __atomic_load_n(&members[i].time_us, __ATOMIC_ACQUIRE));
    }
    offset_us = time_us - int64_t(sim_time_us);

    show_sign_of_life();
    __atomic_store_n(&members[our_index].time_us, time_us, __ATOMIC_RELEASE);
    __atomic_store_n(&members[our_index].state, State::RUNNING, __ATOMIC_RELEASE);
    lock_byte(MAX_MEMBERS, F_UNLCK);

    ::printf("cluster: joined as member %d of %u\n", int(our_index), unsigned(count));
    return true;
}

// another member which has not ended or stopped, as far as we know
bool ClusterClock::is_running(uint8_t index) const
{
    return index != our_index &&
           __atomic_load_n(&members[index].state, __ATOMIC_ACQUIRE) == State::RUNNING;
}

bool ClusterClock::is_behind(uint8_t index, int64_t time_us) const
{
    return time_us - __atomic_load_n(&members[index].time_us, __ATOMIC_ACQUIRE) > MAX_AHEAD_US;
}

// stop waiting for a member which has ended or is stopped
void ClusterClock::drop_if_gone(uint8_t index, uint64_t silent_us)
{
    if (silent_us < CHECK_ALIVE_US) {
        return;
    }
    Member &member = members[index];
    if (lock_byte(index, F_WRLCK)) {
        // it has ended. Nobody can take its place until we release the lock
        __atomic_store_n(&member.state, State::FREE, __ATOMIC_RELEASE);
        lock_byte(index, F_UNLCK);
        return;
    }
    // a new process may have taken its place since we looked
    if (silent_us > STALLED_US &&
        __atomic_load_n(&member.sign_of_life, __ATOMIC_ACQUIRE) == last_sign[index]) {
        // stopped, for example in a debugger. It joins again when it continues
        ::printf("cluster: going on without member %u\n", unsigned(index));
        uint32_t expected = State::RUNNING;
        __atomic_compare_exchange_n(&member.state, &expected, State::STALLED, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE);
    }
}

/*
  All members are watched on every call, even those which are not behind,
  so that the time taken to drop several stopped ones does not add up.
 */
void ClusterClock::wait_for_others(int64_t time_us)
{
    while (true) {
        const uint64_t now_us = wall_time_us();
        const bool was_stopped = now_us - last_watch_us > WATCH_GAP_US;
        last_watch_us = now_us;
        bool waiting = false;
        for (uint8_t i=0; i<MAX_MEMBERS; i++) {
            if (!is_running(i)) {
                continue;
            }
            waiting |= is_behind(i, time_us);
            const uint32_t sign = __atomic_load_n(&members[i].sign_of_life, __ATOMIC_RELAXED);
            if (sign != last_sign[i] || was_stopped) {
                last_sign[i] = sign;
                last_sign_us[i] = now_us;
                continue;
            }
            drop_if_gone(i, now_us - last_sign_us[i]);
        }
        if (!waiting) {
            return;
        }
        // others must not take us for stalled while we wait
        show_sign_of_life();
        usleep(20);
    }
}

void ClusterClock::sync(uint64_t sim_time_us)
{
    if (members == nullptr) {
        return;
    }
    if (our_index != -1 && sim_time_us == last_sim_time_us) {
        // the simulator has stopped sending data. Show no sign of life, so
        // that the others go on without us until our clock moves again
        return;
    }
    const bool running = our_index != -1 &&
                         __atomic_load_n(&members[our_index].state, __ATOMIC_ACQUIRE) == State::RUNNING;
    // some simulators restart their clock
    const bool went_backwards = sim_time_us < last_sim_time_us;
    last_sim_time_us = sim_time_us;
    if ((!running || went_backwards) && !join(sim_time_us)) {
        // going on would hide that the clocks are not in step
        ::fprintf(stderr, "cluster: could not join\n");
        exit(1);
    }

    const int64_t time_us = int64_t(sim_time_us) + offset_us;
    show_sign_of_life();
    __atomic_store_n(&members[our_index].time_us, time_us, __ATOMIC_RELEASE);

    wait_for_others(time_us);
}

#endif  // AP_SIM_CLUSTERCLOCK_ENABLED
