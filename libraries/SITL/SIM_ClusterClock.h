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
/*
  keep the simulated clocks of several SITL processes on one host in step

  Processes started with the same --cluster ID share a small mapped file.
  Each publishes how much simulated time has passed since it joined, and
  waits while it is more than MAX_AHEAD_US ahead of any other member.

  Based on David Buzz's shared memory work in PR #34019
 */
#pragma once

#include <AP_HAL/AP_HAL_Boards.h>

#ifndef AP_SIM_CLUSTERCLOCK_ENABLED
#if CONFIG_HAL_BOARD == HAL_BOARD_SITL && !defined(__EMSCRIPTEN__)
#define AP_SIM_CLUSTERCLOCK_ENABLED 1
#else
#define AP_SIM_CLUSTERCLOCK_ENABLED 0
#endif
#endif

#if AP_SIM_CLUSTERCLOCK_ENABLED

#include <stdint.h>

namespace SITL {

class ClusterClock {
public:
    // join the cluster with this ID; members start counting on the first sync()
    bool init(uint16_t cluster_id);

    // publish our simulated time and wait for members which are behind
    // ends the process if it cannot join
    void sync(uint64_t sim_time_us);

private:
    static constexpr uint8_t MAX_MEMBERS = 32;
    // simulated time a member may be ahead of the slowest one
    static constexpr int64_t MAX_AHEAD_US = 20000;
    // wall-clock time without a sign of life before checking a member still exists
    static constexpr uint64_t CHECK_ALIVE_US = 10000;
    // wall-clock time without a sign of life before going on without a member.
    // Must be well under the 2 seconds of the SITL watchdog
    static constexpr uint64_t STALLED_US = 1000000;
    // wall-clock time between two looks at the others after which we were
    // probably stopped ourselves, so their silence proves nothing
    static constexpr uint64_t WATCH_GAP_US = 100000;
    // wall-clock time to wait for another process which is joining
    static constexpr uint64_t JOIN_TIMEOUT_US = 500000;

    enum State : uint32_t {
        FREE = 0,  // the value in a newly created file
        RUNNING = 1,
        STALLED = 2,
    };

    // all fields are accessed with atomic operations
    struct alignas(64) Member {
        uint32_t state;
        uint32_t sign_of_life;  // changes while the member's clock runs or waits for others
        int64_t time_us;        // cluster time
    };

    bool join(uint64_t sim_time_us);
    bool lock_byte(uint8_t index, short type);
    bool is_alive(uint8_t index);
    bool is_running(uint8_t index) const;
    bool is_behind(uint8_t index, int64_t time_us) const;
    void drop_if_gone(uint8_t index, uint64_t silent_us);
    void wait_for_others(int64_t time_us);
    void show_sign_of_life();

    Member *members;
    int fd = -1;
    int16_t our_index = -1;
    int64_t offset_us;           // cluster time minus our simulated time
    uint64_t last_sim_time_us;

    // the last sign of life seen from each member, and when it was first seen
    uint32_t last_sign[MAX_MEMBERS];
    uint64_t last_sign_us[MAX_MEMBERS];
    uint64_t last_watch_us;
};

}

#endif  // AP_SIM_CLUSTERCLOCK_ENABLED
