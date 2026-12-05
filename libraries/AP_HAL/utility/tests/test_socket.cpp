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
#include <AP_gtest.h>

#include <AP_HAL/AP_HAL.h>

#if CONFIG_HAL_BOARD == HAL_BOARD_SITL || CONFIG_HAL_BOARD == HAL_BOARD_LINUX

#include <AP_HAL/utility/Socket_native.h>

#include <sys/socket.h>
#include <unistd.h>

/*
  return the lowest free file descriptor number. Leaked descriptors
  push it up
 */
static int lowest_free_fd()
{
    const int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (fd != -1) {
        ::close(fd);
    }
    return fd;
}

/*
  connecting to a multicast or broadcast address creates a second
  socket (fd_in) for receiving. Calling connect() again used to
  overwrite fd_in without closing it
 */
static void check_reconnect_does_not_leak(const char *address, uint16_t port)
{
    SocketAPM_native sock(true);
    if (!sock.connect(address, port)) {
        GTEST_SKIP() << "cannot connect to " << address << " on this host";
    }
    EXPECT_TRUE(sock.is_connected());

    const int free_fd = lowest_free_fd();
    ASSERT_NE(free_fd, -1);
    for (uint8_t i = 0; i < 5; i++) {
        EXPECT_TRUE(sock.connect(address, port));
    }
    EXPECT_EQ(lowest_free_fd(), free_fd);
}

TEST(Socket, MulticastReconnectDoesNotLeak)
{
    check_reconnect_does_not_leak("239.255.145.51", 15791);
}

TEST(Socket, BroadcastReconnectDoesNotLeak)
{
    check_reconnect_does_not_leak("255.255.255.255", 15792);
}

#endif // CONFIG_HAL_BOARD == HAL_BOARD_SITL || CONFIG_HAL_BOARD == HAL_BOARD_LINUX

AP_GTEST_MAIN()
