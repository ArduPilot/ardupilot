/*
  Linux host test for RemoteUARTDriver. See README.md for build instructions.
  Use two pseudoterminals so neither a DSP nor a physical UART is needed.
 */
#include "RemoteUARTDriver.h"
#include "protocol.h"
#include "slpi_link.h"

#include <atomic>
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <pty.h>
#include <stdio.h>
#include <string.h>
#include <thread>

static int master[2];
static int slave[2];
static int received[2];
static int first_fd = -1;
static std::atomic<unsigned> read_attempts{0};

extern "C" {
    int __real_open(const char *path, int flags, ...);
    ssize_t __real_read(int fd, void *buf, size_t count);

    // Redirect only the device paths. Keep the driver's actual open flags.
    int __wrap_open(const char *path, int flags, ...)
    {
        const bool first = strcmp(path, "/dev/ttyHS0") == 0;
        if (!first && strcmp(path, "/dev/ttyHS1") != 0) {
            errno = ENOENT;
            return -1;
        }
        const char *name = ttyname(slave[first ? 0 : 1]);
        if (name == nullptr) {
            return -1;
        }
        const int fd = __real_open(name, flags);
        if (first) {
            first_fd = fd;
        }
        return fd;
    }

    // One failed read must not permanently disable this port.
    ssize_t __wrap_read(int fd, void *buf, size_t count)
    {
        if (fd == first_fd && read_attempts.fetch_add(1) == 0) {
            errno = EIO;
            return -1;
        }
        return __real_read(fd, buf, count);
    }
}

// Capture the byte the receiver would forward to the DSP.
extern "C" int slpi_link_send(const uint8_t *data, uint32_t len)
{
    const auto *msg = reinterpret_cast<const qurt_rpc_msg *>(data);
    if (len != QURT_RPC_MSG_HEADER_LEN + 1 || msg->msg_id != QURT_MSG_ID_UART_DATA ||
        msg->inst != 0 || msg->data_length != 1) {
        return -1;
    }
    return write(received[1], msg->data, 1) == 1 ? 0 : -1;
}

static bool expect_byte(int fd, uint8_t expected)
{
    struct pollfd pfd {fd, POLLIN, 0};
    uint8_t byte;
    return poll(&pfd, 1, 1000) == 1 && (pfd.revents & POLLIN) &&
           read(fd, &byte, 1) == 1 && byte == expected;
}

static int test_remote_uart()
{
    if (pipe(received) != 0 ||
        openpty(&master[0], &slave[0], nullptr, nullptr, nullptr) != 0 ||
        openpty(&master[1], &slave[1], nullptr, nullptr, nullptr) != 0) {
        perror("RemoteUART test setup");
        return 2;
    }

    RemoteUARTDriver stalled(0);
    RemoteUARTDriver healthy(1);
    const uint8_t a = 'A';
    const uint8_t b = 'B';
    if (!stalled.configure(115200, 0) || !healthy.configure(115200, 1) ||
        !stalled.write(&a, 1) || !expect_byte(master[0], a) ||
        !healthy.write(&b, 1) || !expect_byte(master[1], b)) {
        fprintf(stderr, "RemoteUART ERROR initial writes failed\n");
        return 2;
    }

    // The original slave FD is a separate open file description. Verify
    // backpressure on it without changing the driver's blocking mode.
    if (fcntl(slave[0], F_SETFL, O_NONBLOCK) < 0 || tcflow(slave[0], TCOOFF) != 0 ||
        write(slave[0], &a, 1) != -1 || errno != EAGAIN) {
        fprintf(stderr, "RemoteUART ERROR could not stall the first port\n");
        return 2;
    }

    // Model two successive UART messages on the single SLPI callback thread.
    bool first_sent = false;
    bool second_sent = false;
    std::thread callback([&]() {
        first_sent = stalled.write(&a, 1);
        second_sent = healthy.write(&b, 1);
    });
    const bool progressed = expect_byte(master[1], b);
    // Release a blocking baseline write before waiting for the callback.
    if (tcflow(slave[0], TCOON) != 0) {
        perror("RemoteUART resume");
        _exit(2);
    }
    callback.join();

    const bool delivered = second_sent && (progressed || expect_byte(master[1], b));
    const bool recovered = write(master[0], &a, 1) == 1 && expect_byte(received[0], a) && read_attempts.load() >= 2;

    // Allow an occasional read timeout, but catch a tight loop on EAGAIN.
    const unsigned before = read_attempts.load();
    usleep(50000);
    const unsigned idle_reads = read_attempts.load() - before;
    printf("RemoteUART stalled_dropped=%u other_port_progress=%u other_port_delivered=%u rx_recovered=%u idle_reads=%u\n",
           unsigned(!first_sent), unsigned(progressed), unsigned(delivered), unsigned(recovered), idle_reads);
    return !first_sent && progressed && delivered && recovered && idle_reads < 4 ? 0 : 1;
}

int main()
{
    // Include both receiver joins in the timeout and report success only after shutdown.
    alarm(10);
    const int result = test_remote_uart();
    alarm(0);
    printf("RemoteUART %s\n", result == 0 ? "PASS" : result == 1 ? "FAIL" : "ERROR");
    return result;
}
