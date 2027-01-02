// SPDX-License-Identifier: GPL-3.0-or-later
// One process, no filesystem. UART1 belongs exclusively to the GNSS receiver.
#include <errno.h>
#include <limits.h>
#include <signal.h>
#include <stdint.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

#ifdef __NEWLIB__
// The non-reentrant hooks set the global errno. Newlib's _xxx_r wrappers
// copy it into the caller's reentrancy structure.
#undef errno
extern int errno;
#endif

// Only the AP_Periph main thread uses stdio. No heap, waits or CAN recursion.
volatile uint8_t mspm0_stdio_log[512];
volatile uint32_t mspm0_stdio_head;
static unsigned closed;

static int valid_fd(int fd)
{
    if ((unsigned)fd > STDERR_FILENO || (closed & (1U << fd))) {
        errno = EBADF;
        return 0;
    }
    return 1;
}

int _close(int fd)
{
    if (!valid_fd(fd)) {
        return -1;
    }
    closed |= 1U << fd;
    return 0;
}

int _fstat(int fd, struct stat *st)
{
    if (!valid_fd(fd)) {
        return -1;
    }
    if (!st) {
        errno = EFAULT;
        return -1;
    }
    memset(st, 0, sizeof(*st));
    st->st_mode = S_IFCHR | (fd == STDIN_FILENO ? S_IRUSR : S_IWUSR);
    st->st_nlink = 1;
    return 0;
}

int _isatty(int fd)
{
    if (valid_fd(fd)) {
        errno = ENOTTY;
    }
    return 0;
}

off_t _lseek(int fd, off_t offset, int whence)
{
    (void)offset;
    (void)whence;
    if (valid_fd(fd)) {
        errno = ESPIPE;
    }
    return (off_t)-1;
}

ssize_t _read(int fd, void *buf, size_t len)
{
    (void)buf;
    (void)len;
    if (!valid_fd(fd) || fd != STDIN_FILENO) {
        errno = EBADF;
        return -1;
    }
    return 0; // EOF: there is no interactive console.
}

ssize_t _write(int fd, const void *buf, size_t len)
{
    if (!valid_fd(fd) || fd == STDIN_FILENO) {
        errno = EBADF;
        return -1;
    }
    if (!buf && len) {
        errno = EFAULT;
        return -1;
    }
    if (len > INT_MAX) {
        errno = EINVAL;
        return -1;
    }
    const uint8_t *bytes = buf;
    for (size_t i = 0; i < len; i++) {
        const uint32_t head = mspm0_stdio_head;
        mspm0_stdio_log[head % sizeof(mspm0_stdio_log)] = bytes[i];
        mspm0_stdio_head = head + 1U;
    }
    return (ssize_t)len;
}

pid_t _getpid(void)
{
    return 1;
}

int _kill(pid_t pid, int sig)
{
    if (pid != _getpid()) {
        errno = ESRCH;
        return -1;
    }
    if (sig == 0) {
        return 0; // process existence check
    }
    if (sig == SIGABRT || sig == SIGTERM || sig == SIGKILL) {
        _exit(128 + sig);
    }
    errno = EINVAL;
    return -1;
}
