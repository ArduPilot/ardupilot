// SPDX-License-Identifier: GPL-3.0-or-later
#include <assert.h>
#include <setjmp.h>
#include <unistd.h>
static jmp_buf stopped;
static int status_code;
static void test_exit(int status) __attribute__((noreturn));
static void test_exit(int status)
{
    status_code = status;
    longjmp(stopped, 1);
}
#define _exit test_exit
#include "../syscalls.c"

int main(void)
{
    struct stat st;
    unsigned char bytes[520];
    for (unsigned i = 0; i < sizeof(bytes); i++) {
        bytes[i] = i;
    }
    assert(_write(1, bytes, sizeof(bytes)) == 520);
    assert(_write(2, "!", 1) == 1);
    assert(mspm0_stdio_head == 521 && mspm0_stdio_log[8] == '!');
    for (unsigned i = 9; i < 520; i++) {
        assert(mspm0_stdio_log[i % 512] == bytes[i]);
    }
    assert(_write(0, bytes, 1) == -1 && errno == EBADF);
    assert(_write(1, NULL, 1) == -1 && errno == EFAULT);
    assert(_read(0, bytes, 1) == 0);
    assert(_read(2, bytes, 1) == -1 && errno == EBADF);
    assert(_fstat(1, &st) == 0 && S_ISCHR(st.st_mode));
    assert(_isatty(1) == 0 && errno == ENOTTY);
    assert(_lseek(0, 1, SEEK_SET) == -1 && errno == ESPIPE);
    assert(_close(2) == 0 && _close(2) == -1 && errno == EBADF);
    assert(_write(2, bytes, 1) == -1 && errno == EBADF);
    assert(_close(-1) == -1 && errno == EBADF);
    assert(_getpid() == 1 && _kill(1, 0) == 0);
    assert(_kill(2, 0) == -1 && errno == ESRCH);
    assert(_kill(1, -1) == -1 && errno == EINVAL);
    if (!setjmp(stopped)) {
        _kill(1, SIGABRT);
        assert(0);
    }
    assert(status_code == 128 + SIGABRT);
    return 0;
}
