// Keep ESP-IDF's native FILE and its lock on this side of the Picolibc
// adapter. Only the write callback crosses the ABI boundary.
#include <stdio.h>
#include <AP_HAL/utility/print_vprintf.h>

extern "C" {

int __wrap_vsnprintf(char *str, size_t size, const char *fmt, va_list args);
int __wrap_vfprintf(FILE *file, const char *fmt, va_list args);
int __wrap_fprintf(FILE *file, const char *fmt, ...);
int __wrap_vprintf(const char *fmt, va_list args);
int __wrap_printf(const char *fmt, ...);

int __wrap_vsnprintf(char *str, size_t size, const char *fmt, va_list args)
{
    return ap_picolibc_vsnprintf(str, size, fmt, args);
}

int __wrap_vfprintf(FILE *file, const char *fmt, va_list args)
{
    // ESP-IDF provides Newlib's recursive lock hooks but no flockfile().
    if (file == nullptr) {
        return EOF;
    }
    __lock_acquire_recursive(file->_lock);
    const int ret = ap_picolibc_vprintf(file, [](void *ctx, const char *buf, size_t len) {
        return fwrite_unlocked(buf, 1, len, static_cast<FILE *>(ctx)) == len ? 0 : EOF;
    }, fmt, args);
    __lock_release_recursive(file->_lock);
    return ret;
}

int __wrap_fprintf(FILE *file, const char *fmt, ...)
{
    va_list args;
    va_start(args, fmt);
    const int ret = __wrap_vfprintf(file, fmt, args);
    va_end(args);
    return ret;
}

int __wrap_vprintf(const char *fmt, va_list args)
{
    return __wrap_vfprintf(stdout, fmt, args);
}

int __wrap_printf(const char *fmt, ...)
{
    va_list args;
    va_start(args, fmt);
    const int ret = __wrap_vprintf(fmt, args);
    va_end(args);
    return ret;
}

}
