#pragma once

#include <stdarg.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

int ap_picolibc_vsnprintf(char *str, size_t size, const char *fmt, va_list args);
// write() is given blocks of output and returns a negative value on error
int ap_picolibc_vprintf(void *context, int (*write)(void *, const char *, size_t), const char *fmt, va_list args);

#ifdef __cplusplus
}
#endif
