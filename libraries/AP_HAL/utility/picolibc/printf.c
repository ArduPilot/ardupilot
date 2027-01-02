// Compiled inside the Picolibc archive so FILE never crosses the HAL ABI.
#include "local-stdio.h"

#include "../print_vprintf.h"

/*
  One copy of the Picolibc formatter is inlined into ap_picolibc_vprintf(),
  so the wrapper, the formatter and the float conversion share a stack
  frame. Check stack usage on a Cortex-M when changing this file.
 */
#define ALWAYS_INLINE static inline __attribute__((always_inline))

struct output {
    int (*write)(void *, const char *, size_t);
    void *context;
    uint8_t flags;
};

// Start with the configurable variant so __IO_POS_ARGS stays disabled.
// The stock floating-point variants always include the positional parser.
#undef vfprintf
#define PRINTF_VARIANT __IO_VARIANT_INTEGER
#define PRINTF_NAME format_output
ALWAYS_INLINE int format_output(struct output *out, const char *fmt, va_list args);

#ifndef AP_PICOLIBC_INTEGER_PRINTF
// Preserve the HAL's single-precision conversion with the normal C varargs
// ABI. Picolibc's float variant otherwise expects the bits as a uint32_t.
#undef IO_VARIANT_IS_FLOAT
#define IO_VARIANT_IS_FLOAT(v) 1
#define _NEED_IO_FLOAT
#include "dtoa.h"
#undef PRINTF_FLOAT_ARG
#define PRINTF_FLOAT_ARG(ap) asuint((float)va_arg(ap, double))

#undef __ftoa_engine
#define __ftoa_engine convert_float
ALWAYS_INLINE int convert_float(uint32_t val, struct dtoa *ftoa, int max_digits, bool fmode, int max_decimals);
#include "ftoa_engine.c"

// Picolibc only avoids the stack-hungry 64-bit division helpers in its
// integer variant. Divide by a base of 8, 10 or 16 in 32-bit steps.
#define FANCY_DIVMOD
static inline unsigned long long udivmod(unsigned long long val, int base, char *digit)
{
    const uint32_t div = base;
    const uint32_t high = val >> 32;
    const uint32_t low = val;
    const uint32_t mid = ((high % div) << 16) | (low >> 16);
    const uint32_t last = ((mid % div) << 16) | (low & 0xFFFF);
    *digit = last % div;
    return ((unsigned long long)(high / div) << 32) + ((mid / div) << 16) + last / div;
}
#endif

// %s is output by a loop over *pnt++, with size characters left to go.
// Write those as one block, straight from the string.
#define IS_STRING_LOOP(c) (__builtin_strcmp(#c, "*pnt++") == 0)
#define my_putc(c, out) do { \
        if (IS_STRING_LOOP(c)) { \
            stream_len += ++size; \
            if ((out)->write((out)->context, pnt, size) < 0) { \
                goto fail; \
            } \
            size = 0; \
        } else { \
            const char out_char = (c); \
            stream_len++; \
            if ((out)->write((out)->context, &out_char, 1) < 0) { \
                goto fail; \
            } \
        } \
    } while (0)

// struct output stands in for FILE, and has no lock
#undef __flockfile
#undef __funlock_return
#define __flockfile(out)
#define __funlock_return(out, ret) return ret

#define FILE struct output
#include "vfprintf.c"
#undef FILE

int ap_picolibc_vprintf(void *context, int (*write)(void *, const char *, size_t), const char *fmt, va_list args)
{
    struct output out = {
        .write = write,
        .context = context,
        .flags = __SWR,
    };
    return format_output(&out, fmt, args);
}

// for the Picolibc functions that print to a FILE
static int file_write(void *context, const char *buf, size_t len)
{
    FILE *file = (FILE *)context;
    while (len--) {
        if (file->put(*buf++, file) < 0) {
            file->flags |= __SERR;
            return -1;
        }
    }
    return 0;
}

int ap_picolibc_vfprintf(FILE *file, const char *fmt, va_list args)
{
    return (file->flags & __SWR) ? ap_picolibc_vprintf(file, file_write, fmt, args) : EOF;
}
