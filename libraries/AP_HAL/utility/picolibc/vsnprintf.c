// separate from printf.c so unit tests can replace it
#include "../print_vprintf.h"

struct string_output {
    char *pos;
    size_t space;
};

static int string_write(void *context, const char *buf, size_t len)
{
    struct string_output *str = (struct string_output *)context;
    if (len > str->space) {
        len = str->space;
    }
    str->space -= len;
    while (len--) {
        *str->pos++ = *buf++;
    }
    return 0;
}

int ap_picolibc_vsnprintf(char *s, size_t size, const char *fmt, va_list args)
{
    struct string_output str = { s, size ? size - 1 : 0 };
    const int ret = ap_picolibc_vprintf(&str, string_write, fmt, args);
    if (size) {
        *str.pos = '\0';
    }
    return ret;
}
