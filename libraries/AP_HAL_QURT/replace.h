#pragma once

#include <stdlib.h>
#include <stdint.h>
#include <types.h>
#include <sys/types.h>
#include <unistd.h>
#include <dirent.h>

#include "ap_host/src/protocol.h"

#ifdef __cplusplus
extern "C" {
#endif

#ifndef AP_QURT_OPEN_TOOLCHAIN
// Missing declarations in the SDK headers.
size_t strnlen(const char *s, size_t maxlen);
char *strndup(const char *s, size_t n);
int asprintf(char **, const char *, ...);
off_t lseek(int, off_t, int);
DIR *opendir (const char *);
int unlink(const char *pathname);
pid_t getpid (void);
#endif

// Picolibc declares memmem only with GNU extensions enabled.
void *memmem(const void *haystack, size_t haystacklen,
             const void *needle, size_t needlelen);

void HAP_printf(const char *file, int line, const char *fmt, ...);

int __wrap_printf(const char *fmt, ...);

#ifdef __cplusplus
}
#endif

#define HAP_PRINTF(...) HAP_printf(__FILE__, __LINE__, __VA_ARGS__)

extern volatile int _last_dsp_line;
extern volatile const char *_last_dsp_file;
extern volatile uint32_t _last_counter;

#define HAP_LINE() do { _last_dsp_line = __LINE__; _last_dsp_file = __FILE__; _last_counter++; } while (0)

// missing defines from math.h
#define M_SQRT1_2 0.70710678118654752440

#ifdef __cplusplus
// send a message to the host
bool qurt_rpc_send(struct qurt_rpc_msg &msg);

// forward a pre-formatted console string to the apps proc
void qurt_printf_to_host(const char *buf);
#endif

