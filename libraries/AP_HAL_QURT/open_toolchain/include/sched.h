#pragma once

#include <sys/sched.h>

#define SCHED_FIFO 0
#define SCHED_RR 1
#define SCHED_SPORADIC 2
#define SCHED_OTHER 3

#ifdef __cplusplus
extern "C" {
#endif

// inline in QuRT, which has no sched_yield symbol
static inline int sched_yield(void)
{
    return 0;
}

#ifdef __cplusplus
}
#endif
