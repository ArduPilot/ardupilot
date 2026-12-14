#pragma once

#include_next <machine/_types.h>

// Picolibc defaults to 64-bit file offsets and timestamps. The QuRT
// interfaces in sys/types.h, stat and lseek use 32-bit longs.
typedef long __off_t;
#define __machine_off_t_defined
typedef long __time_t;
#define __machine_time_t_defined
