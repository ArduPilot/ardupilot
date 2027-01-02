#pragma once

#include_next <stdlib.h>

// QuRT's rand() returns 30 bits
#undef RAND_MAX
#define RAND_MAX 0x3fffffff
