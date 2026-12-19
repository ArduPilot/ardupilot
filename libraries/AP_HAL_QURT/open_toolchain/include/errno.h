#pragma once

#include_next <errno.h>

// error numbers used by the QuRT C library, where they differ from Picolibc
#undef ENAMETOOLONG
#define ENAMETOOLONG 78
#undef ENOTEMPTY
#define ENOTEMPTY 93
#undef ENOSYS
#define ENOSYS 89
#undef ENOTSUP
#define ENOTSUP 48
#undef ETIMEDOUT
#define ETIMEDOUT 145
#undef EINPROGRESS
#define EINPROGRESS 150
#undef EBADMSG
#define EBADMSG 77
#undef ECANCELED
#define ECANCELED 47
#undef EDEADLK
#define EDEADLK 45
#undef EILSEQ
#define EILSEQ 88
#undef EMSGSIZE
#define EMSGSIZE 97
#undef ENOLCK
#define ENOLCK 46
#undef EOVERFLOW
#define EOVERFLOW 146
