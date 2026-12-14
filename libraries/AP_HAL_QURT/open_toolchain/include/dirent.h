#pragma once

#include <sys/types.h>

struct dirent {
    long d_ino;
    char d_name[255];
};

typedef struct {
    int index;
    struct dirent entry;
} DIR;

#ifdef __cplusplus
extern "C" {
#endif

DIR *opendir(const char *name);
struct dirent *readdir(DIR *dirp);
int closedir(DIR *dirp);

#ifdef __cplusplus
}
#endif
