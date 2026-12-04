#pragma once

#include <AP_Filesystem/AP_Filesystem_config.h>
#include <AP_HAL/AP_HAL_Boards.h>
#include "AP_Scripting_config.h"

#ifndef SCRIPTING_DIRECTORY
  // can't use HAL_OS_POSIX_IO here ebcause SITL assumes no APM prefix
  #if HAL_OS_FATFS_IO || HAL_OS_LITTLEFS_IO
    #define SCRIPTING_DIRECTORY "/APM/scripts"
  #else
    #define SCRIPTING_DIRECTORY "./scripts"
  #endif // HAL_OS_FATFS_IO || HAL_OS_LITTLEFS_IO
#endif // SCRIPTING_DIRECTORY

int lua_get_current_env_ref();
const char* lua_get_modules_path();
void lua_abort(void) __attribute__((noreturn));
#if AP_SCRIPTING_LUA_IMAGE_ENABLED
// a file's check value: its code in the flash image is used only while
// the file still has the value the image recorded
unsigned int lua_image_file_key(const char *filename);
#endif

