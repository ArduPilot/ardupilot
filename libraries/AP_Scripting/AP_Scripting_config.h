#pragma once

#include <AP_HAL/AP_HAL_Boards.h>
#include <AP_SerialManager/AP_SerialManager_config.h>
#include <AP_Vehicle/AP_Vehicle_config.h>

#ifdef AP_SCRIPTING_ENABLED
#error AP_SCRIPTING_ENABLED has been renamed to AP_SCRIPTING_LUA_ENABLED
#endif

#ifndef AP_SCRIPTING_LUA_ENABLED
#define AP_SCRIPTING_LUA_ENABLED (HAL_PROGRAM_SIZE_LIMIT_KB > 1024)
#endif

#ifndef AP_EXTERNAL_BINDING_ENABLED
#define AP_EXTERNAL_BINDING_ENABLED AP_SCRIPTING_LUA_ENABLED
#endif

#if AP_SCRIPTING_LUA_ENABLED && !AP_EXTERNAL_BINDING_ENABLED
#error Lua scripting requires AP_EXTERNAL_BINDING_ENABLED
#endif

#ifndef AP_SCRIPTING_HEAP_EXPANSION_ALWAYS_ENABLED
#define AP_SCRIPTING_HEAP_EXPANSION_ALWAYS_ENABLED 0
#endif

#if AP_SCRIPTING_LUA_ENABLED
    #include <AP_Filesystem/AP_Filesystem_config.h>
    // enumerate all of the possible places we can read a script from.
    #if !AP_FILESYSTEM_POSIX_ENABLED && !AP_FILESYSTEM_FATFS_ENABLED && !AP_FILESYSTEM_ESP32_ENABLED && !AP_FILESYSTEM_ROMFS_ENABLED && !AP_FILESYSTEM_LITTLEFS_ENABLED
        #error "Scripting requires a filesystem"
    #endif
#endif

#ifndef AP_SCRIPTING_SERIALDEVICE_ENABLED
#define AP_SCRIPTING_SERIALDEVICE_ENABLED AP_SERIALMANAGER_REGISTER_ENABLED && (HAL_PROGRAM_SIZE_LIMIT_KB>1024)
#endif

// bindings configuration
#ifndef AP_SCRIPTING_BINDING_MOTORS_ENABLED
#define AP_SCRIPTING_BINDING_MOTORS_ENABLED (AP_EXTERNAL_BINDING_ENABLED && AP_VEHICLE_ENABLED)
#endif

#ifndef AP_SCRIPTING_BINDING_VEHICLE_ENABLED
#define AP_SCRIPTING_BINDING_VEHICLE_ENABLED 1
#endif  // AP_SCRIPTING_BINDING_VEHICLE_ENABLED

// run scripts from images of their compiled code, kept in spare flash,
// rather than compiling them into the scripting heap
#ifndef AP_SCRIPTING_LUA_IMAGE_ENABLED
#define AP_SCRIPTING_LUA_IMAGE_ENABLED 0
#endif

#if AP_SCRIPTING_LUA_IMAGE_ENABLED && !AP_SCRIPTING_LUA_ENABLED
#error AP_SCRIPTING_LUA_IMAGE_ENABLED requires AP_SCRIPTING_LUA_ENABLED
#endif

#if AP_SCRIPTING_LUA_IMAGE_ENABLED && !AP_HAL_FLASH_SPARE_PAGES_ENABLED
#error AP_SCRIPTING_LUA_IMAGE_ENABLED requires AP_HAL_FLASH_SPARE_PAGES_ENABLED; set it with --define or in hwdef
#endif

// line-coverage instrumentation of Lua scripts, for use by autotest
#ifndef AP_SCRIPTING_LUA_COVERAGE_ENABLED
#define AP_SCRIPTING_LUA_COVERAGE_ENABLED 0
#endif
