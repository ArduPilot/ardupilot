#pragma once

#include <AP_HAL/AP_HAL_Boards.h>

#include <AP_Filesystem/AP_Filesystem_config.h>

#ifndef AP_PARAM_DEFAULTS_FILE_PARSING_ENABLED
#define AP_PARAM_DEFAULTS_FILE_PARSING_ENABLED AP_FILESYSTEM_FILE_READING_ENABLED
#endif

#ifndef FORCE_APJ_DEFAULT_PARAMETERS
#define FORCE_APJ_DEFAULT_PARAMETERS 0
#endif

#ifndef AP_PARAM_STORAGE_BAK_ENABLED
// we only have a storage region for backup storage if we have at
// least 32768 bytes of storage. We also don't enable when using flash
// storage as this can lead to loss of storage when updating to a
// larger storage size
#if defined(HAL_STORAGE_SIZE) && (HAL_STORAGE_SIZE >= 32768) && !defined(STORAGE_FLASH_PAGE)
#define AP_PARAM_STORAGE_BAK_ENABLED 1
#else
#define AP_PARAM_STORAGE_BAK_ENABLED 0
#endif
#endif
