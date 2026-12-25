#ifndef FORCE_VERSION_H_INCLUDE
#error AP_CheckFirmwareDefines.h should never be included directly. You probably want to include AP_CheckFirmware/AP_CheckFirmware.h
#endif
#include "AP_CheckFirmware.h"

#if AP_CHECK_FIRMWARE_ENABLED
/*
  declare constant app_descriptor in flash
 */
extern const app_descriptor_t app_descriptor;

#if CONFIG_HAL_BOARD == HAL_BOARD_CHIBIOS
const app_descriptor_t app_descriptor __attribute__((section(".app_descriptor"))) = {
#else
const app_descriptor_t app_descriptor = {
#endif
#if AP_SIGNED_FIRMWARE
    .sig = AP_APP_DESCRIPTOR_SIGNATURE_SIGNED,
#else
    .sig = AP_APP_DESCRIPTOR_SIGNATURE_UNSIGNED,
#endif
    .image_crc1 = 0,
    .image_crc2 = 0,
    .image_size = 0,
    .git_hash = 0,
#if AP_SIGNED_FIRMWARE
    .signature_length = 0,
    .signature = {},
#endif
#ifdef FW_MAJOR
    // version.h defines these before including this file, but AP_CheckFirmware.h
    // may already have been included without them and set APP_FW_* to 0.
    .version_major = FW_MAJOR,
    .version_minor = FW_MINOR,
#else
    .version_major = APP_FW_MAJOR,
    .version_minor = APP_FW_MINOR,
#endif
    .board_id = APJ_BOARD_ID,
    .extf_image_size = 0xffffffffU,
    .reserved = { 0xff, 0xff, 0xff, 0xff }
};
#endif // AP_CHECK_FIRMWARE_ENABLED
