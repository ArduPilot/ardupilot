#include <AP_HAL/AP_HAL_Boards.h>
#include <AP_Mount/AP_Mount_config.h>

// mission held in a microSD file behind a page cache, for BRD_SD_MISSION
// above AP_MISSION_PAGED_MIN_KB. Not yet enabled on hardware.
#ifndef AP_MISSION_PAGED_STORAGE
#define AP_MISSION_PAGED_STORAGE (AP_SDCARD_STORAGE_ENABLED && CONFIG_HAL_BOARD == HAL_BOARD_SITL)
#endif

// callers of the paged file run its IO themselves instead of waiting for
// the IO thread. SITL needs this: its clock only runs while the main
// thread does, so a thread waiting on the IO thread can hang.
#ifndef AP_MISSION_PAGED_SERVICE_INLINE
#define AP_MISSION_PAGED_SERVICE_INLINE (CONFIG_HAL_BOARD == HAL_BOARD_SITL)
#endif

// dirty pages are written once nothing has written to the file for this
// long, so an edit is on the card soon after the last one
#ifndef AP_MISSION_WRITEBACK_IDLE_MS
#define AP_MISSION_WRITEBACK_IDLE_MS 100
#endif

#ifndef AP_MISSION_PAGED_MIN_KB
#define AP_MISSION_PAGED_MIN_KB 64
#endif

// largest BRD_SD_MISSION the 16 bit mission count can address
#ifndef AP_MISSION_PAGED_MAX_KB
#define AP_MISSION_PAGED_MAX_KB 480
#endif

#ifndef AP_MISSION_ENABLED
#define AP_MISSION_ENABLED 1
#endif

#ifndef AP_MISSION_NAV_PAYLOAD_PLACE_ENABLED
#define AP_MISSION_NAV_PAYLOAD_PLACE_ENABLED 1
#endif

#ifndef AP_MISSION_MAV_CMD_DO_SET_ROI_WPNEXT_OFFSET_ENABLED
#define AP_MISSION_MAV_CMD_DO_SET_ROI_WPNEXT_OFFSET_ENABLED (AP_MISSION_ENABLED && AP_MOUNT_ROI_WPNEXT_OFFSET_ENABLED)
#endif

#ifndef AP_MISSION_MAV_CMD_DO_SET_ROI_ENABLED
#define AP_MISSION_MAV_CMD_DO_SET_ROI_ENABLED HAL_GCS_ENABLED
#endif  // AP_MISSION_MAV_CMD_DO_SET_ROI_ENABLED

#ifndef AP_MISSION_MAV_CMD_DO_MOUNT_CONTROL_ENABLED
#define AP_MISSION_MAV_CMD_DO_MOUNT_CONTROL_ENABLED HAL_GCS_ENABLED
#endif  // AP_MISSION_MAV_CMD_DO_MOUNT_CONTROL_ENABLED

#ifndef AP_MISSION_GLOBAL_INT_FRAMES_ENABLED
#define AP_MISSION_GLOBAL_INT_FRAMES_ENABLED HAL_MAVLINK_BINDINGS_ENABLED
#endif  // AP_MISSION_GLOBAL_INT_FRAMES_ENABLED

// Keep the prototype off hardware pending storage timing and power-loss tests.
#ifndef AP_MISSION_EXTENSIONS_ENABLED
#define AP_MISSION_EXTENSIONS_ENABLED (CONFIG_HAL_BOARD == HAL_BOARD_SITL)
#endif

// Only SITL implements the storage durability barrier at present.
#ifndef AP_MISSION_ATOMIC_UPLOAD
#define AP_MISSION_ATOMIC_UPLOAD (AP_MISSION_EXTENSIONS_ENABLED && CONFIG_HAL_BOARD == HAL_BOARD_SITL)
#endif // AP_MISSION_ATOMIC_UPLOAD

#ifndef AP_MISSION_COUNT_PERSIST_MS
// longest to wait for the saved mission count to reach storage
#define AP_MISSION_COUNT_PERSIST_MS 5000
#endif // AP_MISSION_COUNT_PERSIST_MS

#ifndef AP_MISSION_INSTALL_SLICE_US
// longest the IO thread works on installing a staged mission before other IO runs
#define AP_MISSION_INSTALL_SLICE_US 2000
#endif // AP_MISSION_INSTALL_SLICE_US

#ifndef AP_MISSION_INDEX_LIST_MAX
// positions remembered per kind of command in the mission index
#define AP_MISSION_INDEX_LIST_MAX 16
#endif // AP_MISSION_INDEX_LIST_MAX

#ifndef AP_MISSION_INDEX_STEP_ITEMS
// commands indexed between checks of the time budget
#define AP_MISSION_INDEX_STEP_ITEMS 16
#endif // AP_MISSION_INDEX_STEP_ITEMS

#ifndef AP_MISSION_INDEX_DISARMED_US
// time one index_update() call may spend building the index when disarmed
#define AP_MISSION_INDEX_DISARMED_US 4000
#endif // AP_MISSION_INDEX_DISARMED_US

#ifndef AP_MISSION_INDEX_ARMED_US
// and when armed
#define AP_MISSION_INDEX_ARMED_US 300
#endif // AP_MISSION_INDEX_ARMED_US
