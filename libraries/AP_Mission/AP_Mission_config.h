#include <AP_HAL/AP_HAL_Boards.h>
#include <AP_Mount/AP_Mount_config.h>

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

// store commands that do not fit a legacy record (16-bit ids with a
// location, exact parameters). Off by default on flight controllers: it
// costs about 8KB of flash. On in SITL and Linux builds.
#ifndef AP_MISSION_EXTENSIONS_ENABLED
#define AP_MISSION_EXTENSIONS_ENABLED (AP_MISSION_ENABLED && (CONFIG_HAL_BOARD == HAL_BOARD_SITL || CONFIG_HAL_BOARD == HAL_BOARD_LINUX))
#endif

// Plane executes MAV_CMD_CONDITION_GATE, and accepts it in an upload. A build
// which does not execute it refuses it, and a stored mission which holds one.
#ifndef AP_MISSION_CONDITION_GATE_ENABLED
#define AP_MISSION_CONDITION_GATE_ENABLED (AP_MISSION_EXTENSIONS_ENABLED && CONFIG_HAL_BOARD == HAL_BOARD_SITL)
#endif // AP_MISSION_CONDITION_GATE_ENABLED

#if AP_MISSION_CONDITION_GATE_ENABLED && !AP_MISSION_EXTENSIONS_ENABLED
#error "AP_MISSION_CONDITION_GATE_ENABLED needs AP_MISSION_EXTENSIONS_ENABLED"
#endif // AP_MISSION_CONDITION_GATE_ENABLED && !AP_MISSION_EXTENSIONS_ENABLED

// answer questions about the mission contents from an index built in the
// background, instead of reading every command each time. On by default
// for boards with more than 1MB of flash, and in SITL.
#ifndef AP_MISSION_INDEX_ENABLED
#define AP_MISSION_INDEX_ENABLED (AP_MISSION_ENABLED && (CONFIG_HAL_BOARD == HAL_BOARD_SITL || HAL_PROGRAM_SIZE_LIMIT_KB > 1024))
#endif

#ifndef AP_MISSION_INDEX_LIST_MAX
// positions remembered per kind of command in the mission index
#define AP_MISSION_INDEX_LIST_MAX 16
#endif // AP_MISSION_INDEX_LIST_MAX

#ifndef AP_MISSION_INDEX_STEP_ITEMS
// commands indexed between checks of the time budget
#define AP_MISSION_INDEX_STEP_ITEMS 16
#endif // AP_MISSION_INDEX_STEP_ITEMS

#ifndef AP_MISSION_INDEX_DISARMED_US
// most time one index_update() call may spend building the index when
// disarmed. The scheduler task is declared at 200 us, which caps it
#define AP_MISSION_INDEX_DISARMED_US 4000
#endif // AP_MISSION_INDEX_DISARMED_US

#ifndef AP_MISSION_INDEX_ARMED_US
// and when armed, under the same cap
#define AP_MISSION_INDEX_ARMED_US 300
#endif // AP_MISSION_INDEX_ARMED_US
