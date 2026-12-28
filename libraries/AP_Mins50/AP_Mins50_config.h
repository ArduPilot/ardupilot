#pragma once

#include <AP_HAL/AP_HAL_Boards.h>
#include <AP_Vehicle/AP_Vehicle_Type.h>

// Sub-only. This header is whitelisted in Tools/ardupilotwaf/ap_library.py
// because it uses APM_BUILD_TYPE. AP_Mins50.cpp must also spell that macro
// in its own text, or waf compiles it without APM_BUILD_DIRECTORY.
#ifndef AP_MINS50_ENABLED
#define AP_MINS50_ENABLED APM_BUILD_TYPE(APM_BUILD_ArduSub)
#endif
