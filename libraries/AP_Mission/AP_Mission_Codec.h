#pragma once

/*
  Conversion between mission commands and the item codes and payloads
  held in AP_Mission_SlotStore slots.

  Each item code fixes one command and one payload layout.  Codes are
  permanent: never renumber or reuse one, and retire a code rather than
  change its layout.
 */

#include "AP_Mission.h"

struct PACKED AP_Mission_Packed_Location_Option_Flags {
    uint8_t relative_alt : 1;           // 1 if altitude is relative to home
    uint8_t unused1      : 1;           // unused flag (defined so that loiter_ccw uses the correct bit)
    uint8_t loiter_ccw   : 1;           // 0 if clockwise, 1 if counter clockwise
    uint8_t terrain_alt  : 1;           // this altitude is above terrain
    uint8_t origin_alt   : 1;           // this altitude is above ekf origin
    uint8_t loiter_xtrack : 1;          // 0 to crosstrack from center of waypoint, 1 to crosstrack from tangent exit location
    uint8_t type_specific_bit_0 : 1;    // each mission item type can use this for storing 1 bit of extra data
    uint8_t type_specific_bit_1 : 1;    // each mission item type can use this for storing 1 bit of extra data
};

struct PACKED AP_Mission_PackedLocation {
    union {
        AP_Mission_Packed_Location_Option_Flags flags;
        uint8_t options;
    };
    int32_t alt:24;                     // centimetres
    int32_t lat;                        // degrees * 1e7
    int32_t lng;                        // degrees * 1e7
};

class AP_Mission_Codec {
public:
    // largest payload any code uses
    static constexpr uint8_t MAX_PAYLOAD = 16;

    // the fallback code, for a command with no code of its own
    static constexpr uint8_t CODE_RAW = 0x01;

    // pick the code for cmd and write its payload; false if the
    // command can't be stored
    static bool encode(const AP_Mission::Mission_Command &cmd, uint8_t &code, uint8_t payload[MAX_PAYLOAD], uint8_t &len);

    // rebuild a command from a code and a payload of capacity bytes;
    // false if the code is unknown or the payload too short for it
    static bool decode(uint8_t code, const uint8_t *payload, uint8_t capacity, AP_Mission::Mission_Command &cmd);

    // payload size for code, or -1 if the code is unknown
    static int16_t payload_size(uint8_t code);

    static void pack_location(const AP_Mission::Mission_Command &cmd, AP_Mission_PackedLocation &packed);
    static void unpack_location(const AP_Mission_PackedLocation &packed, AP_Mission::Mission_Command &cmd);

    enum class Encoding : uint8_t {
        NONE,           // nothing
        P1,             // p1:u16
        LOCATION,       // PackedLocation
        LOCATION_P1,    // p1:u16, PackedLocation
        CONTENT,        // content struct
        CONTENT_P1,     // p1:u16, content struct
        RAW,            // id:u16, p1:u16, content[12]
    };

    struct CodeInfo {
        uint8_t code;
        uint16_t command;
        Encoding encoding;
        uint8_t content_size;   // CONTENT and CONTENT_P1 only
    };

private:
    static const CodeInfo *find_code(uint8_t code);
    static uint8_t payload_size(const CodeInfo &info);
};
