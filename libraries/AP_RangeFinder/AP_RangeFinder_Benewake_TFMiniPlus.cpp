/*
 * Copyright (C) 2019  Lucas De Marchi <lucas.de.marchi@gmail.com>
 *
 * This file is free software: you can redistribute it and/or modify it
 * under the terms of the GNU General Public License as published by the
 * Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This file is distributed in the hope that it will be useful, but
 * WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License along
 * with this program.  If not, see <http://www.gnu.org/licenses/>.
 */
#include "AP_RangeFinder_Benewake_TFMiniPlus.h"

#if AP_RANGEFINDER_BENEWAKE_TFMINIPLUS_ENABLED

#include <GCS_MAVLink/GCS.h>
#include <AP_HAL/AP_HAL.h>

extern const AP_HAL::HAL& hal;

#define DRIVER "TFMiniPlus"
#define BENEWAKE_OUT_OF_RANGE_ADD_CM 100

/*
 * Command format:
 *
 * uint8_t header;
 * uint8_t len;
 * uint8_t id;
 * uint8_t data[];
 * uint8_t checksum;
 */

#define CMD_SET_DATA_OUT 0x5A, 0x05, 0x07
#define CMD_ENABLE_DATA_OUT CMD_SET_DATA_OUT, 0x01, 0x67
#define CMD_DISABLE_DATA_OUT CMD_SET_DATA_OUT, 0x00, 0x66

bool AP_RangeFinder_Benewake_TFMiniPlus::init()
{
    static const uint8_t CMD_FW_VERSION[]         { 0x5A, 0x04, 0x01, 0x5F };
    static const uint8_t CMD_SYSTEM_RESET[]       { 0x5A, 0x04, 0x04, 0x62 };
    static const uint8_t CMD_OUTPUT_FORMAT_CM[]   { 0x5A, 0x05, 0x05, 0x01, 0x65 };
    static const uint8_t CMD_ENABLE_DATA_OUTPUT[] { CMD_ENABLE_DATA_OUT };
    static const uint8_t CMD_FRAME_RATE_250HZ[]   { 0x5A, 0x06, 0x03, 0xFA, 0x00, 0x5D };
    static const uint8_t CMD_SAVE_SETTINGS[]      { 0x5A, 0x04, 0x11, 0x6F };
    static const uint8_t * const cmds[] {
        CMD_OUTPUT_FORMAT_CM,
        CMD_FRAME_RATE_250HZ,
        CMD_ENABLE_DATA_OUTPUT,
        CMD_SAVE_SETTINGS,
    };
    uint8_t val[12], i;
    bool ret;

    WITH_SEMAPHORE(dev.get_semaphore());

    dev.set_retries(0);

    /*
     * Check we get a response for firmware version to detect if sensor is there
     */
    ret = dev.transfer(CMD_FW_VERSION, sizeof(CMD_FW_VERSION), nullptr, 0);
    if (!ret) {
        return false;
    }

    hal.scheduler->delay(100);

    ret = dev.transfer(nullptr, 0, val, 7);
    if (!ret || val[0] != 0x5A || val[1] != 0x07 || val[2] != 0x01 ||
        !check_checksum(val, 7)) {
        return false;
    }

    if (val[5] * 10000 + val[4] * 100 + val[3] < 20003) {
        GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "TFMini: FW ver %u.%u.%u (need>=2.0.3)",
                            (unsigned)val[5],(unsigned)val[4],(unsigned)val[3]);
        return false;
    }

    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "TFMiniPlus: found fw version %u.%u.%u",
                        val[5], val[4], val[3]);

    for (i = 0; i < ARRAY_SIZE(cmds); i++) {
        ret = dev.transfer(cmds[i], cmds[i][1], nullptr, 0);
        if (!ret) {
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "TFMiniPlus: Unable to set configuration register %u",
                                cmds[i][2]);
            return false;
        }
        hal.scheduler->delay(100);
    }

    dev.transfer(CMD_SYSTEM_RESET, sizeof(CMD_SYSTEM_RESET), nullptr, 0);

    hal.scheduler->delay(100);

    dev.register_periodic_callback(20000,
                                     FUNCTOR_BIND_MEMBER(&AP_RangeFinder_Benewake_TFMiniPlus::timer, void));

    return true;
}

void AP_RangeFinder_Benewake_TFMiniPlus::update()
{
    WITH_SEMAPHORE(_sem);

    // Power down if commanded
    power_state.commanded_power_down = should_power_down();
    if (power_state.commanded_power_down || power_state.current_power_down) {
        set_status(RangeFinder::Status::PoweredDown);
        // Clear accumulation
        accum.sum = 0;
        accum.count = 0;
        return;
    }

    // Average samples
    if (accum.count > 0) {
        state.distance_m = (accum.sum * 0.01f) / accum.count;
        state.last_reading_ms = AP_HAL::millis();
        accum.sum = 0;
        accum.count = 0;
        update_status();
    } else if (AP_HAL::millis() - state.last_reading_ms > 200) {
        // Timeout for bad data
        set_status(RangeFinder::Status::NoData);
    }
}

void AP_RangeFinder_Benewake_TFMiniPlus::process_raw_measure(le16_t distance_raw, le16_t strength_raw,
                                                             uint16_t &output_distance_cm)
{
    uint16_t strength = le16toh(strength_raw);
    const uint16_t MAX_DIST_CM = 1200;
    const uint16_t MIN_DIST_CM = 10;

    output_distance_cm = le16toh(distance_raw);

    if (strength < 100 || strength == 0xFFFF || output_distance_cm > MAX_DIST_CM) {
        /*
         * From manual: "when the signal strength is lower than 100 or equal to
         * 65535, the detection is unreliable, TFmini Plus will set distance
         * value to 0." - force it to the max distance so status is set to OutOfRangeHigh
         * rather than NoData.
         */
        output_distance_cm = MAX(MAX_DIST_CM, max_distance()*100 + BENEWAKE_OUT_OF_RANGE_ADD_CM);
    } else {
        output_distance_cm = constrain_uint16(output_distance_cm, MIN_DIST_CM, MAX_DIST_CM);
    }
}

bool AP_RangeFinder_Benewake_TFMiniPlus::check_checksum(uint8_t *arr, int pkt_len)
{
    uint8_t checksum = 0;
    int i;

    /* sum them all except the last (the checksum) */
    for (i = 0; i < pkt_len - 1; i++) {
        checksum += arr[i];
    }

    return checksum == arr[pkt_len - 1];
}

void AP_RangeFinder_Benewake_TFMiniPlus::timer()
{
    bool change_power_state;
    bool power_down;
    {
        // Update power flags with semaphore
        WITH_SEMAPHORE(_sem);
        change_power_state = power_state.current_power_down != power_state.commanded_power_down;
        power_down = power_state.commanded_power_down;
    }

    if (change_power_state) {
        // Change in power state
        bool success;
        if (power_down) {
            // Send power down command
            static const uint8_t CMD_DISABLE[] { CMD_DISABLE_DATA_OUT };
            success = dev.transfer(CMD_DISABLE, sizeof(CMD_DISABLE), nullptr, 0);

        } else {
            // Send power up command
            static const uint8_t CMD_ENABLE[] { CMD_ENABLE_DATA_OUT };
            success = dev.transfer(CMD_ENABLE, sizeof(CMD_ENABLE), nullptr, 0);
        }

        // Mark state as changed if command was written
        if (success) {
            WITH_SEMAPHORE(_sem);
            power_state.current_power_down = power_down;
        }
        // Wait until next call before trying to read data
        return;
    }
    
    if (power_down) {
        // Powered down, nothing to do
        return;
    }

    static const uint8_t CMD_READ_MEASUREMENT[] { 0x5A, 0x05, 0x00, 0x07, 0x66 };
    union {
        struct PACKED {
            uint8_t header1;
            uint8_t header2;
            le16_t distance;
            le16_t strength;
            le32_t timestamp;
            uint8_t checksum;
        } val;
        uint8_t arr[11];
    } u;
    uint16_t distance;

    if (!dev.transfer(CMD_READ_MEASUREMENT, sizeof(CMD_READ_MEASUREMENT), nullptr, 0)) {
        // Failed write
        return;
    }

    // Short delay helps avoid bad data, despite datasheet saying its not needed
    hal.scheduler->delay_microseconds(10);

    if (!dev.transfer(nullptr, 0, (uint8_t *)&u, sizeof(u))) {
        // Failed read
        return;
    }

    if (u.val.header1 != 0x59 || u.val.header2 != 0x59 || !check_checksum(u.arr, sizeof(u))) {
        return;
    }

    process_raw_measure(u.val.distance, u.val.strength, distance);

    {
        WITH_SEMAPHORE(_sem);
        accum.sum += distance;
        accum.count++;
    }
}

#endif  // AP_RANGEFINDER_BENEWAKE_TFMINIPLUS_ENABLED
