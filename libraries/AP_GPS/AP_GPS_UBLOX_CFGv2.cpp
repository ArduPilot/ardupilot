
/*
   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */
#include "AP_GPS_UBLOX_CFGv2.h"
#if AP_GPS_UBLOX_CFGV2_ENABLED
#include <AP_HAL/AP_HAL.h>
#include <stdio.h>
#include <AP_GPS/AP_GPS.h>
#include <AP_GPS/AP_GPS_UBLOX.h>
#include <GCS_MAVLink/GCS.h>
#include <AP_Common/AP_Common.h>
#include <AP_Math/AP_Math.h>

extern const AP_HAL::HAL& hal;

// debug CFGv2 configuration
#define UBLOX_CFGV2_DEBUGGING 0

#if UBLOX_CFGV2_DEBUGGING
#if defined(HAL_BUILD_AP_PERIPH)
 extern "C" {
   void can_printf(const char *fmt, ...);
 }
 # define Debug(fmt, args ...)  do {can_printf("%s:%d: " fmt "\n", __FUNCTION__, __LINE__, ## args);} while(0)
#else
 # define Debug(fmt, args ...)  do {hal.console->printf("%s:%d: " fmt "\n", __FUNCTION__, __LINE__, ## args); hal.scheduler->delay(1); } while(0)
#endif
#else
 # define Debug(fmt, args ...)  do {} while(0)
#endif

AP_GPS_UBLOX_CFGv2::UBXPackedCfg* AP_GPS_UBLOX_CFGv2::_override_common_cfg[GPS_MAX_INSTANCES] = {};
bool AP_GPS_UBLOX_CFGv2::_module_reset[GPS_MAX_INSTANCES] = {};

const char* const AP_GPS_UBLOX_CFGv2::CONSTELLATION_NAMES[] = {
    "GPS",   // 0
    "SBAS",  // 1
    "GAL",   // 2
    "BDS",   // 3
    "",      // 4 (IMES, unused)
    "QZSS",  // 5
    "GLO",   // 6
    "NAVIC", // 7
};

const char* const AP_GPS_UBLOX_CFGv2::SIGNAL_NAMES[] = {
    "GPS_L1CA",   // 0
    "GPS_L2C",    // 1
    "GPS_L5",     // 2
    "SBAS_L1CA",  // 3
    "GAL_E1",     // 4
    "GAL_E5A",    // 5
    "GAL_E5B",    // 6
    "GAL_E6",     // 7
    "BDS_B1",     // 8
    "BDS_B1C",    // 9
    "BDS_B2",     // 10
    "BDS_B2A",    // 11
    "BDS_B3",     // 12
    "QZSS_L1CA",  // 13
    "QZSS_L1S",   // 14
    "QZSS_L2C",   // 15
    "QZSS_L5",    // 16
    "GLO_L1",     // 17
    "GLO_L2",     // 18
    "NAVIC_L5",   // 19
};

AP_GPS_UBLOX_CFGv2::AP_GPS_UBLOX_CFGv2(AP_GPS_UBLOX &_ubx_backend)
    : ubx_backend(_ubx_backend),
      _common_cfg(_common_cfg_buffer, COMMON_CFG_BUFFER_SIZE),
      _common_cfg_to_set(_common_cfg_to_set_buffer, COMMON_CFG_BUFFER_SIZE)
{
    static_assert(ARRAY_SIZE(AP_GPS_UBLOX_CFGv2::CONSTELLATION_NAMES) == AP_GPS_UBLOX::GNSS_LAST, "missing constellation name or ubx_gnss_identifier");
    static_assert(ARRAY_SIZE(AP_GPS_UBLOX_CFGv2::SIGNAL_NAMES) == SIGNALS_LAST, "missing signal name in SIGNAL_NAMES");
}

void AP_GPS_UBLOX_CFGv2::update()
{
    // If legacy config is supported and ForceUBXConfigV2 is not set, don't use CFGv2
    if (skip_cfgv2()) {
        // Legacy config should be used instead, exit CFGv2
        return;
    }
    if (curr_state == States::CONFIGURED) {
        if (uint8_t(ubx_backend.params.gnss_mode) == _configured_gnss_mode) {
            return;
        }
        // GNSS mode changed; apply it, then check the rest of the config again
        curr_state = States::IDENTIFY_SIGNALS;
        _last_request_time = 0;
    }

    // Check if reset was requested via AUTO_CONFIG parameter (bit 3)
    if ((ubx_backend.gps._auto_config == AP_GPS::GPS_AUTO_CLEAR_CONFIG_UBLOX_SERIAL_ONLY) &&
        (curr_state != States::RESET_MODULE) &&
        !_module_reset[ubx_backend.state.instance]) {
        curr_state = States::RESET_MODULE;
        _last_request_time = 0; // immediate action
    }

    switch (ubx_backend._class) {
        case AP_GPS_UBLOX::CLASS_ACK:
            switch (ubx_backend._msg_id) {
                case AP_GPS_UBLOX::MSG_ACK_ACK:
                    if (ubx_backend._buffer.ack.clsID == AP_GPS_UBLOX::CLASS_CFG) {
                        handle_cfg_ack(ubx_backend._buffer.ack.msgID);
                        //      Debug("GPS %d: ACK for class 0x%02x id 0x%02x",
                        //            ubx_backend.state.instance + 1,
                        //            ubx_backend._buffer.ack.clsID,
                        //            ubx_backend._buffer.ack.msgID);
                    }
                    break;
                case AP_GPS_UBLOX::MSG_ACK_NACK:
                    if (ubx_backend._buffer.nack.clsID == AP_GPS_UBLOX::CLASS_CFG) {
                        handle_cfg_nack(ubx_backend._buffer.nack.msgID);
                        //    Debug("GPS %d: NACK for class 0x%02x id 0x%02x",
                        //            ubx_backend.state.instance + 1,
                        //            ubx_backend._buffer.nack.clsID,
                        //            ubx_backend._buffer.nack.msgID);
                    }
                    break;
                default:
                    break;
            }
            break;
        case AP_GPS_UBLOX::CLASS_MON:
            switch (ubx_backend._msg_id) {
                case AP_GPS_UBLOX::MSG_MON_COMMS: {
                    // accept partial packet; only need first 3 bytes to derive outputPort
                    // bits 4..2 map to output port per u-blox doc: 1=I2C,2=UART1,3=UART2,4=USB,5=SPI
                    // 4..2 map might not be present in older ublox firmware, so only update if non-zero
                    uint8_t ublox_port = (uint8_t)((ubx_backend._buffer.mon_comms.txErrors >> 2) & 0x07);
                    if (ublox_port != 0) {
                        portId = ublox_port;
                    }
                    break;
                }
                default:
                    break;
            }
            break;
        case AP_GPS_UBLOX::CLASS_CFG:
            switch (ubx_backend._msg_id) {
                case AP_GPS_UBLOX::MSG_CFG_PRT:
                    // for modules that don't support MON-COMMS method of port detection
                    // 0: I2C, 1: UART1, 2: UART2, 3: USB, 4: SPI; add 1 to convert to ublox port numbering
                    portId = ubx_backend._buffer.prt.portID + 1;
                    break;
                default:
                    break;
            }
            break;
        default:
            break;
    }

    switch (curr_state) {
        case States::RESET_MODULE:
            if (AP_HAL::millis() - _last_request_time > 500) {
                _last_request_time = AP_HAL::millis();
                GCS_SEND_TEXT(MAV_SEVERITY_INFO,
                                 "GPS %d: u-blox resetting to default config",
                                 ubx_backend.state.instance + 1);
                _valget_position = 0;  // reset position for new fetch cycle
                fetch_all_config();
            }
            break;
        case States::IDENTIFY_MODULE: {
            if (AP_HAL::millis() - _last_request_time > 200) {
                _last_request_time = AP_HAL::millis();
                ubx_backend._request_version();
            }
            if (_identify_module()) {
                _last_request_time = 0; // immediate next state
                curr_state = States::IDENTIFY_SIGNALS;
            } else {
                // stay in this state
                break;
            }
            if (using_legacy_config()) {
                // don't fallthrough if legacy config is supported and ForceUBXConfigV2 option is not set, as we want to skip CFGv2 and use legacy config
                break;
            }
        }
        FALLTHROUGH; // fallthrough to next state
        case States::IDENTIFY_SIGNALS:
            if (AP_HAL::millis() - _last_request_time > 550) {
                GCS_SEND_TEXT(MAV_SEVERITY_INFO,
                                 "GPS %u: u-blox identifying signals",
                                 unsigned(ubx_backend.state.instance) + 1);
                _last_request_time = AP_HAL::millis();
                _request_cfg_group(ConfigKey::CFG_SIGNAL_GPS_ENA, ConfigLayer::CFG_LAYER_RAM);
            }
            break;
        case States::CONFIGURE_GNSS:
            switch (_send_gnss_cfg()) {
            case GnssCfgResult::SENT:
                // re-identify signals after config change
                curr_state = States::IDENTIFY_SIGNALS;
                _last_request_time = AP_HAL::millis();
                break;
            case GnssCfgResult::RETRY:
                break;
            case GnssCfgResult::DONE:
                // nothing to change, move on
                _configured_gnss_mode = uint8_t(ubx_backend.params.gnss_mode);
                curr_state = States::IDENTIFY_UART_PORT;
                _last_request_time = 0;
                break;
            }
            break;
        case States::IDENTIFY_UART_PORT: {
            // transition occurs when ubx_backend sets _ublox_port from MON-COMMS or CFG-PRT
            if (portId < UBLOX_MAX_PORTS) {
                curr_state = States::FETCH_COMMON_CONFIG;
                _common_cfg_fetch_index = 0; // reset for new init
                _init_common_cfg_list(); // start building config list incrementally
                _last_request_time = 0; // immediate next state
            } else if (AP_HAL::millis() - _last_request_time > 250) {
                _last_request_time = AP_HAL::millis();
                // Poll MON-COMMS and CFG-PRT to detect output port interface
                // X20P only has MON-COMMS txError for identifying port id
                // F9P only has CFG-PRT for identifying port id, as MON-COMMS does not include txError bits that can be used for detection like in X20P, so we need to poll both messages to support both F9 and X20
                ubx_backend._send_message(AP_GPS_UBLOX::CLASS_CFG, AP_GPS_UBLOX::MSG_CFG_PRT, nullptr, 0);
                ubx_backend._send_message(AP_GPS_UBLOX::CLASS_MON, AP_GPS_UBLOX::MSG_MON_COMMS, nullptr, 0);
                break;
            } else {
                break;
            }
        }
        GCS_SEND_TEXT(MAV_SEVERITY_INFO,
                    "GPS %u: u-blox fetching config",
                    unsigned(ubx_backend.state.instance) + 1);
        FALLTHROUGH; // fallthrough to next state
        case States::FETCH_COMMON_CONFIG:
            if (AP_HAL::millis() - _last_request_time > 200) {
                _last_request_time = AP_HAL::millis();
                _request_common_cfg();
            }
            break;
        case States::SET_COMMON_CONFIG:
            if (AP_HAL::millis() - _last_request_time > 200) {
                _last_request_time = AP_HAL::millis();
                if (set_common_cfg()) {
                    if (_single_key_valset && _valset_send_offset != 0) {
                        // more keys to send, stay in this state
                        break;
                    }
                    // after sending, re-fetch to verify
                    _common_cfg_to_set.reset(); // clear for next check cycle
                    curr_state = States::FETCH_COMMON_CONFIG;
                }
            }
            break;
        default:
            break;
    }
}

bool AP_GPS_UBLOX_CFGv2::_identify_module()
{
    if (strlen(ubx_backend._module) != 0) {
        GCS_SEND_TEXT(MAV_SEVERITY_INFO,
                    "GPS %u: u-blox module: %s",
                    unsigned(ubx_backend.state.instance) + 1,
                    ubx_backend._module);

        // check if module contains the model string
        if (strstr(ubx_backend._module, "M9") != nullptr) {
            module = Module::M9;
            // _hardware_generation defined in AP_GPS_UBLOX.cpp
        } else if (strstr(ubx_backend._module, "NEO-F9") != nullptr) {
            module = Module::NEO_F9;
            // _hardware_generation defined in AP_GPS_UBLOX.cpp
        } else if (strstr(ubx_backend._module, "ZED-F9") != nullptr) {
            module = Module::ZED_F9;
            // _hardware_generation defined in AP_GPS_UBLOX.cpp
        } else if (strstr(ubx_backend._module, "M10") != nullptr) {
            module = Module::M10;
            // _hardware_generation defined in AP_GPS_UBLOX.cpp
        } else if (strstr(ubx_backend._module, "F10") != nullptr) {
            module = Module::F10;
            ubx_backend._hardware_generation = AP_GPS_UBLOX::UBLOX_F10;
        } else if (strstr(ubx_backend._module, "F20") != nullptr) {
            module = Module::F20;
            ubx_backend._hardware_generation = AP_GPS_UBLOX::UBLOX_F20;
        } else if (strstr(ubx_backend._module, "X20") != nullptr) {
            module = Module::X20;
            ubx_backend._hardware_generation = AP_GPS_UBLOX::UBLOX_X20;
#if GPS_MOVING_BASELINE
            if (strstr(ubx_backend._module, "X20D") != nullptr) {
                // single module dual-antenna heading via UBX-NAV-DAHEADING
                ubx_backend._has_dual_antenna_heading = true;
                ubx_backend.state.gps_yaw_configured = true;
            }
#endif
        } else {
            module = Module::UNKNOWN;
        }
    }

    // check protocol version
    if (strlen(ubx_backend._protver) != 0) {
        GCS_SEND_TEXT(MAV_SEVERITY_INFO,
                    "GPS %u: u-blox protocol: %s",
                    unsigned(ubx_backend.state.instance) + 1,
                    ubx_backend._protver);
        // convert the version string to a float
        float protver = atof(ubx_backend._protver);
        if (protver >= 23.01f) {
            // protocol version 23.01 and above supports CFG-VALGET/VALSET
            GCS_SEND_TEXT(MAV_SEVERITY_INFO,
                        "GPS %u: u-blox protocol supports CFG-VALGET/VALSET",
                        unsigned(ubx_backend.state.instance) + 1);
        } else {
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING,
                        "GPS %u: u-blox protocol too old for CFG-VALGET/VALSET",
                        unsigned(ubx_backend.state.instance) + 1);
            // we cannot proceed with configuration
            curr_state = States::FAILED;
            return false;
        }
        if (protver >= 40.00f) {
            // protocol version 40.00 and above only support CFG-VALGET/VALSET
            GCS_SEND_TEXT(MAV_SEVERITY_INFO,
                        "GPS %u: Legacy config unsupported",
                        unsigned(ubx_backend.state.instance) + 1);
            ubx_backend._legacy_cfg_supported = false;
        }
        // move to next state
        return true;
    }

    if (ubx_backend._have_version) {
        // MON-VER had no "PROTVER=" extension (e.g. u-blox 6, or
        // "PROTVER 15.00" on older M8 firmware), so the receiver
        // predates CFG-VALGET/VALSET; stop polling it for MON-VER
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING,
                    "GPS %u: u-blox protocol too old for CFG-VALGET/VALSET",
                    unsigned(ubx_backend.state.instance) + 1);
        curr_state = States::FAILED;
    }

    return false;
}

// get value by key
bool AP_GPS_UBLOX_CFGv2::UBXPackedCfg::get(ConfigKey Key, uint64_t &value) const {
    uint32_t key;
    // find key in buffer
    for (uint16_t i = 0; i < _size; i += sizeof(uint32_t) + config_key_size((ConfigKey)key)) {
        memcpy(&key, _buf + i, sizeof(key));
        if (key == Key) {
            memcpy(&value, _buf + i + sizeof(key), config_key_size(Key));
            return true;
        }
    }
    // key not found
    return false;
}

// set value by key
bool AP_GPS_UBLOX_CFGv2::UBXPackedCfg::set(ConfigKey Key, uint64_t value) {
    uint32_t key;
    // find key in buffer
    for (uint16_t i = 0; i < _size; i += sizeof(uint32_t) + config_key_size((ConfigKey)key)) {
        memcpy(&key, _buf + i, sizeof(key));
        if (key == Key) {
            const uint8_t len = config_key_size(Key);
            if (len == 0) {
                return false;
            }
            size_t index = i + sizeof(uint32_t);
            append_value_le(_buf, index, value, len);
            return true;
        }
    }
    // key not found
    return false;
}

// get key at byte offset, returns next offset or 0 if end
bool AP_GPS_UBLOX_CFGv2::UBXPackedCfg::get_key_at_offset(uint16_t &offset, ConfigKey &key) const {
    if (offset >= _size) {
        return false; // end of buffer
    }

    // read key (4 bytes little-endian)
    uint32_t key_val;
    memcpy(&key_val, _buf + offset, sizeof(key_val));
    key = (ConfigKey)key_val;

    // calculate value size from key to get next offset
    uint8_t value_size = config_key_size(key);
    if (value_size == 0 || offset + sizeof(uint32_t) + value_size > _size) {
        return false; // invalid or truncated
    }

    // return next offset
    offset = offset + sizeof(uint32_t) + value_size;
    return true;
}

//
// Streaming VALGET byte-wise processing
// 
void AP_GPS_UBLOX_CFGv2::process_valget_byte(uint8_t byte)
{
    if (skip_cfgv2()) {
        return;
    }
    // We stream parse the VALGET payload only. The driver calls us for each
    // payload byte while the outer parser maintains UBX checksums.
    // Payload layout (after UBX length field):
    //   ubx_cfg_valget { uint8 version; uint8 layers; uint8 res[2]; }
    //   followed by repeated: [key:uint32 little-endian][value:N bytes]
    // where N is determined by key bits 30..28.

    if (!_valget_in_progress) {
        // starting new VALGET payload
        _valget_in_progress = true;
        _valget_hdr_count = 0;
        _valget_key_count = 0;
        _valget_value_expected = 0;
        _valget_value_count = 0;
        _valget_key = 0;
        _valget_value = 0;
        _valget_kv_count = 0;
    }

    if (_valget_abort) {
        // aborting this VALGET; ignore all bytes until process_valget_complete()
        Debug("GPS %d: valget aborted, ignoring byte 0x%02x",
                ubx_backend.state.instance + 1,
                byte);
        return;
    }

    // First consume the 4-byte VALGET header
    if (_valget_hdr_count < 4) {
        // We don't need to store header, just count it
        _valget_hdr_count++;
        return;
    }

    // Read 4-byte key (little-endian)
    if (_valget_key_count < 4) {
        _valget_key |= (uint32_t)byte << (8 * _valget_key_count);
        _valget_key_count++;
        if (_valget_key_count == 4) {
            // determine expected value length from key size bits
            const uint8_t size_code = (uint8_t)((_valget_key >> 28) & 0x07U);
            switch (size_code) {
            case UBX_CFG_KEY_SIZE_CODE_BIT: // 1 bit, stored in 1 byte
            case UBX_CFG_KEY_SIZE_CODE_1B:
                _valget_value_expected = 1; break;
            case UBX_CFG_KEY_SIZE_CODE_2B:
                _valget_value_expected = 2; break;
            case UBX_CFG_KEY_SIZE_CODE_4B:
                _valget_value_expected = 4; break;
            case UBX_CFG_KEY_SIZE_CODE_8B:
                _valget_value_expected = 8; break;
            default:
                // invalid size; abort this VALGET
                Debug("GPS %d: valget invalid key size code %u for key 0x%08lx",
                        ubx_backend.state.instance + 1,
                        size_code,
                        (unsigned long)_valget_key);
                _valget_abort = true;
                return;
            }
            _valget_value = 0;
            _valget_value_count = 0;
        }
        return;
    }

    // Read value bytes (little-endian)
    if (_valget_value_count < _valget_value_expected) {
        _valget_value |= (uint64_t)byte << (8 * _valget_value_count);
        _valget_value_count++;
        if (_valget_value_count == _valget_value_expected) {
            // Deliver this key/value
            _handle_valget_kv((ConfigKey)_valget_key, _valget_value, _valget_value_expected);
            _valget_kv_count++;
            // reset for next pair
            _valget_key = 0;
            _valget_value = 0;
            _valget_key_count = 0;
            _valget_value_expected = 0;
            _valget_value_count = 0;
        }
        return;
    }
}

bool AP_GPS_UBLOX_CFGv2::is_common_cfg_needed()
{
    // Simply check if we have any mismatched config that needs to be set
    return _common_cfg_to_set.get_size() > 0;
}

void AP_GPS_UBLOX_CFGv2::process_valget_complete(bool success)
{
    if (skip_cfgv2()) {
        return;
    }
    // Reset state regardless of success; higher-level logic handles retry.
    _valget_in_progress = false;
    _valget_abort = false;

    // Check if we got a full response (64 KV pairs) and need to continue
    if (success && _valget_kv_count >= 64) {
        // More config to fetch, increment position and request again
        _valget_position += 64;
        if (curr_state == States::RESET_MODULE) {
            fetch_all_config();
        }
        return;
    }

    // Reset position when wildcard response complete (< 64 KV pairs)
    if (success && _valget_kv_count < 64) {
        _valget_position = 0;  // reset for next layer/cycle
    }

    if (success) {
        switch (curr_state) {
            case States::RESET_MODULE:
                if (_is_reset_required) {
                    // waiting for VALDEL ACK, don't fetch again
                    break;
                }
                if (fetch_config_layer == ConfigLayer::CFG_LAYER_FLASH) {
                    // no reset needed, move to IDENTIFY_MODULE
                    curr_state = States::IDENTIFY_MODULE;
                    _module_reset[ubx_backend.state.instance] = true;
                    _last_request_time = 0; // immediate next state
                } else {
                    fetch_config_layer = ConfigLayer::CFG_LAYER_FLASH;
                    _valget_position = 0;  // reset position for new layer
                    fetch_all_config();
                    _last_request_time = 0; // immediate next state
                }
                break;
            case States::IDENTIFY_SIGNALS:
                _publish_supported_constellations();
                curr_state = States::CONFIGURE_GNSS;
                _last_request_time = 0; // immediate next state
                break;
            case States::FETCH_COMMON_CONFIG: {
                // Check if current batch had any mismatches
                if (is_common_cfg_needed()) {
                    // Mismatches found, need to set config
                    curr_state = States::SET_COMMON_CONFIG;
                    Debug("Batch has %u mismatches, need to set",
                          (unsigned)_common_cfg_to_set.get_size());
                } else {
                    // No mismatches in current batch - current configs match!
                    // Clear the buffer and continue building next batch
                    _common_cfg.reset();
                    _init_common_cfg_list();

                    // Check if we're done (no more configs to add)
                    if (_common_cfg.get_size() == 0) {
                        curr_state = States::CONFIGURED;
                        GCS_SEND_TEXT(MAV_SEVERITY_INFO,
                                     "GPS %u: u-blox configured",
                                     unsigned(ubx_backend.state.instance) + 1);
                    } else {
                        // More configs to verify, stay in FETCH state
                        Debug("Batch verified, continuing with next batch (%u bytes)", (unsigned)_common_cfg.get_size());
                    }
                }
                _last_request_time = 0; // immediate next state
                break;
            }
            default:
                break;
        }
    }
}

void AP_GPS_UBLOX_CFGv2::_handle_valget_kv(ConfigKey key, uint64_t value, uint8_t value_len)
{
    if (curr_state == States::RESET_MODULE) {
        // check if the key is in init list or signal key, if not we need a reset
        if (!_init_common_cfg_list(true, key) && ((key & 0x0FFF0000LU) != (ConfigKey::CFG_SIGNAL_GPS_ENA & 0x0FFF0000LU))) {
            // not in init list, ignore
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "GPS %u: Found unexpected valget key 0x%08x reset required",
                    unsigned(ubx_backend.state.instance) + 1,
                    (unsigned)key);
            _is_reset_required = true;
            _valget_abort = true;  // stop processing remaining KV pairs
            delete_and_reset_config();
            return;
        }
        // else continue to process normally
        return;
    }
    // Debug("GPS %d: valget key 0x%08x value 0x%llx len %u",
    //         ubx_backend.state.instance + 1,
    //         (uint32_t)key,
    //         (uint64_t)value,
    //         (size_t)value_len);
    // First, check for signal-related keys and update masks
    _parse_signal_kv(key, value, value_len);

    // Capture common configuration when fetching
    _parse_common_cfg(key, value, value_len);
}

// Request a configuration group via CFG-VALGET
bool AP_GPS_UBLOX_CFGv2::_request_cfg_group(ConfigKey group, ConfigLayer layer)
{
    struct PACKED {
        struct AP_GPS_UBLOX::ubx_cfg_valget msg;
        uint32_t key;
    } msg {};
    if (ubx_backend.port->txspace() < (uint16_t)(sizeof(AP_GPS_UBLOX::ubx_header)+sizeof(msg)+2)) {
        return false;
    }
    msg.msg.version = 0;
    msg.msg.layers = layer; // ram
    msg.key = group | 0xFFFFLU;
    return ubx_backend._send_message(AP_GPS_UBLOX::CLASS_CFG, AP_GPS_UBLOX::MSG_CFG_VALGET, &msg, sizeof(msg));
}

// send a CFG-VALSET using provided [key:uint32][value:N] pairs without extra allocation
bool AP_GPS_UBLOX_CFGv2::_send_valset_bytes(const uint8_t *bytes, uint16_t size, ConfigLayer layers)
{
    if (bytes == nullptr || size == 0) {
        return false;
    }
    // Check tx space for header + fixed valset header (without key) + bytes + checksum
    const uint16_t payload_len = (uint16_t)(sizeof(AP_GPS_UBLOX::ubx_cfg_valset) - sizeof(uint32_t)) + size;
    const uint16_t total_len = (uint16_t)(sizeof(AP_GPS_UBLOX::ubx_header) + payload_len + 2U);
    if (ubx_backend.port->txspace() < total_len) {
        return false;
    }

    // Prepare UBX header
    AP_GPS_UBLOX::ubx_header header{};
    header.preamble1 = AP_GPS_UBLOX::PREAMBLE1;
    header.preamble2 = AP_GPS_UBLOX::PREAMBLE2;
    header.msg_class = AP_GPS_UBLOX::CLASS_CFG;
    header.msg_id    = AP_GPS_UBLOX::MSG_CFG_VALSET;
    header.length    = payload_len;

    // Prepare VALSET fixed part
    AP_GPS_UBLOX::ubx_cfg_valset valset{};
    valset.version = 1;
    valset.layers = layers;
    valset.transaction = 0;
    valset.reserved[0] = 0;

    // Compute checksum over class..length + payload
    uint8_t ck_a = 0, ck_b = 0;
    AP_GPS_UBLOX::_update_checksum((uint8_t *)&header.msg_class, sizeof(header)-2, ck_a, ck_b);
    AP_GPS_UBLOX::_update_checksum((uint8_t *)&valset, sizeof(valset)-sizeof(uint32_t), ck_a, ck_b);
    AP_GPS_UBLOX::_update_checksum((uint8_t *)bytes, size, ck_a, ck_b);

    // Write in segments
    ubx_backend.port->write((const uint8_t *)&header, sizeof(header));
    ubx_backend.port->write((const uint8_t *)&valset, sizeof(valset)-sizeof(uint32_t));
    ubx_backend.port->write(bytes, size);
    ubx_backend.port->write(&ck_a, 1);
    ubx_backend.port->write(&ck_b, 1);
    return true;
}

// Map signal CFG keys to SupportedSignals indices and update masks
void AP_GPS_UBLOX_CFGv2::_parse_signal_kv(ConfigKey key, uint64_t value, uint8_t value_len)
{
    if (value_len < 1) {
        return;
    }
    const bool ena = (value & 0x1U) != 0;

    auto set_gnss = [&](uint8_t idx, bool enabled){
        supported_gnss |= (1U << idx);
        if (enabled) {
            enabled_gnss |= (1U << idx);
        } else {
            enabled_gnss &= ~(1U << idx);
        }
    };

    auto set_signal = [&](uint32_t idx, bool enabled){
        supported_signals |= (1U << idx);
        if (enabled) {
            enabled_signals |= (1U << idx);
        } else {
            enabled_signals &= ~(1U << idx);
        }
    };

    switch (key) {
    // Process GNSS enables
    #define GNSS_X(NAME, INDEX) case ConfigKey::CFG_SIGNAL_##NAME##_ENA: set_gnss(AP_GPS_UBLOX::GNSS_##NAME, ena); Debug("GPS %d: GNSS %s %d", ubx_backend.state.instance + 1, #NAME, ena); break;
    UBLOX_GNSS(GNSS_X)
    #undef GNSS_X
    default:
        break;
    }

    switch (key) {
    // Process Signal enables
    #define SIG_X(NAME, INDEX) case ConfigKey::CFG_SIGNAL_##NAME##_ENA: set_signal(INDEX, ena); Debug("GPS %d: Signal %s %d", ubx_backend.state.instance + 1, #NAME, ena); break;
    UBLOX_SIGNALS(SIG_X)
    #undef SIG_X
    default:
        break;
    }
}

// send a list of supported constellation name with enabled/disabled status
void AP_GPS_UBLOX_CFGv2::_publish_supported_constellations()
{
    char buf[100] = {};
    snprintf(buf, sizeof(buf), "GPS %d: GNSS: ", ubx_backend.state.instance + 1);
    // UBLOX_GNSS indexes are 0..7 (with 4 unused for IMES), and we track GNSS in 8-bit masks
    for (uint8_t i = 0; i < 8; i++) {
        if (!(supported_gnss & (1U << i))) { continue; }
        const char *name = CONSTELLATION_NAMES[i];
        if (name[0] == '\0') { continue; }
        const bool enabled = (enabled_gnss & (1U << i)) != 0;
        if (strlen(buf) + strlen(name) + 5 < sizeof(buf)) {
            snprintf(buf + strlen(buf), sizeof(buf) - strlen(buf), "%s[%d] ", name, enabled ? 1 : 0);
        }
    }
    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "%s", buf);

    // Print enabled signal names
    buf[0] = '\0';
    snprintf(buf, sizeof(buf), "GPS %d: Sigs: ", ubx_backend.state.instance + 1);
    const size_t prefix_len = strlen(buf);
    for (uint8_t i = 0; i < ARRAY_SIZE(SIGNAL_NAMES); i++) {
        if (SIGNAL_NAMES[i][0] == '\0') { continue; }
        if (!(enabled_signals & (1U << i))) { continue; }
        size_t needed = strlen(SIGNAL_NAMES[i]) + 1; // +1 for space
        if (strlen(buf) + needed >= sizeof(buf)) {
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "%s", buf);
            buf[0] = '\0';
            snprintf(buf, sizeof(buf), "GPS %d: +Sigs: ", ubx_backend.state.instance + 1);
        }
        snprintf(buf + strlen(buf), sizeof(buf) - strlen(buf), "%s ", SIGNAL_NAMES[i]);
    }
    if (strlen(buf) > prefix_len) {
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "%s", buf);
    }
}

// send GNSS constellation enables based on gnss_mode param
AP_GPS_UBLOX_CFGv2::GnssCfgResult AP_GPS_UBLOX_CFGv2::_send_gnss_cfg()
{
    const uint8_t desired_gnss = (uint8_t)ubx_backend.params.gnss_mode;
    if (desired_gnss != _gnss_cfg_mode) {
        // a new mode; forget how the receiver took the last one
        _gnss_cfg_mode = desired_gnss;
        _gnss_cfg_attempts = 0;
        _gnss_cfg_rejected = false;
        _gnss_cfg_skip_flash = false;
        _gnss_cfg_retry_without_flash = false;
    }

    if (desired_gnss == 0 || desired_gnss == enabled_gnss) {
        return GnssCfgResult::DONE;
    }

    // mask off unsupported constellations
    const uint8_t effective_gnss = desired_gnss & supported_gnss;

    if (effective_gnss == enabled_gnss) {
        return GnssCfgResult::DONE;
    }

    // build packed config with constellation enable/disable keys
    // each entry is 4-byte key + 1-byte value = 5 bytes, 7 constellations max
    uint8_t packed_buf[7 * 5] = {};
    UBXPackedCfg packed_cfg(packed_buf, sizeof(packed_buf));

    #define PUSH_GNSS(NAME, INDEX) \
        { \
            const uint8_t curr_val = (enabled_gnss & (1U << AP_GPS_UBLOX::GNSS_##NAME)) ? 1U : 0U; \
            const uint8_t desired_val = (effective_gnss & (1U << AP_GPS_UBLOX::GNSS_##NAME)) ? 1U : 0U; \
            packed_cfg.push<ConfigKey::CFG_SIGNAL_##NAME##_ENA>(curr_val, desired_val); \
        }
    UBLOX_GNSS(PUSH_GNSS)
    #undef PUSH_GNSS

    if (packed_cfg.get_size() == 0) {
        return GnssCfgResult::DONE;
    }

    _gnss_cfg_skip_flash |= _gnss_cfg_retry_without_flash;

    if (_gnss_cfg_rejected || _gnss_cfg_attempts >= GNSS_CFG_MAX_ATTEMPTS) {
        // carry on with the rest of the configuration
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING,
                     "GPS %u: u-blox %s GNSS mode %u",
                     unsigned(ubx_backend.state.instance) + 1,
                     _gnss_cfg_rejected ? "rejected" : "did not apply",
                     unsigned(desired_gnss));
        return GnssCfgResult::DONE;
    }

    // the constellation enables depend on each other, so they are
    // always sent together: the receiver applies all of them or none
    const ConfigLayer layers = _gnss_cfg_skip_flash ?
        (ConfigLayer)((1U<<CFG_LAYER_RAM) | (1U<<CFG_LAYER_BBR)) : (ConfigLayer)CFG_LAYER_ALL;
    if (!_send_valset_bytes(packed_cfg.get(), (uint16_t)packed_cfg.get_size(), layers)) {
        return GnssCfgResult::RETRY;
    }
    _gnss_cfg_attempts++;

    GCS_SEND_TEXT(MAV_SEVERITY_INFO,
                 "GPS %u: updating GNSS mode",
                 unsigned(ubx_backend.state.instance) + 1);
    return GnssCfgResult::SENT;
}

// push entries from a config_list array into _common_cfg, tracking position via item_index
// returns false if buffer fills (item_index updated to resume point)
bool AP_GPS_UBLOX_CFGv2::_push_cfg_array(const ubx_config_list *entries, uint16_t count, uint16_t &item_index)
{
    for (uint16_t i = 0; i < count; i++) {
        if (item_index >= _common_cfg_fetch_index) {
            if (!_common_cfg.push(entries[i].key, entries[i].value)) {
                Debug("Buffer full at item %u, will continue next call", item_index);
                _common_cfg_fetch_index = item_index;
                return false;
            }
        }
        item_index++;
    }
    return true;
}

// check if a key exists in a config_list array
bool AP_GPS_UBLOX_CFGv2::_key_in_array(const ubx_config_list *entries, uint16_t count, uint32_t key)
{
    for (uint16_t i = 0; i < count; i++) {
        if ((uint32_t)entries[i].key == key) {
            return true;
        }
    }
    return false;
}

// Initialize common config incrementally based on module type
// Uses _common_cfg_fetch_index to track progress across calls
// Stops early if buffer fills and continues on next call
// return is true if key_to_check is found (when check_only is true)
// return is false in all other cases
bool AP_GPS_UBLOX_CFGv2::_init_common_cfg_list(bool check_only, uint32_t key_to_check)
{
    // On first call, reset buffer
    if (_common_cfg_fetch_index == 0 && !check_only) {
        _common_cfg.reset();
        Debug("Starting common config list initialization");
    }

    if (_override_common_cfg[ubx_backend.state.instance] != nullptr) {
        const auto &override_cfg = _override_common_cfg[ubx_backend.state.instance];
        // if check_only is set, just check if key_to_check exists in override
        if (check_only) {
            uint16_t i = 0;
            while (i < override_cfg->get_size()) {
                ConfigKey key;
                if (!override_cfg->get_key_at_offset(i, key)) {
                    Debug("Invalid or truncated override config at offset %u", i);
                    break; // invalid or truncated
                }
                if ((uint32_t)key == key_to_check) {
                    Debug("Found override config key 0x%08x", (unsigned)key);
                    return true; // found
                }
            }
            Debug("Override config key 0x%08x not found", (unsigned)key_to_check);
            return false; // not found
        }
        // load override config if provided
        for (uint16_t i = _common_cfg_fetch_index; i < override_cfg->get_size(); ) {
            ConfigKey key;
            if (!override_cfg->get_key_at_offset(i, key)) {
                Debug("Invalid or truncated override config at offset %u", i);
                break; // invalid or truncated
            }
            uint64_t value = 0;
            if (!override_cfg->get(key, value)) {
                Debug("Invalid override config key 0x%08x", (unsigned)key);
                break; // invalid key
            }
            if (!_common_cfg.push(key, value)) {
                Debug("Buffer full at item %u, will continue next call", i);
                _common_cfg_fetch_index = i;
                return false; // buffer full
            }
        }
        _common_cfg_fetch_index = override_cfg->get_size(); // mark complete
        return false; // done with override
    }

    // Helper macro for check_only path across arrays
    #define CHECK_ARRAY(arr) \
        if (_key_in_array(arr, ARRAY_SIZE(arr), key_to_check)) { return true; }

    // Helper macro for pushing a single runtime-value entry
    #define PUSH_RUNTIME(KEY, VAL) \
        if (check_only) { \
            if ((uint32_t)ConfigKey::KEY == key_to_check) { return true; } \
        } else { \
            if (item_index >= _common_cfg_fetch_index) { \
                if (!_common_cfg.push(ConfigKey::KEY, (uint32_t)(VAL))) { \
                    _common_cfg_fetch_index = item_index; \
                    return false; \
                } \
            } \
            item_index++; \
        }

    uint16_t item_index = 0;

    if (check_only) {
        // check_only path: scan arrays for key existence
        if (module < Module::SINGLE_UART_LAST) {
            CHECK_ARRAY(AP_GPS_UBLOX_CFG_List::config_common_uart)
#if GPS_MOVING_BASELINE
            if (ubx_backend.role == AP_GPS::GPS_ROLE_MB_BASE) {
                CHECK_ARRAY(AP_GPS_UBLOX_CFG_List::config_MB_Base_uart1)
            } else if (ubx_backend.role == AP_GPS::GPS_ROLE_MB_ROVER) {
                CHECK_ARRAY(AP_GPS_UBLOX_CFG_List::config_MB_Rover_uart1)
            }
#endif
        } else {
            switch (portId) {
            case 2:
                CHECK_ARRAY(AP_GPS_UBLOX_CFG_List::config_common_uart1)
#if GPS_MOVING_BASELINE
                if (ubx_backend._has_dual_antenna_heading) {
                    CHECK_ARRAY(AP_GPS_UBLOX_CFG_List::config_DAHeading_uart1)
                } else if (ubx_backend.role == AP_GPS::GPS_ROLE_MB_BASE && !ubx_backend.mb_use_uart2()) {
                    CHECK_ARRAY(AP_GPS_UBLOX_CFG_List::config_MB_Base_uart1)
                } else if (ubx_backend.role == AP_GPS::GPS_ROLE_MB_BASE && ubx_backend.mb_use_uart2()) {
                    CHECK_ARRAY(AP_GPS_UBLOX_CFG_List::config_MB_Base_uart2)
                } else if (ubx_backend.role == AP_GPS::GPS_ROLE_MB_ROVER) {
                    CHECK_ARRAY(AP_GPS_UBLOX_CFG_List::config_MB_Rover_uart1)
                }
#endif
                break;
            case 3:
                CHECK_ARRAY(AP_GPS_UBLOX_CFG_List::config_common_uart2)
#if GPS_MOVING_BASELINE
                if (ubx_backend.role == AP_GPS::GPS_ROLE_MB_BASE) {
                    CHECK_ARRAY(AP_GPS_UBLOX_CFG_List::config_MB_Base_uart2)
                } else if (ubx_backend.role == AP_GPS::GPS_ROLE_MB_ROVER) {
                    CHECK_ARRAY(AP_GPS_UBLOX_CFG_List::config_MB_Rover_uart2)
                }
#endif
                break;
            default:
                break;
            }
        }
        // check runtime keys
        if (key_to_check == (uint32_t)ConfigKey::CFG_RATE_MEAS ||
            key_to_check == (uint32_t)ConfigKey::CFG_NAVSPG_DYNMODEL ||
            key_to_check == (uint32_t)ConfigKey::CFG_NAVSPG_INFIL_MINELEV ||
            key_to_check == (uint32_t)ConfigKey::CFG_SIGNAL_L5_HEALTH_OVRD ||
            key_to_check == (uint32_t)ConfigKey::CFG_MSGOUT_UBX_RXM_RAWX_UART1 ||
            key_to_check == (uint32_t)ConfigKey::CFG_MSGOUT_UBX_RXM_RAWX_UART2) {
            return true;
        }
        return false;
    }

    // Normal push path: push static arrays then runtime values
    if (module < Module::SINGLE_UART_LAST) {
        if (!_push_cfg_array(AP_GPS_UBLOX_CFG_List::config_common_uart, ARRAY_SIZE(AP_GPS_UBLOX_CFG_List::config_common_uart), item_index)) {
            return false;
        }
#if GPS_MOVING_BASELINE
        if (ubx_backend.role == AP_GPS::GPS_ROLE_MB_BASE) {
            if (!_push_cfg_array(AP_GPS_UBLOX_CFG_List::config_MB_Base_uart1, ARRAY_SIZE(AP_GPS_UBLOX_CFG_List::config_MB_Base_uart1), item_index)) {
                return false;
            }
        } else if (ubx_backend.role == AP_GPS::GPS_ROLE_MB_ROVER) {
            if (!_push_cfg_array(AP_GPS_UBLOX_CFG_List::config_MB_Rover_uart1, ARRAY_SIZE(AP_GPS_UBLOX_CFG_List::config_MB_Rover_uart1), item_index)) {
                return false;
            }
        }
#endif
    } else {
        switch (portId) {
        case 2: // UART1
            if (!_push_cfg_array(AP_GPS_UBLOX_CFG_List::config_common_uart1, ARRAY_SIZE(AP_GPS_UBLOX_CFG_List::config_common_uart1), item_index)) {
                return false;
            }
#if GPS_MOVING_BASELINE
            if (ubx_backend._has_dual_antenna_heading) {
                if (!_push_cfg_array(AP_GPS_UBLOX_CFG_List::config_DAHeading_uart1, ARRAY_SIZE(AP_GPS_UBLOX_CFG_List::config_DAHeading_uart1), item_index)) {
                    return false;
                }
            } else if (ubx_backend.role == AP_GPS::GPS_ROLE_MB_BASE && !ubx_backend.mb_use_uart2()) {
                if (!_push_cfg_array(AP_GPS_UBLOX_CFG_List::config_MB_Base_uart1, ARRAY_SIZE(AP_GPS_UBLOX_CFG_List::config_MB_Base_uart1), item_index)) {
                    return false;
                }
            } else if (ubx_backend.role == AP_GPS::GPS_ROLE_MB_BASE && ubx_backend.mb_use_uart2()) {
                if (!_push_cfg_array(AP_GPS_UBLOX_CFG_List::config_MB_Base_uart2, ARRAY_SIZE(AP_GPS_UBLOX_CFG_List::config_MB_Base_uart2), item_index)) {
                    return false;
                }
            } else if (ubx_backend.role == AP_GPS::GPS_ROLE_MB_ROVER) {
                if (!_push_cfg_array(AP_GPS_UBLOX_CFG_List::config_MB_Rover_uart1, ARRAY_SIZE(AP_GPS_UBLOX_CFG_List::config_MB_Rover_uart1), item_index)) {
                    return false;
                }
            }
#endif
            break;
        case 3: // UART2
            if (!_push_cfg_array(AP_GPS_UBLOX_CFG_List::config_common_uart2, ARRAY_SIZE(AP_GPS_UBLOX_CFG_List::config_common_uart2), item_index)) {
                return false;
            }
#if GPS_MOVING_BASELINE
            if (ubx_backend.role == AP_GPS::GPS_ROLE_MB_BASE) {
                if (!_push_cfg_array(AP_GPS_UBLOX_CFG_List::config_MB_Base_uart2, ARRAY_SIZE(AP_GPS_UBLOX_CFG_List::config_MB_Base_uart2), item_index)) {
                    return false;
                }
            } else if (ubx_backend.role == AP_GPS::GPS_ROLE_MB_ROVER) {
                if (!_push_cfg_array(AP_GPS_UBLOX_CFG_List::config_MB_Rover_uart2, ARRAY_SIZE(AP_GPS_UBLOX_CFG_List::config_MB_Rover_uart2), item_index)) {
                    return false;
                }
            }
#endif
            break;
        default:
            break;
        }
    }

    // Runtime-value entries
    PUSH_RUNTIME(CFG_RATE_MEAS, ubx_backend.params.rate_ms)
    PUSH_RUNTIME(CFG_NAVSPG_DYNMODEL, ubx_backend.gps._navfilter)

    if (ubx_backend.gps._min_elevation != -100) {
        PUSH_RUNTIME(CFG_NAVSPG_INFIL_MINELEV, ubx_backend.gps._min_elevation)
    }

    if (ubx_backend.gps.option_set(AP_GPS::GPSL5HealthOverride)) {
        PUSH_RUNTIME(CFG_SIGNAL_L5_HEALTH_OVRD, 1)
    }

    // Raw logging message configuration
    {
        const uint8_t raw_rate = ubx_backend.gps._raw_data;
        if (module < Module::SINGLE_UART_LAST) {
            PUSH_RUNTIME(CFG_MSGOUT_UBX_RXM_RAWX_UART1, raw_rate)
        } else {
            switch (portId) {
            case 2: // UART1
                PUSH_RUNTIME(CFG_MSGOUT_UBX_RXM_RAWX_UART1, raw_rate)
                PUSH_RUNTIME(CFG_MSGOUT_UBX_RXM_RAWX_UART2, 0)
                break;
            case 3: // UART2
                PUSH_RUNTIME(CFG_MSGOUT_UBX_RXM_RAWX_UART2, raw_rate)
                PUSH_RUNTIME(CFG_MSGOUT_UBX_RXM_RAWX_UART1, 0)
                break;
            default:
                break;
            }
        }
    }

    // Mark complete
    _common_cfg_fetch_index = item_index;
    Debug("Common config list initialization complete: %u items, %u bytes",
        item_index, (unsigned)_common_cfg.get_size());

    #undef CHECK_ARRAY
    #undef PUSH_RUNTIME
    return false;
}

// Request configuration keys from packed buffer starting from _common_cfg_verified_offset
// Extracts keys using get_key_at_offset and sends VALGET request for next batch
bool AP_GPS_UBLOX_CFGv2::_request_common_cfg()
{
    if (_common_cfg.get_size() == 0) {
        Debug("No config to request");
        return false;
    }

    // Build VALGET message with keys from packed buffer starting at verified offset
    struct PACKED {
        AP_GPS_UBLOX::ubx_cfg_valget msg;
        uint32_t keys[COMMON_CFG_BUFFER_SIZE/5]; // max keys we should fit
    } valget_msg;

    valget_msg.msg.version = 0;
    valget_msg.msg.layers = 0; // RAM layer
    valget_msg.msg.position = 0;

    // Extract all keys from current _common_cfg buffer
    uint16_t key_count = 0;
    uint16_t offset = 0;
    ConfigKey key;

    while (offset < _common_cfg.get_size() && key_count < ARRAY_SIZE(valget_msg.keys)) {
        if (!_common_cfg.get_key_at_offset(offset, key)) {
            Debug("invalid or truncated config at offset %u", offset);
            break; // invalid or truncated
        }
        valget_msg.keys[key_count++] = (uint32_t)key;
    }

    if (key_count == 0) {
        Debug("No config keys in buffer");
        return false;
    }

    size_t msg_size = sizeof(valget_msg.msg) + (key_count * sizeof(uint32_t));

    if (ubx_backend.port->txspace() < (uint16_t)(sizeof(AP_GPS_UBLOX::ubx_header) + msg_size + 2)) {
        return false;
    }

    Debug("Requesting %u config keys", key_count);
    return ubx_backend._send_message(AP_GPS_UBLOX::CLASS_CFG, AP_GPS_UBLOX::MSG_CFG_VALGET, &valget_msg, msg_size);
}

// Parse common config from VALGET response
// Compares received value against expected value in _common_cfg
// Adds mismatched key-value pairs to _common_cfg_to_set
void AP_GPS_UBLOX_CFGv2::_parse_common_cfg(ConfigKey key, uint64_t value, uint8_t value_len)
{
    // Get expected value from packed config
    uint64_t expected_value = 0;
    if (!_common_cfg.get(key, expected_value)) {
        return;
    }

    // Compare received value with expected value
    if (memcmp(&value, &expected_value, value_len) != 0) {
        Debug("Config mismatch for key 0x%08x: got 0x%llx, expected 0x%llx",
              (unsigned)key, (unsigned long long)value, (unsigned long long)expected_value);

        // Add expected value to the "to set" buffer
        // push() already handles size inference from the key
        _common_cfg_to_set.push(key, expected_value);

        // Values don't match, need to send VALSET
        curr_state = States::SET_COMMON_CONFIG;
    }
}

// Set common config by sending VALSET with mismatched key-value pairs from _common_cfg_to_set
bool AP_GPS_UBLOX_CFGv2::set_common_cfg()
{
    if (_common_cfg_to_set.get_size() == 0) {
        Debug("No config mismatches to set");
        return false;
    }

    if (_single_key_valset) {
        // send one key-value pair at a time
        ConfigKey key;
        uint16_t start = _valset_send_offset;
        if (!_common_cfg_to_set.get_key_at_offset(_valset_send_offset, key)) {
            // done sending all keys
            _valset_send_offset = 0;
            return true;
        }
        uint16_t entry_size = _valset_send_offset - start;
        Debug("Setting single key 0x%08lx", (unsigned long)key);
        return (_send_valset_bytes(_common_cfg_to_set.get() + start, entry_size, (ConfigLayer)(1U<<CFG_LAYER_RAM)) &&
        _send_valset_bytes(_common_cfg_to_set.get() + start, entry_size, (ConfigLayer)(1U<<CFG_LAYER_FLASH)) && 
        _send_valset_bytes(_common_cfg_to_set.get() + start, entry_size, (ConfigLayer)(1U<<CFG_LAYER_BBR)));
    }

    // Send VALSET with all mismatched key-value pairs
    const uint8_t *bytes = _common_cfg_to_set.get();
    const uint16_t size = (uint16_t)_common_cfg_to_set.get_size();

    Debug("Setting %u bytes of config", size);
    return _send_valset_bytes(bytes, size, (ConfigLayer)CFG_LAYER_ALL);
}

void AP_GPS_UBLOX_CFGv2::handle_cfg_ack(uint8_t msg_id)
{
    switch (msg_id) {
        case AP_GPS_UBLOX::MSG_CFG_VALDEL:
            if (curr_state == States::RESET_MODULE) {
                GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "GPS %u: CFG-VALDEL acknowledged, resetting module",
                      unsigned(ubx_backend.state.instance) + 1);
                // Send controlled software reset
                _send_reset(0x0000, AP_GPS_UBLOX::RESET_SW_CONTROLLED);
                // move back to SERIAL ONLY Config and transition to IDENTIFY_MODULE
                _module_reset[ubx_backend.state.instance] = true;
                curr_state = States::IDENTIFY_MODULE;
                _last_request_time = AP_HAL::millis();
            }
            break;
        default:
            break;
    }
}

void AP_GPS_UBLOX_CFGv2::handle_cfg_nack(uint8_t msg_id)
{
    switch (msg_id) {
        case AP_GPS_UBLOX::MSG_CFG_VALGET:
            if (curr_state == States::RESET_MODULE) {
                if (fetch_config_layer == ConfigLayer::CFG_LAYER_BBR) {
                    // try FLASH layer
                    GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "GPS %u: CFG-VALGET NACK for BBR, trying FLASH",
                          unsigned(ubx_backend.state.instance) + 1);
                    fetch_config_layer = ConfigLayer::CFG_LAYER_FLASH;
                    _valget_position = 0;
                    fetch_all_config();
                } else if (!_is_reset_required) {
                    // FLASH layer also not supported, skip reset check
                    GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "GPS %u: CFG-VALGET NACK for FLASH, skipping reset check",
                          unsigned(ubx_backend.state.instance) + 1);
                    curr_state = States::IDENTIFY_MODULE;
                    _module_reset[ubx_backend.state.instance] = true;
                    _last_request_time = 0; // immediate next state
                }
            }
            break;
        case AP_GPS_UBLOX::MSG_CFG_VALSET:
            if (curr_state == States::IDENTIFY_SIGNALS || curr_state == States::CONFIGURE_GNSS) {
                // the receiver won't take the requested constellations.
                // Try once more without the flash layer, which a
                // receiver without flash may refuse; setting them one
                // at a time would apply only some.  The same NAK can be
                // seen more than once, so this depends only on what it
                // is a NAK of
                if (_gnss_cfg_skip_flash) {
                    _gnss_cfg_rejected = true;
                } else {
                    _gnss_cfg_retry_without_flash = true;
                }
                break;
            }
            // VALSET failed, fall back to single-key mode
            if (!_single_key_valset) {
                _single_key_valset = true;
                _valset_send_offset = 0;
                GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "GPS %u: VALSET NACK, falling back to single key setting",
                      unsigned(ubx_backend.state.instance) + 1);
            }
            break;
        default:
            break;
    }
}

bool AP_GPS_UBLOX_CFGv2::fetch_all_config()
{
    // request all config by sending VALGET with key=0xFFFFFFFF
    struct PACKED {
        AP_GPS_UBLOX::ubx_cfg_valget msg;
        uint32_t key;
    } msg {};
    if (ubx_backend.port->txspace() < 2*((uint16_t)(sizeof(AP_GPS_UBLOX::ubx_header)+sizeof(msg)+2))) {
        return false;
    }

    // don't send if a VALGET is already in progress
    if (_valget_in_progress) {
        return false;
    }

    msg.msg.version = 0;
    msg.msg.layers = fetch_config_layer;
    msg.msg.position = _valget_position;
    msg.key = 0x0FFF0000; // all keys
    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "GPS %u: Requesting all config (%s) pos=%u", unsigned(ubx_backend.state.instance) + 1,
          (fetch_config_layer == ConfigLayer::CFG_LAYER_FLASH) ? "FLASH" : "BBR", _valget_position);
    return ubx_backend._send_message(AP_GPS_UBLOX::CLASS_CFG, AP_GPS_UBLOX::MSG_CFG_VALGET, &msg, sizeof(msg));
}

bool AP_GPS_UBLOX_CFGv2::delete_and_reset_config()
{
    static constexpr struct PACKED {
        AP_GPS_UBLOX::ubx_cfg_valdel msg;
        uint32_t key;
    } valdel_all = {
        .msg = {
            .version = 0x01,
            .layers = (1U<<CFG_LAYER_BBR) | (1U<<CFG_LAYER_FLASH),
            .transaction = 0x00,
            .reserved0 = 0x00
        },
        .key = 0x0FFF0000 // all keys
    };

    if (ubx_backend.port->txspace() < (uint16_t)(sizeof(AP_GPS_UBLOX::ubx_header) + sizeof(valdel_all) + 2)) {
        return false;
    }

    GCS_SEND_TEXT(MAV_SEVERITY_WARNING,
                  "GPS %u: Deleting all config and resetting",
                  unsigned(ubx_backend.state.instance) + 1);

    return ubx_backend._send_message(AP_GPS_UBLOX::CLASS_CFG,
                                     AP_GPS_UBLOX::MSG_CFG_VALDEL,
                                     &valdel_all,
                                     sizeof(valdel_all));
}

bool AP_GPS_UBLOX_CFGv2::_send_reset(uint16_t navBbrMask, uint8_t resetMode)
{
    AP_GPS_UBLOX::ubx_cfg_rst rst = {
        .navBbrMask = navBbrMask,
        .resetMode = resetMode,
        .reserved0 = 0
    };

    if (ubx_backend.port->txspace() < (uint16_t)(sizeof(AP_GPS_UBLOX::ubx_header) + sizeof(rst) + 2)) {
        return false;
    }

    Debug("GPS %d: Sending reset: navBbrMask=0x%04x resetMode=0x%02x",
          ubx_backend.state.instance + 1,
          navBbrMask,
          resetMode);

    return ubx_backend._send_message(AP_GPS_UBLOX::CLASS_CFG,
                                     AP_GPS_UBLOX::MSG_CFG_RST,
                                     &rst,
                                     sizeof(rst));
}

bool AP_GPS_UBLOX_CFGv2::using_legacy_config() const
{
    // if legacy config is supported and ForceUBXConfigV2 option is not set, use legacy config
    return ubx_backend._legacy_cfg_supported && !ubx_backend.gps.option_set(AP_GPS::DriverOptions::ForceUBXConfigV2);
}

bool AP_GPS_UBLOX_CFGv2::skip_cfgv2() const
{
    return (using_legacy_config() && (curr_state > States::RESET_MODULE)) || 
           (ubx_backend.gps._auto_config == AP_GPS::GPS_AUTO_CONFIG_DISABLE);
}

// Push raw value for a key (length is inferred from key's size bits)
bool AP_GPS_UBLOX_CFGv2::UBXPackedCfg::push(ConfigKey key, uint64_t value)
{
    Debug("GPS: try packed push key 0x%08lx value 0x%llx", (unsigned long)key, (unsigned long long)value);
    size_t len = config_key_size(key);
    if (_size + sizeof(key) + len > _capacity) {
        Debug("GPS: packed push failed, not enough space");
        return false;
    }
    size_t index = _size;

    append_value_le(_buf, index, (uint32_t)key, sizeof(uint32_t));
    append_value_le(_buf, index, value, len);
    Debug("GPS: packed push succeeded, new size %u", (unsigned)index);
    _size = index;
    return true;
}

void AP_GPS_UBLOX_CFGv2::UBXPackedCfg::reset() {
    Debug("GPS: packed config reset");
    _size = 0;
}

#endif
