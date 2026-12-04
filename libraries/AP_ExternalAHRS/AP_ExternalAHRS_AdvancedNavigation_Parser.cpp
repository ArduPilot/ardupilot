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

#define AP_MATH_ALLOW_DOUBLE_FUNCTIONS 1

#include "AP_ExternalAHRS_config.h"

#if AP_EXTERNAL_AHRS_ADVANCEDNAVIGATION_ENABLED

#include "AP_ExternalAHRS_AdvancedNavigation_Parser.h"
#include <AP_GPS/AP_GPS.h> // for UNIX_OFFSET_MSEC

Location AP_ExternalAHRS_AdvancedNavigation_Parser::location_from_llh(double lat_rad, double lng_rad, double height_m, float geoid_height)
{
    return Location{(int32_t)(lat_rad * RAD_TO_DEG_DOUBLE * 1.0e7),
                    (int32_t)(lng_rad * RAD_TO_DEG_DOUBLE * 1.0e7),
                    (int32_t)((height_m - geoid_height) * 1.0e2),
                    Location::AltFrame::ABSOLUTE};
}

void AP_ExternalAHRS_AdvancedNavigation_Parser::RawGnss::get_gps_message(AP_ExternalAHRS::gps_data_message_t &packet, float geoid_height) const
{
    // UNIX_OFFSET_MSEC includes the GPS leap seconds
    const uint64_t unix_ms = uint64_t(unix_time) * AP_MSEC_PER_SEC + unix_microseconds / 1000U;
    if (time_valid() && unix_ms >= UNIX_OFFSET_MSEC) {
        const uint64_t gps_ms = unix_ms - UNIX_OFFSET_MSEC;
        packet.gps_week = uint16_t(gps_ms / AP_MSEC_PER_WEEK);
        packet.ms_tow = uint32_t(gps_ms % AP_MSEC_PER_WEEK);
    }

    // without a fix some receivers report infinite accuracies, which AP_GPS can't use
    if (!fix_valid()) {
        packet.fix_type = AP_GPS_FixType::NONE;
        return;
    }

    packet.fix_type = get_ap_fix_type();
    packet.horizontal_pos_accuracy = get_horizontal_position_accuracy();
    packet.vertical_pos_accuracy = get_vertical_position_accuracy();

    packet.ned_vel_north = velocity_ned[0];
    packet.ned_vel_east = velocity_ned[1];
    packet.ned_vel_down = velocity_ned[2];

    const Location loc = get_location(geoid_height);

    packet.latitude = loc.lat;
    packet.longitude = loc.lng;
    packet.msl_altitude = loc.alt;
}

uint8_t AP_ExternalAHRS_AdvancedNavigation_Parser::get_payload_size(PacketId id)
{
    switch (id) {
    case PacketId::ACKNOWLEDGE_ID:
        return sizeof(Acknowledge);
    case PacketId::DEVICE_INFORMATION_ID:
        return sizeof(DeviceInfo);
    case PacketId::SYSTEM_STATE_ID:
        return sizeof(SystemState);
    case PacketId::VELOCITY_STANDARD_DEVIATION_ID:
        return sizeof(VelocityStandardDeviation);
    case PacketId::RAW_SENSORS_ID:
        return sizeof(RawSensors);
    case PacketId::RAW_GNSS_ID:
        return sizeof(RawGnss);
    case PacketId::SATELLITES_ID:
        return sizeof(Satellites);
    case PacketId::GEOID_HEIGHT_ID:
        return sizeof(GeoidHeight);
    default:
        return MAXIMUM_PACKET_SIZE;
    }
}

AP_ExternalAHRS_AdvancedNavigation_Parser::RawGnss::GnssFixType AP_ExternalAHRS_AdvancedNavigation_Parser::get_filter_fix_type(uint16_t filter_status)
{
    const uint16_t fix = (filter_status & uint16_t(SystemState::FilterStatusFlags::GNSS_FIX_TYPE_MASK)) >> SystemState::GNSS_FIX_TYPE_SHIFT;
    return RawGnss::GnssFixType(fix);
}

const char *AP_ExternalAHRS_AdvancedNavigation_Parser::get_device_name(DeviceId id)
{
    switch (id) {
    case DeviceId::UNINITIALISED:
        return "Uninitialised Device ID";
    case DeviceId::SPATIAL:
        return "Spatial";
    case DeviceId::SPATIAL_FOG:
        return "Spatial FOG";
    case DeviceId::SPATIAL_DUAL:
        return "Spatial Dual";
    case DeviceId::AIR_DATA_UNIT:
        return "Air Data Unit";
    case DeviceId::AIR_DATA_UNIT_V2:
        return "Air Data Unit";
    case DeviceId::SPATIAL_FOG_DUAL:
        return "Spatial FOG Dual";
    case DeviceId::MOTUS:
        return "Motus";
    case DeviceId::CERTUS:
        return "Certus";
    case DeviceId::BOREAS_D90:
        return "Boreas D90";
    case DeviceId::BOREAS_D70:
        return "Boreas D70";
    case DeviceId::BOREAS_A90:
        return "Boreas A90";
    case DeviceId::BOREAS_A70:
        return "Boreas A70";
    case DeviceId::BOREAS_D50:
        return "Boreas D50";
    case DeviceId::BOREAS_A50:
        return "Boreas A50";
    case DeviceId::CERTUS_MINI_A20:
        return "Certus Mini A";
    case DeviceId::CERTUS_MINI_N20:
        return "Certus Mini N";
    case DeviceId::CERTUS_MINI_D20:
        return "Certus Mini D";
    default:
        return "Unknown Device ID";
    }
}

const char *AP_ExternalAHRS_AdvancedNavigation_Parser::get_acknowledge_result_name(Acknowledge::Result result)
{
    switch (result) {
    case Acknowledge::Result::SUCCESS:
        return "Success";
    case Acknowledge::Result::CRC_ERROR:
        return "CRC error";
    case Acknowledge::Result::PACKET_SIZE_ERROR:
        return "Packet size error";
    case Acknowledge::Result::RANGE_ERROR:
        return "Range error";
    case Acknowledge::Result::SYSTEM_FLASH_ERROR:
        return "Flash error";
    case Acknowledge::Result::SYSTEM_NOT_READY:
        return "Not ready";
    case Acknowledge::Result::UNKNOWN_PACKET:
        return "Unknown packet";
    case Acknowledge::Result::MODE_ERROR:
        return "Mode error";
    }
    return "Unknown error";
}

void AP_ExternalAHRS_AdvancedNavigation_Parser::compact()
{
    if (_offset > 0) {
        memmove(&_buffer[0], &_buffer[_offset], _buffer_length - _offset);
        _buffer_length -= _offset;
        _offset = 0;
    }
}

uint16_t AP_ExternalAHRS_AdvancedNavigation_Parser::load(const uint8_t *data, uint16_t length)
{
    compact();

    length = MIN(length, uint16_t(sizeof(_buffer) - _buffer_length));
    memcpy(&_buffer[_buffer_length], data, length);
    _buffer_length += length;

    return length;
}

// returns the number of bytes loaded
ssize_t AP_ExternalAHRS_AdvancedNavigation_Parser::read(AP_HAL::UARTDriver *uart)
{
    if (uart == nullptr) {
        return -1;
    }

    compact();

    if (uart->available() <= 0) {
        return 0;
    }

    const ssize_t bytes = uart->read(&_buffer[_buffer_length], sizeof(_buffer) - _buffer_length);
    if (bytes <= 0) {
        return bytes;
    }

    _buffer_length += bytes;

    return bytes;
}

// parse the next packet in the buffer, discarding any noise before it
// returns nullptr when the buffer holds no complete packet, which is normal:
// it may hold only part of a packet
const AP_ExternalAHRS_AdvancedNavigation_Parser::Packet *AP_ExternalAHRS_AdvancedNavigation_Parser::parse()
{
    uint16_t offset = _offset;
    const Packet *packet = nullptr;

    PacketHeader header;

    // Iterate through buffer until no more headers could be in buffer
    while (offset + sizeof(PacketHeader) <= _buffer_length) {
        memcpy(&header, &_buffer[offset], sizeof(PacketHeader));

        if (!header.check_lrc()) {
            offset++;
            continue;
        }

        const uint16_t packet_size = sizeof(PacketHeader) + header.length;
        if (offset + packet_size > _buffer_length) {
            // wait for the rest of the packet
            break;
        }

        if (header.check_crc(_buffer, sizeof(_buffer), offset + sizeof(PacketHeader))) {
            _packet.load(&_buffer[offset], packet_size);
            packet = &_packet;
            offset += packet_size;
            break;
        }

        // invalid packet for the given header
        offset++;
    }

    _offset = offset;

    return packet;
}

#endif // AP_EXTERNAL_AHRS_ADVANCEDNAVIGATION_ENABLED
