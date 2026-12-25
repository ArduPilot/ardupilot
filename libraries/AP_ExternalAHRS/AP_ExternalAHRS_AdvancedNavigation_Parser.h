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
/*
   Advanced Navigation Packet Protocol (ANPP) packet definitions and parser

   Kept separate from the driver state so that it can be unit tested.

   Advanced Navigation packet Protocol (ANPP): https://docs.advancednavigation.com/certus/ANPP/Advanced%20Navigation%20Packet.htm
*/

#pragma once

#include "AP_ExternalAHRS_config.h"

#if AP_EXTERNAL_AHRS_ADVANCEDNAVIGATION_ENABLED

#include "AP_ExternalAHRS.h"
#include <AP_Math/AP_Math.h>

class AP_ExternalAHRS_AdvancedNavigation_Parser
{
public:
    static constexpr unsigned MAXIMUM_PACKET_SIZE = 255;

    /*
      Advanced Navigation Packet Protocol Packet Identifiers used by the driver

      https://docs.advancednavigation.com/certus/ANPP/Advanced%20Navigation%20Packet.htm
    */
    enum class PacketId : uint8_t {
        ACKNOWLEDGE_ID = 0,
        REQUEST_ID = 1,
        DEVICE_INFORMATION_ID = 3,
        SYSTEM_STATE_ID = 20,
        VELOCITY_STANDARD_DEVIATION_ID = 25,
        RAW_SENSORS_ID = 28,
        RAW_GNSS_ID = 29,
        SATELLITES_ID = 30,
        GEOID_HEIGHT_ID = 54,
        PACKET_TIMER_PERIOD_ID = 180,
        PACKET_PERIODS_ID = 181,
    };

    /*
        Advanced Navigation Packet Protocol (ANPP) Header

        https://docs.advancednavigation.com/certus/ANPP/AboutPacket.htm
    */
    struct PACKED PacketHeader {
        uint8_t lrc;    // Header LRC (Longitudinal Redundancy Check)
        uint8_t id;     // Packet ID
        uint8_t length; // Packet Length
        uint16_t crc;   // Packet CRC (CRC16-CCITT)

        uint8_t calculate_lrc() const
        {
            // LRC = ((PacketID + PacketLength + crc0 + crc1) ^ 0xFF) + 1
            return ((id + length + uint8_t(crc) + uint8_t(crc >> 8)) ^ 0xFF) + 1;
        }

        bool check_lrc() const
        {
            return lrc == calculate_lrc();
        }

        bool check_crc(const uint8_t *buffer, size_t size, uint16_t index) const
        {
            if (index + length > size) {
                // the payload is not wholly within the buffer
                return false;
            }

            // Packet CRC is a CRC16-CCITT with a starting value of 0xFFFF
            return crc == crc16_ccitt(&buffer[index], length, 0xFFFF);
        }

        void update(uint8_t header_id, uint8_t payload_length, const uint8_t *payload)
        {
            length = payload_length;

            crc = crc16_ccitt(payload, payload_length, 0xFFFF);
            id = header_id;

            lrc = calculate_lrc();
        }
    };

    /*
        ANPP Acknowledge Packet (0)

        https://docs.advancednavigation.com/certus/ANPP/SystemPackets.htm#Acknowledge_Packet
    */
    struct PACKED Acknowledge {
        enum class Result : uint8_t {
            SUCCESS = 0,
            CRC_ERROR = 1,
            PACKET_SIZE_ERROR = 2,
            RANGE_ERROR = 3,
            SYSTEM_FLASH_ERROR = 4,
            SYSTEM_NOT_READY = 5,
            UNKNOWN_PACKET = 6,
            MODE_ERROR = 7,
        };

        PacketId id_acknowledged; // packet id being acknowledged
        uint16_t crc_acknowledged;   // crc of packet being acknowledged
        Result result;               // acknowledgement result
    };

    /*
        ANPP Device Information Packet (3)

        https://docs.advancednavigation.com/certus/ANPP/SystemPackets.htm#Device_Information_Packet
    */
    enum class DeviceId : uint32_t {
        UNINITIALISED = 0,
        SPATIAL = 1,
        SPATIAL_FOG = 4,
        SPATIAL_DUAL = 5,
        AIR_DATA_UNIT = 13,
        SPATIAL_FOG_DUAL = 16,
        MOTUS = 17,
        CERTUS = 26,
        BOREAS_D90 = 28,
        BOREAS_D70 = 41,
        BOREAS_A90 = 43,
        BOREAS_A70 = 44,
        CERTUS_MINI_A20 = 49,
        CERTUS_MINI_N20 = 50,
        CERTUS_MINI_D20 = 51,
        BOREAS_D50 = 54,
        BOREAS_A50 = 56,
        AIR_DATA_UNIT_V2 = 69,
    };

    struct PACKED DeviceInfo {
        uint32_t software_version;
        DeviceId device_id;
        uint32_t hardware_revision;
        uint32_t serial_1;
        uint32_t serial_2;
        uint32_t serial_3;
    };

    /*
        ANPP System State Packet (20)

        Provides the EKF output of the vehicle state

        Vector members are deliberately declared as raw arrays rather than Vector3f or
        Vector3d: those are non-POD, so gcc drops the packed attribute for the whole
        struct and the wire layout no longer matches ANPP. Accessors below hand out
        Vector3f/Vector3d instead.

        https://docs.advancednavigation.com/certus/ANPP/SystemStatePacket.htm
    */
    struct PACKED SystemState {
        uint16_t system_status;
        uint16_t filter_status;
        uint32_t unix_time_seconds;
        uint32_t microseconds;
        double llh[3];                   // rad,rad,m
        float velocity_ned[3];           // m/s
        float body_acceleration[3];      // m/s/s
        float g_force;                   // g's
        float rph[3];                    // rad
        float angular_velocity[3];       // rad/s
        float llh_standard_deviation[3]; // m

        enum class SystemStatusFlags : uint16_t {
            SYSTEM_FAILURE = 1 << 0,
            ACCELEROMETER_SENSOR_FAILURE = 1 << 1,
            GYROSCOPE_SENSOR_FAILURE = 1 << 2,
            MAGNETOMETER_SENSOR_FAILURE = 1 << 3,
            PRESSURE_SENSOR_FAILURE = 1 << 4,
            GNSS_FAILURE = 1 << 5,
            ACCELEROMETER_OVER_RANGE = 1 << 6,
            GYROSCOPE_OVER_RANGE = 1 << 7,
            MAGNETOMETER_OVER_RANGE = 1 << 8,
            PRESSURE_OVER_RANGE = 1 << 9,
            MINIMUM_TEMPERATURE_ALARM = 1 << 10,
            MAXIMUM_TEMPERATURE_ALARM = 1 << 11,
            LOW_VOLTAGE_ALARM = 1 << 12,
            HIGH_VOLTAGE_ALARM = 1 << 13,
            GNSS_ANTENNA_FAULT = 1 << 14,
            SERIAL_PORT_OVERFLOW_ALARM = 1 << 15,
        };

        enum class FilterStatusFlags : uint16_t {
            ORIENTATION_FILTER_INITIALISED = 1 << 0,
            INS_FILTER_INITIALISED = 1 << 1,
            HEADING_INITIALISED = 1 << 2,
            UTC_TIME_INITIALISED = 1 << 3,

            // Bits 4,5,6 = gnss_fix_type (3-bit field)
            GNSS_FIX_TYPE_MASK = 0x0070, // bits 4-6

            EVENT1_FLAG = 1 << 7,
            EVENT2_FLAG = 1 << 8,
            INTERNAL_GNSS_ENABLED = 1 << 9,
            DUAL_ANTENNA_HEADING_ACTIVE = 1 << 10,
            VELOCITY_HEADING_ENABLED = 1 << 11,
            ATMOSPHERIC_ALTITUDE_ENABLED = 1 << 12,
            EXTERNAL_POSITION_ACTIVE = 1 << 13,
            EXTERNAL_VELOCITY_ACTIVE = 1 << 14,
            EXTERNAL_HEADING_ACTIVE = 1 << 15,
        };
        static constexpr uint8_t GNSS_FIX_TYPE_SHIFT = 4;

        bool orientation_valid() const
        {
            return all_finite(rph);
        }

        bool velocity_valid() const
        {
            return all_finite(velocity_ned);
        }

        bool position_valid() const
        {
            return all_finite(llh);
        }

        Vector3f get_velocity() const
        {
            return Vector3f{velocity_ned[0], velocity_ned[1], velocity_ned[2]};
        }

        // geoid_height converts the reported ellipsoid height to mean sea level height
        Location get_location(float geoid_height) const
        {
            return location_from_llh(llh[0], llh[1], llh[2], geoid_height);
        }

        float get_horizontal_position_accuracy() const
        {
            return Vector2f{llh_standard_deviation[0], llh_standard_deviation[1]}.length();
        }

        float get_vertical_position_accuracy() const
        {
            return llh_standard_deviation[2];
        }
    };

    /*
        ANPP Velocity Standard Deviation Packet (25)

        https://docs.advancednavigation.com/certus/ANPP/VelocityStdDevPacket.htm
    */
    struct PACKED VelocityStandardDeviation {
        float sd[3]; // VED error (m/s)

        bool is_valid() const
        {
            return all_finite(sd);
        }

        Vector3f get_sd() const
        {
            return Vector3f{sd[0], sd[1], sd[2]};
        }

        float get_horizontal_velocity_accuracy() const
        {
            return Vector2f{sd[0], sd[1]}.length();
        }
    };

    /*
        ANPP Raw Sensors Packet (28)

        https://docs.advancednavigation.com/certus/ANPP/RawSensorsPacket.htm
    */
    struct PACKED RawSensors {
        float accelerometers[3];    // m/s/s
        float gyroscopes[3];        // rad/s
        float magnetometers[3];     // mGauss
        float imu_temperature;      // degC
        float pressure;             // Pascals
        float pressure_temperature; // degC

        // each sensor is checked on its own, as they become available at
        // different times after a restart
        bool imu_valid() const
        {
            return all_finite(accelerometers) && all_finite(gyroscopes) && isfinite(imu_temperature);
        }

        bool mag_valid() const
        {
            return all_finite(magnetometers);
        }

        bool baro_valid() const
        {
            return isfinite(pressure) && isfinite(pressure_temperature);
        }

        Vector3f get_accel() const
        {
            return Vector3f{accelerometers[0], accelerometers[1], accelerometers[2]};
        }

        Vector3f get_gyro() const
        {
            return Vector3f{gyroscopes[0], gyroscopes[1], gyroscopes[2]};
        }

        Vector3f get_mag() const
        {
            return Vector3f{magnetometers[0], magnetometers[1], magnetometers[2]};
        }
    };

    /*
        ANPP Satellites Packet (30)

        https://docs.advancednavigation.com/certus/ANPP/SatellitesPacket.htm
     */
    struct PACKED Satellites {
        float hdop;
        float vdop;
        uint8_t gps_satellites;
        uint8_t glonass_satellites;
        uint8_t beidou_satellites;
        uint8_t galileo_satellites;
        uint8_t sbas_satellites;

        uint8_t get_satellite_count() const
        {
            return beidou_satellites + galileo_satellites + glonass_satellites + gps_satellites + sbas_satellites;
        }
    };

    /*
        ANPP Raw GNSS Packet

        The raw data provided from the GNSS receiver.
            - Position not corrected for antenna position offset
            - Velocity not corrected for antenna lever arm offset

        https://docs.advancednavigation.com/certus/ANPP/RawGNSSPacket.htm
    */
    struct PACKED RawGnss {
        uint32_t unix_time;
        uint32_t unix_microseconds;
        double llh[3];                   // rad,rad,m
        float velocity_ned[3];           // m/s
        float llh_standard_deviation[3]; // m
        float tilt;                      // rad
        float yaw;
        float tilt_sd;
        float yaw_sd;
        uint16_t status;

        enum class GnssStatusFlags : uint16_t {
            GNSS_FIX_TYPE_MASK = 0x0007,          // 3 bits (fix_type)
            GNSS_VELOCITY_VALID = 1 << 3,         // 1 bit (velocity_valid)
            GNSS_TIME_VALID = 1 << 4,             // 1 bit (time_valid)
            GNSS_EXTERNAL_GNSS = 1 << 5,          // 1 bit (external_gnss)
            GNSS_TILT_VALID = 1 << 6,             // 1 bit (tilt_valid)
            GNSS_HEADING_VALID = 1 << 7,          // 1 bit (heading_valid)
            GNSS_FLOATING_HEADING = 1 << 8,       // 1 bit (floating_heading)
            GNSS_RECEIVER_NUMBER = 1 << 9,        // 1 bit (receiver_number), GNSS Compass only
            GNSS_ANTENNA1_DISCONNECTED = 1 << 10, // 1 bit (antenna1_disconnected)
            GNSS_ANTENNA2_DISCONNECTED = 1 << 11, // 1 bit (antenna2_disconnected)
            GNSS_ANTENNA1_SHORT = 1 << 12,        // 1 bit (antenna1_short)
            GNSS_ANTENNA2_SHORT = 1 << 13,        // 1 bit (antenna2_short)
            GNSS_RECEIVER1_FAILURE = 1 << 14,     // 1 bit (gnss1_failure)
            GNSS_RECEIVER2_FAILURE = 1 << 15,     // 1 bit (gnss2_failure)
        };

        enum class GnssFixType : uint8_t {
            NONE,
            FIX_2D,
            FIX_3D,
            SBAS,
            DGPS,
            OMNISTAR,
            RTK_FLOAT,
            RTK_FIXED,
        };

        GnssFixType get_fix_type() const
        {
            return GnssFixType(status & uint16_t(GnssStatusFlags::GNSS_FIX_TYPE_MASK));
        }

        AP_GPS_FixType get_ap_fix_type() const
        {
            switch (get_fix_type()) {
            case RawGnss::GnssFixType::NONE:
                return AP_GPS_FixType::NONE;
            case RawGnss::GnssFixType::FIX_2D:
                return AP_GPS_FixType::FIX_2D;
            case RawGnss::GnssFixType::FIX_3D:
                return AP_GPS_FixType::FIX_3D;
            case RawGnss::GnssFixType::SBAS:
            case RawGnss::GnssFixType::DGPS:
            case RawGnss::GnssFixType::OMNISTAR:
                return AP_GPS_FixType::DGPS;
            case RawGnss::GnssFixType::RTK_FLOAT:
                return AP_GPS_FixType::RTK_FLOAT;
            case RawGnss::GnssFixType::RTK_FIXED:
                return AP_GPS_FixType::RTK_FIXED;
            default:
                return AP_GPS_FixType::NONE;
            }
        }

        // AP_GPS treats the velocity and accuracies as always present, so a fix
        // without them can't be passed on
        bool fix_valid() const
        {
            return position_valid() && velocity_valid() && all_finite(llh_standard_deviation);
        }

        bool position_valid() const
        {
            return all_finite(llh);
        }

        bool velocity_valid() const
        {
            return (status & uint16_t(GnssStatusFlags::GNSS_VELOCITY_VALID)) && all_finite(velocity_ned);
        }

        bool time_valid() const
        {
            return status & uint16_t(GnssStatusFlags::GNSS_TIME_VALID);
        }

        Vector3f get_velocity() const
        {
            return Vector3f{velocity_ned[0], velocity_ned[1], velocity_ned[2]};
        }

        // geoid_height converts the reported ellipsoid height to mean sea level height
        Location get_location(float geoid_height) const
        {
            return location_from_llh(llh[0], llh[1], llh[2], geoid_height);
        }

        // fills the fields of the GPS message that come from this packet
        void get_gps_message(AP_ExternalAHRS::gps_data_message_t &packet, float geoid_height) const;

        bool has_yaw() const
        {
            return (status & uint16_t(GnssStatusFlags::GNSS_HEADING_VALID)) && isfinite(yaw) && isfinite(yaw_sd);
        }

        float get_horizontal_position_accuracy() const
        {
            return Vector2f{llh_standard_deviation[0], llh_standard_deviation[1]}.length();
        }

        float get_vertical_position_accuracy() const
        {
            return llh_standard_deviation[2];
        }
    };

    /*
        ANPP Geoid Height Packet (54)

        Height of the geoid above the WGS84 ellipsoid at the current location.
        Used to convert the EKF's ellipsoid height to mean sea level height.

        https://docs.advancednavigation.com/certus/ANPP/GeoidHeightPacket.htm
    */
    struct PACKED GeoidHeight {
        float geoid_height; // m

        bool is_valid() const
        {
            return isfinite(geoid_height);
        }
    };

    /*
        ANPP Packet Timer Period Packet

        https://docs.advancednavigation.com/certus/ANPP/PacketTimerPeriodPackets.htm
    */
    struct PACKED PacketTimerPeriod {
        uint8_t permanent;
        uint8_t utc_synchronisation;
        uint16_t timer_period_us;
    };

    /*
        ANPP Packets Period Packet

        Configure the packets to be send via the current communication channel.

        https://docs.advancednavigation.com/certus/ANPP/PacketsPeriodPacket.htm#Packets_Period_Packet
    */
    struct PACKED PacketPeriod {
        PacketId id;
        uint32_t packet_period; // in packet timer periods
    };

    struct PACKED PacketPeriods {
        uint8_t permanent;
        uint8_t clear_existing_packet_periods;
        PacketPeriod periods[(MAXIMUM_PACKET_SIZE - 2) / sizeof(PacketPeriod)];
    };

    /*
        Advanced Navigation Packet Protocol (ANPP) Packet

        The payload members must stay trivial and PACKED to share the union

        https://docs.advancednavigation.com/certus/ANPP/AboutPacket.htm
    */
    struct PACKED Packet {
        PacketHeader header;
        union PACKED {
            uint8_t bytes[MAXIMUM_PACKET_SIZE];
            PacketId request;
            Acknowledge acknowledge;
            DeviceInfo device_info;
            SystemState system_state;
            VelocityStandardDeviation velocity_standard_deviation;
            RawSensors raw_sensors;
            RawGnss raw_gnss;
            Satellites satellites;
            GeoidHeight geoid_height;
            PacketTimerPeriod packet_timer_period;
            PacketPeriods packet_periods;
        } payload;

        // fill in the header for a payload already written to the union
        void encode(PacketId id, uint8_t length)
        {
            header.update(uint8_t(id), length, payload.bytes);
        }

        // load a whole packet, header included
        void load(const uint8_t *buffer, uint16_t length)
        {
            if (length > sizeof(Packet)) {
                length = sizeof(Packet);
            }
            memcpy(&header, buffer, length);
        }

        // the parser reuses the packet, so the end of a short payload
        // holds stale bytes from an earlier packet
        bool payload_complete() const
        {
            return header.length >= get_payload_size(id());
        }

        const uint8_t *base() const
        {
            return &header.lrc;
        }

        size_t size() const
        {
            return sizeof(PacketHeader) + header.length;
        }

        PacketId id() const
        {
            return PacketId(header.id);
        }
    };

    // returns the next packet in the buffer, or nullptr once no complete
    // packet remains. the packet is valid until the next call
    const Packet *parse();

    // copy bytes into the buffer, returns the number of bytes accepted
    uint16_t load(const uint8_t *data, uint16_t length);

    // read the available bytes from a UART into the buffer
    ssize_t read(AP_HAL::UARTDriver *uart);

    // latitude and longitude are in radians, height is metres above the ellipsoid.
    // geoid_height converts that height to mean sea level
    static Location location_from_llh(double lat_rad, double lng_rad, double height_m, float geoid_height);

    // payload size of a packet, MAXIMUM_PACKET_SIZE for those the driver doesn't receive
    static uint8_t get_payload_size(PacketId id);

    // extract the GNSS fix type held in bits 4-6 of the EKF filter status word
    static RawGnss::GnssFixType get_filter_fix_type(uint16_t filter_status);

    // convert the device id to a product name
    static const char *get_device_name(DeviceId id);

    static const char *get_acknowledge_result_name(Acknowledge::Result result);

private:
    static constexpr unsigned PARSE_BUFFER_SIZE = 2 * sizeof(Packet);

    // Advanced Navigation devices report NaN for values they do not have yet,
    // e.g. every raw sensor reading until its first sample after a restart, and
    // the velocity standard deviation until the filter has initialised
    template <typename T, size_t N>
    static bool all_finite(const T (&values)[N])
    {
        for (const T &value : values) {
            if (!isfinite(value)) {
                return false;
            }
        }
        return true;
    }

    // move the unparsed remainder to the beginning of the buffer
    void compact();

    Packet _packet;
    uint8_t _buffer[PARSE_BUFFER_SIZE];
    uint16_t _buffer_length;
    uint16_t _offset; // start of the unparsed bytes in _buffer
};

static_assert(sizeof(AP_ExternalAHRS_AdvancedNavigation_Parser::PacketHeader) == 5, "PacketHeader must match the ANPP wire layout");
static_assert(sizeof(AP_ExternalAHRS_AdvancedNavigation_Parser::Acknowledge) == 4, "Acknowledge must match the ANPP wire layout");
static_assert(sizeof(AP_ExternalAHRS_AdvancedNavigation_Parser::DeviceInfo) == 24, "DeviceInfo must match the ANPP wire layout");
static_assert(sizeof(AP_ExternalAHRS_AdvancedNavigation_Parser::SystemState) == 100, "SystemState must match the ANPP wire layout");
static_assert(sizeof(AP_ExternalAHRS_AdvancedNavigation_Parser::VelocityStandardDeviation) == 12, "VelocityStandardDeviation must match the ANPP wire layout");
static_assert(sizeof(AP_ExternalAHRS_AdvancedNavigation_Parser::RawSensors) == 48, "RawSensors must match the ANPP wire layout");
static_assert(sizeof(AP_ExternalAHRS_AdvancedNavigation_Parser::RawGnss) == 74, "RawGnss must match the ANPP wire layout");
static_assert(sizeof(AP_ExternalAHRS_AdvancedNavigation_Parser::Satellites) == 13, "Satellites must match the ANPP wire layout");
static_assert(sizeof(AP_ExternalAHRS_AdvancedNavigation_Parser::GeoidHeight) == 4, "GeoidHeight must match the ANPP wire layout");
static_assert(sizeof(AP_ExternalAHRS_AdvancedNavigation_Parser::PacketTimerPeriod) == 4, "PacketTimerPeriod must match the ANPP wire layout");
static_assert(sizeof(AP_ExternalAHRS_AdvancedNavigation_Parser::PacketPeriod) == 5, "PacketPeriod must match the ANPP wire layout");
static_assert(sizeof(AP_ExternalAHRS_AdvancedNavigation_Parser::Packet) == 5 + AP_ExternalAHRS_AdvancedNavigation_Parser::MAXIMUM_PACKET_SIZE, "Packet must hold the largest ANPP packet");

#endif // AP_EXTERNAL_AHRS_ADVANCEDNAVIGATION_ENABLED
