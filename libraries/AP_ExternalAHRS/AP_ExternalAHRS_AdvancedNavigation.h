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

#pragma once

#include "AP_ExternalAHRS_config.h"

#if AP_EXTERNAL_AHRS_ADVANCEDNAVIGATION_ENABLED

#include "AP_ExternalAHRS_backend.h"
#include "AP_ExternalAHRS_AdvancedNavigation_Parser.h"

/*
    Advanced Navigation ExternalAHRS Interface
*/
class AP_ExternalAHRS_AdvancedNavigation : public AP_ExternalAHRS_backend
{
public:
    AP_ExternalAHRS_AdvancedNavigation(AP_ExternalAHRS *frontend, AP_ExternalAHRS::state_t &state);

    // get serial port number, -1 for not enabled
    int8_t get_port(void) const override;

    // get model/type name
    const char *get_name() const override;

    // accessors for AP_AHRS
    bool healthy(void) const override;
    bool initialised(void) const override;
    bool pre_arm_check(char *failure_msg, uint8_t failure_msg_len) const override;
    void get_filter_status(nav_filter_status &status) const override;
    bool get_variances(float &velVar, float &posVar, float &hgtVar, Vector3f &magVar, float &tasVar) const override;

    // packets are processed in update_thread(), which owns the UART
    void update() override {}

protected:
    uint8_t num_gps_sensors(void) const override
    {
        return has_gnss() ? 1 : 0;
    }

private:
    using Parser = AP_ExternalAHRS_AdvancedNavigation_Parser;

    Parser _parser;

    uint16_t _current_rate;
    uint16_t _system_status;
    uint16_t _filter_status;

    bool _rates_set;
    bool _timer_period_set;
    bool _configure_pending;

    uint16_t _link_load_percent;

    // accuracies for get_variances()
    float _velocity_accuracy;
    float _horizontal_position_accuracy{NAN};
    float _vertical_position_accuracy{NAN};

    // from the latest satellites packet
    uint8_t _satellite_count;
    float _hdop;
    float _vdop;

    // system status last reported to the GCS
    uint16_t _reported_system_status;
    uint32_t _last_status_report_ms;

    float _geoid_height;
    bool _geoid_height_set;

    AP_HAL::UARTDriver *_uart;

    uint32_t _baudrate;
    int8_t _port_num{-1};

    uint32_t _last_pkt_ms;
    uint32_t _last_state_pkt_ms;
    uint32_t _last_device_info_pkt_ms;
    uint32_t _last_packet_error_ms;
    uint32_t _last_raw_gnss_pkt_ms;
    uint32_t _last_satellites_pkt_ms;
    uint32_t _last_velocity_sd_pkt_ms;
    uint32_t _last_logged_raw_gnss_pkt_ms;
    uint32_t _last_logged_raw_sensors_pkt_ms;
    uint32_t _last_logged_system_state_pkt_ms;
    uint32_t _last_raw_sensors_pkt_ms;
    uint32_t _last_acknowledge_error_ms;
    Parser::DeviceId _device_id;
    uint32_t _hardware_rev;

    void update_thread();

    bool send_packet(const Parser::Packet &packet);
    bool send_packet_timer_period(uint16_t timer_period_us);
    bool send_packet_request(Parser::PacketId id);
    bool send_packet_period_request(const Parser::PacketPeriod *periods, uint8_t count);

    bool get_packets(void);
    bool configure_device(void);

    void report_packet_error();
    void report_system_status_changes();

    bool has_gnss(void) const;
    bool has_baro(void) const;
    bool has_compass(void) const;

    uint16_t get_packet_timer_period_us(void) const;
    uint16_t get_max_raw_sensors_rate(void) const;
    uint32_t get_packet_period(uint16_t rate_hz) const;
    uint16_t get_link_load_percent(const Parser::PacketPeriod *periods, uint8_t count) const;
    bool rate_is_achievable(uint16_t rate_hz) const;

    void handle_packet(const Parser::Packet &packet);
    void handle_system_state_packet(const Parser::SystemState &system_state);
    void handle_acknowledge_packet(const Parser::Acknowledge &acknowledge);
    void handle_device_info_packet(const Parser::DeviceInfo &device_info);
    void handle_velocity_standard_deviation_packet(const Parser::VelocityStandardDeviation &velocity_standard_deviation);
    void handle_raw_sensors_packet(const Parser::RawSensors &raw_sensors);
    void handle_raw_gnss_packet(const Parser::RawGnss &raw_gnss);
    void handle_satellites_packet(const Parser::Satellites &satellites);
    void handle_geoid_height_packet(const Parser::GeoidHeight &geoid_height);

#if HAL_LOGGING_ENABLED
    static bool log_due(uint32_t now, uint32_t &last_logged_ms);
    void log_system_state(const Parser::SystemState &system_state) const;
    void log_raw_sensors(const Parser::RawSensors &raw_sensors) const;
    void log_raw_gnss(const Parser::RawGnss &raw_gnss) const;
#endif // HAL_LOGGING_ENABLED
};

#endif // AP_EXTERNAL_AHRS_ADVANCEDNAVIGATION_ENABLED
