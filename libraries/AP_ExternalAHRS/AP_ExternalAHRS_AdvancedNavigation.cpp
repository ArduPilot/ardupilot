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

#include "AP_ExternalAHRS_AdvancedNavigation.h"
#include <AP_Baro/AP_Baro.h>                     // for AP.baro()
#include <AP_Compass/AP_Compass.h>               // for AP.compass()
#include <AP_GPS/AP_GPS.h>                       // for AP.gps()
#include <AP_InertialSensor/AP_InertialSensor.h> // for AP.ins()
#include <AP_SerialManager/AP_SerialManager.h>   // for AP().serialmanager()
#include <AP_Logger/AP_Logger.h>                 // for AP().logger(...)
#include <GCS_MAVLink/GCS.h>                     // for GCS_SEND_TEXT
#include <AP_Math/AP_Math.h>                     // for degrees()

static constexpr uint8_t AN_SERIAL_INSTANCE = 0;                        // first instance of ExternalAHRS serial device
static constexpr uint32_t AN_TIMEOUT = 5000;                            // ms
static constexpr uint16_t AN_GNSS_PACKET_RATE = 10;                     // Hz
static constexpr uint16_t AN_UPDATE_THREAD_PERIOD = 1000;               // us
static constexpr uint32_t AN_DEVICE_INFORMATION_UPDATE_PERIOD = 20000;  // ms
static constexpr uint32_t AN_STATE_PACKET_MAX_DELAY = 500;              // ms
// the devices schedule packets in whole milliseconds; Certus Mini only allows 2ms or more
static constexpr uint16_t AN_PACKET_TIMER_PERIOD_US = 1000;
static constexpr uint16_t AN_CERTUS_MINI_PACKET_TIMER_PERIOD_US = 2000;
static constexpr uint16_t AN_SYSTEM_STATE_MAX_RATE = 100;               // Hz
static constexpr uint16_t AN_MAX_LINK_LOAD_PERCENT = 90;
static constexpr uint16_t AN_UART_RX_BUFFER_SIZE = 1024;
static constexpr uint16_t AN_UART_TX_BUFFER_SIZE = 512;
static constexpr uint8_t AN_MAX_READS_PER_UPDATE = 4;
static constexpr unsigned AN_MIN_CONNECTION_ATTEMPTS = 2;
static constexpr uint16_t AN_GEOID_HEIGHT_PACKET_RATE = 1;              // Hz
static constexpr uint16_t AN_VELOCITY_SD_PACKET_RATE = 10;              // Hz
static constexpr uint32_t AN_RAW_SENSORS_PACKET_MAX_DELAY = 100;        // ms
static constexpr uint16_t AN_DEFAULT_IMU_RATE = 20;                     // Hz, fallback when rate unavailable
static constexpr uint32_t AN_ERROR_LOG_INTERVAL_MS = 60000;             // min ms between repeated GCS error messages
static constexpr uint32_t AN_STATUS_REPORT_INTERVAL_MS = 1000;          // min ms between system status change reports

extern const AP_HAL::HAL &hal;

using StatusFlags = AP_ExternalAHRS_AdvancedNavigation_Parser::SystemState::SystemStatusFlags;

// alarms and failures in the system status word, reported to the GCS when
// they change
static const struct {
    StatusFlags flag;
    MAV_SEVERITY severity;
    const char *name;
} an_system_status_reports[] = {
    { StatusFlags::SYSTEM_FAILURE, MAV_SEVERITY_CRITICAL, "System failure" },
    { StatusFlags::ACCELEROMETER_SENSOR_FAILURE, MAV_SEVERITY_CRITICAL, "Accelerometer failure" },
    { StatusFlags::GYROSCOPE_SENSOR_FAILURE, MAV_SEVERITY_CRITICAL, "Gyroscope failure" },
    { StatusFlags::MAGNETOMETER_SENSOR_FAILURE, MAV_SEVERITY_CRITICAL, "Magnetometer failure" },
    { StatusFlags::PRESSURE_SENSOR_FAILURE, MAV_SEVERITY_CRITICAL, "Barometer failure" },
    { StatusFlags::GNSS_FAILURE, MAV_SEVERITY_CRITICAL, "GNSS failure" },
    { StatusFlags::ACCELEROMETER_OVER_RANGE, MAV_SEVERITY_WARNING, "Accelerometer over range" },
    { StatusFlags::GYROSCOPE_OVER_RANGE, MAV_SEVERITY_WARNING, "Gyroscope over range" },
    { StatusFlags::MAGNETOMETER_OVER_RANGE, MAV_SEVERITY_WARNING, "Magnetometer over range" },
    { StatusFlags::PRESSURE_OVER_RANGE, MAV_SEVERITY_WARNING, "Barometer over range" },
    { StatusFlags::MINIMUM_TEMPERATURE_ALARM, MAV_SEVERITY_WARNING, "Minimum temperature alarm" },
    { StatusFlags::MAXIMUM_TEMPERATURE_ALARM, MAV_SEVERITY_WARNING, "Maximum temperature alarm" },
    { StatusFlags::LOW_VOLTAGE_ALARM, MAV_SEVERITY_WARNING, "Low voltage alarm" },
    { StatusFlags::HIGH_VOLTAGE_ALARM, MAV_SEVERITY_WARNING, "High voltage alarm" },
    { StatusFlags::GNSS_ANTENNA_FAULT, MAV_SEVERITY_WARNING, "GNSS antenna fault" },
    { StatusFlags::SERIAL_PORT_OVERFLOW_ALARM, MAV_SEVERITY_WARNING, "Serial port overflow" },
};

// returns true and updates last_ms if interval_ms has passed since last_ms, or last_ms is unset
static bool due(uint32_t now, uint32_t &last_ms, uint32_t interval_ms)
{
    if (last_ms != 0 && now - last_ms < interval_ms) {
        return false;
    }
    last_ms = now;
    return true;
}

AP_ExternalAHRS_AdvancedNavigation::AP_ExternalAHRS_AdvancedNavigation(AP_ExternalAHRS *_frontend,
        AP_ExternalAHRS::state_t &_state)
    : AP_ExternalAHRS_backend(_frontend, _state)
{
    auto &sm = AP::serialmanager();
    _uart = sm.find_serial(AP_SerialManager::SerialProtocol_AHRS, AN_SERIAL_INSTANCE);
    if (_uart == nullptr) {
        GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "AdNav: no UART");
        return;
    }

    _baudrate = sm.find_baudrate(AP_SerialManager::SerialProtocol_AHRS, AN_SERIAL_INSTANCE);
    _port_num = sm.find_portnum(AP_SerialManager::SerialProtocol_AHRS, AN_SERIAL_INSTANCE);

    // don't offer IMU by default, at 50Hz it is too slow
    set_default_sensors(uint16_t(AP_ExternalAHRS::AvailableSensor::GPS) |
                        uint16_t(AP_ExternalAHRS::AvailableSensor::BARO) |
                        uint16_t(AP_ExternalAHRS::AvailableSensor::COMPASS));

    if (!hal.scheduler->thread_create(FUNCTOR_BIND_MEMBER(&AP_ExternalAHRS_AdvancedNavigation::update_thread, void), "AHRS", 2048, AP_HAL::Scheduler::PRIORITY_SPI, 0)) {
        AP_HAL::panic("Failed to start ExternalAHRS update thread");
    }
}

int8_t AP_ExternalAHRS_AdvancedNavigation::get_port(void) const
{
    return _uart == nullptr ? -1 : _port_num;
}

const char *AP_ExternalAHRS_AdvancedNavigation::get_name() const
{
    return "AdNav";
}

bool AP_ExternalAHRS_AdvancedNavigation::healthy(void) const
{
    const uint32_t now = AP_HAL::millis();
    if (_last_state_pkt_ms == 0 || now - _last_state_pkt_ms >= AN_STATE_PACKET_MAX_DELAY) {
        return false;
    }

    // the raw sensor data only feeds the attitude solution when it is used as the IMU
    if (AP::externalAHRS().has_sensor(AP_ExternalAHRS::AvailableSensor::IMU) &&
        (_last_raw_sensors_pkt_ms == 0 || now - _last_raw_sensors_pkt_ms >= AN_RAW_SENSORS_PACKET_MAX_DELAY)) {
        return false;
    }

    const uint16_t unusable = uint16_t(Parser::SystemState::SystemStatusFlags::SYSTEM_FAILURE) |
                              uint16_t(Parser::SystemState::SystemStatusFlags::ACCELEROMETER_SENSOR_FAILURE) |
                              uint16_t(Parser::SystemState::SystemStatusFlags::GYROSCOPE_SENSOR_FAILURE);
    if (_system_status & unusable) {
        return false;
    }

    const uint16_t required = uint16_t(Parser::SystemState::FilterStatusFlags::ORIENTATION_FILTER_INITIALISED) |
                              uint16_t(Parser::SystemState::FilterStatusFlags::HEADING_INITIALISED);
    return (_filter_status & required) == required;
}

bool AP_ExternalAHRS_AdvancedNavigation::initialised(void) const
{
    return _last_state_pkt_ms != 0 && _last_device_info_pkt_ms != 0 && (has_gnss() ? _last_raw_gnss_pkt_ms != 0 : true);
}

bool AP_ExternalAHRS_AdvancedNavigation::pre_arm_check(char *failure_msg, uint8_t failure_msg_len) const
{
    if (AP_HAL::millis() - _last_pkt_ms > AN_TIMEOUT) {
        hal.util->snprintf(failure_msg, failure_msg_len, "AdNav: No Connection");
        return false;
    }
    if (_device_id == Parser::DeviceId::AIR_DATA_UNIT || _device_id == Parser::DeviceId::AIR_DATA_UNIT_V2) {
        hal.util->snprintf(failure_msg, failure_msg_len, "AdNav: Air Data Unit not supported");
        return false;
    }
    if (_system_status & uint16_t(Parser::SystemState::SystemStatusFlags::GNSS_FAILURE)) {
        hal.util->snprintf(failure_msg, failure_msg_len, "AdNav: GNSS Failure");
        return false;
    }
    if (_system_status & uint16_t(Parser::SystemState::SystemStatusFlags::SYSTEM_FAILURE)) {
        hal.util->snprintf(failure_msg, failure_msg_len, "AdNav: System Failure");
        return false;
    }
    if (_system_status & uint16_t(Parser::SystemState::SystemStatusFlags::ACCELEROMETER_SENSOR_FAILURE)) {
        hal.util->snprintf(failure_msg, failure_msg_len, "AdNav: Accelerometer Failure");
        return false;
    }
    if (_system_status & uint16_t(Parser::SystemState::SystemStatusFlags::GYROSCOPE_SENSOR_FAILURE)) {
        hal.util->snprintf(failure_msg, failure_msg_len, "AdNav: Gyroscope Failure");
        return false;
    }
    if (_system_status & uint16_t(Parser::SystemState::SystemStatusFlags::MAGNETOMETER_SENSOR_FAILURE)) {
        hal.util->snprintf(failure_msg, failure_msg_len, "AdNav: Magnetometer Failure");
        return false;
    }
    if (_system_status & uint16_t(Parser::SystemState::SystemStatusFlags::PRESSURE_SENSOR_FAILURE)) {
        hal.util->snprintf(failure_msg, failure_msg_len, "AdNav: Barometer Failure");
        return false;
    }
    if (AP::externalAHRS().has_sensor(AP_ExternalAHRS::AvailableSensor::GPS) && has_gnss() &&
        Parser::get_filter_fix_type(_filter_status) == Parser::RawGnss::GnssFixType::NONE) {
        hal.util->snprintf(failure_msg, failure_msg_len, "AdNav: No GPS lock");
        return false;
    }
    if (!(_filter_status & uint16_t(Parser::SystemState::FilterStatusFlags::ORIENTATION_FILTER_INITIALISED))) {
        hal.util->snprintf(failure_msg, failure_msg_len, "AdNav: Orientation Not Initialised");
        return false;
    }
    if (!(_filter_status & uint16_t(Parser::SystemState::FilterStatusFlags::INS_FILTER_INITIALISED))) {
        hal.util->snprintf(failure_msg, failure_msg_len, "AdNav: INS Filter Not Initialised");
        return false;
    }
    if (!(_filter_status & uint16_t(Parser::SystemState::FilterStatusFlags::HEADING_INITIALISED))) {
        hal.util->snprintf(failure_msg, failure_msg_len, "AdNav: Heading Not Initialised");
        return false;
    }
    if (!_geoid_height_set) {
        hal.util->snprintf(failure_msg, failure_msg_len, "AdNav: Geoid Height Not Set");
        return false;
    }
    if (!_rates_set || !_timer_period_set) {
        hal.util->snprintf(failure_msg, failure_msg_len, "AdNav: Packet Periods Not Accepted");
        return false;
    }
    if (_link_load_percent > AN_MAX_LINK_LOAD_PERCENT) {
        hal.util->snprintf(failure_msg, failure_msg_len, "AdNav: baud too low, link %u%% full",
                           unsigned(_link_load_percent));
        return false;
    }
    if (AP::externalAHRS().has_sensor(AP_ExternalAHRS::AvailableSensor::IMU) &&
        !rate_is_achievable(get_rate())) {
        hal.util->snprintf(failure_msg, failure_msg_len, "AdNav: EAHRS_RATE must divide %uHz",
                           unsigned(get_max_raw_sensors_rate()));
        return false;
    }
    if (!healthy()) {
        hal.util->snprintf(failure_msg, failure_msg_len, "AdNav: Device unhealthy");
        return false;
    }
    return true;
}

void AP_ExternalAHRS_AdvancedNavigation::get_filter_status(nav_filter_status &status) const
{
    memset(&status, 0, sizeof(status));

    if (_last_state_pkt_ms == 0) {
        return;
    }

    status.flags.initalized = true;

    if (!healthy()) {
        return;
    }

    if (!(_filter_status & uint16_t(Parser::SystemState::FilterStatusFlags::ORIENTATION_FILTER_INITIALISED))) {
        return;
    }
    status.flags.attitude = true;

    if (!(_filter_status & uint16_t(Parser::SystemState::FilterStatusFlags::INS_FILTER_INITIALISED))) {
        return;
    }

    // only report what handle_system_state_packet() has passed on
    bool have_location;
    bool have_velocity;
    {
        WITH_SEMAPHORE(state.sem);
        have_location = state.have_location;
        have_velocity = state.have_velocity;
    }
    status.flags.vert_pos = have_location;
    status.flags.vert_vel = have_velocity;

    const auto gnss_fix_type = Parser::get_filter_fix_type(_filter_status);

    if (gnss_fix_type > Parser::RawGnss::GnssFixType::NONE) {
        status.flags.horiz_vel = have_velocity;
        status.flags.horiz_pos_rel = have_location;
        status.flags.horiz_pos_abs = have_location;
        status.flags.pred_horiz_pos_rel = have_location;
        status.flags.pred_horiz_pos_abs = have_location;
        status.flags.using_gps = true;
    }

    if (gnss_fix_type > Parser::RawGnss::GnssFixType::FIX_2D) {
        status.flags.gps_quality_good = true;
    }
}

// report a receive failure to the GCS, rate limited so that a persistent fault
// cannot flood the telemetry link
void AP_ExternalAHRS_AdvancedNavigation::report_packet_error()
{
    if (due(AP_HAL::millis(), _last_packet_error_ms, AN_ERROR_LOG_INTERVAL_MS)) {
        GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "AdNav: Error Receiving Packets");
    }
}

// calculate the EKF variances
bool AP_ExternalAHRS_AdvancedNavigation::get_variances(float &velVar, float &posVar, float &hgtVar, Vector3f &magVar, float &tasVar) const
{
    velVar = 0;
    posVar = 0;
    hgtVar = 0;
    tasVar = 0;
    magVar.zero();

    WITH_SEMAPHORE(state.sem);

    if (_last_velocity_sd_pkt_ms == 0) {
        return false;
    }

    velVar = _velocity_accuracy * vel_gate_scale;

    // the position accuracies are NaN until the INS filter has initialised
    if (!isfinite(_horizontal_position_accuracy) || !isfinite(_vertical_position_accuracy)) {
        return false;
    }

    posVar = _horizontal_position_accuracy * pos_gate_scale;
    hgtVar = _vertical_position_accuracy * hgt_gate_scale;

    return true;
}

void AP_ExternalAHRS_AdvancedNavigation::update_thread(void)
{
    // backdated so that the device is configured on the first pass
    auto tconnection = AP_HAL::millis() - AN_TIMEOUT;
    unsigned attempts = 0;
    uint32_t last_unresponsive_error_ms = 0;
    uint32_t last_configure_error_ms = 0;

    // open the port in the thread
    _uart->begin(_baudrate, AN_UART_RX_BUFFER_SIZE, AN_UART_TX_BUFFER_SIZE);

    while (true) {
        auto now = AP_HAL::millis();
        auto init = initialised();

        if (now - tconnection >= AN_TIMEOUT || _configure_pending) {
            // If unable to initialise then send errors to GCS periodically
            if (!init && attempts > AN_MIN_CONNECTION_ATTEMPTS &&
                due(now, last_unresponsive_error_ms, AN_ERROR_LOG_INTERVAL_MS)) {
                GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "AdNav: Device Unresponsive");
            }

            // Request device information periodically
            if (!configure_device() && due(now, last_configure_error_ms, AN_ERROR_LOG_INTERVAL_MS)) {
                GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "AdNav: Request Data Error");
            }

            attempts++;
            tconnection = now;
        }

        hal.scheduler->delay_microseconds(AN_UPDATE_THREAD_PERIOD);

        // Always check for packets, even if not initialised
        // This ensures that packets are still processed even if TX fails
        if (!get_packets()) {
            report_packet_error();
        }
    }
}

// read all messages from the uart and parse them into ANPP packets
bool AP_ExternalAHRS_AdvancedNavigation::get_packets(void)
{
    // the parser buffer is smaller than the UART buffer, so a backlog
    // takes more than one read to clear
    for (uint8_t i = 0; i < AN_MAX_READS_PER_UPDATE; i++) {
        const ssize_t bytes = _parser.read(_uart);
        if (bytes < 0) {
            return false;
        }
        if (bytes == 0) {
            break;
        }
        while (const Parser::Packet *packet = _parser.parse()) {
            handle_packet(*packet);
        }
    }

    return true;
}

/*
    request a packet from the device with an ANPP Request Packet (1)

    https://docs.advancednavigation.com/certus/ANPP/SystemPackets.htm#Request_Packet
*/
// return true if successful
bool AP_ExternalAHRS_AdvancedNavigation::send_packet_request(Parser::PacketId id)
{
    Parser::Packet message {};
    message.payload.request = id;
    message.encode(Parser::PacketId::REQUEST_ID, sizeof(message.payload.request));

    return send_packet(message);
}

// configure the packet periods over the current communications channel,
// replacing any existing periods
// returns true if successful
bool AP_ExternalAHRS_AdvancedNavigation::send_packet_period_request(const Parser::PacketPeriod *periods, uint8_t count)
{
    Parser::Packet message {};
    auto &packet_periods = message.payload.packet_periods;
    packet_periods.permanent = false;
    packet_periods.clear_existing_packet_periods = true;

    count = MIN(count, uint8_t(ARRAY_SIZE(packet_periods.periods)));
    memcpy(packet_periods.periods, periods, count * sizeof(Parser::PacketPeriod));

    message.encode(Parser::PacketId::PACKET_PERIODS_ID, offsetof(Parser::PacketPeriods, periods) + count * sizeof(Parser::PacketPeriod));

    return send_packet(message);
}

// set the packet timer period
// returns true if successful
bool AP_ExternalAHRS_AdvancedNavigation::send_packet_timer_period(uint16_t timer_period_us)
{
    Parser::Packet message {};
    auto &packet_timer_period = message.payload.packet_timer_period;
    packet_timer_period.permanent = false;
    packet_timer_period.utc_synchronisation = true;
    packet_timer_period.timer_period_us = timer_period_us;

    message.encode(Parser::PacketId::PACKET_TIMER_PERIOD_ID, sizeof(packet_timer_period));

    return send_packet(message);
}

uint16_t AP_ExternalAHRS_AdvancedNavigation::get_packet_timer_period_us(void) const
{
    switch (_device_id) {
    case Parser::DeviceId::CERTUS_MINI_A20:
    case Parser::DeviceId::CERTUS_MINI_N20:
    case Parser::DeviceId::CERTUS_MINI_D20:
        return AN_CERTUS_MINI_PACKET_TIMER_PERIOD_US;
    default:
        return AN_PACKET_TIMER_PERIOD_US;
    }
}

// the fastest the device can send Raw Sensors, one packet per timer period
uint16_t AP_ExternalAHRS_AdvancedNavigation::get_max_raw_sensors_rate(void) const
{
    return AP_USEC_PER_SEC / get_packet_timer_period_us();
}

// the device can only send at rates whose period is a whole number of packet
// timer periods, the IMU samples would otherwise not arrive at EAHRS_RATE
bool AP_ExternalAHRS_AdvancedNavigation::rate_is_achievable(uint16_t rate_hz) const
{
    if (rate_hz == 0) {
        return false;
    }
    return AP_USEC_PER_SEC % (uint32_t(get_packet_timer_period_us()) * rate_hz) == 0;
}

// convert a rate to a packet period in packet timer periods, rounding to the
// nearest rate the device can send at that is not below the one given
uint32_t AP_ExternalAHRS_AdvancedNavigation::get_packet_period(uint16_t rate_hz) const
{
    if (rate_hz == 0) {
        rate_hz = AN_DEFAULT_IMU_RATE;
    }
    const uint32_t period = AP_USEC_PER_SEC / (uint32_t(get_packet_timer_period_us()) * rate_hz);
    return MAX(period, 1U);
}

// percentage of the serial link taken by the requested packets, 0 if the baud rate is unknown
uint16_t AP_ExternalAHRS_AdvancedNavigation::get_link_load_percent(const Parser::PacketPeriod *periods, uint8_t count) const
{
    if (_baudrate == 0) {
        return 0;
    }

    uint32_t bytes_per_second = 0;
    for (uint8_t i = 0; i < count; i++) {
        bytes_per_second += (sizeof(Parser::PacketHeader) + Parser::get_payload_size(periods[i].id)) * AP_USEC_PER_SEC /
                            (uint64_t(periods[i].packet_period) * get_packet_timer_period_us());
    }

    // each byte is 10 bits on the wire: a start bit, 8 data bits and a stop bit
    return MIN(uint64_t(bytes_per_second) * 10U * 100U / _baudrate, uint64_t(UINT16_MAX));
}

// configure the device to provide the necessary packets and rates required for the
// ExternalAHRS driver
// returns true if successful
bool AP_ExternalAHRS_AdvancedNavigation::configure_device(void)
{
    const uint32_t now = AP_HAL::millis();

    if (!_last_device_info_pkt_ms || (now - _last_device_info_pkt_ms > AN_DEVICE_INFORMATION_UPDATE_PERIOD)) {
        if (!send_packet_request(Parser::PacketId::DEVICE_INFORMATION_ID)) {
            return false;
        }
    }

    // the packet timer period depends on the device
    if (_last_device_info_pkt_ms == 0) {
        return true;
    }

    const uint16_t rate = get_rate();
    const uint16_t timer_period_us = get_packet_timer_period_us();

    // only the IMU needs EAHRS_RATE; the state is capped to keep the link free for it
    const uint32_t raw_sensors_period = get_packet_period(rate);
    const uint32_t system_state_period = get_packet_period(MIN(rate, AN_SYSTEM_STATE_MAX_RATE));
    const uint32_t system_state_period_ms = system_state_period * timer_period_us / 1000U;

    // retrigger the packet period request if the requested rate has changed, if the device
    // has changed, or if we haven't heard a system state packet recently, in case the
    // previous request was never received or acted on by the device
    const bool rate_mismatch = (!_rates_set || !_timer_period_set || _current_rate != rate);
    const bool state_pkt_stale = (_last_state_pkt_ms == 0) || (now - _last_state_pkt_ms > system_state_period_ms * 2);

    if (!_configure_pending && !rate_mismatch && !state_pkt_stale) {
        return true;
    }
    _configure_pending = false;

    // Update the current rate
    _current_rate = rate;

    const Parser::PacketPeriod periods[] {
        { Parser::PacketId::SYSTEM_STATE_ID, system_state_period },
        { Parser::PacketId::VELOCITY_STANDARD_DEVIATION_ID, get_packet_period(AN_VELOCITY_SD_PACKET_RATE) },
        { Parser::PacketId::RAW_SENSORS_ID, raw_sensors_period },
        { Parser::PacketId::RAW_GNSS_ID, get_packet_period(AN_GNSS_PACKET_RATE) },
        { Parser::PacketId::SATELLITES_ID, get_packet_period(AN_GNSS_PACKET_RATE) },
        { Parser::PacketId::GEOID_HEIGHT_ID, get_packet_period(AN_GEOID_HEIGHT_PACKET_RATE) },
    };
    _link_load_percent = get_link_load_percent(periods, ARRAY_SIZE(periods));

    _rates_set = false;
    _timer_period_set = false;

    const bool timer_sent = send_packet_timer_period(timer_period_us);
    const bool periods_sent = send_packet_period_request(periods, ARRAY_SIZE(periods));
    return timer_sent && periods_sent;
}

// return whether Advanced Navigation device has gps capability
bool AP_ExternalAHRS_AdvancedNavigation::has_gnss(void) const
{
    switch (_device_id) {
    case Parser::DeviceId::AIR_DATA_UNIT:
    case Parser::DeviceId::AIR_DATA_UNIT_V2:
    case Parser::DeviceId::MOTUS:
    case Parser::DeviceId::CERTUS_MINI_A20:
    case Parser::DeviceId::BOREAS_A90:
    case Parser::DeviceId::BOREAS_A70:
    case Parser::DeviceId::BOREAS_A50:
        return false;
    default:
        return true;
    }
}

// return whether Advanced Navigation device has barometric capability
bool AP_ExternalAHRS_AdvancedNavigation::has_baro(void) const
{
    switch (_device_id) {
    case Parser::DeviceId::AIR_DATA_UNIT:
    case Parser::DeviceId::AIR_DATA_UNIT_V2:
    case Parser::DeviceId::CERTUS_MINI_A20:
        return false;
    case Parser::DeviceId::MOTUS:
        // Motus versions prior to 2.3 didn't have a barometer enabled.
        if (_hardware_rev < 2300) {
            return false;
        }
        break;
    default:
        break;
    }
    return true;
}

// return whether Advanced Navigation device has compass capability
bool AP_ExternalAHRS_AdvancedNavigation::has_compass(void) const
{
    switch (_device_id) {
    case Parser::DeviceId::AIR_DATA_UNIT:
    case Parser::DeviceId::AIR_DATA_UNIT_V2:
    case Parser::DeviceId::BOREAS_D90:
    case Parser::DeviceId::BOREAS_A90:
    case Parser::DeviceId::BOREAS_D70:
    case Parser::DeviceId::BOREAS_A70:
        return false;
    default:
        break;
    }
    return true;
}

// send ANPP packet out
// return true if successful
bool AP_ExternalAHRS_AdvancedNavigation::send_packet(const Parser::Packet &packet)
{
    if (_uart->txspace() < packet.size()) {
        return false;
    }

    _uart->write(packet.base(), packet.size());

    return true;
}

// handler for the received ANPP packets
void AP_ExternalAHRS_AdvancedNavigation::handle_packet(const Parser::Packet &packet)
{
    _last_pkt_ms = AP_HAL::millis();

    if (!packet.payload_complete()) {
        return;
    }

    switch (packet.id()) {
    case Parser::PacketId::ACKNOWLEDGE_ID:
        handle_acknowledge_packet(packet.payload.acknowledge);
        break;
    case Parser::PacketId::DEVICE_INFORMATION_ID:
        handle_device_info_packet(packet.payload.device_info);
        break;
    case Parser::PacketId::SYSTEM_STATE_ID:
        handle_system_state_packet(packet.payload.system_state);
        break;
    case Parser::PacketId::VELOCITY_STANDARD_DEVIATION_ID:
        handle_velocity_standard_deviation_packet(packet.payload.velocity_standard_deviation);
        break;
    case Parser::PacketId::RAW_SENSORS_ID:
        handle_raw_sensors_packet(packet.payload.raw_sensors);
        break;
    case Parser::PacketId::RAW_GNSS_ID:
        handle_raw_gnss_packet(packet.payload.raw_gnss);
        break;
    case Parser::PacketId::SATELLITES_ID:
        handle_satellites_packet(packet.payload.satellites);
        break;
    case Parser::PacketId::GEOID_HEIGHT_ID:
        handle_geoid_height_packet(packet.payload.geoid_height);
        break;
    default:
        break;
    }
}

void AP_ExternalAHRS_AdvancedNavigation::handle_system_state_packet(const Parser::SystemState &system_state)
{
    const uint32_t now = AP_HAL::millis();

    // Save the status
    _system_status = system_state.system_status;
    _filter_status = system_state.filter_status;

    report_system_status_changes();

#if HAL_LOGGING_ENABLED
    if (log_due(now, _last_logged_system_state_pkt_ms)) {
        log_system_state(system_state);
    }
#endif // HAL_LOGGING_ENABLED

    // without an attitude the state is unusable, so let healthy() time out
    if (!system_state.orientation_valid()) {
        return;
    }

    {
        WITH_SEMAPHORE(state.sem);

        // the velocity and position are meaningless until the INS filter has initialised
        const bool ins_initialised = (_filter_status & uint16_t(Parser::SystemState::FilterStatusFlags::INS_FILTER_INITIALISED)) != 0;

        state.have_velocity = ins_initialised && system_state.velocity_valid();
        if (state.have_velocity) {
            state.velocity = system_state.get_velocity();
        }

        state.have_quaternion = true;
        state.quat.from_euler(
            system_state.rph[0],
            system_state.rph[1],
            system_state.rph[2]);

        _horizontal_position_accuracy = ins_initialised ? system_state.get_horizontal_position_accuracy() : NAN;
        _vertical_position_accuracy = ins_initialised ? system_state.get_vertical_position_accuracy() : NAN;

        // the altitude is wrong by the geoid height until that has been received
        state.have_location = ins_initialised && _geoid_height_set && system_state.position_valid();
        if (state.have_location) {
            const Location loc = system_state.get_location(_geoid_height);
            state.location = loc;
            state.last_location_update_us = AP_HAL::micros();

            if (!state.have_origin) {
                state.origin = loc;
                state.have_origin = true;
            }
        }
    }

    // healthy() reads this without state.sem, so it is only set once the state is complete
    _last_state_pkt_ms = now;
}

void AP_ExternalAHRS_AdvancedNavigation::handle_acknowledge_packet(const Parser::Acknowledge &acknowledge)
{
    const bool success = (acknowledge.result == Parser::Acknowledge::Result::SUCCESS);

    // configure_device() resends the packet timer and packet periods until they are accepted
    if (acknowledge.id_acknowledged == Parser::PacketId::PACKET_PERIODS_ID) {
        _rates_set = success;
    } else if (acknowledge.id_acknowledged == Parser::PacketId::PACKET_TIMER_PERIOD_ID) {
        _timer_period_set = success;
    }

    if (success || !due(AP_HAL::millis(), _last_acknowledge_error_ms, AN_ERROR_LOG_INTERVAL_MS)) {
        return;
    }
    GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "AdNav: Packet %u rejected: %s",
                  unsigned(acknowledge.id_acknowledged), Parser::get_acknowledge_result_name(acknowledge.result));
}

// report changes to the device alarms and failures, at most once per
// AN_STATUS_REPORT_INTERVAL_MS so that a flapping alarm cannot flood the link
void AP_ExternalAHRS_AdvancedNavigation::report_system_status_changes()
{
    const uint16_t changed = _system_status ^ _reported_system_status;
    if (changed == 0 || !due(AP_HAL::millis(), _last_status_report_ms, AN_STATUS_REPORT_INTERVAL_MS)) {
        return;
    }

    for (const auto &report : an_system_status_reports) {
        if (!(changed & uint16_t(report.flag))) {
            continue;
        }
        if (_system_status & uint16_t(report.flag)) {
            GCS_SEND_TEXT(report.severity, "AdNav: %s", report.name);
        } else {
            GCS_SEND_TEXT(MAV_SEVERITY_INFO, "AdNav: %s cleared", report.name);
        }
    }

    _reported_system_status = _system_status;
}

void AP_ExternalAHRS_AdvancedNavigation::handle_device_info_packet(const Parser::DeviceInfo &device_info)
{
    _last_device_info_pkt_ms = AP_HAL::millis();

    if (_device_id == Parser::DeviceId::UNINITIALISED && device_info.device_id != Parser::DeviceId::UNINITIALISED) {
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Advanced Navigation %s found", Parser::get_device_name(device_info.device_id));
    }

    // the packet periods depend on the device, so configure it as soon as it is known
    if (device_info.device_id != _device_id) {
        _configure_pending = true;
    }

    _device_id = device_info.device_id;
    _hardware_rev = device_info.hardware_revision;
}

void AP_ExternalAHRS_AdvancedNavigation::handle_velocity_standard_deviation_packet(const Parser::VelocityStandardDeviation &velocity_standard_deviation)
{
    WITH_SEMAPHORE(state.sem);

    // the filter reports NaN until it has initialised, so treat the accuracy
    // as unavailable rather than keeping an older value
    if (!velocity_standard_deviation.is_valid()) {
        _last_velocity_sd_pkt_ms = 0;
        return;
    }

    _velocity_accuracy = velocity_standard_deviation.get_horizontal_velocity_accuracy();
    _last_velocity_sd_pkt_ms = AP_HAL::millis();
}

void AP_ExternalAHRS_AdvancedNavigation::handle_raw_sensors_packet(const Parser::RawSensors &raw_sensors)
{
    const uint32_t now = AP_HAL::millis();

    if (raw_sensors.imu_valid()) {
        {
            WITH_SEMAPHORE(state.sem);

            state.accel = raw_sensors.get_accel();
            state.gyro = raw_sensors.get_gyro();
        }
        _last_raw_sensors_pkt_ms = now;

        AP_ExternalAHRS::ins_data_message_t ins;

        ins.accel = raw_sensors.get_accel();
        ins.gyro = raw_sensors.get_gyro();
        ins.temperature = raw_sensors.imu_temperature;

        AP::ins().handle_external(ins);
    }

#if AP_BARO_EXTERNALAHRS_ENABLED
    if (has_baro() && raw_sensors.baro_valid()) {
        AP_ExternalAHRS::baro_data_message_t baro;
        baro.instance = 0;
        baro.pressure_pa = raw_sensors.pressure;
        baro.temperature = raw_sensors.pressure_temperature;

        AP::baro().handle_external(baro);
    }
#endif

#if AP_COMPASS_EXTERNALAHRS_ENABLED
    if (has_compass() && raw_sensors.mag_valid()) {
        AP_ExternalAHRS::mag_data_message_t mag;

        mag.field = raw_sensors.get_mag();

        AP::compass().handle_external(mag);
    }
#endif

#if HAL_LOGGING_ENABLED
    if (log_due(now, _last_logged_raw_sensors_pkt_ms)) {
        log_raw_sensors(raw_sensors);
    }
#endif // HAL_LOGGING_ENABLED
}

void AP_ExternalAHRS_AdvancedNavigation::handle_raw_gnss_packet(const Parser::RawGnss &raw_gnss)
{
    const uint32_t now = AP_HAL::millis();
    _last_raw_gnss_pkt_ms = now;

    // the altitude is wrong by the geoid height until that has been received
    uint8_t instance;
    if (_geoid_height_set && AP::gps().get_first_external_instance(instance)) {
        AP_ExternalAHRS::gps_data_message_t gps_message {};
        raw_gnss.get_gps_message(gps_message, _geoid_height);

        const bool have_satellites = _last_satellites_pkt_ms != 0;
        gps_message.satellites_in_view = have_satellites ? _satellite_count : 0;

        // AP_GPS stores the dilution of precision scaled by 100, see AP_GPS::state
        if (have_satellites && isfinite(_hdop) && isfinite(_vdop)) {
            gps_message.hdop = _hdop * 100;
            gps_message.vdop = _vdop * 100;
        } else {
            gps_message.hdop = GPS_UNKNOWN_DOP;
            gps_message.vdop = GPS_UNKNOWN_DOP;
        }

        gps_message.horizontal_vel_accuracy = _last_velocity_sd_pkt_ms != 0 ? _velocity_accuracy : 0;

        AP::gps().handle_external(gps_message, instance);
    }

#if HAL_LOGGING_ENABLED
    if (log_due(now, _last_logged_raw_gnss_pkt_ms)) {
        log_raw_gnss(raw_gnss);
    }
#endif // HAL_LOGGING_ENABLED
}

void AP_ExternalAHRS_AdvancedNavigation::handle_satellites_packet(const Parser::Satellites &satellites)
{
    _satellite_count = satellites.get_satellite_count();
    _hdop = satellites.hdop;
    _vdop = satellites.vdop;
    _last_satellites_pkt_ms = AP_HAL::millis();
}

void AP_ExternalAHRS_AdvancedNavigation::handle_geoid_height_packet(const Parser::GeoidHeight &geoid_height)
{
    // the device reports a geoid height of 0 until its INS filter has initialised
    const bool ins_initialised = (_filter_status & uint16_t(Parser::SystemState::FilterStatusFlags::INS_FILTER_INITIALISED)) != 0;
    if (!ins_initialised || !geoid_height.is_valid()) {
        return;
    }

    _geoid_height = geoid_height.geoid_height;
    _geoid_height_set = true;
}

#if HAL_LOGGING_ENABLED
// returns true and updates last_logged_ms if a message is due at EAHRS_LOG_RATE
bool AP_ExternalAHRS_AdvancedNavigation::log_due(uint32_t now, uint32_t &last_logged_ms)
{
    const int16_t log_rate = AP::externalAHRS().log_rate.get();
    return log_rate > 0 && due(now, last_logged_ms, 1000U / log_rate);
}

void AP_ExternalAHRS_AdvancedNavigation::log_system_state(const Parser::SystemState &system_state) const
{
    // @LoggerMessage: ADS
    // @Description: Advanced Navigation system state status
    // @Field: TimeUS: Time since system startup
    // @Field: SStat: System status bitmask
    // @Field: FStat: Filter status bitmask
    // @Field: HAcc: Filter horizontal position accuracy
    // @Field: VAcc: Filter vertical position accuracy
    AP::logger().WriteStreaming("ADS", "TimeUS,SStat,FStat,HAcc,VAcc",
                                "s--mm", "F--00",
                                "QHHff",
                                AP_HAL::micros64(),
                                system_state.system_status, system_state.filter_status,
                                system_state.get_horizontal_position_accuracy(),
                                system_state.get_vertical_position_accuracy());
}

void AP_ExternalAHRS_AdvancedNavigation::log_raw_sensors(const Parser::RawSensors &raw_sensors) const
{
    const Vector3f mag = raw_sensors.get_mag();
    const Vector3f accel = raw_sensors.get_accel();
    const Vector3f gyro = raw_sensors.get_gyro();

    // @LoggerMessage: ADI
    // @Description: Advanced Navigation IMU Data
    // @Field: TimeUS: Time since system startup
    // @Field: Temp: IMU temperature
    // @Field: Pres: Pressure
    // @Field: MX: Magnetic field X-axis
    // @Field: MY: Magnetic field Y-axis
    // @Field: MZ: Magnetic field Z-axis
    // @Field: AX: Acceleration X-axis
    // @Field: AY: Acceleration Y-axis
    // @Field: AZ: Acceleration Z-axis
    // @Field: GX: Rotation rate X-axis
    // @Field: GY: Rotation rate Y-axis
    // @Field: GZ: Rotation rate Z-axis
    AP::logger().WriteStreaming("ADI", "TimeUS,Temp,Pres,MX,MY,MZ,AX,AY,AZ,GX,GY,GZ",
                                "sOPGGGoooEEE", "F00CCC000000",
                                "Qfffffffffff",
                                AP_HAL::micros64(),
                                raw_sensors.imu_temperature, raw_sensors.pressure,
                                mag.x, mag.y, mag.z,
                                accel.x, accel.y, accel.z,
                                gyro.x, gyro.y, gyro.z);
}

void AP_ExternalAHRS_AdvancedNavigation::log_raw_gnss(const Parser::RawGnss &raw_gnss) const
{
    // the position is NaN until the receiver has a fix, which can't be
    // converted to a Location, so it is logged as doubles instead
    double lat = NAN;
    double lng = NAN;
    float alt = NAN;
    if (raw_gnss.position_valid()) {
        lat = raw_gnss.llh[0] * RAD_TO_DEG_DOUBLE;
        lng = raw_gnss.llh[1] * RAD_TO_DEG_DOUBLE;
        alt = raw_gnss.llh[2] - _geoid_height;
    }

    const bool have_satellites = _last_satellites_pkt_ms != 0;
    const Vector3f velocity = raw_gnss.get_velocity();

    // @LoggerMessage: ADG
    // @Description: Advanced Navigation GNSS packet
    // @Field: TimeUS: Time since system startup
    // @Field: VN: Velocity N
    // @Field: VE: Velocity E
    // @Field: VD: Velocity D
    // @Field: Yaw: Yaw (degrees)
    // @Field: Lat: Latitude (degrees)
    // @Field: Lng: Longitude (degrees)
    // @Field: Alt: Altitude (m above sea level)
    // @Field: HDOP: Horizontal dilution of precision
    // @Field: VDOP: Vertical dilution of precision
    // @Field: HACC: Horizontal positional accuracy (m)
    // @Field: VACC: Vertical positional accuracy (m)
    // @Field: Geoid: Geoid height above the WGS84 ellipsoid (m)
    AP::logger().WriteStreaming("ADG", "TimeUS,VN,VE,VD,Yaw,Lat,Lng,Alt,HDOP,VDOP,HACC,VACC,Geoid",
                                "snnndDUm--mmm", "F000000000000",
                                "Qffffddffffff",
                                AP_HAL::micros64(),
                                velocity.x, velocity.y, velocity.z,
                                raw_gnss.has_yaw() ? degrees(raw_gnss.yaw) : NAN,
                                lat, lng, alt,
                                have_satellites ? _hdop : NAN,
                                have_satellites ? _vdop : NAN,
                                raw_gnss.get_horizontal_position_accuracy(),
                                raw_gnss.get_vertical_position_accuracy(),
                                _geoid_height);
}
#endif // HAL_LOGGING_ENABLED

#endif // AP_EXTERNAL_AHRS_ADVANCEDNAVIGATION_ENABLED
