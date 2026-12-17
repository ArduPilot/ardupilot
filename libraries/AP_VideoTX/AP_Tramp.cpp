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

   Code by Andy Piper, ported from betaflight vtx_tramp
*/

#include "AP_Tramp.h"
#include <AP_Math/crc.h>
#include <GCS_MAVLink/GCS.h>
#include <AP_HAL/utility/sparse-endian.h>
#include <AP_SerialManager/AP_SerialManager.h>

#if AP_TRAMP_ENABLED

#define AP_TRAMP_UART_BAUD            9600
// request and response size is 16 bytes
#define AP_TRAMP_UART_BUFSIZE_RX      32
#define AP_TRAMP_UART_BUFSIZE_TX      32

// Define periods between requests
#define TRAMP_MIN_REQUEST_PERIOD_US (200 * 1000) // 200ms
#define TRAMP_STATUS_REQUEST_PERIOD_US (1000 * 1000) // 1s

//#define TRAMP_DEBUG
#ifdef TRAMP_DEBUG
# define debug(fmt, args...)	do { hal.console->printf("TRAMP: " fmt "\n", ##args); } while (0)
#else
# define debug(fmt, args...)	do {} while(0)
#endif

extern const AP_HAL::HAL &hal;

AP_Tramp::AP_Tramp()
{
    singleton = this;
}

AP_Tramp *AP_Tramp::singleton;

// Calculate tramp protocol checksum of provided buffer
uint8_t AP_Tramp::checksum(uint8_t *buf)
{
    uint8_t cksum = 0;

    for (int i = 1 ; i < TRAMP_BUF_SIZE - 2; i++) {
        cksum += buf[i];
    }

    return cksum;
}

// Send tramp protocol frame to device
void AP_Tramp::send_command(uint8_t cmd, uint16_t param)
{
    if (port == nullptr) {
        return;
    }

    memset(request_buffer, 0, ARRAY_SIZE(request_buffer));
    request_buffer[0] = 0x0F;
    request_buffer[1] = cmd;
    request_buffer[2] = param & 0xFF;
    request_buffer[3] = (param >> 8) & 0xFF;
    request_buffer[14] = checksum(request_buffer);

    port->write(request_buffer, TRAMP_BUF_SIZE);
    port->flush();

    _packets_sent++;

    debug("send command '%c': %u", cmd, param);
}

// Process response and return code if valid else 0
char AP_Tramp::handle_response(void)
{
    _packets_rcvd++;
    _packets_sent = _packets_rcvd;

    const uint8_t respCode = response_buffer[1];

    switch (respCode) {
    case 'r': {
        const uint16_t min_freq = response_buffer[2]|(response_buffer[3] << 8);
        // Check we're not reading the request (indicated by freq zero)
        if (min_freq != 0) {
            // Got response, update device limits
            device_limits.rf_freq_min = min_freq;
            device_limits.rf_freq_max = response_buffer[4]|(response_buffer[5] << 8);
            device_limits.rf_power_max = response_buffer[6]|(response_buffer[7] << 8);
            debug("device limits: min freq: %u, max freq: %u, max power %u",
                unsigned(device_limits.rf_freq_min), unsigned(device_limits.rf_freq_max), unsigned(device_limits.rf_power_max));
            return 'r';
        }
        break;
    }
    case 'v': {
        const uint16_t freq = response_buffer[2]|(response_buffer[3] << 8);
        // Check we're not reading the request (indicated by freq zero)
        if (freq != 0) {
            _status_rcvd++;
            _freq_unconfirmed = false;
            // Got response, update device status
            const uint16_t power = response_buffer[4]|(response_buffer[5] << 8);
            cur_control_mode = response_buffer[6]; // Currently only used for race lock
            const bool pit_mode = response_buffer[7];
            cur_act_power = response_buffer[8]|(response_buffer[9] << 8);

            // update the vtx
            AP_VideoTX& vtx = AP::vtx();
            bool update_pending = vtx.have_params_changed();
            vtx.set_frequency_and_matching_channel(freq);

            vtx.set_power_mw(power);
            vtx.set_actual_power_mw(cur_act_power);

            // VTX-reported rf_power_max is unreliable, so warn on the user cap instead
            if (!_act_power_warned && cur_act_power != 0) {
                const uint16_t user_cap = vtx.get_max_power_mw();
                const bool over_cap = (user_cap != 0 && cur_act_power > user_cap);
                const bool over_request = (power != 0 && cur_act_power > power + (power / 2));
                if (over_cap || over_request) {
                    GCS_SEND_TEXT(MAV_SEVERITY_WARNING,
                                  "VTX: requested %umW, actual %umW, cap %umW",
                                  unsigned(power), unsigned(cur_act_power), unsigned(user_cap));
                    _act_power_warned = true;
                }
            }

            if (pit_mode) {
                vtx.set_options(vtx.get_options() | uint8_t(AP_VideoTX::VideoOptions::VTX_PITMODE));
            } else {
                vtx.set_options(vtx.get_options() & ~uint8_t(AP_VideoTX::VideoOptions::VTX_PITMODE));
            }

            // make sure the configured values now reflect reality
            // if they do then announce if there were changes
            if (!vtx.set_defaults() && update_pending && !vtx.have_params_changed()) {
                vtx.announce_vtx_settings();
            }

            debug("device config: freq: %u, cfg pwr: %umw, act pwr: %umw, pitmode: %u, ctrl: 0x%02x",
                unsigned(freq), unsigned(power), unsigned(cur_act_power),
                unsigned(pit_mode), unsigned(cur_control_mode));

            // update the "_configuration_finished" flag, otherwise OSD item VTX_POWER blinks forever
            vtx.set_configuration_finished(!update_pending);

            return 'v';
        }
        break;
    }
    case 's': {
        const uint16_t temp = (int16_t)(response_buffer[6]|(response_buffer[7] << 8));
        // Check we're not reading the request (indicated by temp zero)
        if (temp != 0) {
            // Got response, update device status
            cur_temp = temp;
            return 's';
        }
        break;
    }
    }

    // Likely reading a request, return zero to indicate not accepted
    return 0;
}

// Reset receiver state machine
void AP_Tramp::reset_receiver(void)
{
    port->discard_input();
    receive_state = ReceiveState::S_WAIT_LEN;
    receive_pos = 0;
}

// returns completed response code or 0
char AP_Tramp::receive_response()
{
    if (port == nullptr) {
        return 0;
    }

    // wait for complete packet
    const uint16_t bytesNeeded = TRAMP_BUF_SIZE - receive_pos;
    if (port->available() < bytesNeeded) {
        return 0;
    }

    // sanity check
    if (bytesNeeded == 0) {
        reset_receiver();
        return 0;
    }

    for (uint16_t i = 0; i < bytesNeeded; i++) {
        const int16_t b = port->read();
        if (b < 0) {
            // uart claimed bytes available, but there were none
            return 0;
        }
        const uint8_t c = uint8_t(b);
        response_buffer[receive_pos++] = c;

        switch (receive_state) {
        case ReceiveState::S_WAIT_LEN: {
            if (c == 0x0F) {
                // Found header byte, advance to wait for code
                receive_state = ReceiveState::S_WAIT_CODE;
            } else {
                // Unexpected header, reset state machine
                reset_receiver();
            }
            break;
        }
        case ReceiveState::S_WAIT_CODE: {
            if (c == 'r' || c == 'v' || c == 's') {
                // Code is for response is one we're interested in, advance to data
                receive_state = ReceiveState::S_DATA;
            } else {
                // Unexpected code, reset state machine
                reset_receiver();
            }
            break;
        }
        case ReceiveState::S_DATA: {
            if (receive_pos == TRAMP_BUF_SIZE) {
                // Buffer is full, calculate checksum
                const uint8_t cksum = checksum(response_buffer);

                // Reset state machine ready for next response
                reset_receiver();

                if ((response_buffer[TRAMP_BUF_SIZE-2] == cksum) && (response_buffer[TRAMP_BUF_SIZE-1] == 0)) {
                    // Checksum is correct, process response
                    const char r = handle_response();

                    // Check response valid else keep on reading
                    if (r != 0) {
                        return r;
                    }
                }
            }
            break;
        }
        default:
            // Invalid state, reset state machine
            reset_receiver();
            break;
        }
    }

    return 0;
}

void AP_Tramp::send_query(uint8_t cmd)
{
    // Reset receive buffer and issue command
    reset_receiver();
    send_command(cmd, 0);
}

void AP_Tramp::set_status(TrampStatus _status)
{
    status = _status;
#ifdef TRAMP_DEBUG
    switch (status) {
        case TrampStatus::TRAMP_STATUS_OFFLINE:
            debug("status: OFFLINE");
            break;
        case TrampStatus::TRAMP_STATUS_INIT:
            debug("status: INIT");
            break;
        case TrampStatus::TRAMP_STATUS_ONLINE_MONITOR_FREQPWRPIT:
            debug("status: ONLINE_MONITOR_FREQPWRPIT");
            break;
        case TrampStatus::TRAMP_STATUS_ONLINE_MONITOR_TEMP:
            debug("status: ONLINE_MONITOR_TEMP");
            break;
        case TrampStatus::TRAMP_STATUS_ONLINE_CONFIG:
            debug("status: ONLINE_CONFIG");
            break;
    }
#endif
}

void AP_Tramp::process_requests()
{
    if (port == nullptr) {
        return;
    }

    bool configUpdateRequired = false;

    // Read response from device
    const char replyCode = receive_response();
    const uint32_t now = AP_HAL::micros();

#ifdef TRAMP_DEBUG
    if (replyCode != 0) {
        debug("receive response '%c'", replyCode);
    }
#endif

    // Act on state
    switch (status) {
    case TrampStatus::TRAMP_STATUS_OFFLINE: {
        // Offline, check for response
        if (replyCode == 'r') {
            // Device replied to reset? request, enter init
            set_status(TrampStatus::TRAMP_STATUS_INIT);
        } else if ((now - last_time_us) >= TRAMP_MIN_REQUEST_PERIOD_US) {
            // Min request period exceeded, issue another reset?
            send_query('r');

            // Update last time
            last_time_us = now;
        }
        break;
    }
    case TrampStatus::TRAMP_STATUS_INIT: {
        // Initializing, check for response
        if (replyCode == 'v') {
            // Device replied to freq / power / pit query, enter online
            set_status(TrampStatus::TRAMP_STATUS_ONLINE_MONITOR_FREQPWRPIT);
        } else if ((now - last_time_us) >= TRAMP_MIN_REQUEST_PERIOD_US) {

            update_baud_rate();

            // Min request period exceeded, issue another query
            send_query('v');

            // Update last time
            last_time_us = now;
        }
        break;
    }
    case TrampStatus::TRAMP_STATUS_ONLINE_MONITOR_FREQPWRPIT: {
        // Note after config a status update request is made, a new status
        // request is made, this request is handled above and should prevent
        // subsequent config updates if the config is now correct
        AP_VideoTX& vtx = AP::vtx();
        // with the VTX disabled nothing is commanded, pit mode included
        const bool pitmode_disagreed = vtx.get_enabled() && is_pitmode_disagreed();
        const uint32_t now_ms = AP_HAL::millis();

        // A pit mode change is prioritised over every other pending change
        // and retried on its own schedule so a refused or missed value can
        // neither strand the VTX in pit mode nor burn the retry budget armed
        // for frequency/power changes. Between its retries the other changes
        // still go out, so a VTX that will not change pit mode can still be
        // moved to another channel
        bool pitmode_sent = false;
        if (pitmode_disagreed && (now_ms - _last_pitmode_send_ms) >= VTX_TRAMP_PITMODE_RETRY_MS) {
            debug("Changing pitmode");
            // intentionally ignores race lock: a race-locked VTX would
            // ignore the request anyway
            send_command('I', vtx.has_option(AP_VideoTX::VideoOptions::VTX_PITMODE) ? 0 : 1);
            _last_pitmode_send_ms = now_ms;
            _pitmode_sent_rcvd = _status_rcvd;
            pitmode_sent = true;

            // Update last time
            last_time_us = now;

            // Advance state
            set_status(TrampStatus::TRAMP_STATUS_ONLINE_CONFIG);
        } else if (vtx.get_enabled() && retry_count > 0 && ((now - last_time_us) >= TRAMP_MIN_REQUEST_PERIOD_US)) {
            if (!is_race_lock_enabled() && vtx.update_frequency()) {
                debug("Updating frequency to %uMhz", vtx.get_configured_frequency_mhz());
                if (_freq_sent && _status_rcvd != _freq_sent_rcvd && _freq_answered < UINT8_MAX) {
                    // the VTX has answered since the frequency was last
                    // sent and is still not on it
                    _freq_answered++;
                }
                _freq_sent = true;
                _freq_unconfirmed = true;
                _freq_sent_rcvd = _status_rcvd;
                // Freq can be and needs to be updated, issue request
                send_command('F', vtx.get_configured_frequency_mhz());

                // Set flag
                configUpdateRequired = true;
            } else if (!is_race_lock_enabled() && vtx.update_power()) {
                debug("Updating power to %umw\n", vtx.get_configured_power_mw());
                // Power can be and needs to be updated, issue request
                send_command('P', vtx.get_configured_power_mw());

                // Set flag
                configUpdateRequired = true;
            } else if (!pitmode_disagreed && vtx.update_options()) {
                // Pit mode needs to be updated, issue request
                send_command('I', vtx.has_option(AP_VideoTX::VideoOptions::VTX_PITMODE) ? 0 : 1);

                // Set flag
                configUpdateRequired = true;
            }

            if (configUpdateRequired) {
                // Update required, decrement retry count
                retry_count--;

                // Update last time
                last_time_us = now;

                // Advance state
                set_status(TrampStatus::TRAMP_STATUS_ONLINE_CONFIG);
            } else {
                // No update required, reset retry count
                retry_count = 0;
            }
        }

        /* Was a config update made? */
        if (!configUpdateRequired && !pitmode_sent) {
            /* No, look to continue monitoring */
            if ((now - last_time_us) >= TRAMP_STATUS_REQUEST_PERIOD_US) {
                // Request period exceeded, issue freq/power/pit query
                send_query('v');

                // Update last time
                last_time_us = now;
            } else if (replyCode == 'v') {
                // Got reply, issue temp query
                send_query('s');

                // Wait for reply
                set_status(TrampStatus::TRAMP_STATUS_ONLINE_MONITOR_TEMP);

                // Update last time
                last_time_us = now;
            }
        }

        break;
    }
    case TrampStatus::TRAMP_STATUS_ONLINE_MONITOR_TEMP: {
        // Check request time
        if (replyCode == 's') {
            // Got reply, return to request freq/power/pit
            set_status(TrampStatus::TRAMP_STATUS_ONLINE_MONITOR_TEMP);
        } else if ((now - last_time_us) >= TRAMP_MIN_REQUEST_PERIOD_US) {
            // Timed out after min request period, return to request freq/power/pit query
            set_status(TrampStatus::TRAMP_STATUS_ONLINE_MONITOR_FREQPWRPIT);
        }
        break;
    }
    case TrampStatus::TRAMP_STATUS_ONLINE_CONFIG: {
        // Param should now be set, check time
        if ((now - last_time_us) >= TRAMP_MIN_REQUEST_PERIOD_US) {
            // Min request period exceeded, re-query
            send_query('v');

            // Advance state
            set_status(TrampStatus::TRAMP_STATUS_ONLINE_MONITOR_FREQPWRPIT);

            // Update last time
            last_time_us = now;
        }
        break;
    }
    default:
        // Invalid state, reset
        set_status(TrampStatus::TRAMP_STATUS_OFFLINE);
        break;
    }
}

// the reported and configured pit modes disagree
bool AP_Tramp::is_pitmode_disagreed() const
{
    const AP_VideoTX& vtx = AP::vtx();
    return vtx.get_pitmode() != vtx.get_configured_pitmode();
}

bool AP_Tramp::is_device_ready()
{
    return status >= TrampStatus::TRAMP_STATUS_ONLINE_MONITOR_FREQPWRPIT;
}

void AP_Tramp::set_frequency(uint16_t freq)
{
    uint8_t freqValid;

    // Check frequency valid
    if (device_limits.rf_freq_min != 0 && device_limits.rf_freq_max != 0) {
        freqValid = (freq >= device_limits.rf_freq_min && freq <= device_limits.rf_freq_max);
    } else {
        freqValid = (freq >= VTX_TRAMP_MIN_FREQUENCY_MHZ && freq <= VTX_TRAMP_MAX_FREQUENCY_MHZ);
    }

    // Is frequency valid?
    if (freqValid) {
        // Requested freq changed, reset retry count
        retry_count = VTX_TRAMP_MAX_RETRIES;
    } else {
        debug("requested frequency %u is invalid", freq);
        // out of the VTX's range: don't ask for it again until the
        // configuration changes, leaving the user's setting alone
        AP_VideoTX& vtx = AP::vtx();
        vtx.frequency_rejected(vtx.get_configured_band(), vtx.get_configured_channel(), freq);
    }
}

void AP_Tramp::update()
{
    if (port == nullptr) {
        return;
    }

    AP_VideoTX& vtx = AP::vtx();

    // with the VTX disabled nothing is commanded, pit mode included. One
    // that has not answered yet has not reported its pit mode
    const bool pitmode_disagreed = vtx.get_enabled() && is_device_ready() && is_pitmode_disagreed();
    const uint32_t now_ms = AP_HAL::millis();

    if (pitmode_disagreed) {
        if (!_pitmode_disagreement_started) {
            _pitmode_disagreement_started = true;
            _pitmode_disagree_ms = now_ms;
        }
        // a VTX that is still starting up takes the request well inside this,
        // so only complain once one has been refusing for a while
        // and only on its word: one that has not reported since it was
        // last asked may have taken the change
        if (!_pitmode_warned && _status_rcvd != _pitmode_sent_rcvd
            && now_ms - _pitmode_disagree_ms >= VTX_TRAMP_OPTIONS_WARN_MS) {
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING,
                          "VTX: pitmode change not accepted");
            _pitmode_warned = true;
        }
    } else {
        // no disagreement, so forget the history: a later episode starts from
        // scratch rather than warning immediately
        _pitmode_disagreement_started = false;
        _pitmode_disagree_ms = 0;
        _pitmode_warned = false;
    }

    if (!_freq_unconfirmed && vtx.get_frequency_mhz() != 0 && vtx.get_frequency_mhz() == vtx.get_configured_frequency_mhz()) {
        // the VTX is on the configured frequency, so nothing is being asked
        // for any more. If it leaves it, moved with its buttons say, that is
        // a new request and not a refusal of the old one
        _last_conf_freq = 0;
        _freq_sent = false;
        _freq_answered = 0;
    }
    if (vtx.get_power_mw() == vtx.get_configured_power_mw()) {
        // likewise for the power: the VTX took it, so if it is moved off it
        // later it has not refused it
        _power_warn_pending = false;
    }

    // a band, channel or frequency other than the one last asked for is a new
    // request: take it now rather than when the retries in flight run out, as
    // a power the VTX refuses keeps re-arming them and would hold it back
    const bool new_tuning = vtx.update_tuning() &&
                            (vtx.get_configured_frequency_mhz() != _last_conf_freq ||
                             vtx.get_configured_band() != _last_conf_band ||
                             vtx.get_configured_channel() != _last_conf_channel);

    // a band and channel with the frequency the VTX last reported, selected
    // while a frequency that was sent is unconfirmed, wait for its report
    const bool awaiting_report = _freq_unconfirmed &&
                                 vtx.get_configured_frequency_mhz() == vtx.get_frequency_mhz() &&
                                 vtx.get_configured_frequency_mhz() == _last_conf_freq &&
                                 vtx.get_configured_band() == _last_conf_band &&
                                 vtx.get_configured_channel() == _last_conf_channel;

    if (!awaiting_report && vtx.have_params_changed() && (retry_count == 0 || new_tuning)) {
        // check changes in the order they will be processed; re-arm retries
        // only on real changes so a VTX rejecting a value can't loop forever
        if (vtx.update_tuning()) {
            if (vtx.get_configured_frequency_mhz() == _last_conf_freq &&
                (vtx.get_configured_band() != _last_conf_band || vtx.get_configured_channel() != _last_conf_channel)) {
                // the band or channel has been changed since this frequency
                // was asked for and VTX_FREQ has not: follow them. Otherwise
                // the old frequency, which the VTX may be refusing or may
                // already have refused, is taken as the request again
                vtx.update_configured_frequency();
                vtx.clear_rejected();
                if (vtx.get_configured_frequency_mhz() == _last_conf_freq) {
                    // the new band and channel have the same frequency,
                    // 5880MHz is both F8 and R7: it is a new request, not
                    // more of the one made for the old band and channel
                    _last_conf_freq = 0;
                }
            }
            if (vtx.update_frequency() && vtx.get_configured_frequency_mhz() == _last_conf_freq &&
                vtx.get_frequency_mhz() != 0 && _freq_answered < VTX_MAX_FREQUENCY_ATTEMPTS) {
                // the VTX has not answered enough sends of this frequency
                // to have refused it (it is unpowered, came back part way
                // through, or the replies are being lost): keep asking
                retry_count = VTX_TRAMP_MAX_RETRIES;
            } else if (vtx.update_frequency() && vtx.get_configured_frequency_mhz() == _last_conf_freq &&
                vtx.get_frequency_mhz() != 0 && _status_rcvd == _freq_sent_rcvd) {
                // the VTX has not reported since the last send, which it
                // may have taken: wait for its status before deciding
            } else if (vtx.update_frequency() && vtx.get_configured_frequency_mhz() == _last_conf_freq &&
                vtx.get_frequency_mhz() != 0) {
                // the retries ran out without the VTX taking the frequency
                // last requested (many VTXs only accept their own channel
                // frequencies): stop asking for it until the configuration
                // changes, so other changes can go out. VTX_BAND, VTX_CHANNEL
                // and VTX_FREQ are left as the user set them, so a reboot
                // tries again
                vtx.frequency_rejected(_last_conf_band, _last_conf_channel, _last_conf_freq);
            } else {
                if (vtx.update_frequency()) {
                    vtx.update_configured_channel_and_band();
                } else {
                    vtx.update_configured_frequency();
                }
                const uint16_t conf_freq = vtx.get_configured_frequency_mhz();
                if (conf_freq == vtx.get_frequency_mhz()) {
                    // the VTX is on this frequency already, so there is
                    // nothing to ask it for: the band and channel have been
                    // changed to others with the same frequency, as 5880MHz
                    // is both F8 and R7, and it is on those now. If another
                    // frequency has been sent since it last reported, a
                    // change that was taken back, its report is waited for
                    if (!_freq_unconfirmed) {
                        vtx.set_band(vtx.get_configured_band());
                        vtx.set_channel(vtx.get_configured_channel());
                        vtx.announce_vtx_settings();
                    } else {
                        // this selection has been dealt with until then
                        _last_conf_freq = conf_freq;
                        _last_conf_band = vtx.get_configured_band();
                        _last_conf_channel = vtx.get_configured_channel();
                    }
                    vtx.clear_rejected();
                } else if (conf_freq != _last_conf_freq) {
                    _last_conf_freq = conf_freq;
                    _last_conf_band = vtx.get_configured_band();
                    _last_conf_channel = vtx.get_configured_channel();
                    _freq_sent = false;
                    _freq_answered = 0;
                    // a different request, so what was refused before is
                    // tried again if it is gone back to
                    vtx.clear_rejected();
                    set_frequency(conf_freq);
                }
            }
        }
        else if (vtx.update_power()) {
            const uint16_t conf_power = vtx.get_configured_power_mw();
            if (conf_power != _last_conf_power) {
                _last_conf_power = conf_power;
                retry_count = VTX_TRAMP_MAX_RETRIES;
                _power_warn_pending = true;
                _last_power_rearm_ms = now_ms;
            } else if (_power_warn_pending) {
                GCS_SEND_TEXT(MAV_SEVERITY_WARNING,
                              "VTX: rejected power %umW", unsigned(conf_power));
                _power_warn_pending = false;
            }
            // keep asking: giving up strands the VTX at the old power until a
            // different level is requested, so re-arm the request budget
            // periodically while the VTX keeps reporting a different power
            if (retry_count == 0
                && (now_ms - _last_power_rearm_ms) >= VTX_TRAMP_POWER_RETRY_MS) {
                _last_power_rearm_ms = now_ms;
                retry_count = VTX_TRAMP_MAX_RETRIES;
            }
        }
        else if (vtx.update_options()) {
            const uint16_t conf_options = vtx.get_configured_options();
            if (conf_options != _last_conf_options) {
                _last_conf_options = conf_options;
                retry_count = VTX_TRAMP_MAX_RETRIES;
            }
        }
    }

    process_requests();
}

// we missed a response too many times - update the baud rate in case the temperature has increased
void AP_Tramp::update_baud_rate()
{
    // on my Unify Pro32 the VTX will respond immediately on power up to a settings request, so 5 packets is easily more than enough
    // we want to bias autobaud to only frequency hop when the current frequency is clearly exhausted, but after that hop quickly
    // on a Foxeer Reaper Infinity the actual response baudrate is more like 9400, so auto-bauding down in the first instance.
    if (_packets_sent - _packets_rcvd < 5) {
        return;
    }

    if (_smartbaud_direction == AutobaudDirection::UP
        && _smartbaud == VTX_TRAMP_SMARTBAUD_MAX) {
        _smartbaud_direction = AutobaudDirection::DOWN;
    } else if (_smartbaud_direction == AutobaudDirection::DOWN
        && _smartbaud == VTX_TRAMP_SMARTBAUD_MIN) {
        _smartbaud_direction = AutobaudDirection::UP;
    }

    _smartbaud += VTX_TRAMP_SMARTBAUD_STEP * int32_t(_smartbaud_direction);

    debug("autobaud: %d", int(_smartbaud));

    port->discard_input();
    port->begin(_smartbaud);

    _packets_sent = _packets_rcvd = 0;
}


bool AP_Tramp::init(void)
{
    if (AP::vtx().get_enabled() == 0 || !AP::vtx().is_type_enabled(AP_VideoTX::VTXType::Tramp)) {
        debug("protocol is not active");
        return false;
    }

    // init uart
    port = AP::serialmanager().find_serial(AP_SerialManager::SerialProtocol_Tramp, 0);
    if (port != nullptr) {
        port->configure_parity(0);
        port->set_stop_bits(1);
        port->set_flow_control(AP_HAL::UARTDriver::FLOW_CONTROL_DISABLE);
        port->set_options((port->get_options() & ~AP_HAL::UARTDriver::OPTION_RXINV));

        port->begin(AP_TRAMP_UART_BAUD, AP_TRAMP_UART_BUFSIZE_RX, AP_TRAMP_UART_BUFSIZE_TX);
        debug("port opened");

        AP::vtx().set_provider_enabled(AP_VideoTX::VTXType::Tramp);

        return true;
    }
    return false;
}

#endif // AP_TRAMP_ENABLED
