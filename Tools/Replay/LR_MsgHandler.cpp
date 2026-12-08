#include "LR_MsgHandler.h"
#include "LogReader.h"
#include "Replay.h"

#include <AP_DAL/AP_DAL.h>

#include <cinttypes>
#include <cstddef>

extern const AP_HAL::HAL& hal;

#define MSG_CREATE(sname,msgbytes) log_ ##sname msg; copy_message((void*)&msg, offsetof(log_ ##sname, _end), msgbytes);

LR_MsgHandler::LR_MsgHandler(struct log_Format &_f) :
    MsgHandler(_f) {
}

/*
  copy a message from the log into a replay structure.  A log from
  other firmware may hold a message shorter or longer than the
  structure; copy only what both have and zero the rest
 */
void LR_MsgHandler::copy_message(void *dest, size_t dest_len, const uint8_t *msgbytes)
{
    memset(dest, 0, dest_len);
    if (f.length < 3) {
        // no payload; the log reader rejects such formats
        return;
    }
    const size_t logged_len = f.length - 3;
    if (logged_len != dest_len && !length_mismatch_warned) {
        length_mismatch_warned = true;
        ::printf("Warning: %.4s is %u bytes in the log but %u bytes in Replay\n",
                 f.name, unsigned(logged_len), unsigned(dest_len));
    }
    memcpy(dest, msgbytes+3, MIN(logged_len, dest_len));
}

/*
  The end of a frame (RFRF) is only logged when the next frame starts,
  so a parameter change logged inside a frame was made after that
  frame's EKF update. Such changes are held until the frame has been
  replayed.
 */
static bool frame_open;
static struct {
    char name[AP_MAX_NAME_SIZE+1];
    float value;
} deferred_parms[16];
static uint8_t num_deferred_parms;

void LR_MsgHandler_RFRH::process_message(uint8_t *msgbytes)
{
    MSG_CREATE(RFRH, msgbytes);
    frame_open = true;
    AP::dal().handle_message(msg);
}

void LR_MsgHandler_RFRF::process_message(uint8_t *msgbytes)
{
    MSG_CREATE(RFRF, msgbytes);
#define MAP_FLAG(flag1, flag2) if (msg.frame_types & uint8_t(flag1)) msg.frame_types |= uint8_t(flag2)
    /*
      when we force an EKF we map the trigger flags over
     */
    if (replay_force_ekf2) {
        MAP_FLAG(AP_DAL::FrameType::InitialiseFilterEKF3, AP_DAL::FrameType::InitialiseFilterEKF2);
        MAP_FLAG(AP_DAL::FrameType::UpdateFilterEKF3, AP_DAL::FrameType::UpdateFilterEKF2);
        MAP_FLAG(AP_DAL::FrameType::LogWriteEKF3, AP_DAL::FrameType::LogWriteEKF2);
    }
    if (replay_force_ekf3) {
        MAP_FLAG(AP_DAL::FrameType::InitialiseFilterEKF2, AP_DAL::FrameType::InitialiseFilterEKF3);
        MAP_FLAG(AP_DAL::FrameType::UpdateFilterEKF2, AP_DAL::FrameType::UpdateFilterEKF3);
        MAP_FLAG(AP_DAL::FrameType::LogWriteEKF2, AP_DAL::FrameType::LogWriteEKF3);
    }
#undef MAP_FLAG
    AP::dal().handle_message(msg, ekf2, ekf3);
    frame_open = false;
    LR_MsgHandler_PARM::apply_deferred();
}

void LR_MsgHandler_RFRN::process_message(uint8_t *msgbytes)
{
    MSG_CREATE(RFRN, msgbytes);
    AP::dal().handle_message(msg);
}

// apply an event to EKF2
static void apply_event(NavEKF2 &ekf2, AP_DAL::Event event)
{
    switch (event) {

    case AP_DAL::Event::resetGyroBias:
        ekf2.resetGyroBias();
        break;
    case AP_DAL::Event::resetHeightDatum:
        ekf2.resetHeightDatum();
        break;
    case AP_DAL::Event::setTerrainHgtStable:
        ekf2.setTerrainHgtStable(true);
        break;
    case AP_DAL::Event::unsetTerrainHgtStable:
        ekf2.setTerrainHgtStable(false);
        break;
    case AP_DAL::Event::requestYawReset:
        ekf2.requestYawReset();
        break;
    case AP_DAL::Event::checkLaneSwitch:
        ekf2.checkLaneSwitch();
        break;
    case AP_DAL::Event::setSourceSet0 ... AP_DAL::Event::setSourceSet2:
        break;
    }
}

// apply an event to EKF3
static void apply_event(NavEKF3 &ekf3, AP_DAL::Event event)
{
    switch (event) {

    case AP_DAL::Event::resetGyroBias:
        ekf3.resetGyroBias();
        break;
    case AP_DAL::Event::resetHeightDatum:
        ekf3.resetHeightDatum();
        break;
    case AP_DAL::Event::setTerrainHgtStable:
        ekf3.setTerrainHgtStable(true);
        break;
    case AP_DAL::Event::unsetTerrainHgtStable:
        ekf3.setTerrainHgtStable(false);
        break;
    case AP_DAL::Event::requestYawReset:
        ekf3.requestYawReset();
        break;
    case AP_DAL::Event::checkLaneSwitch:
        ekf3.checkLaneSwitch();
        break;
    case AP_DAL::Event::setSourceSet0 ... AP_DAL::Event::setSourceSet2:
        ekf3.setPosVelYawSourceSet(uint8_t(event)-uint8_t(AP_DAL::Event::setSourceSet0));
        break;
    }
}

void LR_MsgHandler_REV2::process_message(uint8_t *msgbytes)
{
    MSG_CREATE(REV2, msgbytes);
    apply_event(ekf2, (AP_DAL::Event)msg.event);
    if (replay_force_ekf3) {
        apply_event(ekf3, (AP_DAL::Event)msg.event);
    }
}

void LR_MsgHandler_RSO2::process_message(uint8_t *msgbytes)
{
    MSG_CREATE(RSO2, msgbytes);
    Location loc;
    loc.lat = msg.lat;
    loc.lng = msg.lng;
    loc.alt = msg.alt;
    ekf2.setOriginLLH(loc);

    if (replay_force_ekf3) {
        ekf3.setOriginLLH(loc);
    }
}

void LR_MsgHandler_RWA2::process_message(uint8_t *msgbytes)
{
    MSG_CREATE(RWA2, msgbytes);
    ekf2.writeDefaultAirSpeed(msg.airspeed);
    if (replay_force_ekf3) {
        ekf3.writeDefaultAirSpeed(msg.airspeed, msg.uncertainty);
    }
}


void LR_MsgHandler_REV3::process_message(uint8_t *msgbytes)
{
    MSG_CREATE(REV3, msgbytes);
    apply_event(ekf3, (AP_DAL::Event)msg.event);
    if (replay_force_ekf2) {
        apply_event(ekf2, (AP_DAL::Event)msg.event);
    }
}

void LR_MsgHandler_RSO3::process_message(uint8_t *msgbytes)
{
    MSG_CREATE(RSO3, msgbytes);
    Location loc;
    loc.lat = msg.lat;
    loc.lng = msg.lng;
    loc.alt = msg.alt;
    ekf3.setOriginLLH(loc);
    if (replay_force_ekf2) {
        ekf2.setOriginLLH(loc);
    }
}

void LR_MsgHandler_RWA3::process_message(uint8_t *msgbytes)
{
    MSG_CREATE(RWA3, msgbytes);
    ekf3.writeDefaultAirSpeed(msg.airspeed, msg.uncertainty);
    if (replay_force_ekf2) {
        ekf2.writeDefaultAirSpeed(msg.airspeed);
    }
}

void LR_MsgHandler_REY3::process_message(uint8_t *msgbytes)
{
    MSG_CREATE(REY3, msgbytes);
    ekf3.writeEulerYawAngle(msg.yawangle, msg.yawangleerr, msg.timestamp_ms, msg.type);
}

void LR_MsgHandler_RISH::process_message(uint8_t *msgbytes)
{
    MSG_CREATE(RISH, msgbytes);
    AP::dal().handle_message(msg);
}
/*
  older logs do not have the notch filtered delta angle, which is in
  the middle of the current structure. Read them by field and use the
  unfiltered delta angle in its place
 */
void LR_MsgHandler_RISI::process_message(uint8_t *msgbytes)
{
    if (strncmp(f.format, "ffffffffBB", ARRAY_SIZE(f.format)) == 0) {
        log_RISI msg {};
        require_field(msgbytes, "DV", msg.delta_velocity);
        require_field(msgbytes, "DA", msg.delta_angle);
        msg.delta_angle_notched = msg.delta_angle;
        msg.delta_velocity_dt = require_field_float(msgbytes, "DVDT");
        msg.delta_angle_dt = require_field_float(msgbytes, "DADT");
        const uint8_t flags = require_field_uint8_t(msgbytes, "Flags");
        msg.use_accel = (flags & (1U<<0)) != 0;
        msg.use_gyro = (flags & (1U<<1)) != 0;
        msg.get_delta_velocity_ret = (flags & (1U<<2)) != 0;
        msg.get_delta_angle_ret = (flags & (1U<<3)) != 0;
        msg.instance = require_field_uint8_t(msgbytes, "I");
        AP::dal().handle_message(msg);
        return;
    }
    MSG_CREATE(RISI, msgbytes);
    AP::dal().handle_message(msg);
}
void LR_MsgHandler_RISJ::process_message(uint8_t *msgbytes)
{
    MSG_CREATE(RISJ, msgbytes);
    AP::dal().handle_message(msg);
}

void LR_MsgHandler_RASH::process_message(uint8_t *msgbytes)
{
    MSG_CREATE(RASH, msgbytes);
    AP::dal().handle_message(msg);
}
void LR_MsgHandler_RASI::process_message(uint8_t *msgbytes)
{
    MSG_CREATE(RASI, msgbytes);
    AP::dal().handle_message(msg);
}

void LR_MsgHandler_RBRH::process_message(uint8_t *msgbytes)
{
    MSG_CREATE(RBRH, msgbytes);
    AP::dal().handle_message(msg);
}

void LR_MsgHandler_RBRI::process_message(uint8_t *msgbytes)
{
    MSG_CREATE(RBRI, msgbytes);
    AP::dal().handle_message(msg);
}

/*
  4.6 and earlier logged the range finder distances as integer
  centimetres. Copying those bytes into the current structure would give
  a nonsense sensor count, and the EKF would see no range finder, so read
  them by field and convert
 */
void LR_MsgHandler_RRNH::process_message(uint8_t *msgbytes)
{
    if (strncmp(f.format, "hhB", ARRAY_SIZE(f.format)) == 0) {
        log_RRNH msg {};
        msg.ground_clearance = require_field_int16_t(msgbytes, "GCl") * 0.01f;
        msg.max_distance = require_field_int16_t(msgbytes, "MaxD") * 0.01f;
        msg.num_sensors = require_field_uint8_t(msgbytes, "NumSensors");
        AP::dal().handle_message(msg);
        return;
    }
    MSG_CREATE(RRNH, msgbytes);
    AP::dal().handle_message(msg);
}

void LR_MsgHandler_RRNI::process_message(uint8_t *msgbytes)
{
    if (strncmp(f.format, "fffHBBB", ARRAY_SIZE(f.format)) == 0) {
        log_RRNI msg {};
        require_field(msgbytes, "P", msg.pos_offset);
        msg.distance = require_field_uint16_t(msgbytes, "Dist") * 0.01f;
        msg.orientation = require_field_uint8_t(msgbytes, "Orient");
        msg.status = require_field_uint8_t(msgbytes, "Status");
        msg.instance = require_field_uint8_t(msgbytes, "I");
        AP::dal().handle_message(msg);
        return;
    }
    MSG_CREATE(RRNI, msgbytes);
    AP::dal().handle_message(msg);
}

void LR_MsgHandler_RGPH::process_message(uint8_t *msgbytes)
{
    MSG_CREATE(RGPH, msgbytes);
    AP::dal().handle_message(msg);
}

void LR_MsgHandler_RGPI::process_message(uint8_t *msgbytes)
{
    MSG_CREATE(RGPI, msgbytes);
    AP::dal().handle_message(msg);
}

void LR_MsgHandler_RGPJ::process_message(uint8_t *msgbytes)
{
    MSG_CREATE(RGPJ, msgbytes);
    AP::dal().handle_message(msg);
}

#if AP_DAL_RGPK_LOGGING_ENABLED
void LR_MsgHandler_RGPK::process_message(uint8_t *msgbytes)
{
    MSG_CREATE(RGPK, msgbytes);
    AP::dal().handle_message(msg);
}
#endif

void LR_MsgHandler_RMGH::process_message(uint8_t *msgbytes)
{
    MSG_CREATE(RMGH, msgbytes);
    AP::dal().handle_message(msg);
}

void LR_MsgHandler_RMGI::process_message(uint8_t *msgbytes)
{
    MSG_CREATE(RMGI, msgbytes);
    AP::dal().handle_message(msg);
}

void LR_MsgHandler_RBCH::process_message(uint8_t *msgbytes)
{
    MSG_CREATE(RBCH, msgbytes);
    AP::dal().handle_message(msg);
}

void LR_MsgHandler_RBCI::process_message(uint8_t *msgbytes)
{
    MSG_CREATE(RBCI, msgbytes);
    AP::dal().handle_message(msg);
}

void LR_MsgHandler_RVOH::process_message(uint8_t *msgbytes)
{
    MSG_CREATE(RVOH, msgbytes);
    AP::dal().handle_message(msg);
}

void LR_MsgHandler_ROFH::process_message(uint8_t *msgbytes)
{
    MSG_CREATE(ROFH, msgbytes);
    AP::dal().handle_message(msg, ekf2, ekf3);
}

void LR_MsgHandler_RWOH::process_message(uint8_t *msgbytes)
{
    MSG_CREATE(RWOH, msgbytes);
    AP::dal().handle_message(msg, ekf2, ekf3);
}

void LR_MsgHandler_RBOH::process_message(uint8_t *msgbytes)
{
    MSG_CREATE(RBOH, msgbytes);
    AP::dal().handle_message(msg, ekf2, ekf3);
}

void LR_MsgHandler_REPH::process_message(uint8_t *msgbytes)
{
    MSG_CREATE(REPH, msgbytes);
    AP::dal().handle_message(msg, ekf2, ekf3);
}

void LR_MsgHandler_RSLL::process_message(uint8_t *msgbytes)
{
    MSG_CREATE(RSLL, msgbytes);
    AP::dal().handle_message(msg, ekf2, ekf3);
}

void LR_MsgHandler_REVH::process_message(uint8_t *msgbytes)
{
    MSG_CREATE(REVH, msgbytes);
    AP::dal().handle_message(msg, ekf2, ekf3);
}

#include <AP_AHRS/AP_AHRS.h>
#include "VehicleType.h"

bool LR_MsgHandler_PARM::set_parameter(const char *name, const float value)
{
    const char *ignore_parms[] = {
        "LOG_FILE_BUFSIZE",
        "LOG_DISARMED"
    };
    for (uint8_t i=0; i < ARRAY_SIZE(ignore_parms); i++) {
        if (strncmp(name, ignore_parms[i], AP_MAX_NAME_SIZE) == 0) {
            ::printf("Ignoring set of %s to %f\n", name, value);
            return true;
        }
    }

    return LogReader::set_parameter(name, value);
}

void LR_MsgHandler_PARM::process_message(uint8_t *msg)
{
    const uint8_t parameter_name_len = AP_MAX_NAME_SIZE + 1; // null-term
    char parameter_name[parameter_name_len];

    require_field(msg, "Name", parameter_name, parameter_name_len);

    float value = require_field_float(msg, "Value");
    if (frame_open) {
        if (num_deferred_parms >= ARRAY_SIZE(deferred_parms)) {
            // no room, apply the held changes early so that the order is kept
            apply_deferred();
        }
        auto &deferred = deferred_parms[num_deferred_parms++];
        strncpy(deferred.name, parameter_name, sizeof(deferred.name));
        deferred.value = value;
        return;
    }
    set_parameter(parameter_name, value);
}

// apply the parameter changes that were logged inside the frame that has just been replayed
void LR_MsgHandler_PARM::apply_deferred()
{
    for (uint8_t i=0; i<num_deferred_parms; i++) {
        set_parameter(deferred_parms[i].name, deferred_parms[i].value);
    }
    num_deferred_parms = 0;
}

void LR_MsgHandler_RTER::process_message(uint8_t *msgbytes)
{
    MSG_CREATE(RTER, msgbytes);
    AP::dal().handle_message(msg, ekf2, ekf3);
}
