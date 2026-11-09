# Target ExternalNav

Locates this vehicle from a target whose global position is known, and sends
that position to the EKF as ExternalNav data.

The target (or a system acting for it) sends TARGET_ABSOLUTE with its global
position, e.g. from GNSS on a landing pad. A sensor on this vehicle, typically
a companion computer tracking a fiducial marker, sends TARGET_RELATIVE with
the target's position relative to the vehicle. Each TARGET_RELATIVE is paired
with the latest TARGET_ABSOLUTE that has the same `id` from the sender chosen
by TGTN_ABS_SYSID and TGTN_ABS_COMPID, and the vehicle's position is the
target's position minus the relative position.

TARGET_ABSOLUTE ids are only unique within each sender (system and
component); the protocol leaves it to the receiver to decide which
TARGET_ABSOLUTE and TARGET_RELATIVE streams describe the same target. This
script takes a TARGET_RELATIVE id to mean the target with that id from the
chosen sender. With TGTN_ABS_SYSID and TGTN_ABS_COMPID at 0 any sender is
accepted, but a TARGET_RELATIVE whose id is in use by several senders is not
used.

The vehicle's position is only as good as the target's: if the target's GNSS
is 1m out, so is the vehicle. An RTK-positioned target gives centimetre-level
positions.

## Parameters

- TGTN_ENABLE : set to 1 to enable this script
- TGTN_ABS_AGE : a TARGET_RELATIVE is only used if the matching TARGET_ABSOLUTE
  arrived within this many seconds of it. If TARGET_ABSOLUTE gives the
  target's velocity, its position is moved forward to the time of the
  TARGET_RELATIVE
- TGTN_ABS_SYSID : system id of the TARGET_ABSOLUTE sender whose target ids
  correspond to TARGET_RELATIVE ids; 0 accepts any system
- TGTN_ABS_COMPID : component id of that sender; 0 accepts any component

## Setup

1. copy this script to the autopilot's "scripts" directory
2. within the "scripts" directory create a "modules" directory
3. copy the MAVLink/mavlink_msgs_xxx files to the "scripts" directory
4. set SCR_ENABLE = 1 and VISO_TYPE = 1 (MAVLink)
5. set EK3_SRC1_POSXY = 6 (ExternalNav), or use a second source set
   (EK3_SRC2_POSXY = 6) and switch to it, e.g. with an RC switch
6. leave VISO_POS_X/Y/Z at 0: the TARGET_RELATIVE sender corrects for where
   the sensor is mounted, so the position sent to the EKF is the vehicle's
7. the EKF needs an origin before the script can place the target in its
   local frame: from a GPS fix earlier in the flight, or SET_GPS_GLOBAL_ORIGIN

## Notes

- TARGET_RELATIVE may be given in MAV_FRAME_LOCAL_NED, MAV_FRAME_LOCAL_OFFSET_NED
  or MAV_FRAME_BODY_FRD, or in the sensor frame with q_sensor set. Body-frame
  observations are rotated into NED with this vehicle's attitude. Rotations the
  sender made into NED (q_sensor, or a LOCAL_NED frame) are assumed to use this
  vehicle's attitude as reported by the autopilot.
- If both TARGET_ABSOLUTE and TARGET_RELATIVE give the target's orientation
  (q_target), the difference between the target's reported yaw and its yaw as
  observed corrects this vehicle's yaw. The corrected yaw is used to place the
  vehicle and is sent to the EKF, so ExternalNav can be the yaw source
  (EK3_SRCn_YAW = 6), e.g. with no compass. TARGET_RELATIVE's yaw_std is the
  yaw error given to the EKF, with VISO_YAW_M_NSE as the floor.
- Without the target's orientation, yaw comes from the EKF: any EKF yaw error
  multiplied by the range to the target becomes a position error, and
  ExternalNav must not be the yaw source.
- Unknown (NaN) uncertainties are treated as zero, so VISO_POS_M_NSE is the
  floor on the position error given to the EKF.
- TARGET_ABSOLUTE's altitude may be AMSL, relative to home or relative to
  terrain (its frame field). Relative to home assumes the target and this
  vehicle share a home position; relative to terrain needs terrain data at
  the target.
