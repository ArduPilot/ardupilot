'''
Dive ArduSub in SITL

Depth of water is 50m, the ground is flat
Parameters are in-code defaults plus default_params/sub.parm

AP_FLAKE8_CLEAN
'''

import math
import os
import re

from math import degrees
from math import radians

from pymavlink import mavextra
from pymavlink import mavutil

import vehicle_test_suite

from pysim import util
from vehicle_test_suite import AltFrame
from vehicle_test_suite import Location
from vehicle_test_suite import NotAchievedException

# get location of scripts
testdir = os.path.dirname(os.path.realpath(__file__))

SITL_START_LOCATION = Location(33.810313, -118.393867, 0, AltFrame.ABSOLUTE)
SITL_START_HEADING = 185

# Extract true range from STATUSTEXT messages sent by sub_test_synthetic_seafloor.lua
RE_TR_SEARCH = re.compile(r'#TR#\s*([-+]?\d*\.?\d+)')


class Joystick():
    Pitch = 1
    Roll = 2
    Throttle = 3
    Yaw = 4
    Forward = 5
    Lateral = 6


# Values for EK3_MAG_CAL
class MagCal():
    WHEN_FLYING = 0
    WHEN_MANOEUVRING = 1
    NEVER = 2
    AFTER_FIRST_CLIMB = 3
    ALWAYS = 4
    GROUND_AND_INFLIGHT = 7


# Values for XKFS.MAG_FUSION
class MagFuseSel():
    NOT_FUSING = 0
    FUSE_YAW = 1
    FUSE_MAG = 2
    FUSE_MAG_ANCHORED = 3


class AutoTestSub(vehicle_test_suite.TestSuite):
    @staticmethod
    def get_not_armable_mode_list():
        return []

    @staticmethod
    def get_not_disarmed_settable_modes_list():
        return []

    @staticmethod
    def get_no_position_not_settable_modes_list():
        return ["AUTO", "GUIDED", "CIRCLE", "POSHOLD"]

    @staticmethod
    def get_position_armable_modes_list():
        return []

    @staticmethod
    def get_normal_armable_modes_list():
        return ["ACRO", "ALT_HOLD", "MANUAL", "STABILIZE", "SURFACE"]

    def log_name(self):
        return "ArduSub"

    def test_filepath(self):
        return os.path.realpath(__file__)

    def set_current_test_name(self, name):
        self.current_test_name_directory = f"ArduSub_Tests/{name}/"

    def default_mode(self):
        return 'MANUAL'

    def sitl_start_location(self):
        return SITL_START_LOCATION

    def sitl_start_heading(self):
        return SITL_START_HEADING

    def default_frame(self):
        return 'vectored'

    def WaterDepth(self):
        """Check WATER_DEPTH MAVLink message support for ArduSub"""

        # Setup rangefinders
        self.customise_SITL_commandline([
            "--serial7=sim:nmea", # NMEA Rangefinder
        ])

        self.set_parameters({
            "RNGFND1_TYPE" : 17,     # NMEA must attach uart to SITL
            "RNGFND1_ORIENT" : 25,   # Set to downward facing
            "RNGFND1_MIN": 0.10,
            "RNGFND1_MAX": 30.00,
            "SERIAL7_PROTOCOL" : 9,  # Rangefinder on serial7
            "SERIAL7_BAUD" : 9600,   # Rangefinder specific baudrate
        })

        self.reboot_sitl()
        self.set_rc_default()
        self.wait_ready_to_arm()

        self.set_message_rate_hz('WATER_DEPTH', 2)

        self.progress("Arming vehicle for WATER_DEPTH test")
        self.arm_vehicle()

        # wait for at least one WATER_DEPTH message
        self.progress("Waiting for WATER_DEPTH message")
        self.assert_receive_message('WATER_DEPTH', timeout=20)

        # assert the message rate is correct
        self.progress("Checking WATER_DEPTH message rate")
        self.assert_message_rate_hz('WATER_DEPTH', 2)

        self.disarm_vehicle()

    def is_sub(self):
        return True

    def watch_altitude_maintained(self, delta=0.3, timeout=5.0):
        """Watch and wait for the actual altitude to be maintained

        Keyword Arguments:
            delta {float} -- Maximum altitude range to be allowed from actual point (default: {0.5})
            timeout {float} -- Timeout time in simulation seconds (default: {5.0})

        Raises:
            NotAchievedException: Exception when altitude fails to hold inside the time and
                altitude range
        """
        tstart = self.get_sim_time_cached()
        previous_altitude = self.assert_receive_message('VFR_HUD').alt
        self.progress(f'Altitude to be watched: {previous_altitude}')
        while True:
            m = self.assert_receive_message('VFR_HUD')
            if self.get_sim_time_cached() - tstart > timeout:
                self.progress(f'Altitude hold done: {previous_altitude}')
                return
            if abs(m.alt - previous_altitude) > delta:
                raise NotAchievedException(
                    f"Altitude not maintained: want {previous_altitude:.2f} (+/- {delta:.2f}) got={m.alt:.2f}")

    def dive(self, alt, mode='MANUAL', timeout=120):
        """Dive to a target altitude."""
        self.progress("DIVE")
        self.change_mode(mode)
        if not self.armed():
            self.wait_ready_to_arm()
            self.arm_vehicle()
        pwm = 1300 if self.get_altitude(relative=True) > alt else 1700
        self.set_rc(Joystick.Throttle, pwm)
        self.wait_altitude(altitude_min=alt - 1, altitude_max=alt, relative=True, timeout=timeout)
        self.set_rc(Joystick.Throttle, 1500)
        self.delay_sim_time(1, reason="altitude to stabilise")
        self.progress("DIVE COMPLETE")

    def AltitudeHold(self):
        """Test ALT_HOLD mode"""
        # a context so the simulated buoyancy set below is put back:
        # MotorThrustHoverParameterIgnore calls this twice, and the second
        # dive starts at the surface, where the extra lift stops it
        self.context_push()
        self.dive(-5, mode='ALT_HOLD')
        self.watch_altitude_maintained()

        self.set_rc(Joystick.Throttle, 1000)
        self.wait_altitude(altitude_min=-20, altitude_max=-19)
        self.set_rc(Joystick.Throttle, 1500)

        # let the vehicle settle (momentum / stopping point shenanigans....)
        self.delay_sim_time(1, reason="vehicle to settle")

        self.watch_altitude_maintained()

        self.set_rc(Joystick.Throttle, 1900)
        self.wait_altitude(altitude_min=-14, altitude_max=-13)
        self.set_rc(Joystick.Throttle, 1500)

        # let the vehicle settle (momentum / stopping point shenanigans....)
        self.delay_sim_time(1, reason="vehicle to settle")

        self.watch_altitude_maintained()

        self.set_rc(Joystick.Throttle, 1900)
        self.wait_altitude(altitude_min=-5, altitude_max=-4)
        self.set_rc(Joystick.Throttle, 1500)

        # let the vehicle settle (momentum / stopping point shenanigans....)
        self.delay_sim_time(1, reason="vehicle to settle")
        self.watch_altitude_maintained()

        # Make sure the code can handle buoyancy changes
        self.set_parameter("SIM_BUOYANCY", 10)
        self.watch_altitude_maintained()
        self.set_parameter("SIM_BUOYANCY", -10)
        self.watch_altitude_maintained()

        # Make sure that the ROV will dive with a small input down even if there is a 10N buoyancy force upwards
        self.set_parameter("SIM_BUOYANCY", 10)
        self.set_rc(Joystick.Throttle, 1350)
        self.wait_altitude(altitude_min=-6, altitude_max=-5.5)

        self.set_rc(Joystick.Throttle, 1500)
        self.watch_altitude_maintained()
        self.disarm_vehicle()
        self.context_pop()

    def RngfndQuality(self):
        """Check lua Range Finder quality information flow"""
        self.context_collect('STATUSTEXT')

        self.set_parameters({
            "SCR_ENABLE": 1,
            "RNGFND1_TYPE": 36,
            "RNGFND1_ORIENT": 25,
            "RNGFND1_MIN": 0.10,
            "RNGFND1_MAX": 50.00,
        })

        self.install_example_script_context("rangefinder_quality_test.lua")

        # These string must match those sent by the lua test script.
        complete_str = "#complete#"
        failure_str = "!!failure!!"

        self.reboot_sitl()

        self.wait_statustext(complete_str, timeout=20, check_context=True)
        found_failure = self.statustext_in_collections(failure_str)

        if found_failure is not None:
            raise NotAchievedException(f"RngfndQuality test failed: {found_failure.text}")

    def watch_distance_maintained(self, delta=0.3, timeout=5.0):
        """Watch and wait for the rangefinder reading to be maintained"""
        tstart = self.get_sim_time_cached()
        self.context_push()
        self.context_set_message_rate_hz('RANGEFINDER', self.sitl_streamrate())
        previous_distance = self.assert_receive_message('RANGEFINDER').distance
        previous_distance_ds = self.assert_receive_message('DISTANCE_SENSOR').current_distance * 0.01  # cm -> m
        self.progress(f'Distance to be watched: {previous_distance:.2f}')
        while True:
            if self.get_sim_time_cached() - tstart > timeout:
                self.progress(f'Distance hold done: {previous_distance}')
                self.context_pop()
                return
            m = self.assert_receive_message('RANGEFINDER')
            if abs(m.distance - previous_distance) > delta:
                raise NotAchievedException(
                    f"Distance not maintained: want {previous_distance:.2f} (+/- {delta:.2f}) got={m.distance:.2f}")
            m = self.assert_receive_message('DISTANCE_SENSOR')
            if abs(m.current_distance*0.01 - previous_distance_ds) > delta:
                raise NotAchievedException(
                    f"Distance not maintained: want {previous_distance:.2f} (+/- {delta:.2f}) got={m.distance:.2f}")

    def GCSFailsafe(self):
        '''Test GCSFailsafe'''
        self.wait_ready_to_arm()
        self.arm_vehicle()
        self.set_parameter("MAV_GCS_SYSID", self.mav.source_system)
        self.setGCSfailsafe(4)
        self.set_heartbeat_rate(0)
        self.wait_mode("SURFACE")
        self.set_heartbeat_rate(self.speedup)
        self.wait_statustext("GCS Failsafe Cleared", timeout=60)
        self.progress("GSC Failsafe OK")
        self.disarm_vehicle()

    def MANUAL_CONTROL(self):
        '''test MANUAL_CONTROL, including axes marked invalid with INT16_MAX'''
        self.set_parameter("MAV_GCS_SYSID", self.mav.source_system)
        self.change_mode('MANUAL')
        self.set_message_rate_hz('RC_CHANNELS', 10)

        # Sub's default RC mapping: 3=throttle, 4=yaw, 5=forward, 6=lateral
        def wait_rc(x, y, z, r, want, timeout=5):
            tstart = self.get_sim_time()
            while True:
                if self.get_sim_time_cached() - tstart > timeout:
                    raise NotAchievedException(f"RC channels did not reach {want}")
                self.mav.mav.manual_control_send(
                    1,  # target system
                    x,  # forward
                    y,  # lateral
                    z,  # throttle
                    r,  # yaw
                    0,  # buttons
                )
                m = self.assert_receive_message('RC_CHANNELS', timeout=2)
                got = {ch: getattr(m, f"chan{ch}_raw") for ch in want}
                self.progress(f"x={x} y={y} z={z} r={r}: {got}")
                if all(lo <= got[ch] <= hi for ch, (lo, hi) in want.items()):
                    return

        def near(pwm):
            return (pwm - 10, pwm + 10)

        # receiver values a released channel falls back to; none of
        # them neutral, so released and neutral can be told apart
        receiver = {3: 1400, 4: 1350, 5: 1300, 6: 1250}
        self.set_rc_from_map(receiver)

        neutral = near(1500)

        self.start_subtest("valid axes")
        wait_rc(0, 0, 500, 1000, {
            3: neutral,
            4: (1600, 1900),
            5: neutral,
            6: neutral,
        })

        self.start_subtest("INT16_MAX marks an axis invalid: channel released to the receiver")
        invalid = 32767  # INT16_MAX
        wait_rc(invalid, invalid, invalid, invalid, {
            3: near(receiver[3]),
            4: near(receiver[4]),
            5: near(receiver[5]),
            6: near(receiver[6]),
        })

        self.start_subtest("one invalid axis does not affect the others")
        wait_rc(1000, invalid, 500, invalid, {
            3: neutral,
            4: near(receiver[4]),
            5: (1600, 1900),
            6: near(receiver[6]),
        })

        self.set_rc_default()

    def LostManualControl(self):
        '''check pilot input failsafe only fires once pilot input has been received'''
        self.context_push()
        self.context_collect('STATUSTEXT')
        # the autotest framework's own RC input counts as pilot input,
        # so ignore the RC receiver to have none at all
        self.set_parameters({
            "RC_OPTIONS": 1,  # ignore RC receiver
            "MAV_GCS_SYSID": self.mav.source_system,
            "SCR_ENABLE": 1,
        })
        # overrides the throttle channel while SCR_USER1 is 1
        self.install_script_content_context("lost_manual_control_override.lua", """
local function update()
    if param:get("SCR_USER1") == 1 then
        rc:get_channel(3):set_override(1500)
    end
    return update, 100
end

return update, 100
""")
        self.reboot_sitl()
        self.wait_ready_to_arm()

        timeout = self.get_parameter("FS_PILOT_TIMEOUT")
        self.delay_sim_time(timeout + 3, reason="pilot input timeout to pass")
        if self.statustext_in_collections("Lost manual control") is not None:
            raise NotAchievedException("Lost manual control before any pilot input received")

        self.progress("Sending MANUAL_CONTROL")
        tstart = self.get_sim_time()
        tnow = tstart
        while tnow - tstart < 2:
            self.mav.mav.manual_control_send(
                1,  # target system
                0,  # forward
                0,  # lateral
                500,  # throttle
                0,  # yaw
                0,  # buttons
            )
            self.delay_sim_time(0.1, reason="MANUAL_CONTROL rate")
            tnow = self.get_sim_time()

        self.progress("Stopped sending MANUAL_CONTROL")
        self.wait_statustext("Lost manual control", timeout=10, check_context=True)

        self.start_subtest("re-arm while pilot input is still lost")
        self.context_clear_collection('STATUSTEXT')
        self.run_cmd(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, p1=1)
        self.wait_statustext("Arming motors", timeout=10, check_context=True)
        self.wait_statustext("Lost manual control", timeout=10, check_context=True)
        self.wait_statustext("Disarming motors", timeout=10, check_context=True)
        self.wait_disarmed(timeout=10)

        self.start_subtest("re-arm after armed pilot-input failsafe disarm and recovery")
        self.context_clear_collection('STATUSTEXT')
        # Resume MANUAL_CONTROL so pilot input recovers, then arm
        self.mav.mav.manual_control_send(1, 0, 0, 500, 0, 0)
        self.delay_sim_time(0.2, reason="allow pilot input failsafe to clear")
        self.arm_vehicle()
        # Keep sending MANUAL_CONTROL briefly and verify vehicle stays armed
        tstart = self.get_sim_time()
        while self.get_sim_time() - tstart < 1.5:
            self.mav.mav.manual_control_send(1, 0, 0, 500, 0, 0)
            self.delay_sim_time(0.1, reason="MANUAL_CONTROL while armed")
        self.assert_armed()
        # Stop sending MANUAL_CONTROL while armed -> should disarm
        self.wait_statustext("Lost manual control", timeout=10, check_context=True)
        self.wait_statustext("Disarming motors", timeout=10, check_context=True)
        self.wait_disarmed(timeout=10)
        # Re-arm while pilot input is still lost -> must disarm again
        self.context_clear_collection('STATUSTEXT')
        self.run_cmd(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, p1=1)
        self.wait_statustext("Arming motors", timeout=10, check_context=True)
        self.wait_statustext("Lost manual control", timeout=10, check_context=True)
        self.wait_statustext("Disarming motors", timeout=10, check_context=True)
        self.wait_disarmed(timeout=10)

        self.start_subtest("scripted RC overrides")
        # start again with no pilot input received and no failsafe;
        # the reboot also empties the STATUSTEXT collection
        self.reboot_sitl()
        self.wait_ready_to_arm()

        self.set_parameter("SCR_USER1", 1)
        self.delay_sim_time(timeout + 3, reason="script overriding RC")
        if self.statustext_in_collections("Lost manual control") is not None:
            raise NotAchievedException("Lost manual control while script overriding RC")

        self.set_parameter("SCR_USER1", 0)
        self.progress("Script stopped overriding RC")
        self.wait_statustext("Lost manual control", timeout=10, check_context=True)
        self.context_pop()
        self.reboot_sitl()

    def FailsafeRearm(self):
        '''check latched Sub failsafes re-evaluate on re-arm and recover cleanly'''

        self.start_subtest("EKF failsafe re-arm")
        self.context_push()
        self.context_collect('STATUSTEXT')
        self.set_parameter("FS_EKF_ACTION", 2)  # Disarm
        self.change_mode("ALT_HOLD")
        self.wait_ready_to_arm()
        self.arm_vehicle()

        self.progress("Injecting compass and GPS velocity faults")
        self.set_parameters({
            "SIM_MAG_ALY_HGT": 1000,
            "SIM_MAG_ALY_X": -1000,
            "SIM_GPS1_GLTV_X": 30,
        })
        self.wait_statustext("Disarming motors", timeout=15, check_context=True)
        self.wait_disarmed(timeout=10)

        # Re-arm twice while EKF is still bad: must disarm every time
        for attempt in (1, 2):
            self.progress(f"Re-arm attempt {attempt} while EKF is still bad")
            self.context_clear_collection('STATUSTEXT')
            self.run_cmd(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, p1=1)
            self.wait_statustext("Arming motors", timeout=10, check_context=True)
            self.wait_statustext("Disarming motors", timeout=10, check_context=True)
            self.wait_disarmed(timeout=10)

        self.context_pop()
        self.reboot_sitl()

        self.start_subtest("GCS failsafe re-arm")
        self.context_push()
        self.context_collect('STATUSTEXT')
        self.set_parameters({
            "MAV_GCS_SYSID": self.mav.source_system,
            "FS_GCS_ENABLE": 2,  # FS_GCS_DISARM
            "FS_GCS_TIMEOUT": 1,
        })
        self.change_mode("ALT_HOLD")
        self.wait_ready_to_arm()
        self.arm_vehicle()

        self.progress("Stopping GCS heartbeats")
        self.set_heartbeat_rate(0)
        self.wait_statustext("Disarming motors", timeout=15, check_context=True)
        self.wait_disarmed(timeout=10)

        # Re-arm while GCS heartbeat is still missing: must disarm again
        self.progress("Re-arming while GCS heartbeat is still lost")
        self.context_clear_collection('STATUSTEXT')
        self.run_cmd(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, p1=1)
        self.wait_statustext("Arming motors", timeout=10, check_context=True)
        self.wait_statustext("Disarming motors", timeout=10, check_context=True)
        self.wait_disarmed(timeout=10)

        # Restore GCS heartbeat -> failsafe clears and re-arming stays armed
        self.progress("Restoring GCS heartbeats and verifying recovery")
        self.set_heartbeat_rate(self.speedup)
        self.wait_statustext("GCS Failsafe Cleared", timeout=15, check_context=True)
        self.arm_vehicle()
        self.delay_sim_time(2, reason="verify vehicle stays armed after GCS recovery")
        self.assert_armed()
        self.disarm_vehicle()
        self.context_pop()

        self.start_subtest("Depth sensor health failsafe re-arm")
        self.context_push()
        self.context_collect('STATUSTEXT')
        self.wait_ready_to_arm()
        self.change_mode("SURFACE")

        self.progress("Disabling barometer while disarmed in SURFACE")
        self.set_parameter("SIM_BARO_DISABLE", 1)
        self.wait_statustext("Depth sensor error!", timeout=10, check_context=True)
        self.wait_mode("MANUAL", timeout=10)

        # Reselect SURFACE while disarmed and baro is still unhealthy, then arm
        self.change_mode("SURFACE")
        self.context_clear_collection('STATUSTEXT')
        self.run_cmd(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, p1=1, p2=21196)
        self.wait_armed(timeout=10)
        self.wait_statustext("Depth sensor error!", timeout=10, check_context=True)
        self.wait_mode("MANUAL", timeout=10)
        self.disarm_vehicle()

        # Restore barometer and verify arming in ALT_HOLD holds (does not fall back to MANUAL)
        self.progress("Restoring barometer and verifying recovery")
        self.set_parameter("SIM_BARO_DISABLE", 0)
        self.delay_sim_time(2, reason="allow depth sensor health to recover")
        self.change_mode("ALT_HOLD")
        self.context_clear_collection('STATUSTEXT')
        self.arm_vehicle()
        self.delay_sim_time(2, reason="verify ALT_HOLD holds after baro recovery")
        self.wait_mode("ALT_HOLD", timeout=5)
        self.disarm_vehicle()
        self.context_pop()

        self.start_subtest("Leak failsafe re-arm")
        self.context_push()
        self.context_collect('STATUSTEXT')
        self.set_parameters({
            "LEAK1_PIN": 50,
            "LEAK1_LOGIC": 0,  # dry when pin reads 0
            "FS_LEAK_ENABLE": 2,  # FS_LEAK_SURFACE
        })
        self.reboot_sitl()
        self.wait_ready_to_arm()
        # Dive underwater so SURFACE mode does not immediately complete to ALT_HOLD
        self.dive(-5, mode="ALT_HOLD")
        self.disarm_vehicle()
        self.change_mode("MANUAL")

        # Trigger leak while disarmed: latches failsafe.leak without switching mode
        self.progress("Triggering leak while disarmed in MANUAL")
        self.set_parameter("LEAK1_LOGIC", 1)
        self.wait_statustext("Leak Detected", timeout=10, check_context=True)
        self.wait_mode("MANUAL", timeout=5)

        # Arm while leak is still active: must re-evaluate and switch to SURFACE
        self.arm_vehicle()
        self.wait_mode("SURFACE", timeout=10)

        # Disarm, return to MANUAL, re-arm while still leaking -> must SURFACE again
        self.disarm_vehicle()
        self.change_mode("MANUAL")
        self.arm_vehicle()
        self.wait_mode("SURFACE", timeout=10)
        self.disarm_vehicle()

        # Clear leak and verify arming in MANUAL stays in MANUAL
        self.progress("Clearing leak and verifying recovery")
        self.set_parameter("LEAK1_LOGIC", 0)
        # AP_LeakDetector holds _status true for LEAKDETECTOR_COOLDOWN_MS (3s)
        self.delay_sim_time(4, reason="allow leak detector cooldown to expire")
        self.change_mode("MANUAL")
        self.arm_vehicle()
        self.delay_sim_time(2, reason="verify MANUAL holds after leak clears")
        self.wait_mode("MANUAL", timeout=5)
        self.disarm_vehicle()
        self.context_pop()

        self.start_subtest("Radio failsafe re-arm")
        self.context_push()
        self.context_collect('STATUSTEXT')
        self.set_parameters({
            "FS_GCS_ENABLE": 0,
            "FS_THR_ENABLE": 2,  # FS_THR_SURFACE
            "RC_PROTOCOLS": 1,
        })
        self.wait_ready_to_arm()
        # Dive underwater so SURFACE mode holds instead of immediately completing
        self.dive(-5, mode="ALT_HOLD")
        self.disarm_vehicle()
        self.change_mode("MANUAL")

        # Trigger RC failsafe while disarmed -> switches to SURFACE
        self.progress("Triggering RC failsafe while disarmed")
        self.set_parameter("SIM_RC_FAIL", 1)
        self.wait_statustext("RC Failsafe", timeout=10, check_context=True)
        self.wait_mode("SURFACE", timeout=10)

        # Switch back to MANUAL while disarmed, force-arm while RC is still lost
        self.change_mode("MANUAL")
        self.context_clear_collection('STATUSTEXT')
        self.run_cmd(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, p1=1, p2=21196)
        self.wait_armed(timeout=10)
        self.wait_statustext("RC Failsafe", timeout=10, check_context=True)
        self.wait_mode("SURFACE", timeout=10)
        self.disarm_vehicle()

        # Restore RC and verify arming in MANUAL stays in MANUAL
        self.progress("Restoring RC and verifying recovery")
        self.set_parameter("SIM_RC_FAIL", 0)
        self.wait_statustext("Radio Failsafe Cleared", timeout=10, check_context=True)
        self.change_mode("MANUAL")
        self.arm_vehicle()
        self.delay_sim_time(2, reason="verify MANUAL holds after RC recovery")
        self.wait_mode("MANUAL", timeout=5)
        self.disarm_vehicle()
        self.context_pop()

        self.start_subtest("Terrain failsafe re-arm")
        self.context_push()
        self.context_collect('STATUSTEXT')
        self.set_parameters({
            "RNGFND1_MAX": 50,
            "CIRCLE_RADIUS_M": 1,  # 1m so AUTO enters Auto_Circle immediately
        })
        self.dive(-5, mode="ALT_HOLD")
        self.upload_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_LOITER_TURNS, 0, 0, 20, {
                "frame": mavutil.mavlink.MAV_FRAME_GLOBAL_TERRAIN_ALT,
                "p1": 10,
            }),
        ])
        self.change_mode("AUTO")
        self.delay_sim_time(2, reason="wait for AUTO circle mission to start")

        # Point rangefinder forward so downward rangefinder is NotConnected
        # (non-recoverable -> FS_TERRAIN_DISARM after 5s timeout)
        self.progress("Disabling downward rangefinder to trigger terrain failsafe")
        self.set_parameter("RNGFND1_ORIENT", 0)
        self.wait_statustext("Failsafe terrain triggered", timeout=15, check_context=True)
        self.wait_statustext("Disarming motors", timeout=10, check_context=True)
        self.wait_disarmed(timeout=10)

        # Re-arm in AUTO while terrain data is still unavailable: must re-trigger and disarm
        self.progress("Re-arming in AUTO while terrain data is still missing")
        self.context_clear_collection('STATUSTEXT')
        self.arm_vehicle()
        self.wait_statustext("Failsafe terrain triggered", timeout=15, check_context=True)
        self.wait_statustext("Disarming motors", timeout=10, check_context=True)
        self.wait_disarmed(timeout=10)

        # Restore downward rangefinder and verify re-arming holds (no stale timestamp disarm)
        self.progress("Restoring downward rangefinder and verifying recovery")
        self.change_mode("ALT_HOLD")
        self.set_parameter("RNGFND1_ORIENT", 25)
        self.delay_sim_time(1, reason="allow downward rangefinder readings to resume")
        self.change_mode("AUTO")
        self.context_clear_collection('STATUSTEXT')
        self.arm_vehicle()
        self.delay_sim_time(6, reason="verify AUTO stays armed past FS_TERRAIN_TIMEOUT_MS")
        self.assert_armed()
        self.disarm_vehicle()
        self.context_pop()

    # Tests actions and logic behind the radio failsafe
    def ThrottleFailsafe(self):
        '''Test RC and RC Failsafe'''
        # disable GCS and enable RC
        self.set_parameter('FS_GCS_ENABLE', 0)
        self.set_parameter('RC_PROTOCOLS', 1)
        self.set_heartbeat_rate(0)
        # Trigger an RC failure with the failsafe disabled. Verify no action taken.
        self.start_subtest("Radio failsafe disabled test: FS_THR_ENABLE=0 should take no failsafe action")
        self.set_parameter('FS_THR_ENABLE', 0)
        self.set_parameter("SIM_RC_FAIL", 1)
        self.wait_ready_to_arm()
        # Switch RC failsafe action to SURFACE, should take action since we are in RC failsafe
        self.set_parameter('FS_THR_ENABLE', 2)
        self.wait_mode("SURFACE")
        self.progress("Completed Radio failsafe disabled test")

    def Surftrak(self):
        """Test SURFTRAK mode"""

        self.assert_parameter_value('RNGFND1_MAX', 30)

        # Something closer to Bar30 noise
        self.set_parameter("SIM_BARO_RND", 0.01)

        # Dive to -5m, outside of rangefinder range, will act like ALT_HOLD
        self.dive(-5, timeout=60)
        self.context_collect('STATUSTEXT')
        self.change_mode(21)
        self.wait_statustext('waiting for a rangefinder reading', check_context=True)
        self.context_clear_collection('STATUSTEXT')
        self.watch_altitude_maintained()

        # Move into range, should set a rangefinder target and maintain it
        self.set_rc(Joystick.Throttle, 1300)
        self.wait_altitude(altitude_min=-26, altitude_max=-25, relative=False, timeout=60)
        self.set_rc(Joystick.Throttle, 1500)
        self.delay_sim_time(4, reason="rangefinder target to settle")
        self.wait_statustext('rangefinder target is', check_context=True)
        self.context_clear_collection('STATUSTEXT')
        self.watch_distance_maintained()

        # Move a few meters, should apply a delta and maintain the new rangefinder target
        self.set_rc(Joystick.Throttle, 1300)
        self.wait_altitude(altitude_min=-31, altitude_max=-30, relative=False, timeout=60)
        self.set_rc(Joystick.Throttle, 1500)
        self.delay_sim_time(4, reason="rangefinder target to settle")
        self.wait_statustext('rangefinder target is', check_context=True)
        self.watch_distance_maintained()

        # Disarm, allowing the vehicle to drift up
        self.disarm_vehicle()
        self.delay_sim_time(5, reason="vehicle to drift upward")

        # Re-arm. The vehicle should get a new rangefinder target and maintain distance
        self.arm_vehicle()
        self.watch_distance_maintained()

        self.disarm_vehicle()

    def prepare_synthetic_seafloor_test(self, sea_floor_depth, rf_target, config_bundle=1):
        self.set_parameters({
            "SCR_ENABLE": 1,
            "RNGFND1_TYPE": 36,
            "RNGFND1_ORIENT": 25,
            "RNGFND1_MIN": 0.10,
            "RNGFND1_MAX": 30.00,
            "SCR_USER1": config_bundle,     # Configuration bundle, sets noise and terrain profile
            "SCR_USER2": sea_floor_depth,   # Depth in meters
            "SCR_USER3": 101,               # Output log records
            "SCR_USER4": rf_target,         # Rangefinder target in meters
        })

        self.install_example_script_context("sub_test_synthetic_seafloor.lua")

        # Reboot to enable scripting.
        self.reboot_sitl()
        self.set_rc_default()
        self.wait_ready_to_arm()

    def watch_true_distance_maintained(self, match_distance, delta=0.3, timeout=5.0, final_waypoint=0):
        """Watch and wait for the rangefinder reading to be maintained"""

        def get_true_distance():
            """Return the True distance from the simulated range finder"""
            m_true = self.assert_receive_message('STATUSTEXT', timeout=3.0)
            match = RE_TR_SEARCH.search(m_true.text)
            if not match:
                return None
            return float(match.group(1))

        tstart = self.get_sim_time_cached()
        self.progress(f'Distance to be watched: {match_distance:.2f} (+/- {delta:.2f})')
        max_delta = 0.0

        while True:
            timed_out = self.get_sim_time_cached() - tstart > timeout
            # If final_waypoint>0 then timeout is failure, otherwise success
            if timed_out and final_waypoint > 0:
                raise NotAchievedException(
                    f"Mission not complete: want waypoint {final_waypoint}, "
                    f"only made it to waypoint {self.mav.waypoint_current()}")
            if timed_out:
                self.progress(f'Distance hold done. Max delta:{max_delta:.2f}m')
                return

            true_distance = get_true_distance()
            if true_distance is None:
                continue
            match_delta = abs(true_distance - match_distance)
            if match_delta > max_delta:
                max_delta = match_delta
            if match_delta > delta:
                raise NotAchievedException(
                    f"Distance not maintained: want {match_distance:.2f} (+/- {delta:.2f}) "
                    f"got={true_distance:.2f} ({match_delta:.2f})")
            if final_waypoint > 0:
                if self.mav.waypoint_current() >= final_waypoint:
                    self.progress(f'Distance hold during mission done. Max delta:{max_delta:.2f}m')
                    return

    def SimTerrainSurftrak(self):
        """Move at a constant height above synthetic sea floor"""

        sea_floor_depth = 50    # Depth of sea floor at location of test
        match_distance = 15     # Desired sub distance from sea floor
        start_altitude = -sea_floor_depth+match_distance
        end_altitude = start_altitude
        validation_delta = 1.5  # Largest allowed distance between sub height and desired height

        # Load the synthetic seafloor, this will push a context and reboot
        self.prepare_synthetic_seafloor_test(sea_floor_depth, match_distance)

        # Dive to match_distance off the bottom in preparation for the mission
        self.dive(start_altitude)

        # Turn on surftrak and move around
        self.change_mode(21)

        # Go south over the ridge.
        self.reach_heading_manual(180)
        self.set_rc(Joystick.Forward, 1650)
        self.watch_true_distance_maintained(match_distance, delta=validation_delta, timeout=60)
        self.set_rc(Joystick.Forward, 1500)

        # Shift west a bit
        self.reach_heading_manual(270)
        self.set_rc(Joystick.Forward, 1650)
        self.watch_true_distance_maintained(match_distance, delta=validation_delta, timeout=5)
        self.set_rc(Joystick.Forward, 1500)

        # Go south past the ridge
        self.reach_heading_manual(180)
        self.set_rc(Joystick.Forward, 1650)
        self.watch_true_distance_maintained(match_distance, delta=validation_delta, timeout=60)

        # The mission ends at end_altitude. Do a check to ensure that the sub is at this altitude
        self.wait_altitude(altitude_min=end_altitude-validation_delta/2, altitude_max=end_altitude+validation_delta/2,
                           relative=False, timeout=1)

        self.set_rc(Joystick.Forward, 1500)

        # Disarm before context pop
        self.disarm_vehicle()

    def fly_mission_NAV_LOITER_TURNS(self, ccw=False, radius_m=15, depth_m=10):
        '''run a mission containing a single LOITER_TURNS item, checking the
        circle is driven in the direction the mission item asks for.  A
        negative loiter radius asks for a counter-clockwise circle'''
        self.wait_ready_to_arm()
        circle_centre_loc = self.home_position_as_location()
        self.upload_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 0, 0, -depth_m),
            self.create_MISSION_ITEM_INT(
                mavutil.mavlink.MAV_CMD_NAV_LOITER_TURNS,
                p1=1,
                p3=-radius_m if ccw else radius_m,
                x=int(circle_centre_loc.lat*1e7),
                y=int(circle_centre_loc.lng*1e7),
                z=-depth_m,
                frame=mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
            ),
            (mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, 0),
        ])
        self.arm_vehicle()
        self.change_mode('AUTO')
        self.wait_current_waypoint(2)
        self.wait_circle_direction(circle_centre_loc, radius_m, ccw)
        self.disarm_vehicle(force=True)

    def mission_NAV_LOITER_TURNS(self):
        '''test that loiter turns basically works'''
        self.fly_mission_NAV_LOITER_TURNS()

    def mission_NAV_LOITER_TURNS_ccw(self):
        '''test that a negative loiter radius gives a counter-clockwise circle'''
        self.fly_mission_NAV_LOITER_TURNS(ccw=True)

    def SimTerrainMission(self):
        """Mission at a constant height above synthetic sea floor"""

        sea_floor_depth = 50    # Depth of sea floor at location of test
        match_distance = 15     # Desired sub distance from sea floor
        start_altitude = -sea_floor_depth+match_distance
        end_altitude = start_altitude
        validation_delta = 1.5  # Largest allowed distance between sub height and desired height

        # Load the synthetic seafloor, this will push a context and reboot
        self.prepare_synthetic_seafloor_test(sea_floor_depth, match_distance)

        # The synthetic seafloor has an east-west ridge south of the sub.
        # The mission contained in terrain_mission.txt instructs the sub
        # to remain at 15m above the seafloor and travel south over the
        # ridge. Then the sub moves west and travels north over the ridge.
        filename = "terrain_mission.txt"
        self.load_mission(filename)

        # Dive to match_distance off the bottom in preparation for the mission
        self.dive(start_altitude)
        self.change_mode('AUTO')
        self.watch_true_distance_maintained(match_distance, delta=validation_delta, timeout=500.0, final_waypoint=4)

        # The mission ends at end_altitude. Do a check to ensure that the sub is at this altitude.
        self.wait_altitude(altitude_min=end_altitude-validation_delta/2, altitude_max=end_altitude+validation_delta/2,
                           relative=False, timeout=1)

        # Disarm before context pop
        self.disarm_vehicle()

    def ModeChanges(self, delta=0.2):
        """Check if alternating between ALTHOLD, STABILIZE, POSHOLD and SURFTRAK (mode 21) affects altitude"""
        self.wait_ready_to_arm()
        self.arm_vehicle()
        # zero buoyancy and no baro noise
        self.set_parameter("SIM_BUOYANCY", 0)
        self.set_parameter("SIM_BARO_RND", 0)
        # dive a bit to make sure we are not surfaced
        self.change_mode('STABILIZE')
        self.set_rc(Joystick.Throttle, 1350)
        self.delay_sim_time(10, reason="vehicle to dive")
        self.set_rc(Joystick.Throttle, 1500)
        self.delay_sim_time(3, reason="vehicle to settle after dive")
        # start the test itself, go through some modes and check if anything changes
        previous_altitude = self.assert_receive_message('VFR_HUD').alt
        self.change_mode('ALT_HOLD')
        self.delay_sim_time(2, reason="ALT_HOLD to take effect")
        self.change_mode('POSHOLD')
        self.delay_sim_time(2, reason="POSHOLD to take effect")
        self.change_mode('STABILIZE')
        self.delay_sim_time(2, reason="STABILIZE to take effect")
        self.change_mode(21)
        self.delay_sim_time(2, reason="SURFTRAK to take effect")
        self.change_mode('ALT_HOLD')
        self.delay_sim_time(2, reason="ALT_HOLD to take effect")
        self.change_mode('STABILIZE')
        self.delay_sim_time(2, reason="STABILIZE to take effect")
        self.change_mode('ALT_HOLD')
        self.delay_sim_time(2, reason="ALT_HOLD to take effect")
        self.change_mode(21)
        self.delay_sim_time(2, reason="SURFTRAK to take effect")
        self.change_mode('MANUAL')
        self.disarm_vehicle()
        final_altitude = self.assert_receive_message('VFR_HUD').alt
        if abs(previous_altitude - final_altitude) > delta:
            raise NotAchievedException(
                f"Changing modes affected depth with no throttle input!, "
                f"started at {previous_altitude}, ended at {final_altitude}"
            )

    def PositionHold(self):
        """Test POSHOLD mode"""
        self.wait_ready_to_arm()
        self.arm_vehicle()
        # point North
        self.reach_heading_manual(0)
        self.change_mode('POSHOLD')

        # dive a little
        self.set_rc(Joystick.Throttle, 1300)
        self.delay_sim_time(3, reason="vehicle to dive")
        self.set_rc(Joystick.Throttle, 1500)
        self.delay_sim_time(2, reason="vehicle to settle")

        # Save starting point
        self.assert_receive_message('GLOBAL_POSITION_INT', timeout=5)
        start_pos = self.get_location()
        # Hold in perfect conditions
        self.progress("Testing position hold in perfect conditions")
        self.delay_sim_time(10, reason="position hold measurement period")
        distance_m = self.get_distance(start_pos, self.get_location())
        if distance_m > 1:
            raise NotAchievedException(f"Position Hold was unable to keep position in calm waters within 1 meter after 10 seconds, drifted {distance_m} meters")  # noqa

        # Hold in 1 m/s current
        self.progress("Testing position hold in current")
        self.set_parameter("SIM_WIND_SPD", 1)
        self.set_parameter("SIM_WIND_T", 1)
        self.delay_sim_time(10, reason="drift measurement in 1m/s current")
        distance_m = self.get_distance(start_pos, self.get_location())
        if distance_m > 1:
            raise NotAchievedException(f"Position Hold was unable to keep position in 1m/s current within 1 meter after 10 seconds, drifted {distance_m} meters")  # noqa

        # Move forward slowly in 1 m/s current
        start_pos = self.get_location()
        self.progress("Testing moving forward in position hold in 1m/s current")
        self.set_rc(Joystick.Forward, 1600)
        self.delay_sim_time(10, reason="forward movement")
        distance_m = self.get_distance(start_pos, self.get_location())
        bearing = self.get_bearing(start_pos, self.get_location())
        if distance_m < 2 or (bearing > 30 and bearing < 330):
            raise NotAchievedException(f"Position Hold was unable to move north 2 meters, moved {distance_m} at {bearing} degrees instead")  # noqa
        self.disarm_vehicle()

    def MotorThrustHoverParameterIgnore(self):
        """Test if we are ignoring MOT_THST_HOVER parameter"""

        # Test default parameter value
        mot_thst_hover_value = self.get_parameter("MOT_THST_HOVER")
        if mot_thst_hover_value != 0.5:
            raise NotAchievedException(f"Unexpected default MOT_THST_HOVER parameter value {mot_thst_hover_value}")

        # Test if parameter is being ignored
        for value in [0.25, 0.75]:
            self.set_parameter("MOT_THST_HOVER", value)
            self.AltitudeHold()

    def MotorDetect(self):
        '''Test MOTOR_DETECT mode detects and saves thruster directions'''
        self.context_push()
        self.context_collect('STATUSTEXT')

        def run_motor_detect(expected_directions, expected_texts):
            self.context_clear_collection('STATUSTEXT')
            self.change_mode(20)  # MOTOR_DETECT
            self.wait_ready_to_arm()
            self.arm_vehicle()
            self.wait_statustext('Motor direction detection is complete', check_context=True, timeout=60)
            self.wait_disarmed()
            for text in expected_texts:
                self.wait_statustext(text, check_context=True)
            for i, direction in enumerate(expected_directions, 1):
                self.assert_parameter_value('MOT_%u_DIRECTION' % i, direction)

        # Default frame has 6 motors
        all_ok = ['Thruster %u is ok!' % i for i in range(1, 7)]

        self.start_subtest('Default frame: every thruster is wired correctly')
        run_motor_detect([1] * 6, all_ok)

        self.start_subtest('A stale reversed direction is cleared')
        self.set_parameter('MOT_3_DIRECTION', -1)
        run_motor_detect([1] * 6, all_ok)

        self.start_subtest('Thrusters move with MOT_PWM_TYPE PWMRange')
        self.set_parameter('MOT_PWM_TYPE', 8)
        self.reboot_sitl()
        run_motor_detect([1] * 6, all_ok)

        self.start_subtest('A physically reversed thruster is detected')
        # with PWMAngle the thruster output goes through SRV_Channel,
        # so SERVO3_REVERSED swaps the direction thruster 3 spins
        self.set_parameters({
            'MOT_PWM_TYPE': 9,
            'SERVO3_REVERSED': 1,
        })
        self.reboot_sitl()
        run_motor_detect([1, 1, -1, 1, 1, 1], ['Thruster 3 is reversed! Saving it!'])

        self.context_pop()
        self.reboot_sitl()

    def SIMCompare(self):
        '''compare logged EKF2 and EKF3 estimates against simulator truth'''
        self.set_parameters({
            'AHRS_EKF_TYPE': 3,
            'EK2_ENABLE': 1,
            'EK3_ENABLE': 1,
        })
        self.reboot_sitl()

        # dive and translate to give the estimators something to track:
        self.wait_ready_to_arm()
        self.arm_vehicle()
        self.set_rc(Joystick.Throttle, 1600)
        self.set_rc(Joystick.Forward, 1600)
        self.set_rc(Joystick.Lateral, 1550)
        self.wait_distance(30, accuracy=7, timeout=200)
        self.set_rc(Joystick.Yaw, 1550)
        self.wait_heading(0)
        self.set_rc(Joystick.Yaw, 1500)
        self.set_rc(Joystick.Forward, 1500)
        self.set_rc(Joystick.Lateral, 1500)
        self.set_rc(Joystick.Throttle, 1500)
        self.delay_sim_time(2, reason="vehicle to settle")
        self.disarm_vehicle()

        self.assert_ekfs_match_sim_state()

    def DiveManual(self):
        '''Dive manual'''
        self.wait_ready_to_arm()
        self.arm_vehicle()

        self.set_rc(Joystick.Throttle, 1600)
        self.set_rc(Joystick.Forward, 1600)
        self.set_rc(Joystick.Lateral, 1550)

        self.wait_distance(50, accuracy=7, timeout=200)
        self.set_rc(Joystick.Yaw, 1550)

        self.wait_heading(0)
        self.set_rc(Joystick.Yaw, 1500)

        self.wait_distance(50, accuracy=7, timeout=100)
        self.set_rc(Joystick.Yaw, 1550)

        self.wait_heading(0)
        self.set_rc(Joystick.Yaw, 1500)
        self.set_rc(Joystick.Forward, 1500)
        self.set_rc(Joystick.Lateral, 1100)

        self.wait_distance(75, accuracy=7, timeout=100)
        self.set_rc_default()

        self.disarm_vehicle()
        self.progress("Manual dive OK")

        m = self.assert_receive_message('SCALED_PRESSURE3')

        # Note this temperature matches the output of the Atmospheric Model for Air currently
        # And should be within 1 deg C of 40 degC
        if (m.temperature < 3900) or (4100 < m.temperature):
            raise NotAchievedException(f"Did not get correct TSYS01 temperature: Got {m.temperature}")

    def DiveMission(self):
        '''Dive mission'''
        filename = "sub_mission.txt"
        self.progress(f"Executing mission {filename}")
        self.load_mission(filename)
        self.set_rc_default()

        self.arm_vehicle()

        self.change_mode('AUTO')

        self.wait_waypoint(1, 5, max_dist_to_final_wp_m=5)

        self.disarm_vehicle()

        self.progress("Mission OK")

    def GripperMission(self):
        '''Test gripper mission items'''
        self.load_mission("sub-gripper-mission.txt")
        self.wait_ready_to_arm()
        self.arm_vehicle()
        self.change_mode('AUTO')
        self.wait_waypoint(1, 2, max_dist_to_final_wp_m=5)
        self.wait_statustext("Gripper Grabbed", timeout=60)
        self.wait_waypoint(1, 4, max_dist_to_final_wp_m=5)
        self.wait_statustext("Gripper Released", timeout=60)
        self.wait_waypoint(1, 6, max_dist_to_final_wp_m=5)
        self.disarm_vehicle()

    def SET_POSITION_TARGET_GLOBAL_INT(self):
        '''Move vehicle using SET_POSITION_TARGET_GLOBAL_INT'''
        self.change_mode('GUIDED')
        self.wait_ready_to_arm()
        self.arm_vehicle()

        startpos = self.assert_receive_message('GLOBAL_POSITION_INT')

        lat = 5
        lon = 5
        alt = -10

        # send a position-control command
        self.mav.mav.set_position_target_global_int_send(
            0, # timestamp
            1, # target system_id
            1, # target component id
            mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
            0b1111111111111000, # mask specifying use-only-lat-lon-alt
            lat, # lat
            lon, # lon
            alt, # alt
            0, # vx
            0, # vy
            0, # vz
            0, # afx
            0, # afy
            0, # afz
            0, # yaw
            0, # yawrate
        )

        tstart = self.get_sim_time()
        while True:
            if self.get_sim_time_cached() - tstart > 200:
                raise NotAchievedException("Did not move far enough")
            pos = self.assert_receive_message('GLOBAL_POSITION_INT')
            delta = self.get_distance_int(startpos, pos)
            self.progress(f"delta={delta} (want >10)")
            if delta > 10:
                break
        self.change_mode('MANUAL')
        self.disarm_vehicle()

    def DoubleCircle(self):
        '''Test entering circle twice'''
        self.change_mode('CIRCLE')
        self.wait_ready_to_arm()
        self.arm_vehicle()
        self.change_mode('STABILIZE')
        self.change_mode('CIRCLE')
        self.disarm_vehicle()

    def default_parameter_list(self):
        ret = super(AutoTestSub, self).default_parameter_list()
        ret["FS_GCS_ENABLE"] = 0  # FIXME
        return ret

    def MAV_CMD_NAV_LOITER_UNLIM(self):
        '''test handling of MAV_CMD_NAV_LOITER_UNLIM received via mavlink'''
        for cmd in self.run_cmd, self.run_cmd_int:
            self.change_mode('CIRCLE')
            cmd(mavutil.mavlink.MAV_CMD_NAV_LOITER_UNLIM)
            self.assert_mode('POSHOLD')

    def MAV_CMD_NAV_LAND(self):
        '''test handling of MAV_CMD_NAV_LAND received via mavlink'''
        for cmd in self.run_cmd, self.run_cmd_int:
            self.change_mode('CIRCLE')
            cmd(mavutil.mavlink.MAV_CMD_NAV_LAND)
            self.assert_mode('SURFACE')

    def MAV_CMD_MISSION_START(self):
        '''test handling of MAV_CMD_MISSION_START received via mavlink'''
        self.upload_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 2000, 0, 0),
            (mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, 0),
        ])

        self.wait_ready_to_arm()
        self.arm_vehicle()
        for cmd in self.run_cmd, self.run_cmd_int:
            self.change_mode('CIRCLE')
            cmd(mavutil.mavlink.MAV_CMD_MISSION_START)
            self.assert_mode('AUTO')
        self.disarm_vehicle()

    def MAV_CMD_DO_CHANGE_SPEED(self):
        '''ensure vehicle changes speeds when DO_CHANGE_SPEED received'''
        items = [
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 0, 0, -3),  # Dive so we have constant drag
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 2000, 0, -1),
            (mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, 0),
        ]
        self.upload_simple_relhome_mission(items)
        self.wait_ready_to_arm()
        self.arm_vehicle()
        self.run_cmd(mavutil.mavlink.MAV_CMD_MISSION_START)
        self.progress("SENT MISSION START")
        self.wait_mode('AUTO')
        self.wait_current_waypoint(2)  # wait after we finish diving to 3m
        for run_cmd in self.run_cmd, self.run_cmd_int:
            for speed in [1, 1.5, 0.5]:
                run_cmd(mavutil.mavlink.MAV_CMD_DO_CHANGE_SPEED, p2=speed)
                self.wait_groundspeed(speed-0.2, speed+0.2, minimum_duration=2, timeout=60)
        self.disarm_vehicle()

    def GPSForYaw(self):
        '''Test consumption of heading from NMEA GPS and its propagation to ATTITUDE'''

        self.load_default_params_file("sub-gps-for-yaw-nmea.parm")
        self.reboot_sitl()
        # wait for the vehicle to be ready
        self.wait_ready_to_arm()
        # make sure we are getting both GPS_RAW_INT and SIMSTATE
        simstate_m = self.assert_receive_message("SIMSTATE")
        real_yaw_deg = degrees(simstate_m.yaw)
        expected_yaw_deg = mavextra.wrap_180(real_yaw_deg + 30) # offset in the param file, in degrees
        # wait for GPS_RAW_INT to have a good fix
        self.wait_gps_fix_type_gte(3, message_type="GPS_RAW_INT", verbose=True)

        att_m = self.assert_receive_message("ATTITUDE")
        achieved_yaw_deg = mavextra.wrap_180(degrees(att_m.yaw))

        # ensure new reading propagated to ATTITUDE
        try:
            self.wait_heading(expected_yaw_deg)
        except NotAchievedException as e:
            raise NotAchievedException(
                f"Expected to get yaw consumed and at ATTITUDE (want {expected_yaw_deg} got {achieved_yaw_deg})"
            ) from e

    def VisoForYaw(self):
        ''' Test propagation of yaw from VisualOdom to EKF'''
        yaw_offset_deg = 50
        # Configure SITL to use Vicon
        self.customise_SITL_commandline(["--serial5=sim:vicon:"])

        # Configure EKF to use Vicon for yaw
        self.set_parameters({
            "VISO_TYPE": 1, # Vicon
            "SERIAL5_PROTOCOL": 1,
            "SIM_VICON_TMASK": 1,  # Send POSITION_ESTIMATE
            "EK3_SRC1_YAW": 6, # Tell EKF to use Vicon for yaw
        })
        self.reboot_sitl()

        self.wait_ready_to_arm()
        self.arm_vehicle()
        self.change_mode('STABILIZE')
        # Look east
        self.set_rc(Joystick.Yaw, 1600)
        self.wait_heading(90)
        self.set_rc(Joystick.Yaw, 1500)
        self.wait_yaw_speed(0, minimum_duration=1)

        prev_yaw_deg = self.get_heading()
        # Change to manual to prevent the vehicle from trying to correct yaw
        self.change_mode('MANUAL')
        self.set_parameters({
            'EK3_GYRO_P_NSE': 1.0, # Increased gyro noise makes EKF more sensitive to Vicon yaw
        })
        self.set_parameter('SIM_VICON_YAWERR', yaw_offset_deg)
        self.wait_heading(prev_yaw_deg + yaw_offset_deg, timeout=120)
        self.set_parameter('SIM_VICON_YAWERR', 0)
        self.wait_heading(prev_yaw_deg, timeout=120)

        self.disarm_vehicle()
        self.progress("VisualOdom for Yaw OK")

    def _MAV_CMD_CONDITION_YAW(self, run_cmd):
        self.arm_vehicle()
        self.change_mode('GUIDED')
        for angle in 5, 30, 60, 10:
            angular_rate = 10
            direction = 1
            relative_or_absolute = 0
            run_cmd(
                mavutil.mavlink.MAV_CMD_CONDITION_YAW,
                p1=angle,
                p2=angular_rate,
                p3=direction,
                p4=relative_or_absolute,  # 1 for relative, 0 for absolute
            )
            self.wait_heading(angle, minimum_duration=2)

        self.start_subtest('Relative angle')
        run_cmd(
            mavutil.mavlink.MAV_CMD_CONDITION_YAW,
            p1=0,
            p2=10,
            p3=1,
            p4=0,  # 1 for relative, 0 for absolute
        )
        self.wait_heading(0, minimum_duration=2)
        run_cmd(
            mavutil.mavlink.MAV_CMD_CONDITION_YAW,
            p1=20,
            p2=10,
            p3=1,
            p4=1,  # 1 for relative, 0 for absolute
        )
        self.wait_heading(20, minimum_duration=2)

        self.disarm_vehicle()

    def MAV_CMD_CONDITION_YAW(self):
        '''ensure vehicle yaws according to GCS command'''
        self._MAV_CMD_CONDITION_YAW(self.run_cmd)
        self._MAV_CMD_CONDITION_YAW(self.run_cmd_int)

    def MAV_CMD_DO_REPOSITION(self):
        """Move vehicle using MAV_CMD_DO_REPOSITION"""
        # Dive so that rangefinder is in range, required for MAV_FRAME_GLOBAL_TERRAIN_ALT
        start_altitude = -25
        self.dive(start_altitude)
        self.change_mode('GUIDED')

        loc = self.get_location()

        # Reposition, alt relative to surface
        loc = self.offset_location_ne(loc, 10, 10)
        loc.set_alt_m(start_altitude, AltFrame.ABOVE_HOME)
        self.send_do_reposition(loc)
        self.wait_location(loc, timeout=120)

        # Reposition, alt relative to seafloor.  The SITL seafloor is
        # ~50m deep here, so holding 25m above it is ~-25m AMSL.
        seafloor_depth = 50
        alt_above_seafloor = 25
        target_terrain = self.offset_location_ne(loc, 10, 10)
        target_terrain.set_alt_m(alt_above_seafloor, AltFrame.ABOVE_TERRAIN)
        target_global = self.offset_location_ne(loc, 10, 10)
        target_global.set_alt_m(alt_above_seafloor - seafloor_depth, AltFrame.ABSOLUTE)
        self.send_do_reposition(target_terrain)
        self.wait_location(target_global, timeout=120, height_accuracy=5)

        self.disarm_vehicle()

    def TerrainMission(self):
        """Mission using surface tracking"""

        self.assert_parameter_value('RNGFND1_MAX', 30)

        filename = "terrain_mission.txt"
        self.progress(f"Executing mission {filename}")
        self.load_mission(filename)
        self.set_rc_default()
        self.arm_vehicle()
        self.change_mode('AUTO')
        self.wait_waypoint(1, 4, max_dist_to_final_wp_m=5)

        # Expect sub to hover at final altitude
        self.wait_altitude(altitude_min=-37, altitude_max=-35, relative=False, minimum_duration=2, timeout=30)

        self.disarm_vehicle()
        self.progress("Mission OK")

    def wait_ekf_happy_const_pos(self, timeout=45):
        # All of these must be set for arming to happen in constant position mode:
        required_value = (mavutil.mavlink.EKF_ATTITUDE |
                          mavutil.mavlink.EKF_VELOCITY_HORIZ |
                          mavutil.mavlink.EKF_VELOCITY_VERT |
                          mavutil.mavlink.EKF_POS_VERT_ABS |
                          mavutil.mavlink.EKF_CONST_POS_MODE)

        # None of these bits must be set for arming to happen:
        error_bits = mavutil.mavlink.EKF_UNINITIALIZED

        self.wait_ekf_flags(required_value, error_bits, timeout=timeout)

    def wait_ready_to_arm_const_pos(self, timeout=120):
        self.progress("Waiting for ready to arm (constant position mode)")
        start = self.get_sim_time()
        self.wait_ekf_happy_const_pos(timeout=timeout)
        armable_time = self.get_sim_time() - start
        self.progress(f"Took {armable_time} seconds to become armable")
        self.total_waiting_to_arm_time += armable_time
        self.waiting_to_arm_count += 1

    def collected_msgs(self, msg_type):
        c = self.context_get()
        if msg_type not in c.collections:
            raise NotAchievedException(f"Not collecting ({msg_type})")
        return c.collections[msg_type]

    def SetGlobalOrigin(self):
        """Test SET_GPS_GLOBAL_ORIGIN mav msg"""
        self.set_parameters({
            'GPS1_TYPE': 0,             # Disable the GPS
            'EK3_SRC1_POSXY': 0,        # Make sure EK3_SRC parameters do not refer to a GPS
        })
        self.reboot_sitl()

        # Wait for the EKF to be happy in constant position mode
        self.wait_ready_to_arm_const_pos()

        if self.current_onboard_log_contains_message('ORGN'):
            raise NotAchievedException("Found unexpected ORGN message")

        self.context_collect('GPS_GLOBAL_ORIGIN')

        # This should set the EKF origin, write an ORGN msg to df and a GPS_GLOBAL_ORIGIN msg to MAVLink
        self.mav.mav.set_gps_global_origin_send(1, int(47.607584 * 1e7), int(-122.343911 * 1e7), 0)
        self.delay_sim_time(2, reason="EKF origin to be set")

        self.wait_current_onboard_log_contains_message('ORGN')

        num_mavlink_origin_msgs = len(self.collected_msgs('GPS_GLOBAL_ORIGIN'))
        if num_mavlink_origin_msgs != 1:
            raise NotAchievedException(f"Expected 1 GPS_GLOBAL_ORIGIN message, found {num_mavlink_origin_msgs}")

    def BackupOrigin(self):
        """Test AHRS_ORIGIN_LAT and AHRS_ORIGIN_LON parameters"""

        self.set_parameters({
            'GPS1_TYPE': 0,             # Disable GPS
            'EK3_SRC1_POSXY': 0,        # Make sure EK3_SRC parameters do not refer to GPS
            'EK3_SRC1_VELXY': 0,        # Make sure EK3_SRC parameters do not refer to GPS
            'AHRS_ORIGIN_LAT': 47.607584,
            'AHRS_ORIGIN_LON': -122.343911,
        })
        # the origin statustext is emitted early in the boot - with no
        # GPS configured the EKF does not wait for anything before
        # adopting the recorded origin - so collection must start
        # before the reboot or the text can be missed:
        self.context_collect('STATUSTEXT')
        self.reboot_sitl()

        # Wait for the EKF to be happy in constant position mode
        self.wait_ready_to_arm_const_pos()

        self.wait_statustext('AHRS: using recorded origin', check_context=True)

        # check that origin has been logged
        self.wait_current_onboard_log_contains_message('ORGN')

    def assert_mag_fusion_selection(self, expect_sel):
        """Get the most recent XKFS message and check the MAG_FUSION value"""
        self.progress(f"Expect mag fusion selection {expect_sel}")
        mlog = self.dfreader_for_current_onboard_log()
        found_sel = MagFuseSel.NOT_FUSING
        while True:
            m = mlog.recv_match(type='XKFS')
            if m is None:
                break
            found_sel = m.MAG_FUSION
        if found_sel != expect_sel:
            raise NotAchievedException(f"Expected mag fusion selection {expect_sel}, found {found_sel}")

    def FuseMag(self):
        """Test EK3_MAG_CAL values"""

        # WHEN_FLYING: switch to FUSE_MAG after sub is armed for 5 seconds; switch to FUSE_YAW on disarm
        self.set_parameters({'EK3_MAG_CAL': MagCal.WHEN_FLYING})
        self.reboot_sitl()
        self.wait_ready_to_arm()
        self.assert_mag_fusion_selection(MagFuseSel.FUSE_YAW)
        self.arm_vehicle()
        self.delay_sim_time(10, reason="mag fusion to switch to FUSE_MAG")
        self.assert_mag_fusion_selection(MagFuseSel.FUSE_MAG)
        self.disarm_vehicle()
        self.delay_sim_time(1, reason="mag fusion to revert to FUSE_YAW")
        self.assert_mag_fusion_selection(MagFuseSel.FUSE_YAW)

        # AFTER_FIRST_CLIMB: switch to FUSE_MAG after sub is armed and descends 0.5m; switch to FUSE_YAW on disarm
        self.set_parameters({'EK3_MAG_CAL': MagCal.AFTER_FIRST_CLIMB})
        self.reboot_sitl()
        self.wait_ready_to_arm()
        self.assert_mag_fusion_selection(MagFuseSel.FUSE_YAW)
        altitude = self.get_altitude(relative=True)
        self.arm_vehicle()
        self.set_rc(Joystick.Throttle, 1300)
        self.wait_altitude(altitude_min=altitude-4, altitude_max=altitude-3, relative=False, timeout=60)
        self.set_rc(Joystick.Throttle, 1500)
        self.assert_mag_fusion_selection(MagFuseSel.FUSE_MAG)
        self.disarm_vehicle()
        self.delay_sim_time(1, reason="mag fusion to revert to FUSE_YAW")
        self.assert_mag_fusion_selection(MagFuseSel.FUSE_YAW)

        # ALWAYS
        self.set_parameters({'EK3_MAG_CAL': MagCal.ALWAYS})
        self.reboot_sitl()
        self.wait_ready_to_arm()
        self.assert_mag_fusion_selection(MagFuseSel.FUSE_MAG)

        # GROUND_AND_INFLIGHT: anchor yaw to the compass while disarmed and stationary, holding the
        # heading while the field states are learned; the anchor releases on arm and returns on disarm
        self.set_parameters({'EK3_MAG_CAL': MagCal.GROUND_AND_INFLIGHT})
        self.reboot_sitl()
        self.wait_ready_to_arm()
        self.assert_mag_fusion_selection(MagFuseSel.FUSE_MAG_ANCHORED)
        heading = self.get_heading()
        self.delay_sim_time(30, reason="ground yaw to walk if unanchored")
        self.assert_mag_fusion_selection(MagFuseSel.FUSE_MAG_ANCHORED)
        self.assert_heading(heading, accuracy=5, heading_source='VFR_HUD')
        self.arm_vehicle()
        self.delay_sim_time(1, reason="yaw anchor to release")
        self.assert_mag_fusion_selection(MagFuseSel.FUSE_MAG)
        self.disarm_vehicle()
        self.delay_sim_time(1, reason="yaw anchor to re-engage")
        self.assert_mag_fusion_selection(MagFuseSel.FUSE_MAG_ANCHORED)

    def INA3221(self):
        '''test INA3221 driver'''
        self.set_parameters({
            "BATT2_MONITOR": 30,
            "BATT3_MONITOR": 30,
            "BATT4_MONITOR": 30,
        })
        self.reboot_sitl()
        self.set_parameters({
            "BATT2_I2C_ADDR": 0x42, # address defined in libraries/SITL/SIM_I2C.cpp
            "BATT2_I2C_BUS": 1,
            "BATT2_CHANNEL": 1,

            "BATT3_I2C_ADDR": 0x42,
            "BATT3_I2C_BUS": 1,
            "BATT3_CHANNEL": 2,

            "BATT4_I2C_ADDR": 0x42,
            "BATT4_I2C_BUS": 1,
            "BATT4_CHANNEL": 3,
        })
        self.reboot_sitl()

        seen_1 = False
        seen_3 = False
        tstart = self.get_sim_time()
        while not (seen_1 and seen_3):
            m = self.assert_receive_message('BATTERY_STATUS')
            if self.get_sim_time() - tstart > 10:
                # expected to take under 1 simulated second, but don't hang if
                # e.g. the driver gets stuck
                raise NotAchievedException("INA3221 status timeout")
            if m.id == 1:
                self.assert_message_field_values(m, {
                    # values close to chip limits
                    "voltages[0]": int(25 * 1000), # millivolts
                    "current_battery": int(160 * 100), # centi-amps
                }, epsilon=10) # allow rounding
                seen_1 = True
            # id 2 is the first simulated battery current/voltage
            if m.id == 3:
                self.assert_message_field_values(m, {
                    # values different from above to test channel switching
                    "voltages[0]": int(3.14159 * 1000), # millivolts
                    "current_battery": int(2.71828 * 100), # centi-amps
                }, epsilon=10) # allow rounding
                seen_3 = True

    def wait_for_stop(self):
        """Watch the sub slow down and stop"""
        tstart = self.get_sim_time_cached()
        lstart = self.get_location()

        dmax = 0
        dprev = 0

        while True:
            self.delay_sim_time(1, reason="movement measurement interval")

            dcurr = self.get_distance(lstart, self.get_location())

            if dcurr - dmax < -0.2:
                raise NotAchievedException(f"Bounced back from {dmax:.2f}m to {dcurr:.2f}m")
            if dcurr > dmax:
                dmax = dcurr

            if abs(dcurr - dprev) < 0.1:
                self.progress(f"Stopping distance {dcurr:.2f}m, less than {self.get_sim_time_cached() - tstart:.2f}s")
                return

            if self.get_sim_time_cached() - tstart > 10:
                raise NotAchievedException("Took to long to stop")

            dprev = dcurr

    def PosHoldBounceBack(self):
        """Test for bounce back in POSHOLD mode"""
        self.wait_ready_to_arm()
        self.arm_vehicle()

        # dive a little
        self.set_rc(Joystick.Throttle, 1300)
        self.delay_sim_time(3, reason="vehicle to dive")
        self.set_rc(Joystick.Throttle, 1500)
        self.delay_sim_time(2, reason="vehicle to settle")

        # hold position
        self.change_mode('POSHOLD')

        for pilot_speed in range(50, 251, 100):
            # set max speed
            self.set_parameter('PILOT_SPEED', pilot_speed)

            # try different stick values, resulting speed is ~ max_speed * effort * gain
            for pwm in range(1700, 1901, 100):
                self.progress(f'PILOT_SPEED {pilot_speed}, forward pwm {pwm}')
                self.set_rc(Joystick.Forward, pwm)
                self.delay_sim_time(3, reason="forward movement")
                self.set_rc(Joystick.Forward, 1500)
                self.wait_for_stop()

        self.disarm_vehicle()

    def SHT3X(self):
        '''test for the SHT3X temperature/hygro driver'''
        self.set_parameters({
            'TEMP1_TYPE': 8,
            'TEMP1_ADDR': 0x44,
            'TEMP_LOG': 1,
        })
        self.reboot_sitl()
        self.context_push()
        self.set_parameter('LOG_DISARMED', 1)
        self.delay_sim_time(10, reason="temperature data to be logged")
        self.context_pop()

        dfreader = self.dfreader_for_current_onboard_log()
        temp_min = 35
        temp_max = 45
        while True:
            m = dfreader.recv_match(type='TEMP')
            if m is None:
                break
            self.progress(m)
            if temp_min < m.Temp < temp_max:
                # success!
                break
        if m is None:
            raise NotAchievedException(
                f"Did not get good TEMP message (want {temp_min} < Temp < {temp_max})")

    def TemperatureSensorDevID(self):
        '''test TEMPn_DEV_ID is populated on detection and cleared when the sensor is missing'''
        self.set_parameters({
            'TEMP1_TYPE': 8,      # SHT3X
            'TEMP1_BUS': 1,       # SITL provides the SHT3X on I2C bus 1
            'TEMP1_ADDR': 0x44,   # SHT3X I2C address
            'TEMP2_TYPE': 5,      # ANALOG
        })
        self.reboot_sitl()

        # bus type (1 for I2C), bus, address and sensor type packed as per
        # AP_HAL::Device::make_bus_id
        self.assert_parameter_value('TEMP1_DEV_ID', 1 | (1 << 3) | (0x44 << 8) | (8 << 16))

        # TEMP2_PIN defaults to -1, disabled
        self.assert_parameter_value('TEMP2_DEV_ID', 0)

        # the analog backend has no bus, so it reports the pin as the address.
        # The reading follows TEMP2_PIN without a reboot, so the ID must too
        self.progress("Changing analog pin without a reboot")
        self.set_parameter('TEMP2_PIN', 1)
        self.wait_parameter_value('TEMP2_DEV_ID', (1 << 8) | (5 << 16))
        self.set_parameter('TEMP2_PIN', 2)
        self.wait_parameter_value('TEMP2_DEV_ID', (2 << 8) | (5 << 16))

        # SITL's set_pin() already rejects -1, so use another negative pin to
        # check that any negative pin is treated as disabled
        self.set_parameter('TEMP2_PIN', -2)
        self.wait_parameter_value('TEMP2_DEV_ID', 0)

        self.progress("Moving sensor to an address nothing responds on")
        self.set_parameter('TEMP1_ADDR', 0x45)
        self.reboot_sitl()

        self.assert_parameter_value('TEMP1_DEV_ID', 0)
        self.assert_parameter_value('TEMP2_DEV_ID', 0)

    def MAV_mgs(self):
        '''test individual GCS backends timestamps'''
        self.reboot_sitl()
        self.set_parameter("MAV_GCS_SYSID", self.mav.source_system)
        self.delay_sim_time(10, reason='add delay on connecting "telemetry')

        self.progress("Connecting to telemetry port")
        mav2 = mavutil.mavlink_connection(
            self.sitl_serial_endpoint(2),
            robust_parsing=True,
            source_system=self.mav.source_system,
            source_component=self.mav.source_component,
        )
        tstart = self.get_sim_time()
        while True:
            tnow = self.get_sim_time()
            self.drain_mav()
            if tnow - tstart > 20:
                break
            if tnow - tstart > 1:
                mav2.mav.heartbeat_send(
                    mavutil.mavlink.MAV_TYPE_ONBOARD_CONTROLLER,
                    mavutil.mavlink.MAV_AUTOPILOT_INVALID,
                    0,
                    0,
                    0,
                )
        self.delay_sim_time(20, reason="allow for checking not receiving hb any more on chan=2")
        dfreader = self.dfreader_for_current_onboard_log()

        chan0_count = 0
        chan0_last_timestamp_us = 0
        chan0_last_mgs = 0
        chan2_count = 0
        chan2_last_timestamp_us = 0
        chan2_last_mgs = 0
        att_ts_us = 0
        gcs_sysid_set_ts_us = None
        while True:
            m = dfreader.recv_match(type=['MAV', 'ATT', 'PARM'])
            if m is None:
                raise NotAchievedException("Did not find everything wanted in log")
            if chan2_count > 10:
                self.progress("Received 10 heartbeats on chan==2")
                break
            if m.get_type() == 'PARM':
                # the moment MAV_GCS_SYSID took effect; heartbeats from
                # us only count towards mgs from here on.  Measuring
                # chan 0's latching relative to this rather than to
                # boot keeps the check independent of how much
                # simulated time the reboot-detection polling burnt,
                # which at high speedup can be many seconds.
                if m.Name == 'MAV_GCS_SYSID' and int(m.Value) == self.mav.source_system:
                    gcs_sysid_set_ts_us = m.TimeUS
                continue
            if m.get_type() == 'ATT':
                att_ts_us = m.TimeUS
                continue
            if m.mgs == 0:
                # no heartbeat received yet
                continue
            if m.chan == 0:
                if chan0_count == 0:
                    if gcs_sysid_set_ts_us is None:
                        raise NotAchievedException(f"mgs nonzero on chan=0 before MAV_GCS_SYSID was set {att_ts_us=}")
                    if att_ts_us - gcs_sysid_set_ts_us > 5000000:
                        raise NotAchievedException(f"Late arrival on chan=0 {att_ts_us=} {gcs_sysid_set_ts_us=}")
                chan0_count += 1
                if chan0_count > 3:
                    if att_ts_us - chan0_last_timestamp_us > 2000000:
                        raise NotAchievedException(f"Unexpected interval on chan=0 {att_ts_us=} {chan0_last_timestamp_us=}")
                    if m.mgs - chan0_last_mgs > 2000:
                        raise NotAchievedException(f"Unexpected interval on chan==0 mgs {m.mgs=} {chan0_last_mgs=}")
                chan0_last_mgs = m.mgs
                chan0_last_timestamp_us = att_ts_us
            elif m.chan == 2:
                if chan2_count == 0:
                    if att_ts_us < 10000000:
                        raise NotAchievedException(f"Early heartbeat on chan==2 {att_ts_us=}")
                chan2_count += 1
                if chan2_count > 1:
                    if att_ts_us - chan2_last_timestamp_us > 2000000:
                        raise NotAchievedException("Unexpected interval on chan=0")
                    if m.mgs - chan2_last_mgs > 2000:
                        raise NotAchievedException(f"Unexpected interval on chan==0 mgs {m.mgs=} {chan2_last_mgs=}")
                chan2_last_mgs = m.mgs
                chan2_last_timestamp_us = att_ts_us

        self.progress("Waiting for heartbeats to stop on chan==2")
        chan0_last_timestamp_us = 0
        chan2_last_timestamp_us = 0
        while True:
            m = dfreader.recv_match(type=['MAV', 'ATT'])
            if m is None:
                raise NotAchievedException("heartbeats did not stop on chan==2")

            if m.get_type() == 'ATT':
                att_ts_us = m.TimeUS
                continue
            if m.chan == 0:
                chan0_last_timestamp_us = att_ts_us
                if chan0_last_timestamp_us - chan2_last_timestamp_us > 5000000:
                    self.progress("chan==2 heartbeats have stopped")
                    break
            elif m.chan == 2:
                chan2_last_timestamp_us = att_ts_us

    def SurfaceSensorless(self):
        """Test surface mode with sensorless thrust"""
        # this drives the throttle down and waits to arrive at 9.5m, so
        # it has to start above that.  The vehicle is wherever the
        # previous test left it, which can be a long way below:
        #     Failed to attain Altitude want -9.5, reached -52.093
        # with the depth not moving at all - it was already far past the
        # altitude it was descending towards.  Reboot back to the
        # surface first, as several tests in this file already do.
        self.reboot_sitl()
        # set GCS failsafe to SURFACE
        self.wait_ready_to_arm()
        self.arm_vehicle()
        self.change_mode("STABILIZE")
        self.set_parameter("MAV_GCS_SYSID", self.mav.source_system)

        self.set_rc(Joystick.Throttle, 1100)
        self.wait_altitude(altitude_min=-10, altitude_max=-9, relative=False, timeout=60)
        self.set_rc(Joystick.Throttle, 1500)

        self.setGCSfailsafe(4)
        self.set_parameter("SIM_BARO_DISABLE", 1)
        self.set_heartbeat_rate(0)
        self.wait_mode("SURFACE")
        self.progress("Surface mode engaged")
        self.wait_altitude(altitude_min=-1, altitude_max=0, relative=False, timeout=60)
        self.progress("Vehicle resurfaced")
        self.set_heartbeat_rate(self.speedup)
        self.wait_statustext("GCS Failsafe Cleared", timeout=60)
        self.progress("Baro-less Surface mode OK")
        self.disarm_vehicle()

    def UTMGlobalPositionWaypoint(self):
        '''test UTM_GLOBAL_POSITION waypoint fields in AUTO'''
        self.upload_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 50, 0, -10),
            (mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, 0),
        ])
        # seq 0 = home, seq 1 = WAYPOINT (50m north, 10m depth)
        wp = self.assert_fetch_mission_item_int(1, 1, 1, mavutil.mavlink.MAV_MISSION_TYPE_MISSION)

        self.wait_ready_to_arm()
        self.arm_vehicle()
        self.change_mode('AUTO')
        self.send_cmd(mavutil.mavlink.MAV_CMD_MISSION_START)
        self.wait_current_waypoint(1, timeout=30)

        # epsilon=1 allows for 1-unit (0.11m) rounding from AP's internal coordinate conversion
        m = self.assert_received_message_field_values("UTM_GLOBAL_POSITION", {
            "next_lat": wp.x,
            "next_lon": wp.y,
        }, poll=True, epsilon=1)
        if not (m.flags & mavutil.mavlink.UTM_DATA_AVAIL_FLAGS_NEXT_WAYPOINT_AVAILABLE):
            raise NotAchievedException(f"AUTO: NEXT_WAYPOINT_AVAILABLE not set (flags=0x{m.flags:x})")
        self.disarm_vehicle(force=True)

    def DoRepositionUnsupportedFrame(self):
        '''check DO_REPOSITION in a frame Sub can't use is refused with MAV_RESULT_COMMAND_UNSUPPORTED_MAV_FRAME'''
        self.check_do_reposition_unsupported_frames()

    def UTMGlobalPosition(self):
        '''test UTM_GLOBAL_POSITION message sending'''
        self.wait_ready_to_arm()
        m = self.assert_received_message_field_values("UTM_GLOBAL_POSITION", {
            "flight_state": mavutil.mavlink.UTM_FLIGHT_STATE_UNKNOWN,
        }, poll=True)
        if all(b == 0 for b in m.uas_id):
            raise NotAchievedException("UAS ID is all zeros")
        if m.flags & mavutil.mavlink.UTM_DATA_AVAIL_FLAGS_UAS_ID_AVAILABLE == 0:
            raise NotAchievedException("UAS_ID_AVAILABLE flag not set")

    def UpsideDown(self):
        """Test roll authority and attitude control of vectored_6dof frame via SET_ATTITUDE_TARGET."""
        model = "vectored_6dof"
        self.customise_SITL_commandline(
            [],
            model=model,
            defaults_filepath=self.model_defaults_filepath('vectored_6dof'),
        )

        self.wait_ready_to_arm()
        self.arm_vehicle()
        self.change_mode('ALT_HOLD')

        type_mask = (
            mavutil.mavlink.ATTITUDE_TARGET_TYPEMASK_BODY_ROLL_RATE_IGNORE |
            mavutil.mavlink.ATTITUDE_TARGET_TYPEMASK_BODY_PITCH_RATE_IGNORE |
            mavutil.mavlink.ATTITUDE_TARGET_TYPEMASK_BODY_YAW_RATE_IGNORE |
            mavutil.mavlink.ATTITUDE_TARGET_TYPEMASK_THROTTLE_IGNORE
        )

        def command_and_wait_roll(target_deg, timeout=30, hold_seconds=2):
            target_quat = mavextra.euler_to_quat([radians(target_deg), 0, 0])

            def cf(value, _target):
                self.mav.mav.set_attitude_target_send(
                    0,  # timestamp
                    self.sysid_thismav(), 1,  # target IDs
                    type_mask,
                    target_quat,
                    0, 0, 0,  # (ignored) attitude rate targets
                    0.5  # thrust
                )
            self.wait_roll(
                target_deg,
                accuracy=5,
                timeout=timeout,
                absolute_value=True,
                minimum_duration=hold_seconds,
                called_function=cf,
            )

        for roll_deg in [45, 90, 120, 180]:
            self.start_subtest(f"Roll {roll_deg} degrees")
            command_and_wait_roll(roll_deg)

            self.start_subtest(f"Return to level from {roll_deg} degrees")
            command_and_wait_roll(0)

        self.disarm_vehicle()

    def AltHoldLeanAuthority(self):
        """Test ALT_HOLD roll authority is independent of vertical stick input."""
        # ATC_ANGLE_MAX is constrained to 80 degrees by the attitude controller
        angle_max = 80
        self.context_push()
        self.set_parameter("ATC_ANGLE_MAX", angle_max)
        rc_trim = self.get_parameter(f"RC{Joystick.Roll}_TRIM")
        rc_max = self.get_parameter(f"RC{Joystick.Roll}_MAX")
        rc_deadzone = self.get_parameter(f"RC{Joystick.Roll}_DZ")
        rc_offset = rc_trim + rc_deadzone
        rc_range = rc_max - rc_offset
        self.dive(-30, mode='ALT_HOLD')

        for target_deg in [20, 40, 60, 80]:
            # stick maps linearly to ATC_ANGLE_MAX outside the dead zone
            roll_pwm = round(rc_offset + (target_deg / angle_max) * rc_range)
            expected_deg = angle_max * (roll_pwm - rc_offset) / rc_range
            self.set_rc(Joystick.Roll, roll_pwm)
            # lean authority must not depend on vertical thrust demand. Sub used to
            # inherit Copter's throttle-derived lean limit, which capped roll at about
            # 51 deg at neutral and 10 deg on full ascent, so check the extremes as
            # well as neutral. Ascent and descent are paired so the net depth change
            # per target is small.
            for name, throttle_pwm in [("neutral", 1500), ("full ascent", 1900), ("full descent", 1100)]:
                self.start_subtest(f"Roll {target_deg} deg with {name} vertical input")
                self.set_rc(Joystick.Throttle, throttle_pwm)
                self.wait_roll(expected_deg, accuracy=5, absolute_value=True, minimum_duration=3, timeout=20)

        self.set_rc_default()
        self.wait_roll(0, accuracy=5, absolute_value=True, timeout=20)
        self.disarm_vehicle()
        self.context_pop()

    def GuidedWP(self):
        """Test Guided_WP mode"""

        pos_mode = (mavutil.mavlink.POSITION_TARGET_TYPEMASK_VX_IGNORE |
                    mavutil.mavlink.POSITION_TARGET_TYPEMASK_VY_IGNORE |
                    mavutil.mavlink.POSITION_TARGET_TYPEMASK_VZ_IGNORE |
                    mavutil.mavlink.POSITION_TARGET_TYPEMASK_AX_IGNORE |
                    mavutil.mavlink.POSITION_TARGET_TYPEMASK_AY_IGNORE |
                    mavutil.mavlink.POSITION_TARGET_TYPEMASK_AZ_IGNORE |
                    mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_IGNORE |
                    mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE)

        seafloor_depth = 50
        speed = 0.5

        # Load the synthetic seafloor, this will push a context and reboot
        self.prepare_synthetic_seafloor_test(seafloor_depth, 10)  # rf_target is not used

        self.set_parameter('WP_SPD', speed)

        # the vehicle reports wp_nav's distance-to-destination in
        # NAV_CONTROLLER_OUTPUT; we use it to confirm our target has been
        # accepted.  Ask for it before diving; there is no depth hold
        # between the dive and entering GUIDED, so sim time spent here is
        # spent floating away from the dived-to depth
        self.context_set_message_rate_hz('NAV_CONTROLLER_OUTPUT', 10)

        self.dive(-15, mode='ALT_HOLD')

        # GLOBAL_POSITION_INT will be our clock
        self.context_set_message_rate_hz('GLOBAL_POSITION_INT', 10)

        # Run back and forth between 2 locations
        distance = 30
        timeout = distance / speed + 20  # Add time to accelerate and decelerate

        runs = [{
            # Hold depth as the terrain rises
            'frame': mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
            'bearing': 180,
            'target_alt': -15,  # Altitude above origin
            'max_error_allowed': 1.0,
        }, {
            # Hold range as the terrain falls
            'frame': mavutil.mavlink.MAV_FRAME_GLOBAL_TERRAIN_ALT,
            'bearing': 0,
            'target_alt': 25,  # Distance to seafloor
            'max_error_allowed': 1.0,
        }]

        # Stay in GUIDED mode for the duration
        self.change_mode('GUIDED')

        for run in runs:
            msg = self.assert_receive_message('GLOBAL_POSITION_INT')
            start_loc = (msg.lat * 1e-7, msg.lon * 1e-7)
            dest_loc = util.gps_newpos(start_loc[0], start_loc[1], run['bearing'], distance)

            # current_alt = range (distance to seafloor) or altitude (distance above origin), depending on the frame
            current_alt = None
            max_error = 0.0

            # Send the target until the reported distance-to-destination
            # shows it has become the current destination.  The vehicle
            # can silently reject the target (e.g. a single bad
            # rangefinder reading invalidates the terrain frame for an
            # instant) and there is no acknowledgement to check, so a
            # single send is not enough.
            accept_start = self.get_sim_time()
            accepted = False
            while not accepted:
                if self.get_sim_time_cached() - accept_start > 30:
                    raise NotAchievedException(f'Frame {run["frame"]} target not accepted')
                self.mav.mav.set_position_target_global_int_send(
                    0, 1, 1, run['frame'], pos_mode,
                    int(dest_loc[0] * 1e7), int(dest_loc[1] * 1e7), run['target_alt'],
                    0, 0, 0, 0, 0, 0, 0, 0)
                # wait a little for the new distance-to-destination to be
                # reported before concluding the target was rejected
                deadline = self.get_sim_time_cached() + 1
                while self.get_sim_time_cached() < deadline:
                    msg = self.assert_receive_message('NAV_CONTROLLER_OUTPUT')
                    if abs(msg.wp_dist - distance) < 5:
                        accepted = True
                        break

            start_time = self.get_sim_time()
            while True:
                msg = self.assert_receive_message(['GLOBAL_POSITION_INT', 'STATUSTEXT'])
                # Get ground truth (sans noise) from the terrain generator
                if msg.get_type() == 'STATUSTEXT':
                    if run['frame'] == mavutil.mavlink.MAV_FRAME_GLOBAL_TERRAIN_ALT:
                        match = RE_TR_SEARCH.search(msg.text)
                        if match:
                            current_alt = float(match.group(1))
                    continue

                current_loc = (msg.lat * 1e-7, msg.lon * 1e-7)
                distance_remaining = util.gps_distance(
                    dest_loc[0], dest_loc[1],
                    current_loc[0], current_loc[1])

                if run['frame'] == mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT:
                    current_alt = msg.relative_alt * 0.001

                if distance_remaining < 0.5:
                    self.progress(f'Frame {run["frame"]} reached destination at time '
                                  f'{self.get_sim_time_cached() - start_time}, max_error {max_error}')
                    break
                elif self.get_sim_time_cached() - start_time > timeout:
                    raise NotAchievedException(f'Frame {run["frame"]} took too long to reach the destination')

                if current_alt is None:
                    continue

                alt_error = abs(current_alt - run['target_alt'])
                if alt_error > run['max_error_allowed']:
                    raise NotAchievedException(
                        f'Alt incorrect on frame {run["frame"]}: want {run["target_alt"]:.2f} '
                        f'(+/- {run["max_error_allowed"]:.2f}) got={current_alt:.2f}')

                if alt_error > max_error:
                    max_error = alt_error
        self.disarm_vehicle()

    def IgnoreGPSDrift(self):
        """ Test GPS-DVL integration. DVL (VISO) should be able to filter the GPS noise.
        this tests switching over to VISO, running for a bit with no sensors, re-enabling viso,
        and finally surfacing, where we expect the GPS position will be used to fix the drift
        resulting of running with no positioning sensors."""

        self.customise_SITL_commandline(["--serial5=sim:vicon:"])

        # configure EKF to use external nav instead of GPS
        self.set_parameters({
            "EK3_SRC1_POSXY": 3,
            "EK3_SRC1_VELXY": 6,
            "EK3_SRC1_POSZ": 1,
            "EK3_SRC1_VELZ": 0,

            "VISO_TYPE": 1,
            "SERIAL5_PROTOCOL": 1,
            "SIM_VICON_TMASK": 8,  # send VISION_POSITION_DELTA
            # "SIM_VICON_TMASK": 2,  # send VISION_SPEED_ESTIMATE
            # "SIM_VICON_TMASK": 10,  # send VISION_SPEED_ESTIMATE AND VISION_POSITION_DELTA
            # "EK3_VELNE_M_NSE": 0.001,

            "GPS1_TYPE": 1,
            "SIM_GPS1_DRFTALT": 3,
            "SIM_GPS1_ACC": 0.3,
            "SIM_GPS1_ENABLE": 1,
            "SIM_GPS1_TYPE": 1,

            "GPS2_TYPE": 0,

            "EK3_POSNE_M_NSE": 100,
        })
        self.reboot_sitl()

        self.wait_ready_to_arm()
        self.arm_vehicle()
        self.progress("Ensuring that VISO manages to filter the GPS noise")
        self.change_mode('POSHOLD')
        self.set_parameter("SIM_GPS1_HNSE", 2)
        self.wait_location(
            self.get_location('SIMSTATE'),
            location_source="SIMSTATE",
            minimum_duration=10,
            height_accuracy=None,  # SIMSTATE carries no altitude
            accuracy=1.0,
            timeout=60.0,
        )

        self.progress("Diving to 10m")
        self.set_rc(Joystick.Throttle, 1300)
        self.wait_altitude(altitude_min=-10, altitude_max=-9, relative=False, timeout=60)
        self.set_rc(Joystick.Throttle, 1500)

        self.progress("Disabling GPS")
        self.set_parameters({
            "SIM_GPS1_ENABLE": 0,
        })

        self.progress("Driving GPS-less for 10m using VISO")
        self.set_rc(Joystick.Forward, 1900)
        self.wait_distance(10, timeout=60, location_source="SIMSTATE")
        self.set_rc(Joystick.Forward, 1500)

        self.progress("Surfacing")
        self.set_rc(Joystick.Throttle, 1900)
        self.wait_altitude(altitude_min=-0.5, altitude_max=1, relative=False, timeout=60)
        self.set_rc(Joystick.Throttle, 1500)

        self.progress("Re-enabling GPS, expecting position to converge on the truth")
        self.set_parameters({
            "SIM_GPS1_ENABLE": 1,
        })
        # check the estimate settles near the vehicle's true position;
        # the noisy GPS (SIM_GPS1_HNSE=2, above) pulls it a couple of
        # metres away from the ExternalNav-only solution as it is fused
        # back in, so allow for that:
        self.wait_location(
            self.get_location('SIMSTATE'),
            minimum_duration=5,
            accuracy=4,
            height_accuracy=None,  # SIMSTATE carries no altitude
            timeout=60.0,
        )

        self.progress("Driving forward 10m with GPS+VISO")
        self.set_rc(Joystick.Forward, 1900)
        self.wait_distance(10, timeout=60, location_source="SIMSTATE")
        self.set_rc(Joystick.Forward, 1500)

        self.progress("Disabling GPS and diving to 10m for no-GPS+no-VISO test")
        self.set_parameters({
            "SIM_GPS1_ENABLE": 0,
        })
        self.set_rc(Joystick.Throttle, 1300)
        self.wait_altitude(altitude_min=-10, altitude_max=-9, relative=False, timeout=60)
        self.set_rc(Joystick.Throttle, 1500)

        self.progress("Driving 10m on VISO only, verifying EKF has relative position")
        self.set_rc(Joystick.Forward, 1900)
        self.wait_distance(10, timeout=60, location_source="SIMSTATE")
        self.wait_ekf_flags(
            mavutil.mavlink.ESTIMATOR_POS_HORIZ_REL,
            0,
            timeout=15,
        )

        self.progress("Disabling VISO and waiting for EKF to lose position")
        self.set_parameters({
            "SIM_VICON_TMASK": 0,
        })
        self.wait_ekf_flags(
            0,
            mavutil.mavlink.ESTIMATOR_POS_HORIZ_REL | mavutil.mavlink.ESTIMATOR_POS_HORIZ_ABS,
            timeout=15,
        )

        self.progress("Stopping to build position error while EKF has no aiding")
        self.set_rc(Joystick.Forward, 1500)
        self.delay_sim_time(10, reason="build position error while EKF has no aiding")

        self.progress("Re-enabling VISO and driving forward")
        self.set_rc(Joystick.Forward, 1900)
        self.delay_sim_time(5, reason="drive forward with no aiding")
        self.set_parameters({
            "SIM_VICON_TMASK": 10,
        })
        self.delay_sim_time(10, reason="drive forward with VISO aiding")
        self.set_rc(Joystick.Forward, 1500)

        self.progress("Surfacing to simulate re-acquiring GPS")
        self.set_rc(Joystick.Throttle, 1900)
        self.wait_altitude(altitude_min=-0.5, altitude_max=1, relative=False, timeout=60)
        self.set_rc(Joystick.Throttle, 1500)

        self.progress("Re-enabling GPS, expecting position correction")
        # Take the reference before the GPS comes back.  The vehicle is
        # stationary on the surface here and is not being asked to travel
        # anywhere: what this is watching for is the position estimate
        # jumping as the GPS corrects the drift built up above, and that
        # happens almost as soon as the GPS returns.  wait_distance()
        # takes its reference when it is called, so measuring after
        # re-enabling races the correction and usually sees nothing - a
        # failing run reported 0.10m while its log shows the estimate
        # moving 11.8m back onto the simulated position.
        loc_before_gps = self.get_location()
        self.set_parameters({
            "SIM_GPS1_ENABLE": 1,
        })
        self.wait_distance_to_location(loc_before_gps, 5, 15, timeout=60)
        self.disarm_vehicle()

    def AutoTerrainRecover(self):
        """Test Auto_TerrainRecover"""
        self.set_parameter('RNGFND1_MAX', 50)

        # Start at (0, 0, -5)
        self.dive(-5, mode='ALT_HOLD')

        # Move to (50, 0, 20) in above-terrain frame
        self.upload_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 50, 0, 20, {
                "frame": mavutil.mavlink.MAV_FRAME_GLOBAL_TERRAIN_ALT,
            }),
        ])

        self.change_mode('AUTO')
        self.delay_sim_time(10, reason="Wait for mission to start")

        # Reduce rangefinder range to trigger failsafe recovery
        self.context_collect('STATUSTEXT')
        self.set_parameter("RNGFND1_MAX", 35)
        self.wait_statustext("Attempting auto failsafe recovery")

        # The vehicle will dive until it recovers
        self.wait_statustext("Terrain failsafe recovery successful!")

        # Reduce it again, this time recovery will time out, and the vehicle will automatically disarm
        self.set_parameter("RNGFND1_MAX", 15)
        self.wait_statustext("Terrain failsafe recovery timeout!")
        self.wait_statustext("Disarming motors")

    def GuidedPosVelAccel(self):
        """Test Guided_PosVelAccel mode via SET_POSITION_TARGET_LOCAL_NED"""

        pva_mode = (mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_IGNORE |
                    mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE)

        speed = 0.5

        self.set_parameter('WP_SPD', speed)

        self.dive(-15)

        # Run back and forth between 2 locations
        distance = 30
        timeout = distance / speed + 20  # Add time to accelerate and decelerate

        runs = [{
            'bearing': 180,
            'target_alt': -15,
        }, {
            'bearing': 0,
            'target_alt': -15,
        }]

        # Stay in GUIDED mode for the duration
        self.change_mode('GUIDED')

        for run in runs:
            msg = self.assert_receive_message('LOCAL_POSITION_NED')
            start_x = msg.x
            start_y = msg.y

            dx = distance * math.cos(math.radians(run['bearing']))
            dy = distance * math.sin(math.radians(run['bearing']))
            dest_x = start_x + dx
            dest_y = start_y + dy
            dest_z = -run['target_alt']

            accel_mag = 0.2
            acc_x = accel_mag * math.cos(math.radians(run['bearing']))
            acc_y = accel_mag * math.sin(math.radians(run['bearing']))
            acc_z = 0.0

            self.progress(f"Sending target: x={dest_x:.2f}, y={dest_y:.2f}, z={dest_z:.2f} (bearing={run['bearing']})")

            self.mav.mav.set_position_target_local_ned_send(
                0,  # timestamp
                1, 1,  # target system/component IDs
                mavutil.mavlink.MAV_FRAME_LOCAL_NED,
                pva_mode,
                dest_x, dest_y, dest_z,  # position target
                0, 0, 0,  # velocity target
                acc_x, acc_y, acc_z,  # acceleration target
                0, 0  # yaw, yawrate
            )

            self.wait_distance_to_local_position((dest_x, dest_y, dest_z), 0, 0.5, timeout=timeout)

        self.disarm_vehicle()

    def GuidedAboveTerrain(self):
        """Test Guided_PosVelAccel mode and position offsets via Lua"""
        self.context_collect("STATUSTEXT")

        seafloor_depth = 15
        match_distance = 2    # Target distance from seafloor (HAGL)
        xy_margin = 1         # Allowed error horizontal
        z_margin = 2          # Allowed error vertical

        # Install the GAT PVA script
        # This will send rapid updates to Guided_PosVelAccel and poscontrol
        self.install_example_script_context("guided_above_terrain_posvelaccel_sub.lua")

        # Install the synthetic seafloor rangefinder script and reboot
        self.prepare_synthetic_seafloor_test(seafloor_depth, match_distance)

        # Set the desired forward speed
        speed = 0.5
        self.set_parameter('GAT_SPEED', speed)

        # Minimize vertical oscillation due to sensor delay
        self.set_parameter('PSC_D_JERK', 4.0)
        self.set_parameter('WP_ACC_Z', 5.0)

        self.dive(-seafloor_depth + match_distance, mode="ALT_HOLD")

        start_loc = self.get_location()
        timeout = 60

        # Activate the GAT script
        self.change_mode("GUIDED")
        self.wait_text("GAT: active", check_context=True)

        # Verify the sub maintains the target distance over the terrain
        self.watch_true_distance_maintained(match_distance, delta=z_margin, timeout=timeout)

        # Verify that we moved the expected distance
        end_loc = self.get_location()
        distance_travelled = self.get_distance(start_loc, end_loc)
        expected_distance = speed * timeout
        self.progress(f"Expected distance {expected_distance}m, got {distance_travelled}m")
        if abs(distance_travelled - expected_distance) > xy_margin:
            raise NotAchievedException("Failed to achieve distance")

        self.disarm_vehicle()

    def DisarmMidRollRearm(self):
        '''check re-arming after a disarm mid-roll does not kick the attitude target'''
        # Sub fills nav_roll from the attitude target
        self.context_set_message_rate_hz('NAV_CONTROLLER_OUTPUT', 50)
        self.change_mode('STABILIZE')
        self.wait_ready_to_arm()
        self.arm_vehicle()

        # disarm while the target is still accelerating towards the stick,
        # at several points so the acceleration target is not zero at all
        # of them; don't wait for the RC echo or the command ack, which
        # would let the target finish its move first
        max_excess_deg = 1
        failures = []
        for trigger_deg in 1, 2, 3:
            self.delay_sim_time(2, reason="vehicle to settle")
            self.set_rc(Joystick.Roll, 2000, timeout=None)
            tstart = self.get_sim_time()
            while self.assert_receive_message('NAV_CONTROLLER_OUTPUT').nav_roll < trigger_deg:
                if self.get_sim_time_cached() - tstart > 5:
                    raise NotAchievedException("attitude target did not roll")
            self.send_cmd(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, p1=0, p2=21196)  # force disarm
            self.wait_disarmed()
            self.set_rc(Joystick.Roll, 1500)
            self.delay_sim_time(2, reason="disarmed with sticks centred")

            # with the sticks centred the target should only move from where
            # the vehicle is back towards level, never further from level.
            # Sample from the arm command: waiting for the armed heartbeat
            # would miss the kick
            roll_at_arming = degrees(self.assert_receive_message('ATTITUDE').roll)
            tstart = self.get_sim_time_cached()
            self.send_cmd(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, p1=1)
            max_target_roll = 0
            while self.get_sim_time_cached() - tstart < 2:
                m = self.assert_receive_message('NAV_CONTROLLER_OUTPUT')
                max_target_roll = max(max_target_roll, abs(m.nav_roll))
            self.wait_armed()
            excess = max_target_roll - abs(roll_at_arming)
            self.progress("disarm at %udeg target roll: roll at arming %.2fdeg, max target roll %.2fdeg" %
                          (trigger_deg, roll_at_arming, max_target_roll))
            if excess > max_excess_deg:
                failures.append("disarm at %udeg target roll: target went %.1fdeg further from level (>%.1f)" %
                                (trigger_deg, excess, max_excess_deg))

        self.disarm_vehicle()
        if len(failures):
            raise NotAchievedException("; ".join(failures))

    def tests(self):
        '''return list of all tests'''
        ret = super(AutoTestSub, self).tests()

        ret.extend([
            self.DiveManual,
            self.SIMCompare,
            self.GCSFailsafe,
            self.MANUAL_CONTROL,
            self.LostManualControl,
            self.FailsafeRearm,
            self.ThrottleFailsafe,
            self.AltitudeHold,
            self.Surftrak,
            self.SimTerrainSurftrak,
            self.SimTerrainMission,
            self.RngfndQuality,
            self.PositionHold,
            self.ModeChanges,
            self.MAV_mgs,
            self.DiveMission,
            self.GripperMission,
            self.DoubleCircle,
            self.mission_NAV_LOITER_TURNS,
            self.mission_NAV_LOITER_TURNS_ccw,
            self.MotorThrustHoverParameterIgnore,
            self.MotorDetect,
            self.SET_POSITION_TARGET_GLOBAL_INT,
            self.TestLogDownloadMAVProxy,
            self.TestLogDownloadMAVProxyNetwork,
            self.TestLogDownloadLogRestart,
            self.MAV_CMD_NAV_LOITER_UNLIM,
            self.MAV_CMD_NAV_LAND,
            self.MAV_CMD_MISSION_START,
            self.MAV_CMD_DO_CHANGE_SPEED,
            self.MAV_CMD_CONDITION_YAW,
            self.MAV_CMD_DO_REPOSITION,
            self.TerrainMission,
            self.SetGlobalOrigin,
            self.BackupOrigin,
            self.FuseMag,
            self.INA3221,
            self.PosHoldBounceBack,
            self.SHT3X,
            self.TemperatureSensorDevID,
            self.SurfaceSensorless,
            self.GPSForYaw,
            self.WaterDepth,
            self.VisoForYaw,
            self.UTMGlobalPosition,
            self.UTMGlobalPositionWaypoint,
            self.UpsideDown,
            self.AltHoldLeanAuthority,
            self.GuidedWP,
            self.AutoTerrainRecover,
            self.IgnoreGPSDrift,
            self.GuidedPosVelAccel,
            self.GuidedAboveTerrain,
            self.DisarmMidRollRearm,
            self.DoRepositionUnsupportedFrame,
        ])

        return ret
