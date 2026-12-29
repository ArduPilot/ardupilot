'''
Fly ArduPlane in SITL

AP_FLAKE8_CLEAN
'''

import math
import operator
import os
import re
import signal
import socket
import sys
import time

from pymavlink import mavextra
from pymavlink import mavutil
from pymavlink import quaternion
from pymavlink.rotmat import Vector3

import vehicle_test_suite

from pysim import util
from pysim import vehicleinfo
from vehicle_test_suite import MAV_POS_TARGET_TYPE_MASK
from vehicle_test_suite import AltFrame
from vehicle_test_suite import AutoTestTimeoutException
from vehicle_test_suite import Location
from vehicle_test_suite import NotAchievedException
from vehicle_test_suite import OldpymavlinkException
from vehicle_test_suite import PreconditionFailedException
from vehicle_test_suite import Test
from vehicle_test_suite import WaitModeTimeout

# get location of scripts
testdir = os.path.dirname(os.path.realpath(__file__))
SITL_START_LOCATION = Location(-35.362938, 149.165085, 585, AltFrame.ABSOLUTE)
SITL_START_HEADING = 354
WIND = "0,180,0.2"  # speed,direction,variance


class AutoTestPlane(vehicle_test_suite.TestSuite):
    @staticmethod
    def get_not_armable_mode_list():
        return []

    @staticmethod
    def get_not_disarmed_settable_modes_list():
        return ["FOLLOW"]

    @staticmethod
    def get_no_position_not_settable_modes_list():
        return []

    @staticmethod
    def get_position_armable_modes_list():
        return ["GUIDED", "AUTO"]

    @staticmethod
    def get_normal_armable_modes_list():
        return ["MANUAL", "STABILIZE", "ACRO"]

    def log_name(self):
        return "ArduPlane"

    def test_filepath(self):
        return os.path.realpath(__file__)

    def sitl_start_location(self):
        return SITL_START_LOCATION

    def sitl_start_heading(self):
        return SITL_START_HEADING

    def set_current_test_name(self, name):
        self.current_test_name_directory = "ArduPlane_Tests/" + name + "/"

    def default_frame(self):
        return "plane-elevrev"

    def is_plane(self):
        return True

    def get_stick_arming_channel(self):
        return int(self.get_parameter("RCMAP_YAW"))

    def get_disarm_delay(self):
        return int(self.get_parameter("LAND_DISARMDELAY"))

    def set_autodisarm_delay(self, delay):
        self.set_parameter("LAND_DISARMDELAY", delay)

    def start_flying_mission(self, filename: str) -> None:
        self.progress(f"Flying mission {filename}")
        self.load_mission(filename)
        self.change_mode('AUTO')
        self.wait_ready_to_arm()
        self.arm_vehicle()

    def takeoff(self, alt=150, alt_max=None, relative=True, mode=None, timeout=None):
        """Takeoff to altitude."""

        if mode == "TAKEOFF":
            return self.takeoff_in_TAKEOFF(alt=alt, relative=relative, timeout=timeout)

        if mode == "QHOVER":
            return self.takeoff_in_QHOVER(alt=alt, relative=relative, timeout=timeout)

        return self.takeoff_in_FBWA(alt=alt, alt_max=alt_max, relative=relative, timeout=timeout)

    def takeoff_in_QHOVER(self, alt=20, relative=True, timeout=None):
        '''VTOL climb to altitude in QHOVER'''
        self.change_mode("QHOVER")
        self.wait_ready_to_arm()
        self.arm_vehicle()
        self.set_rc(3, 1700)  # throttle up to climb
        self.wait_altitude(alt-2, alt+3, relative=relative, timeout=timeout)
        self.set_rc(3, 1500)  # neutral throttle holds altitude in QHOVER

    def takeoff_in_TAKEOFF(self, alt=150, relative=True, mode=None, alt_epsilon=2, timeout=None):
        if relative is not True:
            raise ValueError("Only relative alt supported ATM")
        self.change_mode("TAKEOFF")
        self.context_push()
        self.set_parameter('TKOFF_ALT', alt)
        self.wait_ready_to_arm()
        self.arm_vehicle()
        self.wait_altitude(alt-alt_epsilon, alt+alt_epsilon, relative=True, timeout=timeout)
        self.context_pop()

    def takeoff_in_FBWA(self, alt=150, alt_max=None, relative=True, mode=None, timeout=30):
        if alt_max is None:
            alt_max = alt + 30

        self.change_mode("FBWA")

        self.wait_ready_to_arm()
        self.arm_vehicle()

        # some rudder to counteract the prop torque
        self.set_rc(4, 1700)

        # some up elevator to keep the tail down
        self.set_rc(2, 1200)

        # get it moving a bit first
        self.set_rc(3, 1300)
        self.wait_groundspeed(6, 100)

        # a bit faster again, straighten rudder
        self.set_rc_from_map({
            3: 1600,
            4: 1500,
        })
        # airspeed, not groundspeed: a test which sets SIM_WIND_SPD then
        # takes off into the wind never reaches this over the ground -
        # Replay's wind-and-airspeed bit sets 5m/s and the roll tops out
        # around 9.8m/s of groundspeed, so the wait times out:
        #     Replay (...) (Failed to attain groundspeed between 12 and 100, reached 9.758604049682617)
        # while the aircraft is doing perfectly well through the air,
        # which is what a takeoff roll actually depends on.
        self.wait_airspeed(12, 100)

        # hit the gas harder now, and give it some more elevator
        self.set_rc_from_map({
            2: 1100,
            3: 2000,
        })

        # gain a bit of altitude
        self.wait_altitude(alt, alt_max, timeout=timeout, relative=relative)

        # level off
        self.set_rc(2, 1500)

        self.progress("TAKEOFF COMPLETE")

    def fly_left_circuit(self):
        """Fly a left circuit, 200m on a side."""
        self.change_mode('FBWA')
        self.set_rc(3, 2000)
        self.wait_level_flight()

        self.progress("Flying left circuit")
        # do 4 turns
        for i in range(0, 4):
            # hard left
            self.progress("Starting turn %u" % i)
            self.set_rc(1, 1000)
            self.wait_heading(270 - (90*i), accuracy=10)
            self.set_rc(1, 1500)
            self.progress("Starting leg %u" % i)
            self.wait_distance(100, accuracy=20)
        self.progress("Circuit complete")

    def fly_RTL(self):
        """Fly to home."""
        self.progress("Flying home in RTL")
        target_loc = self.home_position_as_location()
        target_loc.offset_up_m(100)
        self.change_mode('RTL')
        self.wait_location(target_loc,
                           accuracy=120,
                           height_accuracy=20,
                           timeout=180)
        self.progress("RTL Complete")

    def NeedEKFToArm(self):
        """Ensure the EKF must be healthy for the vehicle to arm."""
        self.progress("Ensuring we need EKF to be healthy to arm")
        self.set_parameter("SIM_GPS1_ENABLE", 0)
        self.context_collect("STATUSTEXT")
        tstart = self.get_sim_time()
        success = False
        for run_cmd in self.run_cmd, self.run_cmd_int:
            while not success:
                if self.get_sim_time_cached() - tstart > 60:
                    raise NotAchievedException("Did not get correct failure reason")
                run_cmd(mavutil.mavlink.MAV_CMD_RUN_PREARM_CHECKS)
                try:
                    self.wait_statustext(".*AHRS: not using configured AHRS type.*", timeout=1, check_context=True, regex=True)
                    success = True
                    continue
                except AutoTestTimeoutException:
                    pass

        self.set_parameter("SIM_GPS1_ENABLE", 1)
        self.wait_ready_to_arm()

    def fly_LOITER(self, num_circles=4, timeout=60):
        """Loiter where we are."""
        self.progress("Testing LOITER for %u turns" % num_circles)
        self.change_mode('LOITER')

        m = self.assert_receive_message('VFR_HUD')
        initial_alt = m.alt
        self.progress("Initial altitude %u\n" % initial_alt)

        while num_circles > 0:
            self.wait_heading(0, accuracy=10, timeout=timeout)
            self.wait_heading(180, accuracy=10, timeout=timeout)
            num_circles -= 1
            self.progress("Loiter %u circles left" % num_circles)

        m = self.assert_receive_message('VFR_HUD')
        final_alt = m.alt
        self.progress("Final altitude %u initial %u\n" %
                      (final_alt, initial_alt))

        self.change_mode('FBWA')

        if abs(final_alt - initial_alt) > 20:
            raise NotAchievedException("Failed to maintain altitude")

        self.progress("Completed Loiter OK")

    def fly_CIRCLE(self, num_circles=1):
        """Circle where we are."""
        self.progress("Testing CIRCLE for %u turns" % num_circles)
        self.change_mode('CIRCLE')

        m = self.assert_receive_message('VFR_HUD')
        initial_alt = m.alt
        self.progress("Initial altitude %u\n" % initial_alt)

        while num_circles > 0:
            self.wait_heading(0, accuracy=10, timeout=60)
            self.wait_heading(180, accuracy=10, timeout=60)
            num_circles -= 1
            self.progress("CIRCLE %u circles left" % num_circles)

        m = self.assert_receive_message('VFR_HUD')
        final_alt = m.alt
        self.progress("Final altitude %u initial %u\n" %
                      (final_alt, initial_alt))

        self.change_mode('FBWA')

        if abs(final_alt - initial_alt) > 20:
            raise NotAchievedException("Failed to maintain altitude")

        self.progress("Completed CIRCLE OK")

    def wait_level_flight(self, accuracy=5, timeout=30):
        """Wait for level flight."""
        tstart = self.get_sim_time()
        self.progress("Waiting for level flight")
        self.set_rc_from_map({1: 1500, 2: 1500, 4: 1500})
        while self.get_sim_time_cached() < tstart + timeout:
            m = self.assert_receive_message('ATTITUDE')
            roll = math.degrees(m.roll)
            pitch = math.degrees(m.pitch)
            self.progress("Roll=%.1f Pitch=%.1f" % (roll, pitch))
            if math.fabs(roll) <= accuracy and math.fabs(pitch) <= accuracy:
                self.progress("Attained level flight")
                return
        raise NotAchievedException("Failed to attain level flight")

    def change_altitude(self, altitude, accuracy=30, relative=False):
        """Get to a given altitude."""
        if relative:
            altitude += self.home_position_as_location().get_alt_m(AltFrame.ABSOLUTE)
        self.change_mode('FBWA')
        alt_error = self.mav.messages['VFR_HUD'].alt - altitude
        if alt_error > 0:
            self.set_rc(2, 2000)
        else:
            self.set_rc(2, 1000)
        self.wait_altitude(altitude-accuracy/2, altitude+accuracy/2)
        self.set_rc(2, 1500)
        self.progress("Reached target altitude at %u" %
                      self.mav.messages['VFR_HUD'].alt)
        return self.wait_level_flight()

    def axial_left_roll(self, count=1):
        """Fly a left axial roll."""
        # full throttle!
        self.set_rc(3, 2000)
        self.change_altitude(300, relative=True)

        # fly the roll in manual
        self.change_mode('MANUAL')

        while count > 0:
            self.progress("Starting roll")
            self.set_rc(1, 1000)
            try:
                self.wait_roll(-150, accuracy=90)
                self.wait_roll(150, accuracy=90)
                self.wait_roll(0, accuracy=90)
            except Exception as e:
                self.set_rc(1, 1500)
                raise e
            count -= 1

        # back to FBWA
        self.set_rc(1, 1500)
        self.change_mode('FBWA')
        self.set_rc(3, 1700)
        return self.wait_level_flight()

    def inside_loop(self, count=1):
        """Fly a inside loop."""
        # full throttle!
        self.set_rc(3, 2000)
        self.change_altitude(300, relative=True)
        # fly the loop in manual
        self.change_mode('MANUAL')

        while count > 0:
            self.progress("Starting loop")
            self.set_rc(2, 1000)
            self.wait_pitch(-60, accuracy=20)
            self.wait_pitch(0, accuracy=20)
            count -= 1

        # back to FBWA
        self.set_rc(2, 1500)
        self.change_mode('FBWA')
        self.set_rc(3, 1700)
        return self.wait_level_flight()

    def set_attitude_target(self, tolerance=10):
        """Test setting of attitude target in guided mode."""
        # the test streams SET_ATTITUDE_TARGET from this process, and
        # the firmware reverts to its own attitude control if the
        # stream pauses for GUIDED_TIMEOUT simulated seconds (default
        # 3).  At unlimited speedup on a loaded machine a sub-second
        # wall-clock stall in this loop exceeds that, the plane departs
        # the target and the hold check fails:
        #     pitch-up+throttle: Failed to hold set attitude
        # Bound simulated time's advance over the stall and give the
        # stream the documented maximum timeout.
        self.context_push()
        self.context_set_speedup(10)
        self.set_parameter("GUIDED_TIMEOUT", 10)
        try:
            self.set_attitude_target_main(tolerance=tolerance)
        finally:
            self.context_pop()

    def set_attitude_target_main(self, tolerance=10):
        self.change_mode("GUIDED")

        steps = [{"name": "roll-over",         "roll": 60, "pitch": 0,  "yaw": 0, "throttle": 0, "type_mask": 0b10000001},
                 {"name": "roll-back",         "roll": 0,  "pitch": 0,  "yaw": 0, "throttle": 0, "type_mask": 0b10000001},
                 {"name": "pitch-up+throttle", "roll": 0,  "pitch": 20, "yaw": 0, "throttle": 1, "type_mask": 0b11000010},
                 {"name": "pitch-back",        "roll": 0,  "pitch": 0,  "yaw": 0, "throttle": 0, "type_mask": 0b10000010}]

        state_wait = "wait"
        state_hold = "hold"
        try:
            for step in steps:
                step_start = self.get_sim_time_cached()
                state = state_wait
                state_start = self.get_sim_time_cached()
                while True:
                    m = self.mav.recv_match(type='ATTITUDE',
                                            blocking=True,
                                            timeout=0.1)
                    now = self.get_sim_time_cached()
                    if now - step_start > 30:
                        raise AutoTestTimeoutException("Maneuvers not completed")
                    if m is None:
                        continue

                    angle_error = 0
                    if (step["type_mask"] & 0b00000001) or (step["type_mask"] == 0b10000000):
                        angle_error += abs(math.degrees(m.roll) - step["roll"])

                    if (step["type_mask"] & 0b00000010) or (step["type_mask"] == 0b10000000):
                        angle_error += abs(math.degrees(m.pitch) - step["pitch"])

                    if (step["type_mask"] & 0b00000100) or (step["type_mask"] == 0b10000000):
                        # Strictly we should angle wrap, by plane doesn't support yaw correctly anyway so its not tested here
                        angle_error += abs(math.degrees(m.yaw) - step["yaw"])

                    # Note were not checking throttle, however the SITL plane needs full throttle to meet the
                    # target pitch attitude, Pitch test will fail without throttle override

                    if state == state_wait:
                        # Reduced tolerance for initial trigger
                        if angle_error < (tolerance * 0.25):
                            state = state_hold
                            state_start = now

                        # Allow 10 seconds to reach attitude
                        if (now - state_start) > 10:
                            raise NotAchievedException(step["name"] + ": Failed to get to set attitude")

                    elif state == state_hold:
                        # Give 2 seconds to stabilize
                        if (now - state_start) > 2 and not (angle_error < tolerance):
                            raise NotAchievedException(step["name"] + ": Failed to hold set attitude")

                        # Hold for 10 seconds
                        if (now - state_start) > 12:
                            # move onto next step
                            self.progress("%s Done" % (step["name"]))
                            break

                    self.progress("%s %s error: %f" % (step["name"], state, angle_error))

                    time_boot_millis = 0 # FIXME
                    target_system = 1 # FIXME
                    target_component = 1 # FIXME
                    type_mask = step["type_mask"] ^ 0xFF # FIXME
                    # attitude in radians:
                    q = quaternion.Quaternion([math.radians(step["roll"]),
                                               math.radians(step["pitch"]),
                                               math.radians(step["yaw"])])
                    self.mav.mav.set_attitude_target_send(time_boot_millis,
                                                          target_system,
                                                          target_component,
                                                          type_mask,
                                                          q,
                                                          0, # roll rate, not used in AP
                                                          0, # pitch rate, not used in AP
                                                          0, # yaw rate, not used in AP
                                                          step["throttle"])
        except Exception as e:
            self.change_mode('FBWA')
            self.set_rc(3, 1700)
            raise e

        # back to FBWA
        self.change_mode('FBWA')
        self.set_rc(3, 1700)
        self.wait_level_flight()

    def test_stabilize(self, count=1):
        """Fly stabilize mode."""
        # full throttle!
        self.set_rc_from_map({3: 2000, 2: 1300})
        self.change_altitude(300, relative=True)
        self.set_rc(2, 1500)

        self.change_mode('STABILIZE')

        while count > 0:
            self.progress("Starting roll")
            self.set_rc(1, 2000)
            self.wait_roll(-150, accuracy=90)
            self.wait_roll(150, accuracy=90)
            self.wait_roll(0, accuracy=90)
            count -= 1

        self.set_rc(1, 1500)
        self.wait_roll(0, accuracy=5)

        # back to FBWA
        self.change_mode('FBWA')
        self.set_rc(3, 1700)
        return self.wait_level_flight()

    def test_acro(self, count=1):
        """Fly ACRO mode."""
        # full throttle!
        self.set_rc_from_map({3: 2000, 2: 1300})
        self.change_altitude(300, relative=True)
        self.set_rc(2, 1500)

        self.change_mode('ACRO')

        while count > 0:
            self.progress("Starting roll")
            self.set_rc(1, 1000)
            self.wait_roll(-150, accuracy=90)
            self.wait_roll(150, accuracy=90)
            self.wait_roll(0, accuracy=90)
            count -= 1
        self.set_rc(1, 1500)

        # back to FBWA
        self.change_mode('FBWA')

        self.wait_level_flight()

        self.change_mode('ACRO')

        count = 2
        while count > 0:
            self.progress("Starting loop")
            self.set_rc(2, 1000)
            self.wait_pitch(-60, accuracy=20)
            self.wait_pitch(0, accuracy=20)
            count -= 1

        self.set_rc(2, 1500)

        # back to FBWA
        self.change_mode('FBWA')
        self.set_rc(3, 1700)
        return self.wait_level_flight()

    def test_FBWB(self, mode='FBWB'):
        """Fly FBWB or CRUISE mode."""
        self.change_mode(mode)
        self.set_rc_from_map({3: 1700, 2: 1500})

        # lock in the altitude by asking for an altitude change then releasing
        self.set_rc(2, 1000)
        self.wait_distance(50, accuracy=20)
        self.set_rc(2, 1500)
        self.wait_distance(50, accuracy=20)

        m = self.assert_receive_message('VFR_HUD')
        initial_alt = m.alt
        self.progress("Initial altitude %u\n" % initial_alt)

        self.progress("Flying right circuit")
        # do 4 turns
        for i in range(0, 4):
            # hard left
            self.progress("Starting turn %u" % i)
            self.set_rc(1, 1800)
            try:
                self.wait_heading(0 + (90*i), accuracy=20, timeout=60)
            except Exception as e:
                self.set_rc(1, 1500)
                raise e
            self.set_rc(1, 1500)
            self.progress("Starting leg %u" % i)
            # This is a minimum leg length, not a stopping target. At high
            # speedup successive position samples can skip a narrow band.
            self.wait_distance_to_location(self.get_location(), 100, float('inf'))
        self.progress("Circuit complete")

        self.progress("Flying rudder left circuit")
        # do 4 turns
        for i in range(0, 4):
            # hard left
            self.progress("Starting turn %u" % i)
            self.set_rc(4, 1900)
            try:
                self.wait_heading(360 - (90*i), accuracy=20, timeout=60)
            except Exception as e:
                self.set_rc(4, 1500)
                raise e
            self.set_rc(4, 1500)
            self.progress("Starting leg %u" % i)
            self.wait_distance_to_location(self.get_location(), 100, float('inf'))
        self.progress("Circuit complete")

        m = self.assert_receive_message('VFR_HUD')
        final_alt = m.alt
        self.progress("Final altitude %u initial %u\n" %
                      (final_alt, initial_alt))

        # back to FBWA
        self.change_mode('FBWA')

        if abs(final_alt - initial_alt) > 20:
            raise NotAchievedException("Failed to maintain altitude")

        return self.wait_level_flight()

    def fly_mission(self, filename, mission_timeout=60.0, strict=True, quadplane=False):
        """Fly a mission from a file."""
        self.progress("Flying mission %s" % filename)
        num_wp = self.load_mission(filename, strict=strict)-1
        self.fly_mission_waypoints(num_wp, mission_timeout=mission_timeout, quadplane=quadplane)

    def fly_mission_waypoints(self, num_wp, mission_timeout=60.0, quadplane=False,
                              dist_to_final_wp_threshold_m: float | None = None):
        self.set_current_waypoint(0, check_afterwards=False)
        self.context_push()
        self.context_collect('STATUSTEXT')
        self.change_mode('AUTO')
        if dist_to_final_wp_threshold_m is None:
            dist_to_final_wp_threshold_m = 60.0
        self.wait_waypoint(1, num_wp, max_dist_to_final_wp_m=dist_to_final_wp_threshold_m, timeout=mission_timeout)
        self.wait_groundspeed(0, 0.5, timeout=mission_timeout)
        if quadplane:
            self.wait_statustext("Throttle disarmed", timeout=200, check_context=True)
        else:
            self.wait_statustext("Auto disarmed", timeout=60, check_context=True)
        self.context_pop()
        self.progress("Mission OK")

    def DO_REPOSITION(self):
        '''Test mavlink DO_REPOSITION command'''
        self.progress("Takeoff")
        self.takeoff(alt=50)
        self.set_rc(3, 1500)
        self.progress("Entering guided and flying somewhere constant")
        self.change_mode("GUIDED")
        loc = self.get_location()
        self.location_offset_ne(loc, 500, 500)

        new_alt = 100
        self.run_cmd_int(
            mavutil.mavlink.MAV_CMD_DO_REPOSITION,
            p5=int(loc.lat * 1e7),
            p6=int(loc.lng * 1e7),
            p7=new_alt,    # alt
            frame=mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
        )
        self.wait_altitude(new_alt-10, new_alt, timeout=30, relative=True)

        self.install_terrain_handlers_context()

        self.location_offset_ne(loc, 500, 500)
        terrain_height_wanted = 150
        self.run_cmd_int(
            mavutil.mavlink.MAV_CMD_DO_REPOSITION,
            0,
            0,
            0,
            0,
            int(loc.lat*1e7),
            int(loc.lng*1e7),
            terrain_height_wanted,    # alt
            frame=mavutil.mavlink.MAV_FRAME_GLOBAL_TERRAIN_ALT,
        )

        # move to specific terrain-relative altitude and hold for <n> seconds
        tstart = self.get_sim_time_cached()
        achieve_start = None
        tr = None
        while True:
            if self.get_sim_time_cached() - tstart > 120:
                raise NotAchievedException("Did not move to correct terrain alt")

            m = self.assert_receive_message('TERRAIN_REPORT')
            tr = m
            terrain_height_achieved = m.current_height
            self.progress("terrain_alt=%f want=%f" %
                          (terrain_height_achieved, terrain_height_wanted))
            if m is None:
                continue
            if abs(terrain_height_wanted - terrain_height_achieved) > 5:
                if achieve_start is not None:
                    self.progress("Achieve stop")
                    achieve_start = None
            elif achieve_start is None:
                self.progress("Achieve start")
                achieve_start = self.get_sim_time_cached()
            if achieve_start is not None:
                if self.get_sim_time_cached() - achieve_start > 10:
                    break
        m = self.assert_receive_message('GLOBAL_POSITION_INT')
        self.progress("TR: %s" % tr)
        self.progress("GPI: %s" % m)
        min_delta = 4
        delta = abs(m.relative_alt/1000.0 - tr.current_height)
        if abs(delta < min_delta):
            raise NotAchievedException("Expected altitude delta (want=%f got=%f)" %
                                       (min_delta, delta))

        self.fly_home_land_and_disarm(timeout=180)

    def DO_REPOSITION_mode_change_refused(self):
        '''DO_REPOSITION must not redirect the vehicle if it cannot change into GUIDED'''
        self.start_flying_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 50),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 3000, 0, 50),
        ])
        self.wait_current_waypoint(2, timeout=60)
        self.wait_distance_to_home(300, 1000, timeout=60)

        self.set_parameter("FLTMODE_GCSBLOCK", 1 << 13)  # GUIDED
        target = self.offset_location_ne(self.home_position_as_location(), 0, -1500)
        self.run_cmd_int(
            mavutil.mavlink.MAV_CMD_DO_REPOSITION,
            p2=mavutil.mavlink.MAV_DO_REPOSITION_FLAGS_CHANGE_MODE,
            p5=int(target.lat * 1e7),
            p6=int(target.lng * 1e7),
            p7=50,
            frame=mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
            want_result=mavutil.mavlink.MAV_RESULT_FAILED,
        )
        self.assert_mode_is('AUTO')

        # still flying the mission leg north, not heading for the reposition target:
        self.wait_and_maintain(
            value_name="TargetBearing",
            target=0,
            current_value_getter=lambda: self.assert_receive_message('NAV_CONTROLLER_OUTPUT').target_bearing,
            validator=lambda value, target: self.heading_delta(value, target) <= 10,
            minimum_duration=10,
            timeout=30,
        )

        self.reboot_sitl(force=True)

    def ExternalPositionEstimate(self):
        '''Test mavlink EXTERNAL_POSITION_ESTIMATE command'''
        if not hasattr(mavutil.mavlink, 'MAV_CMD_EXTERNAL_POSITION_ESTIMATE'):
            raise OldpymavlinkException("pymavlink too old; upgrade pymavlink to get MAV_CMD_EXTERNAL_POSITION_ESTIMATE")  # noqa
        self.change_mode("TAKEOFF")
        self.wait_ready_to_arm()
        self.arm_vehicle()
        self.wait_altitude(48, 52, relative=True)

        loc = self.get_location()
        self.location_offset_ne(loc, 2000, 2000)

        # setting external position fail while we have GPS lock
        self.progress("set new position with GPS")
        self.run_cmd_int(
            mavutil.mavlink.MAV_CMD_EXTERNAL_POSITION_ESTIMATE,
            p1=self.get_sim_time()-1, # transmit time
            p2=0.5, # processing delay
            p3=50, # accuracy
            p5=int(loc.lat * 1e7),
            p6=int(loc.lng * 1e7),
            p7=float("NaN"),    # alt
            frame=mavutil.mavlink.MAV_FRAME_GLOBAL,
            want_result=mavutil.mavlink.MAV_RESULT_FAILED,
        )

        self.progress("disable the GPS")
        self.run_auxfunc(
            65,
            2,
            want_result=mavutil.mavlink.MAV_RESULT_ACCEPTED
        )

        self.delay_sim_time(20, "fly for a bit to get into non-aiding state")

        self.progress("getting base position")
        gpi = self.assert_receive_message('GLOBAL_POSITION_INT', timeout=5)
        loc = Location.latlon_only(gpi.lat*1e-7, gpi.lon*1e-7)

        self.progress("set new position with no GPS")
        self.run_cmd_int(
            mavutil.mavlink.MAV_CMD_EXTERNAL_POSITION_ESTIMATE,
            p1=self.get_sim_time()-1, # transmit time
            p2=0.5, # processing delay
            p3=50, # accuracy
            p5=gpi.lat+1,
            p6=gpi.lon+1,
            p7=float("NaN"),    # alt
            frame=mavutil.mavlink.MAV_FRAME_GLOBAL,
            want_result=mavutil.mavlink.MAV_RESULT_ACCEPTED
        )

        self.delay_sim_time(3, "let new position get processed")

        gpi2 = self.assert_receive_message('GLOBAL_POSITION_INT', timeout=5)
        loc2 = Location.latlon_only(gpi2.lat*1e-7, gpi2.lon*1e-7)
        dist = self.get_distance(loc, loc2)

        self.progress("dist is %.1f" % dist)
        if dist > 200:
            raise NotAchievedException("Position error dist=%.1f" % dist)

        self.progress("re-enable the GPS")
        self.run_auxfunc(
            65,
            0,
            want_result=mavutil.mavlink.MAV_RESULT_ACCEPTED
        )

        self.progress("flying home")
        self.fly_home_land_and_disarm()

    def DeepStall(self):
        '''Test DeepStall Landing'''
        # self.fly_deepstall_absolute()
        self.fly_deepstall_relative()

    def fly_deepstall_absolute(self):
        self.start_subtest("DeepStall Relative Absolute")
        deepstall_elevator_pwm = 1661
        self.set_parameters({
            "LAND_TYPE": 1,
            "LAND_DS_ELEV_PWM": deepstall_elevator_pwm,
            "RTL_AUTOLAND": 1,
        })
        self.start_flying_mission("plane-deepstall-mission.txt")
        self.progress("Waiting for deepstall messages")

        # note that the following two don't necessarily happen in this
        # order, but at very high speedups we may miss the elevator
        # PWM if we first look for the text (due to the get_sim_time()
        # in wait_servo_channel_value)

        self.context_collect('STATUSTEXT')

        # assume elevator is on channel 2:
        self.wait_servo_channel_value(2, deepstall_elevator_pwm, timeout=240)

        self.wait_text("Deepstall: Entry: ", check_context=True)

        self.disarm_wait(timeout=120)

        self.progress("Flying home")
        self.set_current_waypoint(0, check_afterwards=False)
        self.takeoff(10)
        self.set_parameter("LAND_TYPE", 0)
        self.fly_home_land_and_disarm()

    def fly_deepstall_relative(self):
        self.start_subtest("DeepStall Relative")
        deepstall_elevator_pwm = 1661
        self.set_parameters({
            "LAND_TYPE": 1,
            "LAND_DS_ELEV_PWM": deepstall_elevator_pwm,
            "RTL_AUTOLAND": 1,
        })
        self.start_flying_mission("plane-deepstall-relative-mission.txt")
        self.wait_current_waypoint(4)

        # assume elevator is on channel 2:
        self.wait_servo_channel_value(2, deepstall_elevator_pwm, timeout=240)

        self.progress("Waiting for stage DEEPSTALL_STAGE_LAND")
        self.assert_receive_message(
            'DEEPSTALL',
            condition='DEEPSTALL.stage==6',
            timeout=240,
        )
        self.progress("Reached stage DEEPSTALL_STAGE_LAND")

        self.disarm_wait(timeout=120)
        self.set_current_waypoint(0, check_afterwards=False)

        self.progress("Flying home")
        self.set_current_waypoint(0, check_afterwards=False)
        self.takeoff(100)
        self.set_parameter("LAND_TYPE", 0)
        self.fly_home_land_and_disarm(timeout=240)

    def SmartBattery(self):
        '''Test smart battery logging etc'''
        self.set_parameters({
            "BATT_MONITOR": 16, # Maxell battery monitor
        })

        # Must reboot sitl after setting monitor type for SMBus parameters to be set due to dynamic group
        self.reboot_sitl()
        self.set_parameters({
            "BATT_I2C_BUS": 2,      # specified in SIM_I2C.cpp
            "BATT_I2C_ADDR": 11,    # specified in SIM_I2C.cpp
        })
        self.reboot_sitl()

        self.wait_ready_to_arm()
        m = self.assert_receive_message('BATTERY_STATUS', timeout=10)
        if m.voltages_ext[0] == 65536:
            raise NotAchievedException("Flag value rather than voltage")
        if abs(m.voltages_ext[0] - 1000) > 300:
            raise NotAchievedException("Did not get good ext voltage (got=%f)" %
                                       (m.voltages_ext[0],))
        self.arm_vehicle()
        self.delay_sim_time(5, reason="battery log data to be written")
        self.disarm_vehicle()
        if not self.current_onboard_log_contains_message("BCL2"):
            raise NotAchievedException("Expected BCL2 message")

    def context_push_do_change_speed(self):
        # the following lines ensure we revert these parameter values
        # - DO_CHANGE_AIRSPEED is a permanent vehicle change!
        self.context_push()
        self.set_parameters({
            "AIRSPEED_CRUISE": self.get_parameter("AIRSPEED_CRUISE"),
            "MIN_GROUNDSPEED": self.get_parameter("MIN_GROUNDSPEED"),
            "TRIM_THROTTLE": self.get_parameter("TRIM_THROTTLE"),
        })

    def DO_CHANGE_SPEED(self):
        '''Test DO_CHANGE_SPEED command/item'''
        self.set_parameters({
            "RTL_AUTOLAND": 1,
        })

        self.context_push_do_change_speed()
        self.DO_CHANGE_SPEED_mavlink_long()
        self.context_pop()

        self.set_current_waypoint(1)
        self.zero_throttle()

        self.context_push_do_change_speed()
        self.DO_CHANGE_SPEED_mavlink_int()
        self.context_pop()

        self.context_push_do_change_speed()
        self.DO_CHANGE_SPEED_mission()
        self.context_pop()

    def DO_CHANGE_SPEED_mission(self):
        '''test DO_CHANGE_SPEED as a mission item'''
        self.start_subtest("DO_CHANGE_SPEED_mission")
        self.load_mission("mission.txt")
        self.set_current_waypoint(1)

        self.progress("Takeoff")
        self.set_rc(3, 1000)
        self.takeoff(alt=10)
        self.set_rc(3, 1500)

        self.start_subtest("Check initial speed")

        self.change_mode('AUTO')

        checks = [
            (1, self.get_parameter("AIRSPEED_CRUISE")),
            (3, 10),
            (5, 20),
            (7, 15),
        ]

        for (current_waypoint, want_airspeed) in checks:
            self.wait_current_waypoint(current_waypoint, timeout=150)
            self.wait_airspeed(want_airspeed-1, want_airspeed+1, minimum_duration=5, timeout=120)

        self.fly_home_land_and_disarm()

    def GuidedThrottleNudge(self):
        '''ensure THROTTLE_NUDGE nudges target airspeed in GUIDED mode'''
        # regression test for throttle-nudge being ignored in GUIDED (issue #26094)
        self.set_parameters({
            "THROTTLE_NUDGE": 1,
            "AIRSPEED_CRUISE": 22,
            "AIRSPEED_MAX": 32,
            "ARSPD_USE": 1,
            # keep the vehicle flying near-straight for a stable airspeed
            # reading while staying bounded near home
            "WP_LOITER_RAD": 250,
        })
        self.takeoff(alt=100, mode="TAKEOFF", timeout=120)
        self.set_rc(3, 1500)
        self.change_mode("GUIDED")
        # hold position near the current location so the vehicle loiters
        # (auto-throttle active) rather than flying away from home
        self.send_do_reposition(self.get_location(frame=AltFrame.ABOVE_HOME))
        self.delay_sim_time(10, reason="vehicle to establish GUIDED position")

        self.start_subtest("Neutral throttle: target airspeed sits at cruise")
        self.wait_airspeed(20, 24, minimum_duration=5, timeout=60)

        self.start_subtest("Full throttle: nudge raises target airspeed toward AIRSPEED_MAX")
        self.set_rc(3, 2000)
        self.wait_airspeed(28, 40, minimum_duration=5, timeout=60)

        self.start_subtest("Neutral throttle: nudge released, back to cruise")
        self.set_rc(3, 1500)
        self.wait_airspeed(20, 24, minimum_duration=5, timeout=60)

        self.start_subtest("Offboard guided speed active: throttle nudge stays suppressed")
        # an active offboard airspeed slew must keep suppressing the nudge
        self.run_cmd(
            mavutil.mavlink.MAV_CMD_GUIDED_CHANGE_SPEED,
            p1=0,   # SPEED_TYPE_AIRSPEED
            p2=26,  # target airspeed m/s (between cruise and AIRSPEED_MAX)
            p3=5,   # acceleration m/s/s
        )
        self.delay_sim_time(8, reason="offboard airspeed slew to take effect")
        self.set_rc(3, 2000)
        # with a slew active the nudge is suppressed, so the target holds at
        # the commanded 26 m/s and does not climb toward AIRSPEED_MAX (32)
        self.wait_airspeed(24, 28, minimum_duration=8, timeout=40)
        self.set_rc(3, 1500)

        self.reboot_sitl(force=True)

    def DO_CHANGE_SPEED_mavlink_int(self):
        self.DO_CHANGE_SPEED_mavlink(self.run_cmd_int)

    def DO_CHANGE_SPEED_mavlink_long(self):
        self.DO_CHANGE_SPEED_mavlink(self.run_cmd)

    def DO_CHANGE_SPEED_mavlink(self, run_cmd_method):
        '''test DO_CHANGE_SPEED as a mavlink command'''
        self.progress("Takeoff")
        self.takeoff(alt=100, mode="TAKEOFF", timeout=120)
        self.set_rc(3, 1500)
        # ensure we know what the airspeed is:
        self.progress("Entering guided and flying somewhere constant")
        self.change_mode("GUIDED")
        self.run_cmd_int(
            mavutil.mavlink.MAV_CMD_DO_REPOSITION,
            p5=12345, # lat* 1e7
            p6=12345, # lon* 1e7
            p7=100,   # alt
            frame=mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
        )
        self.delay_sim_time(10, reason="vehicle to establish GUIDED position")
        self.progress("Ensuring initial speed is known and relatively constant")
        initial_speed = 22.0
        timeout = 15
        self.wait_airspeed(initial_speed-1, initial_speed+1, minimum_duration=5, timeout=timeout)

        self.start_subtest("Setting groundspeed")
        for new_target_groundspeed in initial_speed + 5, initial_speed + 2:
            run_cmd_method(
                mavutil.mavlink.MAV_CMD_DO_CHANGE_SPEED,
                p1=1, # groundspeed
                p2=new_target_groundspeed,
                p3=-1, # throttle / no change
                p4=0, # absolute values
            )
            self.wait_groundspeed(new_target_groundspeed-2, new_target_groundspeed+2, timeout=80, minimum_duration=5)
            self.progress("Adding some wind, ensuring groundspeed holds")
            self.set_parameter("SIM_WIND_SPD", 5)
            self.delay_sim_time(5, reason="wind to take effect")
            self.wait_groundspeed(new_target_groundspeed-2, new_target_groundspeed+2, timeout=40, minimum_duration=5)
            self.set_parameter("SIM_WIND_SPD", 0)

        # clear target groundspeed
        run_cmd_method(
            mavutil.mavlink.MAV_CMD_DO_CHANGE_SPEED,
            p1=1, # groundspeed
            p2=0,
            p3=-1, # throttle / no change
            p4=0, # absolute values
        )

        self.start_subtest("Setting airspeed")
        for new_target_airspeed in initial_speed - 5, initial_speed + 5:
            run_cmd_method(
                mavutil.mavlink.MAV_CMD_DO_CHANGE_SPEED,
                p1=0, # airspeed
                p2=new_target_airspeed,
                p3=-1, # throttle / no change
                p4=0, # absolute values
            )
            self.wait_airspeed(new_target_airspeed-2, new_target_airspeed+2, minimum_duration=5)

        self.context_push()
        self.progress("Adding some wind, hoping groundspeed increases/decreases")
        self.set_parameters({
            "SIM_WIND_SPD": 7,
            "SIM_WIND_DIR": 270,
        })
        self.delay_sim_time(5, reason="wind to take effect")
        timeout = 10
        tstart = self.get_sim_time()
        while True:
            if self.get_sim_time_cached() - tstart > timeout:
                raise NotAchievedException("Did not achieve groundspeed delta")
            m = self.assert_receive_message('VFR_HUD')
            delta = abs(m.airspeed - m.groundspeed)
            want_delta = 5
            self.progress("groundspeed and airspeed should be different (have=%f want=%f)" % (delta, want_delta))
            if delta > want_delta:
                break
        self.context_pop()

        # cancel minimum groundspeed:
        run_cmd_method(
            mavutil.mavlink.MAV_CMD_DO_CHANGE_SPEED,
            p1=0, # groundspeed
            p2=-2,  # return to default
            p3=0, # throttle / no change
            p4=0, # absolute values
        )
        # cancel airspeed:
        run_cmd_method(
            mavutil.mavlink.MAV_CMD_DO_CHANGE_SPEED,
            p1=1, # airspeed
            p2=-2,  # return to default
            p3=0, # throttle / no change
            p4=0, # absolute values
        )

        self.start_subtest("Setting throttle")
        self.set_parameter('ARSPD_USE', 0)  # setting throttle only effective without airspeed
        for (set_throttle, expected_throttle) in (97, 79), (60, 51), (95, 77):
            run_cmd_method(
                mavutil.mavlink.MAV_CMD_DO_CHANGE_SPEED,
                p1=3, # throttle
                p2=0,
                p3=set_throttle, # throttle / no change
                p4=0, # absolute values
            )
            self.wait_message_field_values('VFR_HUD', {
                "throttle": expected_throttle,
            }, minimum_duration=5, epsilon=5)

        self.fly_home_land_and_disarm(timeout=240)

    def fly_home_land_and_disarm(self, timeout=240):
        # timeout covers flying the whole approach, not just a state
        # change: we jump to waypoint 8 from wherever the test left the
        # vehicle and then fly the rest of the mission.  120s was only
        # just enough - a passing run from 2.2km out used 115.8s of it -
        # so a run which flew a little further, or started a little
        # higher, failed with "Did not get wanted current waypoint"
        # while still sequencing waypoints normally.
        filename = "flaps.txt"
        self.progress("Using %s to fly home" % filename)
        n = self.load_generic_mission(filename)
        self.change_mode("AUTO")
        # don't set current waypoint to 8 unless we're distant from it
        # or we arrive instantly and never see it as our current
        # waypoint:
        self.wait_distance_to_waypoint(8, 100, 10000000)
        self.set_current_waypoint(8)
        self.wait_current_waypoint(n-1, timeout=timeout)
        self.wait_disarmed(60)

    def TestFlaps(self):
        """Test flaps functionality."""
        filename = "flaps.txt"
        flaps_ch = 5
        flaps_ch_min = 1000
        flaps_ch_trim = 1500
        flaps_ch_max = 2000

        servo_ch = 5
        servo_ch_min = 1200
        servo_ch_trim = 1300
        servo_ch_max = 1800

        self.set_parameters({
            "SERVO%u_FUNCTION" % servo_ch: 3, # flapsauto
            "RC%u_OPTION" % flaps_ch: 208, # Flaps RCx_OPTION
            "LAND_FLAP_PERCNT": 50,
            "LOG_DISARMED": 1,
            "RTL_AUTOLAND": 1,

            "RC%u_MIN" % flaps_ch: flaps_ch_min,
            "RC%u_MAX" % flaps_ch: flaps_ch_max,
            "RC%u_TRIM" % flaps_ch: flaps_ch_trim,

            "SERVO%u_MIN" % servo_ch: servo_ch_min,
            "SERVO%u_MAX" % servo_ch: servo_ch_max,
            "SERVO%u_TRIM" % servo_ch: servo_ch_trim,
        })

        self.progress("check flaps are not deployed")
        self.set_rc(flaps_ch, flaps_ch_min)
        self.wait_servo_channel_value(servo_ch, servo_ch_min, timeout=3)
        self.progress("deploy the flaps")
        self.set_rc(flaps_ch, flaps_ch_max)
        tstart = self.get_sim_time()
        self.wait_servo_channel_value(servo_ch, servo_ch_max)
        tstop = self.get_sim_time_cached()
        delta_time = tstop - tstart
        delta_time_min = 0.5
        delta_time_max = 1.5
        if delta_time < delta_time_min or delta_time > delta_time_max:
            raise NotAchievedException((
                "Flaps Slew not working (%f seconds)" % (delta_time,)))
        self.progress("undeploy flaps")
        self.set_rc(flaps_ch, flaps_ch_min)
        self.wait_servo_channel_value(servo_ch, servo_ch_min)

        self.start_flying_mission(filename)
        self.start_subtest("flaps should deploy for landing")  # (RC input value used for position?!)
        self.wait_servo_channel_value(servo_ch, flaps_ch_trim, timeout=300)
        self.start_subtest("flaps should undeploy at the end")
        self.wait_servo_channel_value(servo_ch, servo_ch_min, timeout=30)

        self.progress("Flaps OK")

        # because we have used flaps, RC output 5 is now non-zero -
        # it's actually the SERVO5_MIN value of 1100 now.  The simulator
        # sees that as 100us above the zero-position (it is
        # 1000-to-2000 for flaps).  That slows the aircraft down!
        self.reboot_sitl()

    def TestAutoSpeedFlaps(self):
        """Test auto flap deployment based on airspeed thresholds."""
        servo_ch = 5
        servo_ch_min = 1200
        servo_ch_max = 1800

        flap_1_speed = 18   # m/s
        flap_2_speed = 12   # m/s
        flap_1_percent = 30
        flap_2_percent = 60

        def flap_pct_to_pwm(pct):
            return int(servo_ch_min + (pct / 100.0) * (servo_ch_max - servo_ch_min))

        flap_1_pwm = flap_pct_to_pwm(flap_1_percent)   # 1380
        flap_2_pwm = flap_pct_to_pwm(flap_2_percent)   # 1560
        pwm_epsilon = 20

        self.set_parameters({
            "SERVO%u_FUNCTION" % servo_ch: 3,     # flapsauto
            "SERVO%u_MIN" % servo_ch: servo_ch_min,
            "SERVO%u_MAX" % servo_ch: servo_ch_max,
            "SERVO%u_TRIM" % servo_ch: servo_ch_min,
            "FLAP_1_SPEED": flap_1_speed,
            "FLAP_2_SPEED": flap_2_speed,
            "FLAP_1_PERCNT": flap_1_percent,
            "FLAP_2_PERCNT": flap_2_percent,
            "FLAP_SLEWRATE": 100,
            "TKOFF_FLAP_PCNT": 0,
            "AIRSPEED_CRUISE": 22,
            "AIRSPEED_MAX": 30,
            "ARSPD_USE": 1,
        })

        self.takeoff(alt=100, mode="TAKEOFF", timeout=120)
        self.set_rc(3, 1500)
        self.change_mode("GUIDED")
        self.delay_sim_time(5, reason="establish guided flight")

        self.start_subtest("Target-airspeed-based auto flap deployment in GUIDED mode")

        self.progress("No flaps when target above FLAP_1_SPEED")
        self.run_cmd(
            mavutil.mavlink.MAV_CMD_DO_CHANGE_SPEED,
            p1=0,   # airspeed type
            p2=22,  # above FLAP_1_SPEED=18
            p3=-1,
        )
        self.wait_servo_channel_value(servo_ch, servo_ch_min, epsilon=pwm_epsilon, timeout=10)

        self.progress("FLAP_1 deploys when target drops below FLAP_1_SPEED")
        self.run_cmd(
            mavutil.mavlink.MAV_CMD_DO_CHANGE_SPEED,
            p1=0,
            p2=15,  # between FLAP_2_SPEED=12 and FLAP_1_SPEED=18
            p3=-1,
        )
        self.wait_servo_channel_value(servo_ch, flap_1_pwm, epsilon=pwm_epsilon, timeout=10)

        self.progress("FLAP_2 deploys when target drops below FLAP_2_SPEED")
        self.run_cmd(
            mavutil.mavlink.MAV_CMD_DO_CHANGE_SPEED,
            p1=0,
            p2=10,  # below FLAP_2_SPEED=12
            p3=-1,
        )
        self.wait_servo_channel_value(servo_ch, flap_2_pwm, epsilon=pwm_epsilon, timeout=10)

        self.progress("Flaps retract when target rises above FLAP_1_SPEED")
        self.run_cmd(
            mavutil.mavlink.MAV_CMD_DO_CHANGE_SPEED,
            p1=0,
            p2=22,
            p3=-1,
        )
        self.wait_servo_channel_value(servo_ch, servo_ch_min, epsilon=pwm_epsilon, timeout=10)

        self.start_subtest("FLAP_ACTUAL_SPEED deploys flaps in non-auto modes using measured airspeed")
        # Set FLAP_1_SPEED above the cruise airspeed so measured speed will be below threshold
        self.set_parameter("FLAP_1_SPEED", 26)  # above typical cruise of ~22 m/s
        self.set_parameter("FLIGHT_OPTIONS", 1 << 15)  # enable FLAP_ACTUAL_SPEED
        self.change_mode("FBWA")
        # cruise throttle, not full throttle: at 1700 the aircraft settles around
        # 26.6m/s, *above* the FLAP_1_SPEED we just set, so the flaps deploy on the
        # way up through 26 and retract again a few seconds later.  Both assertions
        # below then only hold during that transient, and which side of the bound
        # the first sample lands on decides the run.
        self.set_rc(3, 1500)
        # a settled airspeed below the threshold, not one passing through it:
        self.wait_airspeed(18, 24, timeout=30, minimum_duration=5)
        self.wait_servo_channel_value(servo_ch, flap_1_pwm, epsilon=pwm_epsilon, timeout=15)

        self.progress("Flaps retract when FLAP_ACTUAL_SPEED option is disabled")
        self.set_parameter("FLIGHT_OPTIONS", 0)
        self.wait_servo_channel_value(servo_ch, servo_ch_min, epsilon=pwm_epsilon, timeout=10)

        self.fly_home_land_and_disarm(timeout=180)

    def TestRCRelay(self):
        '''Test Relay RC Channel Option'''
        self.set_parameters({
            "RELAY1_FUNCTION": 1, # Enable relay as a standard relay pin
            "RC12_OPTION": 28 # Relay On/Off
        })
        self.set_rc(12, 1000)
        self.reboot_sitl() # needed for RC12_OPTION and RELAY1_FUNCTION to take effect

        off = self.get_parameter("SIM_PIN_MASK")
        if off:
            raise PreconditionFailedException("SIM_MASK_PIN off")

        # allow time for the RC library to register initial value:
        self.delay_sim_time(1, reason="RC library to register initial value")

        self.set_rc(12, 2000)
        self.wait_heartbeat()
        self.wait_heartbeat()

        on = self.get_parameter("SIM_PIN_MASK")
        if not on:
            raise NotAchievedException("SIM_PIN_MASK doesn't reflect ON")
        self.set_rc(12, 1000)
        self.wait_heartbeat()
        self.wait_heartbeat()
        off = self.get_parameter("SIM_PIN_MASK")
        if off:
            raise NotAchievedException("SIM_PIN_MASK doesn't reflect OFF")

    def TestRCCamera(self):
        '''Test RC Option - Camera Trigger'''
        self.set_parameter("RC12_OPTION", 9) # CameraTrigger
        self.set_parameter("CAM1_TYPE", 1)   # Camera with servo trigger
        self.reboot_sitl() # needed for RC12_OPTION to take effect

        x = self.mav.messages.get("CAMERA_FEEDBACK", None)
        if x is not None:
            raise PreconditionFailedException("Receiving CAMERA_FEEDBACK?!")

        # collect the feedback rather than waiting for it: the vehicle
        # emits it as soon as it latches the new RC value, which can be
        # before the RC_CHANNELS that set_rc() is itself waiting for -
        # and that wait reads and discards every other message it sees,
        # so the feedback is gone by the time we ask for it:
        #     CAMERA_FEEDBACK  11:32:00.753
        #     RC values good   11:32:00.754   <- swallowed it
        #     Did not get CAMERA_FEEDBACK after 10.0 seconds
        self.context_collect('CAMERA_FEEDBACK')
        self.set_rc(12, 2000)
        x = self.assert_receive_message('CAMERA_FEEDBACK', timeout=10, check_context=True)
        self.set_rc(12, 1000)

        self.wait_ready_to_arm()

        original_alt = self.get_altitude()

        takeoff_alt = 30
        # TAKEOFF mode rather than the default FBWA climb: FBWA accepts any
        # altitude in [alt, alt+30] and is still climbing at full throttle
        # when it returns, so the camera below can fire well above the
        # window this test then asserts.  TAKEOFF levels off at TKOFF_ALT.
        self.takeoff(takeoff_alt, mode="TAKEOFF")
        # clear the collection so the only feedback in it is the one this
        # trigger produces; the altitudes below are asserted against it,
        # and the message from the trigger on the ground was taken before
        # the takeoff.
        self.context_clear_collection('CAMERA_FEEDBACK')
        self.set_rc(12, 2000)
        x = self.assert_receive_message('CAMERA_FEEDBACK', check_context=True)
        self.set_rc(12, 1000)
        if abs(x.alt_rel - takeoff_alt) > 10:
            raise NotAchievedException("Bad relalt (want=%f vs got=%f)" % (takeoff_alt, x.alt_rel))
        if abs(x.alt_msl - (original_alt+30)) > 10:
            raise NotAchievedException("Bad absalt (want=%f vs got=%f)" % (original_alt+30, x.alt_msl))

        loc = self.get_location()
        self.run_cmd_int(
            mavutil.mavlink.MAV_CMD_DO_REPOSITION,
            p2=mavutil.mavlink.MAV_DO_REPOSITION_FLAGS_CHANGE_MODE,
            p5=int(loc.lat * 1e7),
            p6=int(loc.lng * 1e7),
            p7=x.alt_rel,    # alt
            frame=mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
        )
        expected_radius = 100
        self.wait_circling_point_with_radius(loc, expected_radius)

        self.context_clear_collection('CAMERA_FEEDBACK')
        self.set_rc(12, 2000)
        self.delay_sim_time(1, reason="camera trigger to register")
        self.set_rc(12, 1000)
        self.assert_received_message_field_values('CAMERA_FEEDBACK', {
            "roll": math.degrees(self.assert_receive_message('ATTITUDE').roll),
        }, check_context=True, epsilon=5.0)

        self.fly_home_land_and_disarm()

    def ThrottleFailsafe(self):
        '''Fly throttle failsafe'''
        self.change_mode('MANUAL')
        m = self.assert_receive_message('SYS_STATUS')
        receiver_bit = mavutil.mavlink.MAV_SYS_STATUS_SENSOR_RC_RECEIVER
        self.progress("Testing receiver enabled")
        if (not (m.onboard_control_sensors_enabled & receiver_bit)):
            raise PreconditionFailedException()
        self.progress("Testing receiver present")
        if (not (m.onboard_control_sensors_present & receiver_bit)):
            raise PreconditionFailedException()
        self.progress("Testing receiver health")
        if (not (m.onboard_control_sensors_health & receiver_bit)):
            raise PreconditionFailedException()

        self.progress("Ensure we know original throttle value")
        self.wait_rc_channel_value(3, 1000)

        self.set_parameter("THR_FS_VALUE", 960)
        self.progress("Failing receiver (throttle-to-950)")
        self.context_collect("HEARTBEAT")
        self.set_parameter("SIM_RC_FAIL", 2) # throttle-to-950
        self.wait_mode('RTL') # long failsafe
        if (self.get_mode_from_mode_mapping("CIRCLE") not in
                [x.custom_mode for x in self.context_stop_collecting("HEARTBEAT")]):
            raise NotAchievedException("Did not go via circle mode")
        self.progress("Ensure we've had our throttle squashed to 950")
        self.wait_rc_channel_value(3, 950)
        self.do_timesync_roundtrip()
        m = self.assert_receive_message('SYS_STATUS')
        self.progress("Got (%s)" % str(m))
        self.progress("Testing receiver enabled")
        if (not (m.onboard_control_sensors_enabled & receiver_bit)):
            raise NotAchievedException("Receiver not enabled")
        self.progress("Testing receiver present")
        if (not (m.onboard_control_sensors_present & receiver_bit)):
            raise NotAchievedException("Receiver not present")
        # skip this until RC is fixed
#        self.progress("Testing receiver health")
#        if (m.onboard_control_sensors_health & receiver_bit):
#            raise NotAchievedException("Sensor healthy when it shouldn't be")
        self.set_parameter("SIM_RC_FAIL", 0)
        # wait for RC to be fetched from SITL and the receiver to recover
        self.wait_sensor_state(receiver_bit, True, True, True)
        self.do_timesync_roundtrip()
        m = self.assert_receive_message('SYS_STATUS')
        self.progress("Testing receiver enabled")
        if (not (m.onboard_control_sensors_enabled & receiver_bit)):
            raise NotAchievedException("Receiver not enabled")
        self.progress("Testing receiver present")
        if (not (m.onboard_control_sensors_present & receiver_bit)):
            raise NotAchievedException("Receiver not present")
        self.progress("Testing receiver health")
        if (not (m.onboard_control_sensors_health & receiver_bit)):
            raise NotAchievedException("Receiver not healthy2")
        self.change_mode('MANUAL')

        self.progress("Failing receiver (no-pulses)")
        self.context_collect("HEARTBEAT")
        self.set_parameter("SIM_RC_FAIL", 1) # no-pulses
        self.wait_mode('RTL') # long failsafe
        if (self.get_mode_from_mode_mapping("CIRCLE") not in
                [x.custom_mode for x in self.context_stop_collecting("HEARTBEAT")]):
            raise NotAchievedException("Did not go via circle mode")
        self.do_timesync_roundtrip()
        m = self.assert_receive_message('SYS_STATUS')
        self.progress("Got (%s)" % str(m))
        self.progress("Testing receiver enabled")
        if (not (m.onboard_control_sensors_enabled & receiver_bit)):
            raise NotAchievedException("Receiver not enabled")
        self.progress("Testing receiver present")
        if (not (m.onboard_control_sensors_present & receiver_bit)):
            raise NotAchievedException("Receiver not present")
        self.progress("Testing receiver health")
        if (m.onboard_control_sensors_health & receiver_bit):
            raise NotAchievedException("Sensor healthy when it shouldn't be")
        self.progress("Making RC work again")
        self.set_parameter("SIM_RC_FAIL", 0)
        self.progress("Giving receiver time to recover")
        self.wait_sensor_state(receiver_bit, True, True, True)
        self.do_timesync_roundtrip()
        m = self.assert_receive_message('SYS_STATUS')
        self.progress("Testing receiver enabled")
        if (not (m.onboard_control_sensors_enabled & receiver_bit)):
            raise NotAchievedException("Receiver not enabled")
        self.progress("Testing receiver present")
        if (not (m.onboard_control_sensors_present & receiver_bit)):
            raise NotAchievedException("Receiver not present")
        self.progress("Testing receiver health")
        if (not (m.onboard_control_sensors_health & receiver_bit)):
            raise NotAchievedException("Receiver not healthy")
        self.change_mode('MANUAL')

        self.progress("Ensure long failsafe can trigger when short failsafe disabled")
        self.context_push()
        self.context_collect("STATUSTEXT")
        self.set_parameters({
            "FS_SHORT_ACTN": 3, # 3 means disabled
            "SIM_RC_FAIL": 1,
        })
        self.wait_statustext("Long failsafe on", check_context=True)
        self.wait_mode("RTL")
#            self.context_clear_collection("STATUSTEXT")
        self.set_parameter("SIM_RC_FAIL", 0)
        self.wait_text("Long Failsafe Cleared", check_context=True)
        self.change_mode("MANUAL")

        self.progress("Trying again with THR_FS_VALUE")
        self.set_parameters({
            "THR_FS_VALUE": 960,
            "SIM_RC_FAIL": 2,
        })
        self.wait_statustext("Long Failsafe on", check_context=True)
        self.wait_mode("RTL")
        self.context_pop()

        self.start_subtest("Not use RC throttle input when THR_FAILSAFE==2")
        self.takeoff(100)
        self.set_rc_from_map({3: 1800, 1: 2000})
        self.wait_attitude(desroll=45, timeout=1)
        self.context_push()
        self.set_parameters({
            "THR_FAILSAFE": 2,
            "SIM_RC_FAIL": 1,  # no pulses
        })
        self.delay_sim_time(1, reason="failsafe to take effect")
        self.wait_attitude(desroll=0, timeout=5)
        self.assert_servo_channel_value(3, self.get_parameter("RC3_MIN"))
        self.set_parameters({
            "SIM_RC_FAIL": 0,  # fix receiver
        })
        self.zero_throttle()
        self.disarm_vehicle(force=True)
        self.context_pop()
        self.reboot_sitl()

    def ThrottleFailsafeFence(self):
        '''Fly fence survives throttle failsafe'''
        fence_bit = mavutil.mavlink.MAV_SYS_STATUS_GEOFENCE

        self.progress("Checking fence is not present before being configured")
        m = self.assert_receive_message('SYS_STATUS')
        self.progress("Got (%s)" % str(m))
        if (m.onboard_control_sensors_enabled & fence_bit):
            raise NotAchievedException("Fence enabled before being configured")

        self.change_mode('MANUAL')
        self.wait_ready_to_arm()

        self.load_fence("CMAC-fence.txt")

        self.set_parameter("RC7_OPTION", 11) # AC_Fence uses Aux switch functionality
        self.set_parameter("FENCE_ACTION", 4) # Fence action Brake
        self.set_rc_from_map({
            3: 1000,
            7: 2000,
        }) # Turn fence on with aux function

        m = self.assert_receive_message('FENCE_STATUS', timeout=2, verbose=True)

        self.progress("Checking fence is initially OK")
        self.wait_sensor_state(mavutil.mavlink.MAV_SYS_STATUS_GEOFENCE,
                               present=True,
                               enabled=True,
                               healthy=True,
                               verbose=True,
                               timeout=30)

        self.set_parameter("THR_FS_VALUE", 960)
        self.progress("Failing receiver (throttle-to-950)")
        self.set_parameter("SIM_RC_FAIL", 2) # throttle-to-950
        self.wait_mode("CIRCLE")
        self.delay_sim_time(1, reason="fence status to update") # give
        self.do_timesync_roundtrip()

        self.progress("Checking fence is OK after receiver failure (bind-values)")
        fence_bit = mavutil.mavlink.MAV_SYS_STATUS_GEOFENCE
        m = self.assert_receive_message('SYS_STATUS')
        if (not (m.onboard_control_sensors_enabled & fence_bit)):
            raise NotAchievedException("Fence not enabled after RC fail")
        self.do_fence_disable() # Ensure the fence is disabled after test

    def NoShortFailsafe(self):
        '''No short failsafe in auto mode'''
        self.set_parameters({
            "FS_GCS_ENABL": 1, # GCS failsafe : heartbeat
            "FS_SHORT_ACTN": 0, # Short failsafe action: ignore if in auto|guided|loiter, otherwise circle
            "FS_LONG_ACTN": 0, # Long failsafe action: continue
            "RTL_AUTOLAND": 1,
            "MAV_GCS_SYSID": self.mav.source_system,
        })
        self.start_flying_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 30),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 800, 0, 0),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 800, 800, 0),
        ])
        self.wait_current_waypoint(2)
        self.progress("Disconnecting GCS")
        self.set_heartbeat_rate(0)
        self.delay_sim_time(10, reason="short failsafe window to pass")
        self.wait_mode("AUTO", timeout=10)
        self.set_heartbeat_rate(self.speedup)
        self.fly_home_land_and_disarm()

    def GCSFailsafe(self):
        '''Ensure Long-Failsafe works on GCS loss'''
        self.start_subtest("Test Failsafe: RTL")
        self.load_sample_mission()
        self.set_parameters({
            "FS_GCS_ENABL": 1,
            "FS_LONG_ACTN": 1,
            "RTL_AUTOLAND": 1,
            "MAV_GCS_SYSID": self.mav.source_system,
        })
        self.takeoff()
        self.change_mode('LOITER')
        self.progress("Disconnecting GCS")
        self.set_heartbeat_rate(0)
        self.wait_mode("RTL", timeout=10)
        self.set_heartbeat_rate(self.speedup)
        self.end_subtest("Completed RTL Failsafe test")

        self.start_subtest("Test Failsafe: Glide")
        self.set_parameters({
            "FS_LONG_ACTN": 2,
        })
        self.change_mode('AUTO')
        self.progress("Disconnecting GCS")
        self.set_heartbeat_rate(0)
        self.wait_mode(27, timeout=10)  # Glide, need pymavlink support to use text name
        self.set_heartbeat_rate(self.speedup)
        self.end_subtest("Completed Glide Failsafe test")

        self.start_subtest("Test Failsafe: Deploy Parachute")
        self.load_mission("plane-parachute-mission.txt")
        self.set_current_waypoint(1)
        self.setup_simulated_parachute({"FS_LONG_ACTN": 3})
        self.change_mode("AUTO")
        self.progress("Disconnecting GCS")
        self.set_heartbeat_rate(0)
        self.wait_statustext("BANG", timeout=60)
        self.set_heartbeat_rate(self.speedup)
        self.disarm_vehicle(force=True)
        self.reboot_sitl()
        self.end_subtest("Completed Parachute Failsafe test")

    def GlideFailsafeThrottle(self):
        '''Ensure throttle is forced to zero in the glide failsafe and pilot authority returns on recovery'''
        self.set_parameters({
            "FS_SHORT_ACTN": 2,  # short failsafe action: glide
            "FS_LONG_ACTN": 2,   # long failsafe action: glide, so we stay in the glide
            "THR_MIN": 20,       # non-zero so a zeroed throttle is distinct from throttle min
        })
        self.takeoff(50, mode='TAKEOFF')
        # TAKEOFF takes no short failsafe action, CRUISE does and holds altitude on auto throttle
        self.change_mode('CRUISE')
        self.context_collect('STATUSTEXT')
        self.progress("Failing receiver to trigger glide failsafe")
        self.set_parameter("SIM_RC_FAIL", 1)  # no pulses
        self.wait_statustext("RC Short Failsafe: switched to Glide", check_context=True)
        self.wait_mode(27)  # Glide, need pymavlink support to use text name
        self.drain_mav()  # make sure we have the latest throttle output
        # throttle must be forced to zero (SERVO3_MIN), not held at THR_MIN
        self.assert_servo_channel_value(3, self.get_parameter("SERVO3_MIN"))

        self.progress("Waiting for long failsafe, we should stay in the glide")
        self.wait_statustext("RC Long Failsafe On", check_context=True)
        self.assert_mode(27)

        self.progress("Restoring receiver, long failsafe does not restore the mode")
        self.set_parameter("SIM_RC_FAIL", 0)
        self.wait_statustext("RC Long Failsafe Cleared", check_context=True)
        self.assert_mode(27)

        self.progress("Pilot must be able to leave the glide and regain throttle")
        self.change_mode("FBWA")
        self.set_rc(3, 1800)
        self.wait_servo_channel_value(3, 1500, comparator=operator.ge, timeout=5)
        self.set_rc(3, 1500)
        self.fly_home_land_and_disarm()

    def GlideFailsafeThrottleReverse(self):
        '''Ensure reverse thrust goes to zero, not full reverse, in the glide failsafe'''
        # the reverse thrust sim model interprets throttle as an angle
        # output: 1000 = full reverse, 1500 = zero thrust, 2000 = full forward
        self.customise_SITL_commandline([], model="plane-revthrust", wipe=True)
        self.set_parameters({
            "THR_MIN": -100,      # negative THR_MIN enables reverse thrust
            "SERVO3_MIN": 1000,
            "SERVO3_TRIM": 1500,  # zero-thrust point for a reversible ESC
            "SERVO3_MAX": 2000,
            "FS_SHORT_ACTN": 2,   # short failsafe action: glide
            "FS_LONG_ACTN": 2,    # long failsafe action: glide, so we stay in the glide
        })
        # take off in TAKEOFF mode: auto throttle avoids the reverse-thrust
        # stick mapping and never commands reverse during the climb
        self.takeoff(50, mode='TAKEOFF')
        # TAKEOFF takes no short failsafe action, CRUISE does and holds altitude on auto throttle
        self.change_mode('CRUISE')
        self.context_collect('STATUSTEXT')
        self.progress("Failing receiver to trigger glide failsafe")
        self.set_parameter("SIM_RC_FAIL", 1)  # no pulses
        self.wait_statustext("RC Short Failsafe: switched to Glide", check_context=True)
        self.wait_mode(27)  # Glide, need pymavlink support to use text name
        self.drain_mav()  # make sure we have the latest throttle output

        def within_10(got, want):
            return abs(got - want) <= 10

        # zero thrust is SERVO3_TRIM (1500); the FBWA glide drove full reverse (SERVO3_MIN, 1000)
        self.assert_servo_channel_value(3, self.get_parameter("SERVO3_TRIM"), comparator=within_10)
        self.set_parameter("SIM_RC_FAIL", 0)
        self.fly_home_land_and_disarm()

    def GlidePitchTarget(self):
        '''Ensure GLIDE holds STAB_PITCH_DOWN and ignores the flare switch'''
        self.set_parameters({
            "RC9_OPTION": 89,      # landing flare switch
            "LAND_PITCH_DEG": 15,
            "STAB_PITCH_DOWN": 8,
        })
        self.takeoff(100, mode='TAKEOFF')
        self.change_mode('FBWA')
        self.set_rc(3, 1000)  # throttle at zero thrust

        self.progress("Flare switch high holds LAND_PITCH_DEG in FBWA")
        self.set_rc(9, 2000)
        self.wait_pitch(15, accuracy=5, timeout=10)

        self.progress("GLIDE must hold -STAB_PITCH_DOWN with the flare switch still high")
        self.change_mode(27)  # Glide, need pymavlink support to use text name
        self.wait_pitch(-8, accuracy=4, timeout=10, minimum_duration=5)

        self.progress("GLIDE pitch must not go below PTCH_LIM_MIN_DEG")
        self.set_parameter("PTCH_LIM_MIN_DEG", -2)
        self.wait_pitch(-2, accuracy=2, timeout=10, minimum_duration=5)
        self.set_parameter("PTCH_LIM_MIN_DEG", -20)

        self.set_rc(9, 1000)
        self.change_mode('FBWA')
        self.set_rc(3, 1500)
        self.fly_home_land_and_disarm()

    def TestGripperMission(self):
        '''Test Gripper mission items'''
        self.set_parameter("RTL_AUTOLAND", 1)
        self.load_mission("plane-gripper-mission.txt")
        self.set_current_waypoint(1)
        self.change_mode('AUTO')
        self.wait_ready_to_arm()
        self.arm_vehicle()
        self.wait_statustext("Gripper Grabbed", timeout=60)
        self.wait_statustext("Gripper Released", timeout=60)
        # the mission's NAV_LAND carries no position, so it lands wherever
        # the waypoint before it leaves us - 100m from where we started.
        # The gripper is what is under test; land the standard way instead.
        self.fly_home_land_and_disarm()

    def assert_fence_sys_status(self, present, enabled, health, timeout=5):
        self.wait_sensor_state(mavutil.mavlink.MAV_SYS_STATUS_GEOFENCE, present, enabled, health, timeout=timeout)

    def assert_fence_breach_was_seen(self):
        '''assert an unhealthy geofence appeared in the collected SYS_STATUS.

        The breach is transient - the fence goes unhealthy, the vehicle
        changes mode in response, and by the time it has flown back
        inside the fence it is healthy again.  Measured here: 1.37
        seconds of it.  Sampling for the breach after noticing the mode
        change is a race against the recovery, so look for it in
        everything which arrived rather than at whatever happens to be
        true now.
        '''
        fence_bit = mavutil.mavlink.MAV_SYS_STATUS_GEOFENCE
        for m in self.context_collection('SYS_STATUS'):
            if not (m.onboard_control_sensors_present & fence_bit):
                continue
            if not (m.onboard_control_sensors_enabled & fence_bit):
                continue
            if not (m.onboard_control_sensors_health & fence_bit):
                return m
        raise NotAchievedException(
            "No geofence breach seen in %u collected SYS_STATUS" %
            len(self.context_collection('SYS_STATUS')))

    def MODE_SWITCH_RESET(self):
        '''test the MODE_SWITCH_RESET auxiliary function'''
        self.set_parameters({
            "RC9_OPTION": 96,
        })

        self.progress("Using RC to change modes")
        self.set_rc(8, 1500)
        self.wait_mode('FBWA')

        self.progress("Killing RC to engage RC failsafe")
        self.set_parameter('SIM_RC_FAIL', 1)
        self.wait_mode('RTL')

        self.progress("Reinstating RC")
        self.set_parameter('SIM_RC_FAIL', 0)

        self.progress("Ensuring we don't automatically revert mode")
        self.delay_sim_time(2, reason="mode to not automatically revert")
        self.assert_mode_is('RTL')

        self.progress("Ensuring MODE_SWITCH_RESET switch resets to pre-failsafe mode")
        self.set_rc(9, 2000)
        self.wait_mode('FBWA')

    def FenceStatic(self):
        '''Test Basic Fence Functionality'''
        self.progress("Checking for bizarre healthy-when-not-present-or-enabled")
        self.set_parameter("FENCE_TYPE", 4) # Start by only setting polygon fences, otherwise fence will report present
        self.assert_fence_sys_status(False, False, True)
        self.load_fence("CMAC-fence.txt")
        m = self.mav.recv_match(type='FENCE_STATUS', blocking=True, timeout=2)
        if m is not None:
            raise NotAchievedException("Got FENCE_STATUS unexpectedly")
        self.set_parameter("FENCE_ACTION", 0) # report only
        self.assert_fence_sys_status(True, False, True)
        self.set_parameter("FENCE_ACTION", 1) # RTL
        self.assert_fence_sys_status(True, False, True)
        self.do_fence_enable()
        self.assert_fence_sys_status(True, True, True)
        m = self.assert_receive_message('FENCE_STATUS', timeout=2)
        if m.breach_status:
            raise NotAchievedException("Breached fence unexpectedly (%u)" %
                                       (m.breach_status))
        self.do_fence_disable()
        self.assert_fence_sys_status(True, False, True)
        self.set_parameter("FENCE_ACTION", 1)
        self.assert_fence_sys_status(True, False, True)
        self.set_parameter("FENCE_ACTION", 0)
        self.assert_fence_sys_status(True, False, True)
        self.clear_fence()
        if self.get_parameter("FENCE_TOTAL") != 0:
            raise NotAchievedException("Expected zero points remaining")
        self.assert_fence_sys_status(False, False, True)
        self.progress("Trying to enable fence with no points")
        self.do_fence_enable(want_result=mavutil.mavlink.MAV_RESULT_FAILED)

        # test a rather unfortunate behaviour:
        self.progress("Killing a live fence with fence-clear")
        self.load_fence("CMAC-fence.txt")
        self.set_parameter("FENCE_ACTION", 1) # AC_FENCE_ACTION_RTL_AND_LAND == 1. mavutil.mavlink.FENCE_ACTION_RTL == 4
        self.do_fence_enable()
        self.assert_fence_sys_status(True, True, True)
        self.clear_fence()
        self.wait_sensor_state(mavutil.mavlink.MAV_SYS_STATUS_GEOFENCE, False, False, True)
        if self.get_parameter("FENCE_TOTAL") != 0:
            raise NotAchievedException("Expected zero points remaining")
        self.assert_fence_sys_status(False, False, True)
        self.do_fence_disable()

        # ensure that a fence is present if it is tin can, min alt or max alt
        self.progress("Test other fence types (tin-can, min alt, max alt")
        self.set_parameter("FENCE_TYPE", 1) # max alt
        self.assert_fence_sys_status(True, False, True)
        self.set_parameter("FENCE_TYPE", 8) # min alt
        self.assert_fence_sys_status(True, False, True)
        self.set_parameter("FENCE_TYPE", 2) # tin can
        self.assert_fence_sys_status(True, False, True)

        # Test cannot arm if outside of fence and fence is enabled
        self.progress("Test Arming while vehicle below FENCE_ALT_MIN")
        default_fence_alt_min = self.get_parameter("FENCE_ALT_MIN")
        self.set_parameter("FENCE_ALT_MIN", 50)
        self.set_parameter("FENCE_TYPE", 8) # Enables minimum altitude breaches
        self.do_fence_enable()
        self.delay_sim_time(2, reason="breach to propagate") # Allow breach to propagate
        self.assert_fence_enabled()

        self.try_arm(False, "Vehicle breaching Min Alt fence")
        self.do_fence_disable()
        self.set_parameter("FENCE_ALT_MIN", default_fence_alt_min)

        # Test arming outside inclusion zone
        self.progress("Test arming while Vehicle breaching of inclusion zone")
        self.set_parameter("FENCE_TYPE", 4) # Enables polygon fence types
        self.upload_fences_from_locations([(
            mavutil.mavlink.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION, [
                Location.latlon_only(1.000, 1.000),
                Location.latlon_only(1.000, 1.001),
                Location.latlon_only(1.001, 1.001),
                Location.latlon_only(1.001, 1.000)
            ]
        )])
        self.delay_sim_time(10, reason="fence check to run") # let fence check run so it loads-from-eeprom
        self.do_fence_enable()
        self.assert_fence_enabled()
        self.delay_sim_time(2, reason="breach to propagate") # Allow breach to propagate
        self.try_arm(False, "Vehicle breaching Polygon fence")
        self.do_fence_disable()
        self.clear_fence()

        self.progress("Test arming while vehicle inside exclusion zone")
        self.set_parameter("FENCE_TYPE", 4) # Enables polygon fence types
        home_loc = self.get_location()
        locs = [
            Location.latlon_only(home_loc.lat - 0.001, home_loc.lng - 0.001),
            Location.latlon_only(home_loc.lat - 0.001, home_loc.lng + 0.001),
            Location.latlon_only(home_loc.lat + 0.001, home_loc.lng + 0.001),
            Location.latlon_only(home_loc.lat + 0.001, home_loc.lng - 0.001),
        ]
        self.upload_fences_from_locations([
            (mavutil.mavlink.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_EXCLUSION, locs),
        ])
        self.delay_sim_time(10, reason="fence check to run") # let fence check run so it loads-from-eeprom
        self.do_fence_enable()
        self.assert_fence_enabled()
        self.delay_sim_time(2, reason="breach to propagate") # Allow breach to propagate
        self.try_arm(False, "Vehicle breaching Polygon fence")
        self.do_fence_disable()

    def test_fence_breach_circle_at(self, loc, disable_on_breach=False):
        self.load_fence("CMAC-fence.txt")
        want_radius = 100
        # when ArduPlane is fixed, remove this fudge factor
        REALLY_BAD_FUDGE_FACTOR = 1.16
        expected_radius = REALLY_BAD_FUDGE_FACTOR * want_radius
        self.set_parameters({
            "RTL_RADIUS": want_radius,
            "NAVL1_LIM_BANK": 60,
            "FENCE_ACTION": 1, # AC_FENCE_ACTION_RTL_AND_LAND == 1. mavutil.mavlink.FENCE_ACTION_RTL == 4
        })

        self.wait_ready_to_arm()  # need an origin to load fence

        self.do_fence_enable()
        self.assert_fence_sys_status(True, True, True)

        self.takeoff(alt=45, alt_max=300)

        tstart = self.get_sim_time()
        while True:
            if self.get_sim_time() - tstart > 30:
                raise NotAchievedException("Did not breach fence")
            m = self.assert_receive_message('FENCE_STATUS', timeout=2)
            if m.breach_status == 0:
                continue

            # we've breached; check our state;
            if m.breach_type != mavutil.mavlink.FENCE_BREACH_BOUNDARY:
                raise NotAchievedException("Unexpected breach type %u" %
                                           (m.breach_type,))
            if m.breach_count == 0:
                raise NotAchievedException("Unexpected breach count %u" %
                                           (m.breach_count,))
            self.assert_fence_sys_status(True, True, False)
            break

        self.wait_circling_point_with_radius(loc, expected_radius)
        self.do_fence_disable()
        self.disarm_vehicle(force=True)
        self.reboot_sitl()

    def FenceRTL(self):
        '''Test Fence RTL'''
        self.progress("Testing FENCE_ACTION_RTL no rally point")
        # have to disable the fence once we've breached or we breach
        # it as part of the loiter-at-home!
        self.test_fence_breach_circle_at(self.home_position_as_location())

    def FenceRTLRally(self):
        '''Test Fence RTL Rally'''
        self.progress("Testing FENCE_ACTION_RTL with rally point")

        self.wait_ready_to_arm()
        loc = self.offset_location_ne(self.home_position_as_location(), 50, -50)
        loc.set_alt_m(15, AltFrame.ABOVE_HOME)
        self.upload_rally_points_from_locations([loc])
        self.test_fence_breach_circle_at(loc)

    def FenceRetRally(self):
        """ Tests the FENCE_RET_RALLY flag, either returning to fence return point,
            or rally point """
        target_system = 1
        target_component = 1
        self.progress("Testing FENCE_ACTION_RTL with fence rally point")

        self.wait_ready_to_arm()

        # Grab a location for fence return point, and upload it.
        fence_loc = self.home_position_as_location()
        self.location_offset_ne(fence_loc, 50, 50)
        fence_return_mission_items = [
            self.mav.mav.mission_item_int_encode(
                target_system,
                target_component,
                0, # seq
                mavutil.mavlink.MAV_FRAME_GLOBAL_INT,
                mavutil.mavlink.MAV_CMD_NAV_FENCE_RETURN_POINT,
                0, # current
                0, # autocontinue
                0, # p1
                0, # p2
                0, # p3
                0, # p4
                int(fence_loc.lat * 1e7), # latitude
                int(fence_loc.lng * 1e7), # longitude
                0, # altitude
                mavutil.mavlink.MAV_MISSION_TYPE_FENCE
            )
        ]
        self.upload_using_mission_protocol(mavutil.mavlink.MAV_MISSION_TYPE_FENCE,
                                           fence_return_mission_items)
        self.delay_sim_time(1, reason="fence upload to complete")

        # Grab a location for rally point, and upload it.
        rally_loc = self.offset_location_ne(self.home_position_as_location(), -50, 50)
        rally_loc.set_alt_m(15, AltFrame.ABOVE_HOME)
        self.upload_rally_points_from_locations([rally_loc])

        return_radius = 100
        return_alt = 80
        self.set_parameters({
            "RTL_RADIUS": return_radius,
            "FENCE_ACTION": 6, # Set Fence Action to Guided
            "FENCE_TYPE": 8,   # Only use fence floor
            "FENCE_RET_ALT": return_alt,
        })
        self.do_fence_enable()
        self.assert_fence_enabled()

        self.takeoff(alt=15, alt_max=40)
        # Trigger fence breach, fly to rally location
        self.set_parameters({
            "FENCE_RET_RALLY": 1,
            "FENCE_ALT_MIN": 60,
        })
        self.wait_circling_point_with_radius(rally_loc, return_radius)
        self.set_parameter("FENCE_ALT_MIN", 0) # Clear fence breach

        # 10 second fence min retrigger time
        self.delay_sim_time(15, reason="fence retrigger timeout")

        # Fly up before re-triggering fence breach. Fly to fence return point
        self.change_altitude(30, relative=True)
        self.set_parameters({
            "FENCE_RET_RALLY": 0,
            "FENCE_ALT_MIN": 60,
        })
        self.wait_altitude(altitude_min=return_alt-3,
                           altitude_max=return_alt+3,
                           relative=True)
        self.wait_circling_point_with_radius(fence_loc, return_radius)
        self.do_fence_disable() # Disable fence so we can land
        self.fly_home_land_and_disarm() # Pack it up, we're going home.

    def TerrainRally(self):
        """ Tests terrain follow with a rally point """
        self.context_push()
        self.install_terrain_handlers_context()

        def terrain_following_above_80m(mav, m):
            if m.get_type() == 'TERRAIN_REPORT':
                if m.current_height < 50:
                    raise NotAchievedException(
                        "TERRAIN_REPORT.current_height below 50m %fm" % m.current_height)
            if m.get_type() == 'VFR_HUD':
                if m.groundspeed < 2:
                    raise NotAchievedException("hit ground")

        def terrain_wait_path(loc1, loc2, steps):
            '''wait till we have terrain for N steps from loc1 to loc2'''
            tstart = self.get_sim_time_cached()
            self.progress("Waiting for terrain data")
            while True:
                now = self.get_sim_time_cached()
                if now - tstart > 60:
                    raise NotAchievedException("Did not get correct required terrain")
                for i in range(steps+1):
                    lat = loc1.lat + i * (loc2.lat-loc1.lat)/steps
                    lon = loc1.lng + i * (loc2.lng-loc1.lng)/steps
                    self.mav.mav.terrain_check_send(int(lat*1.0e7), int(lon*1.0e7))

                report = self.assert_receive_message('TERRAIN_REPORT', timeout=60)
                self.progress("Terrain pending=%u" % report.pending)
                if report.pending == 0:
                    break
                self.delay_sim_time(1, reason="vehicle to fetch terrain data")
            self.progress("Got required terrain")

        self.wait_ready_to_arm()
        homeloc = self.get_location()

        guided_loc = Location(-35.39723762, 149.07284612, 99.0, AltFrame.ABOVE_TERRAIN)
        # uploaded relative to home; TERRAIN_FOLLOW makes RTL follow
        # terrain on the way, but it arrives at the same AMSL height
        rally_loc_relhome = Location(-35.3654952000, 149.1558698000, 100, AltFrame.ABOVE_HOME)
        rally_loc = rally_loc_relhome.copy()
        rally_loc.set_alt_m(100, AltFrame.ABOVE_TERRAIN)

        terrain_wait_path(homeloc, rally_loc, 10)
        terrain_wait_path(homeloc, guided_loc, 10)

        # set a rally point to the west of home
        self.upload_rally_points_from_locations([rally_loc_relhome])

        self.set_parameter("TKOFF_ALT", 100)
        self.change_mode("TAKEOFF")
        self.wait_ready_to_arm()
        self.arm_vehicle()
        self.set_parameter("TERRAIN_FOLLOW", 1)
        self.wait_altitude(90, 120, timeout=30, relative=True)
        self.progress("Done takeoff")

        self.install_message_hook_context(terrain_following_above_80m)

        self.change_mode("GUIDED")
        self.send_do_reposition(guided_loc)
        self.progress("Flying to guided location")
        self.wait_location(
            guided_loc,
            accuracy=200,
            timeout=600,
            height_accuracy=10,
        )

        self.progress("Reached guided location")
        self.set_parameter("RALLY_LIMIT_KM", 50)
        self.change_mode("RTL")
        self.progress("Flying to rally point")
        self.wait_location(
            rally_loc_relhome,
            accuracy=200,
            timeout=600,
            height_accuracy=10,
            minimum_duration=10,
        )
        self.progress("Reached rally point with TERRAIN_FOLLOW")

        # Fly back to guided location
        self.change_mode("GUIDED")
        self.send_do_reposition(guided_loc)
        self.progress("Flying to back to guided location")

        # Disable terrain following and re-load rally point with relative to terrain altitude
        self.set_parameter("TERRAIN_FOLLOW", 0)

        self.upload_rally_points_from_locations([rally_loc])

        # Once back at guided location re-trigger RTL
        self.wait_location(
            guided_loc,
            accuracy=200,
            timeout=600,
            height_accuracy=10,
        )

        self.change_mode("RTL")
        self.progress("Flying to rally point")
        self.wait_location(
            rally_loc,
            accuracy=200,
            timeout=600,
            height_accuracy=10,
            minimum_duration=10,
        )
        self.progress("Reached rally point with terrain alt frame")

        self.context_pop()
        self.disarm_vehicle(force=True)
        self.reboot_sitl()

    def setup_simulated_parachute(self, extra_parameters=None):
        '''set the vehicle and its simulated parachute up, without firing it

        SIM_Parachute deploys as soon as the PWM on SIM_PARA_PIN reads 1250
        or more, and it begins watching that pin the moment the pin number
        is set.  Setting the pin in the same set_parameters() call as the
        release servo's function therefore races the servo output: until
        AP_Parachute has driven the channel to CHUTE_SERVO_OFF (1100 by
        default, below the trigger) it still holds whatever the last test
        left there, and anything at or above 1250 fires the chute during
        setup.  The "BANG!" then arrives before the test starts waiting for
        it, and the real release later in the test is silent because the
        chute has already gone.

        So configure the vehicle first, wait for the release servo to reach
        its off position, and only then let the simulation watch the pin.
        '''
        parameters = {
            "CHUTE_ENABLED": 1,
            "CHUTE_TYPE": 10,
            "SERVO9_FUNCTION": 27,
        }
        if extra_parameters is not None:
            parameters.update(extra_parameters)
        self.set_parameters(parameters)
        self.wait_servo_channel_value(9, 1250, comparator=operator.lt, timeout=10)
        self.set_parameters({
            "SIM_PARA_PIN": 9,
            "SIM_PARA_ENABLE": 1,
        })

    def Parachute(self):
        '''Test Parachute'''
        self.set_rc(9, 1000)
        self.setup_simulated_parachute()

        self.load_mission("plane-parachute-mission.txt")
        self.set_current_waypoint(1)
        self.change_mode('AUTO')
        self.wait_ready_to_arm()
        self.arm_vehicle()
        self.wait_statustext("BANG", timeout=60)
        self.disarm_vehicle(force=True)
        self.reboot_sitl()

    def ParachuteSinkRate(self):
        '''Test Parachute (SinkRate triggering)'''
        self.set_rc(9, 1000)
        self.setup_simulated_parachute({"CHUTE_CRT_SINK": 9})

        self.progress("Takeoff")
        self.takeoff(alt=300)

        self.progress("Diving")
        self.set_rc(2, 2000)
        self.wait_statustext("BANG", timeout=60)

        self.disarm_vehicle(force=True)
        self.reboot_sitl()

    def run_subtest(self, desc, func):
        self.start_subtest(desc)
        func()

    def fly_ahrs2_test(self):
        '''check secondary estimator is looking OK'''

        ahrs2 = self.assert_receive_message('AHRS2', verbose=1)
        gpi = self.assert_receive_message('GLOBAL_POSITION_INT', verbose=1)
        if self.get_distance_int(gpi, ahrs2) > 10:
            raise NotAchievedException("Secondary location looks bad")

        # secondary altitude should be close to the primary altitude
        # (AHRS2.altitude is MSL in metres, GLOBAL_POSITION_INT.alt is
        # MSL in mm):
        if abs(ahrs2.altitude - gpi.alt * 1.0e-3) > 10:
            raise NotAchievedException(
                "Secondary altitude looks bad (want=%f got=%f)" %
                (gpi.alt * 1.0e-3, ahrs2.altitude))

        # secondary yaw should match the simulated yaw; check_attitudes_match
        # only checks AHRS2 roll and pitch:
        simstate = self.assert_receive_message('SIMSTATE', verbose=1)
        want = math.degrees(simstate.yaw)
        got = math.degrees(ahrs2.yaw)
        if abs(mavextra.angle_diff(want, got)) > 15:
            raise NotAchievedException(
                "Secondary yaw looks bad (want=%f got=%f)" % (want, got))

        self.check_attitudes_match()

    def AHRS2Logging(self):
        '''check the secondary AHRS estimate is logged to the AHR2 message'''
        self.wait_ready_to_arm()
        self.takeoff(alt=100, mode='TAKEOFF')
        self.change_mode('LOITER')
        # loiter long enough to sweep the yaw through a full circle so the
        # secondary yaw and position are meaningfully exercised:
        self.delay_sim_time(60, reason="sweep yaw through a circle")
        self.fly_home_land_and_disarm()
        self.assert_AHR2_log_matches_primary()

    def AHRS2NoSecondaryEstimate(self):
        '''check AHRS2 mavlink reporting when the secondary estimator has no
        valid estimate.  Disabling the EKFs leaves DCM as the active
        estimator and the configured-but-unstarted EKF3 as the secondary;
        that secondary has no valid attitude or location.'''
        self.context_push()
        try:
            self.set_parameters({
                "EK2_ENABLE": 0,
                "EK3_ENABLE": 0,
                "AHRS_EKF_TYPE": 3,
            })
            self.reboot_sitl()
            self.delay_sim_time(5, reason="allow DCM to settle")
            # the secondary estimate is now reported even though it has no
            # valid location; AHRS2 is sent regardless of estimate validity:
            self.assert_receive_message('AHRS2', timeout=5)
        finally:
            self.context_pop()
            self.reboot_sitl()

    def MainFlight(self):
        '''Lots of things in one flight'''
        self.change_mode('MANUAL')

        self.progress("Asserting we do support transfer of fence via mission item protocol")
        self.assert_capability(mavutil.mavlink.MAV_PROTOCOL_CAPABILITY_MISSION_FENCE)

        self.run_subtest("Takeoff", self.takeoff)

        self.run_subtest("Set Attitude Target", self.set_attitude_target)

        self.run_subtest("Fly left circuit", self.fly_left_circuit)

        self.run_subtest("Left roll", lambda: self.axial_left_roll(1))

        self.run_subtest("Inside loop", self.inside_loop)

        self.run_subtest("Stabilize test", self.test_stabilize)

        self.run_subtest("ACRO test", self.test_acro)

        self.run_subtest("FBWB test", self.test_FBWB)

        self.run_subtest("CRUISE test", lambda: self.test_FBWB(mode='CRUISE'))

        self.run_subtest("RTL test", self.fly_RTL)

        self.run_subtest("LOITER test", self.fly_LOITER)

        self.run_subtest("CIRCLE test", self.fly_CIRCLE)

        self.run_subtest("AHRS2 test", self.fly_ahrs2_test)

        self.run_subtest("Mission test",
                         lambda: self.fly_mission("ap1.txt", strict=False))

    def PitotBlockage(self):
        '''Test detection and isolation of a blocked pitot tube'''
        self.set_parameters({
            "ARSPD_OPTIONS": 15,
            "ARSPD_USE": 1,
            "SIM_WIND_SPD": 7,
            "SIM_WIND_DIR": 0,
            "ARSPD_WIND_MAX": 15,
        })
        self.takeoff(alt=50, mode='TAKEOFF')
        # simulate the effect of a blocked pitot tube
        self.set_parameter("ARSPD_RATIO", 0.1)
        self.wait_parameter_value("ARSPD_USE", 0, timeout=15)
        self.progress("Faulty Sensor Disabled")
        self.delay_sim_time(20, reason="sensor fault monitoring period")
        # simulate the effect of blockage partially clearing
        self.set_parameter("ARSPD_RATIO", 1.0)
        self.delay_sim_time(60, reason="partial blockage monitoring period")
        if (self.get_parameter("ARSPD_USE") == 0):
            self.progress("Faulty Sensor Remains Disabled")
        else:
            raise NotAchievedException("Fault Sensor Re-Enabled")
        # simulate the effect of blockage fully clearing
        self.set_parameter("ARSPD_RATIO", 2.0)
        self.wait_parameter_value("ARSPD_USE", 1, timeout=70)
        self.progress("Sensor Re-Enabled")
        self.fly_home_land_and_disarm()

    def AIRSPEED_AUTOCAL(self):
        '''Test AIRSPEED_AUTOCAL'''
        self.progress("Ensure no AIRSPEED_AUTOCAL on ground")
        self.set_parameters({
            "ARSPD_AUTOCAL": 1,
            "ARSPD_PIN": 2,
            "ARSPD_RATIO": 0,
            "ARSPD2_RATIO": 4,
            "ARSPD2_TYPE": 3,  # MS5525
            "ARSPD2_BUS": 1,
            "ARSPD2_AUTOCAL": 1,
            "SIM_ARSPD2_OFS": 1900,  # default is 2013

            "RTL_AUTOLAND": 1,
        })
        self.context_collect('STATUSTEXT')
        self.reboot_sitl()

        self.assert_not_receive_message('AIRSPEED_AUTOCAL', timeout=5)

        # these are boot-time calibration messages:
        self.wait_statustext('Airspeed 1 calibrated', check_context=True, timeout=30)
        self.wait_statustext('Airspeed 2 calibrated', check_context=True)

        mission_filepath = "flaps.txt"
        self.load_mission(mission_filepath)
        self.wait_ready_to_arm()
        self.arm_vehicle()
        self.change_mode("AUTO")
        self.progress("Ensure AIRSPEED_AUTOCAL in air")
        self.assert_receive_message('AIRSPEED_AUTOCAL')
        self.wait_statustext("Airspeed 0 ratio reset", check_context=True, timeout=70)
        self.wait_statustext("Airspeed 1 ratio reset", check_context=True, timeout=70)
        self.fly_home_land_and_disarm()

    def deadreckoning_main(self, disable_airspeed_sensor=False):
        self.context_push()
        self.set_parameter("EK3_OPTIONS", 1)
        self.set_parameter("AHRS_OPTIONS", 3)
        self.set_parameter("LOG_REPLAY", 1)
        self.reboot_sitl()
        self.wait_ready_to_arm()

        if disable_airspeed_sensor:
            max_allowed_divergence = 300
        else:
            max_allowed_divergence = 150
        # sample the published position as fast as the link allows; a
        # position glitch can last a single AHRS cycle, which the default
        # 10Hz GLOBAL_POSITION_INT rate usually steps over.  0.8*loop rate
        # is the fastest a message may be streamed:
        fast_rate_hz = int(0.8 * self.get_parameter("SCHED_LOOP_RATE"))
        self.set_message_rate_hz('GLOBAL_POSITION_INT', fast_rate_hz)
        self.set_message_rate_hz('SIMSTATE', fast_rate_hz)
        self.install_message_hook_context(vehicle_test_suite.TestSuite.ValidateGlobalPositionIntAgainstSimState(self, max_allowed_divergence=max_allowed_divergence))  # noqa

        try:
            # wind is from the West:
            self.set_parameter("SIM_WIND_DIR", 270)
            # light winds:
            self.set_parameter("SIM_WIND_SPD", 10)
            if disable_airspeed_sensor:
                self.set_parameter("ARSPD_USE", 0)

            target_alt = 100
            loc = self.offset_location_ne(self.home_position_as_location(), 500, 500)
            loc.set_alt_m(target_alt, AltFrame.ABOVE_HOME)
            self.takeoff(50)
            self.run_cmd_int(
                mavutil.mavlink.MAV_CMD_DO_REPOSITION,
                p1=0,
                p2=mavutil.mavlink.MAV_DO_REPOSITION_FLAGS_CHANGE_MODE,
                p5=int(loc.lat * 1e7),
                p6=int(loc.lng * 1e7),
                p7=target_alt,    # alt
                frame=mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
            )
            self.wait_location(loc, accuracy=100, height_accuracy=10)
            self.progress("Orbit with GPS and learn wind")
            # allow longer to learn wind if there is no airspeed sensor
            if disable_airspeed_sensor:
                self.delay_sim_time(180, reason="wind learning without airspeed sensor")
            else:
                self.delay_sim_time(20, reason="wind learning in orbit")
            self.set_parameter("SIM_GPS1_ENABLE", 0)
            self.progress("Continue orbit without GPS")
            self.delay_sim_time(20, reason="dead reckoning data collection")
            self.change_mode("RTL")
            self.wait_distance_to_home(100, 200, timeout=200)
            # go into LOITER to create additional time for a GPS re-enable test
            self.change_mode("LOITER")
            self.set_parameter("SIM_GPS1_ENABLE", 1)
            t_enabled = self.get_sim_time()
            # The EKF should wait for GPS checks to pass when we are still able to navigate using dead reckoning
            # to prevent bad GPS being used when coming back after loss of lock due to interence.
            self.wait_ekf_flags(mavutil.mavlink.ESTIMATOR_POS_HORIZ_ABS, 0, timeout=15)
            if self.get_sim_time() < (t_enabled+9):
                raise NotAchievedException("GPS use re-started too quickly")
            # wait for EKF and vehicle position to stabilise, then test response to jamming
            self.delay_sim_time(20, reason="EKF and position to stabilise")

            self.set_parameter("AHRS_OPTIONS", 1)
            self.set_parameter("SIM_GPS1_JAM", 1)
            self.delay_sim_time(13, reason="GPS jamming simulation")
            self.set_parameter("SIM_GPS1_JAM", 0)
            t_enabled = self.get_sim_time()
            # The EKF should wait for GPS checks to pass when we are still able to navigate using dead reckoning
            # to prevent bad GPS being used when coming back after loss of lock due to interence.
            # The EKF_STATUS_REPORT does not tell us when the good to align check passes, so the minimum time
            # value of 3.0 seconds is an arbitrary value set on inspection of dataflash logs from this test
            # The jammer reports a speed accuracy of up to 50 m/s. The EKF holds the largest it has seen,
            # decaying with a 5 s time constant, and its GPS checks pass once that is under 1.5 m/s
            # (EK3_CHECK_SCALE 150 on Plane) and then stay passed for 10 s: at most 27.5 s
            self.wait_ekf_flags(mavutil.mavlink.ESTIMATOR_POS_HORIZ_ABS, 0, timeout=40)
            time_since_jamming_stopped = self.get_sim_time() - t_enabled
            if time_since_jamming_stopped < 3:
                raise NotAchievedException("GPS use re-started %f sec after jamming stopped" % time_since_jamming_stopped)
            self.set_rc(3, 1000)
            self.fly_home_land_and_disarm()
        finally:
            pass

        self.context_pop()
        self.reboot_sitl()

    def Deadreckoning(self):
        '''Test deadreckoning support'''
        self.deadreckoning_main()

    def DeadreckoningNoAirSpeed(self):
        '''Test deadreckoning support with no airspeed sensor'''
        self.deadreckoning_main(disable_airspeed_sensor=True)

    def ClimbBeforeTurn(self):
        '''Test climb-before-turn'''
        self.wait_ready_to_arm()
        self.set_parameters({
            "FLIGHT_OPTIONS": 0,
            "RTL_ALTITUDE": 80,
            "RTL_AUTOLAND": 1,
        })
        takeoff_alt = 10
        self.takeoff(alt=takeoff_alt)
        self.change_mode("CRUISE")
        self.wait_distance_to_home(500, 1000, timeout=60)
        self.change_mode("RTL")
        expected_alt = self.get_parameter("RTL_ALTITUDE")

        home = self.home_position_as_location()
        distance = self.get_distance(home, self.get_location())

        self.wait_altitude(expected_alt - 10, expected_alt + 10, relative=True, timeout=80)

        new_distance = self.get_distance(home, self.get_location())
        # We should be closer to home.
        if new_distance > distance:
            raise NotAchievedException(
                "Expected to be closer to  home (was %fm, now %fm)."
                % (distance, new_distance)
            )

        self.fly_home_land_and_disarm()
        self.set_current_waypoint(0, check_afterwards=False)

        self.change_mode("MANUAL")
        self.set_rc(3, 1000)

        self.wait_ready_to_arm()
        self.set_parameters({
            "FLIGHT_OPTIONS": 16,
            "RTL_ALTITUDE": 100,
        })
        self.takeoff(alt=takeoff_alt)
        self.change_mode("CRUISE")
        self.wait_distance_to_home(500, 1000, timeout=60)
        self.change_mode("RTL")

        home = self.home_position_as_location()
        distance = self.get_distance(home, self.get_location())

        self.wait_altitude(expected_alt - 10, expected_alt + 10, relative=True, timeout=80)

        new_distance = self.get_distance(home, self.get_location())
        # We should be farther from to home.
        if new_distance < distance:
            raise NotAchievedException(
                "Expected to be farther from home (was %fm, now %fm)."
                % (distance, new_distance)
            )

        self.fly_home_land_and_disarm(timeout=240)

    def AltOffsetReset(self):
        '''Test automatic ALT_OFFSET reset'''
        reset_alt_offset_option = 1 << 17
        self.change_mode("MANUAL")
        self.set_parameters({
            "FLIGHT_OPTIONS": 0,
            "ALT_OFFSET": 100,
            "SOAR_ENABLE": 0,
        })

        self.change_mode("LOITER")
        self.wait_parameter_value("ALT_OFFSET", 100)

        self.context_collect("STATUSTEXT")
        self.set_parameter("FLIGHT_OPTIONS", reset_alt_offset_option)
        self.run_cmd_do_set_mode(
            "THERMAL",
            want_result=mavutil.mavlink.MAV_RESULT_FAILED,
        )
        self.assert_mode("LOITER")
        self.wait_text("Reset ALT_OFFSET", check_context=True)
        self.wait_parameter_value("ALT_OFFSET", 0)

        self.context_clear_collection("STATUSTEXT")
        self.set_parameter("ALT_OFFSET", 100)
        self.change_mode("MANUAL")
        self.wait_text("Reset ALT_OFFSET", check_context=True)
        self.wait_parameter_value("ALT_OFFSET", 0)

        self.upload_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 100, 0, 50),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 200, 0, 50),
        ])
        self.change_mode("AUTO")
        self.wait_current_waypoint(1)

        self.context_clear_collection("STATUSTEXT")
        self.set_parameter("ALT_OFFSET", 100)
        self.set_current_waypoint(2)
        self.wait_text("Reset ALT_OFFSET", check_context=True)
        self.wait_parameter_value("ALT_OFFSET", 0)

        # ALT_OFFSET always resets at boot, independently of FLIGHT_OPTIONS.
        self.set_parameters({
            "FLIGHT_OPTIONS": 0,
            "ALT_OFFSET": 100,
        })
        self.context_clear_collection("STATUSTEXT")
        self.reboot_sitl()
        self.wait_parameter_value("ALT_OFFSET", 0)

        # The reset is not saved, so the stored value is reset again next boot.
        self.context_clear_collection("STATUSTEXT")
        self.reboot_sitl()
        self.wait_parameter_value("ALT_OFFSET", 0)

    def RTL_CLIMB_MIN(self):
        '''Test RTL_CLIMB_MIN'''
        self.wait_ready_to_arm()
        rtl_climb_min = 100
        self.set_parameter("RTL_CLIMB_MIN", rtl_climb_min)
        takeoff_alt = 50
        self.takeoff(alt=takeoff_alt)
        self.change_mode('CRUISE')
        self.wait_distance_to_home(1000, 1500, timeout=60)
        post_cruise_alt = self.get_altitude(relative=True)
        self.change_mode('RTL')
        expected_alt = self.get_parameter("RTL_ALTITUDE")
        if expected_alt == -1:
            expected_alt = self.get_altitude(relative=True)

        # ensure we're about half-way-down at the half-way-home stage:
        self.wait_distance_to_nav_target(
            0,
            500,
            timeout=240,
        )
        alt = self.get_altitude(relative=True)
        expected_halfway_alt = expected_alt + (post_cruise_alt + rtl_climb_min - expected_alt)/2.0
        if abs(alt - expected_halfway_alt) > 30:
            raise NotAchievedException("Not half-way-down and half-way-home (want=%f got=%f" %
                                       (expected_halfway_alt, alt))
        self.progress("Half-way-down at half-way-home (want=%f vs got=%f)" %
                      (expected_halfway_alt, alt))

        rtl_radius = self.get_parameter("RTL_RADIUS")
        if rtl_radius == 0:
            rtl_radius = self.get_parameter("WP_LOITER_RAD")
        self.wait_distance_to_nav_target(
            0,
            rtl_radius,
            timeout=120,
        )
        alt = self.get_altitude(relative=True)
        if abs(alt - expected_alt) > 10:
            raise NotAchievedException(
                "Expected to have %fm altitude at end of RTL (got %f)" %
                (expected_alt, alt))
        self.fly_home_land_and_disarm()

    def sample_enable_parameter(self):
        return "Q_ENABLE"

    def RangeFinder(self):
        '''Test RangeFinder Basic Functionality'''
        self.progress("Making sure we don't ordinarily get RANGEFINDER")
        self.assert_not_receive_message('RANGEFINDER')
        self.assert_not_receive_message('DISTANCE_SENSOR')

        self.set_analog_rangefinder_parameters()

        self.reboot_sitl()

        self.context_set_message_rate_hz('RANGEFINDER', self.sitl_streamrate())

        '''ensure rangefinder gives height-above-ground'''
        self.load_mission("plane-gripper-mission.txt") # borrow this
        self.set_parameter("RTL_AUTOLAND", 1)
        self.set_current_waypoint(1)
        self.change_mode('AUTO')
        self.wait_ready_to_arm()
        self.arm_vehicle()
        self.wait_waypoint(5, 5, max_dist_to_final_wp_m=100)
        rf = self.assert_receive_message('RANGEFINDER')
        ds = self.assert_receive_message('DISTANCE_SENSOR')
        gpi = self.assert_receive_message('GLOBAL_POSITION_INT')
        if abs(rf.distance - gpi.relative_alt/1000.0) > 3:
            raise NotAchievedException(
                "rangefinder alt (%s) disagrees with global-position-int.relative_alt (%s)" %
                (rf.distance, gpi.relative_alt/1000.0))
        if abs(ds.current_distance*0.01 - gpi.relative_alt/1000.0) > 3:
            raise NotAchievedException(
                "distance_sensor alt (%s) disagrees with global-position-int.relative_alt (%s)" %
                (ds.current_distance*0.01, gpi.relative_alt/1000.0))
        self.wait_statustext("Auto disarmed", timeout=60)

        self.progress("Ensure RFND messages in log")
        if not self.current_onboard_log_contains_message("RFND"):
            raise NotAchievedException("No RFND messages in log")

    def TerrainEstimatorWithoutFlowSensor(self):
        '''Check EKF3's terrain estimator fuses no flow when no flow sensor is fitted'''
        # with EK3_FLOW_USE at terrain, Plane's default, the estimator also runs on range finder
        # samples alone, and must not treat the missing flow sample as a measured zero
        self.set_parameter("EK3_FLOW_USE", 2)
        self.set_analog_rangefinder_parameters()
        self.reboot_sitl()

        # the RangeFinder test's mission, flown at 10 m within the range finder's range
        self.load_mission_from_filepath(
            os.path.join(testdir, "ArduPlane_Tests", "RangeFinder", "plane-gripper-mission.txt"))
        self.set_parameter("RTL_AUTOLAND", 1)
        self.set_current_waypoint(1)
        self.change_mode('AUTO')
        self.wait_ready_to_arm()
        self.arm_vehicle()
        self.wait_statustext("Auto disarmed", timeout=120)

        # AFI is the terrain estimator's flow innovation, set whenever it tests a flow sample.
        # RI, its range innovation, is set only when it runs on a range finder sample, so
        # rows with it show the estimator was running and found no flow to test
        dfreader = self.dfreader_for_current_onboard_log()
        ranged = 0
        while True:
            m = dfreader.recv_match(type='XKF5')
            if m is None:
                break
            if m.AFI != 0:
                raise NotAchievedException(
                    "terrain estimator tested flow with no flow sensor (XKF5.AFI=%d at %u us)" % (m.AFI, m.TimeUS))
            if m.RI != 0:
                ranged += 1
        if ranged == 0:
            raise NotAchievedException("terrain estimator never ran on a range finder sample (XKF5.RI)")
        self.progress("%u XKF5 rows with a range innovation, no flow tested" % ranged)

    def TemperatureSensorRangefinder(self):
        '''Test that AP_TemperatureSensor can push temperature into a rangefinder'''
        self.progress("Configure rangefinder and temperature sensor")
        self.set_parameters({
            'RNGFND1_TYPE': 100,  # SIM backend
            'TEMP1_TYPE': 8,      # SHT3X (simulated in SITL)
            'TEMP1_ADDR': 0x44,   # SHT3X I2C address
            'TEMP1_BUS': 1,       # SITL registers SHT3X on I2C bus 1
            'TEMP1_SRC': 9,       # Rangefinder
            'TEMP1_SRC_ID': 1,    # rangefinder instance 0 (source_id-1)
            'TEMP_LOG': 1,        # enable temperature sensor logging
        })
        self.reboot_sitl()

        self.context_push()
        self.set_parameter('LOG_DISARMED', 1)
        self.delay_sim_time(15, reason="waiting for temperature data to flow")
        self.context_pop()

        self.progress("Checking RFND log for valid temperature")
        dfreader = self.dfreader_for_current_onboard_log()
        found_valid_temp = False
        while True:
            m = dfreader.recv_match(type='RFND')
            if m is None:
                break
            if not math.isnan(m.Temp):
                self.progress("RFND instance %d temperature: %.1f degC" % (m.Instance, m.Temp))
                found_valid_temp = True
                break

        if not found_valid_temp:
            raise NotAchievedException("No valid temperature in RFND log messages")

    def rc_defaults(self):
        ret = super(AutoTestPlane, self).rc_defaults()
        ret[3] = 1000
        ret[8] = 1800
        return ret

    def initial_mode_switch_mode(self):
        return "MANUAL"

    def default_mode(self):
        return "MANUAL"

    def PIDTuning(self):
        '''Test PID Tuning'''
        self.change_mode("FBWA") # we don't update PIDs in MANUAL
        super(AutoTestPlane, self).PIDTuning()

    def AuxModeSwitch(self):
        '''Set modes via auxswitches'''
        self.set_parameter("FLTMODE1", 1)  # circle
        self.set_rc(8, 950)
        self.wait_mode("CIRCLE")
        self.set_rc_from_map({9: 1000, 10: 1000})
        self.set_parameters({
            "RC9_OPTION": 4, # RTL
            "RC10_OPTION": 55, # guided
        })
        self.set_rc(9, 1900)
        self.wait_mode("RTL")
        self.set_rc(10, 1900)
        self.wait_mode("GUIDED")

        self.progress("resetting both switches - should go back to CIRCLE")
        self.set_rc_from_map({9: 1000, 10: 1000})
        self.wait_mode("CIRCLE")

        self.set_rc(9, 1900)
        self.wait_mode("RTL")
        self.set_rc(10, 1900)
        self.wait_mode("GUIDED")

        self.progress("Resetting switch should repoll mode switch")
        self.set_rc(10, 1000) # this re-polls the mode switch
        self.wait_mode("CIRCLE")
        self.set_rc(9, 1000)

    def wait_for_collision_threat_to_clear(self):
        '''wait to get a "clear" collision message", then slurp remaining
        messages'''
        last_collision = self.get_sim_time()
        while True:
            now = self.get_sim_time()
            if now - last_collision > 5:
                return
            self.progress("Waiting for collision message")
            m = self.mav.recv_match(type='COLLISION', blocking=True, timeout=1)
            self.progress("Got (%s)" % str(m))
            if m is None:
                continue
            last_collision = now

    def SimADSB(self):
        '''Tests to ensure simulated ADSB sensor continues to function'''
        self.set_parameters({
            "SIM_ADSB_COUNT": 1,
            "ADSB_TYPE": 1,
        })
        self.reboot_sitl()
        self.assert_receive_message('ADSB_VEHICLE', timeout=30)

    def ADSBResumeActionResumeLoiter(self):
        '''ensure we resume auto mission or enter loiter'''
        self.set_parameters({
            "ADSB_TYPE": 1,
            "AVD_ENABLE": 1,
            "AVD_F_ACTION": mavutil.mavlink.MAV_COLLISION_ACTION_MOVE_HORIZONTALLY,
            "AVD_F_RCVRY": 3,  # resume auto or loiter
        })
        self.reboot_sitl()
        self.takeoff(50)
        # fly North, create thread to east, wait for flying east
        self.start_subtest("Testing loiter resume")
        self.reach_heading_manual(0)
        here = self.get_location()
        self.test_adsb_send_threatening_adsb_message(here, offset_ne=(0, 30))
        self.wait_mode('AVOID_ADSB')
        # recovery has the vehicle circling a point... but we don't
        # know which point.  So wait 'til it looks like it is
        # circling, then grab the point, then check we're circling
        # it...
        self.wait_heading(290)
        self.wait_heading(300)
        dest = self.position_target_loc()
        REALLY_BAD_FUDGE_FACTOR = 1.25  # FIXME
        expected_radius = REALLY_BAD_FUDGE_FACTOR * self.get_parameter('WP_LOITER_RAD')
        self.wait_circling_point_with_radius(dest, expected_radius)

        self.start_subtest("Testing mission resume")
        self.reach_heading_manual(270)
        self.load_generic_mission("CMAC-circuit.txt", strict=False)
        self.change_mode('AUTO')
        self.wait_current_waypoint(2)
        self.test_adsb_send_threatening_adsb_message(here, offset_ne=(0, 30))
        self.wait_mode('AVOID_ADSB')
        self.wait_mode('AUTO')

        self.fly_home_land_and_disarm()

    def ADSBFailActionRTL(self):
        '''test ADSB avoidance action of RTL'''
        # message ADSB_VEHICLE 37 -353632614 1491652305 0 584070 0 0 0 "bob" 3 1 255 17
        self.set_parameter("RC12_OPTION", 38) # avoid-adsb
        self.set_rc(12, 2000)
        self.set_parameters({
            "ADSB_TYPE": 1,
            "AVD_ENABLE": 1,
            "AVD_F_ACTION": mavutil.mavlink.MAV_COLLISION_ACTION_RTL,
        })
        self.reboot_sitl()
        self.wait_ready_to_arm()
        here = self.get_location()
        self.change_mode("FBWA")
        self.delay_sim_time(2, reason="mode change to settle") # TODO: work out why this is required...
        self.test_adsb_send_threatening_adsb_message(here)
        self.progress("Waiting for collision message")
        m = self.assert_receive_message('COLLISION', timeout=4)
        if m.threat_level != 2:
            raise NotAchievedException("Expected some threat at least")
        if m.action != mavutil.mavlink.MAV_COLLISION_ACTION_RTL:
            raise NotAchievedException("Incorrect action; want=%u got=%u" %
                                       (mavutil.mavlink.MAV_COLLISION_ACTION_RTL, m.action))
        self.wait_mode("RTL")

        self.progress("Sending far-away ABSD_VEHICLE message")
        self.mav.mav.adsb_vehicle_send(
            37, # ICAO address
            int(here.lat+1 * 1e7),
            int(here.lng * 1e7),
            mavutil.mavlink.ADSB_ALTITUDE_TYPE_PRESSURE_QNH,
            int(here.get_alt_m(AltFrame.ABSOLUTE)*1000 + 10000), # 10m up
            0, # heading in cdeg
            0, # horizontal velocity cm/s
            0, # vertical velocity cm/s
            "bob".encode("ascii"), # callsign
            mavutil.mavlink.ADSB_EMITTER_TYPE_LIGHT,
            1, # time since last communication
            65535, # flags
            17 # squawk
        )
        self.wait_for_collision_threat_to_clear()
        self.change_mode("FBWA")

        self.progress("Disabling ADSB-avoidance with RC channel")
        self.set_rc(12, 1000)
        self.delay_sim_time(1, reason="RC switch to be polled") # let the switch get polled
        self.test_adsb_send_threatening_adsb_message(here)
        m = self.assert_not_receive_message('COLLISION', timeout=4)

        # AP_Avoidance::disable() writes AVD_ENABLE's live value.  Not
        # saving it is correct - a switch position must not change what
        # is stored - but writing the parameter at all is a firmware bug:
        # the switch should drive a separate runtime flag, as
        # AC_Avoid::proximity_avoidance_enable() does.  Until that is
        # fixed, leaving the switch down means the live value reads 0
        # while storage holds the 1 we set above, so the context restore
        # asks for 0, sees 0, writes nothing, and the next boot in this
        # session comes up with avoidance enabled.  Put the switch back.
        self.set_rc(12, 2000)
        self.delay_sim_time(1, reason="RC switch to be polled")

    def GuidedRequest(self, target_system=1, target_component=1):
        '''Test handling of MISSION_ITEM in guided mode'''
        self.progress("Takeoff")
        self.takeoff(alt=50)
        self.set_rc(3, 1500)
        self.start_subtest("Ensure command bounced outside guided mode")
        desired_relative_alt = 33
        home = self.home_position_as_location()
        loc = self.offset_location_ne(home, 300, 300)
        loc.set_alt_m(desired_relative_alt, AltFrame.ABOVE_HOME)
        self.mav.mav.mission_item_int_send(
            target_system,
            target_component,
            0, # seq
            mavutil.mavlink.MAV_FRAME_GLOBAL,
            mavutil.mavlink.MAV_CMD_NAV_WAYPOINT,
            2, # current - guided-mode request
            0, # autocontinue
            0, # p1
            0, # p2
            0, # p3
            0, # p4
            int(loc.lat * 1e7), # latitude
            int(loc.lng * 1e7), # longitude
            home.get_alt_m(AltFrame.ABSOLUTE) + desired_relative_alt, # altitude
            mavutil.mavlink.MAV_MISSION_TYPE_MISSION)
        m = self.assert_receive_message('MISSION_ACK', timeout=5)
        if m.type != mavutil.mavlink.MAV_MISSION_ERROR:
            raise NotAchievedException("Did not get appropriate error")

        self.start_subtest("Enter guided and flying somewhere constant")
        self.change_mode("GUIDED")
        self.mav.mav.mission_item_int_send(
            target_system,
            target_component,
            0, # seq
            mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
            mavutil.mavlink.MAV_CMD_NAV_WAYPOINT,
            2, # current - guided-mode request
            0, # autocontinue
            0, # p1
            0, # p2
            0, # p3
            0, # p4
            int(loc.lat * 1e7), # latitude
            int(loc.lng * 1e7), # longitude
            desired_relative_alt, # altitude
            mavutil.mavlink.MAV_MISSION_TYPE_MISSION)
        m = self.assert_receive_message('MISSION_ACK', timeout=5)
        if m.type != mavutil.mavlink.MAV_MISSION_ACCEPTED:
            raise NotAchievedException("Did not get accepted response")
        self.wait_location(loc, accuracy=100, height_accuracy=None) # based on loiter radius
        self.wait_altitude(altitude_min=desired_relative_alt-3,
                           altitude_max=desired_relative_alt+3,
                           relative=True,
                           timeout=30)

        self.start_subtest("changing alt with mission item in guided mode")

        # test changing alt only - NOTE - this is still a
        # NAV_WAYPOINT, not a changel-alt request!
        desired_relative_alt = desired_relative_alt + 50
        self.mav.mav.mission_item_int_send(
            target_system,
            target_component,
            0, # seq
            mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
            mavutil.mavlink.MAV_CMD_NAV_WAYPOINT,
            3, # current - change-alt request
            0, # autocontinue
            0, # p1
            0, # p2
            0, # p3
            0, # p4
            0, # latitude
            0,
            desired_relative_alt, # altitude
            mavutil.mavlink.MAV_MISSION_TYPE_MISSION)

        self.wait_altitude(altitude_min=desired_relative_alt-3,
                           altitude_max=desired_relative_alt+3,
                           relative=True,
                           timeout=30)

        self.fly_home_land_and_disarm()

    def LOITER(self):
        '''Test Loiter mode'''
        # first test old loiter behaviour
        self.set_parameter("FLIGHT_OPTIONS", 0)
        self.takeoff(alt=200)
        self.set_rc(3, 1500)
        self.change_mode("LOITER")
        self.progress("Doing a bit of loitering to start with")
        tstart = self.get_sim_time()
        while True:
            now = self.get_sim_time_cached()
            if now - tstart > 60:
                break
            m = self.assert_receive_message('VFR_HUD')
            new_throttle = m.throttle
            alt = m.alt
            m = self.assert_receive_message('ATTITUDE', timeout=5)
            pitch = math.degrees(m.pitch)
            self.progress("Pitch:%f throttle:%u alt:%f" % (pitch, new_throttle, alt))
        m = self.assert_receive_message('VFR_HUD', timeout=5)
        initial_throttle = m.throttle
        initial_alt = m.alt
        self.progress("Initial throttle: %u" % initial_throttle)
        # pitch down, ensure throttle decreases:
        rc2_max = self.get_parameter("RC2_MAX")
        self.set_rc(2, int(rc2_max))
        tstart = self.get_sim_time()
        while True:
            now = self.get_sim_time_cached()
            '''stick-mixing is pushing the aircraft down.  It doesn't want to go
            down (the target loiter altitude hasn't changed), so it
            tries to add energy by increasing the throttle.
            '''
            if now - tstart > 60:
                raise NotAchievedException("Did not see increase in throttle")
            m = self.assert_receive_message('VFR_HUD', timeout=5)
            new_throttle = m.throttle
            alt = m.alt
            m = self.assert_receive_message('ATTITUDE', timeout=5)
            pitch = math.degrees(m.pitch)
            self.progress("Pitch:%f throttle:%u alt:%f" % (pitch, new_throttle, alt))
            if new_throttle - initial_throttle > 20:
                self.progress("Throttle delta achieved")
                break
        self.progress("Centering elevator and ensuring we get back to loiter altitude")
        self.set_rc(2, 1500)
        self.wait_altitude(initial_alt-1, initial_alt+1)
        # Test new loiter behaviour
        self.set_parameter("FLIGHT_OPTIONS", 1 << 12)
        # should descend at max stick
        self.set_rc(2, int(rc2_max))
        self.wait_altitude(initial_alt - 110, initial_alt - 90, timeout=90)
        # should not climb back at mid stick
        self.set_rc(2, 1500)
        self.delay_sim_time(60, reason="altitude hold verification")
        self.wait_altitude(initial_alt - 110, initial_alt - 90)
        # should climb at min stick
        self.set_rc(2, 1100)
        self.wait_altitude(initial_alt - 10, initial_alt + 10, timeout=90)
        # return stick to center and fly home
        self.set_rc(2, 1500)
        self.fly_home_land_and_disarm()

    def loiter_inside_circle(self):
        ''' Test a edge case when loiter is started inside the circle '''

        # Large radius triggers this issue
        self.set_parameter("WP_LOITER_RAD", 300)

        # Take off into straight and level FBWB flight
        self.takeoff_in_TAKEOFF(timeout=60)
        self.set_rc(3, 1500)

        # Change to FBWB at a consistent heading
        self.wait_heading(180, timeout=60)
        self.change_mode("FBWB")

        # A small amount of roll in the direction of the loiter makes the problem much worse
        # Stick mixing must be enabled so this roll is carried over into loiter
        self.set_rc(1, 1600)

        self.delay_sim_time(10, "wait a short time for vehicle to settle")

        # Push context so we can remove the message hook
        self.context_push()

        # Try and detect steps in roll output
        class DetectRollSteps(vehicle_test_suite.TestSuite.MessageHook):
            '''Checks for steps in roll demand'''

            def __init__(self, suite):
                super(DetectRollSteps, self).__init__(suite)
                self.nav_roll = None
                self.max_step = 0
                self.min_step = 0

            def hook_removed(self):
                if self.nav_roll is None:
                    raise NotAchievedException("Did not get NAV_CONTROLLER_OUTPUT")

            def process(self, mav, m):
                if m.get_type() != 'NAV_CONTROLLER_OUTPUT':
                    return

                new_nav_roll = m.nav_roll
                if self.nav_roll is None:
                    self.nav_roll = new_nav_roll
                    return

                roll_diff = new_nav_roll - self.nav_roll
                self.nav_roll = new_nav_roll

                self.max_step = max(self.max_step, roll_diff)
                self.min_step = min(self.min_step, roll_diff)

                if self.max_step > 60 and self.min_step < -60:
                    raise Exception("Large Roll step (%0.2f, %0.2f)" % (self.max_step, self.min_step))

        # Install a hook to check for the steppy roll output
        self.install_message_hook_context(DetectRollSteps(self))

        # Fly one loiter circle
        self.fly_LOITER(num_circles=1, timeout=120)

        # Pop context to remove message hook
        self.context_pop()

        # Done
        self.fly_home_land_and_disarm()

    def CPUFailsafe(self):
        '''In lockup Plane should copy RC inputs to RC outputs'''
        self.plane_CPUFailsafe()

    def LargeMissions(self):
        '''Test Manipulation of Large missions'''
        self.load_mission("Kingaroy-vlarge.txt", strict=False)
        self.load_mission("Kingaroy-vlarge2.txt", strict=False)

    def Soaring(self):
        '''Test Soaring feature'''

        model = "plane-soaring"

        self.customise_SITL_commandline(
            [],
            model=model,
            wipe=True)

        self.load_mission('CMAC-soar.txt', strict=False)

        # Enable thermalling RC
        rc_chan = 0
        for i in range(8):
            rcx_option = self.get_parameter('RC{0}_OPTION'.format(i+1))
            if rcx_option == 88:
                rc_chan = i+1
                break

        if rc_chan == 0:
            raise NotAchievedException("Did not find soaring enable channel option.")

        self.set_rc_from_map({
            rc_chan: 1900,
        })

        self.set_parameters({
            "SOAR_VSPEED": 0.55,
            "SOAR_MIN_THML_S": 25,
        })

        self.set_current_waypoint(1)
        self.change_mode('AUTO')
        self.wait_ready_to_arm()
        self.arm_vehicle()

        # Wait to detect thermal
        self.progress("Waiting for thermal")
        self.wait_mode('THERMAL', timeout=600)

        # Wait to climb to SOAR_ALT_MAX
        self.progress("Waiting for climb to max altitude")
        alt_max = self.get_parameter('SOAR_ALT_MAX')
        self.wait_altitude(alt_max-10, alt_max, timeout=600, relative=True)

        # Wait for AUTO
        self.progress("Waiting for AUTO mode")
        self.wait_mode('AUTO')

        # Disable thermals
        self.set_parameter("SIM_THML_SCENARI", 0)

        # Wait to descend to SOAR_ALT_MIN
        self.progress("Waiting for glide to min altitude")
        alt_min = self.get_parameter('SOAR_ALT_MIN')
        self.wait_altitude(alt_min-10, alt_min, timeout=600, relative=True)

        self.progress("Waiting for throttle up")
        self.wait_servo_channel_value(3, 1200, timeout=5, comparator=operator.gt)

        self.progress("Waiting for climb to cutoff altitude")
        alt_ctf = self.get_parameter('SOAR_ALT_CUTOFF')
        self.wait_altitude(alt_ctf-10, alt_ctf, timeout=600, relative=True)

        # Allow time to suppress throttle and start descent.
        self.delay_sim_time(20, reason="throttle to suppress after cutoff altitude")

        # Now set FBWB mode
        self.change_mode('FBWB')
        self.delay_sim_time(5, reason="FBWB mode to settle")

        # Now disable soaring (should hold altitude)
        self.set_parameter("SOAR_ENABLE", 0)
        self.delay_sim_time(10, reason="soaring disable to take effect")

        # And re-enable. This should force throttle-down
        self.set_parameter("SOAR_ENABLE", 1)
        self.delay_sim_time(10, reason="soaring re-enable to take effect")

        # Now wait for descent and check throttle up
        self.wait_altitude(alt_min-10, alt_min, timeout=600, relative=True)

        self.progress("Waiting for climb")
        self.wait_altitude(alt_ctf-10, alt_ctf, timeout=600, relative=True)

        # Back to auto
        self.change_mode('AUTO')

        # Re-enable thermals
        self.set_parameter("SIM_THML_SCENARI", 1)

        # Disable soaring using RC channel.
        self.set_rc(rc_chan, 1100)

        # Wait to get back to waypoint before thermal.
        self.progress("Waiting to get back to position")
        self.wait_current_waypoint(3, timeout=1200)

        # Enable soaring with mode changes suppressed)
        self.set_rc(rc_chan, 1500)

        # Make sure this causes throttle down.
        self.wait_servo_channel_value(3, 1200, timeout=5, comparator=operator.lt)

        self.progress("Waiting for next WP with no thermalling")
        self.wait_waypoint(4, 4, timeout=1200, max_dist_to_final_wp_m=120)

        # Disarm
        self.disarm_vehicle_expect_fail()

        self.progress("Mission OK")

    def SpeedToFly(self):
        '''Test soaring speed-to-fly'''

        model = "plane-soaring"

        self.customise_SITL_commandline(
            [],
            model=model,
            wipe=True)

        self.load_mission('CMAC-soar.txt', strict=False)

        self.set_parameters({
            "SIM_THML_SCENARI": 0, # Turn off environmental thermals.
            "SOAR_ALT_MAX": 1000,  # remove source of random failure
        })

        # Get thermalling RC channel
        rc_chan = 0
        for i in range(8):
            rcx_option = self.get_parameter('RC{0}_OPTION'.format(i+1))
            if rcx_option == 88:
                rc_chan = i+1
                break

        if rc_chan == 0:
            raise NotAchievedException("Did not find soaring enable channel option.")

        # Disable soaring
        self.set_rc(rc_chan, 1100)

        self.set_current_waypoint(1)
        self.change_mode('AUTO')
        self.wait_ready_to_arm()
        self.arm_vehicle()

        # Wait for to 400m before starting.
        self.wait_altitude(390, 400, timeout=600, relative=True)

        # Wait 10s to stabilize.
        self.delay_sim_time(30, reason="flight to stabilise")

        # Enable soaring (no automatic thermalling)
        self.set_rc(rc_chan, 1500)

        self.set_parameters({
            "SOAR_CRSE_ARSPD": -1,  # Enable speed to fly.
            "SOAR_VSPEED": 1,  # Set appropriate McCready.
            "SIM_WIND_SPD": 0,
        })

        self.progress('Waiting a few seconds before determining the "trim" airspeed.')
        self.delay_sim_time(20, reason="trim airspeed to stabilise")
        m = self.assert_receive_message('VFR_HUD')
        trim_airspeed = m.airspeed
        self.progress("Using trim_airspeed=%f" % (trim_airspeed,))

        min_airspeed = self.get_parameter("AIRSPEED_MIN")
        max_airspeed = self.get_parameter("AIRSPEED_MAX")

        if trim_airspeed > max_airspeed:
            raise NotAchievedException("trim airspeed > max_airspeed (%f>%f)" %
                                       (trim_airspeed, max_airspeed))
        if trim_airspeed < min_airspeed:
            raise NotAchievedException("trim airspeed < min_airspeed (%f<%f)" %
                                       (trim_airspeed, min_airspeed))

        self.progress("Adding updraft")
        self.set_parameters({
            "SIM_WIND_SPD": 1,
            'SIM_WIND_DIR_Z': 90,
        })
        self.progress("Waiting for vehicle to move slower in updraft")
        self.wait_airspeed(0, trim_airspeed-0.5, minimum_duration=10, timeout=120)

        self.progress("Adding downdraft")
        self.set_parameter('SIM_WIND_DIR_Z', -90)
        self.progress("Waiting for vehicle to move faster in downdraft")
        self.wait_airspeed(trim_airspeed+0.5, trim_airspeed+100, minimum_duration=10, timeout=120)

        self.progress("Zeroing wind and increasing McCready")
        self.set_parameters({
            "SIM_WIND_SPD": 0,
            "SOAR_VSPEED": 2,
        })
        self.progress("Waiting for airspeed to increase with higher VSPEED")
        self.wait_airspeed(trim_airspeed+0.5, trim_airspeed+100, minimum_duration=10, timeout=120)

        # mcReady tests don't work ATM, so just return early:
        # takes too long to land, so just make it all go away:
        self.disarm_vehicle(force=True)
        self.reboot_sitl()
        return

        self.start_subtest('Test McReady values')
        # Disable soaring
        self.set_rc(rc_chan, 1100)

        # Wait for to 400m before starting.
        self.wait_altitude(390, 400, timeout=600, relative=True)

        # Enable soaring
        self.set_rc(rc_chan, 2000)

        self.progress("Find airspeed with 1m/s updraft and mcready=1")
        self.set_parameters({
            "SOAR_VSPEED": 1,
            "SIM_WIND_SPD": 1,
        })
        self.delay_sim_time(20, reason="airspeed to stabilise")
        m = self.assert_receive_message('VFR_HUD')
        mcready1_speed = m.airspeed
        self.progress("airspeed is %f" % mcready1_speed)

        self.progress("Reducing McCready")
        self.set_parameters({
            "SOAR_VSPEED": 0.5,
        })
        self.progress("Waiting for airspeed to decrease with lower McReady")
        self.wait_airspeed(0, mcready1_speed-0.5, minimum_duration=10, timeout=120)

        self.progress("Increasing McCready")
        self.set_parameters({
            "SOAR_VSPEED": 1.5,
        })
        self.progress("Waiting for airspeed to decrease with lower McReady")
        self.wait_airspeed(mcready1_speed+0.5, mcready1_speed+100, minimum_duration=10, timeout=120)

        # takes too long to land, so just make it all go away:
        self.disarm_vehicle(force=True)
        self.reboot_sitl()

    def AirspeedDrivers(self):
        '''Test AirSpeed drivers'''
        airspeed_sensors = [
            ("MS5525", 3, 1),
            ("DLVR", 7, 2),
            ("SITL", 100, 0),
        ]
        for (name, t, bus) in airspeed_sensors:
            self.context_push()
            if bus is not None:
                self.set_parameter("ARSPD2_BUS", bus)
            self.set_parameter("ARSPD2_TYPE", t)
            self.reboot_sitl()
            self.wait_ready_to_arm()
            self.arm_vehicle()

            # insert listener to compare airspeeds:
            airspeed = [None, None]
            # don't start testing until we've seen real speed from
            # both sensors.  This gets us out of the noise area.
            global initial_airspeed_threshold_reached
            initial_airspeed_threshold_reached = False

            def check_airspeeds(mav, m):
                global initial_airspeed_threshold_reached
                m_type = m.get_type()
                if (m_type == 'NAMED_VALUE_FLOAT' and
                        m.name == 'AS2'):
                    airspeed[1] = m.value
                elif m_type == 'VFR_HUD':
                    airspeed[0] = m.airspeed
                else:
                    return
                if airspeed[0] is None or airspeed[1] is None:
                    return
                if airspeed[0] < 2 or airspeed[1] < 2:
                    # this mismatch can occur on takeoff, or when we
                    # smack into the ground at the end of the mission
                    return
                if not initial_airspeed_threshold_reached:
                    if not (airspeed[0] > 10 or airspeed[1] > 10):
                        return
                    initial_airspeed_threshold_reached = True
                delta = abs(airspeed[0] - airspeed[1])
                if delta > 2:
                    raise NotAchievedException("Airspeed mismatch (as1=%f as2=%f)" % (airspeed[0], airspeed[1]))
            self.install_message_hook_context(check_airspeeds)
            self.fly_mission("ap1.txt", strict=False)
            if airspeed[0] is None:
                raise NotAchievedException("Never saw an airspeed1")
            if airspeed[1] is None:
                raise NotAchievedException("Never saw an airspeed2")
            self.context_pop()
        self.reboot_sitl()

    def TerrainMission(self):
        '''Test terrain following in mission'''
        self.install_terrain_handlers_context()

        num_wp = self.load_mission("ap-terrain.txt")

        self.wait_ready_to_arm()
        self.arm_vehicle()

        global max_alt
        max_alt = 0

        def record_maxalt(mav, m):
            global max_alt
            if m.get_type()  != 'GLOBAL_POSITION_INT':
                return
            if m.relative_alt/1000.0 > max_alt:
                max_alt = m.relative_alt/1000.0

        self.install_message_hook_context(record_maxalt)

        self.fly_mission_waypoints(num_wp-1, mission_timeout=600)

        if max_alt < 200:
            raise NotAchievedException("Did not follow terrain")

    def TerrainMissionInterrupt(self):
        '''Test terrain following when resuming a mission'''
        self.install_terrain_handlers_context()

        self.load_mission("ap-terrain.txt")

        self.wait_ready_to_arm()
        self.arm_vehicle()

        self.set_parameter('TECS_RLL2THR', 2)

        # Keep track of the maximum terrain alt.
        global max_terrain_alt
        max_terrain_alt = 0

        def record_maxalt(mav, m):
            global max_terrain_alt
            if m.get_type() != 'TERRAIN_REPORT':
                return
            if m.current_height > max_terrain_alt:
                max_terrain_alt = m.current_height

        self.context_push()

        self.set_parameter("WP_RADIUS", 100)  # Ensure the aircraft will get within 100.0m of the waypoint.

        # Start the mission.
        self.set_current_waypoint(0, check_afterwards=False)
        self.change_mode('AUTO')

        # After waypoint 2, go to GUIDED.
        self.wait_waypoint(3, 3, max_dist_to_final_wp_m=3150, timeout=600)
        self.progress("Entering guided and flying somewhere constant")
        self.change_mode("GUIDED")
        new_alt = 280
        loc = self.get_location()
        self.location_offset_ne(loc, 350, 0)
        loc.set_alt_m(new_alt, AltFrame.ABOVE_HOME)
        self.run_cmd_int(
            mavutil.mavlink.MAV_CMD_DO_REPOSITION,
            p5=int(loc.lat * 1e7),
            p6=int(loc.lng * 1e7),
            p7=new_alt,  # alt
            frame=mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
        )

        # Resume auto when we are close to the GUIDED waypoint and start tracking maximum terrain alt.
        self.wait_location(loc, accuracy=100, height_accuracy=10)  # based on loiter radius
        self.change_mode('AUTO')
        self.install_message_hook_context(record_maxalt)

        self.wait_waypoint(3, 3, max_dist_to_final_wp_m=100, timeout=600)

        self.context_pop()

        # We've flown enough.
        self.disarm_vehicle(force=True)
        self.reboot_sitl()

        # self.fly_mission_waypoints(num_wp-1, mission_timeout=600)
        if max_terrain_alt > 120:
            raise NotAchievedException("Did not follow terrain")

    def Terrain(self):
        '''test AP_Terrain'''
        self.reboot_sitl()  # we know the terrain height at CMAC

        self.install_terrain_handlers_context()

        self.wait_ready_to_arm()
        loc = self.get_location()

        lng_int = int(loc.lng * 1e7)
        lat_int = int(loc.lat * 1e7)

        # FIXME: once we have a pre-populated terrain cache this
        # should require an instantly correct report to pass
        tstart = self.get_sim_time_cached()
        last_terrain_report_pending = -1
        while True:
            now = self.get_sim_time_cached()
            if now - tstart > 60:
                raise NotAchievedException("Did not get correct terrain report")

            self.mav.mav.terrain_check_send(lat_int, lng_int)

            report = self.assert_receive_message('TERRAIN_REPORT', timeout=60)
            self.progress(self.dump_message_verbose(report))
            if report.spacing != 0:
                break

            # we will keep trying to long as the number of pending
            # tiles is dropping:
            if last_terrain_report_pending == -1:
                last_terrain_report_pending = report.pending
            elif report.pending < last_terrain_report_pending:
                last_terrain_report_pending = report.pending
                tstart = now

            self.delay_sim_time(1, reason="terrain tile download")

        self.progress(self.dump_message_verbose(report))

        expected_terrain_height = 583.5
        if abs(report.terrain_height - expected_terrain_height) > 0.5:
            raise NotAchievedException("Expected terrain height=%f got=%f" %
                                       (expected_terrain_height, report.terrain_height))

    def ScriptingTerrainCorrected(self):
        '''check terrain:height_amsl() applies the arming reference offset when asked to'''
        # start well above the SRTM height so arming creates a large reference offset
        start = SITL_START_LOCATION
        home_alt = start.get_alt_m(AltFrame.ABSOLUTE) + 20
        self.customise_SITL_commandline([
            "--home", f"{start.lat:.7f},{start.lng:.7f},{home_alt:.2f},{SITL_START_HEADING:.1f}",
        ])
        self.install_terrain_handlers_context()
        self.install_script_content_context("terrain-corrected.lua", f"""
local loc = Location()
loc:lat({int(start.lat * 1e7)})
loc:lng({int(start.lng * 1e7)})

function update()
  local raw = terrain:height_amsl(loc, false)
  local corrected = terrain:height_amsl(loc, true)
  if raw and corrected then
    gcs:send_named_float("TER_RAW", raw)
    gcs:send_named_float("TER_COR", corrected)
  end
  return update, 500
end

return update()
""")
        self.set_parameters({
            "SCR_ENABLE": 1,
            "TERRAIN_OFS_MAX": 30,
        })
        self.reboot_sitl()
        self.wait_ready_to_arm()

        def script_offset():
            raw = self.assert_receive_named_value_float("TER_RAW", timeout=60).value
            corrected = self.assert_receive_named_value_float("TER_COR").value
            return raw, corrected - raw

        raw, offset = script_offset()
        if abs(offset) > 0.01:
            raise NotAchievedException(f"Offset before arming (got={offset:f})")

        self.arm_vehicle()
        # TERRAIN_REPORT carries the corrected height (C++ default)
        want = self.get_terrain_height_at(start) - raw
        if want < 15:
            raise NotAchievedException(f"Reference offset too small to test (got={want:f})")
        tstart = self.get_sim_time()
        while True:
            if self.get_sim_time_cached() - tstart > 10:
                raise NotAchievedException(f"Script offset want={want:f} got={offset:f}")
            raw, offset = script_offset()
            if abs(offset - want) < 0.01:
                break
        self.disarm_vehicle()

    def TerrainLoiter(self):
        '''Test terrain following in loiter'''
        self.context_push()
        self.install_terrain_handlers_context()
        self.set_parameters({
            "TERRAIN_FOLLOW": 1, # enable terrain following in loiter
            "WP_LOITER_RAD": 2000, # set very large loiter rad to get some terrain changes
        })
        alt = 200
        self.takeoff(alt*0.9, alt*1.1)
        self.set_rc(3, 1500)
        self.change_mode("LOITER")
        self.progress("loitering at %um" % alt)
        tstart = self.get_sim_time()
        timeout = 60*15  # enough time to do one and a bit circles
        max_delta = 0
        while True:
            now = self.get_sim_time_cached()
            if now - tstart > timeout:
                break
            gpi = self.assert_receive_message('GLOBAL_POSITION_INT')
            terrain = self.assert_receive_message('TERRAIN_REPORT')
            rel_alt = terrain.current_height
            self.progress("%um above terrain (%um bove home)" %
                          (rel_alt, gpi.relative_alt/1000.0))
            if rel_alt > alt*1.2 or rel_alt < alt * 0.8:
                raise NotAchievedException("Not terrain following")
            delta = abs(rel_alt - gpi.relative_alt/1000.0)
            if delta > max_delta:
                max_delta = delta
        want_max_delta = 30
        if max_delta < want_max_delta:
            raise NotAchievedException(
                "Expected terrain and home alts to vary more than they did (max=%u want=%u)" %
                (max_delta, want_max_delta))
        self.context_pop()
        self.progress("Returning home")
        self.fly_home_land_and_disarm(240)

    def TerrainLoiterToCircle(self):
        '''loiter terrain-relative.  Switch to Circle, maintain alt'''
        self.install_terrain_handlers_context()
        self.set_parameters({
            "TERRAIN_FOLLOW": 1, # enable terrain following in loiter
            "WP_LOITER_RAD": 2000, # set very large loiter rad to get some terrain changes
        })
        alt = 50
        self.takeoff(alt*0.9, alt*1.1, mode='TAKEOFF')
        self.change_mode('LOITER')
        self.delay_sim_time(10, reason="loiter to establish terrain following")
        self.change_mode('CIRCLE')
        self.wait_altitude(alt*0.9, alt*1.1, minimum_duration=10,
                           altitude_source="TERRAIN_REPORT.current_height")
        self.fly_home_land_and_disarm()

    def fly_generic_mission(self, filename, mission_timeout=60.0, strict=True,
                            dist_to_final_wp_threshold_m: float | None = None):
        """Fly a mission from the Generic_Missions directory."""
        self.progress("Flying generic mission %s" % filename)
        num_wp = self.load_generic_mission(filename, strict=strict) - 1
        self.fly_mission_waypoints(num_wp, mission_timeout=mission_timeout,
                                   dist_to_final_wp_threshold_m=dist_to_final_wp_threshold_m)

    def fly_external_AHRS(self, sim, eahrs_type,
                          dist_to_final_wp_threshold_m: float | None = None,
                          max_position_lag_m=0.4):
        """Fly with external AHRS"""
        # The external AHRS drivers parse their serial stream on a
        # real-time thread.  At the default plane speedup (100x) that
        # thread cannot keep the simulated GPS within its health window
        # on a loaded CI runner, producing intermittent "GPS 1: not
        # healthy" arm failures.  Run these tests at a reduced speedup so
        # the thread keeps up.  20 was not enough on a 32-thread machine
        # running the suite --parallel=32 (the external AHRS dropped to
        # DCM exactly as the arm command landed and the arm was
        # refused); at 10 a 16-core machine at --parallel=32 still
        # blipped often enough that the 5s continuous-health pre-arm
        # hold below could not complete within its budget, and at 5 the
        # same machine still could not string the hold together.
        self.context_set_speedup(2)
        self.customise_SITL_commandline(["--serial4=sim:%s" % sim])

        self.set_parameters({
            "EAHRS_TYPE": eahrs_type,
            "SERIAL4_PROTOCOL": 36,
            "SERIAL4_BAUD": 230400,
            "GPS1_TYPE": 21,
            "AHRS_EKF_TYPE": 11,
            "INS_GYR_CAL": 1,
        })
        self.reboot_sitl()
        self.delay_sim_time(5, reason="external AHRS to initialise")
        self.progress("Running accelcal")
        self.run_cmd(
            mavutil.mavlink.MAV_CMD_PREFLIGHT_CALIBRATION,
            p5=4,
            timeout=5,
        )

        self.wait_ready_to_arm()

        def gps_and_ahrs_healthy():
            # both from the one report, so that a dip in either is seen
            m = self.assert_receive_message('SYS_STATUS', timeout=5)
            want = (mavutil.mavlink.MAV_SYS_STATUS_SENSOR_GPS |
                    mavutil.mavlink.MAV_SYS_STATUS_AHRS)
            return int(
                m.onboard_control_sensors_present & want == want and
                m.onboard_control_sensors_enabled & want == want and
                m.onboard_control_sensors_health & want == want)

        # wait_ready_to_arm() returns as soon as everything is momentarily
        # good, which is not the same as the vehicle being willing to arm
        # a moment later.  The real-time thread noted above lets the GPS
        # health bit flicker under load, so the arm gets refused with
        # "Arm: GPS 1: not healthy" having been told we were armable a
        # tenth of a second earlier - seen at --parallel=32.  Require the
        # health to hold before asking.
        self.wait_and_maintain_range(
            value_name="GPS and AHRS healthy",
            minimum=1,
            maximum=1,
            # the AHRS bit covers the external AHRS dropping to DCM
            # when its parser thread starves - that blip refused an arm
            # after the GPS-only guard had been satisfied
            current_value_getter=gps_and_ahrs_healthy,
            minimum_duration=5,
            timeout=60,
        )
        self.arm_vehicle()
        self.fly_generic_mission("externalahrs.txt", dist_to_final_wp_threshold_m=dist_to_final_wp_threshold_m)
        self.check_EAHRS_position_lag(max_position_lag_m)

    def wait_and_maintain_wind_estimate(
            self,
            want_speed,
            want_dir,
            timeout=10,
            speed_tolerance=0.5,
            dir_tolerance=5,
            **kwargs):
        '''wait for wind estimate to reach speed and direction'''

        def validator(last, _min, _max):
            '''returns false of spd or direction is too-far wrong'''
            (spd, di) = last
            _min_spd, _min_dir = _min
            _max_spd, _max_dir = _max
            if spd < _min_spd or spd > _max_spd:
                return False
            # my apologies to whoever is staring at this and wondering
            # why we're not wrapping angles here...
            if di < _min_dir or di > _max_dir:
                return False
            return True

        def value_getter():
            '''returns a tuple of (wind_speed, wind_dir), where wind_dir is 45 if
            wind is coming from NE'''
            m = self.assert_receive_message("WIND")
            return (m.speed, m.direction)

        class ValueAverager(object):
            def __init__(self):
                self.speed_average = -1
                self.dir_average = -1
                self.count = 0.0

            def add_value(self, value):
                (spd, di) = value
                if self.speed_average == -1:
                    self.speed_average = spd
                    self.dir_average = di
                else:
                    self.speed_average += spd
                    self.dir_average += di
                self.count += 1
                return (self.speed_average/self.count, self.dir_average/self.count)

            def reset(self):
                self.count = 0
                self.speed_average = -1
                self.dir_average = -1

        self.wait_and_maintain_range(
            value_name="WindEstimates",
            minimum=(want_speed-speed_tolerance, want_dir-dir_tolerance),
            maximum=(want_speed+speed_tolerance, want_dir+dir_tolerance),
            current_value_getter=value_getter,
            value_averager=ValueAverager(),
            validator=lambda last, _min, _max: validator(last, _min, _max),
            timeout=timeout,
            **kwargs
        )

    def WindEstimates(self):
        '''fly non-external AHRS, ensure wind estimate correct'''
        self.set_parameters({
            "SIM_WIND_SPD": 5,
            "SIM_WIND_DIR": 45,
        })
        self.wait_ready_to_arm()
        self.takeoff(70)  # default wind sim wind is a sqrt function up to 60m
        self.change_mode('LOITER')
        # use default estimator to determine when to check others:
        self.wait_and_maintain_wind_estimate(
            5, 45, timeout=120, minimum_duration=10)

        for ahrs_type in 0, 2, 3, 10:
            self.start_subtest("Checking AHRS_EKF_TYPE=%u" % ahrs_type)
            self.set_parameter("AHRS_EKF_TYPE", ahrs_type)
            if ahrs_type == 0:
                # DCM's wind triangle assumes the airflow lies along the fuselage, so the
                # angle of attack and turn-direction-dependent sideslip it ignores cost it degrees.
                self.wait_and_maintain_wind_estimate(
                    5, 45,
                    speed_tolerance=1,
                    dir_tolerance=6,
                    minimum_duration=10,
                    timeout=90,
                )
            else:
                self.wait_and_maintain_wind_estimate(
                    5, 45,
                    speed_tolerance=1,
                    minimum_duration=10,
                    timeout=60,
                )
        self.fly_home_land_and_disarm()

    def WindEstimatesTrim(self):
        '''DCM wind estimate must be unchanged by a board mounting offset that
        is corrected by AHRS_TRIM, i.e. it must use the trimmed (vehicle)
        fuselage axis, not the raw IMU/board axis.

        In straight-and-level flight the wind triangle's airspeed-fed branch
        projects the measured airspeed along the fuselage axis, so a pitched
        board axis injects a vertical wind of ~airspeed*sin(tilt).  We fly
        straight and level on DCM and compare the steady vertical wind
        estimate with no mount offset against the estimate with an 8-degree
        offset (SIM_BRD_TRIM, a rigid board mounting tilt of both the accel
        and gyro) corrected by AHRS_TRIM.  The trim must not change it.

        We compare the two rather than assert ~zero because the wind triangle
        ignores angle-of-attack, so there is always a small AoA-induced
        vertical wind present in both cases; only the *difference* isolates
        the trim error.
        '''
        def avg_wind(duration=15):
            # average horizontal speed and vertical speed_z of the WIND message
            spd = []
            spd_z = []
            tstart = self.get_sim_time()
            while self.get_sim_time() - tstart < duration:
                m = self.assert_receive_message('WIND', timeout=5)
                spd.append(m.speed)
                spd_z.append(m.speed_z)
            return sum(spd) / len(spd), sum(spd_z) / len(spd_z)

        self.set_parameters({
            "SIM_WIND_SPD": 5,
            "SIM_WIND_DIR": 45,
            "SIM_WIND_DIR_Z": 0,    # purely horizontal truth wind
        })
        self.reboot_sitl()
        # arm and take off with the default estimator (AHRS_EKF_TYPE=0 has no
        # EKF, so arming readiness would time out); switch to DCM in flight:
        self.wait_ready_to_arm()
        self.takeoff(70)  # default wind sim wind is a sqrt function up to 60m
        self.set_parameter("AHRS_EKF_TYPE", 0)  # use DCM
        # straight and level so the airspeed-fed straight-flight branch runs:
        self.change_mode('CRUISE')
        self.delay_sim_time(40, reason="settle into straight level flight and let the DCM wind estimate converge")
        baseline_spd, baseline_z = avg_wind()

        # introduce an 8-degree rigid board pitch mounting offset (accel and
        # gyro rotated together) and correct it with AHRS_TRIM, exactly as a
        # tilted real mount would be handled.  Applied together, the AHRS
        # attitude output is unchanged, so the vehicle keeps flying level:
        trim_rad = math.radians(8)
        self.set_parameters({
            "SIM_BRD_TRIM_Y": trim_rad,
            "AHRS_TRIM_Y": trim_rad,
        })
        self.delay_sim_time(40, reason="let the attitude and wind estimate resettle after introducing the mount offset")
        trimmed_spd, trimmed_z = avg_wind()

        # The board mount offset (corrected by trim) must not move the wind
        # estimate.  The dominant error is vertical: the straight-flight
        # branch projects airspeed along the fuselage axis, so the raw
        # (pitched) board axis shifts speed_z by ~airspeed*sin(8deg).  The
        # horizontal must also be invariant (it was only corrupted when the
        # simulated compass was not rotated with the board, leaving a yaw
        # error; SIM_BRD_TRIM now rotates the compass too).
        self.progress("WIND.speed_z:   baseline=%.2f trimmed=%.2f (d=%.2f)" %
                      (baseline_z, trimmed_z, trimmed_z - baseline_z))
        self.progress("WIND.speed(hz): baseline=%.2f trimmed=%.2f (d=%.2f)" %
                      (baseline_spd, trimmed_spd, trimmed_spd - baseline_spd))
        if abs(trimmed_z - baseline_z) > 1.0:
            raise NotAchievedException(
                "AHRS trim changed the vertical wind estimate: speed_z baseline=%.2f trimmed=%.2f" %
                (baseline_z, trimmed_z))
        if abs(trimmed_spd - baseline_spd) > 1.0:
            raise NotAchievedException(
                "AHRS trim changed the horizontal wind estimate: speed baseline=%.2f trimmed=%.2f" %
                (baseline_spd, trimmed_spd))
        self.fly_home_land_and_disarm()

    def AHRSTrimMission(self):
        '''fly an AUTO mission (with turns) with a board pitch mounting offset
        corrected by AHRS_TRIM_Y, checking the logged attitude against
        simulator truth in the turns.

        AHRS_TRIM rotates the published attitude from the autopilot-body
        frame into the vehicle-body frame, and that attitude feeds the
        attitude and navigation controllers.  A single-axis AHRS_TRIM_Y is
        common on Plane; when banked the trim mixes into more than one euler
        axis, so compare ATT with SIM (vehicle-body truth) while banked.
        '''
        trim_rad = math.radians(5)
        self.set_parameters({
            "SIM_BRD_TRIM_Y": trim_rad,  # physical board pitch mounting offset
            "AHRS_TRIM_Y": trim_rad,     # corrected by the AHRS trim
        })
        self.reboot_sitl()
        # a square circuit (four turns), then home to auto-land.  The
        # home corner is offset slightly from home because a zero offset
        # is uploaded as zero lat/lng, which Plane takes as the current
        # position:
        self.start_flying_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 60),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 400, 0, 60),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 400, 400, 60),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 0, 400, 60),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 10, 10, 60),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 400, 10, 60),
        ])
        # item 0 is home, so the corners are items 2 to 5.  Item 6
        # becomes current as the turn at item 5 begins; wait for that
        # turn onto the northbound leg to finish:
        self.wait_current_waypoint(6, timeout=180)
        self.wait_heading(0, accuracy=10, timeout=60)
        self.fly_home_land_and_disarm(timeout=240)

        # ATT and SIM are written back-to-back in the same logging cycle,
        # so pair each SIM with the ATT preceding it:
        dfreader = self.dfreader_for_current_onboard_log()
        att = None
        count = 0
        pitch_error_sum = 0.0
        yaw_error_sum = 0.0
        while True:
            m = dfreader.recv_match(type=['ATT', 'SIM'])
            if m is None:
                break
            if m.get_type() == 'ATT':
                att = m
                continue
            sim = m
            if att is None or sim.TimeUS - att.TimeUS > 20000:
                continue
            if abs(sim.Roll) < 20:
                continue
            count += 1
            pitch_error_sum += abs(att.Pitch - sim.Pitch)
            yaw_error_sum += abs(mavextra.wrap_180(att.Yaw - sim.Yaw))
        if count < 100:
            raise NotAchievedException(f"Only {count} ATT/SIM samples banked 20deg or more")
        pitch_error = pitch_error_sum / count
        yaw_error = yaw_error_sum / count
        self.progress(f"banked: {count} samples, mean pitch error {pitch_error:.2f}deg, "
                      f"mean yaw error {yaw_error:.2f}deg")
        if pitch_error > 0.75 or yaw_error > 1.5:
            raise NotAchievedException(
                f"Trimmed attitude does not match truth while banked "
                f"(pitch {pitch_error:.2f}deg, yaw {yaw_error:.2f}deg)")

    def WindMessageSpeed(self):
        '''Test that WIND.speed is horizontal (ground-plane) speed only'''
        # SIM_WIND_DIR_Z is an elevation angle (degrees from horizontal).
        # With dir_z=45 the wind vector is split equally between horizontal
        # and vertical, so the 3D magnitude equals SIM_WIND_SPD while the
        # horizontal magnitude is SIM_WIND_SPD * cos(45) ~= 0.707 * SPD.
        # Before the fix WIND.speed was wind.length() (3D); after the fix it
        # is wind.xy().length() (horizontal only).
        #
        # AHRS_EKF_TYPE=10 (SIM backend) reads the actual 3D SITL wind
        # vector directly.
        wind_spd = 10.0
        wind_dir_z_deg = 45.0
        expected_horizontal = wind_spd * math.cos(math.radians(wind_dir_z_deg))

        self.set_parameters({
            "AHRS_EKF_TYPE": 10,        # SIM backend: returns actual 3D SITL wind
            "SIM_WIND_SPD": wind_spd,
            "SIM_WIND_DIR": 45,
            "SIM_WIND_DIR_Z": wind_dir_z_deg,
        })

        # The SIM AHRS backend returns actual 3D SITL wind, but the
        # fallback logic prevents it being used until in flight.
        self.takeoff(20, mode='TAKEOFF')

        # Without the fix, speed == wind_spd (3D magnitude ~10 m/s).
        # With the fix, speed == horizontal component (~7.07 m/s).
        # A tolerance of 1 m/s distinguishes the two clearly.
        self.wait_message_field_values("WIND", {
            "speed": expected_horizontal,
        }, epsilon=1, timeout=30, minimum_duration=10)

        self.disarm_vehicle(force=True)
        self.reboot_sitl()

    def SIMCompare(self):
        '''compare logged EKF2 and EKF3 estimates against simulator truth'''
        self.set_parameters({
            'AHRS_EKF_TYPE': 3,
            'EK2_ENABLE': 1,
            'EK3_ENABLE': 1,
        })
        self.reboot_sitl()

        # a takeoff, some turning flight and a landing gives the
        # estimators a good range of attitudes and velocities to track:
        self.takeoff(alt=50)
        self.change_mode('CIRCLE')
        # both filters see large transient attitude estimation errors
        # (over 15 degrees of pitch) during the full-throttle
        # climb-out, so compare only from established circling flight
        # onwards:
        compare_from = self.get_sim_time() + 15
        self.delay_sim_time(30, reason="turning flight for the estimators to track")
        self.fly_home_land_and_disarm()

        # EKF2 systematically over-estimates pitch by up to ~15
        # degrees during the accelerating climb-out (gated out, above)
        # and remains a few degrees off in manoeuvring flight; EKF3
        # tracks truth closely throughout:
        self.assert_ekfs_match_sim_state(
            ignore_before_time_s=compare_from,
            max_roll_pitch_err_deg={'XKF1': 3, 'NKF1': 8},
        )

    def Replay(self):
        '''test replay correctness'''
        self.progress("Building Replay")
        self.build_replay()
        self.set_parameters({
            "LOG_DARM_RATEMAX": 0,
            "LOG_FILE_RATEMAX": 0,
            "LOG_FILE_BUFSIZE": 32767,
        })

        bits = [
            ('WindAndAirspeed', self.test_replay_wind_and_airspeed_bit),
        ]
        for (name, func) in bits:
            self.start_subtest("%s" % name)
            self.test_replay_bit(func)

    def test_replay_bit(self, bit):

        self.context_push()
        current_log_filepath = bit()

        self.progress("Running replay on (%s) (%u bytes)" % (
            (current_log_filepath, os.path.getsize(current_log_filepath))
        ))

        # a log with dropped blocks is incomplete and cannot be replayed
        # faithfully, so check before wasting time on the replay itself:
        self.assert_log_has_no_dropped_blocks(current_log_filepath)

        self.zero_throttle()
        replay_log_filepath = self.run_replay(current_log_filepath)

        self.context_pop()

        self.progress("Replay log path: %s" % str(replay_log_filepath))

        check_replay = util.load_local_module("Tools/Replay/check_replay.py")

        ok = check_replay.check_log(replay_log_filepath, self.progress, verbose=True)
        if not ok:
            # name the log which was checked, not the one Replay read:
            # reporting the input sends whoever reads the failure to a
            # flight log, which has no replayed messages in it at all
            # and so "fails" the check however healthy the replay was.
            raise NotAchievedException("check_replay (%s) failed" % replay_log_filepath)

    def test_replay_wind_and_airspeed_bit(self):
        self.set_parameters({
            "LOG_REPLAY": 1,
            "LOG_DISARMED": 1,
            "EK2_ENABLE": 1,

            "SIM_WIND_SPD": 5,
            "SIM_WIND_DIR": 45,
        })
        self.reboot_sitl()

        self.wait_sensor_state(mavutil.mavlink.MAV_SYS_STATUS_LOGGING, True, True, True)

        self.wait_ready_to_arm(require_absolute=True)
        # make sure airspeed is being used
        self.wait_sensor_state(mavutil.mavlink.MAV_SYS_STATUS_SENSOR_DIFFERENTIAL_PRESSURE, True, True, True)

        self.takeoff(70)  # default wind sim wind is a sqrt function up to 60m
        self.change_mode('LOITER')
        self.wait_and_maintain_wind_estimate(5, 45, timeout=120)

        # make sure airspeed was fused at some point after some flying
        m = self.assert_receive_message('EKF_STATUS_REPORT')
        if m.airspeed_variance == 0:
            raise NotAchievedException("never fused airspeed")

        self.fly_home_land_and_disarm()

        # take the log after the flight, not before it: this returns the
        # highest-numbered log, and the vehicle can move on to another one
        # after we have asked.  The flight then goes to a log we did not
        # take, and Replay is handed one with no flight in it, which it
        # faithfully replays as nothing:
        #     Processed 0/108 messages, 0 errors
        #     check_replay (logs/00000018.BIN) failed
        # (163840 bytes, where its siblings were ~17MB)
        current_log_filepath = self.current_onboard_log_filepath()
        self.progress("Current log path: %s" % str(current_log_filepath))

        self.reboot_sitl()

        return current_log_filepath

    def VectorNavEAHRS(self):
        '''Test VectorNav EAHRS support'''
        self.fly_external_AHRS("VectorNav", 1)

    def MicroStrainEAHRS5(self):
        '''Test MicroStrain EAHRS series 5 support'''
        self.fly_external_AHRS("MicroStrain5", 2)

    def check_EAHRS_position_lag(self, max_mean_error_m):
        '''check logged AHRS position against simulator truth.  POS and
        SIM are written back-to-back by AP_AHRS logging, so each pair
        compares the estimate and the truth at effectively the same
        instant.  ExternalAHRS extrapolates its position forward by
        velocity from the last solution timestamp; a backend which
        fails to stamp that timestamp reports a position stale by up
        to one solution interval, an error proportional to speed.'''
        dfreader = self.dfreader_for_current_onboard_log()
        prev_sim = None
        pos = None
        count = 0
        error_sum = 0.0
        error_max = 0.0
        while True:
            m = dfreader.recv_match(type=['POS', 'SIM'])
            if m is None:
                break
            if m.get_type() == 'POS':
                pos = m
                continue
            sim = m
            last_sim = prev_sim
            prev_sim = sim
            if pos is None or last_sim is None:
                continue
            if sim.TimeUS - pos.TimeUS > 20000:
                # not the POS from this logging cycle; logging dropout?
                continue
            # only consider samples where the vehicle is moving
            # quickly; staleness shows up as an error proportional
            # to speed:
            dt = (sim.TimeUS - last_sim.TimeUS)*1e-6
            if dt <= 0:
                continue
            speed = self.get_distance(
                Location.latlon_only(last_sim.Lat, last_sim.Lng),
                Location.latlon_only(sim.Lat, sim.Lng)) / dt
            if speed < 15:
                continue
            error = self.get_distance(
                Location.latlon_only(pos.Lat, pos.Lng),
                Location.latlon_only(sim.Lat, sim.Lng))
            count += 1
            error_sum += error
            error_max = max(error_max, error)
        if count < 100:
            raise NotAchievedException(
                "Insufficient fast-flight POS/SIM samples (%u)" % count)
        mean_error = error_sum / count
        self.progress("AHRS-vs-truth position error: mean=%.3fm max=%.3fm n=%u" %
                      (mean_error, error_max, count))
        if mean_error > max_mean_error_m:
            raise NotAchievedException(
                "AHRS position lags simulator truth (mean error %.3fm > %.3fm)" %
                (mean_error, max_mean_error_m))

    def MicroStrainEAHRS7(self):
        '''Test MicroStrain EAHRS series 7 support'''
        self.fly_external_AHRS("MicroStrain7", 7)

    def InertialLabsEAHRS(self):
        '''Test InertialLabs EAHRS support'''
        self.fly_external_AHRS("ILabs", 5)

    def KebniSensAItionExternalINS(self):
        '''Test Kebni SensAItion External INS mode. Or in Ardupilot terminology, ExternalAHRS mode.'''
        self.set_parameters({
            "EAHRS_OPTIONS": 4  # INS mode -> Bit 2 set
        })
        # This test is sensitive to SITL::Plane's update() loop timing, which manifests as landing
        # quite far from the final target spot. Ideally, this increased threshold will be removed
        # in the future when the test is more robust.
        self.fly_external_AHRS("SensAItionINS", 11,
                               dist_to_final_wp_threshold_m=75.0)

    def KebniSensAItionExternalIMU(self):
        '''Test Kebni SensAItion External IMU-only mode'''
        self.customise_SITL_commandline(["--serial4=sim:SensAItion"])

        self.set_parameters({
            # External AHRS configuration (IMU-only mode at 1000Hz)
            "EAHRS_TYPE": 11,         # SensAItion External AHRS type
            "EAHRS_SENSORS": 14,      # IMU(2) + Baro(4) + Compass(8) = 14
            "EAHRS_OPTIONS": 0,      # Legacy IMU mode
            "SERIAL4_PROTOCOL": 36,   # External AHRS protocol
            "SERIAL4_BAUD": 460800,   # 460800 baud
            "GPS1_TYPE": 1,           # Use SITL GPS for position data
            "AHRS_EKF_TYPE": 3,       # Internal EKF3 (fed by external IMU)
            "EK3_PRIMARY": 0,         # Use external IMU (SensAItion) as primary
            "EK3_OPTIONS": 2,         # Disable EK3 lane switching

            # Ultra high-rate INS filtering
            "INS_GYR_CAL": 1,
        })
        self.reboot_sitl()
        self.delay_sim_time(10, reason="external AHRS to initialise")

        self.progress("Running accelcal")
        self.run_cmd(
            mavutil.mavlink.MAV_CMD_PREFLIGHT_CALIBRATION,
            p5=4,
            timeout=10,
        )

        # Wait for EKF3 with external IMU to converge
        expected_flags = (mavutil.mavlink.ESTIMATOR_ATTITUDE |
                          mavutil.mavlink.ESTIMATOR_VELOCITY_HORIZ |
                          mavutil.mavlink.ESTIMATOR_VELOCITY_VERT |
                          mavutil.mavlink.ESTIMATOR_POS_HORIZ_REL |
                          mavutil.mavlink.ESTIMATOR_POS_HORIZ_ABS |
                          mavutil.mavlink.ESTIMATOR_POS_VERT_ABS)
        self.wait_ekf_flags(expected_flags, 0, timeout=60)

        self.wait_ready_to_arm(timeout=120)
        self.arm_vehicle()
        self.fly_mission("ap1.txt", mission_timeout=120)
        self.disarm_vehicle(force=True)

    def check_ekf_status_report(self, ahrs_type, m):
        '''return None if EKF_STATUS_REPORT m looks healthy, else a string
        describing the problem'''
        variances = {
            "velocity_variance": m.velocity_variance,
            "pos_horiz_variance": m.pos_horiz_variance,
            "pos_vert_variance": m.pos_vert_variance,
            "compass_variance": m.compass_variance,
            "terrain_alt_variance": m.terrain_alt_variance,
            "airspeed_variance": m.airspeed_variance,
        }
        # all variance fields must be finite and non-negative:
        for name, value in variances.items():
            if not math.isfinite(value):
                return "%s not finite (%s)" % (name, value)
            if value < 0:
                return "%s negative (%f)" % (name, value)
        # the normalised innovation variances should be below 1.0 for a
        # vehicle established in a loiter (1.0 == the maximum
        # inconsistency the filter will accept before rejecting the
        # measurement):
        for name in "velocity_variance", "pos_horiz_variance", "pos_vert_variance":
            if variances[name] > 1.0:
                return "%s too high (%f)" % (name, variances[name])
        # the filter should be healthy and initialised:
        required = (mavutil.mavlink.EKF_ATTITUDE |
                    mavutil.mavlink.EKF_VELOCITY_HORIZ |
                    mavutil.mavlink.EKF_POS_HORIZ_ABS)
        if (m.flags & required) != required:
            return "missing health flags (flags=0x%x)" % m.flags
        if m.flags & mavutil.mavlink.EKF_UNINITIALIZED:
            return "reports EKF_UNINITIALIZED (flags=0x%x)" % m.flags
        return None

    def wait_ekf_status_report_ok(self, ahrs_type, timeout=15):
        '''wait for a fresh EKF_STATUS_REPORT which passes the sanity checks'''
        tstart = self.get_sim_time()
        problem = "no EKF_STATUS_REPORT received"
        while self.get_sim_time_cached() - tstart < timeout:
            m = self.assert_receive_message("EKF_STATUS_REPORT", timeout=5)
            problem = self.check_ekf_status_report(ahrs_type, m)
            if problem is None:
                self.progress("AHRS_EKF_TYPE=%u: EKF_STATUS_REPORT OK (flags=0x%x)" %
                              (ahrs_type, m.flags))
                return
        raise NotAchievedException(
            "AHRS_EKF_TYPE=%u: EKF_STATUS_REPORT not OK: %s" % (ahrs_type, problem))

    def EKF_STATUS_REPORT(self):
        '''check EKF_STATUS_REPORT is assembled correctly for each AHRS_EKF_TYPE'''
        # bring up a VectorNav external AHRS on serial4 so that
        # AHRS_EKF_TYPE=11 (EXTERNAL) is a valid selection.  EK2/EK3 are
        # enabled so that AHRS_EKF_TYPE=2 and =3 also have a running
        # backend to report on:
        self.customise_SITL_commandline(["--serial4=sim:VectorNav"])
        self.set_parameters({
            "EAHRS_TYPE": 1,            # VectorNav
            "SERIAL4_PROTOCOL": 36,
            "SERIAL4_BAUD": 230400,
            "GPS1_TYPE": 21,           # GPS from the external AHRS
            "EK2_ENABLE": 1,
            "EK3_ENABLE": 1,
            "AHRS_EKF_TYPE": 11,
            "INS_GYR_CAL": 1,
        })
        self.reboot_sitl()
        self.delay_sim_time(5, reason="external AHRS to initialise")

        self.progress("Running accelcal")
        self.run_cmd(
            mavutil.mavlink.MAV_CMD_PREFLIGHT_CALIBRATION,
            p5=4,
            timeout=5,
        )

        # request EKF_STATUS_REPORT often enough to be responsive to
        # AHRS_EKF_TYPE changes:
        self.set_message_rate_hz(mavutil.mavlink.MAVLINK_MSG_ID_EKF_STATUS_REPORT, 10)

        self.wait_ready_to_arm()
        self.takeoff(70, mode='TAKEOFF')
        self.change_mode('LOITER')
        self.delay_sim_time(10, reason="settle into loiter")

        # 0=DCM (deliberately sends no report), 2=EKF2, 3=EKF3,
        # 10=SIM, 11=EXTERNAL:
        for ahrs_type in [0, 2, 3, 10, 11]:
            self.start_subtest("Checking EKF_STATUS_REPORT for AHRS_EKF_TYPE=%u" % ahrs_type)
            self.set_parameter("AHRS_EKF_TYPE", ahrs_type)
            # allow the configured backend to switch over and produce a
            # fresh report before we look at it:
            self.delay_sim_time(3, reason="AHRS_EKF_TYPE change to take effect")
            self.drain_mav()
            if ahrs_type == 0:
                # DCM does not emit an EKF_STATUS_REPORT
                self.assert_not_receive_message("EKF_STATUS_REPORT", timeout=5)
                continue
            self.wait_ekf_status_report_ok(ahrs_type)

        self.fly_home_land_and_disarm()

    def AeronEAHRS(self):
        '''Test AeronPlx3 EAHRS support'''
        self.fly_external_AHRS("Aeron-PLX3", 10)

    def GpsSensorPreArmEAHRS(self):
        '''Test pre-arm checks related to EAHRS_SENSORS using the MicroStrain7 driver'''
        self.customise_SITL_commandline(["--serial4=sim:MicroStrain7"])

        self.set_parameters({
            "EAHRS_TYPE": 7,
            "SERIAL4_PROTOCOL": 36,
            "SERIAL4_BAUD": 230400,
            "GPS1_TYPE": 0, # Disabled (simulate user setup error)
            "GPS2_TYPE": 0, # Disabled (simulate user setup error)
            "AHRS_EKF_TYPE": 11,
            "INS_GYR_CAL": 1,
            "EAHRS_SENSORS": 13, # GPS is enabled
        })
        self.reboot_sitl()
        self.delay_sim_time(5, reason="external AHRS to initialise")
        self.progress("Running accelcal")
        self.run_cmd(
            mavutil.mavlink.MAV_CMD_PREFLIGHT_CALIBRATION,
            p5=4,
            timeout=5,
        )

        self.assert_prearm_failure("ExternalAHRS: Incorrect number", # Cut short due to message limits.
                                   timeout=30,
                                   other_prearm_failures_fatal=False)

        self.set_parameters({
            "EAHRS_TYPE": 7,
            "SERIAL4_PROTOCOL": 36,
            "SERIAL4_BAUD": 230400,
            "GPS1_TYPE": 1, # Auto
            "GPS2_TYPE": 21, # EAHRS
            "AHRS_EKF_TYPE": 11,
            "INS_GYR_CAL": 1,
            "EAHRS_SENSORS": 13, # GPS is enabled
        })
        self.reboot_sitl()
        self.delay_sim_time(5, reason="external AHRS to initialise")
        self.progress("Running accelcal")
        self.run_cmd(
            mavutil.mavlink.MAV_CMD_PREFLIGHT_CALIBRATION,
            p5=4,
            timeout=5,
        )
        # Check prearm success with MicroStrain when the first GPS is occupied by another GPS.
        # This supports the use case of comparing MicroStrain dual antenna to another GPS.
        self.wait_ready_to_arm()

    def get_accelvec(self, m):
        return Vector3(m.xacc, m.yacc, m.zacc) * 0.001 * 9.81

    def get_gyrovec(self, m):
        return Vector3(m.xgyro, m.ygyro, m.zgyro) * 0.001 * math.degrees(1)

    def IMUTempCal(self):
        '''Test IMU temperature calibration'''
        self.progress("Setting up SITL temperature profile")
        self.set_parameters({
            "SIM_IMUT1_ENABLE" : 1,
            "SIM_IMUT1_ACC1_X" : 120000.000000,
            "SIM_IMUT1_ACC1_Y" : -190000.000000,
            "SIM_IMUT1_ACC1_Z" : 1493.864746,
            "SIM_IMUT1_ACC2_X" : -51.624416,
            "SIM_IMUT1_ACC2_Y" : 10.364172,
            "SIM_IMUT1_ACC2_Z" : -7878.000000,
            "SIM_IMUT1_ACC3_X" : -0.514242,
            "SIM_IMUT1_ACC3_Y" : 0.862218,
            "SIM_IMUT1_ACC3_Z" : -234.000000,
            "SIM_IMUT1_GYR1_X" : -5122.513817,
            "SIM_IMUT1_GYR1_Y" : -3250.470428,
            "SIM_IMUT1_GYR1_Z" : -2136.346676,
            "SIM_IMUT1_GYR2_X" : 30.720505,
            "SIM_IMUT1_GYR2_Y" : 17.778447,
            "SIM_IMUT1_GYR2_Z" : 0.765997,
            "SIM_IMUT1_GYR3_X" : -0.003572,
            "SIM_IMUT1_GYR3_Y" : 0.036346,
            "SIM_IMUT1_GYR3_Z" : 0.015457,
            "SIM_IMUT1_TMAX"   : 70.0,
            "SIM_IMUT1_TMIN"   : -20.000000,
            "SIM_IMUT2_ENABLE" : 1,
            "SIM_IMUT2_ACC1_X" : -160000.000000,
            "SIM_IMUT2_ACC1_Y" : 198730.000000,
            "SIM_IMUT2_ACC1_Z" : 27812.000000,
            "SIM_IMUT2_ACC2_X" : 30.658159,
            "SIM_IMUT2_ACC2_Y" : 32.085022,
            "SIM_IMUT2_ACC2_Z" : 1572.000000,
            "SIM_IMUT2_ACC3_X" : 0.102912,
            "SIM_IMUT2_ACC3_Y" : 0.229734,
            "SIM_IMUT2_ACC3_Z" : 172.000000,
            "SIM_IMUT2_GYR1_X" : 3173.925644,
            "SIM_IMUT2_GYR1_Y" : -2368.312836,
            "SIM_IMUT2_GYR1_Z" : -1796.497177,
            "SIM_IMUT2_GYR2_X" : 13.029696,
            "SIM_IMUT2_GYR2_Y" : -10.349280,
            "SIM_IMUT2_GYR2_Z" : -15.082653,
            "SIM_IMUT2_GYR3_X" : 0.004831,
            "SIM_IMUT2_GYR3_Y" : -0.020528,
            "SIM_IMUT2_GYR3_Z" : 0.009469,
            "SIM_IMUT2_TMAX"   : 70.000000,
            "SIM_IMUT2_TMIN"   : -20.000000,
            "SIM_IMUT_END"     : 45.000000,
            "SIM_IMUT_START"   : 3.000000,
            "SIM_IMUT_TCONST"  : 75.000000,
            "SIM_DRIFT_SPEED"  : 0,
            "INS_GYR_CAL"      : 0,
        })

        self.set_parameter("SIM_IMUT_FIXED", 12)
        self.progress("Running accel cal")
        self.run_cmd(
            mavutil.mavlink.MAV_CMD_PREFLIGHT_CALIBRATION,
            p5=4,
            timeout=5,
        )
        self.progress("Running gyro cal")
        self.run_cmd(
            mavutil.mavlink.MAV_CMD_PREFLIGHT_CALIBRATION,
            p5=1,
            timeout=5,
        )
        self.set_parameters({
            "SIM_IMUT_FIXED": 0,
            "INS_TCAL1_ENABLE": 2,
            "INS_TCAL1_TMAX": 42,
            "INS_TCAL2_ENABLE": 2,
            "INS_TCAL2_TMAX": 42,
            "SIM_SPEEDUP": 200,
        })
        self.set_parameter("LOG_DISARMED", 1)
        self.reboot_sitl()

        self.progress("Waiting for IMU temperature")
        self.assert_reach_imu_temperature(43, timeout=600)

        if self.get_parameter("INS_TCAL1_ENABLE") != 1.0:
            raise NotAchievedException("TCAL1 did not complete")
        if self.get_parameter("INS_TCAL2_ENABLE") != 1.0:
            raise NotAchievedException("TCAL2 did not complete")

        self.progress("Logging with calibration enabled")
        self.reboot_sitl()

        self.assert_reach_imu_temperature(43, timeout=600)

        self.progress("Testing with compensation enabled")

        test_temperatures = range(10, 45, 5)
        corrected = {}
        uncorrected = {}

        for temp in test_temperatures:
            self.progress("Testing temperature %.1f" % temp)
            self.set_parameter("SIM_IMUT_FIXED", temp)
            self.delay_sim_time(2, reason="temperature to stabilise")
            for msg in ['RAW_IMU', 'SCALED_IMU2']:
                m = self.assert_receive_message(msg, timeout=2)
                temperature = m.temperature*0.01

                if abs(temperature - temp) > 0.2:
                    raise NotAchievedException("incorrect %s temperature %.1f should be %.1f" % (msg, temperature, temp))

                accel = self.get_accelvec(m)
                gyro = self.get_gyrovec(m)
                accel2 = accel + Vector3(0, 0, 9.81)

                corrected[temperature] = (accel2, gyro)

        self.progress("Testing with compensation disabled")
        self.set_parameters({
            "INS_TCAL1_ENABLE": 0,
            "INS_TCAL2_ENABLE": 0,
        })

        gyro_threshold = 0.2
        accel_threshold = 0.2

        for temp in test_temperatures:
            self.progress("Testing temperature %.1f" % temp)
            self.set_parameter("SIM_IMUT_FIXED", temp)
            self.wait_heartbeat()
            self.wait_heartbeat()
            for msg in ['RAW_IMU', 'SCALED_IMU2']:
                m = self.assert_receive_message(msg, timeout=2)
                temperature = m.temperature*0.01

                if abs(temperature - temp) > 0.2:
                    raise NotAchievedException("incorrect %s temperature %.1f should be %.1f" % (msg, temperature, temp))

                accel = self.get_accelvec(m)
                gyro = self.get_gyrovec(m)

                accel2 = accel + Vector3(0, 0, 9.81)
                uncorrected[temperature] = (accel2, gyro)

        for temp in test_temperatures:
            (accel, gyro) = corrected[temp]
            self.progress("Corrected gyro at %.1f %s" % (temp, gyro))
            self.progress("Corrected accel at %.1f %s" % (temp, accel))

        for temp in test_temperatures:
            (accel, gyro) = uncorrected[temp]
            self.progress("Uncorrected gyro at %.1f %s" % (temp, gyro))
            self.progress("Uncorrected accel at %.1f %s" % (temp, accel))

        bad_value = False
        for temp in test_temperatures:
            (accel, gyro) = corrected[temp]
            if gyro.length() > gyro_threshold:
                raise NotAchievedException("incorrect corrected at %.1f gyro %s" % (temp, gyro))

            if accel.length() > accel_threshold:
                raise NotAchievedException("incorrect corrected at %.1f accel %s" % (temp, accel))

            (accel, gyro) = uncorrected[temp]
            if gyro.length() > gyro_threshold*2:
                bad_value = True

            if accel.length() > accel_threshold*2:
                bad_value = True

        if not bad_value:
            raise NotAchievedException("uncompensated IMUs did not vary enough")

        # the above tests change the internal persistent state of the
        # vehicle in ways that autotest doesn't track (magically set
        # parameters).  So wipe the vehicle's eeprom:
        self.reset_SITL_commandline()

    def EKFlaneswitch(self):
        '''Test EKF3 Affinity and Lane Switching'''

        # new lane switch available only with EK3
        self.set_parameters({
            "EK3_ENABLE": 1,
            "EK2_ENABLE": 0,
            "AHRS_EKF_TYPE": 3,
            "EK3_AFFINITY": 15, # enable affinity for all sensors
            "EK3_IMU_MASK": 3, # use only 2 IMUs
            "GPS2_TYPE": 1,
            "SIM_GPS2_ENABLE": 1,
            "SIM_BARO_COUNT": 2,
            "SIM_BAR2_DISABLE": 0,
            "ARSPD2_TYPE": 2,
            "ARSPD2_USE": 1,
            "ARSPD2_PIN": 2,
        })

        # some parameters need reboot to take effect
        self.reboot_sitl()

        self.lane_switches = []

        # add an EKF lane switch hook
        def statustext_hook(mav, message):
            if message.get_type() != 'STATUSTEXT':
                return
            # example msg: EKF3 lane switch 1
            if not message.text.startswith("EKF3 lane switch "):
                return
            newlane = int(message.text[-1])
            self.lane_switches.append(newlane)
        self.install_message_hook_context(statustext_hook)

        # get flying
        self.takeoff(alt=50)
        self.change_mode('CIRCLE')

        ###################################################################
        self.progress("Checking EKF3 Lane Switching trigger from all sensors")
        ###################################################################
        self.start_subtest("ACCELEROMETER: Change z-axis offset")
        # create an accelerometer error by changing the Z-axis offset
        self.context_collect("STATUSTEXT")
        old_parameter = self.get_parameter("INS_ACCOFFS_Z")
        self.wait_statustext(
            text="EKF3 lane switch",
            timeout=30,
            the_function=self.set_parameter("INS_ACCOFFS_Z", old_parameter + 5),
            check_context=True)
        if self.lane_switches != [1]:
            raise NotAchievedException("Expected lane switch 1, got %s" % str(self.lane_switches[-1]))
        # Cleanup
        self.set_parameter("INS_ACCOFFS_Z", old_parameter)
        self.context_clear_collection("STATUSTEXT")
        self.wait_heading(0, accuracy=10, timeout=60)
        self.wait_heading(180, accuracy=10, timeout=60)
        ###################################################################
        self.start_subtest("BAROMETER: Freeze to last measured value")
        self.context_collect("STATUSTEXT")
        # create a barometer error by inhibiting any pressure change while changing altitude
        old_parameter = self.get_parameter("SIM_BAR2_FREEZE")
        self.set_parameter("SIM_BAR2_FREEZE", 1)
        self.wait_statustext(
            text="EKF3 lane switch",
            timeout=30,
            the_function=lambda: self.set_rc(2, 2000),
            check_context=True)
        if self.lane_switches != [1, 0]:
            raise NotAchievedException("Expected lane switch 0, got %s" % str(self.lane_switches[-1]))
        # Cleanup
        self.set_rc(2, 1500)
        self.set_parameter("SIM_BAR2_FREEZE", old_parameter)
        self.context_clear_collection("STATUSTEXT")
        self.wait_heading(0, accuracy=10, timeout=60)
        self.wait_heading(180, accuracy=10, timeout=60)
        ###################################################################
        self.start_subtest("GPS: Apply GPS Velocity Error in NED")
        self.context_push()
        self.context_collect("STATUSTEXT")

        # create a GPS velocity error by adding a random 2m/s
        # noise on each axis
        def sim_gps_verr():
            self.set_parameters({
                "SIM_GPS1_VERR_X": self.get_parameter("SIM_GPS1_VERR_X") + 2,
                "SIM_GPS1_VERR_Y": self.get_parameter("SIM_GPS1_VERR_Y") + 2,
                "SIM_GPS1_VERR_Z": self.get_parameter("SIM_GPS1_VERR_Z") + 2,
            })
        self.wait_statustext(text="EKF3 lane switch", timeout=30, the_function=sim_gps_verr, check_context=True)
        if self.lane_switches != [1, 0, 1]:
            raise NotAchievedException("Expected lane switch 1, got %s" % str(self.lane_switches[-1]))
        # Cleanup
        self.context_pop()
        self.context_clear_collection("STATUSTEXT")
        self.wait_heading(0, accuracy=10, timeout=60)
        self.wait_heading(180, accuracy=10, timeout=60)
        ###################################################################
        self.start_subtest("MAGNETOMETER: Change X-Axis Offset")
        self.context_collect("STATUSTEXT")
        # create a magnetometer error by changing the X-axis offset
        old_parameter = self.get_parameter("SIM_MAG2_OFS_X")
        self.wait_statustext(
            text="EKF3 lane switch",
            timeout=30,
            the_function=self.set_parameter("SIM_MAG2_OFS_X", old_parameter + 150),
            check_context=True)
        if self.lane_switches != [1, 0, 1, 0]:
            raise NotAchievedException("Expected lane switch 0, got %s" % str(self.lane_switches[-1]))
        # Cleanup
        self.set_parameter("SIM_MAG2_OFS_X", old_parameter)
        self.context_clear_collection("STATUSTEXT")
        self.wait_heading(0, accuracy=10, timeout=60)
        self.wait_heading(180, accuracy=10, timeout=60)
        ###################################################################
        self.start_subtest("AIRSPEED: Fail to constant value")
        self.context_push()
        self.context_collect("STATUSTEXT")

        old_parameter = self.get_parameter("SIM_ARSPD_FAIL")

        def fail_speed():
            self.change_mode("GUIDED")
            loc = self.get_location()
            self.run_cmd_int(
                mavutil.mavlink.MAV_CMD_DO_REPOSITION,
                p5=int(loc.lat * 1e7),
                p6=int(loc.lng * 1e7),
                p7=50,    # alt
                frame=mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
            )
            self.delay_sim_time(5, reason="position to reach")
            # create an airspeed sensor error by freezing to the
            # current airspeed then changing the airspeed demand
            # to a higher value and waiting for the TECS speed
            # loop to diverge
            m = self.assert_receive_message('VFR_HUD')
            self.set_parameter("SIM_ARSPD_FAIL", m.airspeed)
            self.run_cmd(
                mavutil.mavlink.MAV_CMD_DO_CHANGE_SPEED,
                p1=0, # airspeed
                p2=30,
                p3=-1, # throttle / no change
                p4=0, # absolute values
            )
        # inject the failure first, then wait: with the setup running
        # inside the wait (the_function), its reposition, 5s settle and
        # parameter roundtrips were billed against the 30s switch
        # budget - and on a loaded machine that left too little time
        # for TECS to diverge and the lane switch to trigger.  The
        # statustext collection is active throughout, so a switch
        # arriving during setup is still caught.
        fail_speed()
        self.wait_statustext(text="EKF3 lane switch", timeout=45, check_context=True)
        if self.lane_switches != [1, 0, 1, 0, 1]:
            raise NotAchievedException("Expected lane switch 1, got %s" % str(self.lane_switches[-1]))
        # Cleanup
        self.set_parameter("SIM_ARSPD_FAIL", old_parameter)
        self.change_mode('CIRCLE')
        self.context_pop()
        self.context_clear_collection("STATUSTEXT")
        self.wait_heading(0, accuracy=10, timeout=60)
        self.wait_heading(180, accuracy=10, timeout=60)
        ###################################################################
        self.progress("GYROSCOPE: Change Y-Axis Offset")
        self.context_collect("STATUSTEXT")
        # create a gyroscope error by changing the Y-axis offset
        old_parameter = self.get_parameter("INS_GYR2OFFS_Y")
        self.wait_statustext(
            text="EKF3 lane switch",
            timeout=30,
            the_function=self.set_parameter("INS_GYR2OFFS_Y", old_parameter + 1),
            check_context=True)
        if self.lane_switches != [1, 0, 1, 0, 1, 0]:
            raise NotAchievedException("Expected lane switch 0, got %s" % str(self.lane_switches[-1]))
        # Cleanup
        self.set_parameter("INS_GYR2OFFS_Y", old_parameter)
        self.context_clear_collection("STATUSTEXT")
        ###################################################################

        self.disarm_vehicle(force=True)

    def _EKF3AirspeedAffinity(self, force_dcm=False):
        '''shared body for EKF3AirspeedAffinity and
        EKF3AirspeedAffinityDCM; see those for what is asserted'''
        self.set_parameters({
            "EK3_ENABLE": 1,
            "EK2_ENABLE": 0,
            "AHRS_EKF_TYPE": 3,
            "EK3_AFFINITY": 8,  # airspeed affinity only
            "EK3_IMU_MASK": 3,  # two IMUs, so two cores
            "ARSPD2_TYPE": 2,
            "ARSPD2_USE": 1,
            "ARSPD2_PIN": 2,
            # the airspeed library's own failure handling would, with
            # EKF3 active, disable a sensor the EKF keeps rejecting
            # after a few seconds and move ARSPD_PRIMARY off it, at
            # which point both cores fall back to the same sensor and
            # there is no affinity left to test.  This test is about
            # the EKF's per-core behaviour, so turn that off:
            "ARSPD_OPTIONS": 0,
        })
        self.reboot_sitl()

        # AIRSPEED.flags bit 1 is AIRSPEED_SENSOR_USING, set on the
        # sensor the AHRS is taking its airspeed from; with affinity
        # that is the sensor selected by the EKF3 primary core.
        AIRSPEED_SENSOR_USING = 2

        def wait_airspeed_condition(description, condition, minimum_duration=0, timeout=30):
            '''wait for condition(sensor1_msg, sensor2_msg) to hold
            continuously for minimum_duration seconds of sim time,
            sampling a fresh AIRSPEED message from each sensor each
            time'''
            self.progress("Waiting for %s" % description)
            tstart = self.get_sim_time()
            pass_start = None
            while True:
                now = self.get_sim_time_cached()
                if now - tstart > timeout:
                    raise NotAchievedException("Did not get %s" % description)
                a0 = self.assert_receive_message('AIRSPEED', instance=0)
                a1 = self.assert_receive_message('AIRSPEED', instance=1)
                if not condition(a0, a1):
                    pass_start = None
                    continue
                if pass_start is None:
                    pass_start = now
                if now - pass_start >= minimum_duration:
                    return

        def wait_ahrs_using_airspeed_sensor(instance, minimum_duration=0):
            '''wait for the AHRS to be using airspeed sensor instance and
            not the other one, both holding for minimum_duration'''
            flags = [0, 0]
            flags[instance] = AIRSPEED_SENSOR_USING
            wait_airspeed_condition(
                "AHRS using airspeed sensor %u only" % (instance+1),
                lambda a0, a1: a0.flags == flags[0] and a1.flags == flags[1],
                minimum_duration=minimum_duration)

        def wait_airspeed_sensors_agree(minimum_duration):
            '''wait for the two airspeed sensors to read within 1m/s of
            each other for minimum_duration seconds'''
            wait_airspeed_condition(
                "airspeed sensors agreeing",
                lambda a0, a1: abs(a0.airspeed - a1.airspeed) <= 1,
                minimum_duration=minimum_duration,
                timeout=60)

        def fail_airspeed_sensor(instance, error=10):
            '''freeze airspeed sensor instance at error m/s above the
            reading of the other, healthy, sensor'''
            good = self.assert_receive_message('AIRSPEED', instance=1-instance)
            name = "SIM_ARSPD_FAIL" if instance == 0 else "SIM_ARSPD2_FAIL"
            self.set_parameter(name, good.airspeed + error)

        def restore_airspeed_sensor(instance):
            name = "SIM_ARSPD_FAIL" if instance == 0 else "SIM_ARSPD2_FAIL"
            self.set_parameter(name, 0)

        self.context_collect("STATUSTEXT")

        try:
            self.takeoff(alt=50)
            self.change_mode('CIRCLE')
            if force_dcm:
                # the AHRS reports the sensor its *active* backend
                # consumes.  EKF3 keeps running and lane-switching while
                # DCM is active, but DCM has no per-core selection, so the
                # AHRS must stay on ARSPD_PRIMARY (sensor 1) throughout:
                self.start_subtest("Force DCM as the active AHRS; EKF3 keeps running")
                self.set_parameter("AHRS_EKF_TYPE", 0)
                self.wait_statustext("DCM active", timeout=10, check_context=True)
            t_start = self.get_sim_time()

            self.start_subtest("Both sensors healthy: core 0 is primary and the AHRS uses sensor 1")
            wait_airspeed_sensors_agree(minimum_duration=5)
            wait_ahrs_using_airspeed_sensor(0)

            # (fault start, fault end, faulty core) for the log checks:
            fault_windows = []

            for (faulty, healthy) in [(0, 1), (1, 0)]:
                self.start_subtest("Fail airspeed sensor %u: lane moves to core %u" %
                                   (faulty+1, healthy))
                self.context_clear_collection("STATUSTEXT")
                t_fault = self.get_sim_time()
                fail_airspeed_sensor(faulty)
                # a 10m/s step is rejected outright, so the switch follows
                # within a few filter updates (observed 0.1-0.2s); 5s
                # leaves a wide margin while still catching a regression
                # to the slow error-score path
                self.wait_statustext("EKF3 lane switch %u" % healthy, timeout=5, check_context=True)
                self.context_clear_collection("STATUSTEXT")
                # with EKF3 active the AHRS follows the new primary core's
                # sensor; with DCM active it stays on ARSPD_PRIMARY.  Hold
                # the fault so the lane must stay with the healthy core and
                # the log has a decent window to check; longer than the 5s
                # the EKF takes to declare an airspeed timeout, so the
                # healthy core silently ceasing to fuse would show up in
                # the log:
                ahrs_sensor = 0 if force_dcm else healthy
                wait_ahrs_using_airspeed_sensor(ahrs_sensor, minimum_duration=8)
                t_restore = self.get_sim_time()
                restore_airspeed_sensor(faulty)
                fault_windows.append((t_fault, t_restore, faulty))

                self.start_subtest("Sensor %u restored: lane stays with core %u" % (faulty+1, healthy))
                # 15s of agreement comfortably exceeds the 10s a core must
                # have been off-primary before it can be selected again,
                # so a spurious switch back would be seen here:
                wait_airspeed_sensors_agree(minimum_duration=15)
                if self.statustext_in_collections("EKF3 lane switch"):
                    raise NotAchievedException("Unexpected lane switch after sensor restored")
                wait_ahrs_using_airspeed_sensor(ahrs_sensor)

            t_end = self.get_sim_time()
        except Exception:
            # get the vehicle on the ground so the framework can
            # reboot it during context cleanup:
            self.disarm_vehicle(force=True)
            raise
        self.disarm_vehicle(force=True)

        self.start_subtest("Check onboard log for per-core airspeed selection and fusion")
        dfreader = self.dfreader_for_current_onboard_log()
        # per-core count of XKFS samples seen, and the set of the
        # non-airspeed selection indexes each core used; these must be
        # constant and identical across cores as only airspeed affinity
        # is on:
        xkfs_count = {0: 0, 1: 0}
        other_selections = {0: set(), 1: set()}
        # per-window, per-core peak airspeed innovation (XKF3.IVT, m/s)
        # and count of samples failing the innovation gate (XKF4.SVT
        # is sqrt of the airspeed innovation test ratio):
        peak_innov = [{0: 0.0, 1: 0.0} for _ in fault_windows]
        rejected = [{0: 0, 1: 0} for _ in fault_windows]
        xkf4_count = [{0: 0, 1: 0} for _ in fault_windows]
        # XKF4.TS bit 4 is the airspeed timeout: 5s without a sample
        # passing the innovation gate
        timed_out = [{0: False, 1: False} for _ in fault_windows]
        while True:
            m = dfreader.recv_match(type=['XKFS', 'XKF3', 'XKF4'])
            if m is None:
                break
            t = m.TimeUS * 1e-6
            if t < t_start or t > t_end:
                continue
            if m.get_type() == 'XKFS':
                if m.AI != m.C:
                    raise NotAchievedException(
                        "Core %u selected airspeed sensor %u at t=%.1f, expected %u" %
                        (m.C, m.AI, t, m.C))
                xkfs_count[m.C] += 1
                other_selections[m.C].add((m.MI, m.BI, m.GI))
                continue
            for (i, (t_fault, t_restore, faulty)) in enumerate(fault_windows):
                if t < t_fault or t > t_restore:
                    continue
                if m.get_type() == 'XKF3':
                    peak_innov[i][m.C] = max(peak_innov[i][m.C], abs(m.IVT))
                    continue
                xkf4_count[i][m.C] += 1
                if m.SVT >= 1.0:
                    rejected[i][m.C] += 1
                if m.TS & (1 << 4):
                    timed_out[i][m.C] = True

        for core in (0, 1):
            if xkfs_count[core] == 0:
                raise NotAchievedException("No XKFS sensor-selection samples for core %u" % core)
            if len(other_selections[core]) != 1:
                raise NotAchievedException(
                    "Core %u changed compass/baro/GPS selection during the test (%s)" %
                    (core, other_selections[core]))
        if other_selections[0] != other_selections[1]:
            raise NotAchievedException(
                "Compass/baro/GPS selection differs between cores (%s vs %s)" %
                (other_selections[0], other_selections[1]))

        for (i, (t_fault, t_restore, faulty)) in enumerate(fault_windows):
            healthy = 1 - faulty
            self.progress("Fault window %u (sensor %u failed): "
                          "peak innovation core0=%.1f core1=%.1f rejected core0=%u/%u core1=%u/%u" %
                          (i, faulty+1, peak_innov[i][0], peak_innov[i][1],
                           rejected[i][0], xkf4_count[i][0], rejected[i][1], xkf4_count[i][1]))
            if peak_innov[i][faulty] < 5:
                raise NotAchievedException(
                    "Core %u did not see the fault on its sensor (peak innovation %.1f)" %
                    (faulty, peak_innov[i][faulty]))
            # the faulty core must keep reading and gating its own sensor
            # for the whole hold, not just see it once: XKF4 is logged
            # every filter update, so most samples must show rejection
            if rejected[i][faulty] < xkf4_count[i][faulty] / 2:
                raise NotAchievedException(
                    "Core %u rejected only %u of %u samples from its faulty sensor" %
                    (faulty, rejected[i][faulty], xkf4_count[i][faulty]))
            if xkf4_count[i][healthy] == 0:
                raise NotAchievedException("No XKF4 samples for healthy core %u in fault window" % healthy)
            if peak_innov[i][healthy] > 2.5:
                raise NotAchievedException(
                    "Core %u fusing the healthy sensor was disturbed (peak innovation %.1f)" %
                    (healthy, peak_innov[i][healthy]))
            if rejected[i][healthy] != 0:
                raise NotAchievedException(
                    "Core %u rejected %u healthy airspeed samples" %
                    (healthy, rejected[i][healthy]))
            if timed_out[i][healthy]:
                raise NotAchievedException(
                    "Core %u stopped fusing its healthy airspeed sensor" % healthy)

    def EKF3AirspeedAffinity(self):
        '''Test EKF3 airspeed affinity: each core fuses its own airspeed
        sensor, a fault on either sensor moves the primary lane to the
        core fusing the healthy sensor, the AHRS follows the primary
        core's selection, and the other affinity bits are unaffected'''
        self._EKF3AirspeedAffinity()

    def EKF3AirspeedAffinityDCM(self):
        '''EKF3AirspeedAffinity with DCM forced as the active AHRS after
        takeoff: EKF3 still lane-switches on its own sensors but the
        AHRS keeps reporting ARSPD_PRIMARY in use, as its active backend
        has no per-core selection'''
        self._EKF3AirspeedAffinity(force_dcm=True)

    def AHRSActiveAirspeedIndex(self):
        '''every AHRS backend reports which airspeed sensor it is taking
        its airspeed from, and that follows ARSPD_PRIMARY.  Each backend
        fills in that index itself, and one which forgets is
        indistinguishable from one reporting the first sensor at the
        default ARSPD_PRIMARY, so the second sensor is made primary here'''
        # AIRSPEED.flags bit 1 is AIRSPEED_SENSOR_USING, set on the
        # sensor the AHRS is taking its airspeed from:
        AIRSPEED_SENSOR_USING = 2

        # bring up a VectorNav external AHRS on serial4 so that
        # AHRS_EKF_TYPE=11 (External) is a valid selection, and enable
        # EKF2 so that it too has a running backend:
        self.customise_SITL_commandline(["--serial4=sim:VectorNav"])
        self.set_parameters({
            "EAHRS_TYPE": 1,            # VectorNav
            "SERIAL4_PROTOCOL": 36,
            "SERIAL4_BAUD": 230400,
            "EK2_ENABLE": 1,
            "EK3_ENABLE": 1,
            "AHRS_EKF_TYPE": 3,
            "ARSPD2_TYPE": 2,
            "ARSPD2_USE": 1,
            "ARSPD2_PIN": 2,
        })
        self.context_collect("STATUSTEXT")
        self.reboot_sitl()

        def wait_ahrs_using_airspeed_sensor(instance, minimum_duration=2, timeout=30):
            '''wait for the AIRSPEED messages from both sensors to show
            the AHRS using sensor instance and not the other one,
            continuously for minimum_duration seconds'''
            description = "AHRS using airspeed sensor %u only" % (instance+1)
            self.progress("Waiting for %s" % description)
            flags = [0, 0]
            flags[instance] = AIRSPEED_SENSOR_USING
            tstart = self.get_sim_time()
            pass_start = None
            while True:
                now = self.get_sim_time_cached()
                if now - tstart > timeout:
                    raise NotAchievedException("Did not get %s" % description)
                a0 = self.assert_receive_message('AIRSPEED', instance=0)
                a1 = self.assert_receive_message('AIRSPEED', instance=1)
                if a0.flags != flags[0] or a1.flags != flags[1]:
                    pass_start = None
                    continue
                if pass_start is None:
                    pass_start = now
                if now - pass_start >= minimum_duration:
                    return

        def last_announced_backend():
            '''the backend named by the most recent "AHRS: <name> active"
            statustext, or None if none has been collected'''
            ret = None
            for m in self.context_collection("STATUSTEXT"):
                match = re.match(r"AHRS: (\S+) active", m.text)
                if match is not None:
                    ret = match.group(1)
            return ret

        # EKF3 is the boot selection, announced during boot; it comes
        # round again last so that it too is checked after a change of
        # backend, where only a fresh announcement will do:
        for (ahrs_type, shortname) in [
                (3, "EKF3"),
                (0, "DCM"),
                (2, "EKF2"),
                (10, "SIM"),
                (11, "External"),
                (3, "EKF3"),
        ]:
            self.start_subtest("%s (AHRS_EKF_TYPE=%u) reports the sensor it uses" %
                               (shortname, ahrs_type))
            self.set_parameter("AHRS_EKF_TYPE", ahrs_type)
            self.wait_statustext("AHRS: %s active" % shortname, timeout=60, check_context=True)
            # ARSPD_PRIMARY=1 selects the second sensor, 0 the first.
            # Start and end on the second sensor so a backend reporting
            # a constant zero is caught whether or not it has been
            # updated in the meantime:
            for primary in 1, 0, 1:
                self.set_parameter("ARSPD_PRIMARY", primary)
                wait_ahrs_using_airspeed_sensor(primary)
            # the flags must have come from the backend under test, not
            # from a fallback to DCM in the meantime:
            announced = last_announced_backend()
            if announced != shortname:
                raise NotAchievedException(
                    "Active backend is %s, expected %s" % (announced, shortname))
            # announcements from this stage are not evidence for the next:
            self.context_clear_collection("STATUSTEXT")

    def SyntheticAirspeedNoSensor(self):
        '''with no usable airspeed sensor and EKF3 active, the airspeed
        estimate is EKF3's own synthetic value (derived from its velocity
        and wind estimates), logged as EKF3_SYNTHETIC and not the DCM
        backend's DCM_SYNTHETIC, while remaining a plausible airspeed'''
        # CTUN.AsT values (AirspeedEstimateType):
        NO_NEW_ESTIMATE = 0
        DCM_SYNTHETIC = 2
        EKF3_SYNTHETIC = 3
        self.set_parameters({
            "ARSPD_USE": 0,        # do not consume the airspeed sensor
            "AHRS_EKF_TYPE": 3,
            "SIM_WIND_SPD": 6,
            "SIM_WIND_DIR": 45,
        })
        self.reboot_sitl()
        self.wait_ready_to_arm()
        self.takeoff(70)  # default sim wind ramps up to 60m
        self.change_mode('LOITER')

        # hold a plausible airspeed for a good window: this keeps the plane
        # flying and bounds the window for the log check below.  wait_airspeed()
        # reads VFR_HUD (the live pitot), so it does not itself prove the
        # synthetic value is used - the CTUN.AsT/As log check below does, and in
        # flight the speed scaler consumes the AHRS (synthetic) estimate:
        t_start = self.get_sim_time()
        self.wait_airspeed(8, 35, minimum_duration=20, timeout=120)
        t_end = self.get_sim_time()
        self.fly_home_land_and_disarm()

        # over that window CTUN.AsT must be EKF3's own synthetic (a
        # transient NO_NEW_ESTIMATE before the estimate settles is
        # tolerated).  It must never be DCM_SYNTHETIC: that would mean
        # EKF3 fell back to the DCM backend's estimate, and with the
        # sensor disabled it must never be AIRSPEED_SENSOR either.  The
        # AHRS may briefly fall back to DCM itself (e.g. on an EKF3 fault),
        # where DCM_SYNTHETIC is correct, so skip the DCM-active cycles:
        self.progress("Checking logged airspeed estimate type")
        dfreader = self.dfreader_for_current_onboard_log()
        seen = set()
        count = 0
        dcm_active = False
        dcm_count = 0
        synthetic_values = []
        while True:
            m = dfreader.recv_match(type=['MSG', 'CTUN'])
            if m is None:
                break
            if m.get_type() == 'MSG':
                if m.Message == "AHRS: DCM active":
                    dcm_active = True
                elif m.Message.startswith("AHRS: ") and m.Message.endswith(" active"):
                    dcm_active = False
                continue
            t = m.TimeUS * 1e-6
            if t < t_start or t > t_end:
                continue
            if dcm_active:
                dcm_count += 1
                continue
            seen.add(m.AsT)
            if m.AsT == EKF3_SYNTHETIC:
                synthetic_values.append(m.As)
            count += 1
        self.progress("Skipped %u DCM-active CTUN samples" % dcm_count)
        if count == 0:
            raise NotAchievedException("No CTUN messages found in the cruise window")
        if DCM_SYNTHETIC in seen:
            raise NotAchievedException(
                "EKF3 borrowed the DCM synthetic airspeed (saw AsT=DCM_SYNTHETIC)")
        if EKF3_SYNTHETIC not in seen:
            raise NotAchievedException(
                "EKF3 never produced its own synthetic airspeed (AsT values seen: %s)" %
                sorted(seen))
        unexpected = seen - {NO_NEW_ESTIMATE, EKF3_SYNTHETIC}
        if unexpected:
            raise NotAchievedException(
                "Unexpected airspeed estimate type(s) with the sensor disabled "
                "and EKF3 active: %s" % sorted(unexpected))
        # CTUN.As is the AHRS airspeed estimate (EAS).  VFR_HUD still reports the
        # live pitot even with ARSPD_USE=0, so check the logged estimate itself
        # is a plausible airspeed on the EKF3_SYNTHETIC cycles - i.e. the plane
        # really flew on EKF3's own synthetic value.  Use the median, which
        # ignores the brief overshoot while the wind estimate is still settling:
        median_synthetic = sorted(synthetic_values)[len(synthetic_values) // 2]
        if median_synthetic < 8 or median_synthetic > 45:
            raise NotAchievedException(
                "EKF3 synthetic airspeed implausible: median %.1f over %u samples (range [%.1f, %.1f])" %
                (median_synthetic, len(synthetic_values), min(synthetic_values), max(synthetic_values)))

    def DCMFallbackAirspeedSensor(self):
        '''when the AHRS falls back to DCM, DCM takes its airspeed from a
        healthy, in-use airspeed sensor even if the EKF3 it fell back
        from is rejecting that sensor: the EKF3 airspeed-rejection veto
        belongs to the EKF3 backend, not to DCM'''
        # CTUN.AsT values (AirspeedEstimateType):
        AIRSPEED_SENSOR = 1
        # NavFilterStatusBit values in XKF4.SS:
        REJECTING_AIRSPEED = 1 << 17
        DEAD_RECKONING = 1 << 18
        self.set_parameters({
            "AHRS_EKF_TYPE": 3,
            "EK3_IMU_MASK": 1,  # a single core, so XKF4 C=0 is the primary
            # stop the airspeed library itself disabling the sensor EKF3
            # rejects; this test is about the AHRS veto:
            "ARSPD_OPTIONS": 0,
        })
        self.reboot_sitl()
        self.wait_ready_to_arm()
        self.takeoff(50)
        self.change_mode('CIRCLE')

        AIRSPEED_SENSOR_UNHEALTHY = 1
        AIRSPEED_SENSOR_USING = 2

        def wait_ekf3_rejecting_airspeed():
            '''with the sensor healthy and in use, the AHRS stops
            reporting it as in use exactly when the EKF3 veto applies'''
            self.progress("Waiting for EKF3 to be rejecting the airspeed sensor")
            tstart = self.get_sim_time()
            rejecting_start = None
            while True:
                now = self.get_sim_time_cached()
                if now - tstart > 60:
                    raise NotAchievedException("EKF3 did not reject the airspeed sensor")
                a = self.assert_receive_message('AIRSPEED', instance=0)
                if a.flags & (AIRSPEED_SENSOR_UNHEALTHY | AIRSPEED_SENSOR_USING):
                    rejecting_start = None
                    continue
                if rejecting_start is None:
                    rejecting_start = now
                if now - rejecting_start >= 5:
                    return

        def vetoed_dcm_airspeed_types():
            '''return CTUN.AsT on the cycles logged so far where DCM is
            active and EKF3 is rejecting airspeed while not dead
            reckoning (the base veto condition)'''
            dfreader = self.dfreader_for_current_onboard_log()
            dcm_active = False
            ekf3_status = None
            ret = []
            while True:
                m = dfreader.recv_match(type=['MSG', 'XKF4', 'CTUN'])
                if m is None:
                    break
                mtype = m.get_type()
                if mtype == 'MSG':
                    if m.Message == "AHRS: DCM active":
                        dcm_active = True
                    elif m.Message.startswith("AHRS: ") and m.Message.endswith(" active"):
                        dcm_active = False
                    continue
                if mtype == 'XKF4':
                    if m.C == 0:
                        ekf3_status = m.SS
                    continue
                if not dcm_active or ekf3_status is None:
                    continue
                if (ekf3_status & REJECTING_AIRSPEED) and not (ekf3_status & DEAD_RECKONING):
                    ret.append(m.AsT)
            return ret

        # AP_AHRS only announces backend changes, so track the latest
        # one rather than searching for a matching statustext:
        active_backend = ["EKF3"]

        def record_active_backend(mav, m):
            if m.get_type() != 'STATUSTEXT':
                return
            if m.text.startswith("AHRS: ") and m.text.endswith(" active"):
                active_backend[0] = m.text[len("AHRS: "):-len(" active")]

        def wait_active_backend(name, minimum_duration=0, timeout=60):
            self.progress("Waiting for %s to be the active AHRS backend" % name)
            tstart = self.get_sim_time()
            pass_start = None
            while True:
                now = self.get_sim_time_cached()
                if now - tstart > timeout:
                    raise NotAchievedException(
                        "%s did not become the active AHRS backend (latest: %s)" %
                        (name, active_backend[0]))
                self.assert_receive_message('HEARTBEAT')
                if active_backend[0] != name:
                    pass_start = None
                    continue
                if pass_start is None:
                    pass_start = now
                if now - pass_start >= minimum_duration:
                    return

        self.context_push()
        self.install_message_hook_context(record_active_backend)
        try:
            self.start_subtest("Freeze the airspeed sensor low so EKF3 rejects it")
            # a low reading makes TECS add throttle rather than stall
            # the plane when DCM uses the sensor below:
            m = self.assert_receive_message('VFR_HUD')
            self.set_parameter("SIM_ARSPD_FAIL", max(m.airspeed - 8, 5))

            # EKF3 force-fuses airspeed once both its airspeed and
            # position have timed out, so after the GPS upset its
            # rejection comes and goes and may not overlap DCM being
            # active; retry the upset until the log shows they did:
            vetoed_types = []
            for attempt in range(3):
                wait_ekf3_rejecting_airspeed()
                self.start_subtest("Upset the EKF's GPS fusion to force a DCM fallback (attempt %u)" %
                                   (attempt+1))
                self.set_parameters({
                    "EK3_POS_I_GATE": 0,
                    "SIM_GPS1_HZ": 1,
                    "SIM_GPS1_LAG_MS": 1000,
                })
                wait_active_backend("DCM")
                self.delay_sim_time(20, reason="fly with DCM falling back")
                self.set_parameters({
                    "EK3_POS_I_GATE": 500,
                    "SIM_GPS1_HZ": 5,
                    "SIM_GPS1_LAG_MS": 100,
                })
                wait_active_backend("EKF3", minimum_duration=5)
                vetoed_types = vetoed_dcm_airspeed_types()
                self.progress("DCM-active CTUN samples with EKF3 rejecting airspeed: %u" %
                              len(vetoed_types))
                unexpected = set(vetoed_types) - {AIRSPEED_SENSOR}
                if unexpected:
                    raise NotAchievedException(
                        "DCM did not use the airspeed sensor EKF3 was rejecting (AsT values seen: %s)" %
                        sorted(set(vetoed_types)))
                if len(vetoed_types) >= 10:
                    break
            self.set_parameter("SIM_ARSPD_FAIL", 0)
        except Exception:
            self.disarm_vehicle(force=True)
            raise
        self.context_pop()
        self.disarm_vehicle(force=True)

        if len(vetoed_types) < 10:
            raise NotAchievedException(
                "Too few DCM-active samples with EKF3 rejecting airspeed (%u)" %
                len(vetoed_types))

    def FenceAltCeilFloor(self):
        '''Tests the fence ceiling and floor'''
        self.set_parameters({
            "FENCE_TYPE": 9,     # Set fence type to max and min alt
            "FENCE_ACTION": 0,   # Set action to report
            "FENCE_ALT_MAX": 200,
            "FENCE_ALT_MIN": 100,
        })

        # Grab Home Position
        self.wait_ready_to_arm()
        startpos = self.get_location()
        startpos_alt_amsl = startpos.get_alt_m(AltFrame.ABSOLUTE)

        cruise_alt = 150
        self.takeoff(cruise_alt)

        # note that while we enable the fence here, since the action
        # is set to report-only the fence continues to show as
        # not-enabled in the assert calls below
        self.do_fence_enable()

        self.progress("Fly above ceiling and check for breach")
        self.change_altitude(startpos_alt_amsl + cruise_alt + 80)
        self.assert_fence_sys_status(True, False, False)

        self.progress("Return to cruise alt")
        self.change_altitude(startpos_alt_amsl + cruise_alt)

        self.progress("Ensure breach has clearned")
        self.assert_fence_sys_status(True, False, True)

        self.progress("Fly below floor and check for breach")
        self.change_altitude(startpos_alt_amsl + cruise_alt - 80)

        self.progress("Ensure breach has clearned")
        self.assert_fence_sys_status(True, False, False)

        self.do_fence_disable()

        self.fly_home_land_and_disarm(timeout=150)

    def FenceFBWBMinAltMargin(self):
        '''Tests FBWB min altitude clamping respects FENCE_ALT_MIN + FENCE_MARGIN'''
        alt_min = 50
        margin = 15
        safe_min = alt_min + margin
        self.set_parameters({
            "FENCE_TYPE": 9,     # ALT_MAX | ALT_MIN
            "FENCE_ACTION": 0,   # Report only
            "FENCE_ALT_MAX": 200,
            "FENCE_ALT_MIN": alt_min,
            "FENCE_MARGIN": margin,
            "FENCE_ALT_MIN_TP": 1,
        })

        self.wait_ready_to_arm()
        home_alt = self.get_location().get_alt_m(AltFrame.ABSOLUTE)

        self.takeoff(85)
        self.do_fence_enable()

        for frame_name, alt_tp, alt_param in [
            ("ABOVE_HOME", 1, alt_min),
            ("ABSOLUTE", 0, home_alt + alt_min),
        ]:
            self.progress("Testing FBWB min alt floor (%s)" % frame_name)
            self.set_parameters({
                "FENCE_ALT_MIN_TP": alt_tp,
                "FENCE_ALT_MIN": alt_param,
            })
            self.change_altitude(home_alt + 85)
            self.delay_sim_time(2, reason="update safe alt min")

            self.change_mode('FBWB')
            self.set_rc_from_map({3: 1700, 2: 2000})
            self.delay_sim_time(25, reason="descend to FBWB min alt floor")

            rel_alt = self.get_location().get_alt_m(AltFrame.ABSOLUTE) - home_alt
            self.set_rc(2, 1500)
            self.progress("%s: FBWB clamped at %.1fm (expected ~%.1fm)" % (frame_name, rel_alt, safe_min))

            if rel_alt < safe_min - 5:
                raise NotAchievedException("%s: FBWB descended to %.1fm, below safe floor %.1fm" %
                                           (frame_name, rel_alt, safe_min))
            if rel_alt > safe_min + 10:
                raise NotAchievedException("%s: FBWB stayed at %.1fm, above expected floor %.1fm" %
                                           (frame_name, rel_alt, safe_min))
            self.assert_fence_sys_status(True, False, True)

        self.do_fence_disable()
        self.fly_home_land_and_disarm(timeout=150)

    def FenceMinAltAutoEnable(self):
        '''Tests autoenablement of the alt min fence and fences on arming'''
        self.set_parameters({
            "FENCE_TYPE": 9,     # Set fence type to min alt and max alt
            "FENCE_ACTION": 1,   # Set action to RTL
            "FENCE_ALT_MIN": 25,
            "FENCE_ALT_MAX": 100,
            "FENCE_AUTOENABLE": 3,
            "FENCE_ENABLE" : 0,
            "RTL_AUTOLAND" : 2,
        })

        # check we can takeoff again
        for i in [1, 2]:
            # Grab Home Position
            self.wait_ready_to_arm()
            self.arm_vehicle()
            # max alt fence should now be enabled
            if i == 1:
                self.assert_fence_enabled()

            self.takeoff(alt=50, mode='TAKEOFF')
            self.change_mode("FBWA")
            self.set_rc(3, 1100)    # lower throttle

            self.progress("Waiting for RTL")
            tstart = self.get_sim_time()
            mode = "RTL"
            while not self.mode_is(mode, drain_mav=False, poll=False):
                self.mav.messages['HEARTBEAT'].custom_mode
                self.progress("mav.flightmode=%s Want=%s Alt=%f" % (
                    self.mav.flightmode, mode, self.get_altitude(relative=True)))
                if (self.get_sim_time_cached() > tstart + 120):
                    raise WaitModeTimeout("Did not change mode")
            self.progress("Got mode %s" % mode)
            self.fly_home_land_and_disarm()
            self.change_mode("FBWA")
            self.clear_mission(mavutil.mavlink.MAV_MISSION_TYPE_ALL)
            self.set_current_waypoint(0, check_afterwards=False)
            self.set_rc(3, 1000)    # lower throttle

    def FenceMinAltEnableAutoland(self):
        '''Tests autolanding when alt min fence is enabled'''
        self.set_parameters({
            "FENCE_TYPE": 12,     # Set fence type to min alt and max alt
            "FENCE_ACTION": 1,   # Set action to RTL
            "FENCE_ALT_MIN": 20,
            "FENCE_AUTOENABLE": 0,
            "FENCE_ENABLE" : 1,
            "RTL_AUTOLAND" : 2,
        })

        # Grab Home Position
        self.wait_ready_to_arm()
        self.arm_vehicle()

        self.takeoff(alt=50, mode='TAKEOFF')
        self.change_mode("FBWA")
        self.set_rc(3, 1100)    # lower throttle

        self.progress("Waiting for RTL")
        tstart = self.get_sim_time()
        mode = "RTL"
        while not self.mode_is(mode, drain_mav=False, poll=False):
            self.mav.messages['HEARTBEAT'].custom_mode
            self.progress("mav.flightmode=%s Want=%s Alt=%f" % (
                self.mav.flightmode, mode, self.get_altitude(relative=True)))
            if (self.get_sim_time_cached() > tstart + 120):
                raise WaitModeTimeout("Did not change mode")
        self.progress("Got mode %s" % mode)
        # switch to FBWA
        self.change_mode("FBWA")
        self.set_rc(3, 1500)    # raise throttle
        self.wait_altitude(25, 35, timeout=50, relative=True)
        self.set_rc(3, 1000)    # lower throttle
        # Now check we can land
        self.fly_home_land_and_disarm()

    def FenceMinAltAutoEnableAbort(self):
        '''Tests autoenablement of the alt min fence and fences on arming'''
        self.set_parameters({
            "FENCE_TYPE": 8,     # Set fence type to min alt
            "FENCE_ACTION": 1,   # Set action to RTL
            "FENCE_ALT_MIN": 25,
            "FENCE_ALT_MAX": 100,
            "FENCE_AUTOENABLE": 3,
            "FENCE_ENABLE" : 0,
            "RTL_AUTOLAND" : 2,
        })

        self.wait_ready_to_arm()
        self.arm_vehicle()

        self.takeoff(alt=50, mode='TAKEOFF')
        self.change_mode("FBWA")
        # min alt fence should now be enabled
        self.assert_fence_enabled()
        self.set_rc(3, 1100)    # lower throttle

        self.progress("Waiting for RTL")
        tstart = self.get_sim_time()
        mode = "RTL"
        while not self.mode_is(mode, drain_mav=False, poll=False):
            self.mav.messages['HEARTBEAT'].custom_mode
            self.progress("mav.flightmode=%s Want=%s Alt=%f" % (
                self.mav.flightmode, mode, self.get_altitude(relative=True)))
            if (self.get_sim_time_cached() > tstart + 120):
                raise WaitModeTimeout("Did not change mode")
        self.progress("Got mode %s" % mode)

        self.load_generic_mission("flaps.txt")
        self.change_mode("AUTO")
        self.wait_distance_to_waypoint(8, 100, 10000000)
        self.set_current_waypoint(8)
        # abort the landing
        self.wait_altitude(10, 20, timeout=200, relative=True)
        self.change_mode("CRUISE")
        self.set_rc(2, 1200)
        # self.set_rc(3, 1600)    # raise throttle
        self.wait_altitude(30, 40, timeout=200, relative=True)
        # min alt fence should now be re-enabled
        self.assert_fence_enabled()

        # re-center pitch stick
        self.set_rc(2, 1500)

        self.change_mode("AUTO")
        self.clear_mission(mavutil.mavlink.MAV_MISSION_TYPE_ALL)
        self.fly_home_land_and_disarm(timeout=150)

    def FenceAutoEnableDisableSwitch(self):
        '''Tests autoenablement of regular fences and manual disablement'''
        self.set_parameters({
            "FENCE_TYPE": 9,     # Set fence type to min alt, max alt
            "FENCE_ACTION": 1,   # Set action to RTL
            "FENCE_ALT_MIN": 50,
            "FENCE_ALT_MAX": 100,
            "FENCE_AUTOENABLE": 2,
            "FENCE_OPTIONS" : 1,
            "FENCE_ENABLE" : 1,
            "FENCE_RADIUS" : 300,
            "FENCE_RET_ALT" : 0,
            "FENCE_RET_RALLY" : 0,
            "FENCE_TOTAL" : 0,
            "RTL_ALTITUDE" : 75,
            "TKOFF_ALT" : 75,
            "RC7_OPTION" : 11,   # AC_Fence uses Aux switch functionality
        })
        self.reboot_sitl()
        self.context_collect("STATUSTEXT")

        fence_bit = mavutil.mavlink.MAV_SYS_STATUS_GEOFENCE
        # Grab Home Position
        self.assert_receive_message('HOME_POSITION')
        self.set_rc(7, 1000) # Turn fence off with aux function, does not impact later auto-enable

        self.wait_ready_to_arm()

        self.progress("Check fence disabled at boot")
        m = self.assert_receive_message('SYS_STATUS')
        if (m.onboard_control_sensors_enabled & fence_bit):
            raise NotAchievedException("Fence is enabled at boot")

        cruise_alt = 75
        self.takeoff(cruise_alt, mode='TAKEOFF')

        self.progress("Fly above ceiling and check there is a breach")
        self.change_mode('FBWA')
        self.set_rc_from_map({3: 2000, 2: 1000})

        self.wait_statustext("Max Alt fence breached", timeout=10, check_context=True)
        self.wait_mode('RTL')

        m = self.assert_receive_message('SYS_STATUS')
        if (m.onboard_control_sensors_health & fence_bit):
            raise NotAchievedException("Fence ceiling not breached")

        self.set_rc_from_map({3: 1500, 2: 1500})

        self.progress("Wait for RTL alt reached")
        self.wait_altitude(cruise_alt-5, cruise_alt+5, relative=True, timeout=30)

        self.progress("Return to cruise alt")
        self.set_rc(3, 1500)
        self.change_altitude(cruise_alt, relative=True)

        self.progress("Check fence breach cleared")
        m = self.assert_receive_message('SYS_STATUS')
        if (not (m.onboard_control_sensors_health & fence_bit)):
            raise NotAchievedException("Fence breach not cleared")

        self.progress("Fly above ceiling and check there is a breach and switch to AUTOLAND mode")
        self.context_push()
        self.context_collect('STATUSTEXT')
        self.set_parameters({
            "FENCE_ACTION": 8,   # Set action to AUTOLAND if possible
        })

        self.set_rc_from_map({3: 2000, 2: 1000})

        self.wait_statustext("Max Alt fence breached", timeout=10, check_context=True)
        self.wait_mode("AUTOLAND")
        self.assert_fence_sys_status(True, True, False)

        self.set_rc_from_map({3: 1500, 2: 1500})

        self.progress("Wait for cruise alt reached")
        self.wait_altitude(
            cruise_alt-5,
            cruise_alt+5,
            relative=True,
            timeout=30,
        )

        self.progress("Check fence breach cleared")
        self.assert_fence_sys_status(True, True, True)

        self.context_pop()
        self.change_mode('FBWA')
        self.progress("Fly below floor and check for breach")
        self.set_rc(2, 2000)
        self.wait_statustext("Min Alt fence breached", timeout=10, check_context=True)
        self.wait_mode("RTL")
        m = self.assert_receive_message('SYS_STATUS')
        if (m.onboard_control_sensors_health & fence_bit):
            raise NotAchievedException("Fence floor not breached")

        self.change_mode("FBWA")

        self.progress("Fly above floor and check fence is enabled")
        self.set_rc(3, 2000)
        self.change_altitude(75, relative=True)
        m = self.assert_receive_message('SYS_STATUS')
        if (not (m.onboard_control_sensors_enabled & fence_bit)):
            raise NotAchievedException("Fence Floor not enabled")

        self.progress("Toggle fence enable/disable")
        self.set_rc(7, 2000)
        self.delay_sim_time(2, reason="fence switch to register")
        self.set_rc(7, 1000)

        self.progress("Check fence is disabled")
        self.wait_sensor_state(fence_bit, present=True, enabled=False, healthy=True)

        self.progress("Fly below floor and check for no breach")
        self.change_altitude(40, relative=True)
        m = self.assert_receive_message('SYS_STATUS')
        if (not (m.onboard_control_sensors_health & fence_bit)):
            raise NotAchievedException("Fence floor breached")

        self.progress("Return to cruise alt")
        self.set_rc(3, 1500)
        self.change_altitude(cruise_alt, relative=True)
        self.fly_home_land_and_disarm(timeout=250)

    def FenceCircleExclusionAutoEnable(self):
        '''Tests autolanding when alt min fence is enabled'''
        self.set_parameters({
            "FENCE_TYPE": 2,     # Set fence type to circle
            "FENCE_ACTION": 1,   # Set action to RTL
            "FENCE_AUTOENABLE": 2,
            "FENCE_ENABLE" : 0,
            "RTL_AUTOLAND" : 2,
        })

        fence_loc = self.home_position_as_location()
        self.location_offset_ne(fence_loc, 300, 0)

        self.upload_fences_from_locations([(
            mavutil.mavlink.MAV_CMD_NAV_FENCE_CIRCLE_EXCLUSION, {
                "radius" : 100,
                "loc" : fence_loc
            }
        )])

        self.takeoff(alt=50, mode='TAKEOFF')
        self.change_mode("FBWA")
        self.set_rc(3, 1100)    # lower throttle

        self.progress("Waiting for RTL")
        self.wait_mode('RTL')
        # Now check we can land
        self.fly_home_land_and_disarm()

    def GuidedRejectOutsideFence(self):
        '''ensure a GUIDED destination outside the fence is rejected'''
        self.set_parameters({
            "FENCE_TYPE": 2,     # circle only
            "FENCE_RADIUS": 1000,
            "FENCE_ACTION": 0,   # report only so a breach does not change mode
            "FENCE_ENABLE": 1,
        })
        self.takeoff(alt=50, mode='TAKEOFF')
        self.change_mode("GUIDED")
        # the fence is centered on home, so reference offsets from home
        home = self.home_position_as_location()

        inside_loc = self.offset_location_ne(home, 100, 0)
        outside_loc = self.offset_location_ne(home, 2000, 0)

        self.start_subtest("Reposition inside the fence should be accepted")
        self.run_cmd_int(
            mavutil.mavlink.MAV_CMD_DO_REPOSITION,
            p5=int(inside_loc.lat * 1e7),
            p6=int(inside_loc.lng * 1e7),
            p7=50,
            frame=mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
            want_result=mavutil.mavlink.MAV_RESULT_ACCEPTED,
        )

        self.start_subtest("Reposition outside the fence should be rejected")
        self.run_cmd_int(
            mavutil.mavlink.MAV_CMD_DO_REPOSITION,
            p5=int(outside_loc.lat * 1e7),
            p6=int(outside_loc.lng * 1e7),
            p7=50,
            frame=mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
            want_result=mavutil.mavlink.MAV_RESULT_FAILED,
        )

        self.fly_home_land_and_disarm(timeout=180)

    def FenceEnableDisableSwitch(self):
        '''Tests enablement and disablement of fences on a switch'''
        fence_bit = mavutil.mavlink.MAV_SYS_STATUS_GEOFENCE

        self.set_parameters({
            "FENCE_TYPE": 4,     # Set fence type to polyfence
            "FENCE_ACTION": 6,   # Set action to GUIDED
            "FENCE_ALT_MIN": 10,
            "FENCE_ENABLE" : 0,
            "RC7_OPTION" : 11,   # AC_Fence uses Aux switch functionality
        })

        self.progress("Checking fence is not present before being configured")
        m = self.assert_receive_message('SYS_STATUS')
        self.progress("Got (%s)" % str(m))
        if (m.onboard_control_sensors_enabled & fence_bit):
            raise NotAchievedException("Fence enabled before being configured")

        self.wait_ready_to_arm()
        # takeoff at a lower altitude to avoid immediately breaching polyfence
        self.takeoff(alt=25)
        self.change_mode("FBWA")

        self.load_fence("CMAC-fence.txt")

        self.set_rc_from_map({
            3: 1500,
            7: 2000,
        }) # Turn fence on with aux function

        m = self.assert_receive_message('FENCE_STATUS', timeout=2, verbose=True)

        self.progress("Checking fence is initially OK")
        self.wait_sensor_state(mavutil.mavlink.MAV_SYS_STATUS_GEOFENCE,
                               present=True,
                               enabled=True,
                               healthy=True,
                               verbose=False,
                               timeout=30)

        self.progress("Waiting for GUIDED")
        tstart = self.get_sim_time()
        mode = "GUIDED"
        while not self.mode_is(mode, drain_mav=False, poll=False):
            self.mav.messages['HEARTBEAT'].custom_mode
            self.progress("mav.flightmode=%s Want=%s Alt=%f" % (
                self.mav.flightmode, mode, self.get_altitude(relative=True)))
            if (self.get_sim_time_cached() > tstart + 120):
                raise WaitModeTimeout("Did not change mode")
        self.progress("Got mode %s" % mode)
        # check we are in breach
        self.assert_fence_enabled()

        self.set_rc_from_map({
            7: 1000,
        }) # Turn fence off with aux function

        # wait to no longer be in breach
        self.delay_sim_time(5, reason="fence disable to take effect")
        self.assert_fence_disabled()

        self.fly_home_land_and_disarm(timeout=250)
        self.do_fence_disable() # Ensure the fence is disabled after test

    def FenceEnableDisableAux(self):
        '''Tests enablement and disablement of fences via aux command'''
        fence_bit = mavutil.mavlink.MAV_SYS_STATUS_GEOFENCE

        enable = 0
        self.set_parameters({
            "FENCE_TYPE": 12,     # Set fence type to polyfence + AltMin
            "FENCE_ALT_MIN": 10,
            "FENCE_ENABLE" : enable,
        })

        if not enable:
            self.progress("Checking fence is not present before being configured")
            m = self.assert_receive_message('SYS_STATUS')
            self.progress("Got (%s)" % str(m))
            if (m.onboard_control_sensors_enabled & fence_bit):
                raise NotAchievedException("Fence enabled before being configured")

        self.load_fence("CMAC-fence.txt")

        self.wait_ready_to_arm()
        # takeoff at a lower altitude to avoid immediately breaching polyfence
        self.takeoff(alt=25)
        self.change_mode("CRUISE")
        self.wait_distance(150, accuracy=20)

        self.run_auxfunc(
            11,
            2,
            want_result=mavutil.mavlink.MAV_RESULT_ACCEPTED
        )

        m = self.assert_receive_message('FENCE_STATUS', timeout=2, verbose=True)

        self.progress("Checking fence is initially OK")
        self.wait_sensor_state(mavutil.mavlink.MAV_SYS_STATUS_GEOFENCE,
                               present=True,
                               enabled=True,
                               healthy=True,
                               verbose=False,
                               timeout=30)

        # collect from before the breach: it lasts a second or so of
        # real time and is over by the time the mode change has been
        # noticed, so it must be caught as it happens
        self.context_collect('SYS_STATUS')

        self.progress("Waiting for RTL")
        tstart = self.get_sim_time()
        mode = "RTL"
        while not self.mode_is(mode, drain_mav=False, poll=False):
            self.mav.messages['HEARTBEAT'].custom_mode
            self.progress("mav.flightmode=%s Want=%s Alt=%f" % (
                self.mav.flightmode, mode, self.get_altitude(relative=True)))
            if (self.get_sim_time_cached() > tstart + 120):
                raise WaitModeTimeout("Did not change mode")
        self.progress("Got mode %s" % mode)
        # check we were in breach
        self.assert_fence_enabled()
        self.assert_fence_breach_was_seen()
        self.context_stop_collecting('SYS_STATUS')

        # wait until we get home
        self.wait_distance_to_home(50, 100, timeout=200)
        # now check we are now not in breach.  Allow as long as the check
        # before the breach does: the default 5s has been seen to be too
        # short here
        self.assert_fence_sys_status(True, True, True, timeout=30)
        # Turn fence off with aux function
        self.run_auxfunc(
            11,
            0,
            want_result=mavutil.mavlink.MAV_RESULT_ACCEPTED
        )
        # switch back to cruise
        self.change_mode("CRUISE")
        self.wait_distance(150, accuracy=20)

        # re-enable the fences
        self.run_auxfunc(
            11,
            2,
            want_result=mavutil.mavlink.MAV_RESULT_ACCEPTED
        )

        m = self.assert_receive_message('FENCE_STATUS', timeout=2, verbose=True)

        self.progress("Waiting for RTL")
        tstart = self.get_sim_time()
        mode = "RTL"
        while not self.mode_is(mode, drain_mav=False, poll=False):
            self.mav.messages['HEARTBEAT'].custom_mode
            self.progress("mav.flightmode=%s Want=%s Alt=%f" % (
                self.mav.flightmode, mode, self.get_altitude(relative=True)))
            if (self.get_sim_time_cached() > tstart + 120):
                raise WaitModeTimeout("Did not change mode")
        self.progress("Got mode %s" % mode)

        # wait to no longer be in breach
        self.wait_distance_to_home(50, 100, timeout=200)
        self.assert_fence_sys_status(True, True, True)

        # fly home and land with fences still enabled
        self.fly_home_land_and_disarm(timeout=250)
        self.do_fence_disable() # Ensure the fence is disabled after test

    def FenceBreachedChangeMode(self):
        '''Tests manual mode change after fence breach, as set with FENCE_OPTIONS'''
        """ Attempts to change mode while a fence is breached.
            mode should change should fail if fence option bit is set"""
        self.set_parameters({
            "FENCE_ACTION": 1,
            "FENCE_TYPE": 4,
        })
        home_loc = self.get_location()
        locs = [
            Location.latlon_only(home_loc.lat - 0.001, home_loc.lng - 0.001),
            Location.latlon_only(home_loc.lat - 0.001, home_loc.lng + 0.001),
            Location.latlon_only(home_loc.lat + 0.001, home_loc.lng + 0.001),
            Location.latlon_only(home_loc.lat + 0.001, home_loc.lng - 0.001),
        ]
        self.upload_fences_from_locations([
            (mavutil.mavlink.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION, locs),
        ])
        self.delay_sim_time(1, reason="fence upload to complete")
        self.wait_ready_to_arm()
        self.takeoff(alt=50)
        self.change_mode("CRUISE")
        self.wait_distance(250, accuracy=15)

        self.progress("Enable fence and initiate fence action")
        self.do_fence_enable()
        self.assert_fence_enabled()
        self.wait_mode("RTL") # We should RTL because of fence breach

        self.progress("User mode change to cruise should retrigger fence action")
        try:
            # mode change should time out, 'WaitModeTimeout' exception is the desired result
            # can't wait too long or the vehicle will be inside fence and allow the mode change
            self.change_mode("CRUISE", timeout=10)
            raise NotAchievedException("Should not change mode in fence breach")
        except WaitModeTimeout:
            pass
        except Exception as e:
            raise e

        # enable mode change
        self.set_parameter("FENCE_OPTIONS", 0)
        self.progress("Check user mode change to LOITER is allowed")
        self.change_mode("LOITER")

        # Fly for 20 seconds and make sure still in LOITER mode
        self.delay_sim_time(20, reason="fence not to retrigger")
        if not self.mode_is("LOITER"):
            raise NotAchievedException("Fence should not re-trigger")

        # reset options parameter
        self.set_parameter("FENCE_OPTIONS", 1)

        self.progress("Test complete, disable fence and come home")
        self.do_fence_disable()
        self.fly_home_land_and_disarm()

    def FenceNoFenceReturnPoint(self):
        '''Tests calculated return point during fence breach when no fence return point present'''
        """ Attempts to change mode while a fence is breached.
            This should revert to the mode specified by the fence action. """
        want_radius = 100 # Fence Return Radius
        self.set_parameters({
            "FENCE_ACTION": 6,
            "FENCE_TYPE": 4,
            "RTL_RADIUS": want_radius,
            "NAVL1_LIM_BANK": 60,
        })
        home_loc = self.get_location()
        locs = [
            Location.latlon_only(home_loc.lat - 0.003, home_loc.lng - 0.001),
            Location.latlon_only(home_loc.lat - 0.003, home_loc.lng + 0.003),
            Location.latlon_only(home_loc.lat + 0.001, home_loc.lng + 0.003),
            Location.latlon_only(home_loc.lat + 0.001, home_loc.lng - 0.001),
        ]
        self.upload_fences_from_locations([
            (mavutil.mavlink.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION, locs),
        ])
        self.delay_sim_time(1, reason="fence upload to complete")
        self.wait_ready_to_arm()
        self.takeoff(alt=50)
        self.set_rc(3, 1500)
        self.change_mode("CRUISE")
        self.wait_distance(150, accuracy=20)

        self.progress("Enable fence and initiate fence action")
        self.do_fence_enable()
        self.assert_fence_enabled()
        self.wait_mode("GUIDED", timeout=120) # We should RTL because of fence breach
        self.delay_sim_time(60, reason="guided fence return to proceed")

        items = self.download_using_mission_protocol(mavutil.mavlink.MAV_MISSION_TYPE_FENCE)
        if len(items) != 4:
            raise NotAchievedException("Unexpected fencepoint count (want=%u got=%u)" % (4, len(items)))

        # Check there are no fence return points specified still
        for fence_loc in items:
            if fence_loc.command == mavutil.mavlink.MAV_CMD_NAV_FENCE_RETURN_POINT:
                raise NotAchievedException(
                    "Unexpected fence return point found (%u) got %u" %
                    (fence_loc.command,
                     mavutil.mavlink.MAV_CMD_NAV_FENCE_RETURN_POINT))

        # Work out the approximate return point when no fence return point present
        # Logic taken from AC_PolyFence_loader.cpp
        min_loc = self.get_location()
        max_loc = self.get_location()
        for new_loc in locs:
            if new_loc.lat < min_loc.lat:
                min_loc.lat = new_loc.lat
            if new_loc.lng < min_loc.lng:
                min_loc.lng = new_loc.lng
            if new_loc.lat > max_loc.lat:
                max_loc.lat = new_loc.lat
            if new_loc.lng > max_loc.lng:
                max_loc.lng = new_loc.lng

        # Generate the return location based on min and max locs
        ret_lat = (min_loc.lat + max_loc.lat) / 2
        ret_lng = (min_loc.lng + max_loc.lng) / 2
        ret_loc = Location.latlon_only(ret_lat, ret_lng)
        self.progress("Return loc: (%s)" % str(ret_loc))

        # Wait for guided return to vehicle calculated fence return location
        self.wait_distance_to_location(ret_loc, 90, 110)
        self.wait_circling_point_with_radius(ret_loc, 92)

        self.progress("Test complete, disable fence and come home")
        self.do_fence_disable()
        self.fly_home_land_and_disarm()

    def FenceNoFenceReturnPointInclusion(self):
        '''Tests using home as fence return point when none is present, and no inclusion fence is uploaded'''
        """ Test result when a breach occurs and No fence return point is present and
            no inclusion fence is present and exclusion fence is present """
        want_radius = 100 # Fence Return Radius

        self.set_parameters({
            "FENCE_ACTION": 6,
            "FENCE_TYPE": 2,
            "FENCE_RADIUS": 300,
            "RTL_RADIUS": want_radius,
            "NAVL1_LIM_BANK": 60,
        })

        self.clear_fence()

        self.delay_sim_time(1, reason="fence clear to complete")
        self.wait_ready_to_arm()
        home_loc = self.get_location()
        self.takeoff(alt=50)
        self.set_rc(3, 1500)
        self.change_mode("CRUISE")
        self.wait_distance(150, accuracy=20)

        self.progress("Enable fence and initiate fence action")
        self.do_fence_enable()
        self.assert_fence_enabled()
        self.wait_mode("GUIDED") # We should RTL because of fence breach
        self.delay_sim_time(30, reason="guided fence return to proceed")

        items = self.download_using_mission_protocol(mavutil.mavlink.MAV_MISSION_TYPE_FENCE)
        if len(items) != 0:
            raise NotAchievedException("Unexpected fencepoint count (want=%u got=%u)" % (0, len(items)))

        # Check there are no fence return points specified still
        for fence_loc in items:
            if fence_loc.command == mavutil.mavlink.MAV_CMD_NAV_FENCE_RETURN_POINT:
                raise NotAchievedException(
                    "Unexpected fence return point found (%u) got %u" %
                    (fence_loc.command,
                     mavutil.mavlink.MAV_CMD_NAV_FENCE_RETURN_POINT))

        # Wait for guided return to vehicle calculated fence return location
        self.wait_distance_to_location(home_loc, 90, 110)
        self.wait_circling_point_with_radius(home_loc, 92)

        self.progress("Test complete, disable fence and come home")
        self.do_fence_disable()
        self.fly_home_land_and_disarm()

    def FenceDisableUnderAction(self):
        '''Tests Disabling fence while undergoing action caused by breach'''
        """ Fence breach will cause the vehicle to enter guided mode.
            Upon breach clear, check the vehicle is in the expected mode"""
        self.set_parameters({
            "FENCE_ALT_MIN": 50, # Sets the fence floor
            "FENCE_TYPE": 8,     # Only use fence floor for breaches
        })
        self.wait_ready_to_arm()

        def attempt_fence_breached_disable(start_mode, end_mode, expected_mode, action):
            self.set_parameter("FENCE_ACTION", action)   # Set Fence Action to Guided
            self.change_mode(start_mode)
            self.arm_vehicle()
            self.do_fence_enable()
            self.assert_fence_enabled()
            self.wait_mode(expected_mode)
            self.do_fence_disable()
            self.assert_fence_disabled()
            self.wait_mode(end_mode)
            self.disarm_vehicle(force=True)

        attempt_fence_breached_disable(start_mode="FBWA", end_mode="RTL", expected_mode="RTL", action=1)
        attempt_fence_breached_disable(start_mode="FBWA", end_mode="FBWA", expected_mode="GUIDED", action=6)
        attempt_fence_breached_disable(start_mode="FBWA", end_mode="FBWA", expected_mode="GUIDED", action=7)

    def _MAV_CMD_DO_AUX_FUNCTION(self, run_cmd):
        '''Test triggering Auxiliary Functions via mavlink'''
        self.context_collect('STATUSTEXT')
        self.run_auxfunc(64, 2, run_cmd=run_cmd)  # 64 == reverse throttle
        self.wait_statustext("RevThrottle: ENABLE", check_context=True)
        self.run_auxfunc(64, 0, run_cmd=run_cmd)
        self.wait_statustext("RevThrottle: DISABLE", check_context=True)
        self.run_auxfunc(65, 2, run_cmd=run_cmd)  # 65 == GPS_DISABLE
        # ... and put it back.  Aux function state is not a parameter, so
        # context_pop() does not restore it, and the suite no longer
        # restarts the SITL between tests - so without this every test
        # which follows on this worker inherits a vehicle with no GPS,
        # and an EKF which never starts:
        #     AHRS2Logging (...) (Failed to get EKF.flags=831)      [EKF_UNINITIALIZED]
        #     AHRS_ORIENTATION (...) (GPS status bits did not become good)
        self.run_auxfunc(65, 0, run_cmd=run_cmd)
        self.wait_gps_sys_status_not_present_or_enabled_and_healthy()

        self.start_subtest("Bad auxfunc")
        self.run_auxfunc(
            65231,
            2,
            want_result=mavutil.mavlink.MAV_RESULT_FAILED,
            run_cmd=run_cmd,
        )

        self.start_subtest("Bad switchpos")
        self.run_auxfunc(
            62,
            17,
            want_result=mavutil.mavlink.MAV_RESULT_DENIED,
            run_cmd=run_cmd,
        )

    def MAV_CMD_DO_AUX_FUNCTION(self):
        '''Test triggering Auxiliary Functions via mavlink'''
        self._MAV_CMD_DO_AUX_FUNCTION(run_cmd=self.run_cmd)
        self._MAV_CMD_DO_AUX_FUNCTION(run_cmd=self.run_cmd_int)

    def FlyEachFrame(self):
        '''Fly each supported internal frame'''
        vinfo = vehicleinfo.VehicleInfo()
        vinfo_options = vinfo.options[self.vehicleinfo_key()]
        known_broken_frames = {
            "quadplane-can" : "needs CAN periph",
            "stratoblimp" : "not expected to fly normally",
            "glider" : "needs balloon lift",
        }
        for frame in sorted(vinfo_options["frames"].keys()):
            self.start_subtest("Testing frame (%s)" % str(frame))
            if frame in known_broken_frames:
                self.progress("Actually, no I'm not - it is known-broken (%s)" %
                              (known_broken_frames[frame]))
                continue
            frame_bits = vinfo_options["frames"][frame]
            print("frame_bits: %s" % str(frame_bits))
            if frame_bits.get("external", False):
                self.progress("Actually, no I'm not - it is an external simulation")
                continue
            model = frame_bits.get("model", frame)
            self.customise_SITL_commandline(
                [],
                model=model,
                wipe=True,
            )
            mission_file = "basic.txt"
            quadplane = self.get_parameter('Q_ENABLE')
            if quadplane:
                mission_file = "basic-quadplane.txt"
            tailsitter = self.get_parameter('Q_TAILSIT_ENABLE')
            if tailsitter:
                # tailsitter needs extra re-boot to pick up the rotated AHRS view
                self.reboot_sitl()
            self.wait_ready_to_arm()
            self.context_push()
            # normal landings strike the ground at up to ~6m/s vertically
            # (plane-jet); crashes are well over 10m/s
            self.install_message_hook_context(vehicle_test_suite.TestSuite.FailFastHardGroundStrike(self, 10))
            self.arm_vehicle()
            self.fly_mission(mission_file, strict=False, quadplane=quadplane, mission_timeout=400.0)
            self.wait_disarmed()
            self.context_pop()

    def FlyEachFrameRCInput(self):
        '''Confirm each internal frame can be controlled with RC in the
        expected direction.

        FlyEachFrame flies AUTO missions, which never touch the sticks, so
        pilot-input direction (e.g. an RCn_REVERSED) is untested there.
        For every frame we check the autotest stick convention: elevator
        back (high RC2) pitches the nose up, aileron left (low RC1) banks
        left.  Frames whose model deliberately reverses the pilot's RC
        pitch/yaw input (models/plane-reverse-rc-pitch-yaw.parm) instead
        expect the opposite pitch response.'''
        vinfo = vehicleinfo.VehicleInfo()
        vinfo_options = vinfo.options[self.vehicleinfo_key()]
        known_broken_frames = {
            "stratoblimp": "not expected to fly normally",
            "glider": "needs balloon lift",
            "plane-ice": "ICE engine needs starting; different takeoff regime",
            "quadplane-ice": "ICE engine needs starting; different takeoff regime",
            "quadplane-can": "needs CAN periph",
            "quadplane-copter_tailsitter": "tailsitter hover regime; nose-up attitude",
        }
        # frames whose model deliberately reverses the pilot's RC pitch/yaw
        # input (models/plane-reverse-rc-pitch-yaw.parm); the nose responds
        # opposite to the elevator stick.  RC roll input is never reversed.
        rc_pitch_reversed_frames = (
            "plane-elevrev",
            "plane-redundant",  # reversed for the Volz serial-servo tests
        )
        for frame in sorted(vinfo_options["frames"].keys()):
            self.start_subtest("Testing frame (%s)" % str(frame))
            if frame in known_broken_frames:
                self.progress("Skipping known-broken frame (%s)" %
                              (known_broken_frames[frame]))
                continue
            frame_bits = vinfo_options["frames"][frame]
            if frame_bits.get("external", False):
                self.progress("Skipping external simulation")
                continue
            model = frame_bits.get("model", frame)
            self.customise_SITL_commandline([], model=model, wipe=True)
            if self.get_parameter('Q_TAILSIT_ENABLE'):
                # tailsitter needs extra re-boot to pick up the rotated AHRS view
                self.reboot_sitl()
            rc_reversed = frame in rc_pitch_reversed_frames
            self.context_push()
            self.install_message_hook_context(vehicle_test_suite.TestSuite.FailFastHardGroundStrike(self, 10))
            if self.get_parameter('Q_ENABLE'):
                self.check_rc_input_direction_vtol(rc_pitch_reversed=rc_reversed)
            else:
                self.check_rc_input_direction_fixedwing(rc_pitch_reversed=rc_reversed)
            self.context_pop()
        # we deliberately do not land each frame (some aerobatic frames do
        # not land cleanly, and the direction check does not need it) -
        # customise_SITL_commandline restarts SITL for the next frame.  Do
        # a final reset so the harness sees a disarmed vehicle at the end:
        self.reset_SITL_commandline()

    def check_rc_input_direction_fixedwing(self, rc_pitch_reversed=False):
        '''in FBWA, confirm pilot pitch/roll stick moves the aircraft in the
        expected direction (this is a sign check, not a magnitude one).
        rc_pitch_reversed inverts the expected pitch response for models
        that deliberately reverse the RC pitch input.'''
        # reset the sticks: an earlier frame leaves the throttle up, which
        # blocks arming ("Throttle (RC3) is not neutral") on the next one:
        self.set_rc_default()
        # climb using the autonomous TAKEOFF mode so the climb succeeds
        # regardless of the RC pitch direction under test:
        self.takeoff(alt=100, mode="TAKEOFF", timeout=120)
        self.change_mode('FBWA')
        self.set_rc(3, 2000)  # throttle up to hold flying speed
        self.wait_level_flight()

        # elevator back (high RC2) demands nose-up in FBWA (nose-down when
        # the RC pitch input is reversed):
        pitch_sign = -1 if rc_pitch_reversed else 1
        self.start_subtest("elevator stick pitches %s" %
                           ("down (RC pitch reversed)" if rc_pitch_reversed else "up"))
        self.set_rc(2, 2000)
        self.wait_pitch(pitch_sign * 18, accuracy=18)  # window [0, 36] or [-36, 0]
        self.set_rc(2, 1500)
        self.wait_level_flight()

        # aileron left (low RC1) demands a left bank (roll input is never
        # reversed on these frames):
        self.start_subtest("aileron stick banks left")
        self.set_rc(1, 1000)
        self.wait_roll(-30, accuracy=30)  # window [-60, 0]
        self.set_rc(1, 1500)
        self.wait_level_flight()

    def check_rc_input_direction_vtol(self, rc_pitch_reversed=False):
        '''in QHOVER, confirm pilot pitch/roll stick leans the vehicle in the
        expected direction (sign check).  rc_pitch_reversed inverts the
        expected pitch response for models that reverse RC pitch input.'''
        # reset the sticks: an earlier frame leaves the throttle up, which
        # blocks arming ("Throttle (RC3) is not neutral") on the next one:
        self.set_rc_default()
        self.takeoff(alt=20, mode='QHOVER', timeout=60)

        # elevator back (high RC2) leans the nose up (down when reversed):
        pitch_sign = -1 if rc_pitch_reversed else 1
        self.start_subtest("elevator stick pitches %s" %
                           ("down (RC pitch reversed)" if rc_pitch_reversed else "up"))
        self.set_rc(2, 1800)
        self.wait_pitch(pitch_sign * 12, accuracy=15)  # window [-3, 27] or [-27, 3]
        self.set_rc(2, 1500)
        self.wait_pitch(0, accuracy=12)  # settle before the roll check

        # aileron left (low RC1) leans left (roll input is never reversed):
        self.start_subtest("aileron stick banks left")
        self.set_rc(1, 1200)
        self.wait_roll(-12, accuracy=15)  # window [-27, 3]
        self.set_rc(1, 1500)
        self.wait_roll(0, accuracy=12)  # settle

    def AutoLandMode(self):
        '''Test AUTOLAND mode'''
        self.set_parameters({
            "AUTOLAND_DIR_OFF": 45,
            "TERRAIN_FOLLOW": 1,
            "AUTOLAND_CLIMB": 300,
        })
        self.customise_SITL_commandline(["--home", "-35.362938,149.165085,585,173"])
        self.context_collect('STATUSTEXT')
        self.load_mission("autoland_mission.txt")
        self.install_terrain_handlers_context()
        self.change_mode("AUTO")
        self.wait_ready_to_arm()
        self.arm_vehicle()
        self.wait_text("Autoland direction", check_context=True)
        self.wait_waypoint(2, 2, max_dist_to_final_wp_m=100)
        self.change_mode("AUTOLAND")
        self.wait_disarmed(400)
        self.progress("Check TECS target at start of landing approach")
        dfreader = self.dfreader_for_current_onboard_log()
        last_tecs_target = None
        checking_tecs_target = False
        saw_tecs_target = False
        checked_tecs_target = False
        while True:
            m = dfreader.recv_match(type=['MSG', 'TECS'])
            if m is None:
                break
            if m.get_type() == 'MSG':
                if m.Message.startswith("Landing approach start"):
                    checking_tecs_target = True
                    saw_tecs_target = False
                elif m.Message.startswith("Landing glide slope"):
                    checked_tecs_target = checking_tecs_target and saw_tecs_target
                    checking_tecs_target = False
            else:
                if checking_tecs_target:
                    saw_tecs_target = True
                    if last_tecs_target is None:
                        raise NotAchievedException("No TECS target before landing approach start")
                    if abs(m.hin - last_tecs_target) > 5:
                        raise NotAchievedException(
                            "TECS height target changed at landing approach start: %f to %f" %
                            (last_tecs_target, m.hin))
                last_tecs_target = m.hin
        if not checked_tecs_target:
            raise NotAchievedException("Did not check TECS target before landing glide slope")
        self.progress("Check the landed heading matches takeoff plus offset")
        self.wait_heading(218, accuracy=5, timeout=1)
        loc = Location.latlon_only(-35.362938, 149.165085)
        if self.get_distance(loc, self.get_location()) > 35:
            raise NotAchievedException("Did not land close to home")
        # bit 0 of AUTOLAND_OPTIONS is AUTOLAND_DIR_ON_ARM, which takes the
        # direction from the compass at arming rather than from ground course
        # later on.  TKOFF_OPTIONS bit 1, set here before, is not a defined
        # bit at all.
        self.set_parameters({
            "AUTOLAND_OPTIONS": 1,
        })
        self.wait_ready_to_arm()
        self.set_autodisarm_delay(0)
        # the first arm put an "Autoland direction" into the collection, and
        # matching that one would say nothing about this arm
        self.context_clear_collection('STATUSTEXT')
        self.arm_vehicle()
        self.progress("Check the set dir on arm option")
        self.wait_text("Autoland direction", check_context=True)
        # disarm rather than leaving it to the auto-disarm which the
        # context-pop restore happens to re-enable
        self.disarm_vehicle()

    def RCDisableAirspeedUse(self):
        '''Test RC DisableAirspeedUse option'''
        self.set_parameter("RC9_OPTION", 106)
        self.delay_sim_time(5, reason="RC option to take effect")
        self.set_rc(9, 1000)
        self.wait_sensor_state(
            mavutil.mavlink.MAV_SYS_STATUS_SENSOR_DIFFERENTIAL_PRESSURE,
            True,
            True,
            True)
        self.set_rc(9, 2000)
        self.wait_sensor_state(
            mavutil.mavlink.MAV_SYS_STATUS_SENSOR_DIFFERENTIAL_PRESSURE,
            True,
            False,
            True)
        self.set_rc(9, 1000)
        self.wait_sensor_state(
            mavutil.mavlink.MAV_SYS_STATUS_SENSOR_DIFFERENTIAL_PRESSURE,
            True,
            True,
            True)

    def WatchdogHome(self):
        '''Ensure home is restored after watchdog reset'''
        if self.gdb:
            # we end up signalling the wrong process.  I think.
            # Probably need to have a "sitl_pid()" method to get the
            # ardupilot process's PID.
            self.progress("######## Skipping WatchdogHome test under GDB")
            return

        ex = None
        try:
            self.progress("Enabling watchdog")
            self.set_parameter("BRD_OPTIONS", 1 << 0)
            self.reboot_sitl()
            self.wait_ready_to_arm()
            self.progress("Explicitly setting home to a known location")
            orig_home = self.poll_home_position()
            new_home = orig_home
            new_home.latitude = new_home.latitude + 1000
            new_home.longitude = new_home.longitude + 2000
            new_home.altitude = new_home.altitude + 300000 # 300 metres
            self.run_cmd_int(
                mavutil.mavlink.MAV_CMD_DO_SET_HOME,
                p5=new_home.latitude,
                p6=new_home.longitude,
                p7=new_home.altitude/1000.0, # mm => m
            )
            old_bootcount = self.get_parameter('STAT_BOOTCNT')
            self.progress("Forcing watchdog reset")
            os.kill(self.sitl.pid, signal.SIGALRM)
            self.detect_and_handle_reboot(old_bootcount)
            self.wait_statustext("WDG:")
            self.wait_statustext("IMU1 is using GPS")  # won't be come armable
            self.progress("Verifying home position")
            post_reboot_home = self.poll_home_position()
            delta = self.get_distance_int(new_home, post_reboot_home)
            max_delta = 1
            if delta > max_delta:
                raise NotAchievedException(
                    "New home not where it should be (dist=%f) (want=%s) (got=%s)" %
                    (delta, str(new_home), str(post_reboot_home)))
        except Exception as e:  # noqa: BLE001
            self.print_exception_caught(e)
            ex = e

        # The SIGALRM above makes SITL putenv("SITL_WATCHDOG_RESET=1")
        # and exec itself, and reboot_sitl() execs too, so that variable
        # - and the internal error every boot then raises because of it -
        # follows this process for as long as it lives.  Whatever runs
        # next on this SITL cannot become armable:
        #     PreArm: Internal errors 0x800 l:243 watchdog_rst
        # Rebooting does not shake it off; only a new process does.
        # customise_SITL_commandline() starts one, and tells the
        # framework it did, so the tidy-up afterwards knows the SITL has
        # been replaced - doing the stop/start by hand here left the
        # next test with no vehicle at all.
        self.customise_SITL_commandline([])

        if ex is not None:
            raise ex

    # The gains a completed autotune saves.  The firmware writes these,
    # so the suite has no record of them and they would otherwise persist
    # for the rest of the session.
    autotune_saved_gains = [
        "PTCH2SRV_RMAX_DN", "PTCH2SRV_RMAX_UP", "PTCH2SRV_TCONST",
        "PTCH_RATE_D", "PTCH_RATE_FF", "PTCH_RATE_FLTD",
        "PTCH_RATE_FLTT", "PTCH_RATE_I", "PTCH_RATE_P",
        "RLL2SRV_RMAX", "RLL2SRV_TCONST",
        "RLL_RATE_D", "RLL_RATE_FF", "RLL_RATE_FLTD",
        "RLL_RATE_FLTT", "RLL_RATE_I", "RLL_RATE_P",
    ]

    def AUTOTUNE(self):
        '''Test AutoTune mode'''
        self.context_preserve_parameters(self.autotune_saved_gains)

        # Prior to 2026-07-15, the SITL airspeed sensor was reading about 5%
        # slower than actual during this test. We bump the scaling airspeed by
        # that same amount to get the same tune results as before.
        self.set_parameter("SCALING_SPEED", 15.8)

        self.run_autotune()

        # Values that are set to constants
        # If these are changed then the expected tune parameters should also change
        self.assert_parameter_value_pct("RLL2SRV_TCONST", 0.5, 0)
        self.assert_parameter_value_pct("RLL2SRV_RMAX", 75, 0)
        self.assert_parameter_value_pct("RLL_RATE_IMAX", 0.666, 0.01) # allow some small error to account for floating point stuff  # noqa:E501
        self.assert_parameter_value_pct("RLL_RATE_FLTT", 3.183, 0.01)
        self.assert_parameter_value_pct("RLL_RATE_FLTE", 0, 0)
        self.assert_parameter_value_pct("RLL_RATE_FLTD", 10.0, 0)
        self.assert_parameter_value_pct("RLL_RATE_SMAX", 150.0, 0)

        self.assert_parameter_value_pct("PTCH2SRV_TCONST", 0.75, 0)
        self.assert_parameter_value_pct("PTCH2SRV_RMAX_UP", 75, 0)
        self.assert_parameter_value_pct("PTCH2SRV_RMAX_DN", 75, 0)
        self.assert_parameter_value_pct("PTCH_RATE_IMAX", 0.666, 0.01)
        self.assert_parameter_value_pct("PTCH_RATE_FLTT", 2.122, 0.01)
        self.assert_parameter_value_pct("PTCH_RATE_FLTE", 0, 0)
        self.assert_parameter_value_pct("PTCH_RATE_FLTD", 10, 0)
        self.assert_parameter_value_pct("PTCH_RATE_SMAX", 150, 0)

        # Check tuned values, targets derived from running tests multiple times and taking average
        # Expect within 2%
        # Note that I is not checked directly, its value is derived from P, FF, and TCONST which are all checked.
        self.assert_parameter_value_pct("RLL_RATE_P", 1.222702146, 2)
        self.assert_parameter_value_pct("RLL_RATE_FF", 0.229291457, 2)
        self.assert_parameter_value_pct("RLL_RATE_D", 0.070284024, 2)

        self.assert_parameter_value_pct("PTCH_RATE_FF", 0.503520715, 5)

        # PTCH_RATE_P solutions, most likely to least likely: 1.746 (~99%), 1.343 (~1%), 2.270 (<1%)
        acceptable_ptch_rate_p = [1.746079683, 1.343138218, 2.26990366]
        ptch_rate_p = self.get_parameter("PTCH_RATE_P")
        if not any(abs(ptch_rate_p - v) <= v * 0.02 for v in acceptable_ptch_rate_p):
            raise NotAchievedException("PTCH_RATE_P=%f is not an expected value" % ptch_rate_p)

        # PTCH_RATE_D solutions, most likely to least likely: 0.108 (~99%), 0.141 (<1%), 0.049 (<1%), 0.0836 (<1%), 0.038 (<1%)
        acceptable_ptch_rate_d = [0.108, 0.141, 0.049, 0.0836, 0.0380]
        ptch_rate_d = self.get_parameter("PTCH_RATE_D")
        if not any(abs(ptch_rate_d - v) <= v * 0.02 for v in acceptable_ptch_rate_d):
            raise NotAchievedException("PTCH_RATE_D=%f is not an expected value" % ptch_rate_d)

    def run_autotune(self):
        self.takeoff(100)
        self.change_mode('AUTOTUNE')
        self.context_collect('STATUSTEXT')
        tstart = self.get_sim_time()
        axis = "Roll"
        rc_value = 1000
        while True:
            timeout = 600
            if self.get_sim_time_cached() - tstart > timeout:
                raise NotAchievedException("Did not complete within %u seconds" % timeout)
            m = self.statustext_in_collections("%s: Finished" % axis)
            if m is not None:
                self.progress("Got %s" % str(m))
                if axis == "Roll":
                    axis = "Pitch"
                    # Center sticks to allow roll to return to neutral before starting pitch
                    self.set_rc_from_map({1: 1500, 2: 1500})
                    self.delay_sim_time(15, reason="vehicle to stabilise between tune axes")

                    # Reset toggle value so the initial input is in a consistent direction
                    rc_value = 1000

                elif axis == "Pitch":
                    break
                else:
                    raise ValueError("Bug: %s" % axis)
            # clear collected statustexts so the next poll stays cheap; the
            # autopilot re-sends "<axis>: Finished" continuously so we won't
            # miss it
            self.context_clear_collection("STATUSTEXT")
            self.delay_sim_time(2, reason="autotune iteration")

            if rc_value == 1000:
                rc_value = 2000
            elif rc_value == 2000:
                rc_value = 1000
            else:
                raise ValueError("Bug")

            if axis == "Roll":
                self.set_rc_from_map({1: rc_value, 2: 1500})
            elif axis == "Pitch":
                self.set_rc_from_map({1: 1500, 2: rc_value})
            else:
                raise ValueError("Bug")

        tdelta = self.get_sim_time() - tstart
        self.progress("Finished in %0.1f seconds" % (tdelta,))

        self.set_rc_from_map({1: 1500, 2: 1500})

        self.change_mode('FBWA')
        self.fly_home_land_and_disarm(timeout=tdelta+240)

    def AutotuneFiltering(self):
        '''Test AutoTune mode with filter updates disabled'''
        self.context_preserve_parameters(self.autotune_saved_gains)
        self.set_parameters({
            "AUTOTUNE_OPTIONS": 3,
            # some filtering is required for autotune to complete
            "RLL_RATE_FLTD": 10,
            "PTCH_RATE_FLTD": 10,
            "RLL_RATE_FLTT": 20,
            "PTCH_RATE_FLTT": 20,
        })
        self.run_autotune()

    def LandingDrift(self):
        '''Circuit with baro drift'''
        self.customise_SITL_commandline([], wipe=True)

        self.set_analog_rangefinder_parameters()

        self.set_parameters({
            "SIM_BARO_DRIFT": -0.02,
            "SIM_TERRAIN": 0,
            "RNGFND_LANDING": 1,
            "LAND_SLOPE_RCALC": 2,
            "LAND_ABORT_DEG": 1,
        })

        self.reboot_sitl()

        self.wait_ready_to_arm()
        self.arm_vehicle()

        # Load and start mission
        self.load_mission("ap-circuit.txt", strict=True)
        self.set_current_waypoint(1, check_afterwards=True)
        self.change_mode('AUTO')
        self.wait_current_waypoint(1, timeout=5)
        self.wait_groundspeed(0, 10, timeout=5)

        # Wait for landing waypoint
        self.wait_current_waypoint(9, timeout=1200)

        # Wait for landing restart
        self.wait_current_waypoint(5, timeout=60)

        # Wait for landing waypoint (second attempt)
        self.wait_current_waypoint(9, timeout=1200)

        self.wait_disarmed(timeout=180)

    def TakeoffBadLaunchReport(self):
        '''a launch refused for its attitude is reported, but not on every loop'''
        self.customise_SITL_commandline(
            [],
            model='plane-catapult',
        )
        self.set_parameters({
            "TKOFF_THR_MINACC": 3.0,
            # the board declared rolled 45 degrees: the AHRS sees the plane rolled past the
            # launch attitude check's 30 degrees, while the catapult still pushes along X
            "AHRS_ORIENTATION": 42,  # Roll45
            # keep the ailerons still: after AutoLandMode has loaded a terrain tile, AUTO
            # levelled the airframe under the check's 30 degrees during the push and the
            # launch fired
            "SERVO1_FUNCTION": 0,
        })
        self.reboot_sitl()
        self.wait_ready_to_arm()
        self.upload_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 50),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 500, 0, 50),
        ])
        self.change_mode('AUTO')
        self.arm_vehicle()

        self.context_collect('STATUSTEXT')
        self.set_servo(7, 2000)  # throw the catapult
        self.wait_statustext("Bad launch AUTO", check_context=True, timeout=30)
        self.delay_sim_time(5, reason="let the catapult's push end")
        texts = [m.text for m in self.context_collection('STATUSTEXT')]
        self.disarm_vehicle(force=True)

        if any(t.startswith("Triggered AUTO") for t in texts):
            raise NotAchievedException("the launch was not refused")
        # the catapult pushes for 2 s, so a report every 2 s allows two
        reports_max = 2
        reports = [t for t in texts if t.startswith("Bad launch AUTO")]
        self.progress("%u Bad launch AUTO reports" % len(reports))
        if len(reports) > reports_max:
            raise NotAchievedException("%u Bad launch AUTO reports (max %u)" % (len(reports), reports_max))
        # the report says which attitude failed: the roll the board's rotation gives
        match = re.match(r"Bad launch AUTO, pitch -?\d+ roll (-?\d+)$", reports[0])
        if match is None or abs(abs(int(match.group(1))) - 45) > 5:
            raise NotAchievedException("report does not give the 45 degree roll: %s" % reports[0])

    def TakeoffAuto1(self):
        '''Test the behaviour of an AUTO takeoff, pt1.'''
        '''
        Conditions:
        - ARSPD_USE=1
        - TKOFF_OPTIONS[0]=0
        - TKOFF_THR_MAX < THR_MAX
        '''

        self.customise_SITL_commandline(
            [],
            model='plane-catapult',
        )
        self.set_parameters({
            "ARSPD_USE": 1.0,
            "THR_MAX": 100.0,
            "TKOFF_THR_MAX": 80.0,
            "TKOFF_THR_MINACC": 3.0,
            "TECS_PITCH_MAX": 35.0,
            "PTCH_LIM_MAX_DEG": 35.0,
            "RTL_AUTOLAND": 2, # The mission contains a DO_LAND_START item.
        })

        # Load and start mission. It contains a MAV_CMD_NAV_TAKEOFF item at 100m.
        self.wait_ready_to_arm()

        # Load and start mission. It contains a MAV_CMD_NAV_TAKEOFF item at 100m.
        self.load_mission("catapult.txt", strict=True)
        self.change_mode('AUTO')

        self.arm_vehicle()

        # Throw the catapult.
        self.set_servo(7, 2000)

        # Wait until we're midway through the climb.
        test_alt = 50
        self.wait_altitude(test_alt, test_alt+2, relative=True)

        # Ensure that by then the aircraft still goes at max allowed throttle.
        target_throttle = 1000+10*(self.get_parameter("TKOFF_THR_MAX"))
        self.assert_servo_channel_range(3, target_throttle-10, target_throttle+10)

        # Wait for landing waypoint.
        self.wait_current_waypoint(11, timeout=1200)
        self.wait_disarmed(120)

    def TakeoffAuto2(self):
        '''Test the behaviour of an AUTO takeoff, pt2.'''
        '''
        Conditions:
        - ARSPD_USE=0
        - TKOFF_OPTIONS[0]=0
        - TKOFF_THR_MAX > THR_MAX
        '''

        self.customise_SITL_commandline(
            [],
            model='plane-catapult',
        )
        self.set_parameters({
            "ARSPD_USE": 0.0,
            "THR_MAX": 80.0,
            "TKOFF_THR_MAX": 100.0,
            "TKOFF_THR_MINACC": 3.0,
            "TECS_PITCH_MAX": 35.0,
            "PTCH_LIM_MAX_DEG": 35.0,
            "RTL_AUTOLAND": 2, # The mission contains a DO_LAND_START item.
        })

        # Load and start mission. It contains a MAV_CMD_NAV_TAKEOFF item at 100m.
        self.wait_ready_to_arm()

        # Load and start mission. It contains a MAV_CMD_NAV_TAKEOFF item at 100m.
        self.load_mission("catapult.txt", strict=True)
        self.change_mode('AUTO')

        self.arm_vehicle()

        # Throw the catapult.
        self.set_servo(7, 2000)

        # Wait until we're midway through the climb.
        test_alt = 50
        self.wait_altitude(test_alt, test_alt+2, relative=True)

        # Ensure that by then the aircraft still goes at max allowed throttle.
        target_throttle = 1000+10*(self.get_parameter("TKOFF_THR_MAX"))
        self.assert_servo_channel_range(3, target_throttle-10, target_throttle+10)

        # Wait for landing waypoint.
        self.wait_current_waypoint(11, timeout=1200)
        self.wait_disarmed(120)

    def TakeoffAuto3(self):
        '''Test the behaviour of an AUTO takeoff, pt3.'''
        '''
        Conditions:
        - ARSPD_USE=1
        - TKOFF_OPTIONS[0]=1
        '''

        self.customise_SITL_commandline(
            [],
            model='plane-catapult',
        )
        self.set_parameters({
            "ARSPD_USE": 1.0,
            "THR_MAX": 80.0,
            "THR_MIN": 0.0,
            "TKOFF_OPTIONS": 1.0,
            "TKOFF_THR_MAX": 100.0,
            "TKOFF_THR_MINACC": 3.0,
            "TECS_PITCH_MAX": 35.0,
            "TKOFF_THR_MAX_T": 3.0,
            "PTCH_LIM_MAX_DEG": 35.0,
            "RTL_AUTOLAND": 2, # The mission contains a DO_LAND_START item.
        })

        # Load and start mission. It contains a MAV_CMD_NAV_TAKEOFF item at 100m.
        self.wait_ready_to_arm()

        # Load and start mission. It contains a MAV_CMD_NAV_TAKEOFF item at 100m.
        self.load_mission("catapult.txt", strict=True)
        self.change_mode('AUTO')

        self.arm_vehicle()

        # Throw the catapult.
        self.set_servo(7, 2000)

        # Ensure that TKOFF_THR_MAX_T is respected.
        self.delay_sim_time(self.get_parameter("TKOFF_THR_MAX_T")-1, reason="takeoff max throttle period")
        target_throttle = 1000+10*(self.get_parameter("TKOFF_THR_MAX"))
        self.assert_servo_channel_range(3, target_throttle-10, target_throttle+10)

        # Ensure that after that the aircraft does not go full throttle anymore.
        test_alt = 50
        self.wait_altitude(test_alt, test_alt+2, relative=True)
        w = vehicle_test_suite.WaitAndMaintainServoChannelValue(
            self,
            3,  # throttle
            1000+10*self.get_parameter("TKOFF_THR_MAX")-10,
            comparator=operator.lt,
            minimum_duration=1,
        )
        w.run()

        # Wait for landing waypoint.
        self.wait_current_waypoint(11, timeout=1200)
        self.wait_disarmed(120)

    def TakeoffAuto4(self):
        '''Test the behaviour of an AUTO takeoff, pt4.'''
        '''
        Conditions:
        - ARSPD_USE=0
        - TKOFF_OPTIONS[0]=1
        '''

        self.customise_SITL_commandline(
            [],
            model='plane-catapult',
        )
        self.set_parameters({
            "ARSPD_USE": 0.0,
            "THR_MAX": 80.0,
            "THR_MIN": 0.0,
            "TKOFF_OPTIONS": 1.0,
            "TKOFF_THR_MAX": 100.0,
            "TKOFF_THR_MINACC": 3.0,
            "TECS_PITCH_MAX": 35.0,
            "TKOFF_THR_MAX_T": 3.0,
            "PTCH_LIM_MAX_DEG": 35.0,
            "RTL_AUTOLAND": 2, # The mission contains a DO_LAND_START item.
        })

        self.wait_ready_to_arm()

        # Load and start mission. It contains a MAV_CMD_NAV_TAKEOFF item at 100m.
        self.load_mission("catapult.txt", strict=True)
        self.change_mode('AUTO')

        self.arm_vehicle()

        # Throw the catapult.
        self.set_servo(7, 2000)

        # Ensure that TKOFF_THR_MAX_T is respected.
        self.delay_sim_time(self.get_parameter("TKOFF_THR_MAX_T")-1, reason="takeoff max throttle period")
        target_throttle = 1000+10*(self.get_parameter("TKOFF_THR_MAX"))
        self.assert_servo_channel_range(3, target_throttle-10, target_throttle+10)

        # Ensure that after that the aircraft still goes to maximum throttle.
        test_alt = 50
        self.wait_altitude(test_alt, test_alt+2, relative=True)
        target_throttle = 1000+10*(self.get_parameter("TKOFF_THR_MAX"))
        self.assert_servo_channel_range(3, target_throttle-10, target_throttle+10)

        # Wait for landing waypoint.
        self.wait_current_waypoint(11, timeout=1200)
        self.wait_disarmed(120)

    def FBWATaildraggerTakeoff(self):
        '''Test the FBWA taildragger takeoff RC option'''
        tdrag_elev = 50
        tdrag_spd1 = 10
        self.set_parameters({
            "RC9_OPTION": 95,  # FBWA taildragger takeoff mode
            "TKOFF_TDRAG_ELEV": tdrag_elev,
            "TKOFF_TDRAG_SPD1": tdrag_spd1,
        })
        self.set_rc(9, 1000)

        # work out the elevator output expected while the tail is held down
        trim = self.get_parameter("SERVO2_TRIM")
        if self.get_parameter("SERVO2_REVERSED") == 0:
            travel = self.get_parameter("SERVO2_MAX") - trim
        else:
            travel = self.get_parameter("SERVO2_MIN") - trim
        hold_pwm = int(trim + travel * tdrag_elev * 0.01)

        def set_tdrag_switch(pwm):
            # switch changes are debounced, hold the position for long enough to be seen
            self.set_rc(9, pwm)
            self.delay_sim_time(0.5, reason="switch debounce")

        def assert_tail_held():
            # elevator should be held at the fixed value whatever the stick is doing
            for pitch_input in 1000, 2000, 1500:
                self.set_rc(2, pitch_input)
                self.delay_sim_time(1, reason="elevator output to settle")
                self.wait_servo_channel_value(2, hold_pwm, epsilon=2)

        def assert_tail_not_held():
            # nose-down stick should give an elevator output on the
            # other side of trim to the tail hold value
            self.set_rc(2, 2000)
            self.delay_sim_time(1, reason="elevator output to settle")
            if hold_pwm > trim:
                self.wait_servo_channel_value(2, trim, comparator=operator.lt)
            else:
                self.wait_servo_channel_value(2, trim, comparator=operator.gt)
            self.set_rc(2, 1500)

        self.change_mode("FBWA")
        self.wait_ready_to_arm()
        self.arm_vehicle()
        assert_tail_not_held()

        self.context_collect('STATUSTEXT')
        self.context_collect('ATTITUDE')
        self.context_set_message_rate_hz('EXTENDED_SYS_STATE', 10)

        def wait_landed():
            self.wait_extended_sys_state(
                mavutil.mavlink.MAV_VTOL_STATE_UNDEFINED,
                mavutil.mavlink.MAV_LANDED_STATE_ON_GROUND,
                timeout=120,
            )

        self.start_subtest("Switch is refused in AUTOTUNE, which runs the FBWA update")
        self.change_mode("AUTOTUNE")
        set_tdrag_switch(2000)
        self.wait_statustext("FBWA tdrag: not in FBWA", check_context=True)
        if self.statustext_in_collections("FBWA tdrag mode"):
            raise NotAchievedException("Tail hold enabled in AUTOTUNE")
        assert_tail_not_held()

        self.start_subtest("Switch raised before entering FBWA does not hold the tail on entry")
        self.change_mode("FBWA")
        assert_tail_not_held()
        set_tdrag_switch(1000)
        self.context_clear_collection('STATUSTEXT')

        self.start_subtest("Switch works in FBWA after being above TKOFF_TDRAG_SPD1 in another mode")
        self.change_mode("MANUAL")
        self.set_rc(3, 2000)
        self.wait_airspeed(tdrag_spd1 + 2, 100)
        self.set_rc(3, 1000)
        self.wait_groundspeed(0, 1, timeout=120)
        self.change_mode("FBWA")
        wait_landed()
        set_tdrag_switch(2000)
        self.wait_statustext("FBWA tdrag mode", check_context=True)
        assert_tail_held()
        self.change_mode("MANUAL")
        set_tdrag_switch(1000)
        self.change_mode("FBWA")
        assert_tail_not_held()
        self.context_clear_collection('STATUSTEXT')

        self.start_subtest("Switch is refused if TKOFF_TDRAG_ELEV is zero")
        self.set_parameter("TKOFF_TDRAG_ELEV", 0)
        set_tdrag_switch(2000)
        self.wait_statustext("FBWA tdrag: TKOFF_TDRAG_ELEV is zero", check_context=True)
        if self.statustext_in_collections("FBWA tdrag mode"):
            raise NotAchievedException("Tail hold enabled with TKOFF_TDRAG_ELEV zero")
        set_tdrag_switch(1000)
        self.set_parameter("TKOFF_TDRAG_ELEV", tdrag_elev)
        self.context_clear_collection('STATUSTEXT')

        self.start_subtest("Switch enables the tail hold")

        def max_collected_pitch():
            # the nose comes up quickly and the last ATTITUDE received
            # before the tail hold ends can be well short of the 10
            # degree limit, give it time to arrive
            self.delay_sim_time(0.5, reason="attitude to be received")
            return max(math.degrees(m.pitch) for m in self.context_collection('ATTITUDE'))
        set_tdrag_switch(2000)
        self.wait_statustext("FBWA tdrag mode", check_context=True)
        assert_tail_held()

        self.start_subtest("Tail hold is latched when the switch is lowered")
        set_tdrag_switch(1000)
        assert_tail_held()

        self.start_subtest("Tail hold is cleared by a mode change")
        self.change_mode("MANUAL")
        self.change_mode("FBWA")
        assert_tail_not_held()

        self.start_subtest("Tail hold ends when airspeed passes TKOFF_TDRAG_SPD1")
        self.context_clear_collection('STATUSTEXT')
        set_tdrag_switch(2000)
        self.wait_statustext("FBWA tdrag mode", check_context=True)
        assert_tail_held()
        initial_pitch = math.degrees(self.assert_receive_message('ATTITUDE').pitch)
        self.context_clear_collection('ATTITUDE')
        self.set_rc(3, 2000)
        self.wait_statustext("FBWA tdrag off", check_context=True, timeout=30)
        # the tail hold also ends if the pitch rises 10 degrees above
        # the initial pitch, make sure it was the airspeed that ended it
        airspeed = self.assert_receive_message('VFR_HUD').airspeed
        pitch = max_collected_pitch()
        self.progress(f"Tail hold ended at {airspeed:.1f}m/s, max pitch {pitch:.1f} (initial {initial_pitch:.1f})")
        if pitch > initial_pitch + 5:
            raise NotAchievedException("Tail hold ended by pitch rather than airspeed")
        if airspeed > tdrag_spd1 + 5:
            raise NotAchievedException("Tail hold ended above TKOFF_TDRAG_SPD1")
        # the airspeed is read after the tail hold has ended, at full
        # throttle it is a couple of m/s above the speed it ended at
        if airspeed < tdrag_spd1:
            raise NotAchievedException("Tail hold ended below TKOFF_TDRAG_SPD1")
        assert_tail_not_held()

        self.start_subtest("Tail hold can not be enabled above TKOFF_TDRAG_SPD1")
        self.context_clear_collection('STATUSTEXT')
        set_tdrag_switch(1000)
        set_tdrag_switch(2000)
        self.wait_statustext("FBWA tdrag: airspeed too high", check_context=True)
        if self.statustext_in_collections("FBWA tdrag mode"):
            raise NotAchievedException("Tail hold enabled above TKOFF_TDRAG_SPD1")

        self.start_subtest("Tail hold ends when the pitch rises 10 degrees")
        self.set_rc(3, 1000)
        set_tdrag_switch(1000)
        self.disarm_vehicle(force=True)
        self.reboot_sitl()
        # a speed which will not be reached before the nose comes up
        tdrag_spd1 = 40
        self.set_parameter("TKOFF_TDRAG_SPD1", tdrag_spd1)
        # wait for the attitude to settle before entering FBWA, the
        # pitch moving as it initialises can end the tail hold
        self.wait_ready_to_arm()
        self.change_mode("FBWA")
        set_tdrag_switch(2000)
        self.wait_statustext("FBWA tdrag mode", check_context=True)
        self.arm_vehicle()
        assert_tail_held()
        initial_pitch = math.degrees(self.assert_receive_message('ATTITUDE').pitch)
        self.context_clear_collection('ATTITUDE')
        # a refused mode change must not move the pitch the limit is
        # measured from, keep trying to enter THERMAL which is refused
        # as soaring is not enabled. Run in real time so the requests
        # keep arriving as the nose comes up
        self.set_parameter("SIM_SPEEDUP", 1)
        self.set_rc(3, 2000)
        last_mode_request = 0

        def request_refused_mode_change():
            nonlocal last_mode_request
            now = self.get_sim_time_cached()
            if now - last_mode_request < 0.05:
                return
            last_mode_request = now
            self.send_cmd(
                mavutil.mavlink.MAV_CMD_DO_SET_MODE,
                p1=mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                p2=self.get_mode_from_mode_mapping("THERMAL"),
                quiet=True,
            )

        self.wait_statustext(
            "FBWA tdrag off",
            check_context=True,
            timeout=30,
            the_function=request_refused_mode_change,
        )
        self.wait_mode("FBWA")
        if not self.statustext_in_collections("Flight mode change failed"):
            raise NotAchievedException("Mode change was not refused")
        airspeed = self.assert_receive_message('VFR_HUD').airspeed
        pitch = max_collected_pitch()
        self.progress(f"Tail hold ended at {airspeed:.1f}m/s, max pitch {pitch:.1f} (initial {initial_pitch:.1f})")
        if airspeed >= tdrag_spd1:
            raise NotAchievedException("Tail hold ended by airspeed rather than pitch")
        if pitch < initial_pitch + 5:
            raise NotAchievedException("Tail hold ended without the pitch rising")
        if pitch > initial_pitch + 40:
            raise NotAchievedException("Tail hold ended late, pitch limit moved by refused mode change")
        self.wait_servo_channel_value(2, hold_pwm, comparator=operator.ne)

        self.start_subtest("Tail hold is not enabled again until the switch is lowered")
        self.delay_sim_time(2, reason="tail hold to be enabled again")
        enable_count = len([m for m in self.context_collection('STATUSTEXT') if "FBWA tdrag mode" in m.text])
        if enable_count != 1:
            raise NotAchievedException(f"Tail hold enabled {enable_count} times with the switch held high")

        self.start_subtest("An out of range switch reading does not count as lowering the switch")
        # the switch going high again is reported whether it enables
        # the tail hold or is refused, so any message means the out of
        # range reading was taken as the switch being lowered
        self.context_clear_collection('STATUSTEXT')
        for bad_pwm in 700, 2250:
            self.set_rc(9, bad_pwm)
            self.delay_sim_time(0.5, reason="out of range reading to be seen")
            set_tdrag_switch(2000)
            self.delay_sim_time(1, reason="switch going high to be reported")
            if self.statustext_in_collections("FBWA tdrag"):
                raise NotAchievedException(f"Switch reading of {bad_pwm} was taken as lowering the switch")

        self.start_subtest("Switch is refused in flight")
        self.context_clear_collection('STATUSTEXT')
        set_tdrag_switch(1000)
        set_tdrag_switch(2000)
        self.wait_statustext("FBWA tdrag: must be landed", check_context=True)
        if self.statustext_in_collections("FBWA tdrag mode"):
            raise NotAchievedException("Tail hold enabled in flight")

        self.set_rc(3, 1000)
        self.disarm_vehicle(force=True)

    def TakeoffTaildragger(self):
        '''Test the taildragger tail hold in TAKEOFF mode'''
        tdrag_elev = 50
        tdrag_spd1 = 10
        self.set_parameters({
            "TKOFF_TDRAG_ELEV": tdrag_elev,
            "TKOFF_TDRAG_SPD1": tdrag_spd1,
        })

        # work out the elevator output expected while the tail is held down
        trim = self.get_parameter("SERVO2_TRIM")
        if self.get_parameter("SERVO2_REVERSED") == 0:
            travel = self.get_parameter("SERVO2_MAX") - trim
        else:
            travel = self.get_parameter("SERVO2_MIN") - trim
        hold_pwm = int(trim + travel * tdrag_elev * 0.01)

        self.change_mode("TAKEOFF")
        self.wait_ready_to_arm()
        self.arm_vehicle()

        self.start_subtest("Tail is held down at the start of the takeoff")
        self.wait_servo_channel_value(2, hold_pwm, epsilon=2, timeout=5)

        self.start_subtest("Tail is still held down below TKOFF_TDRAG_SPD1")
        self.wait_airspeed(tdrag_spd1 - 5, tdrag_spd1 - 2)
        self.wait_servo_channel_value(2, hold_pwm, epsilon=2)

        self.start_subtest("Tail is released above TKOFF_TDRAG_SPD1")
        self.wait_airspeed(tdrag_spd1 + 1, 100)
        self.wait_servo_channel_value(2, hold_pwm, comparator=operator.ne)

        self.start_subtest("Takeoff completes")
        self.wait_altitude(20, 200, relative=True, timeout=60)

        self.disarm_vehicle(force=True)

    def TakeoffTakeoff1(self):
        '''Test the behaviour of a takeoff in TAKEOFF mode, pt1.'''
        '''
        Conditions:
        - ARSPD_USE=1
        - TKOFF_OPTIONS[0]=0
        - TKOFF_THR_MAX < THR_MAX
        '''

        self.customise_SITL_commandline(
            [],
            model='plane-catapult',
        )
        self.set_parameters({
            "ARSPD_USE": 1.0,
            "THR_MAX": 100.0,
            "TKOFF_LVL_ALT": 30.0,
            "TKOFF_ALT": 80.0,
            "TKOFF_OPTIONS": 0.0,
            "TKOFF_THR_MINACC": 3.0,
            "TKOFF_THR_MAX": 80.0,
            "TECS_PITCH_MAX": 35.0,
            "PTCH_LIM_MAX_DEG": 35.0,
        })
        self.change_mode("TAKEOFF")

        self.wait_ready_to_arm()
        self.arm_vehicle()

        # Throw the catapult.
        self.set_servo(7, 2000)

        # Check whether we're at max throttle below TKOFF_LVL_ALT.
        test_alt = self.get_parameter("TKOFF_LVL_ALT")-10
        self.wait_altitude(test_alt, test_alt+2, relative=True)
        target_throttle = 1000+10*(self.get_parameter("TKOFF_THR_MAX"))
        self.assert_servo_channel_range(3, target_throttle-10, target_throttle+10)

        # Check whether we're still at max throttle past TKOFF_LVL_ALT.
        test_alt = self.get_parameter("TKOFF_LVL_ALT")+10
        self.wait_altitude(test_alt, test_alt+2, relative=True)
        target_throttle = 1000+10*(self.get_parameter("TKOFF_THR_MAX"))
        self.assert_servo_channel_range(3, target_throttle-10, target_throttle+10)

        # Wait for the takeoff to complete.
        target_alt = self.get_parameter("TKOFF_ALT")
        self.wait_altitude(target_alt-5, target_alt, relative=True)

        # Wait a bit for the Takeoff altitude to settle.
        self.delay_sim_time(5, reason="takeoff altitude to settle")

        self.fly_home_land_and_disarm()

    def TakeoffTakeoff2(self):
        '''Test the behaviour of a takeoff in TAKEOFF mode, pt2.'''
        '''
        Conditions:
        - ARSPD_USE=1
        - TKOFF_OPTIONS[0]=1
        - TKOFF_THR_MAX < THR_MAX
        '''

        self.customise_SITL_commandline(
            [],
            model='plane-catapult',
        )
        self.set_parameters({
            "ARSPD_USE": 1.0,
            "THR_MAX": 100.0,
            "TKOFF_LVL_ALT": 30.0,
            "TKOFF_ALT": 80.0,
            "TKOFF_OPTIONS": 1.0,
            "TKOFF_THR_MINACC": 3.0,
            "TKOFF_THR_MAX": 80.0,
            "TECS_PITCH_MAX": 35.0,
            "PTCH_LIM_MAX_DEG": 35.0,
        })
        self.change_mode("TAKEOFF")

        self.wait_ready_to_arm()
        self.arm_vehicle()

        # Throw the catapult.
        self.set_servo(7, 2000)

        # Check whether we're at max throttle below TKOFF_LVL_ALT.
        test_alt = self.get_parameter("TKOFF_LVL_ALT")-10
        self.wait_altitude(test_alt, test_alt+2, relative=True)
        target_throttle = 1000+10*(self.get_parameter("TKOFF_THR_MAX"))
        self.assert_servo_channel_range(3, target_throttle-10, target_throttle+10)

        # Check whether we've receded from max throttle past TKOFF_LVL_ALT.
        test_alt = self.get_parameter("TKOFF_LVL_ALT")+10
        self.wait_altitude(test_alt, test_alt+2, relative=True)
        thr_min = 1000+10*(self.get_parameter("TKOFF_THR_MIN"))-1
        thr_max = 1000+10*(self.get_parameter("TKOFF_THR_MAX"))-10
        self.assert_servo_channel_range(3, thr_min, thr_max)

        # Wait for the takeoff to complete.
        target_alt = self.get_parameter("TKOFF_ALT")
        self.wait_altitude(target_alt-5, target_alt, relative=True)

        # Wait a bit for the Takeoff altitude to settle.
        self.delay_sim_time(5, reason="takeoff altitude to settle")

        self.fly_home_land_and_disarm()

    def TakeoffTakeoff3(self):
        '''Test the behaviour of a takeoff in TAKEOFF mode, pt3.'''
        '''
        This is the same as case #1, but with disabled airspeed sensor.

        Conditions:
        - ARSPD_USE=0
        - TKOFF_OPTIONS[0]=0
        - TKOFF_THR_MAX < THR_MAX
        '''

        self.customise_SITL_commandline(
            [],
            model='plane-catapult',
        )
        self.set_parameters({
            "ARSPD_USE": 0.0,
            "THR_MAX": 100.0,
            "TKOFF_DIST": 400.0,
            "TKOFF_LVL_ALT": 30.0,
            "TKOFF_ALT": 100.0,
            "TKOFF_OPTIONS": 0.0,
            "TKOFF_THR_MINACC": 3.0,
            "TKOFF_THR_MAX": 80.0,
            "TECS_PITCH_MAX": 35.0,
            "PTCH_LIM_MAX_DEG": 35.0,
        })
        self.change_mode("TAKEOFF")

        self.wait_ready_to_arm()
        self.arm_vehicle()

        # Throw the catapult.
        self.set_servo(7, 2000)

        # we expect to maintain this throttle level past the takeoff
        # altitude through to our takeoff altitude:
        expected_takeoff_throttle = 1000+10*self.get_parameter("TKOFF_THR_MAX")

        # Check whether we're at max throttle below TKOFF_LVL_ALT.
        test_alt = self.get_parameter("TKOFF_LVL_ALT")-10
        self.wait_altitude(test_alt, test_alt+2, relative=True)
        w = vehicle_test_suite.WaitAndMaintainServoChannelValue(
            self,
            3,  # throttle
            expected_takeoff_throttle,
            epsilon=10,
            minimum_duration=1,
        )
        w.run()

        # Check whether we're still at max throttle past TKOFF_LVL_ALT.
        test_alt = self.get_parameter("TKOFF_LVL_ALT")+10
        self.wait_altitude(test_alt, test_alt+2, relative=True)

        w = vehicle_test_suite.WaitAndMaintainServoChannelValue(
            self,
            3,  # throttle
            expected_takeoff_throttle,
            epsilon=10,
            minimum_duration=1,
        )
        w.run()

        # Wait for the takeoff to complete.
        target_alt = self.get_parameter("TKOFF_ALT")
        self.wait_altitude(target_alt-2.5, target_alt+2.5, relative=True, minimum_duration=10, timeout=30)

        self.reboot_sitl(force=True)

    def TakeoffTakeoff4(self):
        '''Test the behaviour of a takeoff in TAKEOFF mode, pt4.'''
        '''
        This is the same as case #3, but with almost stock parameters and without a catapult.

        Conditions:
        - ARSPD_USE=0
        '''

        self.customise_SITL_commandline(
            [],
            model='plane-catapult',
        )
        self.set_parameters({
            "ARSPD_USE": 0.0,
            "TKOFF_LVL_ALT": 30,
        })
        self.change_mode("TAKEOFF")

        self.wait_ready_to_arm()
        self.arm_vehicle()

        # Check whether we're at max throttle below TKOFF_LVL_ALT.
        test_alt = self.get_parameter("TKOFF_LVL_ALT")-10
        self.wait_altitude(test_alt, test_alt+2, relative=True)
        target_throttle = 1000+10*(self.get_parameter("THR_MAX"))
        self.assert_servo_channel_range(3, target_throttle-10, target_throttle+10)

        # Check whether we're still at max throttle past TKOFF_LVL_ALT.
        test_alt = self.get_parameter("TKOFF_LVL_ALT")+10
        self.wait_altitude(test_alt, test_alt+2, relative=True)
        target_throttle = 1000+10*(self.get_parameter("THR_MAX"))
        self.assert_servo_channel_range(3, target_throttle-10, target_throttle+10)

        # Wait for the takeoff to complete.
        target_alt = self.get_parameter("TKOFF_ALT")
        self.wait_altitude(target_alt-5, target_alt, relative=True)

        # Wait a bit for the Takeoff altitude to settle.
        self.delay_sim_time(5, reason="takeoff altitude to settle")

        self.fly_home_land_and_disarm()

    def TakeoffTakeoff5(self):
        '''Test the behaviour of a takeoff with no compass'''
        self.set_parameters({
            "COMPASS_USE": 0,
            "COMPASS_USE2": 0,
            "COMPASS_USE3": 0,
        })
        start_loc = SITL_START_LOCATION
        start_heading = 175
        self.customise_SITL_commandline(["--home=%.9f,%.9f,%.2f,%.1f" % (
            start_loc.lat,
            start_loc.lng,
            start_loc.get_alt_m(AltFrame.ABSOLUTE),
            start_heading)])
        self.reboot_sitl()
        self.change_mode("TAKEOFF")

        # waiting for the EKF to be happy won't work
        self.wait_prearm_sys_status_healthy()
        self.arm_vehicle()

        target_alt = self.get_parameter("TKOFF_ALT")
        self.wait_altitude(target_alt-5, target_alt, relative=True)

        # Wait a bit for the Takeoff altitude to settle.
        self.delay_sim_time(5, reason="takeoff altitude to settle")

        bearing_margin = 35
        loc = self.get_location()
        bearing_from_home = self.get_bearing(start_loc, loc)
        if bearing_from_home < 0:
            bearing_from_home += 360
        if abs(bearing_from_home - start_heading) > bearing_margin:
            raise NotAchievedException(f"Did not takeoff in the right direction {bearing_from_home}")

        self.fly_home_land_and_disarm()

    def takeoff_ground(self, gnd_pitch):
        '''Do a rolling TAKEOFF with the given TKOFF_GND_PITCH.'''

        self.set_parameters({
            "TKOFF_ROTATE_SPD": 15.0,
            "TKOFF_GND_PITCH": gnd_pitch,
            "TKOFF_PLIM_SEC": 0,  # Ensure TKOFF_PLIM_SEC doesn't interfere with the test.
            "TKOFF_DIST": 500,  # Ensure stall prevention doesn't interfere with the test.
            "TKOFF_ALT": 100  # Ditto
        })
        self.change_mode("TAKEOFF")

        self.wait_ready_to_arm()
        self.arm_vehicle()

        # Check that we demand minimum pitch below rotation speed.
        self.wait_groundspeed(8, 10)
        m = self.assert_receive_message('NAV_CONTROLLER_OUTPUT', timeout=5)
        nav_pitch = m.nav_pitch
        if abs(nav_pitch - gnd_pitch) > 0.1:
            raise NotAchievedException(f"Did not achieve correct takeoff pitch ({nav_pitch}).")
        ground_roll_time = self.get_sim_time()

        # Check whether we've achieved correct target pitch after rotation.
        self.wait_groundspeed(24, 25)
        m = self.assert_receive_message('NAV_CONTROLLER_OUTPUT', timeout=5)
        nav_pitch = m.nav_pitch
        if nav_pitch > 15.1 or nav_pitch < 14.9:
            raise NotAchievedException(f"Did not achieve correct takeoff pitch ({nav_pitch}).")

        self.fly_home_land_and_disarm()

        # Check that the TECS pitch limits were the ground pitch in the
        # last second before the ground roll check.
        dfreader = self.dfreader_for_current_onboard_log()
        count = 0
        while True:
            m = dfreader.recv_match(type='TECS')
            if m is None:
                break
            t = m.TimeUS * 1e-6
            if t < ground_roll_time - 1 or t > ground_roll_time:
                continue
            count += 1
            for (name, value) in (("pmin", m.pmin), ("pmax", m.pmax)):
                if abs(math.degrees(value) - gnd_pitch) > 0.1:
                    raise NotAchievedException(
                        f"TECS {name} is {math.degrees(value):.2f} deg, want {gnd_pitch}")
        if count == 0:
            raise NotAchievedException("No TECS messages in the ground roll")

    def TakeoffGround(self):
        '''Test a rolling TAKEOFF.'''
        self.takeoff_ground(5)

    def TakeoffGroundNegativePitch(self):
        '''Test a rolling TAKEOFF with a negative ground pitch.'''
        self.takeoff_ground(-2)

    def TakeoffIdleThrottle(self):
        '''Apply idle throttle before takeoff.'''
        self.customise_SITL_commandline(
            [],
            model='plane-catapult',
        )
        self.set_parameters({
            "TKOFF_THR_IDLE": 20.0,
            "TKOFF_THR_MINSPD": 3.0,
            # require a real acceleration event before the launch logic
            # runs at all.  Without this the plane creeping forward
            # under idle throttle crosses TKOFF_THR_MINSPD by GPS speed
            # alone, and on a loaded machine the simulation races ahead
            # of this test, the takeoff triggers and the idle-throttle
            # assertion below reads takeoff throttle:
            #     assert SERVO_OUTPUT_RAW.servo3_raw=1580 in [1190, 1210]
            "TKOFF_THR_MINACC": 10.0,
        })
        self.change_mode("TAKEOFF")

        self.wait_ready_to_arm()
        self.arm_vehicle()

        # Ensure that the throttle rises to idle throttle.
        expected_idle_throttle = 1000+10*self.get_parameter("TKOFF_THR_IDLE")
        self.assert_servo_channel_range(3, expected_idle_throttle-10, expected_idle_throttle+10)

        # Fire the simulated launcher: SIM_Plane's -catapult frame
        # applies launch acceleration while servo 7 is above 1700,
        # providing the acceleration event TKOFF_THR_MINACC demands
        self.set_servo(7, 2000)

        self.delay_sim_time(5, reason="catapult launch to establish flight")
        self.change_mode('RTL')

        self.fly_home_land_and_disarm()

    def TakeoffBadLevelOff(self):
        '''Ensure that the takeoff can be completed under 0 pitch demand.'''
        '''
        When using no airspeed, the pitch level-off will eventually command 0
        pitch demand. Ensure that the plane can climb the final 2m to deem the
        takeoff complete.
        '''

        self.customise_SITL_commandline(
            [],
            model='plane-catapult',
        )
        self.set_parameters({
            "ARSPD_USE": 0.0,
            "PTCH_TRIM_DEG": -10.0,
            "RTL_AUTOLAND": 2, # The mission contains a DO_LAND_START item.
            "TKOFF_ALT": 50.0,
            "TKOFF_DIST": 1000.0,
            "TKOFF_THR_MAX": 75.0,
            "TKOFF_THR_MINACC": 3.0,
        })

        self.start_flying_mission("flaps_tkoff_50.txt")

        # Throw the catapult.
        self.set_servo(7, 2000)

        # Wait until we've reached the takeoff altitude.
        target_alt = 50
        self.wait_altitude(target_alt-1, target_alt+1, relative=True, timeout=30)

        self.delay_sim_time(5, reason="altitude to settle")

        self.disarm_vehicle(force=True)

    def TakeoffLevelOffWind(self):
        '''Ensure the level-off functionality works.'''
        '''
        This is primarily targeted to test whether the level-off angle works
        correctly even though the groundspeed eventually drops in face of wind.
        '''
        tkoff_alt = 100.
        self.set_parameters({
            "TKOFF_ROTATE_SPD": 15.0,
            "TKOFF_ALT": tkoff_alt,
            "TKOFF_DIST": 500,  # Ensure stall prevention doesn't interfere with the test.
            "TKOFF_PLIM_SEC": 5  # Give some more time to detect the level-off.
        })
        self.change_mode("TAKEOFF")

        self.wait_ready_to_arm()
        self.arm_vehicle()

        # Wait until we're well past the rotation.
        self.wait_groundspeed(24, 25)

        self.set_parameters({
            "SIM_WIND_DIR": 0.0,  # Set North wind.
            "SIM_WIND_SPD": 10.0  # Enough to bring groundspeed below cruise speed.
        })

        self.wait_altitude(tkoff_alt-10, tkoff_alt, relative=True)
        self.wait_level_flight(accuracy=10, timeout=1)  # Ensure we have roughly level-off.
        self.delay_sim_time(5, reason="level-off to confirm")

        self.change_mode('AUTOLAND')
        self.wait_disarmed(timeout=180)

    def TakeoffModeLevelOffStateReset(self):
        '''Ensure TAKEOFF mode level-off state belongs to one execution.'''
        first_takeoff_alt = 40.0
        second_takeoff_alt = 100.0
        takeoff_pitch = 15.0
        self.context_collect('STATUSTEXT')
        self.set_parameters({
            "ARSPD_USE": 0.0,  # Makes nav_pitch the enforced takeoff pitch minimum.
            "TKOFF_ALT": first_takeoff_alt,
            "TKOFF_DIST": 500,  # Keep distance from completing TAKEOFF early.
            "TKOFF_LVL_PITCH": takeoff_pitch,
            "TKOFF_PLIM_SEC": 10,  # Establish a clear first level-off reference.
            "TKOFF_ROTATE_SPD": 0,  # Exercise level-off pitch without rotation gating.
        })

        # First independent Mode 13 execution: prove that firmware stored the
        # level-off reference, then complete a normal landing and disarm.
        self.change_mode("TAKEOFF")
        self.wait_ready_to_arm()
        self.arm_vehicle()
        first_level_off = self.wait_statustext(
            "Takeoff level-off starting",
            check_context=True,
            timeout=60,
        )
        self.wait_altitude(
            first_takeoff_alt - 2,
            first_takeoff_alt + 2,
            relative=True,
            timeout=60,
        )
        self.change_mode("AUTOLAND")
        self.wait_disarmed(timeout=180)

        # A fresh no-airspeed TAKEOFF execution requests at most
        # TKOFF_LVL_PITCH: roll-error protection can only reduce that value.
        # A retained level-off reference instead scales it using this second,
        # materially larger remaining-altitude geometry.
        self.set_parameter("TKOFF_ALT", second_takeoff_alt)
        self.change_mode("TAKEOFF")
        self.wait_ready_to_arm()
        self.arm_vehicle()
        self.drain_mav()
        m = self.assert_receive_message('NAV_CONTROLLER_OUTPUT', timeout=5)
        if m.nav_pitch > takeoff_pitch + 0.1:
            raise NotAchievedException(
                "Second independent TAKEOFF reused prior level-off reference "
                f"({first_level_off.text}): navigation pitch {m.nav_pitch:.2f} deg "
                f"exceeded fresh-execution TKOFF_LVL_PITCH {takeoff_pitch:.2f} deg"
            )

        self.disarm_vehicle(force=True)

    def DCMFallback(self):
        '''Really annoy the EKF and force fallback'''
        self.reboot_sitl()
        self.delay_sim_time(30, reason="SITL to initialise after reboot")

        self.takeoff(50)
        self.change_mode('CIRCLE')
        self.context_push()
        self.context_collect('STATUSTEXT')
        self.set_parameters({
            "EK3_POS_I_GATE": 0,
            "SIM_GPS1_HZ": 1,
            "SIM_GPS1_LAG_MS": 1000,
        })
        self.wait_statustext("DCM Active", check_context=True, timeout=60)
        self.wait_statustext("EKF3 Active", check_context=True)
        self.wait_statustext("DCM Active", check_context=True)
        self.wait_statustext("EKF3 Active", check_context=True)
        self.wait_statustext("DCM Active", check_context=True)
        self.wait_statustext("EKF3 Active", check_context=True)
        self.context_stop_collecting('STATUSTEXT')

        self.fly_home_land_and_disarm()
        self.context_pop()
        self.reboot_sitl()

    def ForcedDCM(self):
        '''Switch to DCM mid-flight'''
        self.wait_ready_to_arm()
        self.arm_vehicle()

        self.takeoff(50)
        self.context_collect('STATUSTEXT')
        self.set_parameter("AHRS_EKF_TYPE", 0)
        self.wait_statustext("DCM Active", check_context=True)
        self.context_stop_collecting('STATUSTEXT')

        self.change_mode('AUTOLAND')
        self.wait_disarmed(timeout=180)

    def EFITest(self, efi_type, name, sim_name, check_fuel_flow=True):
        '''method to be called by EFI tests'''
        self.start_subtest("EFI Test for (%s)" % name)
        self.assert_not_receiving_message('EFI_STATUS')
        self.set_parameters({
            'SIM_EFI_TYPE': efi_type,
            'EFI_TYPE': efi_type,
            'SERIAL5_PROTOCOL': 24,
            'RPM1_TYPE': 10,
        })

        self.customise_SITL_commandline(
            ["--serial5=sim:%s" % sim_name,
             ],
        )
        self.wait_ready_to_arm()

        baro_m = self.assert_receive_message("SCALED_PRESSURE")
        self.progress(self.dump_message_verbose(baro_m))
        baro_temperature = baro_m.temperature / 100.0  # cDeg->deg
        m = self.assert_received_message_field_values("EFI_STATUS", {
            "throttle_out": 0,
            "health": 1,
        }, very_verbose=1)

        if abs(baro_temperature - m.intake_manifold_temperature) > 1:
            raise NotAchievedException(
                "Bad intake manifold temperature (want=%f got=%f)" %
                (baro_temperature, m.intake_manifold_temperature))

        self.arm_vehicle()

        self.set_rc(3, 1300)

        tstart = self.get_sim_time()
        while True:
            now = self.get_sim_time_cached()
            if now - tstart > 10:
                raise NotAchievedException("RPM1 and EFI_STATUS.rpm did not match")
            rpm_m = self.assert_receive_message("RPM", verbose=1)
            want_rpm = 1000
            if rpm_m.rpm1 < want_rpm:
                continue

            m = self.assert_receive_message("EFI_STATUS", verbose=1)
            if abs(m.rpm - rpm_m.rpm1) > 100:
                continue

            break

        self.progress("now we're started, check a few more values")
        # note that megasquirt drver doesn't send throttle, so throttle_out is zero!
        m = self.assert_received_message_field_values("EFI_STATUS", {
            "health": 1,
        }, very_verbose=1)
        m = self.wait_message_field_values("EFI_STATUS", {
            "throttle_position": 31,
            "intake_manifold_temperature": 28,
        }, very_verbose=1, epsilon=2)

        if check_fuel_flow:
            if abs(m.fuel_flow - 0.2) < 0.0001:
                raise NotAchievedException("Expected fuel flow")

        self.set_rc(3, 1000)

        # need to force disarm as the is_flying flag can trigger with the engine running
        self.disarm_vehicle(force=True)

    def MegaSquirt(self):
        '''test MegaSquirt driver'''
        self.EFITest(
            1, "MegaSquirt", "megasquirt",
            check_fuel_flow=False,
        )

    def Hirth(self):
        '''Test Hirth EFI'''
        self.EFITest(8, "Hirth", "hirth")

    def AltitudeSlopeMaxHeight(self):
        '''Test rebuild altitude slope if above and climbing'''

        # Test that ALT_SLOPE_MAXHGT correctly controls re-planning altitude slope
        # in the scenario that aircraft is above planned slope and slope is positive (climbing).
        #
        #
        #  Behaviour with ALT_SLOPE_MAXHGT = 0 (no slope replanning)
        #       (2)..      __(4)
        #         |  \..__/
        #         |  __/
        #         (3)
        #
        # Behaviour with ALT_SLOPE_MAXHGT = 5 (slope replanning when >5m error)
        #       (2)........__(4)
        #         |     __/
        #         |  __/
        #         (3)
        # Solid is plan, dots are actual flightpath.

        self.load_mission('rapid-descent-then-climb.txt', strict=False)

        self.set_current_waypoint(1)
        self.change_mode('AUTO')
        self.wait_ready_to_arm()
        self.arm_vehicle()

        #
        # Initial run with ALT_SLOPE_MAXHGT = 5 (default).
        #
        self.set_parameter("ALT_SLOPE_MAXHGT", 5)

        # Wait for waypoint commanding rapid descent, followed by climb.
        self.wait_current_waypoint(5, timeout=1200)

        # Altitude should not descend significantly below the initial altitude
        init_altitude = self.get_altitude(relative=True, timeout=2)
        timeout = 600
        wpnum = 7
        tstart = self.get_sim_time()
        while True:
            if self.get_sim_time() - tstart > timeout:
                raise AutoTestTimeoutException("Did not get wanted current waypoint")

            if (self.get_altitude(relative=True, timeout=2) - init_altitude) < -10:
                raise NotAchievedException("Descended >10m before reaching desired waypoint,\
  indicating slope was not replanned")

            seq = self.mav.waypoint_current()
            self.progress("Waiting for wp=%u current=%u" % (wpnum, seq))
            if seq == wpnum:
                break

        self.set_current_waypoint(2)

        #
        # Second run with ALT_SLOPE_MAXHGT = 0 (no re-plan).
        #
        self.set_parameter("ALT_SLOPE_MAXHGT", 0)

        # Wait for waypoint commanding rapid descent, followed by climb.
        self.wait_current_waypoint(5, timeout=1200)

        # This time altitude should descend significantly below the initial altitude
        init_altitude = self.get_altitude(relative=True, timeout=2)
        timeout = 600
        wpnum = 7
        tstart = self.get_sim_time()
        while True:
            if self.get_sim_time() - tstart > timeout:
                raise AutoTestTimeoutException("Did not get wanted altitude")

            seq = self.mav.waypoint_current()
            self.progress("Waiting for wp=%u current=%u" % (wpnum, seq))
            if seq == wpnum:
                raise NotAchievedException("Reached desired waypoint without first descending 10m,\
 indicating slope was replanned unexpectedly")

            if (self.get_altitude(relative=True, timeout=2) - init_altitude) < -10:
                break

        # Disarm
        self.wait_disarmed(timeout=600)

        self.progress("Mission OK")

    def MAV_CMD_NAV_LOITER_TURNS(self, target_system=1, target_component=1):
        '''test MAV_CMD_NAV_LOITER_TURNS mission item'''
        alt = 100
        seq = 0
        items = []
        home = self.home_position_as_location()
        tests = [
            (self.offset_location_ne(home, 50, -50), 100, 0.3),
            (self.offset_location_ne(home, 100, 50), 1005, 3),
        ]
        # add a home position:
        items.append(self.mav.mav.mission_item_int_encode(
            target_system,
            target_component,
            seq, # seq
            mavutil.mavlink.MAV_FRAME_GLOBAL,
            mavutil.mavlink.MAV_CMD_NAV_WAYPOINT,
            0, # current
            0, # autocontinue
            0, # p1
            0, # p2
            0, # p3
            0, # p4
            0, # latitude
            0, # longitude
            0, # altitude
            mavutil.mavlink.MAV_MISSION_TYPE_MISSION))
        seq += 1

        # add takeoff
        items.append(self.mav.mav.mission_item_int_encode(
            target_system,
            target_component,
            seq, # seq
            mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
            mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
            0, # current
            0, # autocontinue
            0, # p1
            0, # p2
            0, # p3
            0, # p4
            0, # latitude
            0, # longitude
            alt, # altitude
            mavutil.mavlink.MAV_MISSION_TYPE_MISSION))
        seq += 1

        # add circles
        for (loc, radius, turn) in tests:
            items.append(self.mav.mav.mission_item_int_encode(
                target_system,
                target_component,
                seq, # seq
                mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
                mavutil.mavlink.MAV_CMD_NAV_LOITER_TURNS,
                0, # current
                0, # autocontinue
                turn, # p1
                0, # p2
                radius, # p3
                0, # p4
                int(loc.lat*1e7), # latitude
                int(loc.lng*1e7), # longitude
                alt, # altitude
                mavutil.mavlink.MAV_MISSION_TYPE_MISSION))
            seq += 1

        # add an RTL
        items.append(self.mav.mav.mission_item_int_encode(
            target_system,
            target_component,
            seq, # seq
            mavutil.mavlink.MAV_FRAME_GLOBAL,
            mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH,
            0, # current
            0, # autocontinue
            0, # p1
            0, # p2
            0, # p3
            0, # p4
            0, # latitude
            0, # longitude
            0, # altitude
            mavutil.mavlink.MAV_MISSION_TYPE_MISSION))
        seq += 1

        self.upload_using_mission_protocol(mavutil.mavlink.MAV_MISSION_TYPE_MISSION, items)
        downloaded_items = self.download_using_mission_protocol(mavutil.mavlink.MAV_MISSION_TYPE_MISSION)
        ofs = 2
        self.progress("Checking downloaded mission is as expected")
        for (loc, radius, turn) in tests:
            downloaded = downloaded_items[ofs]
            if radius > 255:
                # ArduPilot only stores % 10
                radius = radius - radius % 10
            if downloaded.param3 != radius:
                raise NotAchievedException(
                    "Did not get expected radius for item %u; want=%f got=%f" %
                    (ofs, radius, downloaded.param3))
            if turn > 0 and turn < 1:
                # ArduPilot stores fractions in 8 bits (*256) and unpacks it (/256)
                turn = int(turn*256) / 256.0
            if downloaded.param1 != turn:
                raise NotAchievedException(
                    "Did not get expected turn for item %u; want=%f got=%f" %
                    (ofs, turn, downloaded.param1))
            ofs += 1

        self.change_mode('AUTO')
        self.wait_ready_to_arm()
        self.arm_vehicle()
        self.set_parameter("NAVL1_LIM_BANK", 50)

        self.wait_current_waypoint(2)

        for (loc, expected_radius, turn) in tests:
            # the vehicle only orbits turn*360 degrees before the
            # mission advances, so we must be satisfied with seeing a
            # little less than that:
            self.wait_circling_point_with_radius(
                loc,
                expected_radius,
                epsilon=20.0,
                timeout=240,
                want_angle=min(180, turn*360 - 30),
            )
            self.set_current_waypoint(self.current_waypoint()+1)

        self.fly_home_land_and_disarm(timeout=180)

    def MidAirDisarmDisallowed(self):
        '''Ensure mid-air disarm is not possible'''
        self.takeoff(50)
        disarmed = False
        try:
            self.disarm_vehicle()
            disarmed = True
        except ValueError as e:
            self.progress("Got %s" % repr(e))
            if "Expected MAV_RESULT_ACCEPTED got MAV_RESULT_FAILED" not in str(e):
                raise e
        if disarmed:
            raise NotAchievedException("Disarmed when we shouldn't have")
        # should still be able to force-disarm:
        self.disarm_vehicle(force=True)
        self.reboot_sitl()

    def AerobaticsScripting(self):
        '''Fixed Wing Aerobatics'''
        applet_script = "Aerobatics/FixedWing/plane_aerobatics.lua"
        airshow = "Aerobatics/FixedWing/Schedules/AirShow.txt"
        trick72 = "trick72.txt"

        model = "plane-3d"

        self.customise_SITL_commandline(
            [],
            model=model,
            wipe=True)

        self.context_push()
        self.install_applet_script_context(applet_script)
        self.install_applet_script_context(airshow, install_name=trick72)
        self.context_collect('STATUSTEXT')
        self.reboot_sitl()

        self.set_parameter("TRIK_ENABLE", 1)
        self.set_rc(7, 1000) # disable tricks

        self.scripting_restart()
        self.wait_text("Enabled 3 aerobatic tricks", check_context=True)
        self.set_parameters({
            "TRIK1_ID": 72,
            "RC7_OPTION" : 300, # activation switch
            "RC9_OPTION" : 301, # selection switch
            # need to give some cycles to lua.  5 was not enough on a
            # 16-core machine running the suite --parallel=32 (path
            # error 20, threshold 15, during ScaleFigureEight), and at
            # 3 the same machine still grazed the threshold at 15.3
            "SIM_SPEEDUP": 2,
        })

        self.wait_ready_to_arm()
        self.change_mode("TAKEOFF")
        self.arm_vehicle()
        self.wait_altitude(30, 40, timeout=30, relative=True)
        self.change_mode("CRUISE")

        self.set_rc(9, 1000) # select first trick
        self.delay_sim_time(1, reason="trick selection to register")
        self.set_rc(7, 1500) # show selected trick

        self.wait_text("Trick 1 selected (SuperAirShow)", check_context=True)

        # grade every PERR the script sends, including any which arrive
        # while something else - wait_text(), get_sim_time() - is
        # draining the link: a hook sees each message however it is read
        highest_error = 0
        perr_count = 0
        bad_perr = None

        def perr_hook(mav, m):
            nonlocal highest_error, perr_count, bad_perr
            if m.get_type() != 'NAMED_VALUE_FLOAT' or m.name != 'PERR':
                return
            if not math.isfinite(m.value):
                # max() would quietly ignore a NaN
                bad_perr = m.value
                return
            perr_count += 1
            highest_error = max(highest_error, m.value)

        self.install_message_hook_context(perr_hook)
        self.set_rc(7, 2000) # activate trick
        self.wait_text("Trick 1 started (SuperAirShow)", check_context=True)

        # PERR comes from inside the script's path follower, so it stops
        # between tricks: silence means the schedule is between
        # manoeuvres, not that it has finished.  Wait for the script to
        # say it has finished instead.  The schedule takes ~132 simulated
        # seconds; allow half as much again.
        tstart = self.get_sim_time()
        while "Finishing SuperAirShow!" not in [m.text for m in self.context_collection('STATUSTEXT')]:
            if highest_error > 15:
                raise NotAchievedException("path error %.1f" % highest_error)
            if self.get_sim_time_cached() - tstart > 200:
                raise NotAchievedException("SuperAirShow did not finish")
            self.mav.recv_match(type='NAMED_VALUE_FLOAT', timeout=2, blocking=True)
        if highest_error > 15:
            raise NotAchievedException("path error %.1f" % highest_error)
        if bad_perr is not None:
            raise NotAchievedException("path error %s" % str(bad_perr))
        # the script says "Finishing" after an abort as well, so look for
        # the abort ("aborting ...", "Trick aborted") too
        aborts = [m.text for m in self.context_collection('STATUSTEXT') if "abort" in m.text.lower()]
        if len(aborts) > 0:
            raise NotAchievedException("SuperAirShow aborted: %s" % str(aborts))

        self.progress("%u PERR samples" % perr_count)
        if perr_count == 0:
            raise NotAchievedException("path error not reported")
        self.progress("Finished trick, max error=%.1fm" % highest_error)
        self.disarm_vehicle(force=True)

        messages = self.context_collection('STATUSTEXT')
        self.context_pop()
        self.reboot_sitl()

        # check all messages to see if we got all tricks
        tricks = ["Loop", "HalfReverseCubanEight", "ScaleFigureEight", "Immelmann",
                  "Split-S", "RollingCircle", "HumptyBump", "HalfCubanEight",
                  "BarrelRoll", "CrossBoxTopHat", "TriangularLoop",
                  "Finishing SuperAirShow!"]
        texts = [m.text for m in messages]
        for t in tricks:
            if t in texts:
                self.progress("Completed trick %s" % t)
            else:
                raise NotAchievedException("Missing trick %s" % t)

    def AcroLocking(self):
        '''Plane acro-locking mode'''

        model = "plane-3d"

        self.customise_SITL_commandline(
            [],
            model=model,
            defaults_filepath="Tools/autotest/models/plane-3d.parm",
            wipe=True)
        self.set_parameters({
            'ACRO_LOCKING': 2,
        })

        self.takeoff(150, mode='TAKEOFF', timeout=120)
        self.change_mode('ACRO')

        self.set_rc(3, 2000)

        self.progress("Pitching")
        self.set_rc(2, 1700)
        self.wait_pitch(20, accuracy=5)
        self.set_rc(2, 1500)

        self.progress("Rolling")
        self.set_rc(1, 1550)
        self.wait_roll(90, accuracy=2)
        self.set_rc(1, 1500)
        self.wait_roll(90, accuracy=5, minimum_duration=20)
        # introduce some servo trim error to make sure acro mode does
        # its job
        self.context_push()
        self.set_parameters({
            "SERVO1_TRIM": 1550,
        })
        self.wait_roll(90, accuracy=5, minimum_duration=20, timeout=60)
        self.context_pop()

        self.set_rc(3, 1000)
        self.disarm_vehicle(force=True)

    def UniversalAutoLandScript(self):
        '''Test UniversalAutoLandScript'''
        applet_script = "UniversalAutoLand.lua"
        self.customise_SITL_commandline(["--home", "-35.362938,149.165085,585,173"])

        self.install_applet_script_context(applet_script)
        self.context_collect('STATUSTEXT')
        self.set_parameters({
            "SCR_ENABLE" : 1,
            "SCR_VM_I_COUNT" : 1000000,
            "RTL_AUTOLAND" : 2
            })
        self.reboot_sitl()
        self.wait_text("Loaded UniversalAutoLand.lua", check_context=True)
        self.set_parameters({
             "ALAND_ENABLE" : 1,
             "ALAND_WP_ALT" : 55,
             "ALAND_WP_DIST" : 400
            })
        self.wait_ready_to_arm()
        self.scripting_restart()
        self.wait_text("Scripting: restarted", check_context=True)

        self.wait_ready_to_arm()
        self.arm_vehicle()
        self.change_mode("AUTO")
        self.wait_text("Captured initial takeoff direction", check_context=True)

        self.wait_disarmed(120)
        self.progress("Check the landed heading matches takeoff")
        self.wait_heading(173, accuracy=5, timeout=1)
        loc = Location.latlon_only(-35.362938, 149.165085)
        if self.get_distance(loc, self.get_location()) > 35:
            raise NotAchievedException("Did not land close to home")

    def SDCardWPTest(self):
        '''test BRD_SD_MISSION support'''
        spiral_script = "mission_spiral.lua"

        self.context_push()
        self.install_example_script_context(spiral_script)
        self.context_collect('STATUSTEXT')
        self.set_parameters({
            "BRD_SD_MISSION" : 64,
            "SCR_ENABLE" : 1,
            "SCR_VM_I_COUNT" : 1000000
            })

        self.wait_ready_to_arm()
        self.reboot_sitl()

        self.wait_text("Loaded spiral mission creator", check_context=True)
        self.set_parameters({
            "SCR_USER2": 19, # radius
            "SCR_USER3": -35.36322, # lat
            "SCR_USER4": 149.16525, # lon
            "SCR_USER5": 684.13, # alt
        })

        count = (65536 // 15) - 1

        self.progress("Creating spiral mission of size %s" % count)
        self.set_parameter("SCR_USER1", count)

        self.wait_text("Created spiral of size %u" % count, check_context=True)

        self.progress("Checking spiral before reboot")
        self.set_parameter("SCR_USER6", count)
        self.wait_text("Compared spiral of size %u OK" % count, check_context=True)
        self.set_parameter("SCR_USER6", 0)

        self.wait_ready_to_arm()
        self.reboot_sitl()
        self.progress("Checking spiral after reboot")
        self.set_parameter("SCR_USER6", count)
        self.wait_text("Compared spiral of size %u OK" % count, check_context=True)

        self.context_pop()
        self.wait_ready_to_arm()
        self.reboot_sitl()

    def MANUAL_CONTROL(self):
        '''test MANUAL_CONTROL mavlink message'''
        self.set_parameter("MAV_GCS_SYSID", self.mav.source_system)

        self.progress("Takeoff")
        self.takeoff(alt=50)

        self.change_mode('FBWA')

        tstart = self.get_sim_time_cached()
        roll_input = -500
        want_roll_degrees = -12
        while True:
            if self.get_sim_time_cached() - tstart > 10:
                raise AutoTestTimeoutException("Did not reach roll")
            self.progress("Sending roll-left")
            self.mav.mav.manual_control_send(
                1, # target system
                32767, # x (pitch)
                roll_input, # y (roll)
                32767, # z (thrust)
                32767, # r (yaw)
                0) # button mask
            m = self.assert_receive_message('ATTITUDE', verbose=True)
            p = math.degrees(m.roll)
            self.progress("roll=%f want<=%f" % (p, want_roll_degrees))
            if p <= want_roll_degrees:
                break
        self.mav.mav.manual_control_send(
            1, # target system
            32767, # x (pitch)
            32767, # y (roll)
            32767, # z (thrust)
            32767, # r (yaw)
            0) # button mask
        self.fly_home_land_and_disarm()

    def mission_home_point(self, target_system=1, target_component=1):
        '''just an empty-ish item-int to store home'''
        return self.mav.mav.mission_item_int_encode(
            target_system,
            target_component,
            0, # seq
            mavutil.mavlink.MAV_FRAME_GLOBAL,
            mavutil.mavlink.MAV_CMD_NAV_WAYPOINT,
            0, # current
            0, # autocontinue
            0, # p1
            0, # p2
            0, # p3
            0, # p4
            0, # latitude
            0, # longitude
            0, # altitude
            mavutil.mavlink.MAV_MISSION_TYPE_MISSION)

    def mission_jump_tag(self, tag, target_system=1, target_component=1):
        '''create a jump tag mission item'''
        return self.mav.mav.mission_item_int_encode(
            target_system,
            target_component,
            0, # seq
            mavutil.mavlink.MAV_FRAME_GLOBAL,
            mavutil.mavlink.MAV_CMD_JUMP_TAG,
            0, # current
            0, # autocontinue
            tag, # p1
            0, # p2
            0, # p3
            0, # p4
            0, # latitude
            0, # longitude
            0, # altitude
            mavutil.mavlink.MAV_MISSION_TYPE_MISSION)

    def mission_do_jump_tag(self, tag, target_system=1, target_component=1):
        '''create a jump tag mission item'''
        return self.mav.mav.mission_item_int_encode(
            target_system,
            target_component,
            0, # seq
            mavutil.mavlink.MAV_FRAME_GLOBAL,
            mavutil.mavlink.MAV_CMD_DO_JUMP_TAG,
            0, # current
            0, # autocontinue
            tag, # p1
            0, # p2
            0, # p3
            0, # p4
            0, # latitude
            0, # longitude
            0, # altitude
            mavutil.mavlink.MAV_MISSION_TYPE_MISSION)

    def mission_anonymous_waypoint(self, target_system=1, target_component=1):
        '''just a boring waypoint'''
        return self.mav.mav.mission_item_int_encode(
            target_system,
            target_component,
            0, # seq
            mavutil.mavlink.MAV_FRAME_GLOBAL,
            mavutil.mavlink.MAV_CMD_NAV_WAYPOINT,
            0, # current
            0, # autocontinue
            0, # p1
            0, # p2
            0, # p3
            0, # p4
            1, # latitude
            1, # longitude
            1, # altitude
            mavutil.mavlink.MAV_MISSION_TYPE_MISSION)

    def MissionJumpTags_missing_jump_target(self, target_system=1, target_component=1):
        self.start_subtest("Check missing-jump-tag behaviour")
        jump_target = 2
        mission = [
            self.mission_home_point(),
            self.mission_anonymous_waypoint(),
            self.mission_anonymous_waypoint(),
            self.mission_jump_tag(jump_target),
            self.mission_anonymous_waypoint(),
            self.mission_anonymous_waypoint(),
        ]
        self.renumber_mission_items(mission)
        self.check_mission_upload_download(mission)
        self.progress("Checking incorrect tag behaviour")
        self.run_cmd(
            mavutil.mavlink.MAV_CMD_DO_JUMP_TAG,
            p1=jump_target + 1,
            want_result=mavutil.mavlink.MAV_RESULT_FAILED
        )
        self.progress("Checking correct tag behaviour")
        self.run_cmd(
            mavutil.mavlink.MAV_CMD_DO_JUMP_TAG,
            p1=jump_target,
        )
        self.assert_current_waypoint(4)

    def MissionJumpTags_do_jump_to_bad_tag(self, target_system=1, target_component=1):
        mission = [
            self.mission_home_point(),
            self.mission_anonymous_waypoint(),
            self.mission_do_jump_tag(17),
            self.mission_anonymous_waypoint(),
        ]
        self.renumber_mission_items(mission)
        self.check_mission_upload_download(mission)
        self.change_mode('AUTO')
        self.arm_vehicle()
        self.set_current_waypoint(2, check_afterwards=False)
        self.assert_mode('RTL')
        self.disarm_vehicle()

    def MissionJumpTags_jump_tag_at_end_of_mission(self, target_system=1, target_component=1):
        mission = [
            self.mission_home_point(),
            self.mission_anonymous_waypoint(),
            self.mission_jump_tag(17),
        ]
        # Jumping to an end of a mission, either DO_JUMP or DO_JUMP_TAG will result in a failed attempt.
        # The failure is from mission::set_current_cmd() returning false if it can not find any NAV
        # commands on or after the index. Two scenarios:
        # 1) AUTO mission triggered: The the set_command will fail and it will cause an RTL event
        #       (Harder to test, need vehicle to actually reach the waypoint)
        # 2) GCS/MAVLink: It will return MAV_RESULT_FAILED and there's on change to the mission. (Easy to test)
        self.renumber_mission_items(mission)
        self.check_mission_upload_download(mission)
        self.progress("Checking correct tag behaviour")
        self.change_mode('AUTO')
        self.arm_vehicle()
        self.run_cmd(
            mavutil.mavlink.MAV_CMD_DO_JUMP_TAG,
            p1=17,
            want_result=mavutil.mavlink.MAV_RESULT_FAILED
        )
        self.disarm_vehicle()

    def MissionJumpTags(self):
        '''test MAV_CMD_JUMP_TAG'''
        self.wait_ready_to_arm()
        self.MissionJumpTags_missing_jump_target()
        self.MissionJumpTags_do_jump_to_bad_tag()
        self.MissionJumpTags_jump_tag_at_end_of_mission()

    def JumpBestLandSequence(self):
        '''Verify a failsafe lets the mission carry on to land when a jump makes that the shortest way'''

        # with the FAILSAFE_TO_BEST_LANDING mission option a failsafe compares
        # the distance to land via the nearest DO_LAND_START with the distance
        # to land by carrying on with the mission.  Here the jump skips the
        # waypoints that follow the DO_LAND_START, so carrying on is much
        # shorter.  If the distance calculation does not follow the jump it
        # counts those waypoints, decides the mission is the longer way and
        # sends the plane off to fly them, 3km north of home
        alt = 60
        self.set_parameters({
            "MIS_OPTIONS": 2,       # FAILSAFE_TO_BEST_LANDING
            "RTL_AUTOLAND": 1,      # required when the mission has a DO_LAND_START
            "BATT_LOW_VOLT": 11,
            "BATT_LOW_TIMER": 1,
            "BATT_FS_LOW_ACT": 2,   # land
        })
        self.upload_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, alt, {'p1': 15}),                    # 1
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 0, 600, alt),                             # 2
            self.create_MISSION_ITEM_INT(mavutil.mavlink.MAV_CMD_DO_JUMP_TAG, p1=1, p2=1),   # 3 jump to the tag, once
            (mavutil.mavlink.MAV_CMD_DO_LAND_START, 0, 300, 0),                              # 4
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 3000, 600, alt),                          # 5 skipped by the jump
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 3000, -2000, alt),                        # 6 skipped by the jump
            self.create_MISSION_ITEM_INT(mavutil.mavlink.MAV_CMD_JUMP_TAG, p1=1),            # 7 the tag
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 0, 250, alt),                             # 8
            (mavutil.mavlink.MAV_CMD_NAV_LAND, 0, 0, 0),                                     # 9
        ])

        self.change_mode("AUTO")
        self.wait_ready_to_arm()
        self.arm_vehicle()

        # fail the battery while the plane is airborne and heading for waypoint 2
        self.wait_current_waypoint(2, timeout=120)
        self.wait_altitude(30, 200, relative=True, timeout=120)
        self.set_parameter("SIM_BATT_VOLTAGE", 9.5)

        # the plane should carry on, jump over waypoints 5 and 6 and land at
        # home.  Position is checked rather than the reported waypoint, as the
        # failure is the plane flying to the wrong place
        home = self.home_position_as_location()
        tstart = self.get_sim_time()
        while self.armed():
            if self.get_sim_time() - tstart > 300:
                raise NotAchievedException("Plane did not land")
            dist = self.get_distance(home, self.get_location())
            if dist > 1500:
                raise NotAchievedException(
                    "Plane flew %.0fm from home after the failsafe, off to the waypoints the jump skips" % dist)
            self.delay_sim_time(1, "waiting for the plane to land")

        # the landing itself is not precise, but the waypoints the jump
        # skips are 3km away
        dist = self.get_distance(home, self.get_location())
        if dist > 1000:
            raise NotAchievedException("Plane landed %.0fm from home" % dist)

    def AltResetBadGPS(self):
        '''Tests the handling of poor GPS lock pre-arm alt resets'''
        self.set_parameters({
            "SIM_GPS1_GLTCH_Z": 0,
            "SIM_GPS1_ACC": 0.3,
        })
        self.wait_ready_to_arm()

        m = self.assert_receive_message('GLOBAL_POSITION_INT')
        relalt = m.relative_alt*0.001
        if abs(relalt) > 3:
            raise NotAchievedException("Bad relative alt %.1f" % relalt)

        self.progress("Setting low accuracy, glitching GPS")
        self.set_parameter("SIM_GPS1_ACC", 40)
        self.set_parameter("SIM_GPS1_GLTCH_Z", -47)

        self.progress("Waiting 10s for height update")
        self.delay_sim_time(10, reason="GPS altitude to update")

        self.wait_ready_to_arm()
        self.arm_vehicle()

        m = self.assert_receive_message('GLOBAL_POSITION_INT')
        relalt = m.relative_alt*0.001
        if abs(relalt) > 3:
            raise NotAchievedException("Bad glitching relative alt %.1f" % relalt)

        self.disarm_vehicle()
        # reboot to clear potentially bad state

    def trigger_airspeed_cal(self):
        self.run_cmd(
            mavutil.mavlink.MAV_CMD_PREFLIGHT_CALIBRATION,
            p3=1,
        )

    def AirspeedCal(self):
        '''test Airspeed calibration'''

        self.start_subtest('1 airspeed sensor')
        self.context_push()
        self.context_collect('STATUSTEXT')
        self.trigger_airspeed_cal()
        self.wait_statustext('Airspeed 1 calibrated', check_context=True)
        self.context_pop()

        self.context_push()
        self.context_collect('STATUSTEXT')
        self.start_subtest('0 airspeed sensors')
        self.set_parameter('ARSPD_TYPE', 0)
        self.reboot_sitl()
        self.wait_statustext('No airspeed sensor', check_context=True)
        self.trigger_airspeed_cal()
        self.delay_sim_time(5, reason="airspeed calibration check period")
        if self.statustext_in_collections('Airspeed 1 calibrated'):
            raise NotAchievedException("Did not disable airspeed sensor?!")
        self.context_pop()

        self.start_subtest('2 airspeed sensors')
        self.set_parameter('ARSPD_TYPE', 100)
        self.set_parameter('ARSPD2_TYPE', 100)
        self.reboot_sitl()
        self.context_push()
        self.context_collect('STATUSTEXT')
        self.trigger_airspeed_cal()
        self.wait_statustext('Airspeed 1 calibrated', check_context=True)
        self.wait_statustext('Airspeed 2 calibrated', check_context=True)
        self.context_pop()

        self.reboot_sitl()

    def AirspeedScripting(self):
        '''test airspeed data supplied by a lua script'''
        self.set_parameters({
            'SCR_ENABLE': 1,
            'ARSPD2_TYPE': 20,  # Scripting
            'ARSPD2_USE': 0,
        })
        self.install_test_script_context('airspeed-scripting.lua')
        self.reboot_sitl()

        # Script sets 30m/s airspeed and 25 deg temperature
        self.wait_message_field_values('AIRSPEED', {
            'airspeed': 30.0,
            'temperature': 2500,
        }, instance=1, epsilon=0.5, minimum_duration=2, timeout=30)

    def RunMissionScript(self):
        '''Test run_mission.py script'''
        script = os.path.join('Tools', 'autotest', 'run_mission.py')
        self.stop_SITL()
        util.run_cmd([
            util.reltopdir(script),
            self.binary,
            'plane',
            self.generic_mission_filepath_for_filename("flaps.txt"),
        ], checkfail=True)
        self.start_SITL()
        # run_mission.py flew a SITL of its own in this directory, so the
        # storage is not as we left it - notably the parameters the suite
        # relies on, LOG_DISARMED and the two logging rate limits, are no
        # longer set, and nothing here has put them back.  Ask for the
        # standard reset at the end of the test.
        self.context_get().sitl_commandline_customised = True

    def MAV_CMD_GUIDED_CHANGE_ALTITUDE(self):
        '''test handling of MAV_CMD_GUIDED_CHANGE_ALTITUDE'''
        target_alt = 750
        # this location is chosen to be fairly flat, but at a different terrain height to home
        higher_ground = Location(-35.35465024, 149.13974996, target_alt, AltFrame.ABSOLUTE)
        self.install_terrain_handlers_context()
        self.start_subtest("set home relative altitude")
        self.takeoff(30, relative=True)
        self.set_rc(3, 1500)
        self.change_mode('GUIDED')

        # remember home
        home_loc = self.home_position_as_location()
        height_diff = target_alt - home_loc.get_alt_m(AltFrame.ABSOLUTE)

        # fly to higher ground
        self.send_do_reposition(higher_ground)
        self.wait_location(
            higher_ground,
            accuracy=200,
            timeout=600,
            height_accuracy=10,
        )

        for alt in 50, 70:
            self.run_cmd_int(
                mavutil.mavlink.MAV_CMD_GUIDED_CHANGE_ALTITUDE,
                p7=alt+height_diff,
                frame=mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
            )
            self.wait_altitude(target_alt+alt-1, target_alt+alt+1, timeout=30, minimum_duration=10, relative=False)

        # test for #24535
        self.start_subtest("switch to loiter and resume guided maintains home relative altitude")
        self.change_mode('LOITER')
        self.delay_sim_time(1, reason="loiter to stabilise altitude")
        self.change_mode('GUIDED')
        self.wait_altitude(
            height_diff+alt-3,  # NOTE: reuse of alt from above loop!
            height_diff+alt+3,
            minimum_duration=10,
            timeout=30,
            relative=True,
        )
        # test that this works if switching between RELATIVE (HOME) and GLOBAL(AMSL)
        self.start_subtest("set global/AMSL altitude, switch to loiter and resume guided")
        alt = target_alt+30
        self.run_cmd_int(
            mavutil.mavlink.MAV_CMD_GUIDED_CHANGE_ALTITUDE,
            p7=alt,
            frame=mavutil.mavlink.MAV_FRAME_GLOBAL,
        )
        self.wait_altitude(alt-3, alt+3, timeout=30, relative=False, minimum_duration=10)

        # let it settle so LOITER captures a constant altitude
        self.delay_sim_time(10, reason="altitude to settle for LOITER capture")

        # now switch to LOITER then back to GUIDED
        self.change_mode('LOITER')
        self.delay_sim_time(5, reason="loiter to capture altitude")
        self.change_mode('GUIDED')
        self.wait_altitude(
            alt-5,  # NOTE: reuse of alt from above CHANGE_ALTITUDE
            alt+5,
            minimum_duration=10,
            timeout=30,
            relative=False,
        )

        # test that this works if switching between RELATIVE (HOME) and terrain
        self.start_subtest("set terrain altitude, switch to loiter and resume guided")
        self.change_mode('GUIDED')
        alt = 100
        self.run_cmd_int(
            mavutil.mavlink.MAV_CMD_GUIDED_CHANGE_ALTITUDE,
            p7=alt,
            frame=mavutil.mavlink.MAV_FRAME_GLOBAL_TERRAIN_ALT,
        )
        self.wait_altitude(
            alt-10,  # NOTE: reuse of alt from abovE
            alt+10,  # use a 10m buffer as the plane needs to go up and down a bit to maintain terrain distance
            minimum_duration=10,
            timeout=30,
            relative=False,
            altitude_source="TERRAIN_REPORT.current_height"
        )

        alt = 150
        self.run_cmd_int(
            mavutil.mavlink.MAV_CMD_GUIDED_CHANGE_ALTITUDE,
            p7=alt,
            frame=mavutil.mavlink.MAV_FRAME_GLOBAL_TERRAIN_ALT,
        )
        self.wait_altitude(
            alt-10,  # NOTE: reuse of alt from abovE
            alt+10,  # use a 10m buffer as the plane needs to go up and down a bit to maintain terrain distance
            minimum_duration=10,
            timeout=30,
            relative=False,
            altitude_source="TERRAIN_REPORT.current_height"
        )
        self.delay_sim_time(30, reason="terrain altitude to stabilise")

        self.change_mode('LOITER')
        self.delay_sim_time(1, reason="loiter to capture terrain altitude")
        self.change_mode('GUIDED')
        self.wait_altitude(
            alt-5,  # NOTE: reuse of alt from abovE
            alt+5,  # use a 5m buffer as the plane needs to go up and down a bit to maintain terrain distance
            minimum_duration=10,
            timeout=30,
            relative=False,
            altitude_source="TERRAIN_REPORT.current_height"
        )

        self.start_subtest("test flyto with relative alt")
        dest = higher_ground.copy()
        dest_alt = height_diff + 100
        dest.set_alt_m(dest_alt, AltFrame.ABOVE_HOME)
        self.progress("dest alt=%.1f" % dest_alt)
        self.send_do_reposition(dest)
        self.wait_location(
            dest,
            accuracy=200,
            timeout=600,
            height_accuracy=None,  # dest's altitude is relative; alt checked below
        )
        self.wait_altitude(
            dest_alt-5,
            dest_alt+5,
            minimum_duration=10,
            timeout=60,
            relative=True
        )

        self.start_subtest("test flyto with absolute alt")
        dest = higher_ground.copy()
        dest_alt = target_alt + 60
        dest.set_alt_m(dest_alt, AltFrame.ABSOLUTE)
        self.progress("dest alt=%.1f" % dest_alt)
        self.send_do_reposition(dest)
        self.wait_location(
            dest,
            accuracy=200,
            timeout=600,
            height_accuracy=10,
        )
        self.wait_altitude(
            dest_alt-5,
            dest_alt+5,
            minimum_duration=10,
            timeout=30,
            relative=False
        )

        self.start_subtest("test flyto with terrain alt")
        dest = higher_ground.copy()
        dest_alt = 130
        dest.set_alt_m(dest_alt, AltFrame.ABOVE_TERRAIN)
        self.progress("dest alt=%.1f" % dest_alt)
        self.send_do_reposition(dest)
        self.wait_location(
            dest,
            accuracy=200,
            timeout=600,
            height_accuracy=None,  # dest's altitude is above-terrain; alt checked below
        )
        self.wait_altitude(
            dest_alt-10,
            dest_alt+10,
            minimum_duration=10,
            timeout=30,
            relative=False,
            altitude_source="TERRAIN_REPORT.current_height"
        )

        self.delay_sim_time(5, reason="terrain altitude to stabilise before landing")
        self.fly_home_land_and_disarm()

    def _MAV_CMD_PREFLIGHT_CALIBRATION(self, command):
        self.context_push()
        self.start_subtest("Denied when armed")
        self.wait_ready_to_arm()
        self.arm_vehicle()
        command(
            mavutil.mavlink.MAV_CMD_PREFLIGHT_CALIBRATION,
            p1=1,
            want_result=mavutil.mavlink.MAV_RESULT_FAILED,
        )
        self.disarm_vehicle()

        self.context_collect('STATUSTEXT')

        self.start_subtest("gyro cal")
        command(
            mavutil.mavlink.MAV_CMD_PREFLIGHT_CALIBRATION,
            p1=1,
        )

        self.start_subtest("baro cal")
        command(
            mavutil.mavlink.MAV_CMD_PREFLIGHT_CALIBRATION,
            p3=1,
        )
        self.wait_statustext('Barometer calibration complete', check_context=True)

        # accelcal skipped here, it is checked elsewhere

        self.start_subtest("ins trim")
        command(
            mavutil.mavlink.MAV_CMD_PREFLIGHT_CALIBRATION,
            p5=2,
        )

        # enforced delay between cals:
        self.delay_sim_time(5, reason="mandatory delay between calibrations")

        self.start_subtest("simple accel cal")
        command(
            mavutil.mavlink.MAV_CMD_PREFLIGHT_CALIBRATION,
            p5=4,
        )
        # simple gyro cal makes the GPS units go unhealthy as they are
        # not maintaining their update rate (gyro cal is synchronous
        # in the main loop).  Usually ~30 seconds to recover...
        self.wait_gps_sys_status_not_present_or_enabled_and_healthy(timeout=60)

        self.start_subtest("force save accels")
        command(
            mavutil.mavlink.MAV_CMD_PREFLIGHT_CALIBRATION,
            p5=76,
        )

        self.start_subtest("force save compasses")
        command(
            mavutil.mavlink.MAV_CMD_PREFLIGHT_CALIBRATION,
            p2=76,
        )

        self.context_pop()

    def MAV_CMD_PREFLIGHT_CALIBRATION(self):
        '''test MAV_CMD_PREFLIGHT_CALIBRATION mavlink handling'''
        self._MAV_CMD_PREFLIGHT_CALIBRATION(self.run_cmd)
        self._MAV_CMD_PREFLIGHT_CALIBRATION(self.run_cmd_int)

    def MAV_CMD_DO_INVERTED_FLIGHT(self):
        '''fly upside-down mission item'''
        alt = 30
        wps = self.create_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, alt),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 400, 0, alt),
            self.create_MISSION_ITEM_INT(
                mavutil.mavlink.MAV_CMD_DO_INVERTED_FLIGHT,
                p1=1,
            ),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 800, 0, alt),
            self.create_MISSION_ITEM_INT(
                mavutil.mavlink.MAV_CMD_DO_INVERTED_FLIGHT,
                p1=0,
            ),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 1200, 0, alt),
            (mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, 0),
        ])
        self.check_mission_upload_download(wps)

        self.change_mode('AUTO')
        self.wait_ready_to_arm()

        self.arm_vehicle()

        self.wait_current_waypoint(2)  # upright flight
        self.wait_message_field_values("NAV_CONTROLLER_OUTPUT", {
            "nav_roll": 0,
            "nav_pitch": 0,
        }, epsilon=10)

        def check_altitude(mav, m):
            m_type = m.get_type()
            if m_type != 'GLOBAL_POSITION_INT':
                return
            if abs(30 - m.relative_alt * 0.001) > 15:
                raise NotAchievedException("Bad altitude while flying inverted")

        self.wait_current_waypoint(4)  # inverted flight

        # only hold the vehicle to its altitude once it is actually
        # flying the inverted leg.  Installed any earlier this polices
        # the transit from waypoint 2, where the vehicle is still
        # settling onto its altitude and is entitled to be outside the
        # band - one run raised "Bad altitude while flying inverted"
        # while 224m short of waypoint 4, with waypoint 2 still current.
        self.context_push()
        self.install_message_hook_context(check_altitude)

        self.wait_message_field_values("NAV_CONTROLLER_OUTPUT", {
            "nav_roll": 180,
            "nav_pitch": 9,
        }, epsilon=10,)

        self.wait_current_waypoint(6)  # upright flight
        self.wait_message_field_values("NAV_CONTROLLER_OUTPUT", {
            "nav_roll": 0,
            "nav_pitch": 0,
        }, epsilon=10)

        self.context_pop()  # remove the check_altitude call

        self.wait_current_waypoint(7)

        self.fly_home_land_and_disarm()

    def MAV_CMD_DO_AUTOTUNE_ENABLE(self):
        '''test enabling autotune via mavlink'''
        self.context_collect('STATUSTEXT')
        self.run_cmd(mavutil.mavlink.MAV_CMD_DO_AUTOTUNE_ENABLE, p1=1)
        self.wait_statustext('Started autotune', check_context=True)
        self.run_cmd_int(mavutil.mavlink.MAV_CMD_DO_AUTOTUNE_ENABLE, p1=0)
        self.wait_statustext('Stopped autotune', check_context=True)

    def DO_PARACHUTE(self):
        '''test triggering parachute via mavlink'''
        self.setup_simulated_parachute({"FS_LONG_ACTN": 3})
        for command in self.run_cmd, self.run_cmd_int:
            # We release the parachute sitting on the ground, which the
            # vehicle permits only while it has never flown:
            # parachute_manual_release() skips its "Too low" check on
            # last_flying_ms being zero, and that is sticky for the life
            # of the boot.  Any test which flew before us leaves it set
            # and the release is refused with MAV_RESULT_FAILED - so
            # start from a fresh boot rather than only leaving one
            # behind for the iteration which follows.
            self.reboot_sitl()
            self.wait_servo_channel_value(9, 1100)
            self.wait_ready_to_arm()
            self.arm_vehicle()
            command(
                mavutil.mavlink.MAV_CMD_DO_PARACHUTE,
                p1=mavutil.mavlink.PARACHUTE_RELEASE,
            )
            self.wait_servo_channel_value(9, 1300)
            self.disarm_vehicle()

    def _MAV_CMD_DO_GO_AROUND(self, command):
        self.load_mission("mission.txt")
        self.set_parameter("RTL_AUTOLAND", 3)
        self.change_mode('AUTO')
        self.wait_ready_to_arm()
        self.arm_vehicle()
        self.wait_current_waypoint(6)
        command(mavutil.mavlink.MAV_CMD_DO_GO_AROUND, p1=150)
        self.wait_current_waypoint(5)
        self.wait_altitude(135, 165, relative=True)
        self.wait_disarmed(timeout=300)

    def MAV_CMD_DO_GO_AROUND(self):
        '''test MAV_CMD_DO_GO_AROUND as a mavlink command'''
        self._MAV_CMD_DO_GO_AROUND(self.run_cmd)
        self._MAV_CMD_DO_GO_AROUND(self.run_cmd_int)

    def _MAV_CMD_DO_FLIGHTTERMINATION(self, command):
        self.set_parameters({
            "AFS_ENABLE": 1,
            "MAV_GCS_SYSID": self.mav.source_system,
            "AFS_TERM_ACTION": 42,
        })
        # AFS_TERMINATE magically set-and-saved by code:
        self.context_preserve_parameters(["AFS_TERMINATE"])
        self.wait_ready_to_arm()
        self.arm_vehicle()
        self.context_collect('STATUSTEXT')
        command(mavutil.mavlink.MAV_CMD_DO_FLIGHTTERMINATION, p1=1)
        self.wait_disarmed()
        self.wait_text('Terminating due to GCS request', check_context=True)
        self.reboot_sitl()

    def MAV_CMD_DO_FLIGHTTERMINATION(self):
        '''test MAV_CMD_DO_FLIGHTTERMINATION works on Plane'''
        self._MAV_CMD_DO_FLIGHTTERMINATION(self.run_cmd)
        self._MAV_CMD_DO_FLIGHTTERMINATION(self.run_cmd_int)

    def MAV_CMD_DO_FLIGHTTERMINATION_unterminate(self):
        '''unterminate a terminated vehicle'''
        self.set_parameters({
            "AFS_ENABLE": 1,
            "MAV_GCS_SYSID": self.mav.source_system,
            "AFS_TERM_ACTION": 42,
            # while disarmed with a 3D fix, Plane::update_home() runs
            # every 5s and unconditionally calls
            # barometer.update_calibration() and ahrs.resetHeightDatum()
            # - it assumes disarmed means sitting on the ground.  This
            # test breaks that assumption: termination disarms the
            # vehicle in mid-air, so a tick landing during the fall
            # re-zeroes the height datum at whatever altitude we happen
            # to have reached by then.  Locking home (below) does not
            # help; the datum reset is outside the home_is_locked()
            # guard.  A failing run left the datum 63.8m high, after
            # which the vehicle flew its 60m approach into the ground.
            # -1 is "never reset":
            "HOME_RESET_ALT": -1,
        })
        # AFS_TERMINATE magically set-and-saved by code:
        self.context_preserve_parameters(["AFS_TERMINATE"])
        # the vehicle falls, disarmed, from the moment of termination
        # until it is unterminated, rearmed and flying again.  From 50m
        # that recovery has been seen to lose the race with the ground
        # under --parallel load.  Do not simply terminate from as high
        # as possible, though: the fly-home mission's approach starts
        # at 60m, and from 150m the vehicle spent so long shedding the
        # excess that it was still circling waypoint 10 when the
        # approach timed out.  100m clears the fall with room to spare
        # and leaves little to shed:
        self.takeoff(100, mode='TAKEOFF', timeout=200)

        # lock home to avoid alt messups
        original_home = self.home_position_as_location()
        self.set_home(original_home)

        self.context_collect('STATUSTEXT')

        self.run_cmd_int(mavutil.mavlink.MAV_CMD_DO_FLIGHTTERMINATION, p1=1)
        self.wait_disarmed()
        self.wait_text('Terminating due to GCS request', check_context=True)
        self.run_cmd_int(mavutil.mavlink.MAV_CMD_DO_FLIGHTTERMINATION, p1=0)
        self.wait_disarmed()
        self.wait_text('Aborting termination due to GCS request', check_context=True)
        self.wait_ready_to_arm()
        # the vehicle has just fallen, disarmed and tumbling, from the
        # termination altitude, and that disturbs the compass enough
        # for the mag-field arming check to refuse the arm:
        #     Arm: Check mag field (xy diff:110>100)
        # wait_ready_to_arm() does not cover that check - it watches
        # the EKF flags, GPS health and home position - so wait for the
        # prearm bit, which does:
        self.wait_prearm_sys_status_healthy()
        # ...even so, the arming-time mag-field check applies its own
        # threshold which the prearm bit does not reflect, and a loaded
        # run was refused at "Arm: Check mag field (xy diff:104>100)"
        # moments after the bit went healthy.  Retry while the field
        # settles - but only for that refusal: arm_vehicle() raises
        # ValueError for any refusal at all, so retrying on a bare
        # ValueError would spend 60 seconds swallowing a real arming
        # regression and then pass the moment it happened to clear.
        # The reason arrives as a statustext rather than in the
        # exception, and the collection started above is still running,
        # so clear it before each attempt: otherwise one mag-field
        # refusal makes every later refusal, for any reason, look like
        # the same thing.
        tstart = self.get_sim_time()
        while True:
            self.context_clear_collection('STATUSTEXT')
            try:
                self.arm_vehicle()
                break
            except ValueError:
                if not self.statustext_in_collections("Check mag field"):
                    raise
                if self.get_sim_time_cached() - tstart > 60:
                    raise
                self.progress("Arm refused on mag field; letting it settle")
                self.delay_sim_time(5, reason="mag field settling after termination tumble")

        self.fly_home_land_and_disarm()

        self.reboot_sitl()

    def MAV_CMD_DO_LAND_START(self):
        '''test MAV_CMD_DO_LAND_START as mavlink command'''
        self.set_parameters({
            "RTL_AUTOLAND": 3,
        })
        self.upload_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 30),
            (mavutil.mavlink.MAV_CMD_NAV_LOITER_UNLIM, 0, 0, 30),
            self.create_MISSION_ITEM_INT(
                mavutil.mavlink.MAV_CMD_DO_LAND_START,
            ),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 800, 0, 0),
        ])

        self.change_mode('AUTO')
        self.wait_ready_to_arm()

        self.arm_vehicle()

        self.start_subtest("DO_LAND_START as COMMAND_LONG")
        self.wait_current_waypoint(2)
        self.run_cmd(mavutil.mavlink.MAV_CMD_DO_LAND_START)
        self.wait_current_waypoint(4)

        self.start_subtest("DO_LAND_START as COMMAND_INT")
        self.set_current_waypoint(2)
        self.run_cmd_int(mavutil.mavlink.MAV_CMD_DO_LAND_START)
        self.wait_current_waypoint(4)

        self.fly_home_land_and_disarm()

    def MAV_CMD_NAV_ALTITUDE_WAIT(self):
        '''test MAV_CMD_NAV_ALTITUDE_WAIT mission item, wiggling only'''

        # Load a single waypoint
        self.upload_simple_relhome_mission([
            self.create_MISSION_ITEM_INT(
                mavutil.mavlink.MAV_CMD_NAV_ALTITUDE_WAIT,
                p1=1000, # 1000m alt threshold, this should not trigger
                p2=10, # 10m/s descent rate, this should not trigger
                p3=10 # servo wiggle every 10 seconds
            )
        ])

        # Set initial conditions for servo wiggle testing
        servo_wiggled = {1: False, 2: False, 4: False}

        def look_for_wiggle(mav, m):
            if m.get_type() == 'SERVO_OUTPUT_RAW':
                # Throttle must be zero
                if m.servo3_raw != 1000:
                    raise NotAchievedException(
                        "Throttle must be 0 in altitude wait, got %f" % m.servo3_raw)

                # Check if all servos wiggle
                if m.servo1_raw != 1500:
                    servo_wiggled[1] = True
                if m.servo2_raw != 1500:
                    servo_wiggled[2] = True
                if m.servo4_raw != 1500:
                    servo_wiggled[4] = True

        # Start mission
        self.change_mode('AUTO')
        self.wait_ready_to_arm()
        self.arm_vehicle()

        # Check outputs
        self.context_push()
        self.install_message_hook_context(look_for_wiggle)

        # Wait for a bit to let message hook sample
        self.delay_sim_time(60, reason="message hook to sample servo outputs")

        self.context_pop()

        # If the mission item completes as there is no other waypoints we will end up in RTL
        if not self.mode_is('AUTO'):
            raise NotAchievedException("Must still be in AUTO")

        # Raise error if not all servos have wiggled
        if not all(servo_wiggled.values()):
            raise NotAchievedException("Not all servos have moved within the test frame")

        self.disarm_vehicle()

    def WaypointPassBy(self):
        '''test NAV_WAYPOINT param3 (pass-by distance) and its interaction with param2'''
        # Fly a rectangle where each corner is a waypoint with a
        # different combination of param2 (acceptance radius) and
        # param3 (pass-by distance).  For each corner record where the
        # vehicle is when the waypoint completes, measured along the
        # inbound leg from the corner (positive is beyond the corner).
        #
        # Expected behaviour:
        #  - p3=0: normal early turn, completes before the corner
        #  - p3=60: target moves 60m beyond the corner along the
        #    inbound leg and the acceptance distance becomes zero, so
        #    the waypoint completes on the finish line 60m beyond it
        #  - p3=60, p2=80: the 80m acceptance radius applies around
        #    the moved target, so the waypoint completes about 20m
        #    before the corner
        corners = {
            # seq: (north, east, p2, p3, inbound unit vector (n, e), min along, max along, completion text)
            3: (800, 0, 0, 0, (1, 0), -200, 0, "Reached"),
            4: (800, 700, 0, 60, (0, 1), 45, 75, "Passed"),
            5: (100, 700, 80, 60, (-1, 0), -40, -5, "Reached"),
        }

        items = self.create_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 50),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 100, 0, 100),  # 2, start of the first leg
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 800, 0, 100),  # 3
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 800, 700, 100),  # 4
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 100, 700, 100),  # 5
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 100, 0, 100),  # 6
        ])
        for seq, (north, east, p2, p3, inbound, along_min, along_max, text) in corners.items():
            items[seq].param2 = p2
            items[seq].param3 = p3
        self.check_mission_upload_download(items)

        home = self.home_position_as_location()
        completions = {}
        last_position = {}

        def record_completions(mav, m):
            t = m.get_type()
            if t == 'GLOBAL_POSITION_INT':
                last_position['loc'] = (m.lat * 1e-7, m.lon * 1e-7)
            elif t == 'STATUSTEXT':
                match = re.match(r"(Reached|Passed) waypoint #(\d+)", m.text)
                if match is not None and 'loc' in last_position:
                    completions[int(match.group(2))] = (match.group(1), last_position['loc'])

        self.context_push()
        self.install_message_hook_context(record_completions)

        self.change_mode('AUTO')
        self.wait_ready_to_arm()
        self.arm_vehicle()
        self.wait_current_waypoint(6, timeout=300)

        # "Reached waypoint #5" can arrive after MISSION_CURRENT has
        # moved on, so keep processing messages until every corner is
        # recorded
        tstart = self.get_sim_time()
        while not all(seq in completions for seq in corners):
            if self.get_sim_time_cached() - tstart > 10:
                raise NotAchievedException("Missing completion message(s) for waypoint(s) %s" %
                                           [seq for seq in corners if seq not in completions])
            self.mav.recv_match(blocking=True, timeout=1)

        self.context_pop()

        for seq, (north, east, p2, p3, inbound, along_min, along_max, text) in corners.items():
            if seq not in completions:
                raise NotAchievedException("No completion message for waypoint #%u" % seq)
            (got_text, (lat, lng)) = completions[seq]
            corner = self.offset_location_ne(home, north, east)
            offset_n = (lat - corner.lat) * 111319.5
            offset_e = (lng - corner.lng) * 111319.5 * math.cos(math.radians(corner.lat))
            along = offset_n * inbound[0] + offset_e * inbound[1]
            cross = offset_e * inbound[0] - offset_n * inbound[1]
            self.progress("waypoint #%u p2=%u p3=%u: %s, %.1fm along the inbound leg from the corner, %.1fm across" %
                          (seq, p2, p3, got_text, along, cross))
            if got_text != text:
                raise NotAchievedException("Expected '%s waypoint #%u', got '%s'" % (text, seq, got_text))
            if along < along_min or along > along_max:
                raise NotAchievedException(
                    "waypoint #%u completed %.1fm along the inbound leg, expected %d to %d" %
                    (seq, along, along_min, along_max))
            if abs(cross) > 25:
                raise NotAchievedException("waypoint #%u completed %.1fm off the inbound leg" % (seq, cross))

        self.fly_home_land_and_disarm()

    def MAV_CMD_NAV_CONTINUE_AND_CHANGE_ALT(self):
        '''test MAV_CMD_NAV_CONTINUE_AND_CHANGE_ALT mission item climb, descend and neutral'''
        self.start_flying_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 30),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 400, 0, 50),
            (mavutil.mavlink.MAV_CMD_NAV_CONTINUE_AND_CHANGE_ALT, 0, 0, 120, {'p1': 1}),  # climb
            (mavutil.mavlink.MAV_CMD_NAV_CONTINUE_AND_CHANGE_ALT, 0, 0, 60, {'p1': 2}),  # descend
            (mavutil.mavlink.MAV_CMD_NAV_CONTINUE_AND_CHANGE_ALT, 0, 0, 90, {'p1': 0}),  # neutral
            (mavutil.mavlink.MAV_CMD_NAV_LOITER_UNLIM, 0, 0, 90),
        ])

        # each item completes on altitude alone, so the altitude when
        # the mission moves on shows which target the vehicle used.
        # All three directions also complete within 5m of the target
        for (seq, alt_min, alt_max) in [
                (3, 114, 130),  # climb to 120m
                (4, 50, 66),    # descend to 60m
                (5, 84, 96),    # neutral at 90m
        ]:
            self.wait_current_waypoint(seq, timeout=120)
            self.wait_current_waypoint(seq+1, timeout=120)
            alt = self.get_altitude(relative=True)
            self.progress("Item %u complete at %.1fm" % (seq, alt))
            if alt < alt_min or alt > alt_max:
                raise NotAchievedException(
                    "Item %u completed at %.1fm, want %.0f to %.0f" % (seq, alt, alt_min, alt_max))

        self.fly_home_land_and_disarm()

    def InteractTest(self):
        '''just takeoff'''

        if self.mavproxy is None:
            raise NotAchievedException("Must be started with --map")

        self.start_flying_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 30),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 800, 0, 0),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 800, 800, 0),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 0, 400, 0),
        ])

        self.wait_current_waypoint(4)

        self.context_set_speedup(1)

        self.mavproxy.interact()

    def MAV_CMD_MISSION_START(self):
        '''test MAV_CMD_MISSION_START starts AUTO'''
        self.upload_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 800, 0, 0),
        ])
        for run_cmd in self.run_cmd, self.run_cmd_int:
            self.change_mode('LOITER')
            run_cmd(mavutil.mavlink.MAV_CMD_MISSION_START)
            self.wait_mode('AUTO')

        self.start_subtest("refused if AUTO may not be entered from the GCS")
        self.change_mode('LOITER')
        self.set_parameter("FLTMODE_GCSBLOCK", 1 << 9)  # AUTO
        for run_cmd in self.run_cmd, self.run_cmd_int:
            run_cmd(mavutil.mavlink.MAV_CMD_MISSION_START, want_result=mavutil.mavlink.MAV_RESULT_FAILED)
            self.assert_mode_is('LOITER')

    def MAV_CMD_NAV_LOITER_UNLIM(self):
        '''test receiving MAV_CMD_NAV_LOITER_UNLIM from GCS'''
        self.start_subtest("refused if LOITER may not be entered from the GCS")
        self.change_mode('FBWA')
        self.set_parameter("FLTMODE_GCSBLOCK", 1 << 10)  # LOITER
        for run_cmd in self.run_cmd, self.run_cmd_int:
            run_cmd(mavutil.mavlink.MAV_CMD_NAV_LOITER_UNLIM, want_result=mavutil.mavlink.MAV_RESULT_FAILED)
            self.assert_mode_is('FBWA')
        self.set_parameter("FLTMODE_GCSBLOCK", 0)

        self.start_subtest("changes into LOITER")
        self.takeoff(10)
        self.run_cmd(mavutil.mavlink.MAV_CMD_NAV_LOITER_UNLIM)
        self.wait_mode('LOITER')
        self.change_mode('GUIDED')
        self.run_cmd_int(mavutil.mavlink.MAV_CMD_NAV_LOITER_UNLIM)
        self.wait_mode('LOITER')
        self.fly_home_land_and_disarm()

    def MAV_CMD_NAV_RETURN_TO_LAUNCH(self):
        '''test receiving MAV_CMD_NAV_RETURN_TO_LAUNCH from GCS'''
        self.set_parameter('RTL_AUTOLAND', 1)
        self.start_flying_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 30),
            (mavutil.mavlink.MAV_CMD_NAV_LOITER_UNLIM, 0, 0, 30),
            self.create_MISSION_ITEM_INT(
                mavutil.mavlink.MAV_CMD_DO_LAND_START,
            ),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 800, 0, 0),
        ])

        for run_cmd in self.run_cmd, self.run_cmd_int:
            self.wait_current_waypoint(2)
            run_cmd(mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH)
            self.wait_current_waypoint(4)
            self.set_current_waypoint(2)
        self.fly_home_land_and_disarm()

    def location_from_ADSB_VEHICLE(self, m) -> Location:
        '''return a Location extracted from an ADSB_VEHICLE mavlink
        message; a geometric ADSB altitude is AMSL'''
        if m.altitude_type != mavutil.mavlink.ADSB_ALTITUDE_TYPE_GEOMETRIC:
            raise ValueError("Expected geometric alt")
        return Location(
            m.lat*1e-7,
            m.lon*1e-7,
            m.altitude/1000.0585,  # mm -> m
            AltFrame.ABSOLUTE,
        )

    def SagetechMXS(self):
        '''test Sagetech MXS ADSB device driver'''
        sim_name = "sagetech_mxs"
        self.set_parameters({
            "SERIAL5_PROTOCOL": 35,
            "ADSB_TYPE": 4,  # Sagetech-MXS
            "SIM_ADSB_TYPES": 8,  # Sagetech-MXS
            "SIM_ADSB_COUNT": 5,
        })
        self.customise_SITL_commandline(["--serial5=sim:%s" % sim_name])
        m = self.assert_receive_message("ADSB_VEHICLE")
        adsb_vehicle_loc = self.location_from_ADSB_VEHICLE(m)
        self.progress("ADSB Vehicle at loc %s" % str(adsb_vehicle_loc))
        home = self.home_position_as_location()
        self.assert_distance(home, adsb_vehicle_loc, 0, 10000)

    def MinThrottle(self):
        '''Make sure min throttle does not apply in manual mode and does in FBWA'''

        servo_min = self.get_parameter("RC3_MIN")
        servo_max = self.get_parameter("RC3_MAX")
        min_throttle = 10
        servo_min_throttle = servo_min + (servo_max - servo_min) * (min_throttle / 100)

        # Set min throttle
        self.set_parameter('THR_MIN', min_throttle)

        # Should be 0 throttle while disarmed
        self.change_mode("MANUAL")
        self.drain_mav() # make sure we have the latest data before checking throttle output
        self.assert_servo_channel_value(3, servo_min)

        # Arm and check throttle is still 0 in manual
        self.wait_ready_to_arm()
        self.arm_vehicle()
        self.drain_mav()
        self.assert_servo_channel_value(3, servo_min)

        # FBWA should apply throttle min
        self.change_mode("FBWA")
        self.drain_mav()
        self.assert_servo_channel_value(3, servo_min_throttle)

        # that min throttle rolls the vehicle along the ground, and once
        # it passes GPS_IS_FLYING_SPEED_MS (1.5m/s) Plane judges itself
        # to be flying - isFlyingProbability low-passes up to 1 over
        # about a second - and AP_Arming_Plane::disarm() then correctly
        # refuses a GCS disarm.  How far it gets to roll is set by the
        # wall-clock cost of the checks above, so under --parallel load
        # the disarm below came back MAV_RESULT_FAILED.  Cut the
        # throttle and let it stop first; the flying estimate falls back
        # below the threshold well before the vehicle is this slow.
        self.change_mode("MANUAL")
        self.wait_groundspeed(0, 0.5)
        self.disarm_vehicle()

        # min throttle should not be applied while disarmed
        self.change_mode("FBWA")
        self.drain_mav()
        self.assert_servo_channel_value(3, servo_min)

    def ClimbThrottleSaturation(self):
        '''check what happens when throttle is saturated in GUIDED'''
        self.set_parameters({
            "TECS_CLMB_MAX": 30,
            "TKOFF_ALT": 1000,
        })

        self.change_mode("TAKEOFF")
        self.wait_ready_to_arm()
        self.arm_vehicle()
        self.wait_message_field_values('VFR_HUD', {
            "throttle": 100,
        }, minimum_duration=30, timeout=90)
        self.disarm_vehicle(force=True)
        self.reboot_sitl()

    def GuidedAttitudeNoGPS(self):
        '''test that guided-attitude still works with no GPS'''
        self.takeoff(30)
        self.change_mode('GUIDED')
        self.context_push()
        self.set_parameter('SIM_GPS1_ENABLE', 0)
        self.delay_sim_time(30, reason="GPS disable to take effect")
        self.set_attitude_target()
        self.context_pop()
        self.fly_home_land_and_disarm()

    def ScriptStats(self):
        '''test script stats logging'''
        self.context_push()
        self.set_parameters({
            'SCR_ENABLE': 1,
            'SCR_DEBUG_OPTS': 8,  # runtime memory usage and time
            # this test never arms, so its boot only produces an
            # onboard log if disarmed logging is on.  LOG_DISARMED=1 is
            # only a suite default, and a predecessor which restarts
            # SITL with its own defaults file can leave it at 0 - in
            # which case the scan below reads a previous boot's log,
            # which has no SCR records for these scripts:
            #     ScriptStats (test script stats logging) (Did not see
            #     simple_loop.lua script)
            'LOG_DISARMED': 1,
            # SCR is a streaming message, so the logger's rate limiter
            # applies - and as this test never arms the limit is
            # LOG_DARM_RATEMAX: 5Hz, one record per 200ms per message
            # type.  The scripts here all reschedule at 1000ms and run
            # within a millisecond of each other, so they compete for
            # that one slot.  should_log() reuses its decision for the
            # rest of the scheduler tick, so two runs which share a tick
            # are both logged, but when they straddle one the second is
            # judged on its own, sees 1ms < 200ms, and is refused.
            # Under a loaded parallel run they straddle every cycle and
            # one script's stats never appear at all - a failing run
            # logged 155 records for strings.lua and not one for
            # simple_loop.lua, which had run 158 times:
            #     ScriptStats (test script stats logging) (Did not see
            #     simple_loop.lua script stats in onboard log)
            # Both limits have to go: zeroing only the disarmed one
            # falls back to LOG_FILE_RATEMAX (10Hz, 100ms) and the later
            # record still loses.
            'LOG_DARM_RATEMAX': 0,
            'LOG_FILE_RATEMAX': 0,
        })
        self.install_test_scripts_context([
            "math.lua",
            "strings.lua",
        ])
        self.install_example_script_context('simple_loop.lua')
        self.context_collect('STATUSTEXT')

        self.reboot_sitl()

        self.wait_statustext('hello, world')
        delay = 20
        self.delay_sim_time(delay, reason='gather some stats')
        self.wait_statustext("math.lua exceeded time limit", check_context=True, timeout=0)

        # Poll for the record rather than reading the log once.  Which
        # scripts have had a turn by any particular moment is not ours
        # to decide: math.lua is deliberately a hog and overruns its
        # time limit repeatedly, and on a loaded machine it can consume
        # the whole of this window - a failing run logged 27 records for
        # strings.lua and not one for simple_loop.lua, which had never
        # been given a slot:
        #     ScriptStats (test script stats logging) (Did not see
        #     simple_loop.lua script)
        self.wait_dataflash_message(
            ['SCR'],
            lambda m: m.Name == "simple_loop.lua",
            timeout=120,
            description="simple_loop.lua script stats",
        )

#        self.progress(f"math took {runtime} seconds to run over {delay} seconds")
#        if runtime == 0:
#            raise NotAchievedException("Expected non-zero runtime for math")

        self.context_pop()
        self.reboot_sitl()

    def GPSPreArms(self):
        '''ensure GPS prearm checks work'''
        self.wait_ready_to_arm()
        self.start_subtest('DroneCAN sanity checks')
        self.set_parameter('GPS1_TYPE', 9)
        self.set_parameter('GPS2_TYPE', 9)
        self.set_parameter('GPS1_CAN_OVRIDE', 130)
        self.set_parameter('GPS2_CAN_OVRIDE', 130)
        self.assert_prearm_failure(
            "set for multiple GPS",
            other_prearm_failures_fatal=False,
        )

    def SetHomeAltChange(self):
        '''check modes retain altitude when home alt changed'''
        for mode in 'FBWB', 'CRUISE', 'LOITER':
            self.set_rc(3, 1000)
            self.wait_ready_to_arm()
            home = self.home_position_as_location()
            home_alt_amsl = home.get_alt_m(AltFrame.ABSOLUTE)
            target_alt = 20
            self.takeoff(target_alt, mode="TAKEOFF")
            self.wait_altitude(
                home_alt_amsl+target_alt-5,
                home_alt_amsl+target_alt+5,
                relative=False,
                minimum_duration=20,
                timeout=60,
            )
            self.set_rc(3, 1500)
            self.change_mode(mode)
            self.set_home(self.offset_location_up(home, 40))
            self.wait_altitude(
                home_alt_amsl+target_alt-5,
                home_alt_amsl+target_alt+5,
                relative=False,
                minimum_duration=10,
                timeout=15,
            )
            self.disarm_vehicle(force=True)
            self.reboot_sitl()

    def SetHomeAltChange2(self):
        '''ensure TECS operates predictably as home altitude changes continuously'''
        '''
        This can happen when performing a ship landing, where the home
        coordinates are continuously set by the ship GNSS RX.
        '''
        self.set_parameter('TRIM_THROTTLE', 70)
        self.wait_ready_to_arm()
        home = self.home_position_as_location()
        target_alt = 20
        self.takeoff(target_alt, mode="TAKEOFF")
        self.change_mode("LOITER")
        self.delay_sim_time(20, reason="plane to settle") # Let the plane settle.

        # LOITER holds whatever altitude the vehicle was at when it was
        # entered, which is the takeoff climb's overshoot rather than
        # target_alt - with TRIM_THROTTLE at 70 that overshoot has been
        # seen as high as 8m, which on its own busts the 5m band below.
        # What this test is actually about is whether moving home
        # disturbs that held altitude, so measure it rather than assume
        # it:
        settled_alt = self.get_altitude(relative=False)
        self.progress("Holding %.2fm before home is moved" % settled_alt)

        # Produce sine waves in home altitude change.  The phase comes
        # from the sample index, not from the clock: each iteration
        # costs a set_home round trip, which is wall-clock-bounded and
        # so burns simulated time in proportion to the achieved speedup.
        # Under --parallel load that reached ~2.5s of simulated time per
        # iteration, which sampled the old 1Hz clock-driven sine at
        # almost exactly its period - it aliased to a +/-5m wobble
        # instead of the intended +/-40m, and the test stimulated
        # nothing at all.
        cycles = 2
        samples_per_cycle = 10
        # the +1 makes the last sample land back on phase zero, so home
        # is left where it started rather than 23m low - otherwise the
        # check below is made while the vehicle is chasing a target we
        # moved and then abandoned:
        for i in range(cycles * samples_per_cycle + 1):
            self.set_home(self.offset_location_up(
                home, 40*math.sin(i*(2*math.pi)/samples_per_cycle)))
            self.delay_sim_time(0.1, reason="home update interval")

        # Test if the altitude is still within bounds.
        self.wait_altitude(settled_alt-5, settled_alt+5, relative=False, minimum_duration=1, timeout=2)
        self.disarm_vehicle(force=True)
        self.reboot_sitl()

    def SetHomeAltChange3(self):
        '''same as SetHomeAltChange, but the home alt change occurs during TECS operation'''
        self.wait_ready_to_arm()
        home = self.home_position_as_location()
        target_alt = 20
        self.takeoff(target_alt, mode="TAKEOFF")
        self.change_mode("LOITER")
        self.delay_sim_time(20, reason="plane to settle") # Let the plane settle.

        # hold the altitude the plane actually settled at: TAKEOFF can
        # overshoot under load and LOITER then holds the overshoot;
        # remove this re-reference once #34082 fixes the overshoot.
        settled_alt = self.get_altitude(relative=False)

        self.set_home(self.offset_location_up(home, 40))
        self.wait_altitude(
            settled_alt-5,
            settled_alt+5,
            relative=False,
            minimum_duration=10,
            timeout=10.1,
        )

        self.disarm_vehicle(force=True)
        self.reboot_sitl()

    def ForceArm(self):
        '''check force-arming functionality'''
        self.set_parameter("SIM_GPS1_ENABLE", 0)
        # 21196 is the mavlink standard, 2989 is legacy
        for magic_value in 21196, 2989:
            self.wait_sensor_state(mavutil.mavlink.MAV_SYS_STATUS_PREARM_CHECK,
                                   present=True,
                                   enabled=True,
                                   healthy=False,
                                   )
            self.run_cmd(
                mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                p1=1,  # ARM
                p2=0,
                want_result=mavutil.mavlink.MAV_RESULT_FAILED,
            )
            self.run_cmd(
                mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                p1=1,  # ARM
                p2=magic_value,
                want_result=mavutil.mavlink.MAV_RESULT_ACCEPTED,
            )
            self.disarm_vehicle()

    def CompassLearnInFlight(self):
        '''check we can learn compass offsets in flight'''
        # a successful learn makes the firmware save the offsets it found,
        # which the suite has no record of and cannot put back
        self.context_preserve_parameters([
            "COMPASS_OFS_X", "COMPASS_OFS_Y", "COMPASS_OFS_Z",
            "COMPASS_OFS2_X", "COMPASS_OFS2_Y", "COMPASS_OFS2_Z",
            "COMPASS_OFS3_X", "COMPASS_OFS3_Y", "COMPASS_OFS3_Z",
        ])
        # learning completes only when the EKF's GSF yaw estimator is
        # converged.  Flying done by earlier tests in the same boot can
        # leave the EKF in a state where the GSF hovers above the
        # convergence threshold for the length of this test - so reboot
        # to run from a known state
        self.reboot_sitl()
        self.context_push()
        self.set_parameters({
            "COMPASS_OFS_X": 1100,
        })
        self.assert_prearm_failure("Check mag field", other_prearm_failures_fatal=False)
        self.context_pop()
        self.wait_ready_to_arm()
        self.takeoff(30, mode='TAKEOFF')
        self.assert_parameter_value("COMPASS_OFS_X", 20, epsilon=30)
        # fly straight and level for a bit to let GSF converge for accurate learning
        self.change_mode("FBWB") # not "CRUISE" to avoid heading track with bad compass
        self.wait_distance(200, accuracy=20)
        old_compass_ofs_x = self.get_parameter('COMPASS_OFS_X')
        self.set_parameters({
            "COMPASS_OFS_X": 1100,
        })
        # the autopilot zeroes COMPASS_LEARN itself when learning
        # completes, so a verified parameter-set could race with that
        # and re-trigger learning; send it unverified, but tracked so
        # a test failure reverts it - a leaked COMPASS_LEARN=3 stops
        # the EKFs using the compass, breaking all subsequent tests
        self.send_set_parameter("COMPASS_LEARN", 3, add_to_context=True)  # 3 is in-flight learning
        # learning completes only when the EKF's GSF yaw estimator is
        # converged, and straight-and-level flight gives the GSF no yaw
        # observability - its variance slowly grows.  Bank into a
        # gentle turn to give it the accelerations it needs
        self.set_rc(1, 1600)
        try:
            self.wait_parameter_value("COMPASS_LEARN", 0, timeout=30)
        finally:
            self.set_rc(1, 1500)
        self.assert_parameter_value("COMPASS_OFS_X", old_compass_ofs_x, epsilon=30)
        self.fly_home_land_and_disarm()
        self.reboot_sitl()
        self.assert_parameter_value("COMPASS_OFS_X", old_compass_ofs_x, epsilon=30)

    def _MAV_CMD_EXTERNAL_WIND_ESTIMATE(self, command):
        # the external wind estimate is only used by DCM, and WIND
        # reports the active estimator's wind, so keep DCM active
        # rather than racing EKF3 becoming active after the reboot.
        # DCM's own wind estimator blends the (near-zero) airspeed
        # into its wind on each GPS sample, even on the ground, so
        # stop it using the airspeed sensor or the commanded wind
        # decays before we see it:
        self.set_parameters({
            'AHRS_EKF_TYPE': 0,
            'ARSPD_USE': 0,
        })
        self.reboot_sitl()
        self.wait_gps_fix_type_gte(3)
        self.delay_sim_time(5, reason="let DCM settle after GPS lock")

        def cmp_with_variance(a, b, p):
            return abs(a - b) < p

        def check_eq(speed, direction, ret_dir, timeout=1):
            command(mavutil.mavlink.MAV_CMD_EXTERNAL_WIND_ESTIMATE, p1=speed, p3=direction)

            tstart = self.get_sim_time()
            while True:
                if self.get_sim_time_cached() - tstart > timeout:
                    raise NotAchievedException(
                        f"Failed to set wind speed or/and direction: speed != {speed} or direction != {direction}")

                m = self.assert_receive_message("WIND")
                if cmp_with_variance(m.speed, speed, 0.5) and cmp_with_variance(m.direction, ret_dir, 5):
                    return True

        check_eq(1, 45, 45)
        check_eq(2, 90, 90)
        check_eq(3, 120, 120)
        check_eq(4, 180, -180)
        check_eq(5, 240, -120)
        check_eq(6, 320, -40)
        check_eq(7, 360, 0)

        command(mavutil.mavlink.MAV_CMD_EXTERNAL_WIND_ESTIMATE, p1=-2, p3=90, want_result=mavutil.mavlink.MAV_RESULT_DENIED)
        command(mavutil.mavlink.MAV_CMD_EXTERNAL_WIND_ESTIMATE, p1=2, p3=-90, want_result=mavutil.mavlink.MAV_RESULT_DENIED)
        command(mavutil.mavlink.MAV_CMD_EXTERNAL_WIND_ESTIMATE, p1=-2, p3=-90, want_result=mavutil.mavlink.MAV_RESULT_DENIED)
        command(mavutil.mavlink.MAV_CMD_EXTERNAL_WIND_ESTIMATE, p1=2, p3=370, want_result=mavutil.mavlink.MAV_RESULT_DENIED)

    def FenceDoubleBreach(self):
        '''test breaching the fence twice'''
        self.wait_ready_to_arm()

        fence_centre_ne = (0, -500)

        fence_centre = self.get_location()
        fence_centre = self.offset_location_ne(fence_centre, fence_centre_ne[0], fence_centre_ne[1])

        self.set_parameters({
            "RTL_AUTOLAND": 2,
        })

        alt = 50
        self.upload_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 200, 0, alt),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, fence_centre_ne[0], fence_centre_ne[1], alt),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 0, -750, alt),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 0, -1000, alt),
            self.create_MISSION_ITEM_INT(
                mavutil.mavlink.MAV_CMD_DO_LAND_START,
            ),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 800, 800, alt),
        ])

        self.upload_fences_from_locations([
            (mavutil.mavlink.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_EXCLUSION, [
                self.offset_location_ne(fence_centre, -200, -200), # bl
                self.offset_location_ne(fence_centre, -200, 200), # br
                self.offset_location_ne(fence_centre, 200, 200), # tr
                self.offset_location_ne(fence_centre, 200, -200), # tl,
            ]),
        ])

        self.do_fence_enable()

        self.takeoff(mode='FBWA')
        self.set_rc(3, 1500)

        self.change_mode('AUTO')

        self.context_collect('STATUSTEXT')

        self.wait_statustext('Polygon fence breached', timeout=300)
        self.wait_current_waypoint(6)
        self.wait_distance_to_location(fence_centre, 350, 20000)

        self.set_current_waypoint(2)

        self.wait_statustext('Polygon fence breached', timeout=300)
        self.wait_current_waypoint(6, timeout=5)
        self.fly_home_land_and_disarm()

    def PlaneDAABindingGuards(self):
        """Lua vehicle APIs must work with and without the optional DAA bindings."""
        self.install_script_content_context("daa-binding-guards.lua", """
local SCRIPT_NAME = "DAA Binding Guard Test"
local SCRIPT_NAME_SHORT = "DAABnd"
local SCRIPT_VERSION = "1.0.0"

local function update()
    if not ahrs:home_is_set() then
        return update, 100
    end
    -- This shared vehicle API must remain usable even without scripted avoidance.
    assert(vehicle:set_crosstrack_start(ahrs:get_home()), "shared crosstrack API failed")
    local enabled = param:get("AVD_GND_ALT") ~= nil
    assert((OAScripting ~= nil) == enabled, "DAA singleton/parameter guards disagree")
    if enabled then
        assert(type(OAScripting.find_threats) == "function", "DAA query binding missing")
        assert(vehicle:get_crosstrack_enabled() == true, "crosstrack start did not enable")
        assert(vehicle:set_crosstrack_enabled(false), "crosstrack disable failed")
        assert(vehicle:get_crosstrack_enabled() == false, "crosstrack stayed enabled")
        assert(vehicle:set_crosstrack_enabled(true), "crosstrack restore failed")
        assert(vehicle:get_crosstrack_enabled() == true, "crosstrack stayed disabled")
    else
        assert(vehicle.set_crosstrack_enabled == nil, "DAA setter leaked into Lua-only build")
        assert(vehicle.get_crosstrack_enabled == nil, "DAA getter leaked into Lua-only build")
    end
    gcs:send_text(6, SCRIPT_NAME_SHORT .. " " .. SCRIPT_VERSION .. " passed: " ..
                 (enabled and "DAA enabled" or "DAA disabled"))
end

assert(SCRIPT_NAME ~= "")
return update()
""")
        self.set_parameters({"SCR_ENABLE": 1, "SCR_VM_I_COUNT": 100000})
        self.context_collect("STATUSTEXT")
        self.reboot_sitl()
        self.wait_text("DAABnd 1.0.0 passed: DAA", check_context=True, timeout=60)

    def install_planedaa_scripts(self):
        """Install planedaa.lua and every module it requires.

        planedaa.lua is split so that the applet holds avoidance POLICY and the modules
        hold mechanism; a module missing at runtime is a load failure, not a degraded
        mode, so they are installed together and this is the single place to add another.
        """
        self.install_applet_script_context("planedaa.lua")
        for module in ("mavlink_wrappers.lua", "daageo.lua", "daaobs.lua", "daaltr.lua", "daacore.lua"):
            self.install_script_module_context(
                self.script_modules_source_path(module),
                module,
            )
        # planedaa + its modules need more than the default 200 KB SITL heap to run.
        self.set_parameters({"SCR_HEAP_SIZE": 278528})

    def PlaneDAAHomeFencePreArm(self):
        """Home inside the DAA fence buffer must fail auxiliary arming checks."""
        self.install_planedaa_scripts()
        self.set_parameters({
            "SCR_ENABLE": 1,
            "SCR_VM_I_COUNT": 1000000,
            "FENCE_ENABLE": 0,
            "FENCE_TYPE": 4,
            "FENCE_ACTION": 0,
            "RC7_OPTION": 308,
        })
        self.context_collect('STATUSTEXT')
        self.reboot_sitl()
        self.wait_ready_to_arm()
        home = self.home_position_as_location()
        self.upload_fences_from_locations([(
            mavutil.mavlink.MAV_CMD_NAV_FENCE_CIRCLE_EXCLUSION,
            {"radius": 60, "loc": self.offset_location_ne(home, 100, 0)},
        )])
        self.wait_text("Plane DAA", check_context=True, timeout=60)
        self.set_rc(7, 1000)
        failure = "pDAA: Fence too close to home for DAA"

        def refresh_check():
            self.delay_sim_time(6, reason="allow DAA parameters and pre-arm check to refresh")

        def expect_arm_success():
            refresh_check()
            self.arm_vehicle()
            self.disarm_vehicle()

        # Stored but disabled fences must not block arming. Once enabled, home
        # is physically clear by 40 m, but inside the default turn-radius buffer.
        expect_arm_success()
        self.set_parameter("FENCE_ENABLE", 1)
        refresh_check()
        self.assert_arm_failure(failure)

        # Clearance changes must release and re-apply authorization without
        # restarting the script. Successful arms prove this is not just text.
        self.set_parameter("DAA_MARGIN_FENCE", 20)
        expect_arm_success()
        self.set_parameter("DAA_MARGIN_FENCE", 60)
        refresh_check()
        self.assert_arm_failure(failure)

        self.set_rc(7, 2000)
        expect_arm_success()
        self.set_rc(7, 1000)
        refresh_check()
        self.assert_arm_failure(failure)

        self.set_parameter("DAA_AVD_ACTION", 0)
        expect_arm_success()
        self.set_parameter("DAA_AVD_ACTION", 1)
        refresh_check()
        self.assert_arm_failure(failure)

        # Uploading a fence farther from home must also clear the failure.
        self.upload_fences_from_locations([(
            mavutil.mavlink.MAV_CMD_NAV_FENCE_CIRCLE_EXCLUSION,
            {"radius": 60, "loc": self.offset_location_ne(home, 200, 0)},
        )])
        expect_arm_success()

        # Match the flight-log case with a polygon boundary close to home.
        self.upload_fences_from_locations([(
            mavutil.mavlink.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_EXCLUSION, [
                self.offset_location_ne(home, 40, -100),
                self.offset_location_ne(home, 40, 100),
                self.offset_location_ne(home, 100, 100),
                self.offset_location_ne(home, 100, -100),
            ],
        )])
        refresh_check()
        self.assert_arm_failure(failure)
        self.set_parameter("FENCE_ENABLE", 0)
        expect_arm_success()

        self.set_parameter("FENCE_ENABLE", 1)

        # Home is inside an inclusion circle, but only 40 m from its edge.
        # A smaller DAA margin must permit arming; the normal margin must not.
        self.upload_fences_from_locations([(
            mavutil.mavlink.MAV_CMD_NAV_FENCE_CIRCLE_INCLUSION,
            {"radius": 100, "loc": self.offset_location_ne(home, 60, 0)},
        )])
        refresh_check()
        self.assert_arm_failure(failure)
        self.set_parameter("DAA_MARGIN_FENCE", 20)
        expect_arm_success()
        self.set_parameter("DAA_MARGIN_FENCE", 60)

        # Keep the vehicle inside a generous inclusion polygon, then move only
        # home outside it. This isolates DAA's home check from the core check
        # for a vehicle that is itself breaching the fence.
        self.upload_fences_from_locations([(
            mavutil.mavlink.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION, [
                self.offset_location_ne(home, -200, -200),
                self.offset_location_ne(home, -200, 200),
                self.offset_location_ne(home, 200, 200),
                self.offset_location_ne(home, 200, -200),
            ],
        )])
        expect_arm_success()
        self.set_home(self.offset_location_ne(home, 240, 0))
        refresh_check()
        self.assert_arm_failure(failure)
        self.set_home(home)
        expect_arm_success()

    def PlaneDAAFenceBreachEscape(self):
        '''planedaa must not trap the plane inside an exclusion fence after a breach.
        Home is inside a large exclusion circle.  The fence is enabled after takeoff
        so arming is normal.  Once planedaa starts (after STARTUP_DELAY) and the fence
        is breached, fence:get_breaches() is non-zero; the fix causes it to skip fence
        avoidance so the plane can reach the waypoint outside the fence.  Without the
        fix the bendy ruler traps the plane inside and the test times out.'''
        self.install_planedaa_scripts()
        self.context_collect('STATUSTEXT')

        self.set_parameters({
            "SCR_ENABLE": 1,
            "SCR_VM_I_COUNT": 1000000,
            "AVD_ENABLE": 1,
            "FENCE_ENABLE": 0,   # start OFF so arming is not blocked
            "FENCE_TYPE": 4,     # polyfence only (includes MAV_CMD_NAV_FENCE_CIRCLE_EXCLUSION)
            "FENCE_ACTION": 0,   # report only — do not RTL on breach
        })

        # exclusion circle centred 200 m north of home, radius 400 m.
        # home is 200 m from the centre — well inside the exclusion.
        home = self.home_position_as_location()
        circle_centre = self.offset_location_ne(home, 200, 0)
        self.upload_fences_from_locations([(
            mavutil.mavlink.MAV_CMD_NAV_FENCE_CIRCLE_EXCLUSION,
            {"radius": 400, "loc": circle_centre},
        )])

        self.reboot_sitl()

        # This test is about the fix that lets avoidance skip a breached fence, not the
        # trapped failsafe - home is deliberately inside the exclusion the whole time,
        # which the trap would otherwise treat as a sustained compromise and RTL. The
        # script registers this parameter when it loads, so it can only be set post-boot.
        self.set_parameter("DAA_TRAP_ACT", 0)

        # mission: takeoff → waypoint 800 m north (outside the fence) → RTL
        self.start_flying_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 80),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 800, 0, 80),
            (mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, 0),
        ])

        # Enable the fence once the plane is airborne.  Home is inside the
        # exclusion circle so the breach is immediate — no force-arm needed.
        self.wait_altitude(10, 1000, relative=True, timeout=30)
        self.do_fence_enable()

        # wait for planedaa to announce it is active (after its internal STARTUP_DELAY)
        self.wait_text("Plane DAA", check_context=True, timeout=60)

        # if the fix is absent, bendy ruler traps the plane inside the fence and
        # the current waypoint never advances past 2; the timeout will fire.
        self.wait_current_waypoint(3, timeout=150)

        self.do_fence_disable()
        self.disarm_vehicle(force=True)

    def PlaneDAAFenceAvoidance(self):
        '''planedaa must avoid every fence type reported by OAScripting:find_threats().
        Exclusion fences (circle and polygon) sit across the path to a waypoint
        1 km north; the plane must detour around them and still reach the
        waypoint without ever breaching.  Inclusion fences (polyfence circle,
        polyfence polygon and the FENCE_TYPE=2 home circle) surround home with
        the waypoint outside; the plane must approach the boundary but stay
        contained, again without ever breaching.  Each scenario also asserts that the
        obstacle ALERT reaches the GCS, which catches the whole message path being
        suppressed.'''
        self.install_planedaa_scripts()

        self.set_parameters({
            "SCR_ENABLE": 1,
            "SCR_VM_I_COUNT": 1000000,
            "AVD_ENABLE": 1,
            "FENCE_ENABLE": 0,   # enabled in-flight so arming is unimpeded
            "FENCE_ACTION": 0,   # report only — a breach must fail the test, not RTL
        })

        home = self.home_position_as_location()

        # the takeoff climb covers several hundred metres before the mission
        # navigation (and with it DAA avoidance) takes over, so the obstacles
        # sit beyond 1 km and the fence is only enabled once takeoff completes.
        excl_circle = [(
            mavutil.mavlink.MAV_CMD_NAV_FENCE_CIRCLE_EXCLUSION,
            {"radius": 200, "loc": self.offset_location_ne(home, 1200, 0)},
        )]
        excl_polygon = [(
            mavutil.mavlink.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_EXCLUSION, [
                self.offset_location_ne(home, 1000, -200),
                self.offset_location_ne(home, 1000, 200),
                self.offset_location_ne(home, 1400, 200),
                self.offset_location_ne(home, 1400, -200),
            ],
        )]
        incl_circle = [(
            mavutil.mavlink.MAV_CMD_NAV_FENCE_CIRCLE_INCLUSION,
            {"radius": 1200, "loc": home},
        )]
        incl_polygon = [(
            mavutil.mavlink.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION, [
                self.offset_location_ne(home, 1200, -1200),
                self.offset_location_ne(home, 1200, 1200),
                self.offset_location_ne(home, -1200, 1200),
                self.offset_location_ne(home, -1200, -1200),
            ],
        )]

        # (name, FENCE_TYPE, fence items (None means home circle), expectation)
        scenarios = [
            ("circle exclusion", 4, excl_circle, "detour"),
            ("polygon exclusion", 4, excl_polygon, "detour"),
            ("circle inclusion", 4, incl_circle, "contain"),
            ("polygon inclusion", 4, incl_polygon, "contain"),
            ("home circle", 2, None, "contain"),
        ]

        for (name, fence_type, fence_items, expectation) in scenarios:
            self.start_subtest("planedaa avoids %s fence" % name)
            self.context_push()
            self.context_collect('STATUSTEXT')

            self.set_parameters({
                "FENCE_TYPE": fence_type,
                "FENCE_RADIUS": 1200,  # only used by the home circle fence
            })
            if fence_items is None:
                self.clear_fence()
            else:
                self.upload_fences_from_locations(fence_items)

            self.reboot_sitl()
            self.wait_ready_to_arm()

            # the script registers its parameters when it loads at boot.
            # give the bendy ruler extra clearance: the applet can erode
            # most of the margin while skirting along a fence boundary.
            self.set_parameter("DAA_MARGIN_FENCE", 100)

            # mission: takeoff then a waypoint 2 km north, then RTL.  The
            # exclusion fences make the waypoint reachable only via a detour;
            # the inclusion fences put it out of reach entirely.
            self.start_flying_simple_relhome_mission([
                (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 50),
                (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 2000, 0, 80),
                (mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, 0),
            ])

            # enable the fence once takeoff is complete; during the takeoff
            # climb the plane tracks the runway heading and cannot dodge.
            self.wait_current_waypoint(2, timeout=120)
            self.do_fence_enable()

            # planedaa announces itself once its STARTUP_DELAY has elapsed
            self.wait_text("Plane DAA", check_context=True, timeout=60)

            if expectation == "detour":
                # the plane must dodge the obstacle and still reach the waypoint
                self.wait_current_waypoint(3, timeout=400)
            else:
                # the plane must approach the boundary but never cross it
                self.wait_distance_to_home(700, 100000, timeout=240)
                self.delay_sim_time(60, reason="ensure containment holds")

            if self.statustext_in_collections("fence breached") is not None:
                raise NotAchievedException(
                    "Fence breached during %s scenario" % name)

            # the pilot must actually be told.  alert_obstacle() suppresses the
            # ALERT when the reported range exceeds DAA_DETECT_M, and a fence carries
            # no single location, so this regressed silently once before: the range
            # was measured to an unset Location (lat/lng 0,0) and every fence ALERT
            # was dropped.  Nothing else in the suite reads a DAA message body.
            if self.statustext_in_collections("ALERT:") is None:
                raise NotAchievedException(
                    "no obstacle ALERT sent for %s scenario" % name)

            self.do_fence_disable()
            self.disarm_vehicle(force=True)
            self.context_pop()

    def PlaneDAAFenceLabelScoped(self):
        '''The AVOIDING distance for a fence must belong to the SAME fence category the
        message labels.  fence_distance() used to return the nearest fence boundary of any
        type, so with more than one fence type present the "Excl. Circle" line could show
        the distance to a nearer inclusion polygon instead (seen in flight in a fence
        cluster).  This loads two fence types at once - an exclusion circle across the path
        (which the plane detours around, so the messages are labelled "Excl. Circle") and a
        large inclusion polygon whose west edge runs ~120 m to the side of the leg (always
        nearer than the circle during the approach, but never the obstacle being routed
        around).  As the plane approaches, the true circle-edge distance is large (>200 m)
        while the polygon edge stays ~120 m.  So a correctly-scoped report produces at least
        one "Excl. Circle dist: >200 m"; the old unscoped behaviour never could (it would
        report the ~120 m polygon under the circle label).'''
        import re
        self.install_planedaa_scripts()
        self.set_parameters({
            "SCR_ENABLE": 1,
            "SCR_VM_I_COUNT": 1000000,
            "AVD_ENABLE": 1,
            "FENCE_ENABLE": 0,
            "FENCE_ACTION": 0,   # report only - a breach fails the test rather than RTL
            "FENCE_TYPE": 4,
        })
        home = self.home_position_as_location()
        fences = [
            # exclusion circle sitting across the WP-A -> WP-B leg (the plane detours it)
            (mavutil.mavlink.MAV_CMD_NAV_FENCE_CIRCLE_EXCLUSION,
             {"radius": 60, "loc": self.offset_location_ne(home, 200, 0)}),
            # large inclusion polygon; its west edge runs 120 m west of the leg, so it is the
            # nearest boundary during the approach but is never routed around (leg is parallel,
            # and the detour is eastward, away from it)
            (mavutil.mavlink.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION, [
                self.offset_location_ne(home, 700, -120),
                self.offset_location_ne(home, 700, 600),
                self.offset_location_ne(home, -300, 600),
                self.offset_location_ne(home, -300, -120),
            ]),
        ]
        self.upload_fences_from_locations(fences)
        # collect before reboot so the script's start-up announcement is captured
        self.context_collect('STATUSTEXT')
        self.reboot_sitl()
        self.wait_ready_to_arm()
        self.set_parameter("DAA_MARGIN_FENCE", 50)
        self.start_flying_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 80),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 600, 0, 80),     # 2 north run-in
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, -150, 0, 80),    # 3 south, past the circle
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 600, 0, 80),     # 4 north again
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, -150, 0, 80),    # 5 south again
            (mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, 0),
        ])
        self.wait_current_waypoint(2, timeout=120)
        self.do_fence_enable()
        # Two passes at the circle, not one.  The AVOIDING message is rate limited to one
        # per 5 s, and the inclusion polygon and the exclusion circle are closely ranked
        # through the approach, so a single pass can easily yield no circle-labelled
        # message at all and the test then fails on an empty list rather than on a wrong
        # distance.  Observed failing in-suite while passing standalone, on unmodified
        # code.  A second pass roughly doubles the samples for ~3 s of extra run time.
        self.wait_current_waypoint(6, timeout=600)   # both passes done -> RTL
        circ_dists = []
        for st in self.context_collection('STATUSTEXT'):
            mm = re.search(r'AVOIDING: Excl. Circle dist: (\d+)m', st.text)
            if mm:
                circ_dists.append(int(mm.group(1)))
        self.progress("Excl. Circle AVOIDING distances: %s" % circ_dists)
        if not circ_dists:
            raise NotAchievedException("no 'Excl. Circle' AVOIDING messages captured")
        if max(circ_dists) <= 200:
            raise NotAchievedException(
                "Excl. Circle distances never exceeded 200 m (max %d) - fence_distance is "
                "not scoped to the labelled fence type (reporting the nearer polygon)"
                % max(circ_dists))
        self.do_fence_disable()
        self.fly_home_land_and_disarm()
        self.do_fence_disable()
        self.disarm_vehicle(force=True)

    def PlaneDAADroneAvoidance(self):
        '''planedaa must avoid an ADS-B drone (emitter type UAV = 14).  A drone is
        injected on the path to a waypoint 2 km north.  Unlike a crude aircraft it
        is classified UNCREWED_AIRCRAFT and gets the smaller DAA_MARGIN_UAV standoff with a
        bendy-ruler detour (no loiter-to-altitude), and it is labelled by its ICAO
        in hex rather than a decimal SYSID.  The ADSB_VEHICLE is re-sent
        continuously because AP_Avoidance prunes obstacles after 5 s.'''
        self.install_planedaa_scripts()

        self.set_parameters({
            "SCR_ENABLE": 1,
            "SCR_VM_I_COUNT": 1000000,
            "ADSB_TYPE": 1,     # MAVLink: ingest ADSB_VEHICLE with no ADS-B hardware
            "AVD_ENABLE": 1,    # required for AP_Avoidance to pull ADSB samples
            # pin the UAV avoidance envelope so the test is independent of the
            # defaults: horizontal radius and the vertical gate the intruder
            # (injected +10 m) must sit inside
            "AVD_UAV_XY": 150,
            "AVD_UAV_Z": 25,
        })

        # collect before reboot so the script's start-up announcement is captured
        self.context_collect('STATUSTEXT')
        self.reboot_sitl()
        self.wait_ready_to_arm()

        home = self.home_position_as_location()
        # the drone sits on the northbound leg, ~1 km ahead of home, directly on
        # the path so it is a guaranteed threat once the plane turns towards WP2
        drone_loc = self.offset_location_ne(home, 1000, 0)
        icao = 0xF00080

        self.start_flying_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 50),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 2000, 0, 80),
            (mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, 0),
        ])
        self.wait_current_waypoint(2, timeout=120)

        # planedaa announces itself once its STARTUP_DELAY has elapsed
        self.wait_text("Plane DAA", check_context=True, timeout=60)

        # inject the drone repeatedly (obstacles prune after 5 s); keep its
        # altitude within the ~25 m UAV vertical gate by matching ours.
        tstart = self.get_sim_time()
        avoided = False
        sample_count = [0]
        while self.get_sim_time() - tstart < 120:
            here = self.get_location()
            sample_count[0] += 1
            # see PlaneDAAParkedAircraftIgnored's inject() for why this jitters
            self.mav.mav.adsb_vehicle_send(
                icao,
                int(drone_loc.lat * 1e7) + (sample_count[0] % 2),
                int(drone_loc.lng * 1e7),
                mavutil.mavlink.ADSB_ALTITUDE_TYPE_PRESSURE_QNH,
                int(here.get_alt_m(AltFrame.ABSOLUTE) * 1000 + 10000),   # 10 m up, well inside the 25 m gate
                0,      # heading cdeg
                0,      # horizontal velocity cm/s
                0,      # vertical velocity cm/s
                "SIMTL80".encode("ascii"),
                mavutil.mavlink.ADSB_EMITTER_TYPE_UAV,   # emitter 14 -> UNCREWED_AIRCRAFT
                1,      # time since last communication
                65535,  # flags
                1200,   # squawk
            )
            m = self.mav.recv_match(type='STATUSTEXT', blocking=True, timeout=1)
            if m is not None and "AVOIDING" in m.text:
                avoided = True
                break
        if not avoided:
            raise NotAchievedException("planedaa did not avoid the ADS-B drone")

        # the label must identify it as an ADS-B drone by ICAO (hex), not a
        # decimal SYSID formatted from the 24-bit ICAO address
        self.wait_text("Drone:%06X" % (icao & 0xFFFFFF),
                       check_context=True, timeout=30)

        # an ADS-B-sourced drone (ICAO src_id) must be typed "adsbdrone",
        # not "mavdrone" which is reserved for a real MAVLink system id
        self.wait_text("adsbdrone", check_context=True, timeout=30)

        # and after detouring the plane must still reach the waypoint (not trapped)
        self.wait_current_waypoint(3, timeout=400)
        self.disarm_vehicle(force=True)

    def PlaneDAAHoveringDroneMissionRejoin(self):
        '''Keep avoiding a hovering MAVLink drone until the mission leg clears it.'''
        self.fly_daa_hovering_drone_rejoin()

    def PlaneDAAHoveringDroneMissedSweep(self):
        '''Keep the detour when one sweep misses the hovering drone.'''
        self.fly_daa_hovering_drone_rejoin(miss_sweep=True)

    def PlaneDAAMissedSweepBlockedDetour(self) -> None:
        '''Reject the previous detour when a second live MAVLink drone blocks it.'''
        self.fly_daa_hovering_drone_rejoin(miss_sweep=True, block_detour=True)

    def fly_daa_hovering_drone_rejoin(self, miss_sweep: bool = False, block_detour: bool = False) -> None:
        radius_m = 150
        buffer_m = 50
        self.install_planedaa_scripts()
        miss_marker = "DAA test forced one missed sweep"
        if miss_sweep:
            module = self.installed_script_module_path("daacore.lua")
            with open(module) as f:
                content = f.read()
            anchor = "        local raw_bearing_deg, raw_distance_m = best_bearing_deg, best_distance_m\n"
            if content.count(anchor) != 1:
                raise NotAchievedException("DAA sweep test seam changed")
            # Keep transmitting traffic. Suppress only one sweep result after
            # the controller has already committed to a detour.
            injection = f'''        if not self.test_missed_sweep and last_avoid_bearing_deg ~= nil
                and obstacle_avoiding ~= nil and obstacle_avoiding.sysid == 30 then
            self.test_missed_sweep = true
            obstacle_avoiding = nil
            best_bearing_deg, best_distance_m = bearing_deg, FLT_MAX
            gcs:send_text(6, "{miss_marker}")
        end
'''
            if block_detour:
                # Force the miss only after the normal probe sees the second MAVLink contact
                # on the held bearing and the first contact still gates mission rejoin.
                injection = '''        if raw_ok and not self.test_missed_sweep and last_avoid_bearing_deg ~= nil
                and moving_command.obstacle ~= nil and moving_command.obstacle.sysid == 30
                and (now_ms - moving_command.timestamp_ms):tofloat() <= MISSED_SWEEP_HOLD_MS
                and (now_ms - uint32_t(moving_command.obstacle.timestamp_ms)):tofloat() <= MISSED_SWEEP_HOLD_MS
                and moving_command.is_conflict(moving_command.obstacle, bearing_deg, target_loc) then
            if not self.test_detour_announced then
                self.test_detour_announced = true
                gcs:send_text(6, string.format("DAA test detour %.1f", last_avoid_bearing_deg))
            end
            local _, _, blocker = probe_bearing(
                last_avoid_bearing_deg, bearing_deg, distance_to_target_m, target_loc, false)
            if blocker ~= nil and blocker.sysid == 31 then
                self.test_missed_sweep = last_avoid_bearing_deg
                obstacle_avoiding = nil
                best_bearing_deg, best_distance_m = bearing_deg, FLT_MAX
            end
        end
'''
                outcome = "        local target_loc = detect_impl()\n"
                if content.count(outcome) != 1:
                    raise NotAchievedException("DAA detect test seam changed")
                content = content.replace(outcome, outcome + '''        if type(self.test_missed_sweep) == "number" then
            local held_bearing = self.test_missed_sweep
            self.test_missed_sweep = "checked"
            local retained = target_loc ~= nil
                and math.abs(wrap_180(math.deg(current_loc:get_bearing(target_loc)) - held_bearing)) < 1
            gcs:send_text(6, retained and "DAA test kept blocked detour" or "DAA test rejected blocked detour")
        end
''')
            with open(module, "w") as f:
                f.write(content.replace(anchor, injection + anchor))
        self.set_parameters({
            "SCR_ENABLE": 1,
            "SCR_VM_I_COUNT": 1000000,
            "AVD_ENABLE": 1,
            "AVD_UAV_XY": radius_m,
            "AVD_UAV_Z": 25,
        })
        self.context_collect("STATUSTEXT")
        self.reboot_sitl()
        self.wait_ready_to_arm()
        self.set_parameter("DAA_MARGIN_UAV", buffer_m)

        home = self.home_position_as_location()
        drone = self.offset_location_ne(home, 1000, 0)
        target = self.offset_location_ne(home, 2400, 0)
        altitude_mm = int((home.get_alt_m(AltFrame.ABSOLUTE) + 80) * 1000)
        self.start_flying_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 50),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 2400, 0, 80),
            (mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, 0),
        ])
        self.wait_current_waypoint(2, timeout=120)
        self.wait_text("Plane DAA", check_context=True, timeout=60)

        start = self.get_sim_time()
        last_sample_time = start - 1
        sample = 0
        completed = False
        second_drone = None
        while self.mav.messages["MISSION_CURRENT"].seq == 2:
            now = self.get_sim_time_cached()
            if now - start >= 240:
                break
            if now - last_sample_time >= 0.2:
                # Model the x500's MAVLink feed with centimetre-scale position
                # noise to distinguish live hover from a frozen estimate.
                old_sysid = self.mav.mav.srcSystem
                self.mav.mav.srcSystem = 30
                sample += 1
                try:
                    self.mav.mav.global_position_int_send(
                        int(now * 1000), int(drone.lat * 1e7) + sample % 2, int(drone.lng * 1e7),
                        altitude_mm, 80000, 0, 0, 0, 65535,
                    )
                    if second_drone is not None:
                        self.mav.mav.srcSystem = 31
                        self.mav.mav.global_position_int_send(
                            int(now * 1000), int(second_drone.lat * 1e7) + sample % 2,
                            int(second_drone.lng * 1e7), altitude_mm, 80000, 0, 0, 0, 65535,
                        )
                finally:
                    self.mav.mav.srcSystem = old_sysid
                last_sample_time = now

            msg = self.mav.recv_match(type=["SYSTEM_TIME", "STATUSTEXT", "MISSION_CURRENT"], blocking=True, timeout=0.5)
            if msg is None or msg.get_type() != "STATUSTEXT":
                continue
            if block_detour:
                if msg.text.startswith("DAA test detour "):
                    bearing = math.radians(float(msg.text.split()[-1]))
                    second_drone = self.offset_location_ne(
                        self.get_location(), 200 * math.cos(bearing), 200 * math.sin(bearing),
                    )
                elif "DAA test kept blocked detour" in msg.text:
                    raise NotAchievedException("Missed sweep retained a detour blocked by the second drone")
                elif "DAA test rejected blocked detour" in msg.text:
                    self.disarm_vehicle(force=True)
                    return
                continue
            if "AVOIDING: SYSID:30 done" not in msg.text:
                continue
            here = self.get_location()
            angle = math.radians(self.get_bearing(here, drone) - self.get_bearing(here, target))
            if math.cos(angle) > 0:
                clearance = abs(self.get_distance(here, drone) * math.sin(angle))
                self.progress("Mission rejoin clearance from hovering drone: %.1fm" % clearance)
                if clearance < radius_m + buffer_m - 5:
                    raise NotAchievedException("Released avoidance into the hovering drone's keep-out")
            completed = True

        if block_detour:
            raise NotAchievedException("The test never forced a missed sweep with the detour blocked")
        if not completed or self.mav.messages["MISSION_CURRENT"].seq != 3:
            raise NotAchievedException("Did not complete the drone detour and resume the mission")
        if miss_sweep and self.statustext_in_collections(miss_marker) is None:
            raise NotAchievedException("The test never forced a missed sweep")
        self.disarm_vehicle(force=True)

    def PlaneDAAParkedAircraftDoesNotMaskDrone(self):
        '''AP_Avoidance's find_threats()/find_aircraft() return a single closest obstacle,
        compared by clearance to each obstacle's OWN keep-out radius (AVD_WCLR_XY for a
        crewed aircraft, AVD_UAV_XY for a drone) - not raw range.  A crewed aircraft parked
        near home, with its much larger AVD_WCLR_XY radius, can therefore win that search
        and get excluded as parked (AVD_GND_ALT/AVD_GND_SPD) EVERY cycle - masking a real,
        much closer drone that never gets a turn to be evaluated at all.  This reproduces
        that exact scenario found live in the AreaXO demo (a stationary "Niska" stand-in
        near home hid a hovering drone that passed within a few metres of the flight path)
        and checks the drone still gets avoided.'''
        self.install_planedaa_scripts()

        self.set_parameters({
            "SCR_ENABLE": 1,
            "SCR_VM_I_COUNT": 1000000,
            "ADSB_TYPE": 1,     # MAVLink: ingest ADSB_VEHICLE with no ADS-B hardware
            "AVD_ENABLE": 1,    # required for AP_Avoidance to pull ADSB samples
            "AVD_UAV_XY": 150,
            "AVD_UAV_Z": 25,
            "AVD_WCLR_XY": 600,  # exaggerate the radius gap so a masking regression is unambiguous
            "AVD_GND_ALT": 3,
            "AVD_GND_SPD": 2,
        })

        self.context_collect('STATUSTEXT')
        self.reboot_sitl()
        self.wait_ready_to_arm()

        home = self.home_position_as_location()
        # parked "crewed aircraft" sits 30 m from home, at home's own altitude, stationary -
        # squarely inside AVD_GND_ALT/AVD_GND_SPD, and well within its own 600 m AVD_WCLR_XY
        # radius for the whole flight
        parked_loc = self.offset_location_ne(home, 30, 0)
        parked_icao = 0xF00090
        # the drone sits on the northbound leg, ~1 km ahead, directly on the path - same
        # geometry as PlaneDAADroneAvoidance
        drone_loc = self.offset_location_ne(home, 1000, 0)
        drone_icao = 0xF00080

        self.start_flying_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 50),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 2000, 0, 80),
            (mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, 0),
        ])
        self.wait_current_waypoint(2, timeout=120)
        self.wait_text("Plane DAA", check_context=True, timeout=60)

        tstart = self.get_sim_time()
        avoided = False
        sample_count = [0]
        while self.get_sim_time() - tstart < 120:
            here = self.get_location()
            sample_count[0] += 1
            # see PlaneDAAParkedAircraftIgnored's inject() for why this jitters
            self.mav.mav.adsb_vehicle_send(
                parked_icao,
                int(parked_loc.lat * 1e7) + (sample_count[0] % 2),
                int(parked_loc.lng * 1e7),
                mavutil.mavlink.ADSB_ALTITUDE_TYPE_PRESSURE_QNH,
                int(home.get_alt_m(AltFrame.ABSOLUTE) * 1000),
                0, 0, 0,       # heading, hor/vert velocity: stationary
                "PARKED01".encode("ascii"),
                mavutil.mavlink.ADSB_EMITTER_TYPE_SMALL,   # emitter 2 -> CREWED_AIRCRAFT
                1, 65535, 1200,
            )
            self.mav.mav.adsb_vehicle_send(
                drone_icao,
                int(drone_loc.lat * 1e7) + (sample_count[0] % 2),
                int(drone_loc.lng * 1e7),
                mavutil.mavlink.ADSB_ALTITUDE_TYPE_PRESSURE_QNH,
                int(here.get_alt_m(AltFrame.ABSOLUTE) * 1000 + 10000),   # 10 m up, inside the 25 m gate
                0, 0, 0,
                "SIMTL81".encode("ascii"),
                mavutil.mavlink.ADSB_EMITTER_TYPE_UAV,     # emitter 14 -> UNCREWED_AIRCRAFT
                1, 65535, 1200,
            )
            m = self.mav.recv_match(type='STATUSTEXT', blocking=True, timeout=1)
            # must specifically be avoiding the DRONE by its ICAO label - the parked aircraft
            # is also nearby and, unfixed, can itself get treated as a real threat (its own
            # "AVOIDING: PARKED01" would otherwise pass this check for the wrong reason)
            if m is not None and ("AVOIDING: Drone:%06X" % (drone_icao & 0xFFFFFF)) in m.text:
                avoided = True
                break
        if not avoided:
            raise NotAchievedException(
                "planedaa did not avoid the drone - masked by the parked aircraft?")

        self.wait_current_waypoint(3, timeout=400)
        self.disarm_vehicle(force=True)

    def daa_watch_no_reaction(self, duration, forbidden_texts, inject):
        '''Common body for the ParkedXIgnored tests below: call inject() and check for no
        STATUSTEXT containing any of forbidden_texts, repeatedly for duration (sim) seconds.
        Paced by wait_heartbeat(), not a real-time-blocking recv_match() - the default
        autotest SITL speedup (100x) means a real-time wait of even one second lets the sim
        clock run far past a modest duration budget, starving inject() of most of its
        intended calls. Relies on the caller's own context_collect('STATUSTEXT') rather than
        consuming messages itself, so it never races a caller also reading STATUSTEXT
        directly (e.g. to wait for an expected, non-forbidden announcement).'''
        tstart = self.get_sim_time()
        while self.get_sim_time() - tstart < duration:
            inject()
            self.wait_heartbeat()
            for text in forbidden_texts:
                if self.statustext_in_collections(text) is not None:
                    raise NotAchievedException(
                        "planedaa reacted to a parked contact: %s" % text)

    def PlaneDAAParkedAircraftIgnored(self):
        '''A crewed aircraft parked near home (within AVD_GND_ALT/AVD_GND_SPD) must never
        itself trigger avoidance. This is the original bug found live in the AreaXO demo:
        an unfixed vehicle read a stationary aircraft near the runway/pad as an airborne
        near-miss and got stuck alternating between landing and RTL/loiter, never completing
        a takeoff or landing. No second obstacle is injected here - this proves only the
        exclusion itself, independent of PlaneDAAParkedAircraftDoesNotMaskDrone's masking
        scenario, which needs a real drone in the picture too.'''
        self.install_planedaa_scripts()

        self.set_parameters({
            "SCR_ENABLE": 1,
            "SCR_VM_I_COUNT": 1000000,
            "ADSB_TYPE": 1,
            "AVD_ENABLE": 1,
            "AVD_GND_ALT": 3,
            "AVD_GND_SPD": 2,
        })

        self.context_collect('STATUSTEXT')
        self.reboot_sitl()
        self.wait_ready_to_arm()
        self.set_parameter("DAA_TRAP_ACT", 1)  # non-default, so the "TRAPPED" check below has teeth

        home = self.home_position_as_location()
        parked_loc = self.offset_location_ne(home, 30, 0)
        parked_icao = 0xF00091

        self.start_flying_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 50),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 500, 0, 80),
            (mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, 0),
        ])
        self.wait_current_waypoint(2, timeout=120)
        self.wait_text("Plane DAA", check_context=True, timeout=60)

        sample_count = [0]

        def inject():
            # A real GPS/EKF-sourced position always carries sample-to-sample jitter - an
            # exactly-repeating one looks like a frozen feed to AVD_LOC_STALE_S, which is
            # not what this test means to exercise. Alternating +0/+1 units of 1e-7 deg
            # (~1.1 cm, negligible for geometry) guarantees consecutive samples never match.
            sample_count[0] += 1
            self.mav.mav.adsb_vehicle_send(
                parked_icao,
                int(parked_loc.lat * 1e7) + (sample_count[0] % 2),
                int(parked_loc.lng * 1e7),
                mavutil.mavlink.ADSB_ALTITUDE_TYPE_PRESSURE_QNH,
                int(home.get_alt_m(AltFrame.ABSOLUTE) * 1000),
                0, 0, 0,       # heading, hor/vert velocity: stationary
                "PARKED02".encode("ascii"),
                mavutil.mavlink.ADSB_EMITTER_TYPE_SMALL,   # emitter 2 -> CREWED_AIRCRAFT
                1, 65535, 1200,
            )

        self.daa_watch_no_reaction(60, [
            "AVOIDING", "LOITERING", "LOITER AIRCRAFT", "TRAPPED",
            "Near Miss", "Loss of Well Clear",
        ], inject)

        self.wait_current_waypoint(3, timeout=400)
        self.disarm_vehicle(force=True)

    def PlaneDAAParkedDroneIgnored(self):
        '''As PlaneDAAParkedAircraftIgnored, but for a MAVLink drone (emitter type UAV)
        parked near home rather than a crewed aircraft - is_parked() must apply to both
        traffic types. This exercises AP_Avoidance::distance_to_obstacle (the general
        bendy-ruler path), not just the crewed-aircraft-only find_aircraft() path
        PlaneDAAParkedAircraftIgnored exercises.'''
        self.install_planedaa_scripts()

        self.set_parameters({
            "SCR_ENABLE": 1,
            "SCR_VM_I_COUNT": 1000000,
            "ADSB_TYPE": 1,
            "AVD_ENABLE": 1,
            "AVD_UAV_XY": 150,
            "AVD_UAV_Z": 25,
            "AVD_GND_SPD": 2,
        })

        self.assert_parameter_value_pct("AVD_GND_ALT", 10, 0)

        self.context_collect('STATUSTEXT')
        self.reboot_sitl()
        self.wait_ready_to_arm()
        self.set_parameter("DAA_TRAP_ACT", 1)  # non-default, so the "TRAPPED" check below has teeth

        home = self.home_position_as_location()
        parked_loc = self.offset_location_ne(home, 30, 0)
        parked_icao = 0xF00092

        # AVD_UAV_Z (25 m) is far tighter than a crewed aircraft's well-clear-Z (~76 m
        # default), so keep the whole mission inside 20 m - a climb through 50-80 m like
        # PlaneDAAParkedAircraftIgnored's would only be inside the drone's vertical gate for
        # a few seconds after liftoff, making a regression here pass or fail by luck rather
        # than by design.
        self.start_flying_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 20),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 500, 0, 20),
            (mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, 0),
        ])
        self.wait_current_waypoint(2, timeout=120)
        self.wait_text("Plane DAA", check_context=True, timeout=60)

        sample_count = [0]

        def inject():
            # see PlaneDAAParkedAircraftIgnored's inject() for why this jitters
            sample_count[0] += 1
            self.mav.mav.adsb_vehicle_send(
                parked_icao,
                int(parked_loc.lat * 1e7) + (sample_count[0] % 2),
                int(parked_loc.lng * 1e7),
                mavutil.mavlink.ADSB_ALTITUDE_TYPE_PRESSURE_QNH,
                # Parked contact with an 8 m altitude-reference error, inside the default 10 m gate.
                int((home.get_alt_m(AltFrame.ABSOLUTE) + 8) * 1000),
                0, 0, 0,       # heading, hor/vert velocity: stationary
                "PARKED03".encode("ascii"),
                mavutil.mavlink.ADSB_EMITTER_TYPE_UAV,     # emitter 14 -> UNCREWED_AIRCRAFT
                1, 65535, 1200,
            )

        self.daa_watch_no_reaction(60, [
            "AVOIDING", "LOITERING", "LOITER AIRCRAFT", "TRAPPED",
            "Near Miss", "Loss of Well Clear",
        ], inject)

        self.wait_current_waypoint(3, timeout=400)
        self.disarm_vehicle(force=True)

    def PlaneDAAParkedAircraftGPSNoiseIgnored(self):
        '''is_parked()'s exclusion must survive a single, isolated noisy "moving" sample
        from an otherwise genuinely-parked contact - confirmed live: T2Cruza
        (00000409.BIN, 2026-10-08) briefly avoided a parked Silverback (MAV_SYSID 30, no
        ADS-B) because its direct MAVLink GLOBAL_POSITION_INT reported a momentary
        nonzero ground velocity while its own GPS fix was still acquiring/settling - raw
        GPS noise, not real motion, with none of the transponder-side filtering a real
        ADS-B squawk often has. AVD_GND_DEB requires a fast reading to persist, not just
        one sample, before the parked exclusion is withdrawn.

        One contact, injected continuously; every 10th sample reports 5 m/s instead of
        0 - isolated single-sample spikes, never two in a row, so they never accumulate a
        continuous AVD_GND_DEB-long fast streak. Must never trigger any reaction, same
        assertion as PlaneDAAParkedAircraftIgnored.

        Placed 400 m out on the direct leg, not just 30 m - close to home the vehicle
        is already past the contact (behind it) by the time it is established on the
        leg, climbing out, so a spike there would never have a chance to matter
        regardless of AVD_GND_DEB - see PlaneDAAParkedAircraftGPSNoiseDebounceMatters,
        which proves a spike WOULD matter here if AVD_GND_DEB did not suppress it.'''
        self.install_planedaa_scripts()

        self.set_parameters({
            "SCR_ENABLE": 1,
            "SCR_VM_I_COUNT": 1000000,
            "ADSB_TYPE": 1,
            "AVD_ENABLE": 1,
            "AVD_GND_ALT": 3,
            "AVD_GND_SPD": 2,
            "AVD_GND_DEB": 2,
        })

        self.context_collect('STATUSTEXT')
        self.reboot_sitl()
        self.wait_ready_to_arm()
        self.set_parameter("DAA_TRAP_ACT", 1)  # non-default, so the "TRAPPED" check below has teeth

        home = self.home_position_as_location()
        parked_loc = self.offset_location_ne(home, 400, 0)
        parked_icao = 0xF00093

        self.start_flying_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 50),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 500, 0, 80),
            (mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, 0),
        ])
        self.wait_current_waypoint(2, timeout=120)
        self.wait_text("Plane DAA", check_context=True, timeout=60)

        sample_count = [0]

        def inject():
            sample_count[0] += 1
            noisy = (sample_count[0] % 10 == 0)
            # see PlaneDAAParkedAircraftIgnored's inject() for why this jitters
            self.mav.mav.adsb_vehicle_send(
                parked_icao,
                int(parked_loc.lat * 1e7) + (sample_count[0] % 2),
                int(parked_loc.lng * 1e7),
                mavutil.mavlink.ADSB_ALTITUDE_TYPE_PRESSURE_QNH,
                int(home.get_alt_m(AltFrame.ABSOLUTE) * 1000),
                0,
                500 if noisy else 0,   # 5 m/s horizontal "velocity" on the noisy sample only
                0,
                "PARKED04".encode("ascii"),
                mavutil.mavlink.ADSB_EMITTER_TYPE_SMALL,
                1, 65535, 1200,
            )

        self.daa_watch_no_reaction(60, [
            "AVOIDING", "LOITERING", "LOITER AIRCRAFT", "TRAPPED",
            "Near Miss", "Loss of Well Clear",
        ], inject)

        self.wait_current_waypoint(3, timeout=400)
        self.disarm_vehicle(force=True)

    def PlaneDAAParkedAircraftGPSNoiseDebounceMatters(self):
        '''Companion to PlaneDAAParkedAircraftGPSNoiseIgnored, proving AVD_GND_DEB is
        actually doing something in that same geometry rather than the spike simply
        never mattering - same contact, same position, same noisy-sample injection,
        AVD_GND_DEB=0 (the prior, single-sample behaviour) instead of 2. A reaction
        must occur: AVD_WCLR_XY (609.6 m default) comfortably covers a contact sitting
        400 m directly ahead, so the very first noisy sample should be read as a
        genuine moving aircraft and avoided - a crewed-aircraft emitter type takes the
        loiter-to-altitude path (ALERT/LOITERING), not the generic bendy-ruler
        "AVOIDING" text, so any of the same texts PlaneDAAParkedAircraftGPSNoiseIgnored
        treats as forbidden here count as the reaction this test wants to see.'''
        self.install_planedaa_scripts()

        self.set_parameters({
            "SCR_ENABLE": 1,
            "SCR_VM_I_COUNT": 1000000,
            "ADSB_TYPE": 1,
            "AVD_ENABLE": 1,
            "AVD_GND_ALT": 3,
            "AVD_GND_SPD": 2,
            "AVD_GND_DEB": 0,
        })

        self.context_collect('STATUSTEXT')
        self.reboot_sitl()
        self.wait_ready_to_arm()

        home = self.home_position_as_location()
        parked_loc = self.offset_location_ne(home, 400, 0)
        parked_icao = 0xF00094

        self.start_flying_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 50),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 500, 0, 80),
            (mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, 0),
        ])
        self.wait_current_waypoint(2, timeout=120)
        self.wait_text("Plane DAA", check_context=True, timeout=60)

        sample_count = [0]

        def inject():
            sample_count[0] += 1
            noisy = (sample_count[0] % 10 == 0)
            # see PlaneDAAParkedAircraftIgnored's inject() for why this jitters
            self.mav.mav.adsb_vehicle_send(
                parked_icao,
                int(parked_loc.lat * 1e7) + (sample_count[0] % 2),
                int(parked_loc.lng * 1e7),
                mavutil.mavlink.ADSB_ALTITUDE_TYPE_PRESSURE_QNH,
                int(home.get_alt_m(AltFrame.ABSOLUTE) * 1000),
                0,
                500 if noisy else 0,   # 5 m/s horizontal "velocity" on the noisy sample only
                0,
                "PARKED05".encode("ascii"),
                mavutil.mavlink.ADSB_EMITTER_TYPE_SMALL,
                1, 65535, 1200,
            )

        reaction_texts = [
            "AVOIDING", "LOITERING", "LOITER AIRCRAFT", "TRAPPED",
            "Near Miss", "Loss of Well Clear",
        ]
        reacted = False
        tstart = self.get_sim_time()
        while self.get_sim_time() - tstart < 60 and not reacted:
            inject()
            self.wait_heartbeat()
            reacted = any(self.statustext_in_collections(text) is not None
                          for text in reaction_texts)
        if not reacted:
            raise NotAchievedException(
                "AVD_GND_DEB=0 never produced a reaction to the noisy parked contact - "
                "this geometry cannot tell whether AVD_GND_DEB does anything")

        self.disarm_vehicle(force=True)

    def PlaneDAAStaleLocationExcluded(self):
        '''A direct-MAVLink (GLOBAL_POSITION_INT) contact whose reported lat/lng/alt stop
        changing, even while messages keep arriving, must be excluded from avoidance
        entirely after AVD_LOC_STALE_S - not just from the parked exclusion. A frozen
        feed can carry a wrong altitude or velocity with nothing downstream able to
        tell: this reproduces the live incident (T2Cruza/Silverback, 00000409.BIN /
        00000125.BIN, 2026-10) where `GCS_MAVLink::send_global_position_int()` kept
        resending a stale AHRS location after a transient EKF/GPS hiccup on the sender,
        with no staleness flag in the message.

        AVD_LOC_STALE_S applies ONLY to MAV_COLLISION_SRC_MAVLINK_GPS_GLOBAL_INT - never
        to an ADS-B contact (its timestamp is back-dated by tslc at arrival, which this
        check cannot tell apart from a genuinely frozen feed) and never to a
        POINT_OBSTACLE (deliberately stationary by design, must never be excluded).
        PlaneDAADroneAvoidance is this test's positive control for the direct-MAVLink
        geometry otherwise working; PlaneDAAStaleAdsbNotExcluded below is its negative
        control for the source restriction itself.'''
        self.install_planedaa_scripts()

        self.set_parameters({
            "SCR_ENABLE": 1,
            "SCR_VM_I_COUNT": 1000000,
            "AVD_ENABLE": 1,
            "AVD_UAV_XY": 150,
            "AVD_UAV_Z": 25,
            "AVD_LOC_STALE_S": 2,
        })

        self.context_collect('STATUSTEXT')
        self.reboot_sitl()
        self.wait_ready_to_arm()

        home = self.home_position_as_location()
        drone_loc = self.offset_location_ne(home, 1000, 0)
        drone_sysid = 30  # matches the real Silverback incident's MAV_SYSID

        self.start_flying_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 50),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 2000, 0, 80),
            (mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, 0),
        ])
        self.wait_current_waypoint(2, timeout=120)
        self.wait_text("Plane DAA", check_context=True, timeout=60)

        old_srcSystem = self.mav.mav.srcSystem

        def inject():
            # deliberately NOT jittered, and a fixed altitude rather than tracking the
            # vehicle's own - the point here is a feed that never changes at all. Fixed
            # 90 m above home: close to the 80 m cruise leg (well inside the 25 m gate
            # for most of it), not just the brief climb-out.
            self.mav.mav.srcSystem = drone_sysid
            try:
                self.mav.mav.global_position_int_send(
                    0,
                    int(drone_loc.lat * 1e7),
                    int(drone_loc.lng * 1e7),
                    int(home.get_alt_m(AltFrame.ABSOLUTE) * 1000 + 90000),
                    90000,
                    0, 0, 0,
                    65535,
                )
            finally:
                self.mav.mav.srcSystem = old_srcSystem

        # add_obstacle() trusts a contact's first-ever sample outright -
        # position_update_ms only starts counting from that sample's own arrival
        # time (see its comment in AP_Avoidance.cpp) - so checking for "no
        # reaction" from the very first inject() races AVD_LOC_STALE_S: whether the
        # vehicle has already closed enough to be flagged inside that first window
        # is incidental, not something this test is about. Age the contact well
        # past AVD_LOC_STALE_S here, tolerating any reaction, before the watched
        # window (where a reaction is the test failing) begins.
        stale_s = self.get_parameter("AVD_LOC_STALE_S")
        warmup_tstart = self.get_sim_time()
        while self.get_sim_time() - warmup_tstart < 2 * stale_s:
            inject()
            self.wait_heartbeat()
        # Any ALERT/AVOIDING from the warm-up above is legitimate (the contact was
        # not yet stale) and still sits in the STATUSTEXT collection - clear it so
        # daa_watch_no_reaction()'s very first check isn't failed by a message the
        # watched window itself never produced.
        self.context_clear_collection('STATUSTEXT')

        self.daa_watch_no_reaction(120, [
            "AVOIDING", "LOITERING", "LOITER AIRCRAFT", "TRAPPED",
            "Near Miss", "Loss of Well Clear",
        ], inject)

        self.wait_current_waypoint(3, timeout=400)
        self.disarm_vehicle(force=True)

    def PlaneDAAStaleAdsbNotExcluded(self):
        '''Negative control for PlaneDAAStaleLocationExcluded's source restriction:
        an ADS-B contact (not direct-MAVLink) whose position never changes must still
        be avoided normally - AVD_LOC_STALE_S must not apply to it. ADS-B's own
        timestamp (tslc) is back-dated at arrival, which the staleness check cannot
        tell apart from a genuinely frozen feed, and excluding it would also wrongly
        catch POINT_OBSTACLE, which is deliberately stationary by design. Same
        geometry as PlaneDAAStaleLocationExcluded, but the reaction MUST occur here
        (same assertion style as PlaneDAADroneAvoidance).'''
        self.install_planedaa_scripts()

        self.set_parameters({
            "SCR_ENABLE": 1,
            "SCR_VM_I_COUNT": 1000000,
            "ADSB_TYPE": 1,
            "AVD_ENABLE": 1,
            "AVD_UAV_XY": 150,
            "AVD_UAV_Z": 25,
            "AVD_LOC_STALE_S": 2,
        })

        self.context_collect('STATUSTEXT')
        self.reboot_sitl()
        self.wait_ready_to_arm()

        home = self.home_position_as_location()
        drone_loc = self.offset_location_ne(home, 1000, 0)
        icao = 0xF00082

        self.start_flying_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 50),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 2000, 0, 80),
            (mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, 0),
        ])
        self.wait_current_waypoint(2, timeout=120)
        self.wait_text("Plane DAA", check_context=True, timeout=60)

        tstart = self.get_sim_time()
        avoided = False
        while self.get_sim_time() - tstart < 120:
            # deliberately NOT jittered, unlike PlaneDAADroneAvoidance - the point
            # here is an unchanging ADS-B feed, with tslc=2 so a sample is already
            # back-dated past AVD_LOC_STALE_S by the time it arrives.
            self.mav.mav.adsb_vehicle_send(
                icao,
                int(drone_loc.lat * 1e7),
                int(drone_loc.lng * 1e7),
                mavutil.mavlink.ADSB_ALTITUDE_TYPE_PRESSURE_QNH,
                int(home.get_alt_m(AltFrame.ABSOLUTE) * 1000 + 90000),
                0, 0, 0,
                "STALEUAV".encode("ascii"),
                mavutil.mavlink.ADSB_EMITTER_TYPE_UAV,
                2, 65535, 1200,
            )
            m = self.mav.recv_match(type='STATUSTEXT', blocking=True, timeout=1)
            if m is not None and "AVOIDING" in m.text:
                avoided = True
                break
        if not avoided:
            raise NotAchievedException("planedaa did not avoid the unchanging ADS-B drone")

        self.wait_current_waypoint(3, timeout=400)
        self.disarm_vehicle(force=True)

    def PlaneDAAStandoffNotDoubleCounted(self):
        '''The traffic standoff must be AVD_UAV_XY + DAA_MARGIN_UAV, as documented, not
        twice the radius plus the margin.

        AP_Avoidance::distance_to_obstacle() already subtracts the protected radius for the
        emitter type, so the distance handed to Lua is clearance to the edge of the
        protected volume.  find_closest_obstacle() then compared that against
        AVD_UAV_XY + DAA_MARGIN_UAV, adding the radius back, so the real trigger was
        2 x AVD_UAV_XY + DAA_MARGIN_UAV - and it disagreed with find_aircraft(), which
        passes the full standoff against a raw centre distance.

        The drone is parked ahead on the leg with a lateral offset, so the plane closes on
        it and the offset IS the closest approach.  Two things this geometry gets right
        that others do not: the range at which avoidance starts varies by hundreds of
        metres run to run (same order as the effect), and a stationary drone held abeam is
        receding, so assess_obstacle_motion()'s CPA gate correctly drops it in every build.
        Closing on a laterally offset target avoids both.

        With AVD_UAV_XY 300 and DAA_MARGIN_UAV 100 the documented standoff is 400 m and the
        double-counted one is 700 m: a 550 m miss distance must be accepted, and a 250 m one
        must still be avoided - the second case keeps the test honest about drone avoidance
        working at all.'''
        self.install_planedaa_scripts()

        uav_xy_m = 300
        margin_uav_m = 100
        correct_standoff_m = uav_xy_m + margin_uav_m          # 400, documented
        double_counted_m = 2 * uav_xy_m + margin_uav_m        # 700, the bug
        drone_north_m = 3000
        icao = 0xF00099

        self.set_parameters({
            "SCR_ENABLE": 1,
            "SCR_VM_I_COUNT": 1000000,
            "ADSB_TYPE": 1,      # MAVLink: ingest ADSB_VEHICLE with no ADS-B hardware
            "AVD_ENABLE": 1,
            "AVD_UAV_XY": uav_xy_m,
            "AVD_UAV_Z": 25,
        })

        # (lateral miss distance, must it be avoided?)
        scenarios = [
            (550, False),   # outside 400, inside the double-counted 700
            (250, True),    # inside both
        ]

        for (offset_m, want_avoid) in scenarios:
            self.start_subtest("drone passing %u m abeam (avoid=%s)" % (offset_m, want_avoid))
            self.context_push()
            self.context_collect('STATUSTEXT')
            self.reboot_sitl()
            self.wait_ready_to_arm()
            self.set_parameter("DAA_MARGIN_UAV", margin_uav_m)

            home = self.home_position_as_location()
            drone_loc = self.offset_location_ne(home, drone_north_m, offset_m)

            self.start_flying_simple_relhome_mission([
                (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 50),
                (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 5000, 0, 80),
                (mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, 0),
            ])
            self.wait_current_waypoint(2, timeout=120)
            self.wait_text("Plane DAA", check_context=True, timeout=60)

            def avoiding_count():
                return len([st for st in self.context_collection('STATUSTEXT')
                            if "AVOIDING" in st.text])

            # fly the leg past the drone, re-sending it because contacts prune after 5 s
            tstart = self.get_sim_time()
            sample_count = [0]
            while self.get_sim_time() - tstart < 200:
                here = self.get_location()
                sample_count[0] += 1
                # see PlaneDAAParkedAircraftIgnored's inject() for why this jitters
                self.mav.mav.adsb_vehicle_send(
                    icao,
                    int(drone_loc.lat * 1e7) + (sample_count[0] % 2),
                    int(drone_loc.lng * 1e7),
                    mavutil.mavlink.ADSB_ALTITUDE_TYPE_PRESSURE_QNH,
                    int(here.get_alt_m(AltFrame.ABSOLUTE) * 1000 + 10000),  # inside AVD_UAV_Z
                    0, 0, 0,
                    "SIMTL99".encode("ascii"),
                    mavutil.mavlink.ADSB_EMITTER_TYPE_UAV,
                    1, 65535, 1200,
                )
                self.wait_heartbeat()
                if want_avoid and avoiding_count() > 0:
                    break
                # stop once we are well past the drone's latitude
                if self.get_distance(home, self.get_location()) > drone_north_m + 400:
                    break

            avoided = avoiding_count() > 0
            self.progress("offset %u m -> avoided=%s (wanted %s)"
                          % (offset_m, avoided, want_avoid))
            if want_avoid and not avoided:
                raise NotAchievedException(
                    "did not avoid a drone passing %u m abeam, inside the documented "
                    "standoff of %u m" % (offset_m, correct_standoff_m))
            if avoided and not want_avoid:
                raise NotAchievedException(
                    "avoided a drone passing %u m abeam, outside the documented standoff "
                    "of %u m (AVD_UAV_XY + DAA_MARGIN_UAV): the radius is being counted "
                    "twice, which reacts out to %u m"
                    % (offset_m, correct_standoff_m, double_counted_m))
            self.disarm_vehicle(force=True)
            self.context_pop()

    def PlaneDAADroneCrossing(self):
        '''planedaa must avoid a *moving* ADS-B drone and reach its waypoint, then
        land cleanly.  A drone slow-overtake-crosses the northbound corridor (it
        tracks north a little slower than the plane and drifts west) with matched
        altitude, so it stays a horizontal threat for tens of seconds.  Unlike
        PlaneDAADroneAvoidance the intruder reports a non-zero velocity, so this is
        the test that drives the moving-obstacle code path -- assess_obstacle_motion()
        (closing/CPA/pass-behind) and refine_avoidance_bearing() (side commitment +
        heading slew limit).  It also applies a loose bound on flown-course reversals;
        see the note at that check -- SITL fixed-wing does not visibly wiggle even
        with the smoothing off, so that bound is a gross-oscillation guard, not a
        proof of the smoothing.'''
        self.install_planedaa_scripts()

        self.set_parameters({
            "SCR_ENABLE": 1,
            "SCR_VM_I_COUNT": 1000000,
            "ADSB_TYPE": 1,     # MAVLink: ingest ADSB_VEHICLE with no ADS-B hardware
            "AVD_ENABLE": 1,    # required for AP_Avoidance to pull ADSB samples
            "AVD_UAV_XY": 150,  # horizontal UAV standoff
            "AVD_UAV_Z": 25,    # vertical gate; the intruder (+10 m) sits inside it
        })

        self.context_collect('STATUSTEXT')
        self.reboot_sitl()
        self.wait_ready_to_arm()

        home = self.home_position_as_location()
        icao = 0xF00099

        # a slow-overtake crossing: the drone tracks north a little slower than
        # the plane, so the plane closes only a few m/s and the conflict lasts
        # tens of seconds, while the drone drifts steadily west across the track.
        # A long, side-ambiguous conflict is what makes a per-cycle bendy ruler
        # flip-flop left/right; the smoothing must instead hold a committed arc.
        drone_north0 = 500.0
        drone_east0 = 70.0
        drone_vn = 15.0             # m/s north (plane cruises faster and overtakes)
        drone_vw = 4.0             # m/s west (lateral drift across the track)
        drone_speed = math.sqrt(drone_vn ** 2 + drone_vw ** 2)
        drone_hdg_deg = math.degrees(math.atan2(-drone_vw, drone_vn)) % 360

        self.start_flying_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 50),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 2000, 0, 80),
            (mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, 0),
        ])
        self.wait_current_waypoint(2, timeout=120)
        self.wait_text("Plane DAA", check_context=True, timeout=60)

        tstart = self.get_sim_time()
        avoided = False
        avoid_start = None
        last_cog_t = 0.0
        cogs = []               # (t, ground_course_deg) sampled while avoiding

        while self.get_sim_time() - tstart < 180:
            now = self.get_sim_time()
            elapsed = now - tstart

            # advance the drone (north + west) and re-inject (obstacles prune after 5 s)
            drone_north = drone_north0 + drone_vn * elapsed
            drone_east = drone_east0 - drone_vw * elapsed
            drone_loc = self.offset_location_ne(home, int(round(drone_north)), int(round(drone_east)))
            here = self.get_location()
            self.mav.mav.adsb_vehicle_send(
                icao,
                int(drone_loc.lat * 1e7),
                int(drone_loc.lng * 1e7),
                mavutil.mavlink.ADSB_ALTITUDE_TYPE_PRESSURE_QNH,
                int(here.get_alt_m(AltFrame.ABSOLUTE) * 1000 + 10000),   # 10 m up, inside the 25 m gate
                int(round(drone_hdg_deg * 100)),  # heading cdeg
                int(round(drone_speed * 100)),    # horizontal velocity cm/s
                0,                              # vertical velocity cm/s
                "SIMXNG".encode("ascii"),
                mavutil.mavlink.ADSB_EMITTER_TYPE_UAV,
                1,      # tslc
                65535,  # flags (position/velocity/heading all valid)
                1200,   # squawk
            )

            # latch the first avoidance from the STATUSTEXT collection (robust
            # against races with the context collector / wait_text)
            if not avoided and self.statustext_in_collections("AVOIDING") is not None:
                avoided = True
                avoid_start = now

            # once avoiding, sample the flown ground course at ~2 Hz
            if avoided and now - last_cog_t >= 0.5:
                gpi = self.mav.recv_match(type='GLOBAL_POSITION_INT',
                                          blocking=True, timeout=1)
                if gpi is not None and (gpi.vx != 0 or gpi.vy != 0):
                    cog = math.degrees(math.atan2(gpi.vy, gpi.vx))
                    cogs.append((now, cog))
                    last_cog_t = now
                # stop collecting once the drone is well past and the plane has
                # cleared the crossing (measured a decent avoidance window)
                if avoid_start is not None and now - avoid_start > 60:
                    break

            self.delay_sim_time(0.25, reason="pace drone injection")

        if not avoided:
            raise NotAchievedException("planedaa did not avoid the crossing drone")
        if len(cogs) < 10:
            raise NotAchievedException(
                "too few ground-course samples (%u) to judge smoothness" % len(cogs))

        # Count direction reversals in the flown ground course.  NOTE: in SITL
        # fixed-wing the flown path stays smooth even with the smoothing disabled
        # (airframe dynamics + L1 wash out the per-cycle bendy-ruler oscillation),
        # so this is a gross-oscillation sanity bound, not a proof of the smoothing
        # -- it catches a future change that makes the aircraft visibly hunt, while
        # the real value of this test is exercising the moving-obstacle code path
        # (assess_obstacle_motion / refine_avoidance_bearing) that the stationary
        # PlaneDAADroneAvoidance never reaches.  A deadband rejects attitude noise.
        # The type-aware CPA standoff (get_standoff) re-decides the crossing conflict
        # from current geometry every cycle with NO hold -- by design, for maximum
        # responsiveness to an unpredictable/manoeuvring drone -- so a marginal slow
        # overtake legitimately reverses more (slew-limited, so bounded/safe).  The
        # bound is therefore loose; it only fires on genuinely wild oscillation.
        deadband_deg = 6.0
        reversals = 0
        prev_sign = 0
        for i in range(1, len(cogs)):
            d = cogs[i][1] - cogs[i - 1][1]
            while d > 180:
                d -= 360
            while d < -180:
                d += 360
            if abs(d) < deadband_deg:
                continue
            sign = 1 if d > 0 else -1
            if prev_sign != 0 and sign != prev_sign:
                reversals += 1
            prev_sign = sign

        self.progress("Crossing-drone avoidance: %u course samples, %u reversals"
                      % (len(cogs), reversals))

        max_reversals = 35
        if reversals > max_reversals:
            raise NotAchievedException(
                "ground course hunted badly: %u reversals > %u"
                % (reversals, max_reversals))

        # the plane must still reach the waypoint (not be trapped by the drone) ...
        self.wait_current_waypoint(3, timeout=400)
        # ... and the test must leave the vehicle landed and disarmed on the ground
        self.fly_home_land_and_disarm()
        self.disarm_vehicle(force=True)

    def PlaneDAAAircraftLoiterNoFlip(self):
        '''planedaa must hold GUIDED steadily while a crewed aircraft contact stays
        inside the well-clear volume - it must NOT oscillate AUTO<->GUIDED (the
        log_102 loiter-latch limit cycle, caused by the stop distance being the
        bare DAA_MARGIN_CA instead of the full detection distance).  Also exercises
        the DAA_MARGIN_CA_Z vertical margin: a contact above the bare AVD_WCLR_Z but
        within AVD_WCLR_Z + DAA_MARGIN_CA_Z engages, while one above the full
        vertical gate does not.  A steady crewed aircraft (emitter LIGHT, so it takes the
        loiter-to-altitude path, not the drone bendy-ruler) is injected at ~120 m -
        beyond the 50 m DAA_MARGIN_CA (so the old code would flip) but well inside the
        250 m detection distance.  The ADSB_VEHICLE is re-sent continuously because
        AP_Avoidance prunes obstacles after 5 s.'''
        self.install_planedaa_scripts()

        # core AVD_ params exist without the script; pin the well-clear volume so the
        # geometry is deterministic: horizontal detect = AVD_WCLR_XY + DAA_MARGIN_CA
        # (200 + 50 = 250 m), vertical gate = AVD_WCLR_Z + DAA_MARGIN_CA_Z (50 + 30 = 80 m)
        self.set_parameters({
            "SCR_ENABLE": 1,
            "SCR_VM_I_COUNT": 1000000,
            "ADSB_TYPE": 1,     # MAVLink: ingest ADSB_VEHICLE with no ADS-B hardware
            "AVD_ENABLE": 1,    # required for AP_Avoidance to pull ADSB samples
            "AVD_WCLR_XY": 200,
            "AVD_WCLR_Z": 50,
        })

        self.context_collect('STATUSTEXT')
        self.reboot_sitl()
        self.wait_ready_to_arm()

        # DAA_ scripting params only exist once planedaa.lua has added its table
        # (done at script load, before the STARTUP_DELAY), so set them post-reboot
        self.set_parameters({
            "DAA_MARGIN_CA": 50,
            "DAA_MARGIN_CA_Z": 30,
            "DAA_AVD_ALT": 50,
        })

        icao = 0xA5A5A5

        def inject_aircraft(dalt_m):
            # place the contact 120 m east of wherever the vehicle is now, so as it
            # loiters the horizontal separation stays ~120 m (inside 250 m, beyond 50 m)
            here = self.get_location()
            contact = self.offset_location_ne(here, 0, 120)
            self.mav.mav.adsb_vehicle_send(
                icao,
                int(contact.lat * 1e7),
                int(contact.lng * 1e7),
                mavutil.mavlink.ADSB_ALTITUDE_TYPE_PRESSURE_QNH,
                int(here.get_alt_m(AltFrame.ABSOLUTE) * 1000 + dalt_m * 1000),
                0,      # heading cdeg
                0,      # horizontal velocity cm/s (stationary)
                0,      # vertical velocity cm/s
                "GAJET01".encode("ascii"),
                mavutil.mavlink.ADSB_EMITTER_TYPE_LIGHT,   # is_adsb_aircraft -> loiter path
                1,      # time since last communication
                65535,  # flags
                1200,   # squawk
            )

        self.start_flying_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 60),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 3000, 0, 80),
            (mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, 0),
        ])
        self.wait_current_waypoint(2, timeout=120)
        self.wait_text("Plane DAA", check_context=True, timeout=60)

        # --- engage: contact at +60 m, above the bare AVD_WCLR_Z (50) but inside
        #     the AVD_WCLR_Z + DAA_MARGIN_CA_Z gate (80). Engaging proves the
        #     vertical margin is applied (a bare-WCLR_Z gate would reject +60 m).
        tstart = self.get_sim_time()
        while self.get_sim_time() - tstart < 60:
            inject_aircraft(60)
            if self.mav.flightmode == "GUIDED":
                break
            self.wait_heartbeat()
        if self.mav.flightmode != "GUIDED":
            raise NotAchievedException(
                "did not engage loiter (GUIDED) for a crewed aircraft inside the vertical margin band")

        # --- no-flip: hold the contact steady for 25 s; the mode must stay GUIDED
        #     the whole time. Pre-fix, the latch oscillated ~2 Hz, so any sample in
        #     AUTO here is the regression.
        tstart = self.get_sim_time()
        non_guided = 0
        samples = 0
        while self.get_sim_time() - tstart < 25:
            inject_aircraft(60)
            self.wait_heartbeat()
            samples += 1
            if self.mav.flightmode != "GUIDED":
                non_guided += 1
        if non_guided > 0:
            raise NotAchievedException(
                "aircraft loiter left GUIDED in %u/%u samples while the contact was steady "
                "(AUTO<->GUIDED latch limit cycle)" % (non_guided, samples))

        # --- release: stop injecting; the contact prunes (5 s) and the 10 s dwell
        #     expires, so the vehicle must cleanly return to AUTO.
        self.wait_mode("AUTO", timeout=30)

        # --- vertical gate upper bound: a contact above AVD_WCLR_Z + DAA_MARGIN_CA_Z
        #     (110 m > 80 m) must NOT engage the loiter, so the margin stays bounded.
        tstart = self.get_sim_time()
        while self.get_sim_time() - tstart < 12:
            inject_aircraft(110)
            self.wait_heartbeat()
            if self.mav.flightmode == "GUIDED":
                raise NotAchievedException(
                    "engaged loiter for a contact above the vertical gate (DAA_MARGIN_CA_Z not bounded)")
        self.disarm_vehicle(force=True)

    def PlaneDAAAvdAltZeroNoLoiter(self):
        '''DAA_AVD_ALT = 0 must disable the crewed-aircraft loiter, as its documentation
        says ("Ignored if zero").

        It did not.  loiteralt.start() was called unconditionally, so at zero the vehicle
        still changed to GUIDED and commanded a target altitude of 0, which
        set_vehicle_target_location() then refused - leaving a mode change, a
        "set_vehicle FAILED" message and no way for an operator to turn the loiter off at
        all.  (loiteralt.start() no longer changes mode itself, so a refusal today leaves
        the mode alone; the missing-parameter-check this test guards is unaffected.)

        A steady crewed aircraft is held inside the well-clear volume, which is exactly the
        condition that triggers the loiter.  With the parameter at zero the vehicle must
        stay in AUTO and must never announce the loiter; ordinary bendy-ruler avoidance
        still applies, which is what falling through to monitoring gives us.'''
        self.install_planedaa_scripts()

        self.set_parameters({
            "SCR_ENABLE": 1,
            "SCR_VM_I_COUNT": 1000000,
            "ADSB_TYPE": 1,     # MAVLink: ingest ADSB_VEHICLE with no ADS-B hardware
            "AVD_ENABLE": 1,
            "AVD_WCLR_XY": 200,
            "AVD_WCLR_Z": 50,
        })

        self.context_collect('STATUSTEXT')
        self.reboot_sitl()
        self.wait_ready_to_arm()

        self.set_parameters({
            "DAA_MARGIN_CA": 50,
            "DAA_MARGIN_CA_Z": 30,
            "DAA_AVD_ALT": 0,      # the parameter under test: no loiter-to-altitude
        })

        icao = 0xA5A5A8

        def inject_aircraft():
            # 120 m abeam and 10 m up: comfortably inside AVD_WCLR_XY + DAA_MARGIN_CA (250 m)
            # and AVD_WCLR_Z + DAA_MARGIN_CA_Z (80 m), i.e. a certain loiter trigger
            here = self.get_location()
            contact = self.offset_location_ne(here, 0, 120)
            self.mav.mav.adsb_vehicle_send(
                icao,
                int(contact.lat * 1e7),
                int(contact.lng * 1e7),
                mavutil.mavlink.ADSB_ALTITUDE_TYPE_PRESSURE_QNH,
                int(here.get_alt_m(AltFrame.ABSOLUTE) * 1000 + 10 * 1000),
                0, 0, 0,
                "GAJET04".encode("ascii"),
                mavutil.mavlink.ADSB_EMITTER_TYPE_LIGHT,   # crewed -> loiter path
                1, 65535, 1200,
            )

        self.start_flying_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 60),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 3000, 0, 80),
            (mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, 0),
        ])
        self.wait_current_waypoint(2, timeout=120)
        self.wait_text("Plane DAA", check_context=True, timeout=60)

        # hold the contact inside the well-clear volume; the loiter must never engage
        tstart = self.get_sim_time()
        while self.get_sim_time() - tstart < 60:
            inject_aircraft()
            self.wait_heartbeat()
            if self.mav.flightmode == "GUIDED":
                raise NotAchievedException(
                    "entered GUIDED with DAA_AVD_ALT = 0: the loiter-to-altitude is not "
                    "disabled, and its documentation says it is ignored at zero")

        if self.statustext_in_collections("LOITER AIRCRAFT") is not None:
            raise NotAchievedException(
                "announced the aircraft loiter with DAA_AVD_ALT = 0")
        if self.statustext_in_collections("set_vehicle FAILED") is not None:
            raise NotAchievedException(
                "loiter was attempted and failed to command altitude 0 with DAA_AVD_ALT = 0")

        # the contact was genuinely inside the volume, so the aircraft must have been seen -
        # otherwise this test would pass simply by nothing being detected
        if self.statustext_in_collections("ALERT") is None:
            raise NotAchievedException(
                "no aircraft ALERT: the contact was never detected, so the test proves nothing")
        self.disarm_vehicle(force=True)

    def PlaneDAALoiterFailNoState(self):
        '''When the aircraft loiter cannot start, planedaa must not claim to be loitering.

        loiteralt.start() gives up for several reasons - already active, no current_loc,
        neither side clearing a nearby fence (see PlaneDAALoiterFencePicksClearSide for the
        case where only ONE side is blocked - that one must succeed, not refuse), and
        set_vehicle_target_location() itself being refused - and used to return nil on all
        of them, indistinguishable from success.  Callers set current_state =
        STATE.loitering regardless, so the state machine believed it was loitering while
        loiteralt.active was false and do_loitering() ran against a loiter that never began.

        The refusal is provoked the way it happens in the field.  The loiter point is placed
        WP_LOITER_RAD abeam, and both sides are blocked - a corridor too narrow for either
        the left or right loiter circle to clear it - so there is genuinely nowhere safe to
        loiter, not just a bad first guess. Before self.start()'s own fence-clearance check
        existed, Plane's DO_REPOSITION itself ("reject destination if outside the fence",
        GCS_MAVLink_Plane.cpp) was what refused; now self.start() catches it first, but
        either refusal exercises the same invariant, so this waits for either message.

        The corridor is sized so DAA's own fence avoidance stays out of the way: each wall
        is at least 100 m from track while DAA_MARGIN_FENCE is 20 m, so no fence is ever
        avoided. That matters because current_state == STATE.avoiding would skip the loiter
        branch entirely and the test would prove nothing.'''
        self.install_planedaa_scripts()

        self.set_parameters({
            "SCR_ENABLE": 1,
            "SCR_VM_I_COUNT": 1000000,
            "ADSB_TYPE": 1,      # MAVLink: ingest ADSB_VEHICLE with no ADS-B hardware
            "AVD_ENABLE": 1,
            "AVD_WCLR_XY": 200,
            "AVD_WCLR_Z": 50,
            "FENCE_ENABLE": 0,   # enabled in flight so arming is unimpeded
            "FENCE_ACTION": 0,   # report only
            "FENCE_TYPE": 4,     # polygon fences
            "WP_LOITER_RAD": 400,   # loiter point lands 400 m abeam of track
        })

        home = self.home_position_as_location()
        # a corridor the aircraft flies up the middle of, EAST edge 100 m away and WEST edge
        # 150 m away (comfortably past the 120 m west aircraft-contact offset below, so the
        # contact itself is never outside the fence): far enough on both sides that DAA's own
        # fence avoidance never triggers (DAA_MARGIN_FENCE 20 below), close enough on both
        # that the 400 m loiter point falls outside the fence whichever side is tried. North
        # edge well beyond the leg + lookahead.
        self.upload_fences_from_locations([(
            mavutil.mavlink.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION, [
                self.offset_location_ne(home, -500, -150),
                self.offset_location_ne(home, -500, 100),
                self.offset_location_ne(home, 8000, 100),
                self.offset_location_ne(home, 8000, -150),
            ],
        )])

        self.context_collect('STATUSTEXT')
        self.reboot_sitl()
        self.wait_ready_to_arm()

        self.set_parameters({
            "DAA_MARGIN_CA": 50,
            "DAA_MARGIN_CA_Z": 30,
            "DAA_AVD_ALT": 50,      # non-zero: the loiter is genuinely wanted
            "DAA_AVD_ALT_TP": 1,    # above home - keep the terrain frame out of this
            "DAA_MARGIN_FENCE": 20, # so the 100 m wall is never avoided
        })

        icao = 0xA5A5A9

        def inject_aircraft():
            # 120 m WEST, i.e. inside the corridor, so the contact itself is not outside
            here = self.get_location()
            contact = self.offset_location_ne(here, 0, -120)
            self.mav.mav.adsb_vehicle_send(
                icao,
                int(contact.lat * 1e7),
                int(contact.lng * 1e7),
                mavutil.mavlink.ADSB_ALTITUDE_TYPE_PRESSURE_QNH,
                int(here.get_alt_m(AltFrame.ABSOLUTE) * 1000 + 10 * 1000),
                0, 0, 0,
                "GAJET05".encode("ascii"),
                mavutil.mavlink.ADSB_EMITTER_TYPE_LIGHT,   # crewed -> loiter path
                1, 65535, 1200,
            )

        self.start_flying_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 60),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 3000, 0, 80),
            (mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, 0),
        ])
        self.wait_current_waypoint(2, timeout=120)
        self.do_fence_enable()
        self.wait_text("Plane DAA", check_context=True, timeout=60)

        # Stop as soon as a refusal is seen, not after a fixed 60s. Both walls are close
        # enough that the turn-around at WP2 (which swaps which side is "abeam right")
        # cannot open up a legitimately-clear side the way the single-wall version of this
        # corridor could.
        tstart = self.get_sim_time()
        refused = False
        while self.get_sim_time() - tstart < 60 and not refused:
            inject_aircraft()
            self.wait_heartbeat()
            # self.start()'s own fence-clearance check (see PlaneDAALoiterFencePicksClearSide)
            # now catches this before Plane's DO_REPOSITION sanitize is even reached - but
            # either refusal exercises the same no-state-corruption invariant this test exists
            # to prove, so accept whichever one actually fires.
            refused = (self.statustext_in_collections("set_vehicle FAILED") is not None
                       or self.statustext_in_collections("no fence-clear side") is not None)

        announced = self.statustext_in_collections("LOITER AIRCRAFT") is not None
        avoided = self.statustext_in_collections("AVOIDING") is not None
        self.progress("loiter refused=%s, announced=%s, (fence avoidance seen=%s)"
                      % (refused, announced, avoided))

        if not refused:
            raise NotAchievedException(
                "the loiter was never refused, so this test cannot tell the two behaviours "
                "apart - the out-of-fence loiter point did not reproduce")
        if announced:
            raise NotAchievedException(
                "announced LOITER AIRCRAFT although the loiter was refused: the state "
                "machine is claiming to loiter when loiteralt.start() failed")
        self.disarm_vehicle(force=True)

    def PlaneDAALoiterFencePicksClearSide(self):
        '''When only ONE side of the aircraft loiter is fence-blocked, it must pick the
        other side rather than refuse - this is PlaneDAALoiterFailNoState's original
        geometry (a single close wall, abeam the default right-hand loiter), kept as its
        own test because the fix that made it pass changed what that test could prove.

        self.start() places the loiter centre WP_LOITER_RAD abeam, tries the requested side
        first, and - new behaviour - checks the real fence clearance of the whole orbit
        (radius_m + DAA_MARGIN_FENCE), not just Plane's own DO_REPOSITION sanitize check on
        the centre point alone. If that side is blocked it tries the other side once before
        giving up. Confirmed live this matters: AreaXO 2026-10-06, a loiter orbiting toward
        a crewed aircraft breached a cell-tower exclusion fence nothing had checked the
        orbit against.

        Only the EAST wall is close here (100 m); the west side is wide open, so the flip
        must succeed, loiter LEFT, and keep loitering - never refuse.'''
        self.install_planedaa_scripts()

        self.set_parameters({
            "SCR_ENABLE": 1,
            "SCR_VM_I_COUNT": 1000000,
            "ADSB_TYPE": 1,      # MAVLink: ingest ADSB_VEHICLE with no ADS-B hardware
            "AVD_ENABLE": 1,
            "AVD_WCLR_XY": 200,
            "AVD_WCLR_Z": 50,
            "FENCE_ENABLE": 0,   # enabled in flight so arming is unimpeded
            "FENCE_ACTION": 0,   # report only
            "FENCE_TYPE": 4,     # polygon fences
            "WP_LOITER_RAD": 400,   # loiter point lands 400 m abeam of track
        })

        home = self.home_position_as_location()
        # Only the EAST wall is close (100 m); the west side is wide open (3000 m), so the
        # default right-hand loiter point falls outside the fence but the flipped left-hand
        # one does not.
        self.upload_fences_from_locations([(
            mavutil.mavlink.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION, [
                self.offset_location_ne(home, -500, -3000),
                self.offset_location_ne(home, -500, 100),
                self.offset_location_ne(home, 8000, 100),
                self.offset_location_ne(home, 8000, -3000),
            ],
        )])

        self.context_collect('STATUSTEXT')
        self.reboot_sitl()
        self.wait_ready_to_arm()

        self.set_parameters({
            "DAA_MARGIN_CA": 50,
            "DAA_MARGIN_CA_Z": 30,
            "DAA_AVD_ALT": 50,      # non-zero: the loiter is genuinely wanted
            "DAA_AVD_ALT_TP": 1,    # above home - keep the terrain frame out of this
            "DAA_MARGIN_FENCE": 20, # so the 100 m wall is never avoided
        })

        icao = 0xA5A5AA

        def inject_aircraft():
            # 120 m WEST, i.e. inside the corridor, so the contact itself is not outside
            here = self.get_location()
            contact = self.offset_location_ne(here, 0, -120)
            self.mav.mav.adsb_vehicle_send(
                icao,
                int(contact.lat * 1e7),
                int(contact.lng * 1e7),
                mavutil.mavlink.ADSB_ALTITUDE_TYPE_PRESSURE_QNH,
                int(here.get_alt_m(AltFrame.ABSOLUTE) * 1000 + 10 * 1000),
                0, 0, 0,
                "GAJET06".encode("ascii"),
                mavutil.mavlink.ADSB_EMITTER_TYPE_LIGHT,   # crewed -> loiter path
                1, 65535, 1200,
            )

        self.start_flying_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 60),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 3000, 0, 80),
            (mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, 0),
        ])
        self.wait_current_waypoint(2, timeout=120)
        self.do_fence_enable()
        self.wait_text("Plane DAA", check_context=True, timeout=60)

        # Stop as soon as the loiter is actually running, not after a fixed 60s - same
        # turn-around caveat as PlaneDAALoiterFailNoState: this only holds outbound.
        tstart = self.get_sim_time()
        loitering = False
        while self.get_sim_time() - tstart < 60 and not loitering:
            inject_aircraft()
            self.wait_heartbeat()
            loitering = self.statustext_in_collections("LOITERING to") is not None

        flipped_left = self.statustext_in_collections("LOITER left") is not None
        refused = self.statustext_in_collections("set_vehicle FAILED") is not None
        no_clear_side = self.statustext_in_collections("no fence-clear side") is not None
        self.progress("loitering=%s, flipped_left=%s, refused=%s, no_clear_side=%s"
                      % (loitering, flipped_left, refused, no_clear_side))

        if not loitering:
            raise NotAchievedException(
                "the loiter never started - the fence-clear side was not found, or the "
                "east-wall-only geometry did not reproduce")
        if not flipped_left:
            raise NotAchievedException(
                "loitering started but never announced LOITER left - did it pick the "
                "blocked right side instead of flipping?")
        if refused or no_clear_side:
            raise NotAchievedException(
                "a refusal message was seen even though the loiter is running - the two "
                "code paths disagree with each other")
        self.disarm_vehicle(force=True)

    def PlaneDAALoiterTurnDirection(self):
        '''A LEFT-announced aircraft loiter must actually orbit counter-clockwise, not
        clockwise.  daaltr.lua's self.start() hardcoded DO_REPOSITION's yaw (param4) to 0
        regardless of which side the centre was offset to - Plane's
        handle_command_int_do_reposition() reads param4, not the radius sign, to choose
        orbit direction (0/NaN = clockwise, nonzero = counter-clockwise), so every loiter
        flew clockwise even when announced "LOITER left" and the centre was genuinely
        offset to the left.  Confirmed live: an announced "LOITER left" swept +618 deg
        clockwise about its own centre.

        The default DAA_LTR_SIDE quadrant (60 deg, dead-ahead-to-60-right-of-ahead)
        chooses LEFT; a contact placed 30 deg right of a due-north track lands inside
        that quadrant.  Once "LOITERING to" fires, sample ATTITUDE.yaw for a few seconds
        and sum the signed heading deltas (wrapped to +-180 each step): a left/CCW orbit
        nets negative, right/CW nets positive.'''
        self.install_planedaa_scripts()

        self.set_parameters({
            "SCR_ENABLE": 1,
            "SCR_VM_I_COUNT": 1000000,
            "ADSB_TYPE": 1,     # MAVLink: ingest ADSB_VEHICLE with no ADS-B hardware
            "AVD_ENABLE": 1,
            "AVD_WCLR_XY": 200,
            "AVD_WCLR_Z": 50,
        })

        self.context_collect('STATUSTEXT')
        self.reboot_sitl()
        self.wait_ready_to_arm()

        self.set_parameters({
            "DAA_MARGIN_CA": 50,
            "DAA_MARGIN_CA_Z": 30,
            "DAA_AVD_ALT": 50,
            "DAA_AVD_ALT_TP": 1,     # above home - keep the terrain frame out of this
            "DAA_LTR_SIDE": 60,      # default: quadrant dead-ahead to 60 deg right -> LEFT
        })

        icao = 0xA5A5AB

        def inject_aircraft():
            # 30 deg right of the due-north mission track, comfortably inside the
            # default 60 deg DAA_LTR_SIDE quadrant, well inside AVD_WCLR_XY (200 m)
            here = self.get_location()
            contact = self.offset_location_ne(here, 130, 75)   # bearing ~30 deg, ~150 m
            self.mav.mav.adsb_vehicle_send(
                icao,
                int(contact.lat * 1e7),
                int(contact.lng * 1e7),
                mavutil.mavlink.ADSB_ALTITUDE_TYPE_PRESSURE_QNH,
                int(here.get_alt_m(AltFrame.ABSOLUTE) * 1000 + 10 * 1000),
                0, 0, 0,
                "GAJET07".encode("ascii"),
                mavutil.mavlink.ADSB_EMITTER_TYPE_LIGHT,   # crewed -> loiter path
                1, 65535, 1200,
            )

        self.start_flying_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 60),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 3000, 0, 80),
            (mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, 0),
        ])
        self.wait_current_waypoint(2, timeout=120)
        self.wait_text("Plane DAA", check_context=True, timeout=60)

        tstart = self.get_sim_time()
        loitering = False
        while self.get_sim_time() - tstart < 60 and not loitering:
            inject_aircraft()
            self.wait_heartbeat()
            loitering = self.statustext_in_collections("LOITERING to") is not None
        if not loitering:
            raise NotAchievedException("the aircraft loiter never engaged")
        if self.statustext_in_collections("LOITER left") is None:
            raise NotAchievedException(
                "loitering started but never announced LOITER left - did the default "
                "DAA_LTR_SIDE quadrant not pick the left side as expected?")

        # Let the vehicle actually close on and establish on the loiter circle before
        # sampling - the turn immediately after "LOITERING to" is the APPROACH onto the
        # circle (whichever way is the shorter turn onto the new heading), which is not
        # the orbit direction itself and can be either sense regardless of the bug.
        tstart = self.get_sim_time()
        while self.get_sim_time() - tstart < 25:
            inject_aircraft()
            self.wait_heartbeat()

        # Now sample yaw for a while and sum the signed per-step heading change. Keep
        # injecting the contact so the loiter does not get released mid-sample.
        net_deg = 0.0
        last_yaw_deg = None
        tstart = self.get_sim_time()
        while self.get_sim_time() - tstart < 20:
            inject_aircraft()
            m = self.mav.recv_match(type='ATTITUDE', blocking=True, timeout=2)
            if m is None:
                continue
            yaw_deg = math.degrees(m.yaw)
            if last_yaw_deg is not None:
                delta_deg = yaw_deg - last_yaw_deg
                delta_deg = (delta_deg + 180.0) % 360.0 - 180.0
                net_deg += delta_deg
            last_yaw_deg = yaw_deg

        self.progress("net heading change over sample window: %.1f deg" % net_deg)
        if net_deg >= 0:
            raise NotAchievedException(
                "announced LOITER left but net heading change was %.1f deg (clockwise) - "
                "the orbit direction does not match the announced side" % net_deg)
        self.disarm_vehicle(force=True)

    def PlaneDAALoiterHomeFenceOnly(self):
        '''The aircraft loiter's fence-clearance check must see a home-centred radius
        fence (FENCE_RADIUS/FENCE_TYPE bit AC_FENCE_TYPE_CIRCLE), not just loaded polygon
        fences. AP_OAScripting::fence_distance() used to walk the polyfence loader's raw
        boundary arrays directly, which have no representation of FENCE_RADIUS at all (it
        lives only as AC_Fence's own _circle_radius_m) - so a home-circle-only setup left
        nearest_fence_clearance_m() always nil, and the loiter proceeded on its default
        side with no fence awareness whatsoever. Confirmed live: a loiter reached 1064 m
        from home against a 1000 m fence this way.

        Same geometry idea as PlaneDAALoiterFencePicksClearSide, but with ONLY a home
        circle active (no polygon fence loaded) and sized so BOTH loiter-side offsets
        breach it - the mission track runs due north from home, so the left and right
        WP_LOITER_RAD-abeam candidate centres are (by symmetry) almost exactly
        equidistant from home, and so is the fence's signed clearance to each. With the
        fix, this must refuse ("no fence-clear side"), never announce a flip, and never
        start the loiter. Pre-fix, this fence is invisible to the check and the loiter
        just proceeds as if no fence existed at all.'''
        self.install_planedaa_scripts()

        self.set_parameters({
            "SCR_ENABLE": 1,
            "SCR_VM_I_COUNT": 1000000,
            "ADSB_TYPE": 1,      # MAVLink: ingest ADSB_VEHICLE with no ADS-B hardware
            "AVD_ENABLE": 1,
            "AVD_WCLR_XY": 200,
            "AVD_WCLR_Z": 50,
            "FENCE_ENABLE": 0,   # enabled in flight so arming is unimpeded
            "FENCE_ACTION": 0,   # report only
            "FENCE_TYPE": 2,     # home circle ONLY - no polygon bit set
            "WP_LOITER_RAD": 400,
        })

        self.context_collect('STATUSTEXT')
        self.reboot_sitl()
        self.wait_ready_to_arm()

        self.set_parameters({
            "DAA_MARGIN_CA": 50,
            "DAA_MARGIN_CA_Z": 30,
            "DAA_AVD_ALT": 50,
            "DAA_AVD_ALT_TP": 1,     # above home - keep the terrain frame out of this
            "DAA_MARGIN_FENCE": 20,
        })

        icao = 0xA5A5AC

        def inject_aircraft():
            here = self.get_location()
            contact = self.offset_location_ne(here, 0, -120)
            self.mav.mav.adsb_vehicle_send(
                icao,
                int(contact.lat * 1e7),
                int(contact.lng * 1e7),
                mavutil.mavlink.ADSB_ALTITUDE_TYPE_PRESSURE_QNH,
                int(here.get_alt_m(AltFrame.ABSOLUTE) * 1000 + 10 * 1000),
                0, 0, 0,
                "GAJET08".encode("ascii"),
                mavutil.mavlink.ADSB_EMITTER_TYPE_LIGHT,   # crewed -> loiter path
                1, 65535, 1200,
            )

        self.start_flying_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 60),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 3000, 0, 80),
            (mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, 0),
        ])
        self.do_fence_enable()
        self.wait_text("Plane DAA", check_context=True, timeout=60)

        # Size the home circle off the vehicle's REAL distance from home right now, not a
        # guessed figure: "current waypoint is 2" (as PlaneDAALoiterFencePicksClearSide
        # waits for) means "now navigating toward WP2", not "arrived at WP2's location" -
        # the vehicle can still be close to home at that point.
        #
        # The loiter CENTRE itself (WP_LOITER_RAD abeam of the vehicle) must stay the
        # SAME side of the real fence boundary Plane's own DO_REPOSITION sanitize already
        # checks (handle_command_int_do_reposition()'s check_location_within_fence()) -
        # otherwise that pre-existing core check rejects the centre outright
        # ("set_vehicle FAILED"), which proves nothing about THIS fix (the orbit-aware
        # clearance check, which is about the RADIUS around an otherwise-legal centre, not
        # the centre point itself - see daaltr.lua's own comment on self.start()). So the
        # centre's distance from home must stay just INSIDE FENCE_RADIUS (positive
        # clearance), by less than the (WP_LOITER_RAD + DAA_MARGIN_FENCE) threshold.
        wp_loiter_rad_m = 400
        home = self.home_position_as_location()
        here = self.get_location()
        dist_from_home_m = self.get_distance(home, here)
        # the abeam centre is ~sqrt(dist^2 + WP_LOITER_RAD^2) from home when dist is small
        # relative to WP_LOITER_RAD (current heading ~= the home-to-WP2 radial)
        centre_dist_m = math.sqrt(dist_from_home_m ** 2 + wp_loiter_rad_m ** 2)
        # ~50 m clearance: comfortably positive (core sanitize passes) and well under
        # the 420 m (WP_LOITER_RAD + DAA_MARGIN_FENCE) threshold
        fence_radius_m = centre_dist_m + 50
        self.set_parameter("FENCE_RADIUS", fence_radius_m)
        self.progress("vehicle %.0f m from home, centre ~%.0f m from home - "
                      "FENCE_RADIUS set to %.0f m"
                      % (dist_from_home_m, centre_dist_m, fence_radius_m))

        tstart = self.get_sim_time()
        decided = False
        while self.get_sim_time() - tstart < 60 and not decided:
            inject_aircraft()
            self.wait_heartbeat()
            decided = (self.statustext_in_collections("LOITERING to") is not None
                       or self.statustext_in_collections("no fence-clear side") is not None)

        loitering = self.statustext_in_collections("LOITERING to") is not None
        no_clear_side = self.statustext_in_collections("no fence-clear side") is not None
        self.progress("loitering=%s, no_clear_side=%s" % (loitering, no_clear_side))

        if loitering:
            raise NotAchievedException(
                "the loiter started even though only a home-circle fence is active and "
                "both sides should breach it - fence_distance() still cannot see FENCE_RADIUS")
        if not no_clear_side:
            raise NotAchievedException(
                "neither started the loiter nor announced a refusal - the contact was "
                "never detected, so this test proves nothing")
        self.disarm_vehicle(force=True)

    def PlaneDAAMaskedDroneBehindDismissedAircraft(self):
        '''A crewed aircraft's wide well-clear radius can mask a drone well behind it in
        AP_Avoidance::distance_to_obstacle()'s single-winner search (bigger radius wins
        the effective-distance comparison - raw range minus radius - even though the
        drone is what genuinely still needs avoiding once the aircraft itself stops
        being a conflict).

        validate_horizontal_release()'s masked-contact re-probe used to project along
        candidate_bearing_deg - the sweep's own possibly-still-deviated bearing from
        avoiding the just-dismissed aircraft - not the real direct bearing to the
        target. A probe along the deviated bearing could read "clear" while the real
        resumed leg, never actually probed, was not - confirmed live via DAAR's FnlB
        field reading 12-48 deg off the drone's true bearing in earlier attempts at this
        test. Fixed by probing the real direct path instead.

        Reproduces exactly that: a crewed aircraft 300 m ahead (closing, so its wide
        radius wins and masks the drone, which is still 600+ m away at this point)
        engages avoidance; it is then switched to strongly opening (dismissed as
        non-conflicting). A genuinely-closing drone fixed 900 m from home - within
        DAA_DETECT_M (1000 m default) - must then be adopted instead of releasing.

        Asserted via the dataflash DAAR log (ObjT==UNCREWED_AIRCRAFT with Gon==1), not GCS
        text: the general bendy-ruler path never changes flight mode (unlike the
        loiter-to-altitude path, it steers within AUTO), and the "AVOIDING"/"ALERT"
        announcements are both throttled (5 s) from the aircraft's own announcement
        moments earlier, so the drone's adoption can be real but never get a chance to
        print before this short episode resolves - confirmed happening exactly that way
        in an earlier attempt at this test (DAAR showed ObjT flip to UNCREWED_AIRCRAFT for
        ~1.7s with no matching STATUSTEXT ever appearing).'''
        self.install_planedaa_scripts()

        self.set_parameters({
            "SCR_ENABLE": 1,
            "SCR_VM_I_COUNT": 1000000,
            "ADSB_TYPE": 1,     # MAVLink: ingest ADSB_VEHICLE with no ADS-B hardware
            "AVD_ENABLE": 1,
            "AVD_WCLR_XY": 150,     # aircraft masking radius
            "AVD_WCLR_Z": 50,
            "AVD_UAV_XY": 80,       # drone radius - much smaller, the thing being masked
            "AVD_UAV_Z": 25,
        })
        self.context_collect('STATUSTEXT')
        self.reboot_sitl()
        self.wait_ready_to_arm()
        self.set_parameters({
            # aircraft standoff = 160 m - small relative to its 300 m range so
            # avoiding it needs almost no detour
            "DAA_MARGIN_CA": 10,
            "DAA_MARGIN_UAV": 20,   # drone standoff = 100 m
        })

        home = self.home_position_as_location()
        drone_loc = self.offset_location_ne(home, 900, 0)
        aircraft_icao = 0xA1A1A1
        drone_icao = 0xD2D2D2
        drone_sample_count = [0]

        def inject_aircraft(closing):
            # kept a fixed 300 m ahead of wherever the vehicle is right now (same
            # technique as PlaneDAAAircraftConverging) - only the reported heading/speed
            # fields drive assess_obstacle_motion()'s closing/opening classification.
            here = self.get_location()
            contact = self.offset_location_ne(here, 300, 0)
            heading_cdeg = 18000 if closing else 0     # 180=toward us, 0=away/ahead
            speed_cms = 3000 if closing else 4000
            self.mav.mav.adsb_vehicle_send(
                aircraft_icao,
                int(contact.lat * 1e7),
                int(contact.lng * 1e7),
                mavutil.mavlink.ADSB_ALTITUDE_TYPE_PRESSURE_QNH,
                int(here.get_alt_m(AltFrame.ABSOLUTE) * 1000),
                heading_cdeg, speed_cms, 0,
                "MASKAC1".encode("ascii"),
                mavutil.mavlink.ADSB_EMITTER_TYPE_LIGHT,   # is_adsb_aircraft -> AVD_WCLR_XY radius
                1, 65535, 1200,
            )

        def inject_drone():
            # fixed position, zero velocity: genuinely closing as the vehicle itself
            # flies toward it (same technique as PlaneDAADroneAvoidance). Jittered -
            # see PlaneDAAParkedAircraftIgnored's inject() for why.
            here = self.get_location()
            drone_sample_count[0] += 1
            self.mav.mav.adsb_vehicle_send(
                drone_icao,
                int(drone_loc.lat * 1e7) + (drone_sample_count[0] % 2),
                int(drone_loc.lng * 1e7),
                mavutil.mavlink.ADSB_ALTITUDE_TYPE_PRESSURE_QNH,
                int(here.get_alt_m(AltFrame.ABSOLUTE) * 1000 + 10000),
                0, 0, 0,
                "MASKDR1".encode("ascii"),
                mavutil.mavlink.ADSB_EMITTER_TYPE_UAV,     # -> AVD_UAV_XY radius
                1, 65535, 1200,
            )

        self.start_flying_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 60),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 3000, 0, 80),
            (mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, 0),
        ])
        self.wait_current_waypoint(2, timeout=120)
        self.wait_text("Plane DAA", check_context=True, timeout=60)

        # --- engage: the closing aircraft must win (mask) and be announced
        aircraft_label = "%06X" % (aircraft_icao & 0xFFFFFF)
        tstart = self.get_sim_time()
        engaged = False
        while self.get_sim_time() - tstart < 60 and not engaged:
            inject_aircraft(closing=True)
            inject_drone()
            self.wait_heartbeat()
            engaged = self.statustext_in_collections(aircraft_label) is not None
        if not engaged:
            raise NotAchievedException(
                "the masking aircraft was never avoided - geometry did not reproduce")

        # --- dismiss the aircraft (now strongly opening) while the drone keeps closing.
        # A fixed dwell, not an early-exit on GCS text or flight mode: see the
        # docstring for why neither is a reliable signal here.
        tstart = self.get_sim_time()
        while self.get_sim_time() - tstart < 20:
            inject_aircraft(closing=False)
            inject_drone()
            self.wait_heartbeat()

        log_filepath = self.current_onboard_log_filepath()
        self.disarm_vehicle(force=True)

        self.progress("Inspecting DFReader for the masked drone's adoption (DAAR ObjT)")
        dfreader = self.dfreader_for_path(log_filepath)
        OBSTACLE_TYPE_UNCREWED_AIRCRAFT = 1
        adopted_drone = False
        while True:
            m = dfreader.recv_match(type=['DAAR'])
            if m is None:
                break
            if m.ObjT == OBSTACLE_TYPE_UNCREWED_AIRCRAFT and m.Gon == 1:
                adopted_drone = True
                break
        if not adopted_drone:
            raise NotAchievedException(
                "never saw DAAR.ObjT==UNCREWED_AIRCRAFT with Gon==1 after the aircraft was "
                "dismissed - the masked-contact re-probe did not find/adopt the drone")

    def PlaneDAAFenceCandidateChecksActiveTraffic(self):
        '''validate_horizontal_release() also runs every cycle a moving obstacle is
        STILL the live winner (not dismissed), so a fence appearing nearby can replace
        an ongoing drone avoidance with a fence-driven bearing instead. That candidate
        bearing was only ever checked against fences, never against the drone still
        being avoided - unlike the dismissed-contact case next door
        (PlaneDAAMaskedDroneBehindDismissedAircraft), nothing stopped it from swinging
        back into the drone's own keep-out.

        A drone sits fixed off one side of a long straight leg, close enough that
        avoiding it is unavoidable and sustained (never opens past well-clear, so it is
        never dismissed - DAAR.Gon stays 0 throughout). A thin exclusion strip sits
        along the real lateral path that detour takes, tight enough (DAA_MARGIN_FENCE=0,
        the real turn-radius fallback) that the fence-driven candidate has little room
        to spare.

        Asserted via the dataflash DAAR log: on every cycle the drone was the
        pre-resolver pick (Sel==UNCREWED_AIRCRAFT) and still live (Gon==0) and a fence
        candidate was adopted (Held==1), CmdD - the clearance of the path actually
        being commanded, which find_closest_obstacle() computes against every obstacle
        type, not just fences - must never show a real breach of the drone.

        WP2's altitude (200m) is deliberately far above the cruise altitude the
        vehicle is actually at while avoiding the drone (climbing out from 60m, still
        well under 100m over this geometry's drone/fence window) - more than
        AVD_UAV_Z apart. masked_contact_on_bearing()'s probe locations are built from
        target_loc (WP2), so if they adopt its altitude outright instead of the
        vehicle's own current altitude (the bug this test exists to catch -
        location_for_candidate() and location_project() both do that unless
        corrected, the same near-end flattening probe_bearing() already guards
        against with copy_alt_from()/interpolate_alt()), the drone - injected at the
        vehicle's own live altitude every cycle - reads as more than AVD_UAV_Z below
        the probe and is never flagged as a conflict, and the fence candidate is
        adopted straight through it. This is a weak negative control: reverting just
        the copy_alt_from()/interpolate_alt() calls in masked_contact_on_bearing()
        does make it fail, but only a small fraction of repeated runs, and with a
        small CmdD breach - the climb-out itself crosses the exclusion strip before
        the deliberate drone-avoidance detour, so most of the discriminating signal
        this test wants is masked by that incidental breach.

        CmdD (find_closest_obstacle() over every obstacle type) is only a drone
        check while the fence itself stays clear: enabling the fence in-flight,
        after the drone-avoidance turn was already under way, could itself land the
        vehicle inside the exclusion strip before the fence ever engages, making
        CmdD<0 reflect that pre-existing fence breach (ObjT==FENCE_POLYGON_EXCLUSION)
        and not the drone at all. The fence is enabled here before the mission
        starts - home is outside the strip, so arming is unaffected - and the
        breach check only trusts CmdD<0 on a cycle where the separately-logged
        fence-only clearance (FPrD) is NOT itself breached, so a real fence breach
        can never be misread as a drone breach.'''
        self.install_planedaa_scripts()

        self.set_parameters({
            "SCR_ENABLE": 1,
            "SCR_VM_I_COUNT": 1000000,
            "ADSB_TYPE": 1,     # MAVLink: ingest ADSB_VEHICLE with no ADS-B hardware
            "AVD_ENABLE": 1,
            "AVD_UAV_XY": 100,
            "AVD_UAV_Z": 25,
            "FENCE_ENABLE": 0,      # set by do_fence_enable() below, before the mission starts
            "FENCE_TYPE": 4,        # polyfence (circle exclusion)
            "FENCE_ACTION": 0,      # report only - a breach must fail the test, not RTL
            "ROLL_LIMIT_DEG": 65,
            "AIRSPEED_CRUISE": 25,
            "RLL2SRV_RMAX": 0,
            "RLL2SRV_TCONST": 0.5,
        })

        home = self.home_position_as_location()
        # Fixed 60 m east of the direct home->WP2 line, close enough with AVD_UAV_XY +
        # DAA_MARGIN_UAV below (130 m total) that avoiding it needs a real detour to the
        # west - a detour is unavoidable, and never opens past well-clear (fixed, zero
        # velocity, vehicle closes on it the whole leg) so it is never dismissed.
        drone_loc = self.offset_location_ne(home, 500, 60)
        # A thin exclusion strip along the west side of the direct line, spanning the
        # real lateral deviation this geometry's avoidance turn produces (measured from
        # a prior run's DAAR/POS log: ~10-22 m west of the line over roughly N 150-350) -
        # not a shape derived from the drone's own keep-out radius, which is a dynamic
        # CPA threshold, not a static area the flown path avoids wholesale.
        self.upload_fences_from_locations([
            (mavutil.mavlink.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_EXCLUSION, [
                self.offset_location_ne(home, 150, -4),
                self.offset_location_ne(home, 350, -4),
                self.offset_location_ne(home, 350, -32),
                self.offset_location_ne(home, 150, -32),
            ]),
        ])
        drone_icao = 0xD3D3D3

        self.context_collect('STATUSTEXT')
        self.reboot_sitl()
        self.wait_ready_to_arm()
        self.set_parameters({
            "DAA_MARGIN_UAV": 30,      # drone standoff = 130 m total with AVD_UAV_XY
            "DAA_MARGIN_FENCE": 0,
            "DAA_PLAN_M": 200,
            "DAA_LKAHD_M": 500,
        })
        # Enabled here, before the mission starts - home is outside the exclusion
        # strip, so this does not block arming. Enabling it only once the vehicle
        # was already turning to avoid the drone let it reach the strip before the
        # fence ever engaged, landing it already inside the exclusion area the
        # moment the fence turned on - a breach with nothing to do with this test.
        self.do_fence_enable()

        drone_sample_count = [0]

        def inject_drone():
            here = self.get_location()
            drone_sample_count[0] += 1
            # see PlaneDAAParkedAircraftIgnored's inject() for why this jitters
            self.mav.mav.adsb_vehicle_send(
                drone_icao,
                int(drone_loc.lat * 1e7) + (drone_sample_count[0] % 2),
                int(drone_loc.lng * 1e7),
                mavutil.mavlink.ADSB_ALTITUDE_TYPE_PRESSURE_QNH,
                int(here.get_alt_m(AltFrame.ABSOLUTE) * 1000 + 10000),
                0, 0, 0,
                "ACTVDR1".encode("ascii"),
                mavutil.mavlink.ADSB_EMITTER_TYPE_UAV,     # -> AVD_UAV_XY radius
                1, 65535, 1200,
            )

        self.start_flying_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 60),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 1000, 0, 200),
            (mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, 0),
        ])
        self.wait_current_waypoint(2, timeout=120)
        self.wait_text("Plane DAA", check_context=True, timeout=60)

        tstart = self.get_sim_time()
        while self.get_sim_time() - tstart < 90:
            inject_drone()
            self.wait_heartbeat()

        log_filepath = self.current_onboard_log_filepath()
        self.disarm_vehicle(force=True)

        self.progress("Inspecting DFReader for a fence candidate breaching the active drone")
        dfreader = self.dfreader_for_path(log_filepath)
        OBSTACLE_TYPE_UNCREWED_AIRCRAFT = 1
        saw_fence_override_of_active_drone = False
        breach_m = None
        while True:
            m = dfreader.recv_match(type=['DAAR'])
            if m is None:
                break
            if (m.Sel == OBSTACLE_TYPE_UNCREWED_AIRCRAFT and m.Gon == 0 and m.Held == 1 and
                    m.FPrD >= -1.0):
                saw_fence_override_of_active_drone = True
                # FPrD is the same candidate path's fence-only clearance (also
                # signed, positive clear): only trust CmdD<0 as a DRONE breach when
                # the fence itself was not also breached that cycle, or a real fence
                # breach (ObjT==FENCE_POLYGON_EXCLUSION winning find_closest_obstacle())
                # reads as a false drone breach here.
                if m.CmdD < -1.0 and (breach_m is None or m.CmdD < breach_m):
                    breach_m = m.CmdD
        if not saw_fence_override_of_active_drone:
            raise NotAchievedException(
                "never saw a fence-clear DAAR.Sel==UNCREWED_AIRCRAFT with Gon==0 and Held==1 - the fence "
                "candidate never overrode an actively-avoided (non-dismissed) drone, "
                "geometry did not reproduce")
        if breach_m is not None:
            raise NotAchievedException(
                "a fence-driven candidate crossed %.1fm into the still-active drone's "
                "own keep-out (DAAR.CmdD)" % (-breach_m,))

    def PlaneDAAAircraftPreemptsAvoidance(self):
        '''Crewed traffic must be able to take over from an avoidance already in progress.

        DAA.avoid() decides what to do each cycle through an if/elseif chain.  The
        mid-manoeuvre branch - current_state is hovering, avoiding or landing - existed so
        the vehicle would not re-decide halfway through a manoeuvre, but it was tested
        BEFORE the crewed-aircraft loiter trigger.  So once the plane was avoiding a fence
        or a drone, an aircraft appearing beside it populated aircraft_avoiding and raised
        the ALERT, but the loiter takeover below was never reached: the highest-priority
        threat was suppressed by a lower-priority one already being handled.

        A 400 m exclusion circle is placed across the mission leg so fence avoidance is
        running and stays running, and only once "AVOIDING" has been seen is a steady
        crewed aircraft (emitter LIGHT) injected 120 m abeam - inside AVD_WCLR_XY, so
        assess_obstacle_motion() calls it a conflict unconditionally.  The loiter must
        start.  On the unfixed chain it never does.'''
        self.install_planedaa_scripts()

        self.set_parameters({
            "SCR_ENABLE": 1,
            "SCR_VM_I_COUNT": 1000000,
            "ADSB_TYPE": 1,     # MAVLink: ingest ADSB_VEHICLE with no ADS-B hardware
            "AVD_ENABLE": 1,
            "AVD_WCLR_XY": 200,
            "AVD_WCLR_Z": 50,
            "FENCE_ENABLE": 0,  # enabled in flight so arming is unimpeded
            "FENCE_ACTION": 0,  # report only - a breach must not trigger an RTL
            "FENCE_TYPE": 4,    # polygon/circle fences
        })

        home = self.home_position_as_location()
        # big enough that the detour lasts long enough to inject traffic mid-avoidance
        self.upload_fences_from_locations([(
            mavutil.mavlink.MAV_CMD_NAV_FENCE_CIRCLE_EXCLUSION,
            {"radius": 400, "loc": self.offset_location_ne(home, 1400, 0)},
        )])

        self.context_collect('STATUSTEXT')
        self.reboot_sitl()
        self.wait_ready_to_arm()

        self.set_parameters({
            "DAA_MARGIN_CA": 50,
            "DAA_MARGIN_CA_Z": 30,
            "DAA_AVD_ALT": 50,      # non-zero: the loiter is genuinely wanted
            "DAA_AVD_ALT_TP": 1,    # above home - keep the terrain frame out of this
            "DAA_MARGIN_FENCE": 50,
        })

        icao = 0xA5A5AA

        def inject_aircraft():
            # 120 m abeam of wherever the vehicle is now: inside AVD_WCLR_XY (200 m), so it
            # is a conflict however it is moving, and co-altitude so the vertical gate passes
            here = self.get_location()
            contact = self.offset_location_ne(here, 0, 120)
            self.mav.mav.adsb_vehicle_send(
                icao,
                int(contact.lat * 1e7),
                int(contact.lng * 1e7),
                mavutil.mavlink.ADSB_ALTITUDE_TYPE_PRESSURE_QNH,
                int(here.get_alt_m(AltFrame.ABSOLUTE) * 1000),
                0, 0, 0,
                "GAJET07".encode("ascii"),
                mavutil.mavlink.ADSB_EMITTER_TYPE_LIGHT,   # crewed -> loiter path
                1, 65535, 1200,
            )

        self.start_flying_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 60),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 2600, 0, 80),
            (mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, 0),
        ])
        self.wait_current_waypoint(2, timeout=120)
        self.do_fence_enable()
        self.wait_text("Plane DAA", check_context=True, timeout=60)

        # wait until fence avoidance is genuinely running before introducing the aircraft
        self.wait_text("AVOIDING", check_context=True, timeout=180)
        self.progress("fence avoidance active - now injecting crewed traffic")

        loitered = False
        tstart = self.get_sim_time()
        while self.get_sim_time() - tstart < 60:
            inject_aircraft()
            self.wait_heartbeat()
            if self.statustext_in_collections("LOITER AIRCRAFT") is not None:
                loitered = True
                break

        if not loitered:
            raise NotAchievedException(
                "a crewed aircraft inside well-clear did not start the loiter while a fence "
                "avoidance was in progress: the mid-manoeuvre branch is still suppressing "
                "the higher-priority traffic takeover")
        self.progress("crewed traffic preempted the fence avoidance")
        self.disarm_vehicle(force=True)

    def _PlaneDAAModeChangeDuringDetection(self, trap):
        '''Place a pilot mode change inside the cycle, after the navigation snapshot.

        Changing mode from the test over MAVLink cannot reliably hit this window.
        Instrument only the installed applet, immediately before the decision under
        test, and require the production guard to leave that change in force.
        '''
        self.install_planedaa_scripts()
        script = self.installed_script_path("planedaa.lua")
        with open(script) as f:
            content = f.read()
        if trap:
            anchor = "        local mode_now = vehicle:get_mode()\n"
        else:
            anchor = "    function DAA.avoid(new_target_loc)\n"
        injection = '''        if aircraft_avoiding ~= nil and current_mode == PLANE_MODE.AUTO then
            assert(vehicle:set_mode(PLANE_MODE.MANUAL))
            gcs:send_text(MAV_SEVERITY.WARNING, "DAA test pilot takeover")
        end
'''
        if content.count(anchor) != 1:
            raise NotAchievedException("DAA takeover injection point changed")
        if trap:
            content = content.replace(anchor, injection + anchor)
        else:
            content = content.replace(anchor, anchor + injection)
        self.install_script_content("planedaa.lua", content)
        self.set_parameters({
            "SCR_ENABLE": 1,
            "SCR_VM_I_COUNT": 1000000,
            "ADSB_TYPE": 1,
            "AVD_ENABLE": 1,
            "AVD_WCLR_XY": 300,
            "AVD_WCLR_Z": 100,
            "AVD_NMAC_XY": 150,
            "AVD_NMAC_Z": 50,
        })
        self.context_collect('STATUSTEXT')
        self.reboot_sitl()
        self.wait_ready_to_arm()
        self.set_parameters({
            "DAA_AVD_ALT": 50,
            "DAA_AVD_ALT_TP": 1,
            "DAA_TRAP_ACT": 1 if trap else 0,
            "DAA_TRAP_S": 0,
        })
        self.start_flying_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 60),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 3000, 0, 100),
            (mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, 0),
        ])
        self.wait_current_waypoint(2, timeout=120)
        self.wait_text("Plane DAA", check_context=True, timeout=60)

        tstart = self.get_sim_time()
        while self.get_sim_time() - tstart < 30:
            here = self.get_location()
            contact = self.offset_location_ne(here, 0, 100)
            self.mav.mav.adsb_vehicle_send(
                0xABC123, int(contact.lat * 1e7), int(contact.lng * 1e7),
                mavutil.mavlink.ADSB_ALTITUDE_TYPE_PRESSURE_QNH,
                int(here.get_alt_m(AltFrame.ABSOLUTE) * 1000),
                0, 0, 0, b"TAKEOVER", mavutil.mavlink.ADSB_EMITTER_TYPE_LIGHT,
                1, 65535, 1200,
            )
            self.wait_heartbeat()
            if self.statustext_in_collections("DAA test pilot takeover") is not None:
                break
        else:
            raise NotAchievedException("Did not exercise the DAA takeover window")

        # Watch long enough to see a command sent in the injection cycle. Force
        # disarm afterwards: MANUAL is intentionally left in the pilot's control.
        tstart = self.get_sim_time()
        while self.get_sim_time() - tstart < 5:
            self.wait_heartbeat()
            if self.mav.flightmode != "MANUAL":
                raise NotAchievedException("DAA overrode pilot takeover: %s" % self.mav.flightmode)
        for text in ("LOITER AIRCRAFT", "TRAPPED ("):
            if self.statustext_in_collections(text) is not None:
                raise NotAchievedException("DAA commanded takeover after pilot change: %s" % text)
        self.disarm_vehicle(force=True)

    def PlaneDAALoiterRespectsPilotTakeover(self):
        '''A mode change after detection starts must prevent the aircraft loiter.'''
        self._PlaneDAAModeChangeDuringDetection(trap=False)

    def PlaneDAATrapRespectsPilotTakeover(self):
        '''A mode change after detection starts must prevent a new trapped failsafe.'''
        self._PlaneDAAModeChangeDuringDetection(trap=True)

    def _PlaneDAALoiterHandbackModeChange(self, force_stop):
        '''Inject an external mode change at the handback boundary.

        Instrument only the installed loiter module so the takeover lands after
        the applet's live-mode guard, immediately before stop() can restore AUTO.
        Cover expired-cooldown release and forced cleanup with a cooldown pending.
        '''
        self.install_planedaa_scripts()
        module = self.installed_script_module_path("daaltr.lua")
        with open(module) as f:
            content = f.read()
        anchor = "    function self.stop(force_stop)\n"
        if content.count(anchor) != 1:
            raise NotAchievedException("DAA handback injection point changed")
        injection = '''        if self.active and force_stop == %s then
            assert(vehicle:set_mode(PLANE_MODE.RTL))
            gcs:send_text(MAV_SEVERITY.WARNING, "DAA test handback takeover")
        end
''' % ("true" if force_stop else "false")
        with open(module, "w") as f:
            f.write(content.replace(anchor, anchor + injection))

        self.set_parameters({
            "SCR_ENABLE": 1,
            "SCR_VM_I_COUNT": 1000000,
            "ADSB_TYPE": 1,
            "AVD_ENABLE": 1,
            "AVD_WCLR_XY": 300,
            "AVD_WCLR_Z": 100,
            "FENCE_ENABLE": 0,
            "RC7_OPTION": 308,
        })
        self.context_collect('STATUSTEXT')
        self.reboot_sitl()
        self.wait_ready_to_arm()
        self.set_parameters({
            "DAA_AVD_ALT": 50,
            "DAA_AVD_ALT_TP": 1,
            "DAA_TRAP_ACT": 0,
            "DAA_LTR_COOL_S": 60 if force_stop else 0,
        })
        self.set_rc(7, 1000)
        self.start_flying_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 60),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 3000, 0, 100),
            (mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, 0),
        ])
        self.wait_current_waypoint(2, timeout=120)
        self.wait_text("Plane DAA", check_context=True, timeout=60)

        def inject_aircraft():
            here = self.get_location()
            contact = self.offset_location_ne(here, 0, 100)
            self.mav.mav.adsb_vehicle_send(
                0xABC125, int(contact.lat * 1e7), int(contact.lng * 1e7),
                mavutil.mavlink.ADSB_ALTITUDE_TYPE_PRESSURE_QNH,
                int(here.get_alt_m(AltFrame.ABSOLUTE) * 1000),
                0, 0, 0, b"HANDBACK", mavutil.mavlink.ADSB_EMITTER_TYPE_LIGHT,
                1, 65535, 1200,
            )

        tstart = self.get_sim_time()
        while self.get_sim_time() - tstart < 60:
            inject_aircraft()
            self.wait_heartbeat()
            if self.mav.flightmode == "GUIDED":
                break
        else:
            raise NotAchievedException("Did not engage the aircraft loiter before handback")

        if force_stop:
            # Keep the contact present: switching DAA off must exercise forced
            # cleanup, rather than passing through an ordinary traffic release.
            self.set_rc(7, 2000)
        # Otherwise stop injecting and let the contact expire. With zero cooldown
        # stop(false) must release immediately, which exposed the original defect.
        tstart = self.get_sim_time()
        while self.get_sim_time() - tstart < 30:
            if force_stop:
                inject_aircraft()
            self.wait_heartbeat()
            if self.statustext_in_collections("DAA test handback takeover") is not None:
                break
        else:
            raise NotAchievedException("Did not exercise the DAA handback window")

        tstart = self.get_sim_time()
        while self.get_sim_time() - tstart < 5:
            if force_stop:
                inject_aircraft()
            self.wait_heartbeat()
            if self.mav.flightmode != "RTL":
                raise NotAchievedException("DAA overrode handback takeover: %s" % self.mav.flightmode)
        if self.statustext_in_collections("Loiter Done set mode:") is not None:
            raise NotAchievedException("DAA restored the saved mode over the handback takeover")
        self.disarm_vehicle(force=True)

    def PlaneDAALoiterHandbackRespectsPilotTakeover(self):
        '''Expired-cooldown loiter release must preserve an external mode change.'''
        self._PlaneDAALoiterHandbackModeChange(force_stop=False)

    def PlaneDAALoiterForcedStopRespectsPilotTakeover(self):
        '''Forced loiter cleanup must preserve an external mode change.'''
        self._PlaneDAALoiterHandbackModeChange(force_stop=True)

    def PlaneDAAAircraftModifiedTau(self):
        '''A physically closing contact must trigger the measured-range tau branch.

        Warm up with the loiter disabled so the first-fix velocity fallback cannot
        pass the test. Then enable the loiter and require it before entering the
        standoff. Unlike the existing converging test, the contact follows a fixed
        world trajectory rather than following the vehicle at a constant range.
        '''
        self.install_planedaa_scripts()
        self.set_parameters({
            "SCR_ENABLE": 1,
            "SCR_VM_I_COUNT": 1000000,
            "ADSB_TYPE": 1,
            "AVD_ENABLE": 1,
            "AVD_WCLR_XY": 300,
            # Above the bendy-ruler vertical gate, inside the aircraft detector's
            # extended gate: horizontal avoidance cannot change the approach.
            "AVD_WCLR_Z": 20,
        })
        self.context_collect('STATUSTEXT')
        self.reboot_sitl()
        self.wait_ready_to_arm()
        self.set_parameters({
            "DAA_AVD_ALT": 0,
            "DAA_AVD_ALT_TP": 1,
            "DAA_MARGIN_CA": 2000,
            "DAA_MARGIN_CA_Z": 100,
            "DAA_TAU_S": 30,
            "DAA_TRAP_ACT": 0,
        })
        self.start_flying_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 100),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 5000, 0, 100),
            (mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, 0),
        ])
        self.wait_current_waypoint(2, timeout=120)
        self.wait_text("Plane DAA", check_context=True, timeout=60)
        self.wait_altitude(95, 105, relative=True, timeout=120)
        self.delay_sim_time(8, reason="settle before the closing contact")
        origin = self.get_location()
        tstart = self.get_sim_time()
        enabled = False
        while self.get_sim_time() - tstart < 80:
            elapsed = self.get_sim_time() - tstart
            # A southbound aircraft at 15 m/s, initially 2 km north of us.
            contact = self.offset_location_ne(origin, 2000 - 15 * elapsed, 0)
            self.mav.mav.adsb_vehicle_send(
                0xABC124, int(contact.lat * 1e7), int(contact.lng * 1e7),
                mavutil.mavlink.ADSB_ALTITUDE_TYPE_PRESSURE_QNH,
                int((origin.get_alt_m(AltFrame.ABSOLUTE) + 50) * 1000),
                18000, 1500, 0, b"TAUCLOSE", mavutil.mavlink.ADSB_EMITTER_TYPE_LIGHT,
                1, 65535, 1200,
            )
            if elapsed >= 8 and not enabled:
                self.set_parameter("DAA_AVD_ALT", 50)
                enabled = True
            self.wait_heartbeat()
            distance = self.get_distance(contact, self.get_location())
            if distance <= 400:
                raise NotAchievedException("Modified tau did not engage before the standoff: %.0fm" % distance)
            if self.mav.flightmode == "GUIDED":
                if not enabled:
                    raise NotAchievedException("Loiter engaged during tau warm-up")
                self.progress("Modified tau engaged at %.0fm" % distance)
                break
        else:
            raise NotAchievedException("Modified tau never engaged the aircraft loiter")
        self.disarm_vehicle(force=True)

    def PlaneDAAAircraftCpaGate(self):
        '''planedaa's conservative CPA gate must SUPPRESS the aircraft loiter for a
        detected crewed aircraft that is in the outer well-clear band and clearly diverging
        (opening range, closest approach beyond well-clear).  The plane is injected inside
        the detection volume (< AVD_WCLR_XY + DAA_MARGIN_CA) but beyond the AVD_WCLR_XY
        well-clear radius, moving directly away, so it is detected but is not a conflict:
        the vehicle must stay in AUTO and not loiter.  (A close or converging aircraft still
        loiters unconditionally - the conservative floor - proven by
        PlaneDAAAircraftLoiterNoFlip.)  Fails on the pre-CPA-gate code, which loitered for
        any detected aircraft regardless of motion.'''
        self.install_planedaa_scripts()
        self.set_parameters({
            "SCR_ENABLE": 1,
            "SCR_VM_I_COUNT": 1000000,
            "ADSB_TYPE": 1,     # MAVLink: ingest ADSB_VEHICLE with no ADS-B hardware
            "AVD_ENABLE": 1,
            "AVD_WCLR_XY": 200,     # well-clear radius; detection band is 200..250 m
            "AVD_WCLR_Z": 100,      # generous vertical gate so altitude never gates detection
        })
        self.context_collect('STATUSTEXT')
        self.reboot_sitl()
        self.wait_ready_to_arm()
        self.set_parameters({
            "DAA_MARGIN_CA": 50,    # detection = AVD_WCLR_XY + this = 250 m
            "DAA_MARGIN_CA_Z": 50,
            "DAA_AVD_ALT": 50,
            "DAA_CPA_MIN": 2,       # closing-speed (m/s) below which a receding contact is "not closing"
        })

        icao = 0xB7B7B7

        def inject_diverging_plane():
            here = self.get_location()
            # 230 m east: inside the 250 m detection band but beyond the 200 m well-clear radius
            contact = self.offset_location_ne(here, 0, 230)
            self.mav.mav.adsb_vehicle_send(
                icao,
                int(contact.lat * 1e7),
                int(contact.lng * 1e7),
                mavutil.mavlink.ADSB_ALTITUDE_TYPE_PRESSURE_QNH,
                int(here.get_alt_m(AltFrame.ABSOLUTE) * 1000),           # matched altitude -> inside the vertical gate
                9000,                            # heading 90 deg = due east (directly away)
                4000,                            # 40 m/s horizontal velocity -> opening the range
                0,
                "DIVERGE1".encode("ascii"),
                mavutil.mavlink.ADSB_EMITTER_TYPE_LIGHT,
                1, 65535, 1200,
            )

        self.start_flying_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 60),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 3000, 0, 80),
            (mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, 0),
        ])
        self.wait_current_waypoint(2, timeout=120)
        self.wait_text("Plane DAA", check_context=True, timeout=60)

        # inject the diverging plane steadily for 25 s; the CPA gate must keep us in AUTO
        tstart = self.get_sim_time()
        guided = 0
        samples = 0
        while self.get_sim_time() - tstart < 25:
            inject_diverging_plane()
            self.wait_heartbeat()
            samples += 1
            if self.mav.flightmode == "GUIDED":
                guided += 1
        if guided > 0:
            raise NotAchievedException(
                "loiter engaged (GUIDED in %u/%u samples) for a diverging aircraft in the outer "
                "well-clear band - conservative CPA gate should have suppressed it" % (guided, samples))
        self.disarm_vehicle(force=True)

    def PlaneDAAAircraftConverging(self):
        '''planedaa must AVOID a crewed aircraft that is in the outer well-clear band but
        converging, and commit the loiter-to-altitude descent.  This is the mirror of
        PlaneDAAAircraftCpaGate: the same outer-band geometry (contact at 230 m, beyond
        the 200 m AVD_WCLR_XY well-clear radius but inside the 250 m detection band), but
        the contact is closing (heading at the vehicle) rather than opening, so the CPA
        gate must treat it as a conflict.  Three things are proven that no other test
        covers together: (1) a converging contact in the outer band engages the loiter
        (conflict via closing/CPA, not mere proximity); (2) the loiter-to-altitude path
        actually DESCENDS the vehicle toward DAA_AVD_ALT (the vertical gap that resolves
        a crewed-aircraft overflight - the real CF-DQF/log_102 encounter); (3) once the contact stops
        (prunes after 5 s, dwell expires) the vehicle cleanly resumes AUTO.  The
        ADSB_VEHICLE is re-sent each cycle because AP_Avoidance prunes obstacles after
        5 s.'''
        self.install_planedaa_scripts()
        self.set_parameters({
            "SCR_ENABLE": 1,
            "SCR_VM_I_COUNT": 1000000,
            "ADSB_TYPE": 1,         # MAVLink: ingest ADSB_VEHICLE with no ADS-B hardware
            "AVD_ENABLE": 1,        # required for AP_Avoidance to pull ADSB samples
            "AVD_WCLR_XY": 200,     # well-clear radius; detection band is 200..250 m
            "AVD_WCLR_Z": 100,      # generous vertical gate so altitude never gates detection
        })
        self.context_collect('STATUSTEXT')
        self.reboot_sitl()
        self.wait_ready_to_arm()
        self.set_parameters({
            "DAA_MARGIN_CA": 50,    # detection = AVD_WCLR_XY + this = 250 m
            "DAA_MARGIN_CA_Z": 50,
            "DAA_AVD_ALT": 40,      # loiter-to-altitude descend target ...
            "DAA_AVD_ALT_TP": 1,    # ... 40 m above home (deterministic; below the 100 m cruise)
            "DAA_CPA_MIN": 2,       # closing-speed (m/s) threshold for "is it closing?"
        })

        icao = 0xD1D1D1
        cruise_alt_m = 100

        def inject_converging_plane():
            # mirror of PlaneDAAAircraftCpaGate: 230 m east (outer band, beyond the 200 m
            # well-clear radius), but heading WEST (at the vehicle) at 40 m/s, matched
            # altitude -> a closing contact whose CPA falls inside well-clear = conflict.
            here = self.get_location()
            contact = self.offset_location_ne(here, 0, 230)
            self.mav.mav.adsb_vehicle_send(
                icao,
                int(contact.lat * 1e7),
                int(contact.lng * 1e7),
                mavutil.mavlink.ADSB_ALTITUDE_TYPE_PRESSURE_QNH,
                int(here.get_alt_m(AltFrame.ABSOLUTE) * 1000),           # matched altitude -> inside the vertical gate
                27000,                           # heading 270 deg = due west (toward the vehicle)
                4000,                            # 40 m/s horizontal velocity -> closing the range
                0,
                "CONVRG1".encode("ascii"),
                mavutil.mavlink.ADSB_EMITTER_TYPE_LIGHT,   # is_adsb_aircraft -> loiter path
                1, 65535, 1200,
            )

        self.start_flying_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 60),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 3000, 0, cruise_alt_m),
            (mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, 0),
        ])
        self.wait_current_waypoint(2, timeout=120)
        self.wait_text("Plane DAA", check_context=True, timeout=60)
        # settle at cruise before injecting: reach cruise, then let it level off, so the
        # loiter engages from steady flight rather than mid-climb.  A mid-climb engage
        # overshoots up past cruise and eats into the descend budget (the flaky case).
        self.wait_altitude(cruise_alt_m - 5, cruise_alt_m + 5, relative=True, timeout=120)
        self.delay_sim_time(8, reason="level off at cruise before the converging contact")

        # --- engage: a converging contact in the outer band must trigger the loiter
        #     (conflict via CPA/closing, not proximity - it is beyond well-clear).
        tstart = self.get_sim_time()
        while self.get_sim_time() - tstart < 45:
            inject_converging_plane()
            if self.mav.flightmode == "GUIDED":
                break
            self.wait_heartbeat()
        if self.mav.flightmode != "GUIDED":
            raise NotAchievedException(
                "did not engage loiter (GUIDED) for a converging crewed aircraft in the outer "
                "well-clear band - CPA gate should treat a closing contact as a conflict")
        engage_alt_m = self.get_altitude(relative=True)

        # --- descend: while the conflict persists the loiter-to-altitude path must
        #     drive the vehicle down toward DAA_AVD_ALT (40 m). Prove it sheds a clear
        #     vertical gap (>= 25 m below the engage altitude) - the manoeuvre that
        #     actually resolves a crewed-aircraft overflight.
        descend_floor_m = engage_alt_m - 25
        tstart = self.get_sim_time()
        descended = False
        while self.get_sim_time() - tstart < 90:
            inject_converging_plane()
            self.wait_heartbeat()
            if self.get_altitude(relative=True) < descend_floor_m:
                descended = True
                break
        if not descended:
            raise NotAchievedException(
                "loiter engaged but the vehicle did not descend toward DAA_AVD_ALT "
                "(still above %.0f m after 90 s; engaged at %.0f m)" % (descend_floor_m, engage_alt_m))

        # --- resume: stop injecting; the contact prunes (5 s) and the dwell expires,
        #     so the vehicle must cleanly return to AUTO and continue the mission.
        self.wait_mode("AUTO", timeout=30)
        self.disarm_vehicle(force=True)

    def PlaneDAAAlertClearsPerVolume(self):
        '''The NMAC and Loss of Well Clear alert states must each clear as the contact
        leaves THAT volume, not only when the contact disappears from the feed.

        alert_aircraft() used to clear both states in one place - the "aircraft_avoiding
        is nil" branch - so a contact that receded from a near miss into the well-clear
        band left NMAC latched, and the pilot was then told "Loss of Well Clear" on an
        improving situation with no "Near Miss CLEAR" in between.  A contact that receded
        further, outside well clear but still inside the detection volume, left BOTH
        latched indefinitely.

        A crewed aircraft (emitter LIGHT) is injected abeam of the vehicle and walked out
        through the two nested boundaries: 50 m (inside AVD_NMAC_XY), then 150 m (outside
        NMAC, inside AVD_WCLR_XY), then 400 m (outside well clear, still inside the
        AVD_WCLR_XY + DAA_MARGIN_CA detection volume, so it is still a live contact).
        Each step must produce its own clear message.  On the unfixed applet neither
        clear is ever sent.'''
        self.install_planedaa_scripts()

        self.set_parameters({
            "SCR_ENABLE": 1,
            "SCR_VM_I_COUNT": 1000000,
            "ADSB_TYPE": 1,     # MAVLink: ingest ADSB_VEHICLE with no ADS-B hardware
            "AVD_ENABLE": 1,
            "AVD_WCLR_XY": 200,
            "AVD_WCLR_Z": 50,
            "AVD_NMAC_XY": 100,
            "AVD_NMAC_Z": 30,
            "FENCE_ENABLE": 0,  # this test is about the aircraft alerts alone
        })

        self.context_collect('STATUSTEXT')
        self.reboot_sitl()
        self.wait_ready_to_arm()

        self.set_parameters({
            # detection reaches AVD_WCLR_XY + DAA_MARGIN_CA = 600 m, so the contact is
            # still tracked at the final 400 m step - which is the whole point: the old
            # code only cleared when the contact fell out of the feed entirely
            "DAA_MARGIN_CA": 400,
            "DAA_MARGIN_CA_Z": 30,
            "DAA_AVD_ALT": 0,   # no loiter-to-altitude: this test is about the alerts
        })

        icao = 0xA5A5AA
        label = "%06X" % icao

        # the contact is re-sent off the position stream rather than from a poll loop, and
        # sits abeam of the vehicle at whatever separation the current phase asks for, so
        # the geometry is exact no matter how the vehicle manoeuvres
        contact_offset_m = [50]

        def inject_contact(mav, m):
            if m.get_type() != 'GLOBAL_POSITION_INT':
                return
            here = Location.latlon_only(m.lat * 1e-7, m.lon * 1e-7)
            contact = self.offset_location_ne(here, 0, contact_offset_m[0])
            self.mav.mav.adsb_vehicle_send(
                icao,
                int(contact.lat * 1e7),
                int(contact.lng * 1e7),
                mavutil.mavlink.ADSB_ALTITUDE_TYPE_PRESSURE_QNH,
                m.alt,                                      # co-altitude, mm AMSL
                0, 0, 0,
                "GAJET07".encode("ascii"),
                mavutil.mavlink.ADSB_EMITTER_TYPE_LIGHT,    # crewed
                1, 65535, 1200,
            )

        def require_text(text, why, regex=False):
            try:
                self.wait_text(text, check_context=True, timeout=90, regex=regex)
            except AutoTestTimeoutException:
                raise NotAchievedException(why)

        self.start_flying_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 60),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 2600, 0, 80),
            (mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, 0),
        ])
        self.wait_current_waypoint(2, timeout=120)
        self.wait_text("Plane DAA", check_context=True, timeout=60)
        self.install_message_hook_context(inject_contact)

        # --- 50 m abeam: inside AVD_NMAC_XY, a near miss
        require_text("Near Miss", "a contact 50 m abeam inside AVD_NMAC_XY raised no near-miss alert")
        self.progress("near miss raised - backing the contact out of AVD_NMAC_XY")

        # --- 150 m abeam: outside NMAC, still inside AVD_WCLR_XY
        contact_offset_m[0] = 150
        require_text(
            "Near Miss CLEAR",
            "the contact left AVD_NMAC_XY (150 m abeam, NMAC is 100 m) but the near miss "
            "was never cleared: NMAC is still latched until the contact vanishes")
        require_text(
            "Loss of Well Clear",
            "the contact inside AVD_WCLR_XY raised no loss-of-well-clear alert")
        self.progress("near miss cleared while still inside well clear - backing further out")

        # --- 400 m abeam: outside well clear, still a live contact (detection is 600 m)
        contact_offset_m[0] = 400
        require_text(
            ".*%s Well Clear" % label,   # re.match is anchored; must not match "Loss of Well Clear"
            "the contact left AVD_WCLR_XY (400 m abeam, well clear is 200 m) but well "
            "clear was never restored: LoWC is still latched until the contact vanishes",
            regex=True)
        self.progress("well clear restored with the contact still being tracked")
        self.disarm_vehicle(force=True)

    def PlaneDAADroneCpaGate(self):
        '''The type-aware CPA standoff must let the drone bendy-ruler IGNORE a drone that is
        ahead on the path but clearly diverging.  A drone is injected ~150 m dead ahead moving
        directly away faster than the vehicle, so its closest approach stays well beyond the
        drone standoff (AVD_UAV_XY) and it is opening: no avoidance manoeuvre is needed.  The
        vehicle must reach the waypoint without ever announcing "AVOIDING" for the drone.  Fails
        on the pre-change code, whose conflict test used the (much larger) aircraft well-clear
        radius for every type, so it avoided the diverging drone.'''
        self.install_planedaa_scripts()
        self.set_parameters({
            "SCR_ENABLE": 1,
            "SCR_VM_I_COUNT": 1000000,
            "ADSB_TYPE": 1,     # MAVLink: ingest ADSB_VEHICLE with no ADS-B hardware
            "AVD_ENABLE": 1,
            "AVD_UAV_XY": 75,       # drone standoff (get_standoff for UNCREWED_AIRCRAFT)
            "AVD_UAV_Z": 50,        # generous so altitude never gates detection here
        })
        self.context_collect('STATUSTEXT')
        self.reboot_sitl()
        self.wait_ready_to_arm()
        self.set_parameters({
            "DAA_MARGIN_UAV": 10,
            "DAA_CPA_MIN": 2,
        })

        icao = 0xC3C3C3

        def inject_diverging_drone():
            here = self.get_location()
            # 150 m dead ahead (north, on the path), moving further north (away) at 40 m/s
            contact = self.offset_location_ne(here, 150, 0)
            self.mav.mav.adsb_vehicle_send(
                icao,
                int(contact.lat * 1e7),
                int(contact.lng * 1e7),
                mavutil.mavlink.ADSB_ALTITUDE_TYPE_PRESSURE_QNH,
                int(here.get_alt_m(AltFrame.ABSOLUTE) * 1000),
                0,                               # heading 0 = due north (directly away, ahead)
                4000,                            # 40 m/s -> opens faster than the ~18 m/s cruise
                0,
                "DIVDRN01".encode("ascii"),
                mavutil.mavlink.ADSB_EMITTER_TYPE_UAV,   # emitter 14 -> drone bendy-ruler path
                1, 65535, 1200,
            )

        self.start_flying_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 50),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 2000, 0, 80),
            (mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, 0),
        ])
        self.wait_current_waypoint(2, timeout=120)
        self.wait_text("Plane DAA", check_context=True, timeout=60)

        # Inject the diverging drone steadily for 25 s of simulated time.  The
        # cadence has to be paced in simulated time: each injection reports the
        # contact 150 m ahead of where the vehicle is now, so the gap only stays
        # open while the reports keep coming.  Let them lapse and the vehicle
        # closes on a position which is no longer being refreshed, the script
        # warns that the feed is stale and prunes the contact, and what it is
        # offered next is a contact it is closing on.  A receive which waits on
        # a STATUSTEXT paces the loop by wall clock instead - fine while the
        # vehicle is talking, but on a loaded machine the full timeout elapses,
        # which at this speedup is several seconds of simulated time.
        def avoiding_drone(text):
            return "AVOIDING" in text and "Drone" in text

        tstart = self.get_sim_time()
        last_injection = None
        while True:
            now = self.get_sim_time_cached()
            if now - tstart > 25:
                break
            if last_injection is None or now - last_injection >= 0.5:
                inject_diverging_drone()
                last_injection = now
            # any message keeps the cached simulated time moving; a short
            # timeout keeps the injections on schedule when none arrives
            m = self.mav.recv_match(blocking=True, timeout=0.1)
            if m is None or m.get_type() != 'STATUSTEXT':
                continue
            if avoiding_drone(m.text):
                raise NotAchievedException(
                    "avoided a diverging drone ('%s') - the type-aware CPA standoff should "
                    "have treated it as leaving" % m.text.strip())
        # the receive above is not the only reader of the link: get_location(),
        # inside the injection, waits for a GLOBAL_POSITION_INT and discards
        # what it sees on the way, so an announcement can arrive where the loop
        # cannot see it.  The collection started above catches those.
        for m in self.context_collection('STATUSTEXT'):
            if avoiding_drone(m.text):
                raise NotAchievedException(
                    "avoided a diverging drone ('%s') - the type-aware CPA standoff should "
                    "have treated it as leaving" % m.text.strip())
        self.disarm_vehicle(force=True)

    def PlaneDAATrapNoFalseFire(self):
        '''The trapped-failsafe (DAA_TRAP_ACT) must NOT fire during normal, successful
        avoidance.  An exclusion circle sits across the path to a reachable waypoint;
        the plane detours around it and reaches the waypoint.  With the failsafe
        enabled (RTL, which would be obvious if it wrongly fired), the detour must
        complete WITHOUT tripping the failsafe (no "TRAPPED", mission still runs).'''
        self.install_planedaa_scripts()
        self.set_parameters({
            "SCR_ENABLE": 1,
            "SCR_VM_I_COUNT": 1000000,
            "AVD_ENABLE": 1,
            "FENCE_ENABLE": 0,
            "FENCE_ACTION": 0,
            "FENCE_TYPE": 4,
        })
        home = self.home_position_as_location()
        excl = [(
            mavutil.mavlink.MAV_CMD_NAV_FENCE_CIRCLE_EXCLUSION,
            {"radius": 200, "loc": self.offset_location_ne(home, 1200, 0)},
        )]
        self.upload_fences_from_locations(excl)
        self.context_collect('STATUSTEXT')
        self.reboot_sitl()
        self.wait_ready_to_arm()
        self.set_parameter("DAA_MARGIN_FENCE", 100)
        self.set_parameter("DAA_TRAP_ACT", 1)   # RTL - obvious if it wrongly fired
        self.set_parameter("DAA_TRAP_S", 5)
        self.start_flying_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 50),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 2000, 0, 80),
            (mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, 0),
        ])
        self.wait_current_waypoint(2, timeout=120)
        self.do_fence_enable()
        self.wait_text("Plane DAA", check_context=True, timeout=60)
        # the normal detour must reach the waypoint without the failsafe firing
        self.wait_current_waypoint(3, timeout=400)
        if self.statustext_in_collections("TRAPPED") is not None:
            raise NotAchievedException("trapped-failsafe wrongly fired during normal avoidance")
        # the no-false-fire check above is done; disable the failsafe and the fence for
        # the return-home leg so the non-avoiding flaps.txt landing (which flies back
        # through the exclusion circle) doesn't correctly trip it and fight the landing
        self.set_parameter("DAA_TRAP_ACT", 0)
        self.do_fence_disable()
        self.fly_home_land_and_disarm()
        self.do_fence_disable()
        self.disarm_vehicle(force=True)

    def PlaneDAATrapCauseClassified(self):
        '''The trapped-failsafe must classify itself from what actually caused the
        compromise, not from whatever the bendy ruler happens to be closest to.

        daa_compromised_now() fires either on a fence breach or on a real aircraft inside
        the near-miss volume, but trap_update() used to decide "moving" vs "fence" from
        obstacle_avoiding - a different quantity entirely.  An aircraft near-miss could
        therefore be filed as a static fence trap, which is held until the pilot
        intervenes instead of auto-clearing after DAA_TRAP_CLR_S.

        The two are separated here by altitude: the contact is placed above AVD_WCLR_Z,
        so distance_to_obstacle() rejects it on the vertical band and the bendy ruler
        never sees it (obstacle_avoiding stays nil), but still inside AVD_NMAC_Z and
        within the find_aircraft() vertical lookahead of AVD_WCLR_Z + DAA_MARGIN_CA_Z, so
        it is a genuine near-miss.  No fences are loaded at all, so with the old code
        obstacle_avoiding is nil and the trap reports "(fence)"; the cause is an aircraft
        and it must report "(moving)".'''
        self.install_planedaa_scripts()

        self.set_parameters({
            "SCR_ENABLE": 1,
            "SCR_VM_I_COUNT": 1000000,
            "ADSB_TYPE": 1,      # MAVLink: ingest ADSB_VEHICLE with no ADS-B hardware
            "AVD_ENABLE": 1,
            "FENCE_ENABLE": 0,   # no fences: obstacle_avoiding must stay nil
            # horizontal: 100 m abeam is inside NMAC_XY and inside the find_aircraft
            # lookahead of WCLR_XY + DAA_MARGIN_CA (250 m)
            "AVD_WCLR_XY": 200,
            "AVD_NMAC_XY": 200,
            # vertical: 50 m up is ABOVE WCLR_Z (30, so the bendy ruler drops it) but
            # inside NMAC_Z (80) and inside WCLR_Z + DAA_MARGIN_CA_Z (90)
            "AVD_WCLR_Z": 30,
            "AVD_NMAC_Z": 80,
        })

        self.context_collect('STATUSTEXT')
        self.reboot_sitl()
        self.wait_ready_to_arm()

        self.set_parameters({
            "DAA_MARGIN_CA": 50,
            "DAA_MARGIN_CA_Z": 60,
            "DAA_AVD_ALT": 0,
            "DAA_TRAP_ACT": 1,    # RTL
            # Fire on the first near-miss cycle.  update() calls trap_update() before
            # DAA.avoid(), so a zero dwell means the trap is decided before the aircraft
            # loiter can start.  DAA_AVD_ALT=0 above already suppresses the loiter
            # entirely (it is only started if DAA_AVD_ALT > 0), so the zero dwell here is
            # belt-and-braces against the loiter's own mode change perturbing the trap.
            "DAA_TRAP_S": 0,
        })

        icao = 0xA5A5A7

        def inject_aircraft():
            here = self.get_location()
            contact = self.offset_location_ne(here, 0, 100)
            self.mav.mav.adsb_vehicle_send(
                icao,
                int(contact.lat * 1e7),
                int(contact.lng * 1e7),
                mavutil.mavlink.ADSB_ALTITUDE_TYPE_PRESSURE_QNH,
                int(here.get_alt_m(AltFrame.ABSOLUTE) * 1000 + 50 * 1000),
                0, 0, 0,
                "GAJET03".encode("ascii"),
                mavutil.mavlink.ADSB_EMITTER_TYPE_LIGHT,   # crewed -> find_aircraft path
                1, 65535, 1200,
            )

        self.start_flying_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 60),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 3000, 0, 80),
            (mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, 0),
        ])
        self.wait_current_waypoint(2, timeout=120)
        self.wait_text("Plane DAA", check_context=True, timeout=60)

        # hold the near-miss until the trap fires (DAA_TRAP_S = 5 s of sustained compromise)
        # Read the trap message out of the STATUSTEXT collection rather than off the wire.
        # A recv_match() loop interleaved with the injection drops messages, and a correctly
        # classified "(fence)" trap is STICKY, so it is announced exactly once and a single
        # missed sample looks identical to the trap never firing at all.
        tstart = self.get_sim_time()
        trapped_text = None
        while self.get_sim_time() - tstart < 90:
            inject_aircraft()
            self.wait_heartbeat()
            for st in self.context_collection('STATUSTEXT'):
                if "TRAPPED" in st.text:
                    trapped_text = st.text.strip()
                    break
            if trapped_text is not None:
                break
        self.set_parameter("DAA_TRAP_ACT", 0)   # stand the failsafe down before cleanup
        if trapped_text is None:
            raise NotAchievedException(
                "the trapped-failsafe never fired for a sustained aircraft near-miss")

        self.progress("trap message: %s" % trapped_text)
        if "(fence)" in trapped_text:
            raise NotAchievedException(
                "aircraft near-miss trap classified as a static fence trap (%s): the cause "
                "is being read from obstacle_avoiding rather than from the compromise"
                % trapped_text)
        if "(moving)" not in trapped_text:
            raise NotAchievedException("unexpected trap message: %s" % trapped_text)
        self.disarm_vehicle(force=True)

    def PlaneDAASmoothingSafety(self):
        """Production smoothing must reject blocked commands and retain safe anti-flip damping."""
        self.install_planedaa_scripts()
        module = self.installed_script_module_path("daacore.lua")
        with open(module) as f:
            content = f.read()
        anchor = "    self.configure          = configure\n"
        if content.count(anchor) != 1:
            raise NotAchievedException("DAA smoothing test seam changed")
        # Expose a test-only entry inside the installed instance. The production
        # smoothing, hysteresis and slew code run unchanged in the real Lua VM;
        # only the clearance oracle is controlled to exercise narrow boundaries.
        injection = '''    function self.test_smoothing()
        local saved_probe = probe_bearing
        local threat = {distance_m = 100, type = 1}
        local motion = {ttc = 1000, closing_speed = 1, cpa_miss = 200, pass_behind = 0}
        local function setup(last, side, hold, slew, paths)
            current_loc = Location()
            ground_course_deg = 0
            bendy_angle, bendy_ratio = 30, 1.5
            side_hold_s, slew_dps, slew_urg_s = hold, slew, 1
            committed_side_sign, side_flip_pending = side, false
            last_avoid_bearing_deg = last
            now_ms, moving_command.timestamp_ms = uint32_t(10000), uint32_t(9900)
            probe_bearing = function(bearing)
                local key = math.floor(wrap_360(bearing) * 100 + 0.5) / 100
                local path = assert(paths[key], "unexpected probe bearing " .. key)
                return path[1], bearing, path[2] and threat or nil
            end
        end
        local function check(raw, distance, expected, expected_distance, label)
            local bearing, clearance = refine_avoidance_bearing(0, raw, distance, motion, threat, Location())
            assert(math.abs(wrap_180(bearing - expected)) < 0.01, label .. ": wrong heading " .. bearing)
            assert(math.abs(clearance - expected_distance) < 0.01, label .. ": wrong clearance " .. clearance)
            last_avoid_bearing_deg = bearing
            now_ms = now_ms + uint32_t(100)
        end
        setup(60, 1, 5, 0, {[60] = {-20, true}, [300] = {100, false}})
        check(300, 100, 300, 100, "blocked held side")
        for i = 1, 20 do
            local raw = (i % 2 == 0) and 60 or 300
            check(raw, raw == 60 and -20 or 100, 300, 100, "safe replacement must not flip back")
        end
        setup(60, 1, 5, 0, {[60] = {20, false}, [300] = {100, false}})
        for i = 1, 20 do
            local raw = (i % 2 == 0) and 60 or 300
            check(raw, raw == 60 and 20 or 100, 60, 20, "safe side commitment")
        end
        setup(0, 0, 0, 20, {[0] = {-20, true}, [2] = {-10, true}, [90] = {100, false}})
        check(90, 100, 90, 100, "blocked slew intermediate")
        setup(0, 0, 0, 20, {[0] = {10, true}, [2] = {20, false}, [90] = {100, false}})
        check(90, 100, 2, 20, "safe slew remains limited")
        setup(0, 0, 0, 20, {[0] = {-20, true}, [2] = {10, true}, [90] = {100, false}})
        check(90, 100, 90, 100, "margin-blocked slew")
        setup(0, 0, 0, 20, {[0] = {-20, true}, [2] = {-10, true}, [90] = {10, true}})
        check(90, 10, 90, 10, "positive escape from violation")
        setup(0, 0, 0, 20, {[0] = {-20, true}, [90] = {-10, true}})
        check(90, -10, 0, -20, "no clear path must not claim clearance")
        probe_bearing = saved_probe
    end
'''
        with open(module, "w") as f:
            f.write(content.replace(anchor, injection + anchor))
        self.install_script_content("planedaa.lua", '''local function run()
    local core = require("daacore").new({
        obstacles = {OBSTACLE_TYPE = {}}, MAV_SEVERITY = {ERROR = 3},
    })
    local ok, err = pcall(core.test_smoothing)
    if not ok then
        gcs:send_text(0, tostring(err))
        return
    end
    gcs:send_text(6, "DAA smoothing tests passed")
end
return run, 1000
''')
        self.set_parameters({"SCR_ENABLE": 1, "SCR_VM_I_COUNT": 1000000, "AVD_ENABLE": 1})
        self.context_collect('STATUSTEXT')
        self.reboot_sitl()
        self.wait_text("DAA smoothing tests passed", check_context=True, timeout=60)

    def PlaneDAATrapResetsHung(self):
        """A moving-obstacle trap must not count its own diversion as hung avoidance."""
        for late in (False, True, "latched"):
            self.start_subtest("moving trap with HUNG latched" if late == "latched" else
                               "near-expired default HUNG timer" if late else "trap longer than HUNG timeout")
            self.context_push()
            self.install_planedaa_scripts()
            if late:
                # Exercise the default 60s/4s boundary deterministically. Seed an
                # almost-expired progress tracker, not the HUNG result, at trap entry.
                with open(self.installed_script_path("planedaa.lua")) as f:
                    content = f.read()
                anchor = "    local function trap_engage(mode_now, cause)\n"
                if content.count(anchor) != 1:
                    raise NotAchievedException("DAA trap timer injection point changed")
                injection = '''        if cause == "moving" then
            hung_best_m = math.max(0, current_loc:get_distance(navigation_target_loc) - 200)
            hung_target_loc = navigation_target_loc:copy()
            hung_since_ms = now_ms - uint32_t(58000)
            %s
            gcs:send_text(6, "DAA test HUNG timer primed")
        end
''' % ("hung_active = true" if late == "latched" else "-- not yet HUNG")
                self.install_script_content("planedaa.lua", content.replace(anchor, anchor + injection))
            self.set_parameters({
                "SCR_ENABLE": 1, "SCR_VM_I_COUNT": 1000000,
                "ADSB_TYPE": 1, "AVD_ENABLE": 1, "FENCE_ENABLE": 0,
                "FENCE_TYPE": 4, "FENCE_ACTION": 0,
                "AVD_WCLR_XY": 200, "AVD_WCLR_Z": 50,
                "AVD_NMAC_XY": 100, "AVD_NMAC_Z": 50,
            })
            self.upload_fences_from_locations([(
                mavutil.mavlink.MAV_CMD_NAV_FENCE_CIRCLE_EXCLUSION,
                {"radius": 300, "loc": self.offset_location_ne(self.home_position_as_location(), 1600, 0)},
            )])
            self.context_collect('STATUSTEXT')
            self.reboot_sitl()
            self.wait_ready_to_arm()
            self.set_parameters({
                "DAA_AVD_ALT": 0, "DAA_TRAP_ACT": 1, "DAA_TRAP_S": 0,
                "DAA_MARGIN_FENCE": 150, "DAA_LKAHD_M": 1000, "DAA_PLAN_M": 1000,
                "DAA_HUNG_ALRT_S": 60 if late else 10,
                "DAA_TRAP_CLR_S": 4 if late else 20,
            })
            self.start_flying_simple_relhome_mission([
                (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 80),
                (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 6000, 0, 80),
                (mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, 0),
            ])
            self.wait_current_waypoint(2, timeout=120)
            self.wait_text("Plane DAA", check_context=True, timeout=60)

            def inject_aircraft(distance):
                here = self.get_location()
                contact = self.offset_location_ne(here, 0, distance)
                self.mav.mav.adsb_vehicle_send(
                    0xA5A5B8, int(contact.lat * 1e7), int(contact.lng * 1e7),
                    mavutil.mavlink.ADSB_ALTITUDE_TYPE_PRESSURE_QNH,
                    int(here.get_alt_m(AltFrame.ABSOLUTE) * 1000),
                    0, 0, 0, b"HUNGRESET", mavutil.mavlink.ADSB_EMITTER_TYPE_LIGHT,
                    1, 65535, 1200,
                )

            self.do_fence_enable()
            self.wait_text("AVOIDING", check_context=True, timeout=120)
            tstart = self.get_sim_time()
            while self.get_sim_time() - tstart < 20:
                inject_aircraft(60)
                self.wait_heartbeat()
                if self.mav.flightmode == "RTL":
                    break
            else:
                raise NotAchievedException("moving-obstacle trap did not engage")
            # Move the same contact away immediately: even the 4s release case
            # must resume with a clear traffic picture, not wait for ADS-B ageing.
            inject_aircraft(3000)
            self.do_fence_disable()
            self.wait_text("TRAPPED (moving)", check_context=True, timeout=10)
            if late:
                self.wait_text("DAA test HUNG timer primed", check_context=True, timeout=10)
            self.wait_text("trap clear (moving)", check_context=True, timeout=40)
            self.wait_mode("AUTO", timeout=10)
            self.delay_sim_time(12, reason="verify moving-trap recovery does not re-trap as HUNG")
            if self.mav.flightmode != "AUTO":
                raise NotAchievedException("moving-trap recovery re-trapped into %s" % self.mav.flightmode)
            for text in ("HUNG: no progress", "TRAPPED (hung)", "HUNG clear"):
                if self.statustext_in_collections(text) is not None:
                    raise NotAchievedException("trap diversion incorrectly counted as hung: " + text)
            self.disarm_vehicle(force=True)
            self.context_pop()

    def PlaneDAATrapResumeDuringLoiter(self):
        '''A trapped-failsafe that fires and clears WHILE the aircraft loiter is active
        must not strand the mission in GUIDED.

        The aircraft loiter (daaltr.lua) treats any mode other than GUIDED as the pilot
        taking over, and drops its saved pre-loiter mode when that happens. It cached
        the mode once per cycle (get_vehicle_state(), read at the START of the cycle)
        rather than reading it live - so when the trap's own recovery (DAA_TRAP_CLR_S)
        restores GUIDED, the loiter's next update() in that same cycle still saw the
        stale pre-restore mode and misread the trap's OWN restore as a pilot mode
        change, dropping the state and leaving the AUTO mission stuck in GUIDED forever
        instead of eventually resuming.

        AVD_NMAC_XY/Z are widened so the same contact that engages the aircraft loiter
        also counts as a near-miss once it closes in further, firing the trap without a
        second contact. DAA_TRAP_S/CLR_S are both shortened for test speed; the contact
        is withdrawn before DAA_TRAP_CLR_S elapses so the trap resumes GUIDED into a
        clear sky and does not immediately re-trap.'''
        self._PlaneDAATrapResumeDuringLoiter()

    def PlaneDAATrapLoiterDropout(self):
        """An owned trap survives position/target dropout, but yields to pilot takeover."""
        for dropout in ("position", "target", "pilot takeover"):
            self.start_subtest("trapped loiter dropout: " + dropout)
            self.context_push()
            self._PlaneDAATrapResumeDuringLoiter(dropout)
            self.context_pop()

    def _PlaneDAATrapResumeDuringLoiter(self, dropout=None):
        self.install_planedaa_scripts()
        if dropout is not None:
            with open(self.installed_script_path("planedaa.lua")) as f:
                content = f.read()
            anchor = "    function DAA.get_vehicle_state(fetched_current_loc)\n"
            content = content.replace(anchor, "    local test_trap_dropout_cycle = nil\n" + anchor)
            anchor = "        current_loc = fetched_current_loc\n"
            injection = '''
        if test_trap_dropout_cycle == nil and trap_active and loiteralt.active and
            current_mode == trap_fs_mode then
            test_trap_dropout_cycle = 0
        end
        if test_trap_dropout_cycle ~= nil and test_trap_dropout_cycle < 4 then
            test_trap_dropout_cycle = test_trap_dropout_cycle + 1
            if test_trap_dropout_cycle <= 3 then
                %s
                %s
            else
                gcs:send_text(6, "DAA test trapped dropout ended")
            end
        end
''' % (
                "current_target_loc = nil" if dropout == "target" else "current_loc = nil",
                '''assert(vehicle:set_mode(PLANE_MODE.MANUAL))
                current_mode = vehicle:get_mode()''' if dropout == "pilot takeover" else "-- trap retains ownership")
            if content.count(anchor) != 1:
                raise NotAchievedException("DAA trapped dropout injection point changed")
            self.install_script_content("planedaa.lua", content.replace(anchor, anchor + injection))

        self.set_parameters({
            "SCR_ENABLE": 1,
            "SCR_VM_I_COUNT": 1000000,
            "ADSB_TYPE": 1,     # MAVLink: ingest ADSB_VEHICLE with no ADS-B hardware
            "AVD_ENABLE": 1,
            "FENCE_ENABLE": 0,
            "AVD_WCLR_XY": 300,
            "AVD_WCLR_Z": 50,
            "AVD_NMAC_XY": 100,
            "AVD_NMAC_Z": 50,
        })

        self.context_collect('STATUSTEXT')
        self.reboot_sitl()
        self.wait_ready_to_arm()

        self.set_parameters({
            "DAA_AVD_ALT": 50,     # required for the aircraft loiter (GUIDED) to engage
            "DAA_TRAP_ACT": 1,     # RTL
            "DAA_TRAP_S": 2,
            "DAA_TRAP_CLR_S": 3,
        })

        icao = 0xF000A4

        def inject_aircraft(distance_m):
            here = self.get_location()
            contact = self.offset_location_ne(here, 0, distance_m)
            self.mav.mav.adsb_vehicle_send(
                icao,
                int(contact.lat * 1e7),
                int(contact.lng * 1e7),
                mavutil.mavlink.ADSB_ALTITUDE_TYPE_PRESSURE_QNH,
                int(here.get_alt_m(AltFrame.ABSOLUTE) * 1000),
                0, 0, 0,
                "GAJET04".encode("ascii"),
                mavutil.mavlink.ADSB_EMITTER_TYPE_LIGHT,   # crewed -> find_aircraft/loiter path
                1, 65535, 1200,
            )

        self.start_flying_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 60),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 3000, 0, 80),
            (mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, 0),
        ])
        self.wait_current_waypoint(2, timeout=120)
        self.wait_text("Plane DAA", check_context=True, timeout=60)

        # --- engage the aircraft loiter (GUIDED) with the contact outside NMAC range
        tstart = self.get_sim_time()
        while self.get_sim_time() - tstart < 60:
            inject_aircraft(200)
            if self.mav.flightmode == "GUIDED":
                break
            self.wait_heartbeat()
        if self.mav.flightmode != "GUIDED":
            raise NotAchievedException("did not engage the aircraft loiter (GUIDED)")

        # --- close to inside NMAC range and hold until the trap fires (RTL)
        tstart = self.get_sim_time()
        while self.get_sim_time() - tstart < 30:
            inject_aircraft(60)
            pilot_takeover = dropout == "pilot takeover" and self.mav.flightmode == "MANUAL"
            if self.mav.flightmode == "RTL" or pilot_takeover:
                break
            self.wait_heartbeat()
        if self.mav.flightmode != "RTL" and not (dropout == "pilot takeover" and self.mav.flightmode == "MANUAL"):
            raise NotAchievedException("trapped-failsafe never fired for the near-miss contact")

        # --- withdraw the contact (stop injecting - AP_Avoidance prunes it after 5 s)
        #     so the trap's recovery resumes into a clear sky rather than immediately
        #     re-tripping, then wait past DAA_TRAP_CLR_S for the recovery to GUIDED and,
        #     since the contact is gone, the aircraft loiter's own release back to AUTO.
        if dropout is not None:
            self.wait_text("DAA test trapped dropout ended", check_context=True, timeout=30)
        if dropout == "pilot takeover":
            self.wait_mode("MANUAL", timeout=10)
            self.delay_sim_time(10, reason="verify the trap and loiter preserve pilot ownership")
            if self.mav.flightmode != "MANUAL":
                raise NotAchievedException("dropout recovery overrode pilot mode")
        else:
            self.wait_mode("AUTO", timeout=60)
        self.disarm_vehicle(force=True)

    def PlaneDAAHungTrapFires(self):
        '''Avoidance that is running but making no progress must be detected, alerted and
        trapped - and released again when the mission moves on.

        The trapped-failsafe only ever fired on a sustained fence breach or an aircraft
        near-miss.  A vehicle avoiding correctly - never breaching, no traffic anywhere -
        but unable to close on its waypoint slipped through entirely: it orbited until
        fuel ran out, or until it eventually clipped the fence it had been dodging and the
        autopilot's own FENCE_ACTION caught it.  Seen in flight on T2 Cruza log_77/83/84
        and Niska log_104, and reproduced in SITL.

        The geometry is log_77's: waypoint 2 sits just inside the fence standoff, where the
        mission pull and the fence push are irreconcilable.  A 300 m exclusion circle with
        DAA_MARGIN_FENCE=150 gives a 450 m keep-out; the waypoint is 350 m from the centre,
        so it is 100 m inside the standoff but still 50 m OUTSIDE the fence itself.  That
        matters: the vehicle is never boxed in and never has to breach anything, it simply
        stops at 450 m and can never close the last 100 m.  (A waypoint placed DEEP inside
        the keep-out is not a stall - the sweep runs out of clear headings, falls through to
        the best blocked one, flies in and arrives.)  WP_RADIUS is pinned small so waypoint
        acceptance cannot paper over the shortfall.

        DAA_HUNG_ALRT_S must notice, DAA_TRAP_ACT must fire with the cause reported as
        "hung", and advancing the mission to a reachable waypoint must release it - progress
        toward the target cannot be the release test, because the trap's own RTL retargets
        the vehicle to home and would read as instant progress.'''
        self._PlaneDAAHungTrapFires(alert_only=False)

    def PlaneDAAHungAlertClears(self):
        """An ordinary HUNG alert must still announce clearing when the mission advances."""
        self._PlaneDAAHungTrapFires(alert_only=True)

    def PlaneDAATrapStatusCancellation(self):
        """Pilot takeover and disabling the trap must clear its GCS status."""
        for cancel in ("MANUAL", "LOITER", "disabled"):
            self.start_subtest("trap cancellation: " + cancel)
            self.context_push()
            self._PlaneDAAHungTrapFires(alert_only=False, cancel=cancel)
            self.context_pop()

    def _PlaneDAAHungTrapFires(self, alert_only, cancel=None):
        self.install_planedaa_scripts()
        if cancel is not None:
            # Cancellation needs an active trap. Seed only the timer after
            # real avoidance starts so the normal code still raises HUNG
            # and enters RTL. The other callers exercise natural detection.
            with open(self.installed_script_path("planedaa.lua")) as f:
                content = f.read()
            declaration = "    local function hung_update()\n"
            progress_check = "        if hung_best_m == nil or range_m < (hung_best_m - progress_m) then\n"
            if content.count(declaration) != 1 or content.count(progress_check) != 1:
                raise NotAchievedException("DAA cancellation timer injection point changed")
            content = content.replace(declaration, "    local cancellation_timer_primed = false\n" + declaration)
            injection = '''        if not cancellation_timer_primed then
            cancellation_timer_primed = true
            hung_best_m = range_m
            hung_since_ms = now_ms - uint32_t(hung_alrt_s * 1000)
            gcs:send_text(6, "DAA cancellation timer primed")
        end
'''
            self.install_script_content("planedaa.lua", content.replace(progress_check, injection + progress_check))

        self.set_parameters({
            "SCR_ENABLE": 1,
            "SCR_VM_I_COUNT": 1000000,
            "AVD_ENABLE": 1,
            "FENCE_ENABLE": 0,  # enabled in flight so arming is unimpeded
            "FENCE_ACTION": 0,  # report only: the core must not rescue this, that is the point
            "FENCE_TYPE": 4,    # polygon/circle fences
        })

        home = self.home_position_as_location()
        excl_north_m = 1600
        excl_radius_m = 300
        margin_m = 150                          # keep-out = 450 m from the centre
        wp_from_centre_m = 350                  # 100 m inside the keep-out, 50 m outside the fence
        self.upload_fences_from_locations([(
            mavutil.mavlink.MAV_CMD_NAV_FENCE_CIRCLE_EXCLUSION,
            {"radius": excl_radius_m, "loc": self.offset_location_ne(home, excl_north_m, 0)},
        )])

        trap_status = {"seen": False, "holding": True, "value": None, "cleared_early": False}
        avoid_values = []

        def watch_trap_status(mav, message):
            if message.get_type() != 'NAMED_VALUE_STRING' or message.name != 'DAA-AVOID':
                return
            avoid_values.append(message.value)
            if message.value == "TRAPPED":
                trap_status["seen"] = True
            elif trap_status["seen"] and trap_status["holding"]:
                trap_status["cleared_early"] = True
            trap_status["value"] = message.value

        self.install_message_hook_context(watch_trap_status)
        self.context_collect('STATUSTEXT')
        self.reboot_sitl()
        self.wait_ready_to_arm()

        self.set_parameters({
            "WP_RADIUS": 20,
            "WP_MAX_RADIUS": 20,  # crossing the finish line outside this radius must not advance the mission
            "DAA_MARGIN_FENCE": margin_m,
            "DAA_HUNG_ALRT_S": 20,
            "DAA_TRAP_S": 0,  # latch the genuine HUNG event before the orbit geometry changes
            # RTL retargets this fixed-wing airframe to home during the trap.
            "DAA_TRAP_ACT": 0 if alert_only else 1,
            # The 100 m shortfall this test is built around (excl_radius/margin/
            # wp_from_centre above) was tuned against 1000 m probe/target-placement
            # distances - pin them explicitly rather than riding whatever DAA_LKAHD_M/
            # DAA_PLAN_M's shipping defaults are. A smaller DAA_PLAN_M in particular lets
            # the commanded avoidance target sit close enough to the real waypoint that
            # the mission reports it "skipped" without the vehicle ever truly closing the
            # standoff - collapsing the irreconcilable-geometry deadlock this test needs.
            "DAA_LKAHD_M": 1000,
            "DAA_PLAN_M": 1000,
        })

        # waypoint 2 sits inside the keep-out on the near side: approachable to 450 m from
        # the centre and no closer, so it can never be reached.  Waypoint 3 is well south of
        # the circle and reachable, for the release.
        self.start_flying_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 50),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, excl_north_m - wp_from_centre_m, 0, 80),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 400, 0, 80),
            (mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, 0),
        ])
        self.wait_current_waypoint(2, timeout=120)
        self.do_fence_enable()
        self.wait_text("Plane DAA", check_context=True, timeout=60)

        def require_text(text, why, timeout=120):
            try:
                self.wait_text(text, check_context=True, timeout=timeout)
            except AutoTestTimeoutException:
                raise NotAchievedException(why)

        if cancel is not None:
            require_text("DAA cancellation timer primed", "avoidance never started for trap cancellation", timeout=60)
        require_text(
            "HUNG: no progress",
            "avoidance orbited an unreachable waypoint without ever reporting it as hung",
            timeout=300)
        if alert_only:
            self.set_current_waypoint(3)
            require_text("HUNG clear", "ordinary HUNG recovery did not announce clearing", timeout=30)
            self.wait_mode("AUTO", timeout=10)
            if self.statustext_in_collections("TRAPPED") is not None:
                raise NotAchievedException("alert-only HUNG unexpectedly engaged the trap")
            self.do_fence_disable()
            self.disarm_vehicle(force=True)
            return
        self.progress("hung avoidance detected - the failsafe must follow")

        require_text(
            "TRAPPED (hung)",
            "the hung avoidance was alerted but never became a compromise: DAA_TRAP_ACT "
            "did not fire, so the vehicle is still orbiting",
            timeout=60)
        self.wait_mode("RTL", timeout=30)

        self.delay_sim_time(5, reason="verify TRAPPED status remains visible while RTL is held")
        if not trap_status["seen"]:
            raise NotAchievedException("GCS never received the TRAPPED named-string status")
        if trap_status["cleared_early"] or trap_status["value"] != "TRAPPED":
            raise NotAchievedException("GCS TRAPPED status cleared while the hung trap still held RTL")
        if self.statustext_in_collections("HUNG clear") is not None:
            raise NotAchievedException("HUNG clear announced while the hung trap still held RTL")
        trap_status["holding"] = False
        release_index = len(avoid_values)
        if cancel is not None:
            if cancel == "disabled":
                self.set_parameter("DAA_TRAP_ACT", 0)
                expected_mode = "RTL"
            else:
                self.change_mode(cancel)
                expected_mode = cancel
            self.delay_sim_time(7, reason="receive cancellation status after the parameter refresh")
            if "" not in avoid_values[release_index:]:
                raise NotAchievedException("GCS TRAPPED status was not cleared on " + cancel)
            if "TRAPPED" in avoid_values[release_index:]:
                raise NotAchievedException("trap re-engaged after " + cancel)
            if self.mav.flightmode != expected_mode:
                raise NotAchievedException("trap cancellation overrode the current mode")
            self.do_fence_disable()
            self.disarm_vehicle(force=True)
            return
        # the pilot advances the mission past the unreachable waypoint: the geometry that
        # hung the vehicle is no longer what it is being asked to fly, so the trap must let go
        self.set_current_waypoint(3)
        require_text(
            "trap clear (mission moved)",
            "the mission was advanced to a reachable waypoint but the hung trap held on",
            timeout=60)
        self.wait_mode("AUTO", timeout=30)
        self.delay_sim_time(1, reason="receive the trap-release named-string status")
        if "" not in avoid_values[release_index:]:
            raise NotAchievedException("GCS TRAPPED status was not cleared on release")
        self.progress("hung trap released after the mission moved on")

        self.set_parameter("DAA_TRAP_ACT", 0)   # stand the failsafe down before cleanup
        self.do_fence_disable()
        self.disarm_vehicle(force=True)

    def PlaneDAADisableRevertsTarget(self):
        '''planedaa steers by hijacking the vehicle's active navigation target in
        place (vehicle:update_target_location), which also works in RTL.  If the
        pilot switches DAA off (RC aux function 308) while it is mid-avoidance, the
        hijacked target must be reverted to the real navigation target - otherwise
        the vehicle keeps flying to a now-stale avoidance waypoint.  This reproduces
        a field incident: RTL was commanded while DAA was avoiding an exclusion
        circle, DAA was then switched off, and the plane flew straight past home to
        the stale avoidance point instead of returning home.

        An exclusion circle sits on the return path between an outbound waypoint and
        home.  The plane flies out past the circle, is put into RTL, re-encounters
        the circle on the way back so DAA starts avoiding, and DAA is then switched
        off.  With the fix the plane reverts to the home target and returns home;
        without it the plane never reaches home.'''
        self.install_planedaa_scripts()
        self.set_parameters({
            "SCR_ENABLE": 1,
            "SCR_VM_I_COUNT": 1000000,
            "AVD_ENABLE": 1,
            "FENCE_ENABLE": 0,   # enabled in-flight so arming is unimpeded
            "FENCE_ACTION": 0,   # report only - a fence-triggered RTL must not confuse the test
            "FENCE_TYPE": 4,     # polygon/circle fences
            "RC7_OPTION": 308,   # DAA on/off aux switch (DAA_ACT_FN); low = on, high = off
            "RTL_RADIUS": 60,    # tight, predictable home loiter for the distance assertions
        })

        home = self.home_position_as_location()
        # exclusion circle on the home<->waypoint line, so it is crossed on the way
        # out and again on the RTL return leg.
        excl = [(
            mavutil.mavlink.MAV_CMD_NAV_FENCE_CIRCLE_EXCLUSION,
            {"radius": 200, "loc": self.offset_location_ne(home, 1000, 0)},
        )]
        self.upload_fences_from_locations(excl)
        self.context_collect('STATUSTEXT')
        self.reboot_sitl()
        self.wait_ready_to_arm()
        self.set_parameter("DAA_MARGIN_FENCE", 100)
        # hold the DAA switch low so it stays enabled (a mid/high switch at boot
        # would toggle it off on the first loop).
        self.set_rc(7, 1000)

        self.start_flying_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 50),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 1500, 0, 80),
            (mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, 0),
        ])

        # enable the fence once takeoff is complete; during the takeoff climb the
        # plane tracks the runway heading and cannot dodge.
        self.wait_current_waypoint(2, timeout=120)
        self.do_fence_enable()
        self.wait_text("Plane DAA", check_context=True, timeout=60)

        # fly out beyond the exclusion circle (centre 1000 m, radius 200 m) so the
        # RTL return leg re-encounters it.
        self.wait_distance_to_home(1300, 100000, timeout=300)

        # return home: the direct path back crosses the exclusion circle, so DAA
        # starts avoiding and hijacks the RTL-to-home target.
        self.change_mode("RTL")
        self.wait_text("AVOIDING", check_context=True, timeout=90)

        # switch DAA off mid-avoidance (the field-incident trigger).
        self.set_rc(7, 2000)

        # the fix reverts the hijacked target; confirm the revert fired and that
        # the plane actually returns home rather than flying on to the stale point.
        self.wait_text("avoidance cleared", check_context=True, timeout=30)
        self.wait_distance_to_home(0, 150, timeout=200)

        # and that it stays at home (loitering), not merely clipping past it.
        self.delay_sim_time(30, reason="confirm the plane holds at home, not flies past")
        dist = self.distance_to_home(use_cached_home=True)
        if dist > 250:
            raise NotAchievedException(
                "plane did not hold at home after DAA disable: %.0f m away" % dist)
        self.do_fence_disable()
        self.disarm_vehicle(force=True)

    def PlaneDAADisableDuringLoiter(self):
        '''Switching DAA off during an aircraft avoidance loiter must hand the vehicle
        back to the mode it was flying before.

        The crewed-aircraft response is a loiter-to-altitude, which hijacks the flight
        MODE - loiteralt.start() commands GUIDED and the loiter point directly rather
        than going through set_avoid_location() - so daa_target_loc stays nil.
        DAA.clear_avoidance() used to return immediately on that nil, and nothing else
        could stop the loiter either, because loiteralt.update() is only reached from
        do_loitering(), which runs only while DAA.isactive().  Switching DAA off
        mid-loiter therefore left the plane circling in GUIDED indefinitely.

        This is the same defect PlaneDAADisableRevertsTarget covers for the
        target-hijack path; only the loiter path was left uncovered.

        The contact keeps being injected after the switch is thrown, so a release
        caused by the contact pruning cannot pass this test by accident.'''
        self.install_planedaa_scripts()

        self.set_parameters({
            "SCR_ENABLE": 1,
            "SCR_VM_I_COUNT": 1000000,
            "ADSB_TYPE": 1,     # MAVLink: ingest ADSB_VEHICLE with no ADS-B hardware
            "AVD_ENABLE": 1,    # required for AP_Avoidance to pull ADSB samples
            "AVD_WCLR_XY": 200,
            "AVD_WCLR_Z": 50,
            "RC7_OPTION": 308,  # DAA on/off aux switch (DAA_ACT_FN); low = on, high = off
        })

        self.context_collect('STATUSTEXT')
        self.reboot_sitl()
        self.wait_ready_to_arm()

        # DAA_ scripting params only exist once planedaa.lua has added its table
        self.set_parameters({
            "DAA_MARGIN_CA": 50,
            "DAA_MARGIN_CA_Z": 30,
            "DAA_AVD_ALT": 50,
        })

        # drive the aux switch LOW = DAA on.  An unset channel does not read as low, and
        # the script disables DAA for any switch position at or above the middle, so
        # without this DAA is off from boot and the loiter never engages.
        self.set_rc(7, 1000)

        icao = 0xA5A5A6

        def inject_aircraft():
            # 120 m abeam: inside the 250 m detection distance, beyond DAA_MARGIN_CA
            here = self.get_location()
            contact = self.offset_location_ne(here, 0, 120)
            self.mav.mav.adsb_vehicle_send(
                icao,
                int(contact.lat * 1e7),
                int(contact.lng * 1e7),
                mavutil.mavlink.ADSB_ALTITUDE_TYPE_PRESSURE_QNH,
                int(here.get_alt_m(AltFrame.ABSOLUTE) * 1000 + 60 * 1000),
                0,      # heading cdeg
                0,      # horizontal velocity cm/s (stationary)
                0,      # vertical velocity cm/s
                "GAJET02".encode("ascii"),
                mavutil.mavlink.ADSB_EMITTER_TYPE_LIGHT,   # is_adsb_aircraft -> loiter path
                1,      # time since last communication
                65535,  # flags
                1200,   # squawk
            )

        self.start_flying_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 60),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 3000, 0, 80),
            (mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, 0),
        ])
        self.wait_current_waypoint(2, timeout=120)
        self.wait_text("Plane DAA", check_context=True, timeout=60)

        # --- engage the loiter: the vehicle must be in GUIDED, having come from AUTO
        tstart = self.get_sim_time()
        while self.get_sim_time() - tstart < 60:
            inject_aircraft()
            if self.mav.flightmode == "GUIDED":
                break
            self.wait_heartbeat()
        if self.mav.flightmode != "GUIDED":
            raise NotAchievedException("did not engage the aircraft loiter (GUIDED)")

        # --- switch DAA off while the loiter is running, and keep the contact alive
        self.set_rc(7, 2000)

        tstart = self.get_sim_time()
        released = False
        while self.get_sim_time() - tstart < 30:
            inject_aircraft()          # deliberately keep the threat present
            self.wait_heartbeat()
            if self.mav.flightmode == "AUTO":
                released = True
                break
        if not released:
            raise NotAchievedException(
                "DAA was switched off during an aircraft loiter but the vehicle stayed "
                "in %s: the loiter was never stopped and the saved mode never restored"
                % self.mav.flightmode)

        # --- and it must stay handed back, not re-engage with DAA off
        tstart = self.get_sim_time()
        while self.get_sim_time() - tstart < 15:
            inject_aircraft()
            self.wait_heartbeat()
            if self.mav.flightmode != "AUTO":
                raise NotAchievedException(
                    "re-entered %s with DAA switched off" % self.mav.flightmode)
        self.disarm_vehicle(force=True)

    def PlaneDAABreachScopedToFenceType(self):
        '''A breached fence must not mask every other obstacle.

        find_threats() returns the single closest obstacle, and a breached fence reports a
        large NEGATIVE clearance, so while any fence was breached it won that comparison
        every cycle and nothing else - another fence, or traffic - could be returned at
        all.  planedaa then had to drop it (inside an exclusion, or outside an inclusion,
        every route reads as blocked and the bendy ruler would trap the plane trying to get
        back), which left the applet completely blind for as long as the breach lasted.
        The fix skips the breached fence CATEGORIES inside find_threats() so the next real
        obstacle surfaces instead.

        Geometry: a 300 m home inclusion circle (AC_FENCE_TYPE_CIRCLE) and an exclusion
        circle sitting on the leg 1400 m north (AC_FENCE_TYPE_POLYGON - every polyfence
        item breaches under that bit).  The fence is enabled only once the plane is already
        well outside the home circle, so the CIRCLE bit is set for the whole run and never
        clears.  Standing the home circle down is correct - it is the breached one - but
        the exclusion circle is a different category and must still be avoided.

        Asserted physically as well as by message: the plane must never come within the
        exclusion radius.  Before the fix it flies straight through the centre.'''
        self.install_planedaa_scripts()

        home_radius_m = 300
        excl_north_m = 1400
        excl_radius_m = 250

        self.set_parameters({
            "SCR_ENABLE": 1,
            "SCR_VM_I_COUNT": 1000000,
            "AVD_ENABLE": 1,
            "FENCE_ENABLE": 0,      # enabled in flight, once we are outside the home circle
            "FENCE_TYPE": 6,        # 2 home circle | 4 polyfence
            "FENCE_ACTION": 0,      # report only - the home-circle breach is the point
            "FENCE_RADIUS": home_radius_m,
        })

        home = self.home_position_as_location()
        excl_centre = self.offset_location_ne(home, excl_north_m, 0)
        self.upload_fences_from_locations([(
            mavutil.mavlink.MAV_CMD_NAV_FENCE_CIRCLE_EXCLUSION,
            {"radius": excl_radius_m, "loc": excl_centre},
        )])

        # collect before reboot so the script's start-up announcement is captured
        self.context_collect('STATUSTEXT')
        self.reboot_sitl()
        self.wait_ready_to_arm()
        self.set_parameters({
            "DAA_MARGIN_FENCE": 100,
            # This test is about find_threats()'s breach-scoping, not the trapped
            # failsafe - the home-circle breach is deliberately sustained for the whole
            # run, which the trap would otherwise treat as a compromise and RTL for.
            "DAA_TRAP_ACT": 0,
        })

        self.start_flying_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 80),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 2600, 0, 80),
            (mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, 0),
        ])

        # only enable the fence once the home circle is already behind us, so DAA is
        # never asked to keep us inside it and the breach persists for the whole run.
        self.wait_distance_to_home(home_radius_m + 200, 100000, timeout=180)
        self.do_fence_enable()
        self.wait_text("Plane DAA", check_context=True, timeout=60)

        if self.get_distance(home, self.get_location()) < home_radius_m:
            raise NotAchievedException("inside the home circle: it is not breached")

        # record the closest approach to the exclusion circle passively, off the position
        # stream, rather than polling for position while we wait
        closest = [1e9]

        def watch_closest(mav, m):
            if m.get_type() != 'GLOBAL_POSITION_INT':
                return
            here = Location.latlon_only(m.lat * 1e-7, m.lon * 1e-7)
            closest[0] = min(closest[0], self.get_distance(excl_centre, here))

        self.install_message_hook_context(watch_closest)

        # fly the leg out past the exclusion circle
        self.wait_distance_to_home(excl_north_m + excl_radius_m + 300, 100000, timeout=400)

        closest_m = closest[0]
        self.progress("closest approach to the exclusion centre: %.0f m (radius %u m)"
                      % (closest_m, excl_radius_m))

        if closest_m < excl_radius_m:
            raise NotAchievedException(
                "flew inside the exclusion circle (closest %.0f m, radius %u m): the home "
                "circle breach stood down avoidance of an unbreached fence"
                % (closest_m, excl_radius_m))

        if self.statustext_in_collections("AVOIDING: Excl. Circle") is None:
            raise NotAchievedException(
                "no 'AVOIDING: Excl. Circle' report: the exclusion fence was never "
                "avoided while the home circle was breached")

        self.do_fence_disable()
        self.disarm_vehicle(force=True)

    def PlaneDAAFenceInclusionUnion(self):
        '''With FENCE_OPTIONS INCLUSION_UNION (bit 1) set, being inside any ONE inclusion
        area is legal, so DAA must not treat the areas it is legitimately outside as
        blocking fences.

        The scripted distance helpers took the minimum signed clearance across every
        inclusion area, which is right for the default intersection semantics but exactly
        wrong for a union: with two disjoint areas the one the vehicle is not required to
        be inside reports a large negative clearance and the bendy ruler tries to avoid
        it.  Nothing downstream corrects that, because AC_Fence evaluates the union
        properly and so reports no breach - which means the applet's breach-escape (which
        drops all fence avoidance while breached) never engages either.

        Two disjoint inclusion circles are loaded, the vehicle flies well inside the
        first, and no avoidance may occur at all.'''
        self.install_planedaa_scripts()

        self.set_parameters({
            "SCR_ENABLE": 1,
            "SCR_VM_I_COUNT": 1000000,
            "AVD_ENABLE": 1,
            "FENCE_ENABLE": 0,   # enabled in flight so arming is unimpeded
            "FENCE_ACTION": 0,   # report only - a breach must not RTL
            "FENCE_TYPE": 4,     # polygon/circle polyfences (a circle is a polygon here)
            "FENCE_OPTIONS": 2,  # INCLUSION_UNION: inside ANY inclusion area is legal
        })

        home = self.home_position_as_location()
        # the flown area: large enough that the step-1 lookahead never reaches its
        # boundary, so this circle itself is never a legitimate obstacle
        near_circle = (mavutil.mavlink.MAV_CMD_NAV_FENCE_CIRCLE_INCLUSION,
                       {"radius": 3000, "loc": home})
        # a second, entirely disjoint inclusion area 8 km north (3000 + 500 << 8000).
        # Under union semantics the vehicle is perfectly legal ignoring this one.
        far_circle = (mavutil.mavlink.MAV_CMD_NAV_FENCE_CIRCLE_INCLUSION,
                      {"radius": 500, "loc": self.offset_location_ne(home, 8000, 0)})
        self.upload_fences_from_locations([near_circle, far_circle])

        self.context_collect('STATUSTEXT')
        self.reboot_sitl()
        self.wait_ready_to_arm()
        self.set_parameter("DAA_MARGIN_FENCE", 100)

        self.start_flying_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 50),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 500, 0, 80),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 500, 500, 80),
            (mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, 0),
        ])
        self.wait_current_waypoint(2, timeout=120)
        self.do_fence_enable()
        self.wait_text("Plane DAA", check_context=True, timeout=60)

        # AC_Fence must agree the union is satisfied; if it reported a breach the applet
        # would drop fence avoidance wholesale and this test would pass for free.
        if self.statustext_in_collections("fence breached") is not None:
            raise NotAchievedException(
                "AC_Fence reported a breach while inside one of two union inclusion areas")

        # fly the legs; nothing here is a real obstacle, so any avoidance is the bug
        tstart = self.get_sim_time()
        while self.get_sim_time() - tstart < 120:
            m = self.mav.recv_match(type='STATUSTEXT', blocking=True, timeout=1)
            if m is not None and "AVOIDING" in m.text:
                raise NotAchievedException(
                    "avoided a fence while legally inside a union inclusion area: %s"
                    % m.text.strip())
            if self.current_waypoint() >= 4:
                break

        if self.statustext_in_collections("fence breached") is not None:
            raise NotAchievedException("fence breached during the union flight")
        self.do_fence_disable()
        self.disarm_vehicle(force=True)

    def PlaneDAAFenceAvoidanceWind(self):
        '''planedaa wind-scaled fence margin.  In wind, DAA_WIND_MARG widens the
        commanded standoff from a fence (by DAA_WIND_MARG metres per m/s of wind above
        DAA_WIND_MIN) so the controller has buffer to absorb cross-track drift and is
        less likely to be blown across the boundary.

        Self-contained A/B, same crosswind scenario flown twice.  The control arm sets
        DAA_WIND_MARG=0 (feature off) and skirts the exclusion circle at the baseline
        standoff; the treatment arm sets DAA_WIND_MARG>0 and must keep a measurably
        larger standoff.  Both fly in the same wind, so only the wind-scaled margin
        differs - a regression that drops the extra margin makes the standoffs equal and
        fails the test.  (SITL tracks ground course cleanly, so this verifies the
        commanded standoff grows; the breach-prevention benefit is on real hardware.)'''
        self.install_planedaa_scripts()

        self.set_parameters({
            "SCR_ENABLE": 1,
            "SCR_VM_I_COUNT": 1000000,
            "AVD_ENABLE": 1,
            "FENCE_ENABLE": 0,     # enabled in-flight so arming is unimpeded
            "FENCE_TYPE": 4,       # polyfence (circle exclusion)
            "FENCE_ACTION": 0,     # report only
        })

        home = self.home_position_as_location()
        # exclusion circle across the track; the detour standoff (closest approach to the
        # centre) is what we measure, so the side taken does not matter.
        excl_radius = 250
        base_margin = 50
        circle_centre = self.offset_location_ne(home, 1200, 0)
        self.upload_fences_from_locations([(
            mavutil.mavlink.MAV_CMD_NAV_FENCE_CIRCLE_EXCLUSION,
            {"radius": excl_radius, "loc": circle_centre},
        )])

        def fly_one_arm(wind_marg, label):
            self.context_push()
            self.context_collect('STATUSTEXT')
            reached = False
            min_dist_m = 1.0e9
            self.reboot_sitl()
            self.wait_ready_to_arm()
            self.set_parameters({
                "SIM_WIND_TURB": 0,
                "SIM_WIND_SPD": 11,
                "SIM_WIND_DIR": 90,
                "DAA_MARGIN_FENCE": base_margin,
                "DAA_WIND_MARG": wind_marg,
            })
            self.start_flying_simple_relhome_mission([
                (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 50),
                (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 2000, 0, 80),
                (mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, 0),
            ])

            # enable the fence once takeoff is complete; during the climb the
            # plane tracks the runway heading and cannot dodge.
            self.wait_current_waypoint(2, timeout=120)
            self.do_fence_enable()
            self.wait_text("Plane DAA", check_context=True, timeout=60)

            # fly the leg past the fence, tracking the closest approach to the
            # exclusion-circle centre (the achieved standoff).
            tstart = self.get_sim_time()
            while self.get_sim_time() - tstart < 400:
                self.mav.recv_match(type='GLOBAL_POSITION_INT',
                                    blocking=True, timeout=2)
                here = self.get_location()
                d = self.get_distance(circle_centre, here)
                if d < min_dist_m:
                    min_dist_m = d
                if self.mav.waypoint_current() >= 3:
                    reached = True
                    break
            self.do_fence_disable()
            self.disarm_vehicle(force=True)
            self.context_pop()
            self.progress(
                "WIND ARM %s: DAA_WIND_MARG=%g standoff=%.0fm reached_wp=%s" %
                (label, wind_marg, min_dist_m, reached))
            return min_dist_m, reached

        # Control: wind-scaled margin off -> baseline standoff (~ radius + base_margin).
        ctl_dist, _ = fly_one_arm(0, "control(no-wind-margin)")
        # Treatment: wind-scaled margin on -> measurably larger standoff.
        trt_dist, trt_reached = fly_one_arm(10, "treatment(wind-margin)")

        if not trt_reached:
            raise NotAchievedException("treatment arm did not reach the waypoint")
        # the wind-scaled term at ~10 m/s wind adds 10*(wind-2) ~= 80 m of standoff, but
        # fence-path persistence (hold a committed bearing while genuinely clear rather
        # than continuously re-optimizing towards it) means the achieved standoff no
        # longer tracks the full margin - measured ~30 m wider in practice, still safely
        # outside the keep-out.  Require a clear, still-conservative increase over the
        # control baseline, but sized to what persistence actually leaves measurable.
        min_increase = 25
        if trt_dist < ctl_dist + min_increase:
            raise NotAchievedException(
                "wind-scaled margin did not widen the standoff enough: control %.0fm, "
                "treatment %.0fm (needed >= control + %dm)"
                % (ctl_dist, trt_dist, min_increase))

    def PlaneDAAFenceDriftReversal(self):
        '''Regression guard for a tight-margin repeated fence encounter.

        resist_fence_bearing_change() lets a SAME-direction refinement through every
        cycle unresisted (deliberately - that is what fixed an earlier 16-23s
        straight-past-the-fence regression, see the function's own comment). Nothing
        bounds how far that creep can walk clearance down before a reversal becomes
        unavoidable: confirmed live 2026-09-04 (log 00000175.BIN) on a repeating
        racetrack around a single exclusion circle - several clean laps, then the
        committed bearing eroded from a few metres of clearance to a breach in under a
        second as it finally ran out of room on one side and the reversal needed to
        escape could not complete in time.

        This flies a racetrack (DO_JUMP) around one exclusion circle at
        DAA_MARGIN_FENCE=0 (the real turn-radius fallback, a thin margin - little room
        to erode before the physical boundary itself is breached), close enough to
        force a genuine detour every lap without making the geometry an
        unreachable-waypoint/boxed-in scenario like PlaneDAAHungTrapFires.  It does NOT
        reproduce the field breach on demand: several tuned geometries (a direct
        crossing, a tangent flyby, added SIM_WIND_TURB to break the lap-to-lap
        determinism a clean synthetic racetrack otherwise has) all settled to a stable,
        safe minimum clearance every lap rather than eroding, on both the fixed and
        unfixed code - the field failure likely depends on real flight variability
        (wind, VTOL transition dynamics, or state built up over genuinely non-identical
        laps) that this cannot cheaply recreate.  Kept as a real, if not
        bug-discriminating, safety margin check; retune the geometry (or replace this
        with a direct assertion on DAAD.HdgB/DstB from a captured dataflash log) if a
        reproduction is found later. FENCE_ACTION=0 (report only) so a breach fails the
        test outright rather than being masked by the core's own RTL recovery.'''
        self.install_planedaa_scripts()

        self.set_parameters({
            "SCR_ENABLE": 1,
            "SCR_VM_I_COUNT": 1000000,
            "AVD_ENABLE": 1,
            "FENCE_ENABLE": 0,      # enabled in-flight so arming is unimpeded
            "FENCE_TYPE": 4,        # polyfence (circle exclusion)
            "FENCE_ACTION": 0,      # report only - a breach must fail the test, not RTL
            "ROLL_LIMIT_DEG": 65,
            "AIRSPEED_CRUISE": 25,
            # light turbulence, matching the field flight (log 00000175.BIN) - included
            # for parity with the params that actually reproduced the breach, though on
            # its own it was not enough to break this test's lap-to-lap determinism (see
            # the docstring above):
            "SIM_WIND_SPD": 0,
            "SIM_WIND_TURB": 2,
            # ArduPlane's own default - "rate limit disabled" - the actual case the
            # roll-rate fallback must cover:
            "RLL2SRV_RMAX": 0,
            "RLL2SRV_TCONST": 0.5,
        })

        home = self.home_position_as_location()
        # exclusion circle centred on the WP2->WP3 leg (both waypoints comfortably
        # outside it - this is a detour, not an unreachable-waypoint/boxed-in scenario
        # like PlaneDAAHungTrapFires): the leg's direct line runs straight through the
        # circle, forcing a genuine detour every lap, thin enough at DAA_MARGIN_FENCE=0
        # (the real turn-radius fallback, below) to hug the boundary closely without
        # making the encounter geometrically impossible.
        self.upload_fences_from_locations([(
            mavutil.mavlink.MAV_CMD_NAV_FENCE_CIRCLE_EXCLUSION,
            {"radius": 150, "loc": self.offset_location_ne(home, 520, 250)},
        )])

        # collect before reboot so the script's start-up announcement is captured
        self.context_collect('STATUSTEXT')
        self.reboot_sitl()
        self.wait_ready_to_arm()

        # DAA_ params only register once the script has loaded post-boot.
        self.set_parameters({
            # real turn-radius fallback - the thin margin that actually reproduced this
            # in the field:
            "DAA_MARGIN_FENCE": 0,
            "DAA_PLAN_M": 200,
            "DAA_LKAHD_M": 500,
        })

        self.start_flying_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 60),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 700, 0, 80),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 700, 500, 80),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 300, 500, 80),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 300, 0, 80),
            self.create_MISSION_ITEM_INT(
                mavutil.mavlink.MAV_CMD_DO_JUMP,
                p1=2,   # jump back to the first racetrack leg
                p2=20,  # plenty of laps for the timeout below
            ),
        ])

        # enabled once the climb is done; during takeoff the plane tracks the runway
        # heading and cannot dodge.
        self.wait_current_waypoint(2, timeout=120)
        self.do_fence_enable()
        self.wait_text("Plane DAA", check_context=True, timeout=60)

        self.delay_sim_time(120, reason="run the racetrack past the circle several laps")

        if self.statustext_in_collections("fence breached") is not None:
            raise NotAchievedException("Fence breached on the racetrack")

        self.do_fence_disable()
        self.disarm_vehicle(force=True)

    def PlaneDAAFenceAltitude(self):
        '''planedaa must avoid the altitude fences FENCE_ALT_MAX (FENCE_TYPE
        bit 0) and FENCE_ALT_MIN (FENCE_TYPE bit 3) in the above-home frame.
        Altitude is a vertical problem that does not fit the horizontal bendy
        ruler, so it is handled by a separate clamp-and-continue path: the
        plane keeps tracking the waypoint horizontally but levels off inside a
        DAA_MARGIN_ALT buffer and must never breach.  Each scenario commands a
        waypoint altitude on the far side of the limit, so the mission alone
        would breach it.  With FENCE_ACTION=0 (report only) any "fence breached"
        statustext fails the test, so a non-breach over a sustained hold proves
        the clamp works.'''
        self._PlaneDAAFenceAltitude(terrain=False)

    def PlaneDAAFenceAltitudeTerrain(self):
        '''As PlaneDAAFenceAltitude but with FENCE_ALT_MAX_TP/FENCE_ALT_MIN_TP=3
        (above-terrain frame).  This exercises the script's altitude clamp in
        the terrain frame: detect_altitude_fence()/clamp_alt_to_fence() read and
        clamp altitude AGL via get_alt_m(TERRAIN) using the frame returned by
        get_safe_alt_max()/get_safe_alt_min().  Terrain is served by
        install_terrain_handlers_context() and the band is checked against
        TERRAIN_REPORT.current_height (AGL), so it holds regardless of the
        terrain offset from home.'''
        self._PlaneDAAFenceAltitude(terrain=True)

    def PlaneDAASecondLegLookahead(self):
        '''planedaa's bendy-ruler second step must look beyond step 1 and be able to
        reject a heading that leads into a dead end.

        Step 1 covers 0 -> DAA_LKAHD_M ahead of the aircraft; step 2 continues from the
        end of step 1 for a further 2 x DAA_LKAHD_M, probing straight and +/-45 degrees.
        As upstream AP_OABendyRuler does, a heading is only rejected when ALL THREE of
        those continuations are blocked - a lone obstacle in open country always leaves
        a dogleg, so it is handled by step 1 instead.  This test therefore uses a wall
        wide enough that the +/-45 probes land on it too.

        The second step regressed twice over and each fault alone makes it inert: the
        probe collapsed onto a 1 m stub at the far end of the leg (it queried
        loc_test2 -> target_loc, the same point when delta == 0), and its obstacle was
        dropped at the call site, so DAA.detect() - which ends its sweep on a nil
        obstacle - read the blocked heading as clear.  Nothing else in the suite
        notices: the whole PlaneDAA suite passes with the second step doing nothing.

        The visible symptom is the range at which the plane turns away from the wall.'''
        self.install_planedaa_scripts()

        # This test's whole geometry (wall placement, dogleg ranges) is built around a
        # 1000 m probe distance - set it explicitly rather than riding whatever
        # DAA_LKAHD_M's shipping default happens to be, since that default is tuned for
        # flight behaviour, not for this test's fixed wall.
        lookahead_m = 1000
        step2_leg_m = 2 * lookahead_m
        fence_margin_m = 100
        wall_north_m = 4200

        # the +/-45 probes are the last to be blocked: they start at the end of step 1
        # and reach only lookahead + step2_leg*cos(45) northwards
        step2_range_m = (step2_leg_m * math.cos(math.radians(45))
                         + lookahead_m + fence_margin_m)
        # step 1 alone cannot see the wall until it is this close
        step1_only_range_m = lookahead_m + fence_margin_m
        # assert comfortably between the two so neither bound is a near miss
        min_expected_range_m = 0.5 * (step1_only_range_m + step2_range_m)

        self.set_parameters({
            "SCR_ENABLE": 1,
            "SCR_VM_I_COUNT": 1000000,
            "AVD_ENABLE": 1,
            "FENCE_ENABLE": 0,   # enabled in flight so arming is unimpeded
            "FENCE_ACTION": 0,   # report only - a breach must fail the test, not RTL
            "FENCE_TYPE": 4,     # polygon/circle fences only, no home circle
        })

        home = self.home_position_as_location()
        # a wall across the path, wide enough that the +/-45 degree second-leg probes
        # (which reach about 1414 m either side) land on it rather than going round
        self.upload_fences_from_locations([(
            mavutil.mavlink.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_EXCLUSION, [
                self.offset_location_ne(home, wall_north_m, -2500),
                self.offset_location_ne(home, wall_north_m, 2500),
                self.offset_location_ne(home, wall_north_m + 200, 2500),
                self.offset_location_ne(home, wall_north_m + 200, -2500),
            ],
        )])

        self.context_collect('STATUSTEXT')
        self.reboot_sitl()
        self.wait_ready_to_arm()

        # the script registers its parameters when it loads at boot
        self.set_parameters({
            "DAA_MARGIN_FENCE": fence_margin_m,
            "DAA_LKAHD_M": lookahead_m,
        })

        # the waypoint is beyond the wall, so the plane keeps pressing north into it
        self.start_flying_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 50),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 5000, 0, 80),
            (mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, 0),
        ])

        # enable the fence once takeoff is complete; during the takeoff climb the
        # plane tracks the runway heading and cannot dodge
        self.wait_current_waypoint(2, timeout=120)
        self.do_fence_enable()
        self.wait_text("Plane DAA", check_context=True, timeout=60)

        def range_to_wall():
            here = self.get_location()
            return wall_north_m - self.get_distance(home, here)

        # if the takeoff already carried us inside step-1 range the test cannot tell
        # the two behaviours apart, so fail loudly rather than passing for free
        if range_to_wall() <= min_expected_range_m:
            raise NotAchievedException(
                "takeoff ended only %.0f m from the wall, too close to discriminate "
                "(need more than %.0f m)" % (range_to_wall(), min_expected_range_m))

        tstart = self.get_sim_time()
        range_at_first_avoid_m = None
        while self.get_sim_time() - tstart < 400:
            m = self.mav.recv_match(type='STATUSTEXT', blocking=True, timeout=1)
            if m is None:
                continue
            if "AVOIDING" in m.text:
                range_at_first_avoid_m = range_to_wall()
                break
        if range_at_first_avoid_m is None:
            raise NotAchievedException("planedaa never avoided the exclusion wall")

        self.progress(
            "first AVOIDING %.0f m from the wall (step 1 alone: about %.0f m, "
            "with a working step 2: about %.0f m)" %
            (range_at_first_avoid_m, step1_only_range_m, step2_range_m))
        if range_at_first_avoid_m < min_expected_range_m:
            raise NotAchievedException(
                "avoidance engaged only %.0f m from the wall: the bendy-ruler second "
                "leg is not rejecting the dead end (expected more than %.0f m)" %
                (range_at_first_avoid_m, min_expected_range_m))

        # having turned away it must not then fly into the wall
        self.delay_sim_time(60, reason="confirm the turn away holds")
        if self.statustext_in_collections("fence breached") is not None:
            raise NotAchievedException("fence breached after avoiding the wall")
        self.do_fence_disable()
        self.disarm_vehicle(force=True)

    def PlaneDAAClimbAltitudeSeparation(self):
        '''planedaa's primary bendy-ruler probe (step 1) must use the vehicle's REAL
        altitude, not the candidate's target altitude, when checking vertical separation
        from an obstacle - otherwise a climbing (or descending) leg is flattened to a
        level line and a drone directly ahead at the vehicle's actual, much lower,
        current altitude is invisible to it.

        probe_bearing() builds adjusted_loc (roughly "where the aircraft will be just
        after turning") via location_for_candidate() -> location_after_course_change() ->
        location_project(), which always adopts the CANDIDATE'S TARGET altitude.  test_loc
        (the far end of the step-1 probe) does the same.  So both ends of the step-1
        segment carried the same (target) altitude, discarding the real climb - the
        C++ side (AP_Avoidance::distance_to_obstacle()) interpolates altitude along
        whatever segment it is handed, specifically so a climbing/descending leg is
        represented correctly, but a flattened Lua segment defeats that.

        Reproduces this with a steep, long climb (30 m -> 300 m) and a stationary drone
        close to home, directly on the path, whose altitude is injected to continuously
        TRACK the vehicle's own real altitude (10 m above it) - the same idiom every
        other DAA drone test uses to stay inside the vertical gate regardless of exactly
        when detection happens.  This isolates the bug cleanly: the fixed code always
        sees a ~10 m gap (adjusted_loc carries the real altitude), so it must engage
        avoidance almost immediately, early in the climb.  The unfixed code instead
        computes |target_alt - drone_alt|, which is close to the full 270 m climb for
        as long as the vehicle is still well below the 300 m target - so it can only
        avoid, if at all, once the climb is nearly finished and the vehicle's real
        altitude has coincidentally caught up with the (irrelevant, to it) target.'''
        self.install_planedaa_scripts()

        self.set_parameters({
            "SCR_ENABLE": 1,
            "SCR_VM_I_COUNT": 1000000,
            "ADSB_TYPE": 1,     # MAVLink: ingest ADSB_VEHICLE with no ADS-B hardware
            "AVD_ENABLE": 1,    # required for AP_Avoidance to pull ADSB samples
            # generous horizontal radius - this test is about the VERTICAL gate, not a
            # tight lateral margin; the climbing turn-onto-course leaves a little drift
            "AVD_UAV_XY": 300,
            "AVD_UAV_Z": 25,
        })

        self.context_collect('STATUSTEXT')
        self.reboot_sitl()
        self.wait_ready_to_arm()

        home = self.home_position_as_location()
        takeoff_alt_m = 30
        wp_alt_m = 300  # a steep, long climb so the vehicle is still well below this
        # for a good while after takeoff - the gap that exposes the flattened probe
        # planedaa's own STARTUP_DELAY (25 s) means the vehicle can already be several
        # hundred metres down the leg before the script evaluates anything at all - the
        # drone must sit well beyond that so it is not already behind the vehicle by
        # the time DAA starts, whatever this run's exact climb-out timing turns out to be
        drone_loc = self.offset_location_ne(home, 900, 0)  # on the path, early in the climb
        icao = 0xF000A0

        drone_sample_count = [0]

        def inject_drone():
            here = self.get_location()
            drone_sample_count[0] += 1
            # see PlaneDAAParkedAircraftIgnored's inject() for why this jitters
            self.mav.mav.adsb_vehicle_send(
                icao,
                int(drone_loc.lat * 1e7) + (drone_sample_count[0] % 2),
                int(drone_loc.lng * 1e7),
                mavutil.mavlink.ADSB_ALTITUDE_TYPE_PRESSURE_QNH,
                int(here.get_alt_m(AltFrame.ABSOLUTE) * 1000 + 10000),  # 10 m above CURRENT altitude
                0, 0, 0,       # heading, hor/vert velocity: stationary
                "CLIMBUAV".encode("ascii"),
                mavutil.mavlink.ADSB_EMITTER_TYPE_UAV,   # emitter 14 -> UNCREWED_AIRCRAFT
                1, 65535, 1200,
            )

        self.start_flying_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, takeoff_alt_m),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 4000, 0, wp_alt_m),
            (mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, 0),
        ])
        self.wait_current_waypoint(2, timeout=120)
        self.wait_text("Plane DAA", check_context=True, timeout=60)

        # inject repeatedly (obstacles prune after 5 s) until avoidance engages or the
        # vehicle has climbed almost all the way to the target - by which point the bug
        # and the fix become indistinguishable, so there is nothing more to prove
        drone_label = "Drone:%06X" % (icao & 0xFFFFFF)  # pin the avoidance to this drone
        avoided = False
        avoid_alt_m = None
        tstart = self.get_sim_time()
        while self.get_sim_time() - tstart < 150:
            inject_drone()
            m = self.mav.recv_match(type='STATUSTEXT', blocking=True, timeout=1)
            if m is not None and "AVOIDING" in m.text and drone_label in m.text:
                avoided = True
                avoid_alt_m = self.get_altitude(relative=True)
                break
            if self.get_altitude(relative=True) > wp_alt_m - 50:
                break
        if not avoided:
            raise NotAchievedException(
                "planedaa did not avoid a drone tracking its own altitude, directly "
                "ahead during a steep climb - the step-1 probe segment is being "
                "flattened to the candidate's target altitude instead of the "
                "vehicle's real one")
        # must have been caught EARLY in the climb, not coincidentally near the end
        # once the vehicle's real altitude has drifted up to meet the target
        if avoid_alt_m > wp_alt_m - 100:
            raise NotAchievedException(
                "avoidance engaged only at %.0f m, too close to the %.0f m target to "
                "be a real early-climb vertical-separation catch" %
                (avoid_alt_m, wp_alt_m))

        self.disarm_vehicle(force=True)

    def PlaneDAADescentAltitudeSeparation(self):
        '''As PlaneDAAClimbAltitudeSeparation, but descending - the far end of the step-1
        (and step-2) probe segment still adopts the candidate's target altitude outright,
        so a drone parked well short of the target reads as far more vertically separated
        than it really is on a long descent too, not only on a climb.'''
        self.install_planedaa_scripts()

        self.set_parameters({
            "SCR_ENABLE": 1,
            "SCR_VM_I_COUNT": 1000000,
            "ADSB_TYPE": 1,
            "AVD_ENABLE": 1,
            "AVD_UAV_XY": 300,
            "AVD_UAV_Z": 25,
        })

        self.context_collect('STATUSTEXT')
        self.reboot_sitl()
        self.wait_ready_to_arm()

        home = self.home_position_as_location()
        takeoff_alt_m = 300
        wp_alt_m = 30
        drone_loc = self.offset_location_ne(home, 900, 0)
        icao = 0xF000A1

        drone_sample_count = [0]

        def inject_drone():
            here = self.get_location()
            drone_sample_count[0] += 1
            # see PlaneDAAParkedAircraftIgnored's inject() for why this jitters
            self.mav.mav.adsb_vehicle_send(
                icao,
                int(drone_loc.lat * 1e7) + (drone_sample_count[0] % 2),
                int(drone_loc.lng * 1e7),
                mavutil.mavlink.ADSB_ALTITUDE_TYPE_PRESSURE_QNH,
                int(here.get_alt_m(AltFrame.ABSOLUTE) * 1000 + 10000),  # 10 m above CURRENT altitude
                0, 0, 0,       # heading, hor/vert velocity: stationary
                "DESCUAV1".encode("ascii"),
                mavutil.mavlink.ADSB_EMITTER_TYPE_UAV,   # emitter 14 -> UNCREWED_AIRCRAFT
                1, 65535, 1200,
            )

        self.start_flying_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, takeoff_alt_m),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 4000, 0, wp_alt_m),
            (mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, 0),
        ])
        self.wait_current_waypoint(2, timeout=120)
        self.wait_text("Plane DAA", check_context=True, timeout=60)

        drone_label = "Drone:%06X" % (icao & 0xFFFFFF)
        avoided = False
        avoid_alt_m = None
        tstart = self.get_sim_time()
        while self.get_sim_time() - tstart < 150:
            inject_drone()
            m = self.mav.recv_match(type='STATUSTEXT', blocking=True, timeout=1)
            if m is not None and "AVOIDING" in m.text and drone_label in m.text:
                avoided = True
                avoid_alt_m = self.get_altitude(relative=True)
                break
            if self.get_altitude(relative=True) < wp_alt_m + 50:
                break
        if not avoided:
            raise NotAchievedException(
                "planedaa did not avoid a drone tracking its own altitude, directly "
                "ahead during a steep descent - the far end of the probe segment is "
                "being flattened to the candidate's target altitude instead of "
                "interpolating the real one")
        # must have been caught EARLY in the descent, not coincidentally near the end
        # once the vehicle's real altitude has dropped to meet the target
        if avoid_alt_m < wp_alt_m + 100:
            raise NotAchievedException(
                "avoidance engaged only at %.0f m, too close to the %.0f m target to "
                "be a real early-descent vertical-separation catch" %
                (avoid_alt_m, wp_alt_m))

        self.disarm_vehicle(force=True)

    def PlaneDAAPreLaunchNoReaction(self):
        '''in_takeoff_or_landing's is_taking_off() only reads true once Plane's flight
        stage reaches TAKEOFF, which does not happen until the launch itself triggers
        (throttle no longer suppressed) - so a vehicle armed in AUTO on a NAV_TAKEOFF
        item, still waiting for that trigger, is NOT covered by is_taking_off() alone.
        Without an additional check, a contact close enough to demand avoidance during
        that wait can command a target/mode change before the vehicle has ever left
        the ground, which can itself prevent the launch from ever triggering.

        TKOFF_THR_MINACC holds the vehicle in that pre-launch wait indefinitely (the
        same mechanism a catapult/bungee/hand launch relies on) since SITL sitting
        still on the ground never produces the forward acceleration event it is
        waiting for. A crewed-aircraft contact close enough to demand avoidance is
        injected throughout the wait; the vehicle must neither react to it nor leave
        AUTO. Releasing the hold afterwards confirms the wait was real and the launch
        still proceeds normally once airborne.'''
        self.install_planedaa_scripts()

        self.set_parameters({
            "SCR_ENABLE": 1,
            "SCR_VM_I_COUNT": 1000000,
            "ADSB_TYPE": 1,     # MAVLink: ingest ADSB_VEHICLE with no ADS-B hardware
            "AVD_ENABLE": 1,
            "AVD_WCLR_XY": 500,
            "AVD_WCLR_Z": 50,
            "TKOFF_THR_MINACC": 15,    # hold on the ground until accel triggers the launch
        })

        self.context_collect('STATUSTEXT')
        self.reboot_sitl()
        self.wait_ready_to_arm()

        home = self.home_position_as_location()
        # close enough to demand avoidance, well inside AVD_WCLR_XY/Z
        contact_loc = self.offset_location_ne(home, 425, 0)
        icao = 0xF000A2

        sample_count = [0]

        def inject():
            sample_count[0] += 1
            # see PlaneDAAParkedAircraftIgnored's inject() for why this jitters
            self.mav.mav.adsb_vehicle_send(
                icao,
                int(contact_loc.lat * 1e7) + (sample_count[0] % 2),
                int(contact_loc.lng * 1e7),
                mavutil.mavlink.ADSB_ALTITUDE_TYPE_PRESSURE_QNH,
                int(home.get_alt_m(AltFrame.ABSOLUTE) * 1000 + 40000),  # 40 m up
                0, 0, 0,       # heading, hor/vert velocity: stationary
                "PRELNCH1".encode("ascii"),
                mavutil.mavlink.ADSB_EMITTER_TYPE_SMALL,   # emitter 2 -> CREWED_AIRCRAFT
                1, 65535, 1200,
            )

        self.start_flying_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 50),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 2000, 0, 80),
            (mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, 0),
        ])
        self.wait_text("Plane DAA", check_context=True, timeout=60)

        # Detection/alerting are expected to keep running in this stage (the contact
        # really is within AVD_WCLR_XY/Z, so "Loss of Well Clear"/"Near Miss" alerts
        # are legitimate) - only a commanded reaction (a target or mode change) is
        # forbidden here.
        self.daa_watch_no_reaction(20, [
            "AVOIDING", "LOITERING", "LOITER AIRCRAFT", "TRAPPED",
        ], inject)

        if self.mav.flightmode != "AUTO":
            raise NotAchievedException(
                "planedaa commanded a mode change (now %s) before launch" % self.mav.flightmode)
        if self.get_altitude(relative=True) > 2:
            raise NotAchievedException(
                "vehicle left the ground during the pre-launch wait - the wait was not real")

        # release the hold and confirm the launch still happens normally
        self.set_parameter("TKOFF_THR_MINACC", 0)
        self.wait_text("Takeoff complete", check_context=True, timeout=30)
        self.wait_current_waypoint(2, timeout=120)
        self.disarm_vehicle(force=True)

    def PlaneDAATakeoffModeCarriedNoReaction(self):
        '''PlaneDAAPreLaunchNoReaction only covers AUTO: vehicle:get_likely_flying()'s
        pre-launch override (update_is_flying_5Hz(), ArduPlane/is_flying.cpp) is itself
        gated to control_mode == mode_auto, so it does not apply in the dedicated
        Takeoff flight mode. There, GPS ground speed above the 1.5 m/s is_flying()
        threshold can already read as flying before the launch trigger fires - e.g. a
        carried or bungee launch, held just before release. SIM_GPS1_VERR_X stands in
        for that ground speed. A height-above-home backstop withholds in this mode
        specifically; this test holds the pre-launch wait with TKOFF_THR_MINACC, both
        stationary and then under simulated GPS speed noise, and checks for no reaction
        throughout, then releases the hold and confirms a normal climb-out.'''
        self.install_planedaa_scripts()

        self.set_parameters({
            "SCR_ENABLE": 1,
            "SCR_VM_I_COUNT": 1000000,
            "ADSB_TYPE": 1,     # MAVLink: ingest ADSB_VEHICLE with no ADS-B hardware
            "AVD_ENABLE": 1,
            "AVD_WCLR_XY": 500,
            "AVD_WCLR_Z": 50,
            "TKOFF_THR_MINACC": 15,    # hold on the ground until accel triggers the launch
            "TKOFF_ALT": 50,
        })

        self.context_collect('STATUSTEXT')
        self.reboot_sitl()
        self.wait_ready_to_arm()

        self.change_mode("TAKEOFF")
        self.arm_vehicle()

        home = self.home_position_as_location()
        # close enough to demand avoidance, well inside AVD_WCLR_XY/Z
        contact_loc = self.offset_location_ne(home, 425, 0)
        icao = 0xF000A3

        sample_count = [0]

        def inject():
            sample_count[0] += 1
            # see PlaneDAAParkedAircraftIgnored's inject() for why this jitters
            self.mav.mav.adsb_vehicle_send(
                icao,
                int(contact_loc.lat * 1e7) + (sample_count[0] % 2),
                int(contact_loc.lng * 1e7),
                mavutil.mavlink.ADSB_ALTITUDE_TYPE_PRESSURE_QNH,
                int(home.get_alt_m(AltFrame.ABSOLUTE) * 1000 + 40000),  # 40 m up
                0, 0, 0,       # heading, hor/vert velocity: stationary
                "PRELNCH2".encode("ascii"),
                mavutil.mavlink.ADSB_EMITTER_TYPE_SMALL,   # emitter 2 -> CREWED_AIRCRAFT
                1, 65535, 1200,
            )

        self.wait_text("Plane DAA", check_context=True, timeout=60)

        # Detection/alerting are expected to keep running in this stage (see
        # PlaneDAAPreLaunchNoReaction) - only a commanded reaction is forbidden here.
        forbidden_texts = ["AVOIDING", "LOITERING", "LOITER AIRCRAFT", "TRAPPED"]

        # stationary first: confirm the wait holds with no GPS noise at all
        self.daa_watch_no_reaction(5, forbidden_texts, inject)

        # now simulate being carried: GPS ground speed noise above the is_flying()
        # threshold, with the launch trigger (TKOFF_THR_MINACC) still withheld
        self.set_parameter("SIM_GPS1_VERR_X", 3)
        self.daa_watch_no_reaction(15, forbidden_texts, inject)
        self.set_parameter("SIM_GPS1_VERR_X", 0)

        if self.mav.flightmode != "TAKEOFF":
            raise NotAchievedException(
                "planedaa commanded a mode change (now %s) before launch" % self.mav.flightmode)
        if self.get_altitude(relative=True) > 2:
            raise NotAchievedException(
                "vehicle left the ground during the pre-launch wait - the wait was not real")

        # release the hold and confirm the launch still happens normally
        self.set_parameter("TKOFF_THR_MINACC", 0)
        self.wait_altitude(48, 52, relative=True, timeout=60)
        self.disarm_vehicle(force=True)

    def PlaneDAAAltitudeFenceBand(self):
        """Overlapping DAA altitude buffers must not command outside the real fence band."""
        self._PlaneDAAAltitudeFenceBand(loiter=False)

    def PlaneDAAAltitudeFenceLoiter(self):
        """Altitude-only avoidance must not trap a deliberate mission loiter."""
        self._PlaneDAAAltitudeFenceBand(loiter=True)

    def PlaneDAAAltitudeFenceGuidedGoal(self):
        """Clamping must preserve an absolute GUIDED goal and accept a new goal."""
        self._PlaneDAAAltitudeFenceBand(loiter=False, guided=True)

    def PlaneDAAGuidedDropoutRecovery(self):
        """Rejected dropout restores retain the goal, but yield to newer instructions."""
        for dropout in ("position", "target", "new goal", "mode change"):
            self.start_subtest("GUIDED dropout: " + dropout)
            self._PlaneDAAAltitudeFenceBand(loiter=False, guided=True, dropout=dropout)

    def _PlaneDAAAltitudeFenceBand(self, loiter, guided=False, dropout=None):
        self.install_planedaa_scripts()
        if dropout is not None:
            # Inject at the Lua state-fetch boundary: GPS loss alone need not make
            # AHRS position unavailable. Refuse cleanup commands for three cycles.
            with open(self.installed_script_path("planedaa.lua")) as f:
                content = f.read()
            anchor = "    function DAA.get_vehicle_state(fetched_current_loc)\n"
            content = content.replace(anchor, "    local test_dropout_cycle = nil\n" + anchor)
            anchor = "        current_loc = fetched_current_loc\n"
            injection = '''
        if test_dropout_cycle == nil and daa_target_loc ~= nil and current_mode == PLANE_MODE.GUIDED then
            test_dropout_cycle = 0
            DAA.enabled = false
        end
        if test_dropout_cycle ~= nil and test_dropout_cycle < 4 then
            test_dropout_cycle = test_dropout_cycle + 1
            if test_dropout_cycle <= 3 then
                %s
            else
                %s
                gcs:send_text(6, "DAA test dropout ended")
            end
        end
''' % ("current_target_loc = nil" if dropout == "target" else "current_loc = nil", {
                "new goal": '''local goal = navigation_target_loc:copy()
                goal:set_alt_m(110, 1)
                assert(vehicle:set_target_location(goal))
                current_target_loc = vehicle:get_target_location()''',
                "mode change": '''assert(vehicle:set_mode(PLANE_MODE.RTL))
                current_mode = vehicle:get_mode()
                current_target_loc = vehicle:get_target_location()''',
            }.get(dropout, "DAA.enabled = true"))
            if content.count(anchor) != 1:
                raise NotAchievedException("DAA dropout injection point changed")
            content = content.replace(anchor, anchor + injection)
            anchor = "    local function update_target_location(new_target_loc)\n"
            content = content.replace(anchor, anchor + '''
        if test_dropout_cycle ~= nil and test_dropout_cycle <= 3 then return false end
''')
            self.install_script_content("planedaa.lua", content)
        self.install_script_content_context("daa-altitude-band-target.lua", """
local SCRIPT_NAME = "DAA Altitude Band Test"
local SCRIPT_NAME_SHORT = "DAABand"
local SCRIPT_VERSION = "1.0.0"
local function update()
    local target = vehicle:get_target_location()
    if target then
        local altitude = target:get_alt_m(1)
        if altitude then gcs:send_named_float(SCRIPT_NAME_SHORT, altitude) end
    end
    return update, 200
end
gcs:send_text(6, SCRIPT_NAME .. " " .. SCRIPT_VERSION)
return update, 200
""")
        self.set_parameters({
            "SCR_ENABLE": 1,
            "SCR_VM_I_COUNT": 1000000,
            "AVD_ENABLE": 1,
            "FENCE_ENABLE": 0,
            "FENCE_TYPE": 9,
            "FENCE_ACTION": 0,
            "FENCE_MARGIN": 2,
            "FENCE_ALT_MIN_TP": 1,
            "FENCE_ALT_MAX_TP": 1,
            "RC7_OPTION": 308,
            # This fixture loads an extra Lua script to report the active target.
            "SCR_HEAP_SIZE": 294912,
        })
        self.set_rc(7, 1000)
        scenarios = [
            # Both reported failures, plus a normal-width control and mixed frames.
            dict(name="narrow band", lo=90, hi=100, margin=20, cruise=95, target=95, max_frame=1),
            dict(name="large DAA buffer", lo=50, hi=100, margin=50, cruise=75, target=75, max_frame=1),
            dict(name="normal band", lo=50, hi=150, margin=20, cruise=140, target=128, max_frame=1),
            dict(name="mixed altitude frames", lo=90, hi=100, margin=20, cruise=95, target=95, max_frame=0),
        ]
        if guided:
            scenarios = [scenarios[2]]
        if loiter:
            scenarios = [scenarios[0], scenarios[2],
                         dict(name="unclamped loiter control", lo=50, hi=150, margin=20,
                              cruise=95, target=95, max_frame=1)]
        for scenario in scenarios:
            self.start_subtest(scenario["name"])
            self.context_push()
            self.context_collect('STATUSTEXT')
            home_alt = self.home_position_as_location().get_alt_m(AltFrame.ABSOLUTE)
            self.set_parameters({
                "FENCE_ALT_MIN": scenario["lo"],
                "FENCE_ALT_MAX": scenario["hi"] + (home_alt if scenario["max_frame"] == 0 else 0),
                "FENCE_ALT_MAX_TP": scenario["max_frame"],
            })
            self.reboot_sitl()
            self.wait_ready_to_arm()
            self.set_parameters({"DAA_MARGIN_ALT": scenario["margin"],
                                 "DAA_TRAP_ACT": 1 if loiter else 0,
                                 "DAA_HUNG_ALRT_S": 20, "DAA_TRAP_S": 2})
            # No traffic is injected: altitude-fence handling alone must stay contained.
            self.start_flying_simple_relhome_mission([
                (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, scenario["cruise"]),
                (mavutil.mavlink.MAV_CMD_NAV_LOITER_UNLIM if loiter else
                 mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 1000 if loiter else 6000, 0, scenario["cruise"]),
                (mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, 0),
            ])
            self.wait_current_waypoint(2, timeout=180)
            self.wait_altitude(scenario["cruise"]-2, scenario["cruise"]+2,
                               relative=True, minimum_duration=2, timeout=120)
            self.wait_text("Plane DAA", check_context=True, timeout=60)
            if guided:
                self.change_mode("GUIDED")
                goal = self.offset_location_ne(self.get_location(), 3000, 0)
                self.run_cmd_int(mavutil.mavlink.MAV_CMD_DO_REPOSITION,
                                 p5=int(goal.lat * 1e7), p6=int(goal.lng * 1e7),
                                 p7=home_alt + scenario["cruise"],
                                 frame=mavutil.mavlink.MAV_FRAME_GLOBAL)
            if loiter:
                self.wait_distance_to_location(self.offset_location_ne(self.home_position_as_location(), 1000, 0),
                                               50, 150, timeout=120)
            self.do_fence_enable()
            if dropout is not None:
                self.wait_text("DAA test dropout ended", check_context=True, timeout=30)
                if dropout == "mode change":
                    self.wait_mode("RTL", timeout=10)
                else:
                    self.wait_message_field_values('NAMED_VALUE_FLOAT', {
                        'name': 'DAABand', 'value': 110 if dropout == "new goal" else scenario["target"],
                    }, epsilon=0.2, timeout=30)
                self.do_fence_disable()
                if dropout != "mode change":
                    expected = 110 if dropout == "new goal" else scenario["cruise"]
                    self.wait_message_field_values('NAMED_VALUE_FLOAT', {
                        'name': 'DAABand', 'value': expected,
                    }, epsilon=0.2, timeout=30)
                self.delay_sim_time(5, reason="verify recovery respects current ownership")
                if self.mav.flightmode != ("RTL" if dropout == "mode change" else "GUIDED"):
                    raise NotAchievedException("dropout recovery changed flight mode")
                self.disarm_vehicle(force=True)
                self.context_pop()
                continue
            self.wait_message_field_values('NAMED_VALUE_FLOAT', {
                'name': 'DAABand', 'value': scenario["target"],
            }, epsilon=0.2, timeout=30)

            failures = []

            def check_target(mav, message):
                if message.get_type() == 'NAMED_VALUE_FLOAT' and message.name == 'DAABand':
                    if abs(message.value - scenario["target"]) > 0.2:
                        failures.append("target changed to %.2f m" % message.value)
                elif message.get_type() == 'GLOBAL_POSITION_INT':
                    altitude = message.relative_alt * 0.001
                    if not scenario["lo"] <= altitude <= scenario["hi"]:
                        failures.append("aircraft left fence band at %.2f m" % altitude)

            self.install_message_hook_context(check_target)
            self.delay_sim_time(45 if loiter else 12, reason="verify stable target and physical containment")
            if loiter:
                if self.mav.flightmode != "AUTO":
                    raise NotAchievedException("altitude-only avoidance interrupted mission loiter")
                if self.statustext_in_collections("HUNG:") is not None:
                    raise NotAchievedException("altitude-only avoidance reported false HUNG")
            if failures:
                raise NotAchievedException("%s: %s" % (scenario["name"], failures[0]))
            if self.statustext_in_collections("fence breached") is not None:
                raise NotAchievedException("altitude fence breached during %s" % scenario["name"])
            if scenario["name"] == "normal band":
                # Force the revert path while the fence still clamps the goal.
                # Merely lifting an active clamp does not exercise goal mutation.
                self.set_rc(7, 2000)
                self.delay_sim_time(2, reason="clear avoidance while the altitude clamp remains enabled")
                self.set_rc(7, 1000)
                self.set_parameter("FENCE_ALT_MAX", 200)
                self.wait_message_field_values('NAMED_VALUE_FLOAT', {
                    'name': 'DAABand', 'value': scenario["cruise"],
                }, epsilon=0.2, timeout=30)
                self.set_parameter("FENCE_ALT_MAX", 150)
                self.wait_message_field_values('NAMED_VALUE_FLOAT', {
                    'name': 'DAABand', 'value': scenario["target"],
                }, epsilon=0.2, timeout=30)
            self.do_fence_disable()
            self.wait_message_field_values('NAMED_VALUE_FLOAT', {
                'name': 'DAABand', 'value': scenario["cruise"],
            }, epsilon=0.2, timeout=30)
            if guided:
                self.run_cmd_int(mavutil.mavlink.MAV_CMD_DO_REPOSITION,
                                 p5=int(goal.lat * 1e7), p6=int(goal.lng * 1e7), p7=110,
                                 frame=mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT)
                self.wait_message_field_values('NAMED_VALUE_FLOAT', {
                    'name': 'DAABand', 'value': 110,
                }, epsilon=0.2, timeout=30)
                self.delay_sim_time(3, reason="verify the new GUIDED goal remains in charge")
                self.wait_message_field_values('NAMED_VALUE_FLOAT', {
                    'name': 'DAABand', 'value': 110,
                }, epsilon=0.2, timeout=5)
            self.disarm_vehicle(force=True)
            self.context_pop()

    def _PlaneDAAFenceAltitude(self, terrain=False):
        self.install_planedaa_scripts()

        # Location::AltFrame: 1 = ABOVE_HOME, 3 = ABOVE_TERRAIN
        alt_tp = 3 if terrain else 1
        # in the terrain frame measure the band against AGL, not height above home
        altitude_source = "TERRAIN_REPORT.current_height" if terrain else None

        if terrain:
            self.install_terrain_handlers_context()

        self.set_parameters({
            "SCR_ENABLE": 1,
            "SCR_VM_I_COUNT": 1000000,
            "AVD_ENABLE": 1,
            "FENCE_ENABLE": 0,    # enabled in-flight so arming is unimpeded
            "FENCE_ACTION": 0,    # report only — a breach must fail the test, not RTL
            "FENCE_MARGIN": 2,    # pin the fence's own margin so the band is deterministic
            "FENCE_ALT_MAX_TP": alt_tp,
            "FENCE_ALT_MIN_TP": alt_tp,
        })
        if terrain:
            self.set_parameter("TERRAIN_ENABLE", 1)

        home = self.home_position_as_location()

        def wait_terrain_ready():
            '''wait until the autopilot has terrain data along the flight path'''
            far = self.offset_location_ne(home, 2600, 0)
            tstart = self.get_sim_time_cached()
            self.progress("Waiting for terrain data along path")
            while True:
                if self.get_sim_time_cached() - tstart > 120:
                    raise NotAchievedException("Did not load required terrain")
                for i in range(11):
                    lat = home.lat + i * (far.lat - home.lat) / 10
                    lon = home.lng + i * (far.lng - home.lng) / 10
                    self.mav.mav.terrain_check_send(int(lat * 1.0e7), int(lon * 1.0e7))
                report = self.assert_receive_message('TERRAIN_REPORT', timeout=60)
                if report.pending == 0:
                    break
                self.delay_sim_time(1, reason="wait for terrain requests")
            self.progress("Terrain ready")

        # With FENCE_MARGIN=2 and DAA_MARGIN_ALT=20 the script clamps to
        # get_safe_alt_max()-20 == (alt_max-2)-20 and get_safe_alt_min()+20 ==
        # (alt_min+2)+20.  For a 120 m ceiling that is ~98 m; for a 60 m floor
        # that is ~82 m.  The "band" brackets that settling altitude while
        # staying on the safe side of the fence.  fence_alt is the parameter we
        # configure for the fence under test; alt_max/alt_min are the actual
        # FENCE_ALT_MAX/MIN values (the unused one is parked well clear).
        scenarios = [
            # max fence at 120 m; mission climbs toward 200 m, clamp ceiling ~98 m
            dict(name="max altitude", fence_type=1, alt_max=120, alt_min=-10,
                 cruise_alt=40, breach_alt=200, band=(90, 119)),
            # min fence at 60 m; mission descends toward 20 m, clamp floor ~82 m.
            # the floor auto-enables once the fence is on and we are above the
            # safe minimum, so we cruise high before commanding the descent.
            dict(name="min altitude", fence_type=8, alt_max=200, alt_min=60,
                 cruise_alt=120, breach_alt=20, band=(61, 90)),
        ]

        for s in scenarios:
            self.start_subtest("planedaa avoids %s fence%s" %
                               (s["name"], " (terrain frame)" if terrain else ""))
            self.context_push()
            self.context_collect('STATUSTEXT')

            self.set_parameters({
                "FENCE_TYPE": s["fence_type"],
                "FENCE_ALT_MAX": s["alt_max"],
                "FENCE_ALT_MIN": s["alt_min"],
            })

            self.reboot_sitl()
            if terrain:
                # reboot clears the terrain cache; reload before relying on AGL
                wait_terrain_ready()
            self.wait_ready_to_arm()

            # DAA parameters only exist once the script has registered them at boot
            self.set_parameter("DAA_MARGIN_ALT", 20)

            # takeoff, a level cruise leg, then the altitude-violating leg.
            # the cruise leg lets planedaa finish its STARTUP_DELAY and become
            # active (with the plane safely clear of the fence) before the
            # climb/descent begins, so there is no startup race with the fence.
            self.start_flying_simple_relhome_mission([
                (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, s["cruise_alt"]),
                (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 600, 0, s["cruise_alt"]),
                (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 2600, 0, s["breach_alt"]),
                (mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, 0),
            ])

            # takeoff complete: now on the level cruise leg, clear of the fence
            self.wait_current_waypoint(2, timeout=180)
            self.do_fence_enable()

            # planedaa announces itself once its STARTUP_DELAY has elapsed
            self.wait_text("Plane DAA", check_context=True, timeout=60)

            # advance onto the leg whose altitude would breach the fence
            self.wait_current_waypoint(3, timeout=120)

            # the plane must move toward the commanded (breaching) altitude
            # but level off inside the safe band rather than crossing.  In
            # the terrain frame the band is checked against AGL.
            self.wait_altitude(s["band"][0], s["band"][1],
                               relative=not terrain,
                               altitude_source=altitude_source,
                               timeout=200)

            # hold while the mission still commands an altitude beyond the
            # fence; the clamp must keep it contained the whole time
            self.delay_sim_time(45, reason="confirm the plane holds inside the fence")

            if self.statustext_in_collections("fence breached") is not None:
                raise NotAchievedException(
                    "Altitude fence breached during %s scenario" % s["name"])
            self.do_fence_disable()
            self.disarm_vehicle(force=True)
            self.context_pop()

    def MAV_CMD_EXTERNAL_WIND_ESTIMATE(self):
        '''test MAV_CMD_EXTERNAL_WIND_ESTIMATE as a mavlink command'''
        self._MAV_CMD_EXTERNAL_WIND_ESTIMATE(self.run_cmd)
        self._MAV_CMD_EXTERNAL_WIND_ESTIMATE(self.run_cmd_int)

    def LoggedNamedValueFloat(self):
        '''ensure that sent named value floats are logged'''
        self.install_example_script_context('simple_loop.lua')
        self.set_parameters({
            'SCR_ENABLE': 1,
            # we never arm, so without this the vehicle is not logging
            # at all: current_onboard_log_filepath() then hands back a
            # log some earlier test left behind, which will never
            # contain our record however long we wait for it.
            'LOG_DISARMED': 1,
        })
        self.reboot_sitl()
        self.wait_ready_to_arm()
        self.wait_statustext('hello, world')
        m = self.assert_received_message_field_values('NAMED_VALUE_FLOAT', {
            "name": "Lua Float",
        })
        m = self.wait_message_in_current_onboard_log('NVF')
        self.progress(f"Received NVF with value {m.Value}")

    def LoggedNamedValueInt(self):
        '''ensure that sent named value ints are logged'''
        self.install_example_script_context('simple_loop.lua')
        self.set_parameters({
            'SCR_ENABLE': 1,
            # we never arm, so without this the vehicle is not logging
            # at all: current_onboard_log_filepath() then hands back a
            # log some earlier test left behind, which will never
            # contain our record however long we wait for it.
            'LOG_DISARMED': 1,
        })
        self.reboot_sitl()
        self.wait_ready_to_arm()
        self.wait_statustext('hello, world')
        m = self.assert_received_message_field_values('NAMED_VALUE_INT', {
            "name": "Lua Int",
        })
        m = self.wait_message_in_current_onboard_log('NVI')
        self.progress(f"Received NVI with value {m.Value}")

    def LoggedNamedValueString(self):
        '''ensure that sent named value strings are logged'''
        self.install_example_script_context('simple_named_string.lua')
        self.set_parameters({
            'SCR_ENABLE': 1,
            # we never arm; see LoggedNamedValueFloat
            'LOG_DISARMED': 1,
        })
        self.reboot_sitl()
        self.wait_ready_to_arm()
        m = self.assert_received_message_field_values('NAMED_VALUE_STRING', {
            "name": "Lua String",
            "value": "Lua String Value",
        })
        m = self.wait_message_in_current_onboard_log('NVS')
        self.progress(f"Received NVS with value {m.Value}")
        if m.Name != 'Lua String':
            raise NotAchievedException("Unexpected name in NVS")
        if m.Value != 'Lua String Value':
            raise NotAchievedException("Unexpected value in NVS")

    def GliderPullup(self):
        '''test pullup of glider after ALTITUDE_WAIT'''
        self.start_subtest("test glider pullup")

        self.customise_SITL_commandline(
            [],
            model="glider",
            wipe=True)

        self.set_parameter('LOG_DISARMED', 1)

        self.set_parameters({
            "PUP_ENABLE": 1,
            "SERVO6_FUNCTION": 0, # balloon lift
            "SERVO10_FUNCTION": 156, # lift release
            "EK3_IMU_MASK": 1, # lane switches just make log harder to read
            "AHRS_OPTIONS": 4, # don't disable airspeed based on EKF checks
            "ARSPD_OPTIONS": 0, # don't disable airspeed
            "ARSPD_WIND_GATE": 0,
        })

        self.set_servo(6, 1000)

        self.start_flying_mission("glider-pullup-mission.txt")
        self.context_collect('STATUSTEXT')

        self.progress("Start balloon lift")
        self.set_servo(6, 2000)

        self.wait_text("Reached altitude", check_context=True, timeout=1000)
        self.wait_text("Start pullup airspeed", check_context=True)
        self.wait_text("Pullup airspeed", check_context=True)
        self.wait_text("Pullup pitch", check_context=True)
        self.wait_text("Pullup level", check_context=True)
        self.wait_text("Loiter to alt complete", check_context=True, timeout=1000)
        self.wait_text("Flare", check_context=True, timeout=400)
        self.wait_text("Auto disarmed", check_context=True, timeout=200)

    def BadRollChannelDefined(self):
        '''ensure we don't die with a  bad Roll channel defined'''
        self.set_parameter("RCMAP_ROLL", 17)

    def MAV_CMD_NAV_LOITER_TO_ALT(self):
        '''test loiter to alt mission item'''
        self.upload_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 30),
            (mavutil.mavlink.MAV_CMD_NAV_LOITER_TO_ALT, 0, 0, 500),
            (mavutil.mavlink.MAV_CMD_NAV_LOITER_TO_ALT, 0, 0, 100),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 800, 0, 0),
        ])
        self.change_mode('AUTO')
        self.wait_ready_to_arm()
        self.arm_vehicle()
        self.wait_altitude(450, 475, relative=True, timeout=600)
        self.wait_altitude(75, 125, relative=True, timeout=600)
        self.wait_current_waypoint(4)
        self.fly_home_land_and_disarm()

    def RudderArmedTakeoffRequiresNeutralThrottle(self):
        '''auto-takeoff should not occur while rudder continues to be held over'''
        self.change_mode('TAKEOFF')
        self.wait_ready_to_arm()
        self.set_rc(4, 1000)
        self.wait_armed()
        self.wait_groundspeed(0, 1, minimum_duration=10)
        self.set_rc(4, 1500)
        self.wait_groundspeed(5, 100)
        self.fly_home_land_and_disarm()

    def VolzMission(self):
        '''test Volz serially-connected servos in a mission'''
        volz_motor_mask = ((1 << 0) | (1 << 1) | (1 << 3) | (1 << 8) | (1 << 9) | (1 << 11))
        self.set_parameters({
            'SERIAL5_PROTOCOL': 14,
            'SERVO_VOLZ_MASK': volz_motor_mask,
            'RTL_AUTOLAND': 2,

            'SIM_VOLZ_ENA': 1,
            'SIM_VOLZ_MASK': volz_motor_mask,
        })
        # defaults file not working?
        self.set_parameters({
            "SERVO2_REVERSED":  0,  # elevator

            "SERVO9_FUNCTION": 4,

            "SERVO10_FUNCTION": 19,  # elevator

            "SERVO12_FUNCTION": 21,  # rudder
            "SERVO12_REVERSED":  1,  # rudder

        })
        self.customise_SITL_commandline([
            "--serial5=sim:volz",
        ], model="plane-redundant",
                                        )
        self.wait_ready_to_arm()
        self.arm_vehicle()
        self.takeoff()
        self.fly_home_land_and_disarm()

    def DO_CHANGE_ALTITUDE(self):
        '''test DO_CHANGE_ALTITUDE mavlink command'''
        self.install_terrain_handlers_context()

        takeoff_alt = 30
        self.takeoff(alt=takeoff_alt, mode='TAKEOFF')
        # cope with overshoot issues:
        self.wait_altitude(takeoff_alt-2, takeoff_alt+2, minimum_duration=8, relative=True, timeout=90)
        self.wait_altitude(takeoff_alt-1, takeoff_alt+1, minimum_duration=10, relative=True, timeout=60)

        self.start_subtest("Home-relative altitude")
        target_rel_alt = 40
        self.run_cmd(
            mavutil.mavlink.MAV_CMD_DO_CHANGE_ALTITUDE,
            p1=target_rel_alt,
            p2=mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
        )
        self.wait_altitude(
            target_rel_alt-1,
            target_rel_alt+1,
            minimum_duration=10,
            relative=True,
            timeout=60,
        )

        self.start_subtest("Absolute altitude")
        current_abs_alt = self.get_altitude()
        target_abs_alt = current_abs_alt + 30
        self.run_cmd(
            mavutil.mavlink.MAV_CMD_DO_CHANGE_ALTITUDE,
            p1=target_abs_alt,
            p2=mavutil.mavlink.MAV_FRAME_GLOBAL,
        )
        self.wait_altitude(
            target_abs_alt-1,
            target_abs_alt+1,
            minimum_duration=10,
            timeout=60,
        )

        self.start_subtest("Terrain altitude")
        current_relative_alt = self.get_altitude(relative=True)
        target_terr_alt = current_relative_alt + 10
        self.run_cmd(
            mavutil.mavlink.MAV_CMD_DO_CHANGE_ALTITUDE,
            p1=target_terr_alt,
            p2=mavutil.mavlink.MAV_FRAME_GLOBAL_TERRAIN_ALT,
        )
        self.wait_altitude(
            target_terr_alt-1,
            target_terr_alt+1,
            minimum_duration=10,
            relative=True,
            altitude_source="TERRAIN_REPORT.current_height",
            timeout=120,
        )

        self.start_subtest("Change alt in loiter")
        self.change_mode('LOITER')
        current_relative_alt = self.get_altitude(relative=True)
        self.wait_altitude(
            current_relative_alt-1,
            current_relative_alt+1,
            minimum_duration=10,
            relative=True,
            timeout=60,
        )
        target_loiter_alt = current_relative_alt+5
        self.run_cmd(
            mavutil.mavlink.MAV_CMD_DO_CHANGE_ALTITUDE,
            p1=target_loiter_alt,
            p2=mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
        )
        self.wait_altitude(
            target_loiter_alt-1,
            target_loiter_alt+1,
            minimum_duration=10,
            relative=True,
            timeout=60,
        )

        self.start_subtest("Change alt in circle")
        self.change_mode('CIRCLE')
        current_relative_alt = self.get_altitude(relative=True)
        self.wait_altitude(
            current_relative_alt-1,
            current_relative_alt+1,
            minimum_duration=10,
            relative=True,
            timeout=60,
        )
        target_circle_alt = current_relative_alt-5
        self.run_cmd(
            mavutil.mavlink.MAV_CMD_DO_CHANGE_ALTITUDE,
            p1=target_circle_alt,
            p2=mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
        )
        self.wait_altitude(
            target_circle_alt-1,
            target_circle_alt+1,
            minimum_duration=10,
            relative=True,
            timeout=60,
        )

        self.start_subtest("Immediately respond to DO_CHANGE_ALTITUDE in a mission")
        current_relative_alt = self.get_altitude(relative=True)
        mission_alt = current_relative_alt - 10
        self.upload_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, -2000, 0, mission_alt)
        ])
        self.change_mode('AUTO')
        self.wait_altitude(
            mission_alt-1,
            mission_alt+1,
            minimum_duration=10,
            relative=True,
            timeout=240,
        )
        self.fly_home_land_and_disarm()

    def SET_POSITION_TARGET_GLOBAL_INT_for_altitude(self):
        '''test changing altitude using SET_POSITION_TARGET_GLOBAL_INT_for_altitude in guided mode'''
        self.takeoff(30, mode='TAKEOFF')
        self.change_mode('GUIDED')
        target_alt = 40
        self.mav.mav.set_position_target_global_int_send(
            0, # timestamp
            self.mav.target_system, # target system_id
            self.mav.target_component, # target component id
            mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
            MAV_POS_TARGET_TYPE_MASK.ALT_ONLY,
            0, # lat
            0, # lon
            target_alt, # alt
            0, # vx
            0, # vy
            0, # vz
            0, # afx
            0, # afy
            0, # afz
            0, # yaw
            0, # yawrate
        )
        self.wait_altitude(
            target_alt-1,
            target_alt+1,
            minimum_duration=10,
            timeout=120,
            relative=True,
        )

        self.progress("Ensure ignore bit is honoured")
        self.mav.mav.set_position_target_global_int_send(
            0, # timestamp
            self.mav.target_system, # target system_id
            self.mav.target_component, # target component id
            mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
            MAV_POS_TARGET_TYPE_MASK.IGNORE_ALL, # mask specifying use-only-alt
            0, # lat
            0, # lon
            target_alt, # alt
            0, # vx
            0, # vy
            0, # vz
            0, # afx
            0, # afy
            0, # afz
            0, # yaw
            0, # yawrate
        )
        self.wait_altitude(
            target_alt-1,
            target_alt+1,
            timeout=60,
            minimum_duration=10,
            relative=True,
        )
        self.fly_home_land_and_disarm()

    def mavlink_AIRSPEED(self):
        '''check receiving of two airspeed sensors'''
        self.set_parameters({
            "ARSPD_PIN": 1,
            "ARSPD_RATIO": 2,
            "ARSPD2_RATIO": 2,
            "ARSPD2_TYPE": 100,
            "ARSPD2_AUTOCAL": 1,
        })
        self.reboot_sitl()

        # Add listener to airspeed message
        airspeed_active = [None, None]

        def update_airspeed_active(mav, m):
            if m.get_type() != 'AIRSPEED':
                return
            # 2 here is the correct value of mavutil.mavlink.AIRSPEED_SENSOR_USING
            # However it was wrong in the MAVLink spec for a while
            airspeed_active[m.id] = (m.flags & 2) != 0

        self.install_message_hook_context(update_airspeed_active)

        self.wait_ready_to_arm()

        self.start_subtest('Ensure we get both instances')
        if any(v is None for v in airspeed_active):
            raise NotAchievedException("Did not get both airspeed messages %s" % str(airspeed_active))

        if airspeed_active != [True, False]:
            raise NotAchievedException("Not using expected airspeed sensors %s" % str(airspeed_active))

        self.takeoff(mode="TAKEOFF", alt=100)

        self.start_subtest("Now testing sensor 1 is used in flight")
        if airspeed_active != [True, False]:
            raise NotAchievedException("Not using expected airspeed sensors %s" % str(airspeed_active))

        self.start_subtest("Now testing failure of sensor 1 - fail to many m/s")
        self.set_parameter("SIM_ARSPD_FAIL", 60)

        # airspeed sensor never becomes unhealthy - we just stop using
        # it as EKF3 starts to reject, allow 10 seconds
        self.delay_sim_time(10, reason="EKF to reject failed airspeed sensor")
        if airspeed_active != [False, False]:
            raise NotAchievedException("Not using expected airspeed sensors %s" % str(airspeed_active))

        # Re-enable sensors, after some time the sensor should be re-enabled
        self.set_parameter("SIM_ARSPD_FAIL", 0)
        self.delay_sim_time(60, reason="airspeed sensor to be re-enabled")
        if airspeed_active != [True, False]:
            raise NotAchievedException("Not using expected airspeed sensors %s" % str(airspeed_active))

        self.start_subtest("Now testing combinations of use and primary params")

        # Changing the primary should have no effect as the second sensor is not marked to use
        self.set_parameter("ARSPD_PRIMARY", 1)
        self.delay_sim_time(10, reason="primary airspeed change to take effect")
        if airspeed_active != [True, False]:
            raise NotAchievedException("Not using expected airspeed sensors %s" % str(airspeed_active))

        # Allowing the second sensor to be used should not result in a switch when armed despite the primary parameter
        self.set_parameter("ARSPD2_USE", 1)
        self.delay_sim_time(10, reason="airspeed sensor use to take effect")
        if airspeed_active != [True, False]:
            raise NotAchievedException("Not using expected airspeed sensors %s" % str(airspeed_active))

        # Changing the primary back to the first sensor, and then again to the second
        # Now the second can be used it should switch
        self.set_parameter("ARSPD_PRIMARY", 0)
        self.set_parameter("ARSPD_PRIMARY", 1)
        self.delay_sim_time(10, reason="airspeed primary switch to take effect")
        if airspeed_active != [False, True]:
            raise NotAchievedException("Not using expected airspeed sensors %s" % str(airspeed_active))

        # Now stop using the second
        self.set_parameter("ARSPD2_USE", 0)
        self.delay_sim_time(10, reason="airspeed sensor disable to take effect")
        if airspeed_active != [True, False]:
            raise NotAchievedException("Not using expected airspeed sensors %s" % str(airspeed_active))

        self.fly_home_land_and_disarm()
        self.change_mode("MANUAL")
        self.clear_mission(mavutil.mavlink.MAV_MISSION_TYPE_ALL)

        self.start_subtest("Now testing primary arming check")

        # Should not be able to arm with primary sensor not set to use
        self.assert_prearm_failure("Airspeed: not using Primary (2)")

        self.start_subtest("Testing primary changes when disarmed")

        # Now the vehicle is disarmed, enabling use for the primary sensor should result in it being used
        self.set_parameter("ARSPD2_USE", 1)
        self.delay_sim_time(10, reason="airspeed sensor enable to take effect")
        if airspeed_active != [False, True]:
            raise NotAchievedException("Not using expected airspeed sensors %s" % str(airspeed_active))

    def AirspeedEAS2TAS(self):
        '''check the SITL pitot applies EAS2TAS correctly'''

        self.set_parameters({
            "SIM_WIND_SPD": 0,      # groundspeed must equal true airspeed
            "SIM_WIND_TURB": 0,
        })

        def sample_level_flight(duration=25):
            '''average groundspeed, airspeed and altitude over level flight'''
            sum_gs = 0.0
            sum_as = 0.0
            sum_alt = 0.0
            count = 0
            last_airspeed_message = None
            tstart = self.get_sim_time()
            while self.get_sim_time_cached() - tstart < duration:
                m = self.assert_receive_message('VFR_HUD')
                if abs(m.climb) > 1.0:
                    continue        # only sample steady, level flight
                # pair with the most recent raw airspeed sensor reading,
                # skipping if it hasn't updated since the last sample
                a = self.mav.messages.get('AIRSPEED', None)
                if a is None or a is last_airspeed_message or a.id != 0 or a.airspeed < 1:
                    continue
                last_airspeed_message = a
                sum_gs += m.groundspeed
                sum_as += a.airspeed
                sum_alt += m.alt
                count += 1
            if count < 15:
                raise NotAchievedException("Too few level-flight samples (%u)" % count)
            return sum_gs / count, sum_as / count, sum_alt / count

        def guided_hold_alt(alt_rel_m, timeout=600):
            # loiter at the current position and climb/hold the target altitude
            loc = self.get_location()
            self.run_cmd_int(
                mavutil.mavlink.MAV_CMD_DO_REPOSITION,
                p5=int(loc.lat * 1e7),
                p6=int(loc.lng * 1e7),
                p7=alt_rel_m,
                frame=mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
            )
            self.wait_altitude(alt_rel_m - 5, alt_rel_m + 5, relative=True, timeout=timeout)
            self.delay_sim_time(10, reason="settle into level flight")

        low_alt_rel = 100
        high_alt_rel = 2100
        # Expected change in E2T for a 2000m climb
        e2t_ratio_expected = 1.10
        e2t_ratio_tolerance = 0.03

        self.takeoff(alt=low_alt_rel, mode="TAKEOFF")
        self.change_mode("GUIDED")

        guided_hold_alt(low_alt_rel)
        gs_lo, as_lo, alt_lo = sample_level_flight()

        guided_hold_alt(high_alt_rel)
        gs_hi, as_hi, alt_hi = sample_level_flight()

        e2t_lo = gs_lo / as_lo
        e2t_hi = gs_hi / as_hi
        e2t_ratio = e2t_hi / e2t_lo
        e2t_ratio_min = e2t_ratio_expected - e2t_ratio_tolerance
        e2t_ratio_max = e2t_ratio_expected + e2t_ratio_tolerance

        self.progress("EAS2TAS low:  alt=%.0f gs=%.2f as=%.2f e2t=%.4f" %
                      (alt_lo, gs_lo, as_lo, e2t_lo))
        self.progress("EAS2TAS high: alt=%.0f gs=%.2f as=%.2f e2t=%.4f" %
                      (alt_hi, gs_hi, as_hi, e2t_hi))
        self.progress("EAS2TAS ratio observed=%.4f want=[%.2f, %.2f]" %
                      (e2t_ratio, e2t_ratio_min, e2t_ratio_max))

        if e2t_ratio < e2t_ratio_min or e2t_ratio > e2t_ratio_max:
            raise NotAchievedException(
                f"groundspeed/airspeed ratio {e2t_ratio:.4f} outside "
                f"[{e2t_ratio_min:.2f}, {e2t_ratio_max:.2f}]")

        # force-disarm and reset SITL rather than descending all the way back down
        self.disarm_vehicle(force=True)
        self.reboot_sitl()

    def RudderArmingWithArmingChecksSkipped(self):
        '''check we can't arm with rudder even if all checks are skipped'''
        self.set_parameters({
            "ARMING_RUDDER": 0,
            "ARMING_SKIPCHK": -1,
            "RC4_REVERSED": 0,
        })
        self.reboot_sitl()
        self.delay_sim_time(5, reason="SITL to initialise after reboot")
        self.set_rc(4, 2000)
        w = vehicle_test_suite.WaitAndMaintainDisarmed(
            self,
            minimum_duration=30,
            timeout=60,
        )
        w.run()

    def Volz(self):
        '''test Volz serially-connected'''
        volz_motor_mask = ((1 << 0) | (1 << 1) | (1 << 3) | (1 << 8) | (1 << 9) | (1 << 11))
        self.set_parameters({
            'SERIAL5_PROTOCOL': 14,
            'SERVO_VOLZ_MASK': volz_motor_mask,
            'RTL_AUTOLAND': 2,

            'SIM_VOLZ_ENA': 1,
            'SIM_VOLZ_MASK': volz_motor_mask,
        })
        # defaults file not working?
        self.set_parameters({
            "SERVO2_REVERSED":  0,  # elevator

            "SERVO9_FUNCTION": 4,

            "SERVO10_FUNCTION": 19,  # elevator

            "SERVO12_FUNCTION": 21,  # rudder
            "SERVO12_REVERSED":  1,  # rudder

        })
        self.customise_SITL_commandline([
            "--serial5=sim:volz",
        ], model="plane-redundant",
                                        )
        self.wait_ready_to_arm()
        self.takeoff()
        self.change_mode('FBWA')
        straight_and_level_text = "straight-and-level"
        self.send_statustext(straight_and_level_text)
        self.delay_sim_time(2, reason="straight-and-level flight data to log")
        self.progress("sticking servo with constant deflection")
        self.set_rc(1, 1400)
        self.change_mode('MANUAL')
        self.delay_sim_time(0.5, reason="servo deflection to establish")
        self.progress("Failing servo")
        self.set_parameter('SIM_VOLZ_FMASK', 1)
        self.set_rc(1, 1500)
        self.change_mode('FBWA')
        aileron_failed_text = "aileron has been failed"
        self.send_statustext(aileron_failed_text)
        self.delay_sim_time(15, reason="aileron failure data collection")
        self.set_parameter('SIM_VOLZ_FMASK', 0)

        log_filepath = self.current_onboard_log_filepath()
        # terminate vehicle in-flight so our tests aren't fooled by the
        # "flying home" data:
        self.reboot_sitl(force=True)

        self.progress("Inspecting DFReader to ensure servo failure is recorded in the log")
        dfreader = self.dfreader_for_path(log_filepath)
        while True:
            m = dfreader.recv_match(type=['MSG'])
            if m is None:
                raise NotAchievedException("Did not see straight_and_level_text")
            if m.Message == "SRC=250/250:" + straight_and_level_text:
                break

        self.progress("Ensuring deflections are close to zero in straight-and-level flight")
        chan1_good = False
        chan9_good = False
        while not (chan1_good and chan9_good):
            m = dfreader.recv_match()
            if m is None:
                raise NotAchievedException("Did not see chan1 and chan9 as close-to-0")
            if m.get_type() != 'CSRV':
                continue
            if m.Id == 0 and abs(m.Pos) < 3:
                chan1_good = True
            elif m.Id == 8 and abs(m.Pos) < 3:
                chan9_good = True

        while True:
            m = dfreader.recv_match(type=['MSG'])
            if m is None:
                raise NotAchievedException("Did not see aileron_failed_text")
            if m.Message == "SRC=250/250:" + aileron_failed_text:
                break

        self.progress("Checking servo9 is deflected")
        while True:
            # m = dfreader.recv_match(type=['CSRV'])
            m = dfreader.recv_match()
            if m is None:
                raise NotAchievedException("Did not see chan9 deflection")
            if m.get_type() != 'CSRV':
                continue
            if m.Id != 8:
                continue
            if m.Pos < 20:
                continue
            self.progress(f"Chan9 is deflected ({m})")
            break

        self.progress("Ensuring the vehicle stabilised with a single aileron")
        attitude_good_count = 0
        while attitude_good_count < 5:
            m = dfreader.recv_match()
            if m is None:
                raise NotAchievedException("Did not see good attitude")
            if m.get_type() != 'ATT':
                continue
            if abs(m.Roll) >= 5:
                attitude_good_count = 0
                continue
            attitude_good_count += 1
        self.progress(f"Attitude is stabilised ({m})")

        self.progress("Ensure the roll integrator is wound up")
        while True:
            m = dfreader.recv_match()
            if m is None:
                raise NotAchievedException("Did not see wound-up roll integrator")
            if m.get_type() != 'PIDR':
                continue
            if m.I > 5:
                self.progress(f"Roll integrator is wound up ({m})")
                break

        self.progress("Checking that aileron is stuck at some deflection")
        good_count = 0
        while good_count < 5:
            m = dfreader.recv_match()
            if m is None:
                raise NotAchievedException("Did not see csrv Pos/PosCmd discrepancy")
            if m.get_type() != 'CSRV':
                continue
            if m.Id != 0:
                continue
            delta = abs(m.Pos - m.PosCmd)
            if delta <= 20:
                self.progress(f"CSRV Pos/PosCmd {delta=:.2f} BAD {m}")
                good_count = 0
                continue
            self.progress(f"CSRV Pos/PosCmd {delta=:.2f} OK {m}")
            good_count += 1

    def MAV_CMD_NAV_LOITER_TURNS_zero_turn(self):
        '''Ensure air vehicle achieves loiter target before exiting'''
        offset = 500
        alt = self.get_parameter("RTL_ALTITUDE")
        waypoint_radius = 100

        home = self.home_position_as_location()
        loiter_turns_loc_ccw = self.offset_location_ne(home, offset, offset)
        loiter_turns_loc_cw = self.offset_location_ne(home, offset, -offset)

        # upload a mission plan containing zero-turn loiters
        self.upload_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 10),
            self.create_MISSION_ITEM_INT(
                mavutil.mavlink.MAV_CMD_NAV_LOITER_TURNS,
                p1=0,                # Turns
                p3=-waypoint_radius, # Radius (If positive loiter clockwise, else counter-clockwise)
                x=int(loiter_turns_loc_ccw.lat*1e7),
                y=int(loiter_turns_loc_ccw.lng*1e7),
                z=alt,
                frame=mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT
            ),
            self.create_MISSION_ITEM_INT(
                mavutil.mavlink.MAV_CMD_NAV_LOITER_TURNS,
                p1=0,               # Turns
                p3=waypoint_radius, # Radius (If positive loiter clockwise, else counter-clockwise)
                x=int(loiter_turns_loc_cw.lat*1e7),
                y=int(loiter_turns_loc_cw.lng*1e7),
                z=alt,
                frame=mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT
            ),
            self.create_MISSION_ITEM_INT(
                mavutil.mavlink.MAV_CMD_DO_JUMP,
                p1=2, # waypoint to jump to
                p2=1  # number of jumps (-1: infinite)
            ),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, -offset, -offset, alt),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, -offset, offset, alt),
        ])

        self.change_mode("AUTO")
        self.wait_ready_to_arm()

        self.arm_vehicle()

        # check the vehicle is flying to each waypoint as expected
        self.wait_distance_to_waypoint(2, distance_min=90, distance_max=110, timeout=90) # North East Loiter
        self.wait_distance_to_waypoint(3, distance_min=90, distance_max=110, timeout=90) # North West Loiter

        # Jump to first 0-Turn Loiter
        self.wait_distance_to_waypoint(2, distance_min=90, distance_max=110, timeout=90) # North East Loiter

        # Ensure we go back through this loiter point
        self.wait_distance_to_waypoint(3, distance_min=90, distance_max=110, timeout=90) # North West Loiter

        self.wait_distance_to_waypoint(5, distance_min=10, distance_max=20, timeout=90)  # South West Waypoint
        self.wait_distance_to_waypoint(6, distance_min=10, distance_max=20, timeout=90)  # South East Waypoint

        self.fly_home_land_and_disarm()

    class ValidateVFRHudClimbAgainstSimState(vehicle_test_suite.TestSuite.MessageHook):
        '''monitors VFR_HUD to make sure reported climbrate is in-line with SIM_STATE.vd'''
        def __init__(self, suite, max_allowed_divergence=5):
            super(AutoTestPlane.ValidateVFRHudClimbAgainstSimState, self).__init__(suite)
            self.max_allowed_divergence = max_allowed_divergence  # m/s
            self.max_divergence = 0
            self.vfr_hud = None
            self.sim_state = None
            self.last_print = 0
            self.min_print_interval = 1  # seconds
            self.instafail = True
            self.failed = False

        def progress_prefix(self):
            return "VVHCASS: "

        def process(self, mav, m):
            if m.get_type() == 'VFR_HUD':
                self.vfr_hud = m
            elif m.get_type() == 'SIM_STATE':
                self.sim_state = m
            if self.vfr_hud is None:
                return
            if self.sim_state is None:
                return

            vfr_hud_climb = self.vfr_hud.climb
            sim_state_climb = -self.sim_state.vd
            divergence = abs(vfr_hud_climb - sim_state_climb)
            if (time.monotonic() - self.last_print > self.min_print_interval or
                    divergence > self.max_divergence):
                self.progress(f"climb delta is {divergence}")
                self.last_print = time.monotonic()
            if divergence > self.max_divergence:
                self.max_divergence = divergence
            if divergence > self.max_allowed_divergence:
                msg = f"VFR_HUD.climb diverged from SIM_STATE.vd by {divergence}m/s (max={self.max_allowed_divergence}m/s"
                if self.instafail:
                    raise NotAchievedException(msg)
                else:
                    self.failed = True
                    self.progress(msg)

        def hook_removed(self):
            if self.vfr_hud is None:
                raise ValueError("Did not receive VFR_HUD")
            if self.sim_state is None:
                raise ValueError("Did not receive SIM_STATE")
            msg = f"Maximum divergence was {self.max_divergence}m/s (max={self.max_allowed_divergence}m/s)"
            if self.failed:
                raise NotAchievedException(msg)

            self.progress(msg)

    def SoaringClimbRate(self):
        '''test displayed climb rate when soaring'''
        self.set_parameters({
            'RC16_OPTION': 88,  # soaring enable
            'SOAR_ENABLE': 1,
        })
        self.set_rc(16, 1000)  # disable soaring
        self.reboot_sitl()
        self.set_message_rate_hz('SIM_STATE', 10)
        self.install_message_hook_context(AutoTestPlane.ValidateVFRHudClimbAgainstSimState(self))
        self.takeoff(20)
        self.change_mode('FBWB')
        self.set_rc(2, 1000)  # full climb
        self.delay_sim_time(10, reason="climb rate to establish")
        self.set_rc(16, 2000)  # enable soaring
        self.delay_sim_time(10, reason="soaring climb rate data collection")

        self.set_rc(2, 1500)
        self.fly_home_land_and_disarm()

    def ScriptedArmingChecksApplet(self):
        """ Applet for Arming Checks will prevent a vehicle from arming based on scripted checks
            """
        self.start_subtest("Scripted Arming Checks Applet validation")
        self.context_collect("STATUSTEXT")

        """Initialize the FC"""
        self.set_parameter("SCR_ENABLE", 1)
        self.install_applet_script_context("arming-checks.lua")
        self.reboot_sitl()
        self.wait_ekf_happy()
        self.wait_text("ArduPilot Ready", check_context=True)
        self.wait_text("Arming Checks .* loaded", timeout=30, check_context=True, regex=True)

        self.start_subsubtest("ArmCk: MAV_SYSID not set")
        self.progress("Currently SYSID is %f" % self.get_parameter('MAV_SYSID'))
        self.wait_text("ArmCk: warn: MAV_SYSID not set", timeout=30, check_context=True, regex=True)
        """ disable the SYSID check, since autotest doesn't like changing the sysid"""
        self.set_parameter("ARM_SYSID", -1)

        ''' This check comes first since its part of the standard parameters - an invalid scaling speed'''
        self.start_subsubtest("ArmCk: SCALING_SPEED close to AIRSPEED_CRUISE")
        self.assert_prearm_failure("fail: Scaling spd", other_prearm_failures_fatal=False)
        self.set_parameter("SCALING_SPEED", 22)
        self.wait_text("clear: Scaling spd", check_context=True)

        self.start_subsubtest("ArmCk: FOLL_SYSID must be set if FOLL_ENABLE = 1")
        self.set_parameter("FOLL_ENABLE", 1)
        self.set_parameter("FOLL_OFS_X", 10)
        self.assert_prearm_failure("FOLL_SYSID not set", other_prearm_failures_fatal=False)
        self.set_parameter("FOLL_SYSID", 3)
        self.wait_text("clear: FOLL_SYSID not set", check_context=True)
        self.set_parameter("FOLL_SYSID", -1)

        self.start_subsubtest("ArmCk: FOLL_OFS_[XYZ] must be set if FOLL_ENABLE = 1")
        self.set_parameter("FOLL_OFS_X", 0)
        self.assert_prearm_failure("FOLL_OFS_[XYZ] = 0", other_prearm_failures_fatal=False)
        self.set_parameter("FOLL_OFS_X", 10)
        self.wait_text("clear: FOLL_OFS_[XYZ] = 0", check_context=True)
        self.set_parameter("FOLL_OFS_X", 0)
        self.assert_prearm_failure("FOLL_OFS_[XYZ] = 0", other_prearm_failures_fatal=False)
        self.set_parameter("FOLL_OFS_Y", 10)
        self.wait_text("clear: FOLL_OFS_[XYZ] = 0", check_context=True)
        self.set_parameter("FOLL_OFS_Y", 0)
        self.assert_prearm_failure("FOLL_OFS_[XYZ] = 0", other_prearm_failures_fatal=False)
        self.set_parameter("FOLL_OFS_Z", 10)
        self.wait_text("clear: FOLL_OFS_[XYZ] = 0", check_context=True)
        """ clear these checks to make the context cleaner for subsequent tests """
        self.set_parameters({
            "ARM_SYSID": -1,
            "ARM_FOLL_SYSID": -1,
            "ARM_FOLL_SYSID_X": -1,
            "ARM_FOLL_OFS_DEF": -1,
        })

        self.start_subsubtest("ArmCk: RTL_ALTITUDE must be legal")
        self.progress("Currently ARM_P_RTL_ALT is %f" % self.get_parameter('ARM_P_RTL_ALT'))
        self.set_parameter("RTL_ALTITUDE", 150)
        self.assert_prearm_failure("ArmCk: fail: RTL_ALTITUDE too high", other_prearm_failures_fatal=False)
        self.set_parameter("RTL_ALTITUDE", 120)
        self.wait_text("clear: RTL_ALT", check_context=True)

        self.start_subsubtest("ArmCk: RTL_CLIMB_MIN must be legal")
        self.set_parameter("RTL_CLIMB_MIN", 150)
        self.wait_text("ArmCk: warn: RTL_CLIMB_MIN too high", check_context=True)
        self.set_parameter("RTL_CLIMB_MIN", 120)
        self.wait_text("clear: RTL_CLIMB_MIN too high", check_context=True)

        self.start_subsubtest("ArmCk: AIRSPEED stall < min < cruise < max")
        ''' Airspeed parameter start out as
        AIRSPEED_STALL = 0
        AIRSPEED_MIN = 10
        AIRSPEED_CRUISE = 22
        AIRSPEED_MAX = 30
        '''
        self.start_subsubtest("ArmCk: AIRSPEED max < others")
        self.set_parameter("AIRSPEED_MAX", 5)
        self.assert_prearm_failure("ArmCk: fail: stall < min", other_prearm_failures_fatal=False)
        self.set_parameter("AIRSPEED_MAX", 30)
        self.wait_text("clear: stall < min", check_context=True)
        self.start_subsubtest("ArmCk: AIRSPEED cruise < min")
        self.set_parameter("AIRSPEED_MIN", 25)
        self.assert_prearm_failure("ArmCk: fail: stall < min", other_prearm_failures_fatal=False)
        self.set_parameter("AIRSPEED_MIN", 10)
        self.wait_text("clear: stall < min", check_context=True)
        self.start_subsubtest("ArmCk: AIRSPEED cruise > max")
        self.set_parameter("AIRSPEED_CRUISE", 40)
        self.set_parameter("SCALING_SPEED", 40)
        self.assert_prearm_failure("ArmCk: fail: stall < min", other_prearm_failures_fatal=False)
        self.set_parameter("AIRSPEED_CRUISE", 22)
        self.set_parameter("SCALING_SPEED", 22)
        self.wait_text("clear: stall < min", check_context=True)

        self.start_subsubtest("ArmCk: AIRSPEED_MIN must be > AIRSPEED_STALL")
        ''' only applies if AIRSPEED_STALL is non zero'''
        self.set_parameter("AIRSPEED_STALL", 2)
        self.wait_text("ArmCk: info: Min Speed not", check_context=True)
        self.set_parameter("AIRSPEED_STALL", 8)

        self.start_subsubtest("ArmCk: Mount SYSID must not match FOLL_SYSID")
        self.set_parameter("ARM_SYSID", -1)
        ''' to fail the check MNTx_SYSID_DFLT must be non zero but not= FOLL_SYSID'''
        self.set_parameter("MNT1_SYSID_DFLT", 1)
        ''' Need a healthy camera mount defined for this to work '''
        self.setup_servo_mount()
        self.progress("rebooting to enable MNT1")
        self.reboot_sitl() # to handle MNT_TYPE changing
        self.wait_ekf_happy()
        self.wait_text("ArduPilot Ready", check_context=True)
        self.wait_text("Arming Checks .* loaded", timeout=30, check_context=True, regex=True)
        self.progress("Currently FOLL_SYSID is %f" % self.get_parameter('FOLL_SYSID'))
        self.progress("Currently MNT1_SYSID_DFLT is %f" % self.get_parameter('MNT1_SYSID_DFLT'))
        self.set_parameter("ARM_SYSID", -1)
        self.progress("Currently FOLL_SYSID is %f" % self.get_parameter('FOLL_SYSID'))
        self.progress("Currently MNT1_SYSID_DFLT is %f" % self.get_parameter('MNT1_SYSID_DFLT'))
        self.wait_text("warn: MNTx_SYSID != FOLL", check_context=True)

        self.start_subsubtest("ArmCk: Fence must be enabled or autoenabled (warning)")
        self.reboot_sitl()
        self.wait_ekf_happy()
        self.wait_text("ArduPilot Ready", check_context=True)
        self.wait_text("Arming Checks .* loaded", timeout=30, check_context=True, regex=True)
        self.load_fence("CMAC-fence.txt")
        self.wait_statustext("warn: Fence not enabled", check_context=True)
        self.set_parameter("FENCE_ENABLE", 1)
        self.wait_statustext("clear: Fence not enabled", check_context=True)
        self.set_parameter("FENCE_ENABLE", 0)
        self.wait_statustext("warn: Fence not enabled", check_context=True)
        self.set_parameter("FENCE_AUTOENABLE", 1)
        self.wait_text("clear: Fence not enabled", check_context=True)
        self.set_parameter("FENCE_AUTOENABLE", 0)
        self.wait_text("warn: Fence not enabled", check_context=True)

    def ScriptedArmingChecksAppletEStop(self):
        """ Applet for Arming Checks will prevent a vehicle from arming based on scripted checks
            """
        self.start_subtest("Scripted Arming Checks Applet validation")
        self.context_collect("STATUSTEXT")

        """Initialize the FC"""
        self.set_parameter("SCR_ENABLE", 1)
        self.install_applet_script_context("arming-checks.lua")
        self.reboot_sitl()
        self.wait_ekf_happy()
        self.wait_text("ArduPilot Ready", check_context=True)
        self.wait_text("Arming Checks .* loaded", timeout=30, check_context=True, regex=True)
        self.set_parameters({
            "ARM_SYSID": -1,
            "ARM_FOLL_SYSID": -1,
            "ARM_FOLL_SYSID_X": -1,
            "ARM_FOLL_OFS_DEF": -1,
            "ARM_P_SCALING": -1,
        })

        self.start_subsubtest("ArmCk: Cannot arm while motors estopped")
        self.set_parameter("RC6_OPTION", 165)
        self.progress("rebooting to enable RC channel")
        self.reboot_sitl() # to handle RC option changing
        self.wait_ekf_happy()
        self.wait_text("ArduPilot Ready", check_context=True)
        self.wait_text("Arming Checks .* loaded", timeout=30, check_context=True, regex=True)
        self.set_parameters({
            "ARM_SYSID": -1,
            "ARM_FOLL_SYSID": -1,
            "ARM_FOLL_SYSID_X": -1,
            "ARM_FOLL_OFS_DEF": -1,
            "ARM_P_SCALING": -1,
        })
        self.set_rc(6, 1000)
        self.assert_prearm_failure("ArmCk: fail: Motors EStopped", other_prearm_failures_fatal=False)
        self.set_rc(6, 2000)
        self.wait_text("clear: Motors EStopped", timeout=30, check_context=True, regex=True)
        self.wait_ready_to_arm()

    def FFTPrearms(self):
        '''check FFT prearms work'''
        self.set_parameters({
            "FFT_ENABLE": 1,
            "FFT_MAXHZ": 1,
            "FFT_MINHZ": 200,
        })
        self.reboot_sitl()
        self.assert_prearm_failure(
            "FFT config MINHZ >= MAXHZ",
            other_prearm_failures_fatal=False,
            timeout=120,
        )

        self.context_collect('STATUSTEXT')
        self.progress("A refused arm while broken must not skip the self-test")
        self.run_cmd(
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            p1=1,
            want_result=mavutil.mavlink.MAV_RESULT_FAILED,
        )

        self.progress("Fixing parameters should allow arming without a reboot")
        self.set_parameters({
            "FFT_MAXHZ": 300,
            "FFT_MINHZ": 50,
        })
        self.wait_statustext("FFT: calibrated", check_context=True, timeout=60)
        self.wait_ready_to_arm()

        self.progress("Breaking parameters after a good config should block arming")
        # arm straight after the edit, before the FFT's 1Hz update sees it
        self.send_set_parameter("FFT_MINHZ", 400)
        self.run_cmd(
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            p1=1,
            want_result=mavutil.mavlink.MAV_RESULT_FAILED,
        )
        self.assert_prearm_failure("FFT config MINHZ >= MAXHZ")

        self.progress("Repeated arming attempts must not bypass the check")
        for i in range(3):
            self.assert_arm_failure("Arm: FFT config MINHZ >= MAXHZ")

        self.progress("MINHZ above the Nyquist limit (SITL gyros run at ~1kHz)")
        self.set_parameters({
            "FFT_MAXHZ": 495,
            "FFT_MINHZ": 490,
        })
        self.assert_prearm_failure("FFT config MINHZ must be <")
        self.assert_arm_failure("Arm: FFT config MINHZ must be <")

        self.progress("MINHZ just below the reported limit should stay valid")
        m = self.wait_statustext("FFT config MINHZ must be <", check_context=True)
        limit = int(re.search(r"< (\d+)Hz", m.text).group(1))
        self.set_parameter("FFT_MINHZ", limit - 1)
        self.delay_sim_time(5, reason="let the FFT's 1Hz update run several times")
        self.wait_ready_to_arm(timeout=30)

        self.set_parameters({
            "FFT_MAXHZ": 300,
            "FFT_MINHZ": 50,
        })
        self.wait_ready_to_arm()

    def ScriptedArmingChecksAppletRally(self):
        """ Applet for Arming Checks will prevent a vehicle from arming based on scripted checks
            """
        self.start_subtest("Scripted Arming Checks Applet validation")
        self.context_collect("STATUSTEXT")

        """Initialize the FC"""
        self.set_parameter("SCR_ENABLE", 1)
        self.install_applet_script_context("arming-checks.lua")
        self.reboot_sitl()
        self.wait_ekf_happy()
        self.wait_text("ArduPilot Ready", check_context=True)
        self.wait_text("Arming Checks .* loaded", timeout=30, check_context=True, regex=True)

        self.start_subsubtest("ArmCk: MAV_SYSID not set")
        self.progress("Currently SYSID is %f" % self.get_parameter('MAV_SYSID'))
        self.wait_text("ArmCk: warn: MAV_SYSID not set", timeout=30, check_context=True, regex=True)
        """ disable the SYSID check, since autotest doesn't like changing the sysid"""
        self.set_parameters({
            "ARM_SYSID": -1,
            "ARM_FOLL_SYSID": -1,
            "ARM_FOLL_SYSID_X": -1,
            "ARM_FOLL_OFS_DEF": -1,
            "ARM_P_SCALING": -1,
        })

        self.start_subsubtest("ArmCk: Rally Point must be < ARM_V_RALLY_MAX meters away")
        self.progress("Currently RALLY_LIMIT_KM is %f" % self.get_parameter('RALLY_LIMIT_KM'))
        loc = self.offset_location_ne(self.home_position_as_location(), 6500, -50)
        loc.set_alt_m(100, AltFrame.ABOVE_HOME)
        self.upload_rally_points_from_locations([loc])
        self.wait_text("warn: Rally too far", check_context=True)
        self.set_parameter("RALLY_LIMIT_KM", 7)
        self.wait_text("clear: Rally too far", check_context=True)

    def PlaneFollowAppletSanity(self):
        '''PLane Follow Sanity Check, not a detailed test'''
        self.start_subtest("Plane Follow Script Load and Start")

        self.install_applet_script_context("plane_follow.lua")
        self.install_script_module_context(self.script_modules_source_path("pid.lua"), "pid.lua")
        self.install_script_module_context(self.script_modules_source_path("mavlink_attitude.lua"), "mavlink_attitude.lua")
        self.install_mavlink_module_context()

        self.set_parameters({
            "SCR_ENABLE": 1,
            "SIM_SPEEDUP": 20, # need to give some cycles to lua
            "RC7_OPTION": 301,
        })

        self.context_collect("STATUSTEXT")

        self.reboot_sitl()

        self.wait_text("Plane Follow .* script loaded", timeout=30, regex=True, check_context=True)

        self.wait_ready_to_arm()
        self.set_rc(7, 2000)
        self.wait_text("PFollow: must be armed", check_context=True)
        self.set_rc(7, 1000)
        self.arm_vehicle()
        self.set_rc(7, 2000)
        self.wait_text("PFollow: enabled", check_context=True)
        self.set_rc(7, 1000)
        self.wait_text("PFollow: disabled", check_context=True)
        # switched off while armed, follow hands the vehicle to FOLLP_EXIT_MODE
        self.wait_mode("LOITER")

        # a mode chosen while follow was on is kept when follow is switched off
        self.context_clear_collection("STATUSTEXT")
        self.set_rc(7, 2000)
        self.wait_text("PFollow: enabled", check_context=True)
        self.change_mode("FBWA")
        self.set_rc(7, 1000)
        self.wait_text("PFollow: disabled", check_context=True)
        self.delay_sim_time(2, "any mode change")
        self.assert_mode("FBWA")
        self.disarm_vehicle()

        self.reboot_sitl()

    def PlaneFollowAppletFollowOff(self):
        '''Plane Follow: Follow On and Off in flight, FOLLP_EXIT_MODE, a GUIDED that follow has left, a fence's GUIDED'''
        self.install_applet_script_context("plane_follow.lua")
        self.install_script_module_context(self.script_modules_source_path("pid.lua"), "pid.lua")
        self.install_script_module_context(self.script_modules_source_path("mavlink_attitude.lua"), "mavlink_attitude.lua")
        self.install_mavlink_module_context()

        self.set_parameters({
            "SCR_ENABLE": 1,
            "SIM_SPEEDUP": 20, # need to give some cycles to lua
            "RC7_OPTION": 301,
        })

        self.context_collect("STATUSTEXT")

        self.reboot_sitl()

        self.wait_text("Plane Follow .* script loaded", timeout=30, regex=True, check_context=True)

        self.takeoff(alt=50, mode="TAKEOFF")

        self.start_subtest("Follow Off uses a FOLLP_EXIT_MODE changed after the script has loaded")
        self.set_parameter("FOLLP_EXIT_MODE", 11)  # RTL
        self.set_rc(7, 2000)
        self.wait_text("PFollow: enabled", check_context=True)
        self.wait_mode("GUIDED")
        self.set_rc(7, 1000)
        self.wait_text("PFollow: disabled", check_context=True)
        self.wait_mode("RTL")

        self.start_subtest("Follow On in a GUIDED set by the ground station: Follow Off still uses FOLLP_EXIT_MODE")
        self.context_clear_collection("STATUSTEXT")
        self.change_mode("GUIDED")
        self.set_rc(7, 2000)
        self.wait_text("PFollow: enabled", check_context=True)
        self.set_rc(7, 1000)
        self.wait_text("PFollow: disabled", check_context=True)
        self.wait_mode("RTL")

        self.start_subtest("Leaving GUIDED ends following, even if a later GUIDED has the same source")
        self.context_clear_collection("STATUSTEXT")
        self.change_mode("GUIDED")
        self.set_rc(7, 2000)
        self.wait_text("PFollow: enabled", check_context=True)
        self.set_rc_from_map({
            2: 1500,
            3: 1500,
        })
        self.change_mode("FBWA")
        self.wait_text("PFollow: paused", check_context=True)
        self.change_mode("GUIDED")
        self.context_clear_collection("STATUSTEXT")
        self.delay_sim_time(2, "follow to look for its target, if it resumes")
        if self.statustext_in_collections("PFollow: no target") is not None:
            raise NotAchievedException("Following resumed without a new Follow On")
        self.set_rc(7, 1000)
        self.wait_text("PFollow: disabled", check_context=True)
        self.delay_sim_time(2, "any mode change")
        self.assert_mode("GUIDED")

        # until a new Follow On: then Follow Off uses FOLLP_EXIT_MODE again
        self.context_clear_collection("STATUSTEXT")
        self.set_rc(7, 2000)
        self.wait_text("PFollow: enabled", check_context=True)
        self.set_rc(7, 1000)
        self.wait_text("PFollow: disabled", check_context=True)
        self.wait_mode("RTL")

        self.start_subtest("Follow Off switches follow off, and reports it, when FOLLP_EXIT_MODE fails")
        # 11.5 is not a mode number, and Plane has no mode 9
        for exit_mode in 11.5, 9:
            self.context_clear_collection("STATUSTEXT")
            self.set_parameter("FOLLP_EXIT_MODE", exit_mode)
            self.set_rc(7, 2000)
            self.wait_text("PFollow: enabled", check_context=True)
            self.set_rc(7, 1000)
            self.wait_text("PFollow: disabled", check_context=True)
            self.wait_text("PFollow: FOLLP_EXIT_MODE %g failed" % exit_mode, check_context=True)
            self.assert_mode("GUIDED")
        self.set_parameter("FOLLP_EXIT_MODE", 11)  # RTL

        self.start_subtest("Follow Off leaves a GUIDED alone that a fence breach set after a mode change")
        self.context_clear_collection("STATUSTEXT")
        self.set_rc(7, 2000)
        self.wait_text("PFollow: enabled", check_context=True)
        self.wait_mode("GUIDED")
        self.set_rc_from_map({
            2: 1500,
            3: 1500,
        })
        self.change_mode("FBWA")
        self.set_parameters({
            "FENCE_TYPE": 1,  # maximum altitude
            "FENCE_ALT_MAX": 15,
            "FENCE_RET_ALT": 50,  # above the maximum, so that the breach lasts
            "FENCE_ACTION": 6,  # GUIDED
            "FENCE_OPTIONS": 0,
        })
        self.do_fence_enable()
        self.wait_mode("GUIDED")
        self.set_rc(7, 1000)
        self.wait_text("PFollow: disabled", check_context=True)
        self.delay_sim_time(2, "any mode change")
        self.assert_mode("GUIDED")

        self.start_subtest("Follow On does not take that fence recovery over, not even once the breach has cleared")
        self.set_parameter("FENCE_ALT_MAX", 200)
        self.delay_sim_time(2, "the breach to clear")
        self.context_clear_collection("STATUSTEXT")
        self.set_rc(7, 2000)
        self.wait_text("PFollow: not enabled, in fence recovery", check_context=True)
        self.set_rc(7, 1000)
        self.delay_sim_time(2, "any mode change")
        self.assert_mode("GUIDED")

        self.start_subtest("Follow On is refused while a fence is breached in a GUIDED set by the ground station")
        # this GUIDED keeps its mode reason, so only the breach tells
        self.do_fence_disable()
        self.wait_mode("FBWA")
        self.change_mode("GUIDED")
        self.set_parameter("FENCE_ALT_MAX", 15)
        self.context_clear_collection("STATUSTEXT")
        self.do_fence_enable()
        self.wait_text("fence breached", check_context=True)
        self.set_rc(7, 2000)
        self.wait_text("PFollow: not enabled, in fence recovery", check_context=True)
        self.set_rc(7, 1000)
        self.delay_sim_time(2, "any mode change")
        self.assert_mode("GUIDED")

        self.start_subtest("Follow stays off when the vehicle refuses GUIDED")
        # here in the fence's RTL with FENCE_OPTIONS bit 0 set: no mode changes while a fence is breached
        self.do_fence_disable()
        self.change_mode("FBWA")
        self.set_parameters({
            "FENCE_ACTION": 1,  # RTL
            "FENCE_OPTIONS": 1,
        })
        self.do_fence_enable()
        self.wait_mode("RTL")
        self.set_rc(7, 2000)
        self.wait_text("PFollow: not enabled, GUIDED refused", check_context=True)
        self.set_rc(7, 1000)
        self.assert_mode("RTL")

        self.do_fence_disable()
        self.zero_throttle()
        self.disarm_vehicle(force=True)
        self.reboot_sitl()

    def PlaneFollowApplet(self):
        '''Test plane_follow.lua applet against a second live SITL target'''
        self.run_plane_follow_applet()

    def PlaneFollowAppletTurnOffset(self):
        '''Test plane_follow.lua with a lateral offset through the target's turns'''
        MAX_ROLL_AMPLIFICATION = 1.5
        MAX_TURN_HEADING_ERROR_DEG = 12
        # offset relative to the target's heading, off to the side so that
        # the follower is on the inside or outside of each turn.
        # Roll response, navigation and roll limits close to those of the
        # bushranger flown in PteroSim, with the target limited to 20 degrees
        # of roll and its roll made to ring by +-5 degrees at about 0.3Hz
        # while it turns, as that vehicle's did.  A follower that amplifies
        # the target's roll ringing fails the roll amplification limit.
        self.run_plane_follow_applet(
            FOLL_OFS_TYPE=1,
            FOLL_OFS_X=-15,
            FOLL_OFS_Y=15,
            enforce_offset=False,
            follower_params={
                "ROLL_LIMIT_DEG": 40,
                "RLL2SRV_TCONST": 0.6,
                "NAVL1_PERIOD": 19,
                "NAVL1_DAMPING": 0.9,
                "AIRSPEED_MIN": 19,
                "AIRSPEED_MAX": 26,
            },
            target_params={
                "ROLL_LIMIT_DEG": 20,
                "RLL2SRV_TCONST": 0.6,
                "NAVL1_PERIOD": 19,
                "NAVL1_DAMPING": 0.9,
            },
            lead_roll_wobble_deg=5,
            max_roll_amplification=MAX_ROLL_AMPLIFICATION,
            max_turn_heading_error_deg=MAX_TURN_HEADING_ERROR_DEG,
        )

    def run_plane_follow_applet(self, FOLL_OFS_TYPE=0, FOLL_OFS_X=50, FOLL_OFS_Y=0, enforce_offset=True,
                                follower_params=None, target_params=None, lead_roll_wobble_deg=0,
                                max_roll_amplification=None, max_turn_heading_error_deg=None):
        '''run the dual-SITL plane_follow.lua test.  FOLL_OFS_TYPE 0 is
        north/east/down, 1 is relative to the target's heading.  Without
        enforce_offset the offset error is reported per target leg but does
        not fail the test.  The follower's heading error and roll oscillation
        while the target turns are always reported.  follower_params and
        target_params are extra parameters for each vehicle.  With
        lead_roll_wobble_deg the target's ROLL_LIMIT_DEG (which must be in
        target_params) is alternated by that much every
        WOBBLE_HALF_PERIOD_S, which makes its roll ring while it turns.  If
        max_roll_amplification is given the follower's roll oscillation must
        stay below that multiple of the target's.  If
        max_turn_heading_error_deg is given the mean difference between the
        follower's and the target's heading while the target turns must stay
        below it.'''
        FOLL_OFS_Z = -10
        # the target is turning when its heading changes faster than this
        TURNING_RATE_DEG_S = 5
        HEADING_SAMPLE_INTERVAL_S = 0.5
        HEADING_SAMPLE_TIMEOUT_S = 10
        # roll is compared with its average over this many samples
        ROLL_AVERAGE_SAMPLES = 8
        WOBBLE_HALF_PERIOD_S = 1.65
        FOLL_DIST_MAX = 1000
        # Airspeed envelope both vehicles fly.  The defaults claim 10..30 but
        # this airframe flies no slower than about 16.2m/s and tops out a
        # little over 31, so state what it can really do -- see the comment
        # where these are set below.  AIRSPEED_MIN and AIRSPEED_MAX are
        # integer parameters.  Cruise sits at the midpoint so the follower has
        # the same authority to fall back as it has to catch up.
        AIRSPEED_MIN = 17
        AIRSPEED_MAX = 31
        AIRSPEED_CRUISE = (AIRSPEED_MIN + AIRSPEED_MAX) / 2
        # Cruise the target below that midpoint.  The follower is the same
        # airframe, so it only has speed in hand to close a gap while the
        # target is flying slower than the speed the follower can reach.
        TARGET_AIRSPEED_CRUISE = 22
        MAX_FOLLOW_DISTANCE_M = FOLL_OFS_X + 400
        OFFSET_CONVERGE_M = 30
        # The target cannot hold a fixed heading during the staging loiter.
        # Require the full tracking tolerance after releasing it onto a leg.
        LOITER_ACQUIRE_M = 60
        # OFFSET_VIOLATION_STREAK/DISTANCE_VIOLATION_STREAK: consecutive
        # over-threshold reports required before failing; absorbs one-off
        # timing/CPU-contention blips on loaded CI runners without masking
        # real divergence
        OFFSET_VIOLATION_STREAK = 2
        DISTANCE_VIOLATION_STREAK = 2
        REPORT_INTERVAL_S = 5       # periodic distance reports
        MISSION_TIMEOUT_S = 1200    # max time to allow mission to run
        ACQUIRE_TIME_S = 120
        # a follower that is still closing keeps beating its best offset error;
        # NO_PROGRESS_S without doing so by at least PROGRESS_MARGIN_M means it
        # has stopped closing rather than merely being slow about it
        NO_PROGRESS_S = 60
        PROGRESS_MARGIN_M = 5
        TCP_STREAMRATE_HZ = 4  # see set_streamrate() call below
        # Wall-clock gap between reads.  A vehicle stops itself once 1024
        # bytes are waiting on its serial0 queue, and at a high speedup the
        # two vehicles produce that in a few milliseconds, so this bounds how
        # long either is left unread while we are not blocked on anything.
        DRAIN_INTERVAL_S = 0.005
        SETTLE_REPORTS = 4          # number of distance reports after a waypoint before checking the offset
        # The follower also has to settle again if one simulator is held up,
        # which moves the vehicles' clocks apart
        MAX_CLOCK_CHANGE_S = 1
        MIN_CHECKED_FRACTION = 0.5  # of the reports since the first waypoint

        target_sitl = None
        target_mav = None
        target_sysid = 2
        target_arm_attempted = False
        follower_arm_attempted = False

        try:
            # ------------------------------------------------------------
            # 1. Configure the PRIMARY autotest vehicle as the FOLLOWER
            # ------------------------------------------------------------
            # Mission upload ACKs can be dropped when SERIAL0 is busy.
            # Set up both vehicles at a lower rate, then accelerate the flight.
            follow_speedup = self.speedup
            self.context_set_speedup(5)
            self.progress("Configuring primary vehicle as FOLLOWER")
            self.install_applet_script_context("plane_follow.lua")
            self.install_script_module_context(
                self.script_modules_source_path("pid.lua"), "pid.lua")
            self.install_script_module_context(
                self.script_modules_source_path("mavlink_attitude.lua"),
                "mavlink_attitude.lua")
            self.install_mavlink_module_context()

            self.set_parameters({
                "SERIAL5_PROTOCOL": 2,
                "SCR_ENABLE": 1,
                # The applet clamps the airspeed it commands to
                # AIRSPEED_MIN..AIRSPEED_MAX, so those have to describe what
                # the airframe can actually fly or it spends its time asking
                # for speeds the vehicle never reaches.  Measured from the
                # applet's own logs, this model flies no slower than about
                # 16.2m/s and reaches a little over 31, where the defaults
                # claim 10 and 30 -- it was commanding 10 and flying 16.
                # These are read once when the script loads, so they have to
                # be set before the reboot below.
                "AIRSPEED_MIN": AIRSPEED_MIN,
                "AIRSPEED_MAX": AIRSPEED_MAX,
                "AIRSPEED_CRUISE": AIRSPEED_CRUISE,
                "FOLL_ENABLE": 1,
                "FOLL_SYSID": target_sysid,
                "FOLL_OFS_TYPE": FOLL_OFS_TYPE,
                "FOLL_OFS_X": FOLL_OFS_X,
                "FOLL_OFS_Y": FOLL_OFS_Y,
                "FOLL_OFS_Z": FOLL_OFS_Z,
                "FOLL_ALT_TYPE": 1,
                "FOLL_DIST_MAX": FOLL_DIST_MAX,
                "RC7_OPTION": 301,
            })
            if follower_params:
                self.set_parameters(follower_params)

            self.context_collect('STATUSTEXT')

            # restart the primary vehicle with serial5 on multicast;
            # this restarts SITL, so the script loads on this boot
            self.customise_SITL_commandline(['--serial5=mcast:'])
            self.progress("SIM_SPEEDUP after restart = %f" % self.get_parameter("SIM_SPEEDUP"))
            self.set_parameter("MAV4_OPTIONS", 2)   # now the param exists

            self.reboot_sitl()                       # MAVn_OPTIONS is RebootRequired

            self.wait_text(
                "Plane Follow .* script loaded",
                timeout=30,
                regex=True,
                check_context=True,
            )
            # The follower streams telemetry at the *simulated* rate, so the
            # default 10Hz becomes 300Hz of wall-clock traffic at thirty
            # times realtime.  When the harness cannot read that fast enough
            # SITL stops the vehicle's main loop until its serial0 queue
            # drains (SITL_State.cpp), which freezes this vehicle's clock
            # while the target's keeps running -- the two then disagree about
            # how much time has passed and the target flies away from a
            # follower that cannot catch what it can no longer see moving.
            # This test reads position every few seconds, so ask for less.
            self.set_streamrate(TCP_STREAMRATE_HZ)

            # ------------------------------------------------------------
            # 2. Start the TARGET (sysid=2, instance 1)
            # ------------------------------------------------------------
            target_sitl, target_mav = self.start_additional_vehicle(
                instance=1,
                sysid=target_sysid,
                model='plane',
                rundir=self.buildlogs_path('PlaneFollowApplet-target'),
                defaults_filepath=os.path.join(
                    util.reltopdir('Tools/autotest/models'), 'plane.parm'),
                customisations=['--serial5=mcast:'],
                param_defaults={
                    **(target_params or {}),
                    "SERIAL5_PROTOCOL": 2,
                    # Same airspeed envelope as the follower, but cruising
                    # slower than it so the follower can close a gap.
                    "AIRSPEED_MIN": AIRSPEED_MIN,
                    "AIRSPEED_MAX": AIRSPEED_MAX,
                    "AIRSPEED_CRUISE": TARGET_AIRSPEED_CRUISE,
                    # Keep the control link free for command and mission replies.
                    **{f"MAV1_{stream}": TCP_STREAMRATE_HZ for stream in
                       ("RAW_SENS", "EXT_STAT", "RC_CHAN", "RAW_CTRL",
                        "POSITION", "EXTRA1", "EXTRA2", "EXTRA3")},
                    # MAVn_ params are numbered by MAVLink channel, in
                    # serial-port order: SERIAL0=MAV1, SERIAL1=MAV2,
                    # SERIAL2=MAV3, SERIAL5=MAV4.  We want position and
                    # attitude streamed on the multicast link (SERIAL5):
                    "MAV4_POSITION": 10,
                    "MAV4_EXTRA1": 10,
                    "MAV4_EXTRA3": 2,
                    "MAV4_OPTIONS": 2,
                },
            )

            # the suite only prints messages from the vehicle under test
            def print_target_statustext(conn, m):
                if m.get_type() == 'STATUSTEXT':
                    self.progress("TARGET: %s" % m.text)
            target_mav.message_hooks.append(print_target_statustext)

            for pname in ("MAV4_POSITION", "MAV4_EXTRA1", "MAV4_OPTIONS", "SIM_SPEEDUP"):
                self.progress("TARGET %s = %f" % (pname, self.get_parameter(pname, mav=target_mav)))

            self.progress("Sniffing multicast for target telemetry")
            group = "239.255.145.50"
            interface = os.environ.get("SITL_MULTICAST_IF_ADDR") or "0.0.0.0"
            decoder = mavutil.mavlink.MAVLink(None)
            decoder.robust_parsing = True
            seen = set()
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP) as listener:
                listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                listener.bind(("" if sys.platform == "cygwin" else group, 14550))
                listener.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP,
                                    socket.inet_aton(group) + socket.inet_aton(interface))
                listener.settimeout(DRAIN_INTERVAL_S)
                deadline = time.monotonic() + 10
                while target_sysid not in seen and time.monotonic() < deadline:
                    self.drain_all_pexpects()
                    self.drain_additional_connections()
                    try:
                        data = listener.recv(4096)
                    except socket.timeout:
                        continue
                    for message in decoder.parse_buffer(data) or []:
                        if message.get_type() == 'GLOBAL_POSITION_INT':
                            seen.add(message.get_srcSystem())
            if target_sysid not in seen:
                raise NotAchievedException("No GLOBAL_POSITION_INT from target on multicast (seen %s)" % sorted(seen))
            self.progress("mcast: GLOBAL_POSITION_INT from target seen")

            # Mission files in Tools/autotest/ArduPlane_Tests/PlaneFollowApplet/:
            #   ap1.txt        - follower's mission
            #   ap1_target.txt - target's mission: TAKEOFF, then NAV_LOITER_UNLIM
            #                    ~250m north of home at 100m AGL (item 2), then the
            #                    original cross-country legs (items 3+).  The loiter
            #                    is unlimited, so the target stays near home until
            #                    the test explicitly releases it with
            #                    DO_SET_MISSION_CURRENT.

            def wait_airborne(mav_conn, label, min_alt_m=30, timeout=120):
                tstart = self.get_sim_time(mav=mav_conn)
                while True:
                    if self.get_sim_time_cached(mav=mav_conn) - tstart > timeout:
                        raise AutoTestTimeoutException(
                            "%s did not reach %um AGL" % (label, min_alt_m))
                    gpi = self.assert_receive_message(
                        'GLOBAL_POSITION_INT',
                        mav=mav_conn,
                        timeout=5,
                        delay_fn=self.drain_all_pexpects,
                    )
                    alt_rel_m = gpi.relative_alt * 1e-3
                    self.progress("%s altitude: %.1fm AGL" % (label, alt_rel_m))
                    if alt_rel_m >= min_alt_m:
                        self.progress("%s is airborne" % label)
                        return

            # ------------------------------------------------------------
            # 4. Launch TARGET into AUTO; it will take off and then loiter
            #    ~250m from home until released
            # ------------------------------------------------------------
            self.start_subtest("Launch TARGET vehicle into AUTO (loiter near home)")
            target_arm_attempted = True  # prearm timeout may attempt a diagnostic arm
            self.wait_ready_to_arm(mav=target_mav, target_sysid=target_sysid)
            self.load_mission_from_filepath(
                os.path.join(testdir, "ArduPlane_Tests/PlaneFollowApplet", "ap1_target.txt"),
                target_system=target_sysid,
                target_component=1,
                strict=True,
                mav=target_mav,
            )
            self.change_mode("AUTO", mav=target_mav, mav_sysid=target_sysid)
            self.arm_vehicle(mav=target_mav, target_sysid=target_sysid)
            wait_airborne(target_mav, "TARGET")

            # ------------------------------------------------------------
            # 5. Launch FOLLOWER into AUTO
            # ------------------------------------------------------------
            self.start_subtest("Launch FOLLOWER vehicle into AUTO")
            follower_arm_attempted = True
            self.wait_ready_to_arm()
            self.load_mission_from_filepath(
                os.path.join(testdir, "ArduPlane_Tests/PlaneFollowApplet", "ap1.txt"),
                target_system=self.sysid_thismav(),
                target_component=1,
                strict=True,
            )
            self.change_mode("AUTO")
            self.arm_vehicle()
            wait_airborne(self.mav, "FOLLOWER")

            for _ in range(3):
                target_mav.mav.param_set_send(target_sysid, target_mav.target_component,
                                              b"SIM_SPEEDUP", follow_speedup,
                                              mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
                if self.get_parameter("SIM_SPEEDUP", mav=target_mav) == follow_speedup:
                    break
            else:
                raise NotAchievedException("Could not set TARGET SIM_SPEEDUP to %u" % follow_speedup)
            self.context_set_speedup(follow_speedup)
            self.progress("Both vehicles are now running at %ux" % follow_speedup)

            # A vehicle stops while 1024 bytes are waiting on its serial0
            # queue, so stop the streams this test does not read.
            messages_to_keep = frozenset([
                "ATTITUDE",
                "GLOBAL_POSITION_INT",
                "HEARTBEAT",
                "MISSION_CURRENT",
                "RC_CHANNELS",
                "SYSTEM_TIME",
            ])
            for conn, sysid in (self.mav, self.sysid_thismav()), (target_mav, target_sysid):
                for name in set(conn.messages) - messages_to_keep:
                    message_id = getattr(mavutil.mavlink, "MAVLINK_MSG_ID_%s" % name, None)
                    if message_id is None:
                        continue
                    # not acknowledged: a lost request only costs bandwidth
                    conn.mav.command_long_send(
                        sysid, 1, mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
                        0, message_id, -1, 0, 0, 0, 0, 0)

            def vehicle_separation_m():
                follower_gpi = self.assert_receive_message(
                    'GLOBAL_POSITION_INT', timeout=5)
                target_gpi = self.assert_receive_message(
                    'GLOBAL_POSITION_INT',
                    mav=target_mav,
                    timeout=5,
                    delay_fn=self.drain_all_pexpects,
                )
                follower_loc = Location.latlon_only(
                    follower_gpi.lat * 1e-7,
                    follower_gpi.lon * 1e-7,
                )
                target_loc = Location.latlon_only(
                    target_gpi.lat * 1e-7,
                    target_gpi.lon * 1e-7,
                )
                return self.get_distance(follower_loc, target_loc)

            # with the target loitering near home, separation must already
            # be inside FOLL_DIST_MAX or follow cannot engage
            sep = vehicle_separation_m()
            self.progress("Separation at follow-enable: %.1fm" % sep)
            if sep > FOLL_DIST_MAX:
                raise NotAchievedException(
                    "Separation %.1fm exceeds FOLL_DIST_MAX %.0fm at enable; "
                    "loitering-target geometry is broken" % (sep, FOLL_DIST_MAX))

            def latest_gpi(mav_conn):
                '''return the most recently received GLOBAL_POSITION_INT on
                mav_conn, discarding any older ones still queued.

                Both vehicles emit position at the simulation rate, so at high
                SIM_SPEEDUP they arrive far faster than this Python loop
                consumes them.  Taking the next queued message would then
                report where a vehicle was, not where it is, and that lag
                grows without bound as the backlog builds -- the separation
                computed below would climb steadily even while the two
                vehicles are holding station perfectly.

                Read from the connection's cache rather than returning what
                the drain above saw: the suite drains the vehicles it is not
                waiting on, so the stream may already have been consumed
                elsewhere.  Returns None only until the first one arrives.
                '''
                while mav_conn.recv_match(
                        type='GLOBAL_POSITION_INT', blocking=False) is not None:
                    pass
                return mav_conn.messages.get('GLOBAL_POSITION_INT', None)

            def clock_difference_s():
                '''return how far the follower's clock is ahead of the target's'''
                follower_gpi = latest_gpi(self.mav)
                target_gpi = latest_gpi(target_mav)
                return (follower_gpi.time_boot_ms - target_gpi.time_boot_ms) * 1.0e-3

            def follow_offset_error_m():
                follower_gpi = latest_gpi(self.mav)
                if follower_gpi is None:
                    follower_gpi = self.assert_receive_message(
                        'GLOBAL_POSITION_INT', timeout=5)
                target_gpi = latest_gpi(target_mav)
                if target_gpi is None:
                    target_gpi = self.assert_receive_message(
                        'GLOBAL_POSITION_INT',
                        mav=target_mav,
                        timeout=5,
                        delay_fn=self.drain_all_pexpects,
                    )
                follower_loc = Location.latlon_only(
                    follower_gpi.lat * 1e-7,
                    follower_gpi.lon * 1e-7,
                )
                target_loc = Location.latlon_only(
                    target_gpi.lat * 1e-7,
                    target_gpi.lon * 1e-7,
                )
                separation = self.get_distance(follower_loc, target_loc)
                ofs_n = FOLL_OFS_X
                ofs_e = FOLL_OFS_Y
                if FOLL_OFS_TYPE == 1:
                    # rotate the body-frame offset by the target's heading
                    heading = math.radians(target_gpi.hdg * 0.01)
                    ofs_n = FOLL_OFS_X * math.cos(heading) - FOLL_OFS_Y * math.sin(heading)
                    ofs_e = FOLL_OFS_X * math.sin(heading) + FOLL_OFS_Y * math.cos(heading)
                expected_loc = self.offset_location_ne(target_loc, ofs_n, ofs_e)
                follower_alt = follower_gpi.alt * 1e-3
                target_alt = target_gpi.alt * 1e-3
                vertical_error = follower_alt - (target_alt - FOLL_OFS_Z)
                offset_error = math.hypot(self.get_distance(follower_loc, expected_loc), vertical_error)
                return separation, offset_error, follower_alt, target_alt

            # ------------------------------------------------------------
            # 6. Enable Follow mode; target is loitering close by
            # ------------------------------------------------------------
            self.start_subtest("Enable Follow mode on FOLLOWER via RC7")
            self.set_rc(7, 2000)
            self.wait_text("PFollow: enabled", check_context=True, timeout=10)

            self.progress("Waiting %us for follower to acquire loitering target" %
                          ACQUIRE_TIME_S)

            self.progress("Waiting for follower to get within %.0fm of the loitering offset" % LOITER_ACQUIRE_M)
            tstart = self.get_sim_time()
            last_update = tstart
            # Poll cached time once both vehicles are flying. get_sim_time()
            # pauses only the primary while draining, and the two clocks drift.

            while True:
                if self.get_sim_time_cached() - tstart > ACQUIRE_TIME_S:
                    raise AutoTestTimeoutException(
                        "Follower failed to acquire loitering target within %us" % ACQUIRE_TIME_S)
                self.drain_all_pexpects()
                now = self.get_sim_time_cached()
                sep, ofs_err, follower_alt, target_alt = follow_offset_error_m()
                if now - last_update >= 5:
                    self.progress("Acquiring: separation=%.1fm offset_error=%.1fm (%.0fs elapsed)" % (
                        sep, ofs_err, now - tstart))
                    last_update = now
                if ofs_err <= LOITER_ACQUIRE_M:
                    self.progress("Follower acquired target: separation=%.1fm offset_error=%.1fm after %.0fs" % (
                        sep, ofs_err, now - tstart))
                    break
                time.sleep(DRAIN_INTERVAL_S)

            sep, ofs_err, follower_alt, target_alt = follow_offset_error_m()
            self.progress("Separation after acquisition: %.1fm, offset error: %.1fm" %
                          (sep, ofs_err))
            if sep > FOLL_DIST_MAX:
                raise NotAchievedException(
                    "Follower failed to acquire loitering target "
                    "(%.1fm > FOLL_DIST_MAX %.0fm)" % (sep, FOLL_DIST_MAX))

            # ------------------------------------------------------------
            # 7. Release target into cross-country mission and monitor
            # ------------------------------------------------------------
            self.start_subtest("Release TARGET into cross-country mission")

            sep, ofs_err, follower_alt, target_alt = follow_offset_error_m()
            self.progress("Separation at release: %.1fm offset_error=%.1fm" % (sep, ofs_err))

            # skip the loiter item (item 2) and jump to the first nav leg
            self.set_current_waypoint(3, target_sysid=target_sysid, mav=target_mav)

            # give the follower time to react to the target starting to move
            # before we begin enforcing distance limits
            self.progress("Waiting for follower to re-acquire moving target")
            tstart = self.get_sim_time()
            # Both vehicles are separate SITL processes, each free-running at
            # whatever rate the host gives it, with nothing tying their clocks
            # together.  If the target's simulated clock outruns the
            # follower's it covers ground the follower cannot make up, and no
            # amount of chasing closes the gap -- so measure the two clocks
            # and say so, rather than reporting it as a failure to follow.
            target_tstart = self.get_sim_time(mav=target_mav)
            last_acquire_report = tstart
            best_error = None
            best_error_time = tstart
            while self.get_sim_time_cached() - tstart < ACQUIRE_TIME_S:
                self.drain_all_pexpects()
                sep, ofs_err, follower_alt, target_alt = follow_offset_error_m()
                if ofs_err <= OFFSET_CONVERGE_M:
                    self.progress(
                        "Follower re-acquired moving target: "
                        "separation=%.1fm offset_error=%.1fm after %.0fs" % (
                            sep, ofs_err, self.get_sim_time_cached() - tstart))
                    break
                now = self.get_sim_time_cached()
                # A follower that is closing on the commanded offset will
                # keep reducing its best offset error.  One that has stopped closing altogether -- for
                # instance holding the target's heading and flying alongside
                # rather than turning toward it -- will not, and would
                # otherwise sit here until the timeout and report only that
                # 120s had passed.  Say which of the two happened.
                if best_error is None or ofs_err < best_error - PROGRESS_MARGIN_M:
                    best_error = ofs_err
                    best_error_time = now
                elif now - best_error_time > NO_PROGRESS_S:
                    follower_elapsed = now - tstart
                    target_elapsed = self.get_sim_time_cached(mav=target_mav) - target_tstart
                    skew = target_elapsed / follower_elapsed if follower_elapsed > 0 else 0
                    raise NotAchievedException(
                        "Follower stopped closing on the offset: error "
                        "%.1fm, no improvement on its best of %.1fm for %us "
                        "(wanted within %.0fm of the commanded offset). In that "
                        "time the target's clock advanced %.0fs against the "
                        "follower's %.0fs (%.2fx). The two vehicles are "
                        "separate processes with nothing tying their clocks "
                        "together, so a target whose simulated clock outruns "
                        "the follower's covers ground the follower is never "
                        "given the time to cover: anything much above 1.0x "
                        "here is that, not a failure to follow" % (
                            ofs_err, best_error, NO_PROGRESS_S, OFFSET_CONVERGE_M,
                            target_elapsed, follower_elapsed, skew))
                if now - last_acquire_report > REPORT_INTERVAL_S:
                    last_acquire_report = now
                    self.progress(
                        "Re-acquiring: separation=%.1fm offset_error=%.1fm "
                        "best=%.1fm elapsed=%.0fs" % (
                            sep, ofs_err, best_error, now - tstart))
                time.sleep(DRAIN_INTERVAL_S)
            else:
                raise AutoTestTimeoutException(
                    "Follower failed to re-acquire moving target within %us" % ACQUIRE_TIME_S)

            leg_errors = {}
            heading_samples = []
            last_wobble_change = None
            wobble_high = False
            last_heading_sample = None
            last_sample_ms = (None,) * 4
            converged_reported = False
            last_target_wp = 3
            last_wp_time = None
            reports_since_settle_start = 0
            last_clock_difference = None
            num_reports = 0
            num_checked_reports = 0
            offset_violation_streak = 0
            distance_violation_streak = 0
            final_wp = 10

            # drain all buffered messages from target before monitoring
            while target_mav.recv_match(blocking=False) is not None:
                pass

            tstart = self.get_sim_time()
            last_report = tstart
            self.progress("Monitoring loop start: sim_time=%.1f" % tstart)
            while True:
                if self.get_sim_time_cached() - tstart >= MISSION_TIMEOUT_S:
                    sep, ofs_err, follower_alt, target_alt = follow_offset_error_m()
                    raise AutoTestTimeoutException(
                        "Mission did not complete within %us: "
                        "last_wp=%u final_wp=%u separation=%.1fm offset_error=%.1fm" % (
                            MISSION_TIMEOUT_S, last_target_wp, final_wp, sep, ofs_err))
                self.drain_all_pexpects()

                # check for target waypoint advances
                # cache, not the stream: the suite drains connections it
                # is not waiting on, so a blocking wait elsewhere may have
                # taken this message before we looked
                while target_mav.recv_match(
                        type='MISSION_CURRENT', blocking=False) is not None:
                    pass
                mav_wp = target_mav.messages.get('MISSION_CURRENT', None)
                if mav_wp is not None and mav_wp.seq != last_target_wp:
                    last_target_wp = mav_wp.seq
                    last_wp_time = self.get_sim_time_cached()
                    reports_since_settle_start = 0
                    offset_violation_streak = 0
                    distance_violation_streak = 0
                    self.progress("TARGET reached waypoint %u (final_wp=%u)" % (mav_wp.seq, final_wp))
                    if mav_wp.seq >= final_wp:
                        self.progress("TARGET reached final waypoint, mission complete")
                        break  # <-- normal successful exit

                # sample both headings to measure how well the follower tracks the target through turns
                now = self.get_sim_time_cached()
                if last_heading_sample is None or now - last_heading_sample >= HEADING_SAMPLE_INTERVAL_S:
                    follower_gpi = latest_gpi(self.mav)
                    target_gpi = latest_gpi(target_mav)
                    while self.mav.recv_match(type='ATTITUDE', blocking=False) is not None:
                        pass
                    follower_att = self.mav.messages.get('ATTITUDE', None)
                    while target_mav.recv_match(type='ATTITUDE', blocking=False) is not None:
                        pass
                    target_att = target_mav.messages.get('ATTITUDE', None)
                    sample_ms = tuple(m.time_boot_ms if m is not None else None
                                      for m in (follower_att, target_att, follower_gpi, target_gpi))
                    # all must have been updated since the last sample
                    if all(ms is not None and ms != last_ms
                           for ms, last_ms in zip(sample_ms, last_sample_ms)):
                        last_sample_ms = sample_ms
                        heading_samples.append((now, target_gpi.hdg * 0.01, follower_gpi.hdg * 0.01,
                                                math.degrees(follower_att.roll), math.degrees(target_att.roll)))
                        last_heading_sample = now
                    elif now - (last_heading_sample or tstart) > HEADING_SAMPLE_TIMEOUT_S:
                        raise NotAchievedException(
                            "No new ATTITUDE and GLOBAL_POSITION_INT from both vehicles for %us" %
                            HEADING_SAMPLE_TIMEOUT_S)

                # make the target's roll ring by alternating its roll limit
                if lead_roll_wobble_deg and (last_wobble_change is None or
                                             now - last_wobble_change >= WOBBLE_HALF_PERIOD_S):
                    wobble_high = not wobble_high
                    target_mav.mav.param_set_send(
                        target_sysid, target_mav.target_component, b"ROLL_LIMIT_DEG",
                        target_params["ROLL_LIMIT_DEG"] + (lead_roll_wobble_deg if wobble_high else -lead_roll_wobble_deg),
                        mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
                    last_wobble_change = now

                self.drain_additional_connections()

                # periodic distance report
                now = self.get_sim_time_cached()
                if now - last_report >= REPORT_INTERVAL_S:
                    try:
                        sep, ofs_err, follower_alt, target_alt = follow_offset_error_m()
                    except AutoTestTimeoutException as e:
                        self.progress("Distance report failed: %s" % str(e))
                        last_report = now
                        continue
                    clock_difference = clock_difference_s()
                    if last_clock_difference is None:
                        last_clock_difference = clock_difference
                    clock_change = abs(clock_difference - last_clock_difference)
                    if clock_change > MAX_CLOCK_CHANGE_S:
                        self.progress("Clocks moved %.1fs apart, settling again" % clock_change)
                        reports_since_settle_start = 0
                    last_clock_difference = clock_difference
                    reports_since_settle_start += 1
                    leg_errors.setdefault(last_target_wp, []).append(ofs_err)

                    # the offset is not checked for the first SETTLE_REPORTS
                    # reports after each waypoint transition or clock change,
                    # or before the first waypoint is reached
                    settling = (last_wp_time is None or reports_since_settle_start <= SETTLE_REPORTS)
                    if last_wp_time is not None:
                        num_reports += 1
                        if not settling:
                            num_checked_reports += 1
                    if not enforce_offset:
                        limit = "not checked"
                    elif settling:
                        limit = "settling, not checked"
                    else:
                        limit = "limit %.0fm" % OFFSET_CONVERGE_M

                    self.progress(
                        "Distance report: separation=%.1fm "
                        "offset_error=%.1fm (%s) "
                        "alt follower=%.1fm target=%.1fm diff=%.1fm" % (
                            sep, ofs_err, limit,
                            follower_alt, target_alt, follower_alt - target_alt))

                    if ofs_err <= OFFSET_CONVERGE_M and not converged_reported:
                        self.progress("FOLLOWER within %.0fm of commanded offset (%.1fm error)" %
                                      (OFFSET_CONVERGE_M, ofs_err))
                        converged_reported = True

                    if sep > MAX_FOLLOW_DISTANCE_M:
                        distance_violation_streak += 1
                        self.progress(
                            "Follow distance %.1fm exceeds %.0fm "
                            "(%u/%u consecutive)" % (
                                sep, MAX_FOLLOW_DISTANCE_M,
                                distance_violation_streak, DISTANCE_VIOLATION_STREAK))
                        if distance_violation_streak >= DISTANCE_VIOLATION_STREAK:
                            raise NotAchievedException(
                                "Follow distance %.1fm exceeds %.0fm for %u consecutive reports" % (
                                    sep, MAX_FOLLOW_DISTANCE_M, distance_violation_streak))
                    else:
                        distance_violation_streak = 0

                    if enforce_offset and not settling and ofs_err > OFFSET_CONVERGE_M:
                        offset_violation_streak += 1
                        self.progress(
                            "Offset error %.1fm exceeds threshold %.0fm "
                            "(%u/%u consecutive)" % (
                                ofs_err, OFFSET_CONVERGE_M,
                                offset_violation_streak, OFFSET_VIOLATION_STREAK))
                        if offset_violation_streak >= OFFSET_VIOLATION_STREAK:
                            raise NotAchievedException(
                                "Follower offset error %.1fm exceeds threshold %.0fm "
                                "on leg to WP%u for %u consecutive reports" % (
                                    ofs_err, OFFSET_CONVERGE_M, last_target_wp,
                                    offset_violation_streak))
                    else:
                        offset_violation_streak = 0

                    last_report = now

                time.sleep(DRAIN_INTERVAL_S)

            if enforce_offset:
                self.progress("Offset checked in %u of %u reports" % (num_checked_reports, num_reports))
                if num_checked_reports == 0 or num_checked_reports < num_reports * MIN_CHECKED_FRACTION:
                    raise NotAchievedException(
                        "Offset only checked in %u of %u reports, the vehicles' clocks keep moving apart" %
                        (num_checked_reports, num_reports))
            for wp, errors in sorted(leg_errors.items()):
                self.progress("Offset error on leg to WP%u: max %.1fm mean %.1fm (%u reports)" % (
                    wp, max(errors), sum(errors) / len(errors), len(errors)))
            turn_errors = []
            turning_flags = [False]
            for (t0, target_hdg0, _, _, _), (t1, target_hdg1, follower_hdg1, _, _) in zip(
                    heading_samples, heading_samples[1:]):
                turning = t1 > t0 and (abs(mavextra.wrap_180(target_hdg1 - target_hdg0)) / (t1 - t0) >
                                       TURNING_RATE_DEG_S)
                turning_flags.append(turning)
                if turning:
                    turn_errors.append(abs(mavextra.wrap_180(follower_hdg1 - target_hdg1)))
            if turn_errors:
                mean_turn_error = sum(turn_errors) / len(turn_errors)
                self.progress("Heading error while target turning: mean %.1f deg max %.1f deg (%u samples)" % (
                    mean_turn_error, max(turn_errors), len(turn_errors)))
            elif max_turn_heading_error_deg is not None or max_roll_amplification is not None:
                raise NotAchievedException("Target never turned, cannot measure the follower's turn tracking")

            # roll oscillation: how far the follower's roll strays from its own short-term average while
            # the target turns.  A follower that tracks a steady turn smoothly stays close to that average.
            def roll_deviation_rms(rolls):
                half = ROLL_AVERAGE_SAMPLES // 2
                deviations = []
                for i, turning in enumerate(turning_flags):
                    if not turning:
                        continue
                    window = rolls[max(0, i - half):i + half + 1]
                    deviations.append(rolls[i] - sum(window) / len(window))
                if not deviations:
                    return 0
                return math.sqrt(sum(d * d for d in deviations) / len(deviations))

            follower_rolls = [sample[3] for sample in heading_samples]
            target_rolls = [sample[4] for sample in heading_samples]
            follower_roll_rms = roll_deviation_rms(follower_rolls)
            target_roll_rms = roll_deviation_rms(target_rolls)
            if turn_errors:
                self.progress("Roll oscillation while target turning: follower rms %.1f deg (max roll %.1f), "
                              "target rms %.1f deg (max roll %.1f)" % (
                                  follower_roll_rms,
                                  max(abs(r) for r, t in zip(follower_rolls, turning_flags) if t),
                                  target_roll_rms,
                                  max(abs(r) for r, t in zip(target_rolls, turning_flags) if t)))
                if max_roll_amplification is not None:
                    if target_roll_rms < 1:
                        raise NotAchievedException(
                            "Target roll only varied %.1f deg rms while turning, cannot measure amplification" %
                            target_roll_rms)
                    amplification = follower_roll_rms / target_roll_rms
                    self.progress("Roll oscillation amplification: %.1f" % amplification)
                    if amplification > max_roll_amplification:
                        raise NotAchievedException(
                            "Follower amplified the target's roll oscillation %.1f times, limit %.1f" % (
                                amplification, max_roll_amplification))
            if turn_errors and max_turn_heading_error_deg is not None and mean_turn_error > max_turn_heading_error_deg:
                raise NotAchievedException(
                    "Follower heading error while the target turns averaged %.1f deg, limit %.1f deg" % (
                        mean_turn_error, max_turn_heading_error_deg))
            self.progress("FOLLOWER successfully tracked target through mission")

            # ------------------------------------------------------------
            # 8. Disengage and disarm
            # ------------------------------------------------------------
            self.set_rc(7, 1000)
            self.wait_text("PFollow: disabled", check_context=True, timeout=10)
            self.disarm_vehicle(force=True)
            self.disarm_vehicle(mav=target_mav, force=True, target_sysid=target_sysid)
        except Exception:
            if follower_arm_attempted:
                try:
                    self.disarm_vehicle(force=True)
                except Exception as cleanup_error:  # noqa: BLE001
                    self.progress("FOLLOWER cleanup failed: %s" % cleanup_error)
            if target_arm_attempted:
                try:
                    self.disarm_vehicle(mav=target_mav, force=True, target_sysid=target_sysid)
                except Exception as cleanup_error:  # noqa: BLE001
                    self.progress("TARGET cleanup failed: %s" % cleanup_error)
            raise
        finally:
            self.stop_additional_vehicle(target_sitl, target_mav)

    def PreflightRebootComponent(self):
        '''Ensure that PREFLIGHT_REBOOT commands sent to components don't reboot Autopilot'''
        self.run_cmd_int(
            mavutil.mavlink.MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN,
            p1=1, # Reboot autopilot
            want_result=mavutil.mavlink.MAV_RESULT_DENIED,
            target_compid=mavutil.mavlink.MAV_COMP_ID_GIMBAL
        )

    def PreflightRebootROMBootloader(self):
        '''Ensure a reboot to the ROM bootloader is refused where it is not supported, even if forced'''
        REBOOT_SHUTDOWN_ACTION_REBOOT_TO_ROM_BOOTLOADER = 6
        REBOOT_SHUTDOWN_CONDITIONS_FORCE = 20190226
        self.wait_ready_to_arm()
        self.run_cmd_int(
            mavutil.mavlink.MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN,
            p1=REBOOT_SHUTDOWN_ACTION_REBOOT_TO_ROM_BOOTLOADER,
            want_result=mavutil.mavlink.MAV_RESULT_UNSUPPORTED,
        )
        self.arm_vehicle()
        self.run_cmd_int(
            mavutil.mavlink.MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN,
            p1=REBOOT_SHUTDOWN_ACTION_REBOOT_TO_ROM_BOOTLOADER,
            y=REBOOT_SHUTDOWN_CONDITIONS_FORCE,
            want_result=mavutil.mavlink.MAV_RESULT_UNSUPPORTED,
        )
        # still running, not rebooted:
        self.disarm_vehicle()

    def steplessAHRSSwitch(self):
        '''Ensure AHRS source switches have input shaping applied correctly'''

        # Set a roll offset
        self.set_parameter("SIM_AHRS_OFF_RLL", 60)

        # rotate onto a fresh onboard log so the roll-error scan below
        # sees only this test's flying - tests can share a boot, and
        # hence an onboard log, with earlier tests.  LOG_FILE_DSRMROT
        # is reverted before the flight so the landing disarm does not
        # rotate the flight's log away before we scan it
        self.context_push()
        self.set_parameter("LOG_FILE_DSRMROT", 1)
        self.wait_ready_to_arm()
        self.arm_vehicle()
        self.disarm_vehicle()
        self.context_pop()

        # Takeoff in TAKEOFF mode
        self.takeoff(alt=50, mode="TAKEOFF")

        # Switch to FBWA
        self.set_rc(3, 1500)
        self.change_mode("FBWA")
        self.delay_sim_time(20, reason="plane to settle")

        # Switch to the offset AHRS source
        self.context_push()
        self.set_parameter("AHRS_EKF_TYPE", 10)

        self.delay_sim_time(10, reason="Wait for vehicle to recover")

        # Revert to original AHRS source
        self.context_pop()

        self.delay_sim_time(10, reason="Wait for vehicle to recover")

        self.fly_home_land_and_disarm()

        # Check the roll error in the log in FBWA
        dfreader = self.dfreader_for_current_onboard_log()
        max_roll_error = 0.0
        fbwa_samples = 0
        mode = None
        FBWA_mode_num = 5
        while True:
            m = dfreader.recv_match(type=['ATIS', 'MODE'])
            if m is None:
                break
            if m.get_type() == 'MODE':
                mode = m.ModeNum
                continue
            if mode == FBWA_mode_num:
                if not math.isfinite(m.rErr):
                    # max() would quietly ignore a NaN
                    raise NotAchievedException("Non-finite ATIS.rErr %s" % str(m.rErr))
                fbwa_samples += 1
                max_roll_error = max(max_roll_error, abs(m.rErr))

        # a log with no FBWA flying in it would pass with no error at all
        if fbwa_samples == 0:
            raise NotAchievedException("No ATIS samples in FBWA in the onboard log")

        # If input shaping was not working correctly we would see an error nearly as large as the roll offset
        roll_threshold = 15
        if max_roll_error > roll_threshold:
            raise NotAchievedException("Large roll error %0.1f > %0.1f" % (max_roll_error, roll_threshold))

        self.progress("Roll error check passed %0.1f <= %0.1f (%u samples)" %
                      (max_roll_error, roll_threshold, fbwa_samples))

    def AVAILABLE_MODES(self):
        '''check AVAILABLE_MODES lists Plane's modes'''
        expected_modes = {
            0: "Manual",
            1: "Circle",
            2: "Stabilize",
            3: "Training",
            4: "Acro",
            5: "FBWA",
            6: "FBWB",
            7: "Cruise",
            8: "Autotune",
            10: "Auto",
            11: "RTL",
            12: "Loiter",
            13: "Takeoff",
            14: "Avoid ADSB",
            15: "Guided",
            16: "Initialising",
            24: "Thermal",
            26: "Autoland",
            27: "Glide",
        }
        initialising = self.get_mode_from_mode_mapping("INITIALISING")
        modes = self.assert_available_modes(expected_modes, not_user_selectable=[initialising])
        for m in modes.values():
            if m.standard_mode != mavutil.mavlink.MAV_STANDARD_MODE_NON_STANDARD:
                raise NotAchievedException(f"{m.mode_name}: unexpected standard_mode {m.standard_mode}")

        self.start_subtest("modes blocked by FLTMODE_GCSBLOCK are not user-selectable")
        circle = self.get_mode_from_mode_mapping("CIRCLE")
        guided = self.get_mode_from_mode_mapping("GUIDED")
        glide = 27  # Glide, need pymavlink support to use text name
        self.set_parameter("FLTMODE_GCSBLOCK", (1 << 1) | (1 << 13) | (1 << 22))  # CIRCLE, GUIDED and Glide
        self.assert_available_modes(expected_modes, not_user_selectable=[initialising, circle, guided, glide])
        self.set_parameter("FLTMODE_GCSBLOCK", 0)

        self.start_subtest("request the first and last modes by index")
        for index in 1, len(modes):
            single = self.request_available_modes(index=index)
            if list(single.keys()) != [index]:
                raise NotAchievedException(f"Asked for mode_index {index} got {list(single.keys())}")
            if single[index].custom_mode != modes[index].custom_mode:
                raise NotAchievedException(f"mode_index {index} is not the mode sent when all were requested")

        self.start_subtest("request an index beyond the last mode")
        beyond = self.request_available_modes(index=len(modes)+1, timeout=3)
        if len(beyond) != 0:
            raise NotAchievedException("Received AVAILABLE_MODES for a mode which does not exist")

    def MAVLinkCommandRejections(self):
        '''check Plane refuses commands it cannot act on'''
        here = self.get_location()
        lat = int(here.lat * 1e7)
        lng = int(here.lng * 1e7)
        DENIED = mavutil.mavlink.MAV_RESULT_DENIED
        FAILED = mavutil.mavlink.MAV_RESULT_FAILED
        UNSUPPORTED_FRAME = mavutil.mavlink.MAV_RESULT_COMMAND_UNSUPPORTED_MAV_FRAME

        self.change_mode('FBWA')

        self.start_subtest("DO_REPOSITION")
        self.run_cmd_int(
            mavutil.mavlink.MAV_CMD_DO_REPOSITION,
            p5=lat,
            p6=lng,
            p7=100,
            frame=mavutil.mavlink.MAV_FRAME_LOCAL_NED,
            want_result=UNSUPPORTED_FRAME,
        )
        self.run_cmd_int(
            mavutil.mavlink.MAV_CMD_DO_REPOSITION,
            p5=int(91e7),
            p6=lng,
            p7=100,
            frame=mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
            want_result=DENIED,
        )
        # Plane takes a latitude and longitude of zero to mean "unset":
        self.run_cmd_int(
            mavutil.mavlink.MAV_CMD_DO_REPOSITION,
            p5=0,
            p6=0,
            p7=100,
            frame=mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
            want_result=DENIED,
        )
        # not in GUIDED and not asked to change into it:
        self.run_cmd_int(
            mavutil.mavlink.MAV_CMD_DO_REPOSITION,
            p5=lat,
            p6=lng,
            p7=100,
            frame=mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
            want_result=FAILED,
        )

        self.start_subtest("DO_CHANGE_ALTITUDE")
        self.run_cmd(
            mavutil.mavlink.MAV_CMD_DO_CHANGE_ALTITUDE,
            p1=100,
            p2=mavutil.mavlink.MAV_FRAME_LOCAL_NED,
            want_result=UNSUPPORTED_FRAME,
        )

        self.start_subtest("DO_CHANGE_SPEED outside AUTO and GUIDED")
        self.run_cmd(
            mavutil.mavlink.MAV_CMD_DO_CHANGE_SPEED,
            p1=mavutil.mavlink.SPEED_TYPE_AIRSPEED,
            p2=20,
            p3=-1,
            want_result=FAILED,
        )

        self.start_subtest("GUIDED_CHANGE commands outside GUIDED")
        self.run_cmd_int(
            mavutil.mavlink.MAV_CMD_GUIDED_CHANGE_SPEED,
            p1=mavutil.mavlink.SPEED_TYPE_AIRSPEED,
            p2=20,
            want_result=FAILED,
        )
        self.run_cmd_int(
            mavutil.mavlink.MAV_CMD_GUIDED_CHANGE_ALTITUDE,
            p7=100,
            frame=mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
            want_result=FAILED,
        )
        self.run_cmd_int(
            mavutil.mavlink.MAV_CMD_GUIDED_CHANGE_HEADING,
            p1=mavutil.mavlink.HEADING_TYPE_HEADING,
            p2=90,
            want_result=FAILED,
        )

        self.change_mode('GUIDED')

        self.start_subtest("DO_CHANGE_SPEED with an unusable speed")
        self.run_cmd(
            mavutil.mavlink.MAV_CMD_DO_CHANGE_SPEED,
            p1=mavutil.mavlink.SPEED_TYPE_AIRSPEED,
            p2=1000,
            p3=-1,
            want_result=FAILED,
        )

        self.start_subtest("GUIDED_CHANGE_SPEED bad parameters")
        # only airspeed is supported:
        self.run_cmd_int(
            mavutil.mavlink.MAV_CMD_GUIDED_CHANGE_SPEED,
            p1=mavutil.mavlink.SPEED_TYPE_GROUNDSPEED,
            p2=20,
            want_result=DENIED,
        )
        # outside AIRSPEED_MIN..AIRSPEED_MAX:
        self.run_cmd_int(
            mavutil.mavlink.MAV_CMD_GUIDED_CHANGE_SPEED,
            p1=mavutil.mavlink.SPEED_TYPE_AIRSPEED,
            p2=1000,
            want_result=FAILED,
        )

        self.start_subtest("GUIDED_CHANGE_ALTITUDE bad parameters")
        # zero, and the -1 default, are refused:
        for alt in 0, -1:
            self.run_cmd_int(
                mavutil.mavlink.MAV_CMD_GUIDED_CHANGE_ALTITUDE,
                p7=alt,
                frame=mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
                want_result=DENIED,
            )
        self.run_cmd_int(
            mavutil.mavlink.MAV_CMD_GUIDED_CHANGE_ALTITUDE,
            p7=100,
            frame=mavutil.mavlink.MAV_FRAME_LOCAL_NED,
            want_result=UNSUPPORTED_FRAME,
        )

        self.start_subtest("GUIDED_CHANGE_HEADING bad parameters")
        for heading in -1, 360:
            self.run_cmd_int(
                mavutil.mavlink.MAV_CMD_GUIDED_CHANGE_HEADING,
                p1=mavutil.mavlink.HEADING_TYPE_HEADING,
                p2=heading,
                want_result=DENIED,
            )
        self.run_cmd_int(
            mavutil.mavlink.MAV_CMD_GUIDED_CHANGE_HEADING,
            p1=3,  # not a HEADING_TYPE
            p2=90,
            want_result=DENIED,
        )

        self.start_subtest("MISSION_START with first/last items")
        self.run_cmd(mavutil.mavlink.MAV_CMD_MISSION_START, p1=1, want_result=DENIED)
        self.run_cmd(mavutil.mavlink.MAV_CMD_MISSION_START, p2=1, want_result=DENIED)
        self.assert_mode_is('GUIDED')

        self.start_subtest("DO_LAND_START without a landing sequence")
        self.upload_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 500, 0, 50),
        ])
        self.run_cmd(mavutil.mavlink.MAV_CMD_DO_LAND_START, want_result=FAILED)

        self.start_subtest("DO_LAND_START when AUTO may not be entered from the GCS")
        self.upload_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 500, 0, 50),
            self.create_MISSION_ITEM_INT(mavutil.mavlink.MAV_CMD_DO_LAND_START),
            (mavutil.mavlink.MAV_CMD_NAV_LAND, 10, 0, 0),
        ])
        self.set_parameter("FLTMODE_GCSBLOCK", 1 << 9)  # AUTO
        self.run_cmd(mavutil.mavlink.MAV_CMD_DO_LAND_START, want_result=FAILED)
        self.assert_mode_is('GUIDED')
        self.set_parameter("FLTMODE_GCSBLOCK", 0)

        self.start_subtest("VTOL commands on a Plane which is not a QuadPlane")
        # COMMAND_LONG is converted to MAV_FRAME_LOCAL_OFFSET_NED:
        self.run_cmd(mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, p7=10, want_result=FAILED)
        self.run_cmd_int(
            mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
            p7=10,
            frame=mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
            want_result=UNSUPPORTED_FRAME,
        )
        self.run_cmd(
            mavutil.mavlink.MAV_CMD_DO_VTOL_TRANSITION,
            p1=mavutil.mavlink.MAV_VTOL_STATE_MC,
            want_result=FAILED,
        )

    def MAV_CMD_GUIDED_CHANGE_HEADING(self):
        '''test flying headings with MAV_CMD_GUIDED_CHANGE_HEADING'''
        self.takeoff(50, mode='TAKEOFF')
        self.change_mode('GUIDED')
        # centripetal acceleration limit, giving about 45 degrees of bank:
        accel = 10

        self.start_subtest("vehicle heading")
        for heading in 90, 270:
            self.run_cmd_int(
                mavutil.mavlink.MAV_CMD_GUIDED_CHANGE_HEADING,
                p1=mavutil.mavlink.HEADING_TYPE_HEADING,
                p2=heading,
                p3=accel,
            )
            self.wait_heading(heading, accuracy=5, minimum_duration=10, timeout=60)

        self.start_subtest("course over ground")
        # a crosswind makes the course differ from the heading:
        self.set_parameters({
            "SIM_WIND_SPD": 8,
            "SIM_WIND_DIR": 0,
        })
        course = 90
        self.run_cmd_int(
            mavutil.mavlink.MAV_CMD_GUIDED_CHANGE_HEADING,
            p1=mavutil.mavlink.HEADING_TYPE_COURSE_OVER_GROUND,
            p2=course,
            p3=accel,
        )
        self.wait_and_maintain(
            value_name="CourseOverGround",
            target=course,
            current_value_getter=lambda: self.assert_receive_message('GPS_RAW_INT').cog * 0.01,
            validator=lambda value, target: self.heading_delta(value, target) <= 5,
            minimum_duration=10,
            timeout=60,
        )
        heading = self.get_heading()
        if self.heading_delta(heading, course) < 10:
            raise NotAchievedException(f"Expected heading ({heading}) to be crabbed away from course ({course})")
        self.set_parameter("SIM_WIND_SPD", 0)

        self.start_subtest("HEADING_TYPE_DEFAULT returns to normal GUIDED navigation")
        self.run_cmd_int(
            mavutil.mavlink.MAV_CMD_GUIDED_CHANGE_HEADING,
            p1=mavutil.mavlink.HEADING_TYPE_DEFAULT,
        )
        # the GUIDED loiter point is where GUIDED was entered, behind us:
        self.wait_heading(270, accuracy=20, timeout=60)

        self.fly_home_land_and_disarm()

    def send_set_position_target_local_ned_z(self, frame, z):
        self.mav.mav.set_position_target_local_ned_send(
            0, # time_boot_ms
            self.sysid_thismav(),
            1, # target component
            frame,
            MAV_POS_TARGET_TYPE_MASK.ALT_ONLY,
            0, # x
            0, # y
            z,
            0, # vx
            0, # vy
            0, # vz
            0, # afx
            0, # afy
            0, # afz
            0, # yaw
            0, # yaw_rate
        )

    def SET_POSITION_TARGET_LOCAL_NED(self):
        '''test changing altitude in GUIDED with SET_POSITION_TARGET_LOCAL_NED'''
        takeoff_alt = 50
        self.takeoff(takeoff_alt, mode='TAKEOFF')
        self.context_collect('STATUSTEXT')

        def assert_no_altitude_change_text():
            self.delay_sim_time(5, reason="vehicle to process message")
            for m in self.context_collection('STATUSTEXT'):
                if m.text.startswith("Change alt to"):
                    raise NotAchievedException(f"Unexpected altitude change: {m.text}")

        self.start_subtest("ignored outside GUIDED")
        self.change_mode('LOITER')
        self.send_set_position_target_local_ned_z(mavutil.mavlink.MAV_FRAME_LOCAL_OFFSET_NED, -30)
        assert_no_altitude_change_text()

        self.change_mode('GUIDED')

        self.start_subtest("ignored in frames other than MAV_FRAME_LOCAL_OFFSET_NED")
        self.send_set_position_target_local_ned_z(mavutil.mavlink.MAV_FRAME_LOCAL_NED, -30)
        assert_no_altitude_change_text()

        self.start_subtest("offset the altitude")
        want_alt = self.get_altitude(relative=True)
        for z in -30, 20:
            want_alt -= z
            self.context_clear_collection('STATUSTEXT')
            self.send_set_position_target_local_ned_z(mavutil.mavlink.MAV_FRAME_LOCAL_OFFSET_NED, z)
            m = self.wait_statustext("Change alt to", check_context=True)
            target_alt = float(m.text.split()[-1])
            if abs(target_alt - want_alt) > 5:
                raise NotAchievedException(f"Want target altitude near {want_alt} got {target_alt}")
            self.wait_altitude(target_alt-3, target_alt+3, relative=True, minimum_duration=10, timeout=60)
            want_alt = target_alt

        self.fly_home_land_and_disarm()

    def GuidedOnlyOffboardControl(self):
        '''check offboard altitude targets are ignored outside GUIDED, and attitude targets in AVOID_ADSB'''
        self.set_parameters({
            "ADSB_TYPE": 1,
            "AVD_ENABLE": 1,
            "AVD_F_ACTION": mavutil.mavlink.MAV_COLLISION_ACTION_MOVE_HORIZONTALLY,
        })
        self.reboot_sitl()
        self.takeoff(50, mode='TAKEOFF')

        def send_altitude_target(frame, alt):
            self.mav.mav.set_position_target_global_int_send(
                0, # time_boot_ms
                self.sysid_thismav(),
                1, # target component
                frame,
                MAV_POS_TARGET_TYPE_MASK.ALT_ONLY,
                0, # lat
                0, # lon
                alt,
                0, # vx
                0, # vy
                0, # vz
                0, # afx
                0, # afy
                0, # afz
                0, # yaw
                0, # yaw_rate
            )

        def send_zero_thrust_target():
            # use thrust only:
            type_mask = (mavutil.mavlink.ATTITUDE_TARGET_TYPEMASK_BODY_ROLL_RATE_IGNORE |
                         mavutil.mavlink.ATTITUDE_TARGET_TYPEMASK_BODY_PITCH_RATE_IGNORE |
                         mavutil.mavlink.ATTITUDE_TARGET_TYPEMASK_BODY_YAW_RATE_IGNORE |
                         mavutil.mavlink.ATTITUDE_TARGET_TYPEMASK_ATTITUDE_IGNORE)
            self.mav.mav.set_attitude_target_send(
                0, # time_boot_ms
                self.sysid_thismav(),
                1, # target component
                type_mask,
                [1, 0, 0, 0],
                0, # roll rate
                0, # pitch rate
                0, # yaw rate
                0, # thrust
            )

        # LOITER flies at the altitude of the navigation target which
        # SET_POSITION_TARGET_GLOBAL_INT changes in GUIDED:
        self.start_subtest("SET_POSITION_TARGET_GLOBAL_INT ignored in LOITER")
        self.change_mode('LOITER')
        self.delay_sim_time(10, reason="vehicle to settle into LOITER")
        start_alt = self.get_altitude(relative=True)
        send_altitude_target(mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, start_alt+40)
        self.wait_altitude(start_alt-5, start_alt+5, relative=True, minimum_duration=15, timeout=30)

        self.start_subtest("SET_POSITION_TARGET_GLOBAL_INT with an invalid frame")
        self.change_mode('GUIDED')
        self.context_collect('STATUSTEXT')
        send_altitude_target(mavutil.mavlink.MAV_FRAME_LOCAL_NED, start_alt+40)
        # the text is long enough to be sent in chunks, so match on the first:
        self.wait_statustext("Invalid coord frame in SET_POSITION_TARGET_GLOBAL", check_context=True)
        self.wait_altitude(start_alt-5, start_alt+5, relative=True, minimum_duration=15, timeout=30)

        # AVOID_ADSB runs the GUIDED controllers, which would act on an
        # accepted attitude or thrust target.  (Avoidance resets the
        # navigation target continually, so an accepted altitude
        # target would not be seen here.)
        self.start_subtest("SET_ATTITUDE_TARGET ignored in AVOID_ADSB")
        self.change_mode('LOITER')

        def send_threat():
            # keep a threat just beside the vehicle so it stays in AVOID_ADSB:
            self.test_adsb_send_threatening_adsb_message(self.get_location(), offset_ne=(0, 30))

        send_threat()
        self.wait_mode('AVOID_ADSB')
        start_alt = self.get_altitude(relative=True)
        throttles = []
        tstart = self.get_sim_time()
        while self.get_sim_time_cached() - tstart < 15:
            send_threat()
            send_zero_thrust_target()
            self.assert_mode_is('AVOID_ADSB')
            throttle = self.assert_receive_message('VFR_HUD').throttle
            if self.get_sim_time_cached() - tstart > 1:
                # an accepted target would have taken effect by now
                throttles.append(throttle)
            alt = self.get_altitude(relative=True)
            if abs(alt - start_alt) > 10:
                raise NotAchievedException(f"Altitude changed from {start_alt} to {alt} in AVOID_ADSB")
            self.delay_sim_time(0.2, reason="rate-limit targets")
        low = [t for t in throttles if t < 10]
        self.progress(f"AVOID_ADSB throttle samples: {throttles}")
        if len(throttles) < 10 or len(low) > 0.2 * len(throttles):
            raise NotAchievedException(
                f"Throttle below 10% in {len(low)} of {len(throttles)} samples; zero thrust target followed?")
        self.wait_for_collision_threat_to_clear()

        self.fly_home_land_and_disarm()

    def MAV_CMD_DO_RETURN_PATH_START(self):
        '''test MAV_CMD_DO_RETURN_PATH_START as a mavlink command'''
        self.start_subtest("refused without a return path in the mission")
        self.clear_mission(mavutil.mavlink.MAV_MISSION_TYPE_MISSION)
        self.run_cmd(mavutil.mavlink.MAV_CMD_DO_RETURN_PATH_START, want_result=mavutil.mavlink.MAV_RESULT_FAILED)
        self.upload_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 50),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 800, 0, 50),
        ])
        self.run_cmd_int(mavutil.mavlink.MAV_CMD_DO_RETURN_PATH_START, want_result=mavutil.mavlink.MAV_RESULT_FAILED)

        # a mission with DO_RETURN_PATH_START fails prearms with RTL_AUTOLAND disabled:
        self.set_parameter("RTL_AUTOLAND", 4)

        self.start_subtest("does not switch away from a return path being flown")
        # the leg from item 5 to item 6 passes 100m from item 2:
        self.start_flying_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 50),     # 1
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 100, 400, 50),  # 2
            self.create_MISSION_ITEM_INT(mavutil.mavlink.MAV_CMD_DO_RETURN_PATH_START),  # 3
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 800, 800, 50),  # 4
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 0, 800, 50),    # 5
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 0, 0, 50),      # 6
        ])
        self.wait_current_waypoint(4, timeout=120)
        self.context_collect('STATUSTEXT')
        self.context_collect('MISSION_CURRENT')
        self.run_cmd(mavutil.mavlink.MAV_CMD_DO_RETURN_PATH_START)
        self.wait_statustext("Return path active", check_context=True)
        self.delay_sim_time(2, reason="any rejoin to take effect")
        # not rejoined at the nearby leg to item 6:
        for m in self.context_collection('MISSION_CURRENT'):
            if m.seq == 6:
                raise NotAchievedException("Switched away from the return path being flown")

        self.start_subtest("refused if AUTO may not be entered from the GCS")
        self.change_mode('GUIDED')
        # beside the leg from item 4 to item 5:
        loc = self.offset_location_ne(self.home_position_as_location(), 400, 900)
        loc.set_alt_m(50, AltFrame.ABOVE_HOME)
        self.send_do_reposition(loc)
        self.wait_location(loc, accuracy=200, height_accuracy=None, timeout=120)
        self.set_parameter("FLTMODE_GCSBLOCK", 1 << 9)  # AUTO
        self.run_cmd(mavutil.mavlink.MAV_CMD_DO_RETURN_PATH_START, want_result=mavutil.mavlink.MAV_RESULT_FAILED)
        self.assert_mode_is('GUIDED')
        self.set_parameter("FLTMODE_GCSBLOCK", 0)

        self.start_subtest("joins the closest leg of the return path")
        # the refused request has already moved the current item to the
        # joining point; move it away so this request has to do it:
        self.set_current_waypoint(2)
        self.run_cmd(mavutil.mavlink.MAV_CMD_DO_RETURN_PATH_START)
        self.wait_mode('AUTO')
        self.wait_current_waypoint(5, timeout=10)

        self.fly_home_land_and_disarm()

    def ReturnPathTrack(self):
        '''RTL rejoins a return path at the closest point and then follows the track'''
        self.set_parameter("RTL_AUTOLAND", 4)
        self.context_set_message_rate_hz('LOCAL_POSITION_NED', 10)

        # the leg from item 4 to item 5 runs south along the north axis
        self.start_flying_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 50),        # 1
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 400, 400, 100),  # 2
            self.create_MISSION_ITEM_INT(mavutil.mavlink.MAV_CMD_DO_RETURN_PATH_START),  # 3
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 2000, 0, 100),   # 4
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 200, 0, 100),    # 5
        ])
        self.wait_current_waypoint(2, timeout=120)

        # beside the middle of the leg from item 4 to item 5:
        self.change_mode('GUIDED')
        loc = self.offset_location_ne(self.home_position_as_location(), 1100, 400)
        loc.set_alt_m(100, AltFrame.ABOVE_HOME)
        self.send_do_reposition(loc)
        self.wait_location(loc, accuracy=200, height_accuracy=None, timeout=120)

        self.change_mode('RTL')
        self.wait_mode('AUTO')
        # the rejoin point part way along the leg carries the leg start index
        self.assert_current_waypoint(4)

        # flying straight to item 5 would be about 200m east of the track
        # at 700m north, so any east offset there is a cross track error
        max_cross_track = 0
        tstart = self.get_sim_time()
        while True:
            if self.get_sim_time_cached() - tstart > 180:
                raise NotAchievedException("Did not fly the return path")
            m = self.assert_receive_message('LOCAL_POSITION_NED')
            if m.x < 300:
                break
            if m.x < 700:
                max_cross_track = max(max_cross_track, abs(m.y))
        self.progress(f"maximum cross track error {max_cross_track:.1f}m")
        if max_cross_track > 20:
            raise NotAchievedException(f"Did not follow the return path track (cross track {max_cross_track:.1f}m)")
        self.assert_current_waypoint(5)

        self.fly_home_land_and_disarm()

    def MAV_CMD_SET_HAGL(self):
        '''test height above ground from MAV_CMD_SET_HAGL is used for the landing flare'''
        self.start_flying_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 30),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 1000, 0, 30),
            (mavutil.mavlink.MAV_CMD_NAV_LAND, 10, 0, 0),
        ])
        self.wait_current_waypoint(3, timeout=120)

        self.context_collect('STATUSTEXT')
        tstart = self.get_sim_time()
        flare = None
        while flare is None:
            if self.get_sim_time_cached() - tstart > 120:
                raise NotAchievedException("Did not flare")
            # tell the vehicle it is just above the ground while it is still well up the approach:
            self.run_cmd_int(
                mavutil.mavlink.MAV_CMD_SET_HAGL,
                p1=0.5,  # height above ground (m)
                p3=1,    # timeout (s)
                quiet=True,
            )
            for m in self.context_collection('STATUSTEXT'):
                if m.text.startswith("Flare "):
                    flare = m
            self.delay_sim_time(0.2, reason="rate-limit SET_HAGL")
        # the flare message reports the height used to trigger it:
        if not flare.text.startswith("Flare 0.5m"):
            raise NotAchievedException(f"Flare was not triggered by the external HAGL: {flare.text}")
        alt = self.get_altitude(relative=True)
        if alt < 10:
            raise NotAchievedException(f"Flare at {alt}m could have come from the vehicle's own height estimate")

        self.wait_disarmed(timeout=120)

    def MAV_CMD_DO_PARACHUTE_actions(self):
        '''test enabling, disabling and repeated release of the parachute via mavlink'''
        self.setup_simulated_parachute()
        # releasing on the ground requires a vehicle which has never flown:
        self.reboot_sitl()
        self.context_collect('STATUSTEXT')

        self.start_subtest("disable")
        self.run_cmd(mavutil.mavlink.MAV_CMD_DO_PARACHUTE, p1=mavutil.mavlink.PARACHUTE_DISABLE)
        self.assert_parameter_value("CHUTE_ENABLED", 0)
        self.run_cmd_int(
            mavutil.mavlink.MAV_CMD_DO_PARACHUTE,
            p1=mavutil.mavlink.PARACHUTE_RELEASE,
            want_result=mavutil.mavlink.MAV_RESULT_FAILED,
        )
        self.wait_statustext("Parachute not enabled", check_context=True)

        self.start_subtest("enable")
        self.run_cmd_int(mavutil.mavlink.MAV_CMD_DO_PARACHUTE, p1=mavutil.mavlink.PARACHUTE_ENABLE)
        self.assert_parameter_value("CHUTE_ENABLED", 1)

        self.start_subtest("action not in PARACHUTE_ACTION")
        self.run_cmd(
            mavutil.mavlink.MAV_CMD_DO_PARACHUTE,
            p1=3,
            want_result=mavutil.mavlink.MAV_RESULT_FAILED,
        )

        self.start_subtest("release twice")
        self.wait_ready_to_arm()
        self.arm_vehicle()
        self.run_cmd(mavutil.mavlink.MAV_CMD_DO_PARACHUTE, p1=mavutil.mavlink.PARACHUTE_RELEASE)
        self.wait_servo_channel_value(9, 1300)
        self.wait_disarmed()
        self.run_cmd_int(
            mavutil.mavlink.MAV_CMD_DO_PARACHUTE,
            p1=mavutil.mavlink.PARACHUTE_RELEASE,
            want_result=mavutil.mavlink.MAV_RESULT_FAILED,
        )
        self.wait_statustext("Parachute already released", check_context=True)

        # the released state is only cleared by a reboot:
        self.reboot_sitl()

    def MAV_CMD_DO_SET_MISSION_CURRENT(self):
        '''test changing the mission item being flown with MAV_CMD_DO_SET_MISSION_CURRENT'''
        self.start_flying_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 50),       # 1
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 800, 0, 50),    # 2
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 800, 800, 50),  # 3
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 0, 800, 50),    # 4
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 0, 0, 50),      # 5
        ])
        self.wait_current_waypoint(2, timeout=60)

        self.start_subtest("invalid sequence numbers")
        self.run_cmd(
            mavutil.mavlink.MAV_CMD_DO_SET_MISSION_CURRENT,
            p1=-2,
            want_result=mavutil.mavlink.MAV_RESULT_DENIED,
        )
        self.run_cmd_int(
            mavutil.mavlink.MAV_CMD_DO_SET_MISSION_CURRENT,
            p1=100,
            want_result=mavutil.mavlink.MAV_RESULT_FAILED,
        )

        self.start_subtest("change item while flying the mission")
        for run_cmd, seq in (self.run_cmd, 4), (self.run_cmd_int, 3):
            run_cmd(mavutil.mavlink.MAV_CMD_DO_SET_MISSION_CURRENT, p1=seq)
            self.wait_current_waypoint(seq, timeout=10)
            self.wait_distance_to_waypoint(seq, 0, 100, timeout=120)

        self.fly_home_land_and_disarm()

    def DO_REPOSITION_loiter_radius_and_direction(self):
        '''test the loiter radius and direction parameters of MAV_CMD_DO_REPOSITION'''
        self.takeoff(50, mode='TAKEOFF')
        centre = self.offset_location_ne(self.home_position_as_location(), 600, 0)

        def get_yaw_rate():
            return self.assert_receive_message('ATTITUDE').yawspeed

        for direction, radius, min_yaw_rate, max_yaw_rate in (1, 150, -1, -0.03), (0, 250, 0.03, 1):
            self.start_subtest(f"direction={direction} radius={radius}")
            self.change_mode('LOITER')
            self.run_cmd_int(
                mavutil.mavlink.MAV_CMD_DO_REPOSITION,
                p2=mavutil.mavlink.MAV_DO_REPOSITION_FLAGS_CHANGE_MODE,
                p3=radius,
                p4=direction,  # 0 is clockwise, 1 counter-clockwise
                p5=int(centre.lat * 1e7),
                p6=int(centre.lng * 1e7),
                p7=50,
                frame=mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
            )
            self.wait_mode('GUIDED')
            self.wait_distance_to_location(centre, radius-30, radius+30, minimum_duration=20, timeout=120)
            self.wait_and_maintain_range(
                value_name="YawRate",
                minimum=min_yaw_rate,
                maximum=max_yaw_rate,
                current_value_getter=get_yaw_rate,
                minimum_duration=10,
                timeout=30,
            )

        self.fly_home_land_and_disarm()

    def DO_SET_HOME_in_RTL(self):
        '''check RTL follows a home position which is changed while in RTL'''
        self.takeoff(50, mode='TAKEOFF')
        self.change_mode('RTL')

        self.start_subtest("set home to a location")
        home = self.home_position_as_location()
        new_home = self.offset_location_ne(home, 1000, 0)
        self.run_cmd_int(
            mavutil.mavlink.MAV_CMD_DO_SET_HOME,
            p5=int(new_home.lat * 1e7),
            p6=int(new_home.lng * 1e7),
            p7=home.get_alt_m(AltFrame.ABSOLUTE),
            frame=mavutil.mavlink.MAV_FRAME_GLOBAL,
        )
        self.wait_distance_to_location(new_home, 0, 200, timeout=120)

        self.start_subtest("set home to the current location")
        self.change_mode('GUIDED')
        away = self.offset_location_ne(new_home, 0, 800)
        away.set_alt_m(50, AltFrame.ABOVE_HOME)
        self.send_do_reposition(away)
        self.wait_distance_to_location(new_home, 600, 10000, timeout=120)
        self.change_mode('RTL')
        self.run_cmd(mavutil.mavlink.MAV_CMD_DO_SET_HOME, p1=1)
        here = self.get_location()
        # without RTL picking up the new home we would fly back to new_home:
        self.wait_distance_to_location(here, 0, 300, minimum_duration=30, timeout=60)

        # home is locked; reboot to release it
        self.reboot_sitl(force=True)

    def HEARTBEAT_system_status(self):
        '''check HEARTBEAT system_status tracks the vehicle state'''
        def wait_system_status(status, timeout=30):
            self.wait_message_field_values('HEARTBEAT', {"system_status": status}, timeout=timeout)

        self.wait_ready_to_arm()
        wait_system_status(mavutil.mavlink.MAV_STATE_STANDBY)

        self.set_parameter("CRASH_DETECT", 1)  # disarm on crash
        self.start_flying_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 50),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 3000, 0, 50),
        ])
        self.wait_current_waypoint(2, timeout=60)
        wait_system_status(mavutil.mavlink.MAV_STATE_ACTIVE)

        self.start_subtest("failsafe")
        self.set_parameter("SIM_RC_FAIL", 1)
        wait_system_status(mavutil.mavlink.MAV_STATE_CRITICAL)
        self.set_parameter("SIM_RC_FAIL", 0)
        wait_system_status(mavutil.mavlink.MAV_STATE_ACTIVE)
        self.assert_mode_is('AUTO')

        self.start_subtest("crash")
        self.context_collect('STATUSTEXT')
        self.set_parameters({
            "SIM_ENGINE_FAIL": 1 << 2,  # throttle servo
            "SIM_ENGINE_MUL": 0,
        })
        self.wait_statustext("Crash detected", check_context=True, timeout=180)
        self.wait_disarmed()
        wait_system_status(mavutil.mavlink.MAV_STATE_EMERGENCY)

        self.reboot_sitl()

    def EXTENDED_SYS_STATE(self):
        '''check EXTENDED_SYS_STATE through a fixed-wing flight'''
        self.context_set_message_rate_hz('EXTENDED_SYS_STATE', 10)
        vtol_state = mavutil.mavlink.MAV_VTOL_STATE_UNDEFINED
        self.wait_extended_sys_state(vtol_state, mavutil.mavlink.MAV_LANDED_STATE_ON_GROUND)

        self.start_flying_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 30),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 600, 0, 30),
            (mavutil.mavlink.MAV_CMD_NAV_LAND, 10, 0, 0),
        ])
        for landed_state, timeout in [
                (mavutil.mavlink.MAV_LANDED_STATE_TAKEOFF, 30),
                (mavutil.mavlink.MAV_LANDED_STATE_IN_AIR, 60),
                (mavutil.mavlink.MAV_LANDED_STATE_LANDING, 120),
                (mavutil.mavlink.MAV_LANDED_STATE_ON_GROUND, 180),
        ]:
            self.wait_extended_sys_state(vtol_state, landed_state, timeout=timeout)
        self.wait_disarmed(timeout=60)

    def PID_TUNING_axes(self):
        '''check PID_TUNING is sent for the axes selected by GCS_PID_MASK'''
        self.set_parameter("GCS_PID_MASK", 1 | 2 | 4 | 8)  # roll, pitch, yaw, steer
        self.change_mode('FBWA')
        want_axes = set([
            mavutil.mavlink.PID_TUNING_ROLL,
            mavutil.mavlink.PID_TUNING_PITCH,
            mavutil.mavlink.PID_TUNING_YAW,
            mavutil.mavlink.PID_TUNING_STEER,
        ])
        axes = self.received_pid_tuning_axes()
        if axes != want_axes:
            raise NotAchievedException(f"Want axes {sorted(want_axes)} got {sorted(axes)}")

        self.start_subtest("not sent in MANUAL")
        self.change_mode('MANUAL')
        axes = self.received_pid_tuning_axes()
        if len(axes) != 0:
            raise NotAchievedException(f"Received PID_TUNING in MANUAL: {sorted(axes)}")

        self.start_subtest("landing PID sent only while landing")
        self.set_parameters({
            "GCS_PID_MASK": 16,  # landing
            "LAND_TYPE": 1,  # deepstall, which has a landing PID
            "LAND_DS_ELEV_PWM": 1661,
        })
        self.change_mode('FBWA')
        axes = self.received_pid_tuning_axes()
        if len(axes) != 0:
            raise NotAchievedException(f"Received PID_TUNING when not landing: {sorted(axes)}")
        land_loc = self.offset_location_ne(self.home_position_as_location(), -30, -210)
        # a mission with DO_LAND_START fails prearms with RTL_AUTOLAND disabled:
        self.set_parameter("RTL_AUTOLAND", 1)
        self.start_flying_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 100),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 110, -65, 100),
            self.create_MISSION_ITEM_INT(mavutil.mavlink.MAV_CMD_DO_LAND_START),
            self.create_MISSION_ITEM_INT(
                mavutil.mavlink.MAV_CMD_NAV_LAND,
                p4=1,
                x=int(land_loc.lat * 1e7),
                y=int(land_loc.lng * 1e7),
                z=60,
                frame=mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
            ),
        ])
        self.assert_receive_message(
            'PID_TUNING',
            condition=f'PID_TUNING.axis=={mavutil.mavlink.PID_TUNING_LANDING}',
            timeout=240,
        )
        self.disarm_wait(timeout=120)

    def CustomController(self):
        '''Test Custom Controller API'''

        CC_CHANNEL = 6
        # Channel assignments correspond to AP_CustomControl_PID.cpp configuration.
        CUSTOM_CHANNEL = 5
        AIRBRAKE_CHANNEL = 7
        AIRBRAKE_CHANNEL_2 = 10
        PARACHUTE_CHANNEL = 8
        UNDEFINED_CHANNEL = 6
        SERVO_MIN = 1100
        SCALING = 4/5  # Scaling factor between a 1000-2000 input to a 1100-1900 servo.

        self.progress("Configure custom controller parameters")
        self.set_parameters({
            'CP_TYPE': 2,
            'CP_MASK': 65535,
            f'RC{CC_CHANNEL}_OPTION': 109,  # Configure CP switch.
            # Configure an input channel to read flap control separate from the stock flap input.
            f'RC{CUSTOM_CHANNEL}_OPTION': 29,  # A custom input channel (i.e. LANDING_GEAR)
            f'SERVO{CUSTOM_CHANNEL}_FUNCTION': 26,  # Configure a custom output channel (i.e. STEERING)
            f'SERVO{AIRBRAKE_CHANNEL}_FUNCTION': 110,  # Configure airbrake output.
            f'SERVO{AIRBRAKE_CHANNEL_2}_FUNCTION': 110,  # Configure another airbrake output.
            # Configure a parachute output that is driven only by the custom controller.
            f'SERVO{PARACHUTE_CHANNEL}_FUNCTION': 27,
        })
        self.set_rc_from_map({
            CC_CHANNEL: 1000,
            AIRBRAKE_CHANNEL: 1000,
        })
        self.reboot_sitl()
        # Some adjustments to pass the inverted flight test with more margin.
        self.set_parameters({
            # roll
            "CP2_RAT_RLL_P": 0.27,
            "CP2_RAT_RLL_I": 0.225,
            "CP2_RAT_RLL_D": 0.015,
            "CP2_RAT_RLL_FF": 0.213,
            # pitch
            "CP2_RAT_PIT_P": 0.135,
            "CP2_RAT_PIT_I": 0.1,
            "CP2_RAT_PIT_IMAX": 0.9,
            "CP2_RAT_PIT_D": 0.0,
            "CP2_RAT_PIT_FF": 0.536,
        })

        if self.get_parameter("CP_TYPE") != 2 :
            raise NotAchievedException("Custom controller is not switched to PID backend.")

        # check if we can retrieve any param inside PID backend
        self.get_parameter("CP2_RAT_RLL_P")

        # takeoff in GPS mode and perform a standard maneuver: fly straight, then loiter.
        self.takeoff(100)
        self.set_rc(3, 1500)
        self.change_mode("CRUISE")
        self.delay_sim_time(10, "Let the plane fly straight and level.")
        self.change_mode("LOITER")
        self.delay_sim_time(30, "Let the plane settle on the loiter.")
        # Return to level flight.
        self.change_mode("CRUISE")
        self.delay_sim_time(10, "Let the plane fly straight and level.")

        self.context_push()
        self.context_collect('STATUSTEXT')

        # switch custom controller on
        self.set_rc(CC_CHANNEL, 2000)
        self.wait_statustext("Custom controller is ON", check_context=True)
        self.delay_sim_time(10, "Give some time to the custom controller to establish level flight.")
        self.change_mode("LOITER")

        # wait 30 seconds to see if the custom controller destabilize the aircraft
        current_alt = self.get_altitude(relative=True)
        self.wait_altitude(current_alt-10, current_alt+10, relative=True, minimum_duration=30, timeout=40)

        # ensure we can fly inverted
        self.run_auxfunc(43, 2)  # 43 == inverted flight
        self.wait_altitude(current_alt-20, current_alt+10, relative=True, minimum_duration=30, timeout=40)
        self.run_auxfunc(43, 0)

        # Ensure we can manipulate the outputs in various ways.

        self.set_rc(CUSTOM_CHANNEL, 1800)
        w = vehicle_test_suite.WaitAndMaintainServoChannelValue(
            self,
            CUSTOM_CHANNEL,
            1500 + (1800-1500)*SCALING,  # Ensure we can address outputs by function and drive them with unit inputs.
            minimum_duration=1,
        )
        w.run()
        self.set_rc(CUSTOM_CHANNEL, 1500)

        self.set_rc(1, 1800)
        self.wait_servo_channel_value(UNDEFINED_CHANNEL, 1800)  # Ensure we can control unused channels with pwm values.
        self.set_rc(1, 1500)

        self.assert_servo_channel_value(AIRBRAKE_CHANNEL, SERVO_MIN)  # Ensure that the function output is at minimum.
        self.assert_servo_channel_value(AIRBRAKE_CHANNEL_2, 1000)  # Direct PWM writes don't respect min/max.
        self.assert_servo_channel_value(PARACHUTE_CHANNEL, 1000)  # Direct PWM writes don't respect min/max.
        self.set_rc(AIRBRAKE_CHANNEL, 1800)
        # Ensure we don't override servos.cpp by default. We haven't configured an airbrake input.
        # servos.cpp overrides us. We expect zero output here.
        self.wait_servo_channel_value(AIRBRAKE_CHANNEL, SERVO_MIN)
        self.wait_servo_channel_value(AIRBRAKE_CHANNEL_2, 1800)  # Ensure channel overrides work.
        self.wait_servo_channel_value(PARACHUTE_CHANNEL, 1800)  # Ensure a channel can be controlled by function addressing.
        self.set_rc(AIRBRAKE_CHANNEL, 1000)

        # Ensure output masking works.
        self.set_parameter("CP_MASK", 65407)  # The custom PID controller puts the 2nd airbrake output on bit7.
        self.set_rc(AIRBRAKE_CHANNEL, 1800)
        # Ensure masking works and the airbrake is set by its non-custom source.
        self.wait_servo_channel_value(PARACHUTE_CHANNEL, 1800)  # Ensure this channel is still active.
        self.wait_servo_channel_value(AIRBRAKE_CHANNEL_2, SERVO_MIN)
        self.set_rc(AIRBRAKE_CHANNEL, 1000)

        # switch custom controller off
        self.set_rc(CC_CHANNEL, 1000)
        self.wait_statustext("Custom controller is OFF", check_context=True)

        self.context_pop()
        self.fly_home_land_and_disarm()

    def JSONAirData(self):
        '''check SITL uses the airspeed and wind sent by a JSON physics backend'''
        with self.JSON_physics() as physics:
            # the simulator AHRS reports the wind SIM_JSON received
            self.set_parameters({
                "ARSPD_TYPE": 100,
                "AHRS_EKF_TYPE": 10,
                # the sensor spends its first second after boot averaging raw
                # pressure to learn its zero offset, and this test gives it a
                # non-zero airspeed as soon as the reboot returns.  Under load
                # the two overlap: the offset absorbs part of the pressure and
                # is saved, leaving every later reading low by 20-30% for the
                # rest of the run - 10.02m/s where 12 was asked for.  SITL
                # reports pressure with no offset in it, so the right offset
                # here is zero.  This is read at startup, so it has to be set
                # before the reboot:
                "ARSPD_SKIP_CAL": 1,
            })
            self.reboot_sitl()
            # and the offset after it: a calibration which was already running
            # when the parameters landed completes during the reboot and saves
            # its result, which skipping the next calibration then preserves
            self.set_parameter("ARSPD_OFFSET", 0)

            # wind from the east at 5m/s, then from the north at 6m/s
            for airspeed, wind, direction, speed in (12, [0, -5, 0], 90, 5), (20, [-6, 0, 0], 0, 6):
                physics.set(airspeed=airspeed, velocity_wind=wind)
                try:
                    self.wait_message_field_values('VFR_HUD', {'airspeed': airspeed}, epsilon=0.5)
                except NotAchievedException:
                    # the backend sending the right airspeed is not the whole
                    # story: the sensor subtracts its saved zero offset from
                    # every reading, and an offset learned while the air was
                    # moving is wrong for the rest of the run
                    self.progress("ARSPD_OFFSET is %s, 0 expected" %
                                  self.get_parameter("ARSPD_OFFSET"))
                    raise
                self.wait_message_field_values('WIND', {'direction': direction, 'speed': speed}, epsilon=0.1)

    def MissionItemTypes(self):
        '''fly every kind of mission item a plane flies, and each way a
        mission can end'''
        # each flight is a log of its own, which MAVProxy's tests of the
        # path it draws for a mission are recorded from: logged from when
        # the last one landed, so each has the mission, rally points and
        # parameters it was flown with, and its start
        self.set_parameters({
            "LOG_DISARMED": 1,
            "LOG_FILE_DSRMROT": 1,
            "RTL_RADIUS": 150,
            # the missions carry a DO_LAND_START, which ArduPlane will not
            # arm with unless RTL_AUTOLAND says what it is for; this leaves
            # a return to launch as it is
            "RTL_AUTOLAND": 3,
        })

        def fly(filename):
            self.load_mission(filename, strict=False)
            self.set_current_waypoint(1, check_afterwards=False)
            self.change_mode('AUTO')
            self.wait_ready_to_arm()
            self.arm_vehicle()

        def land(first_landing_item):
            # the landing the mission itself never reaches
            self.set_current_waypoint(first_landing_item)
            self.change_mode('AUTO')
            self.wait_disarmed(timeout=600)

        self.start_subtest("Every kind of item on the way, then a landing")
        # every item which becomes the one being flown, in the order they
        # are flown.  Waiting for each item to become current in turn is
        # not a check of the order: what it waits for is also a
        # subsequence of a mission flown with an extra lap of a loop
        flown = []

        def record_current(mav, m):
            if m.get_type() != 'MISSION_CURRENT':
                return
            if m.seq < 1 or m.seq > 27:
                # before the mission is started, or after it is over
                return
            if m.seq == 6:
                # ArduPlane finishes the arc waypoint as it starts it, so
                # whether the item is ever the current one when this
                # message is sent is a matter of timing
                return
            if len(flown) and flown[-1] == m.seq:
                return
            flown.append(m.seq)

        self.install_message_hook_context(record_current)
        fly("items.txt")
        # a speed change, and then the waypoints, the arc waypoint ArduPlane
        # skips, the loiters, and the loops, in the order they are flown
        self.wait_current_waypoint(3, timeout=120)
        self.wait_airspeed(18, 22, minimum_duration=5, timeout=60)
        for seq in (4, 5, 7, 8, 9, 10, 11, 12, 13,
                    15, 16, 17, 15, 16, 17, 20, 21, 22, 20, 21, 22,
                    25, 26, 27):
            self.wait_current_waypoint(seq, timeout=600)
        self.wait_disarmed(timeout=300)
        self.progress("Flew %s" % str(flown))
        # the whole flight, and only this: each loop flown twice, and the
        # jump with no repeats not taken at all
        expected = [1, 3, 4, 5, 7, 8, 9, 10, 11, 12, 13,
                    15, 16, 17, 15, 16, 17, 20, 21, 22, 20, 21, 22,
                    25, 26, 27]
        if flown != expected:
            raise NotAchievedException("Flew %s, expected %s" %
                                       (str(flown), str(expected)))

        self.start_subtest("A return to launch, to a rally point")
        # from the start again: a landed plane is still in the landing
        # sequence, which it will not arm in
        self.reboot_sitl()
        self.wait_ready_to_arm()
        rally = self.offset_location_ne(self.home_position_as_location(),
                                        -600, 600)
        rally.set_alt_m(80, AltFrame.ABOVE_HOME)
        self.upload_rally_points_from_locations([rally])
        fly("rtl.txt")
        self.wait_mode('RTL', timeout=600)
        self.wait_circling_point_with_radius(rally, 150, epsilon=30,
                                             timeout=300)
        land(6)

        self.start_subtest("A loiter for ever")
        self.reboot_sitl()
        # a position logged before the takeoff starts, for its course
        self.wait_ready_to_arm()
        # cleared in this flight's log, rather than the last one's
        self.clear_mission(mavutil.mavlink.MAV_MISSION_TYPE_RALLY)
        fly("loiter-unlimited.txt")
        self.wait_current_waypoint(3, timeout=300)
        loiter = self.offset_location_ne(self.home_position_as_location(),
                                         800, 1200)
        self.wait_circling_point_with_radius(loiter, 120, epsilon=30,
                                             timeout=300)
        self.change_mode('LOITER')
        land(5)

    def tests(self):
        '''return list of all tests'''
        ret = []
        ret.extend(self.tests1a())
        ret.extend(self.tests1b())
        ret.extend(self.tests1c())
        return ret

    def tests1a(self):
        '''return list of all tests'''
        ret = super(AutoTestPlane, self).tests()
        ret.extend([
            self.ThrottleFailsafeFence,
            self.DO_CHANGE_SPEED,
            self.GuidedRequest,
            self.MainFlight,
            self.TestGripperMission,
            self.AIRSPEED_AUTOCAL,
            self.RangeFinder,
            self.TerrainEstimatorWithoutFlowSensor,
            self.FenceRTLRally,
            self.FenceMinAltEnableAutoland,
            self.FenceAutoEnableDisableSwitch,
            Test(self.FenceCircleExclusionAutoEnable, speedup=20),
            self.ADSBFailActionRTL,
            self.FRSkyPassThroughSensorIDs,
            self.FRSkyD,
            self.DEVO,
            self.loiter_inside_circle,
            self.MAV_CMD_NAV_LOITER_TURNS,
            self.WatchdogHome,
            self.Soaring,
            self.Terrain,
            self.ScriptingTerrainCorrected,
            self.UniversalAutoLandScript,
            self.TerrainLoiter,
            self.KebniSensAItionExternalINS,
            self.AeronEAHRS,
            self.EKFlaneswitch,
            self.ClimbBeforeTurn,
            self.AltOffsetReset,
            self.MAV_CMD_DO_AUX_FUNCTION,
            self.AHRS_ORIENTATION,
            self.AHRS2Logging,
            self.TakeoffAuto2,
            self.TakeoffAuto3,
            self.TakeoffTakeoff2,
            self.TakeoffTakeoff3,
            self.TakeoffIdleThrottle,
            self.TakeoffBadLevelOff,
            self.ForcedDCM,
            self.DCMFallback,
            self.MAVFTPBurstEOFOffset,
            self.MAVFTPListDirectoryRoot,
            self.MAVFTPShortReplyPadding,
            self.MAVFTPReadFile,
            self.MAVFTPRename,
            self.MAVFTPGapReadMAVProxy,
            self.AutotuneFiltering,
            self.MidAirDisarmDisallowed,
            self.AerobaticsScripting,
            self.MANUAL_CONTROL,
            self.SDCardWPTest,
            self.SagetechMXS,
            self.MAV_CMD_GUIDED_CHANGE_ALTITUDE,
            self.MAV_CMD_PREFLIGHT_CALIBRATION,
            self.MAV_CMD_DO_INVERTED_FLIGHT,
            self.MAV_CMD_DO_GO_AROUND,
            self.MAV_CMD_DO_FLIGHTTERMINATION,
            self.MAV_CMD_DO_FLIGHTTERMINATION_unterminate,
            self.CompassLearnInFlight,
            self.GPSPreArms,
            self.BadRollChannelDefined,
            self.mavlink_AIRSPEED,
            self.AirspeedEAS2TAS,
            self.LoggedNamedValueInt,
            self.AdvancedFailsafeBadBaro,
            self.TerrainLoiterToCircle,
            self.EK3HeightDatumResetFlushesBuffers,
            self.DeadreckoningNoAirSpeed,
        ])
        return ret

    def tests1b(self):
        '''return list of all tests'''
        ret = ([
            self.TestRCRelay,
            self.ThrottleFailsafe,
            self.NeedEKFToArm,
            self.SoaringClimbRate,
            self.TestAutoSpeedFlaps,
            self.DO_REPOSITION,
            self.Parachute,
            self.ParachuteSinkRate,
            self.FenceStatic,
            self.FenceRTL,
            self.FenceRetRally,
            self.FenceAltCeilFloor,
            self.FenceFBWBMinAltMargin,
            self.FenceMinAltAutoEnable,
            self.FenceMinAltAutoEnableAbort,
            self.GuidedRejectOutsideFence,
            self.FenceBreachedChangeMode,
            self.FenceNoFenceReturnPoint,
            self.FenceDisableUnderAction,
            self.ADSBResumeActionResumeLoiter,
            self.SimADSB,
            self.Button,
            self.FRSkySPort,
            self.FRSkyPassThroughStatustext,
            self.LOITER,
            self.MAV_CMD_NAV_LOITER_TO_ALT,
            self.TerrainMission,
            self.TerrainMissionInterrupt,
            self.AcroLocking,
            self.FFTPrearms,
            self.InertialLabsEAHRS,
            self.KebniSensAItionExternalIMU,
            self.GpsSensorPreArmEAHRS,
            self.Deadreckoning,
            self.EKF3AirspeedAffinity,
            self.EKF3AirspeedAffinityDCM,
            self.AHRSActiveAirspeedIndex,
            self.SyntheticAirspeedNoSensor,
            self.DCMFallbackAirspeedSensor,
            self.RTL_CLIMB_MIN,
            self.SmartBattery,
            self.FlyEachFrame,
            self.FlyEachFrameRCInput,
            self.RCDisableAirspeedUse,
            self.AHRS2NoSecondaryEstimate,
            self.LandingDrift,
            self.TakeoffAuto4,
            self.TakeoffTakeoff1,
            # speedup: the first check wants groundspeed in [8,10], a
            # window the aircraft is accelerating through, and it has to
            # be below TKOFF_ROTATE_SPD (15) to mean anything so it
            # cannot simply be widened.  The arm round trip before it is
            # bounded in wall clock, so the simulated time it covers
            # scales with the achieved speedup - at the default the very
            # first sample after arming was already 18.76m/s.
            Test(self.TakeoffGround, speedup=10),
            self.FBWATaildraggerTakeoff,
            self.TakeoffTaildragger,
            self.TakeoffGroundNegativePitch,
            self.TakeoffModeLevelOffStateReset,
            self.MAVFTP,
            self.MAVFTPListDirectoryFullPacket,
            self.MAVFTPMavLogDirectory,
            self.MAVFTPListDirectoryWithTime,
            self.MAVFTPListDirectoryWithTimeTabInName,
            self.MAVFTPListDirectoryWithTimeMAVProxy,
            self.MAVFTPListDirectoryWithTimeMAVProxyTabInName,
            self.MAVFTPListDirectoryUnknownTimeMAVProxy,
            self.MAVFTPListDirectoryFallbackMAVProxy,
            self.MAVFTPListDirectoryLossyRetry,
            self.MAVFTPDuplicateRequest,
            self.MAVFTPUnknownOpcodeNack,
            self.MAVFTPFileCommandsMAVProxy,
            self.MAVFTPListDirectoryInterleavedPut,
            self.MAVFTPListDirectoryInterleavedGet,
            self.MAVFTPListDirectoryTabInNameMAVProxy,
            self.MegaSquirt,
            self.SpeedToFly,
            self.RunMissionScript,
            self.WindEstimatesTrim,
            self.AHRSTrimMission,
            self.AirspeedCal,
            self.AirspeedScripting,
            self.MissionJumpTags,
            self.JumpBestLandSequence,
            Test(self.GCSFailsafe, speedup=8),
            self.GlideFailsafeThrottle,
            self.GlideFailsafeThrottleReverse,
            self.GlidePitchTarget,
            self.RudderArmedTakeoffRequiresNeutralThrottle,
            self.MAV_CMD_DO_AUTOTUNE_ENABLE,
            self.MAV_CMD_NAV_ALTITUDE_WAIT,
            self.WaypointPassBy,
            self.MAV_CMD_NAV_CONTINUE_AND_CHANGE_ALT,
            self.InteractTest,
            self.MAV_CMD_MISSION_START,
            self.TerrainRally,
            self.ClimbThrottleSaturation,
            self.SetHomeAltChange,
            self.SetHomeAltChange3,
            self.ForceArm,
            self.VolzMission,
            self.Volz,
            self.LoggedNamedValueFloat,
            self.MAV_CMD_NAV_LOITER_TURNS_zero_turn,
            self.RudderArmingWithArmingChecksSkipped,
            self.FenceDoubleBreach,
            Test(self.PlaneDAABindingGuards),
            Test(self.PlaneDAAHomeFencePreArm),
            Test(self.PlaneDAAFenceBreachEscape),
            Test(self.PlaneDAAFenceAvoidance),
            Test(self.PlaneDAAFenceLabelScoped),
            Test(self.PlaneDAAFenceInclusionUnion),
            Test(self.PlaneDAABreachScopedToFenceType),
            Test(self.PlaneDAADroneAvoidance),
            Test(self.PlaneDAAParkedAircraftDoesNotMaskDrone),
            Test(self.PlaneDAAParkedAircraftIgnored),
            Test(self.PlaneDAAParkedDroneIgnored),
            Test(self.PlaneDAAParkedAircraftGPSNoiseIgnored),
            Test(self.PlaneDAAParkedAircraftGPSNoiseDebounceMatters),
            Test(self.PlaneDAAStaleLocationExcluded),
            Test(self.PlaneDAAStaleAdsbNotExcluded),
            Test(self.PlaneDAAStandoffNotDoubleCounted),
            Test(self.PlaneDAADroneCrossing),
            Test(self.PlaneDAAHoveringDroneMissionRejoin),
            Test(self.PlaneDAAHoveringDroneMissedSweep),
            Test(self.PlaneDAAMissedSweepBlockedDetour),
            Test(self.PlaneDAAAircraftLoiterNoFlip),
            Test(self.PlaneDAAAvdAltZeroNoLoiter),
            Test(self.PlaneDAALoiterFailNoState),
            Test(self.PlaneDAALoiterFencePicksClearSide),
            Test(self.PlaneDAALoiterTurnDirection),
            Test(self.PlaneDAALoiterHomeFenceOnly),
            Test(self.PlaneDAAMaskedDroneBehindDismissedAircraft),
            Test(self.PlaneDAAFenceCandidateChecksActiveTraffic),
            Test(self.PlaneDAAAircraftPreemptsAvoidance),
            Test(self.PlaneDAALoiterRespectsPilotTakeover),
            Test(self.PlaneDAALoiterHandbackRespectsPilotTakeover),
            Test(self.PlaneDAALoiterForcedStopRespectsPilotTakeover),
            Test(self.PlaneDAATrapRespectsPilotTakeover),
            Test(self.PlaneDAAAircraftModifiedTau),
            Test(self.PlaneDAAAircraftCpaGate),
            Test(self.PlaneDAAAircraftConverging),
            Test(self.PlaneDAAAlertClearsPerVolume),
            Test(self.PlaneDAADroneCpaGate),
            Test(self.PlaneDAATrapNoFalseFire),
            Test(self.PlaneDAATrapCauseClassified),
            Test(self.PlaneDAASmoothingSafety),
            Test(self.PlaneDAATrapResetsHung),
            Test(self.PlaneDAATrapResumeDuringLoiter),
            Test(self.PlaneDAATrapLoiterDropout),
            Test(self.PlaneDAAHungTrapFires),
            Test(self.PlaneDAAHungAlertClears),
            Test(self.PlaneDAATrapStatusCancellation),
            Test(self.PlaneDAADisableRevertsTarget),
            Test(self.PlaneDAADisableDuringLoiter),
            Test(self.PlaneDAAFenceAvoidanceWind),
            Test(self.PlaneDAAFenceDriftReversal),
            Test(self.PlaneDAAFenceAltitude),
            Test(self.PlaneDAAFenceAltitudeTerrain),
            Test(self.PlaneDAAAltitudeFenceBand),
            Test(self.PlaneDAAAltitudeFenceLoiter),
            Test(self.PlaneDAAAltitudeFenceGuidedGoal),
            Test(self.PlaneDAAGuidedDropoutRecovery),
            Test(self.PlaneDAASecondLegLookahead),
            Test(self.PlaneDAAClimbAltitudeSeparation),
            Test(self.PlaneDAADescentAltitudeSeparation),
            Test(self.PlaneDAAPreLaunchNoReaction),
            Test(self.PlaneDAATakeoffModeCarriedNoReaction),
            self.ScriptedArmingChecksApplet,
            self.ScriptedArmingChecksAppletEStop,
            self.ScriptedArmingChecksAppletRally,
            Test(self.PlaneFollowApplet, speedup=30),
            Test(self.PlaneFollowAppletTurnOffset, speedup=10),
            self.AVAILABLE_MODES,
            self.MAVLinkCommandRejections,
            self.MAV_CMD_GUIDED_CHANGE_HEADING,
            self.SET_POSITION_TARGET_LOCAL_NED,
            self.GuidedOnlyOffboardControl,
            self.MAV_CMD_DO_RETURN_PATH_START,
            self.ReturnPathTrack,
            self.MAV_CMD_SET_HAGL,
            self.MAV_CMD_DO_PARACHUTE_actions,
            self.MAV_CMD_DO_SET_MISSION_CURRENT,
            self.DO_REPOSITION_loiter_radius_and_direction,
            self.DO_SET_HOME_in_RTL,
            self.HEARTBEAT_system_status,
            self.EXTENDED_SYS_STATE,
            self.PID_TUNING_axes,
            self.CustomController,
            self.MissionItemTypes,
        ] + self.AHRSTrimTests())
        return ret

    def UTMGlobalPositionWaypoint(self):
        '''test UTM_GLOBAL_POSITION waypoint fields in AUTO and GUIDED'''
        self.start_flying_simple_relhome_mission([
            (mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 50),
            (mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, 500, 0, 50),
            (mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, 0),
        ])
        # seq 0 = home, seq 1 = TAKEOFF, seq 2 = WAYPOINT (500m north)
        wp = self.assert_fetch_mission_item_int(1, 1, 2, mavutil.mavlink.MAV_MISSION_TYPE_MISSION)
        self.wait_current_waypoint(2, timeout=120)

        # epsilon=1 allows for 1-unit (0.11m) rounding from AP's internal coordinate conversion
        m = self.assert_received_message_field_values("UTM_GLOBAL_POSITION", {
            "next_lat": wp.x,
            "next_lon": wp.y,
        }, poll=True, epsilon=1)
        if not (m.flags & mavutil.mavlink.UTM_DATA_AVAIL_FLAGS_NEXT_WAYPOINT_AVAILABLE):
            raise NotAchievedException(f"AUTO: NEXT_WAYPOINT_AVAILABLE not set (flags=0x{m.flags:x})")

        # GUIDED mode - DO_REPOSITION while already airborne
        home = self.poll_message("HOME_POSITION")
        target_lat = home.latitude + 10000
        target_lon = home.longitude
        self.change_mode("GUIDED")
        self.run_cmd_int(
            mavutil.mavlink.MAV_CMD_DO_REPOSITION,
            p5=target_lat,
            p6=target_lon,
            p7=50,
            frame=mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
        )
        self.delay_sim_time(1, reason="reposition to register")
        m = self.assert_received_message_field_values("UTM_GLOBAL_POSITION", {
            "next_lat": target_lat,
            "next_lon": target_lon,
        }, poll=True, epsilon=1)
        if not (m.flags & mavutil.mavlink.UTM_DATA_AVAIL_FLAGS_NEXT_WAYPOINT_AVAILABLE):
            raise NotAchievedException(f"GUIDED: NEXT_WAYPOINT_AVAILABLE not set (flags=0x{m.flags:x})")
        self.fly_home_land_and_disarm()

    def UTMGlobalPosition(self):
        '''test UTM_GLOBAL_POSITION message sending'''
        self.install_terrain_handlers_context()
        self.wait_ready_to_arm()
        m = self.assert_received_message_field_values("UTM_GLOBAL_POSITION", {
            "flight_state": mavutil.mavlink.UTM_FLIGHT_STATE_GROUND,
        }, poll=True)
        if all(b == 0 for b in m.uas_id):
            raise NotAchievedException("UAS ID is all zeros")
        expected_flags = (
            mavutil.mavlink.UTM_DATA_AVAIL_FLAGS_UAS_ID_AVAILABLE |
            mavutil.mavlink.UTM_DATA_AVAIL_FLAGS_POSITION_AVAILABLE |
            mavutil.mavlink.UTM_DATA_AVAIL_FLAGS_ALTITUDE_AVAILABLE |
            mavutil.mavlink.UTM_DATA_AVAIL_FLAGS_RELATIVE_ALTITUDE_AVAILABLE |
            mavutil.mavlink.UTM_DATA_AVAIL_FLAGS_HORIZONTAL_VELO_AVAILABLE |
            mavutil.mavlink.UTM_DATA_AVAIL_FLAGS_VERTICAL_VELO_AVAILABLE
        )
        if m.flags & expected_flags != expected_flags:
            raise NotAchievedException(
                f"Expected flags 0x{expected_flags:x}, got 0x{m.flags:x}")
        self.takeoff(alt=10, mode="TAKEOFF")
        self.assert_received_message_field_values("UTM_GLOBAL_POSITION", {
            "flight_state": mavutil.mavlink.UTM_FLIGHT_STATE_AIRBORNE,
        }, poll=True)
        self.fly_home_land_and_disarm()

    def EK3HeightDatumResetFlushesBuffers(self):
        '''Verify resetHeightDatum flushes baro and output observer buffers'''
        # Plane::update_home() runs every 5 s while disarmed (with
        # GPS lock) and calls ahrs.resetHeightDatum() after a baro
        # recalibration.  Without the buffer-flush fix, stale pre-
        # recalibration baro samples in storedBaro continue to be
        # fused as delayed observations after the reset, producing
        # a brief altitude transient (~0.3-0.5 m).  With the fix
        # storedBaro and the output observer buffers are cleared
        # so reported altitude stays near zero post-reset.
        #
        # The default 5 s update_home cadence does not let drift
        # accumulate enough to make the transient unambiguous, so
        # we suspend periodic resets (HOME_RESET_ALT=-1), inject
        # drift, then re-enable to fire one observable reset.
        #
        # resetHeightDatum is a no-op while !onGround in the EKF, so
        # the test must start from a known on-ground state.  Earlier
        # tests in PlaneTests1b can leave the simulated aircraft
        # airborne (e.g. mid-descent), in which case Plane's
        # barometer.update_calibration() would still run while the
        # EKF reset was skipped, producing a baro-vs-EKF discontinuity
        # that the EKF then chases via the slow baroHgtOffset filter
        # -- exactly the post-reset transient this test is meant to
        # rule out.  Reboot so the SITL aircraft is reliably on the
        # ground at the start of the test.
        self.reboot_sitl()
        # this test never arms, so its boot only produces an onboard
        # log if disarmed logging is enabled.  LOG_DISARMED=1 is only a
        # suite *default*, and predecessors which restart SITL with
        # their own defaults can leave it 0 - in which case this boot
        # has no log and the scan below silently reads the previous
        # boot's log
        self.set_parameter("LOG_DISARMED", 1)
        # the recalibration before the reset takes a single baro
        # sample, whose SIM_BARO_RND noise (0.2 m by default) would
        # otherwise decide whether we pass the 0.1 m limit below
        self.set_parameter("SIM_BARO_RND", 0)
        self.wait_ready_to_arm()

        # suspend periodic resets so baro drift can accumulate
        self.set_parameter("HOME_RESET_ALT", -1)
        self.delay_sim_time(2, reason="baro drift to accumulate")

        # populate storedBaro with samples offset from where the
        # post-recalibration ground reference will sit.  4 s of
        # 0.5 m/s drift offsets the buffer by ~2 m -- well above
        # natural noise so any post-reset transient is unambiguous.
        drift_start_us = int(self.get_sim_time() * 1.0e6)
        self.set_parameter("SIM_BARO_DRIFT", 0.5)
        self.delay_sim_time(4, reason="baro buffer to fill with drift")
        self.set_parameter("SIM_BARO_DRIFT", 0)
        # the accumulated drift remains; let the EKF settle on it, or
        # its catching up with the end of the ramp adds to the transient
        self.delay_sim_time(5, reason="EKF to settle after drift")

        # re-enable periodic resets; the next 5 s tick fires
        # update_home -> resetHeightDatum
        self.set_parameter("HOME_RESET_ALT", 0)
        self.delay_sim_time(12, reason="home reset to trigger and be logged")

        # find the reset in the dataflash log: PD jumps by >0.5 m
        # between adjacent samples when resetHeightDatum fires
        # (drift makes PD change at ~0.5 m/s, far slower than
        # one sample interval).  Then measure peak |PD| in the
        # 2 s window post-reset.
        # What can be read of a log lags the vehicle, as the logger writes
        # through a buffer.  Note the path, then reboot: the vehicle moves
        # on to another log, so this one stops changing under the scan.
        # The reboot does not flush the buffer, so the end of the log can
        # be missing; the scan insists on having seen the whole window.
        log_path = self.current_onboard_log_filepath()
        self.reboot_sitl()

        dfreader = self.dfreader_for_path(log_path)
        last_pd = None
        reset_us = None
        seen_test_window = False
        seen_post_reset_window = False
        post_reset_samples = 0
        peak_excursion = 0.0
        while True:
            m = dfreader.recv_match(type='XKF1', condition='XKF1.C==0')
            if m is None:
                break
            if m.TimeUS < drift_start_us:
                continue
            if not math.isfinite(m.PD):
                # max() would quietly ignore a NaN
                raise NotAchievedException("Non-finite XKF1.PD %s" % str(m.PD))
            seen_test_window = True
            if reset_us is None:
                if last_pd is not None and abs(m.PD - last_pd) > 0.5:
                    reset_us = m.TimeUS
                    self.progress("Reset detected at %.2f s (PD %.3f -> %.3f)" %
                                  (m.TimeUS / 1.0e6, last_pd, m.PD))
                last_pd = m.PD
                continue
            if m.TimeUS - reset_us > 2.0e6:
                seen_post_reset_window = True
                break
            post_reset_samples += 1
            peak_excursion = max(peak_excursion, abs(m.PD))

        if not seen_test_window:
            raise NotAchievedException(
                "Onboard log contains no data from this test's "
                "timeframe - scanned a previous boot's log?")

        if reset_us is None:
            raise NotAchievedException(
                "Did not detect resetHeightDatum in log "
                "(was update_home triggered?)")

        if not seen_post_reset_window:
            raise NotAchievedException(
                "Onboard log ends less than 2 s after the reset")

        # a log which jumps straight past the window would leave the peak
        # at zero and pass without measuring anything
        if post_reset_samples == 0:
            raise NotAchievedException(
                "No XKF1 samples in the 2 s after the reset")

        self.progress("Peak |XKF1.PD| over 2 s post-reset: %.3f m (%u samples)" %
                      (peak_excursion, post_reset_samples))
        if peak_excursion > 0.1:
            raise NotAchievedException(
                "Post-reset altitude transient exceeds 0.1 m: %.3f m "
                "(stale baro buffer not flushed on resetHeightDatum)" %
                peak_excursion)

        # the reboot before the scan above also serves to clear the
        # estimator state SIM_BARO_DRIFT builds up

    def PPPPeriph(self):
        '''verify PPP-over-TCP link to an AP_Periph (sitl_periph_PPP) companion'''
        self.context_collect('STATUSTEXT')

        # Pre-build the plane with PPP + networking-tests, build the matching
        # AP_Periph (sitl_periph_PPP), spawn the periph child and restart
        # SITL with SERIAL5 wired to the {port} the helper allocates. The
        # plane binary is auto-restored and the periph terminated on
        # implicit context pop.
        #
        # CAN_P1_DRIVER=1 is needed so plane publishes the SITL multicast
        # sim state the periph blocks on at boot.
        self.set_parameters({
            "NET_ENABLE": 1,
            "SERIAL5_PROTOCOL": 48,
            "CAN_P1_DRIVER": 1,
        })
        self.restart_SITL_frame(
            'quadplane-PPP',
            # lockstep: the periph's PPP endpoint must not fall behind
            # simulation time when the runner is loaded
            customisations=['--serial5=tcp:{port}', '--sim-periph-lockstep'],
        )

        # Plane should announce PPP backend init.  Time this on the wall
        # clock: bringing the link up runs pppd, connects a TCP socket to
        # the AP_Periph child and negotiates LCP/IPCP, none of which is
        # paced by the simulation.  Budgeted in simulated time this
        # allowed 0.9s of real time for all of that before giving up:
        #     PPPPeriph ... Failed to receive text: ppp[0]: started
        # with the plane having booted cleanly right up to "ArduPilot
        # Ready" in the meantime.
        self.wait_statustext("PPP[0]: started", check_context=True, timeout=30,
                             wallclock_timeout=True)

        # Pre-IPCP, the first NET: IP message is the static fallback
        # (192.168.x.x). Wait for an IPCP-assigned address - matched as any
        # 10.x to decouple this test from the periph param file's exact
        # numbering but distinct enough to ignore the fallback. The periph
        # cannot complete IPCP unless its own PPP stack is alive, so seeing
        # an assigned address on the plane implicitly proves both ends of
        # the link are running.
        m = self.wait_statustext(r"NET: IP\s+10\.\d+\.\d+\.\d+",
                                 check_context=True, regex=True, timeout=30,
                                 wallclock_timeout=True)
        self.progress("PPP link established: %s" % m.text.strip())

    def tests1c(self):
        '''return list of all tests'''
        ret = ([
            self.AuxModeSwitch,
            self.TestRCCamera,
            self.NoShortFailsafe,
            self.TestFlaps,
            self.GuidedThrottleNudge,
            self.DO_PARACHUTE,
            self.PitotBlockage,
            self.TemperatureSensorRangefinder,
            self.FenceEnableDisableSwitch,
            self.FenceEnableDisableAux,
            self.FenceNoFenceReturnPointInclusion,
            self.FRSkyMAVlite,
            self.LTM,
            self.AdvancedFailsafe,
            self.DeepStall,
            self.LargeMissions,
            self.SIMCompare,
            self.Replay,
            self.VectorNavEAHRS,
            self.MicroStrainEAHRS5,
            self.MicroStrainEAHRS7,
            self.EKF_STATUS_REPORT,
            self.AirspeedDrivers,
            self.IMUTempCal,
            self.AutoLandMode,
            self.TakeoffAuto1,
            self.TakeoffBadLaunchReport,
            self.TakeoffTakeoff4,
            self.TakeoffTakeoff5,
            self.TakeoffLevelOffWind,
            self.MAVFTPBurstMissionDat,
            self.MAVFTPParamPck,
            self.MAVFTPListDirectoryEdgeCases,
            self.MAVFTPListDirectoryLongNames,
            self.MAVFTPCalcFileCRC32,
            self.MAVFTPCrcCompareMAVProxy,
            self.MAVFTPVirtualWriteBounds,
            self.MAVFTPParamUploadBounds,
            self.MAVFTPListROMFS,
            self.MAVFTPListROMFSLongNames,
            self.MAVFTPListROMFSMissingDirectory,
            self.MAVFTPListROMFSFile,
            self.AUTOTUNE,
            self.Hirth,
            self.MSP_DJI,
            self.AltitudeSlopeMaxHeight,
            self.HIGH_LATENCY2,
            self.WindEstimates,
            self.WindMessageSpeed,
            self.AltResetBadGPS,
            self.NoArmWithoutMissionItems,
            self.MODE_SWITCH_RESET,
            self.ExternalPositionEstimate,
            self.MAV_CMD_DO_LAND_START,
            self.MAV_CMD_NAV_LOITER_UNLIM,
            self.MAV_CMD_NAV_RETURN_TO_LAUNCH,
            self.MinThrottle,
            self.GuidedAttitudeNoGPS,
            self.ScriptStats,
            self.SetHomeAltChange2,
            self.MAV_CMD_EXTERNAL_WIND_ESTIMATE,
            self.GliderPullup,
            self.LoggedNamedValueString,
            self.DO_CHANGE_ALTITUDE,
            self.SET_POSITION_TARGET_GLOBAL_INT_for_altitude,
            self.PlaneFollowAppletSanity,
            self.PlaneFollowAppletFollowOff,
            self.PreflightRebootComponent,
            self.PreflightRebootROMBootloader,
            self.UTMGlobalPosition,
            self.UTMGlobalPositionWaypoint,
            self.PPPPeriph,
            self.steplessAHRSSwitch,
            self.DO_REPOSITION_mode_change_refused,
            self.JSONAirData,
        ])
        return ret

    ##########################################################################
    # Tests using last_letter as a simulation backend
    ##########################################################################

    def LastLetterLoiter(self):
        '''Test Loiter mode with the last_letter external simulator'''
        self.customise_SITL_commandline(
            [],
            model="last_letter",
            defaults_filepath=self.model_defaults_filepath("last_letter") + [
                # The suite's default frame is plane-elevrev, which reverses
                # the pilot's pitch and yaw input. The last_letter frame does
                # not carry the reversal, so add it here rather than forking
                # the profile.
                os.path.join(testdir, "models", "plane-reverse-rc-pitch-yaw.parm"),
            ],
            wipe=True,
        )
        self.LOITER()

    def testsLastLetter(self):
        '''tests flown against the last_letter external simulator

        Deliberately not part of tests(): these need last_letter_ardupilot
        installed, which only .github/workflows/test_sitl_last_letter.yml does,
        so they are reached through AutoTestLastLetterPlane below and run as
        test.LastLetterPlane rather than as part of test.Plane.
        '''
        return [
            self.LastLetterLoiter,
        ]

    ##########################################################################

    def disabled_tests(self):
        ret = {
            "LandingDrift": "Flapping test. See https://github.com/ArduPilot/ardupilot/issues/20054",
            "InteractTest": "requires user interaction",
            "MissionItemTypes": "flies missions for MAVProxy's drawing tests; run explicitly",
            "ClimbThrottleSaturation": "requires https://github.com/ArduPilot/ardupilot/pull/27106 to pass",
            "SoaringClimbRate": "very bad sink rate",
        }
        if not self.mavproxy_ftp_module_has_command("crccmp"):
            # added to MAVProxy in 328d7de20 (2026-07-27) and not in any
            # release up to v1.8.74; skipped only where it is missing, so
            # CI - which installs MAVProxy from git master - still runs it
            ret["MAVFTPCrcCompareMAVProxy"] = "needs a MAVProxy which has the ftp crclocal and crccmp commands; see https://github.com/ArduPilot/MAVProxy"  # noqa:E501
        if sys.platform == "darwin":
            ret["PPPPeriph"] = "PPP under SITL is unverified on macOS"
        return ret


class AutoTestPlaneTests1a(AutoTestPlane):
    def tests(self):
        return self.tests1a()


class AutoTestPlaneTests1b(AutoTestPlane):
    def tests(self):
        return self.tests1b()


class AutoTestPlaneTests1c(AutoTestPlane):
    def tests(self):
        return self.tests1c()


class AutoTestLastLetterPlane(AutoTestPlane):
    def tests(self):
        return self.testsLastLetter()
